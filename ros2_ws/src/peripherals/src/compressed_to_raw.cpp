#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <turbojpeg.h>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace
{
template<typename T>
class LatestSlot
{
public:
  void put(T item)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_) {return;}
    item_ = std::move(item);
    ready_.notify_one();
  }
  bool take(T & item)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_for(lock, std::chrono::milliseconds(100),
      [this] {return stopped_ || item_.has_value();});
    if (stopped_ || !item_) {return false;}
    item = std::move(*item_);
    item_.reset();
    return true;
  }
  void stop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
    ready_.notify_all();
  }
private:
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<T> item_;
  bool stopped_{false};
};

struct JpegFrame
{
  std::vector<uint8_t> data;
  builtin_interfaces::msg::Time stamp;
  std::string frame_id;
};
}  // namespace

// Subscribes to sensor_msgs/CompressedImage and republishes sensor_msgs/Image,
// equivalent to: ros2 run image_transport republish compressed raw
class CompressedToRaw : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;
public:
  CompressedToRaw() : Node("compressed_to_raw")
  {
    in_topic_ = declare_parameter<std::string>("in_topic", "esp32_camera/image_compressed");
    out_topic_ = declare_parameter<std::string>("out_topic", "usb_cam/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "usb_cam");
    max_width_ = declare_parameter<int>("max_width", 320);
    max_height_ = declare_parameter<int>("max_height", 240);
    // fps<=0：不限帧，有图就解
    fps_ = declare_parameter<double>("fps", 0.0);
    const bool reliable = declare_parameter<bool>("reliable", true);
    if (max_width_ < 1 || max_width_ > 8192 || max_height_ < 1 || max_height_ > 8192 ||
      !std::isfinite(fps_) || fps_ > 120)
    {
      throw std::invalid_argument("max_width/max_height must be 1..8192; fps must be <=120 (0=unlimited)");
    }
    if (out_topic_.size() >= 11 &&
      out_topic_.compare(out_topic_.size() - 11, 11, "/compressed") == 0)
    {
      out_topic_.resize(out_topic_.size() - 11);
      if (out_topic_.empty()) {out_topic_ = "usb_cam/image_raw";}
    }

    rclcpp::QoS sub_qos(1);
    rclcpp::QoS pub_qos(1);
    if (reliable) {
      sub_qos.reliable();
      pub_qos.reliable();
    } else {
      sub_qos.best_effort();
      pub_qos.best_effort();
    }
    sub_qos.durability_volatile();
    pub_qos.durability_volatile();

    publisher_ = create_publisher<sensor_msgs::msg::Image>(out_topic_, pub_qos);
    subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      in_topic_, sub_qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {on_compressed(msg);});

    tj_ = tjInitDecompress();
    try {
      decoder_thread_ = std::thread([this] {decode_loop();});
      publisher_thread_ = std::thread([this] {publish_loop();});
    } catch (...) {
      close();
      throw;
    }

    if (fps_ > 0.0) {
      RCLCPP_INFO(get_logger(), "compressed -> raw: %s -> %s (max %dx%d @ %.1f fps)",
        in_topic_.c_str(), out_topic_.c_str(), max_width_, max_height_, fps_);
    } else {
      RCLCPP_INFO(get_logger(), "compressed -> raw: %s -> %s (max %dx%d @ unlimited)",
        in_topic_.c_str(), out_topic_.c_str(), max_width_, max_height_);
    }
  }

  ~CompressedToRaw() override {close();}

  void close()
  {
    {
      std::lock_guard<std::mutex> lock(wait_mutex_);
      if (stop_.exchange(true)) {return;}
    }
    wait_cv_.notify_all();
    jpeg_slot_.stop();
    image_slot_.stop();
    if (decoder_thread_.joinable()) {decoder_thread_.join();}
    if (publisher_thread_.joinable()) {publisher_thread_.join();}
    if (tj_) {tjDestroy(tj_); tj_ = nullptr;}
  }

private:
  bool wait_until(Clock::time_point deadline)
  {
    std::unique_lock<std::mutex> lock(wait_mutex_);
    wait_cv_.wait_until(lock, deadline, [this] {return stop_.load();});
    return !stop_ && rclcpp::ok();
  }

  void on_compressed(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg)
  {
    if (stop_ || !msg || msg->data.empty()) {return;}
    const auto & fmt = msg->format;
    const bool jpeg = fmt.empty() ||
      fmt.find("jpeg") != std::string::npos ||
      fmt.find("jpg") != std::string::npos ||
      fmt.find("JPEG") != std::string::npos ||
      fmt.find("JPG") != std::string::npos;
    if (!jpeg) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "unsupported compressed format '%s', only jpeg is supported", fmt.c_str());
      return;
    }
    JpegFrame frame;
    frame.data = msg->data;
    frame.stamp = msg->header.stamp;
    frame.frame_id = frame_id_.empty() ? msg->header.frame_id : frame_id_;
    jpeg_slot_.put(std::move(frame));
  }

  bool decode(const std::vector<uint8_t> & jpeg, sensor_msgs::msg::Image & msg)
  {
    cv::Mat frame;
    int width = 0, height = 0, subsamp = 0, colorspace = 0;
    const bool valid_header = tj_ && tjDecompressHeader3(tj_, jpeg.data(),
      static_cast<unsigned long>(jpeg.size()), &width, &height, &subsamp, &colorspace) == 0;
    if (valid_header) {
      if (width < 1 || height < 1 || width > 8192 || height > 8192 ||
        static_cast<int64_t>(width) * height > 32 * 1024 * 1024)
      {return false;}
      const double ratio = std::min({1.0, static_cast<double>(max_width_) / width,
        static_cast<double>(max_height_) / height});
      const int target_w = std::max(1, static_cast<int>(std::lround(width * ratio)));
      const int target_h = std::max(1, static_cast<int>(std::lround(height * ratio)));
      int scaled_w = width, scaled_h = height;
      int count = 0;
      const tjscalingfactor * factors = tjGetScalingFactors(&count);
      for (int i = 0; factors && i < count; ++i) {
        const int w = TJSCALED(width, factors[i]);
        const int h = TJSCALED(height, factors[i]);
        if (w >= target_w && h >= target_h &&
          static_cast<int64_t>(w) * h < static_cast<int64_t>(scaled_w) * scaled_h)
        {scaled_w = w; scaled_h = h;}
      }
      frame.create(scaled_h, scaled_w, CV_8UC3);
      if (tjDecompress2(tj_, jpeg.data(), static_cast<unsigned long>(jpeg.size()),
          frame.data, scaled_w, static_cast<int>(frame.step), scaled_h,
          TJPF_BGR, TJFLAG_FASTDCT) != 0)
      {frame.release();}
    }
    if (frame.empty()) {
      frame = cv::imdecode(jpeg, cv::IMREAD_COLOR);
      if (frame.empty()) {return false;}
    }
    const double ratio = std::min({1.0, static_cast<double>(max_width_) / frame.cols,
      static_cast<double>(max_height_) / frame.rows});
    const int out_w = std::max(1, static_cast<int>(std::lround(frame.cols * ratio)));
    const int out_h = std::max(1, static_cast<int>(std::lround(frame.rows * ratio)));
    msg.width = static_cast<uint32_t>(out_w);
    msg.height = static_cast<uint32_t>(out_h);
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = static_cast<uint32_t>(out_w * 3);
    msg.data.resize(static_cast<size_t>(out_w) * out_h * 3);
    cv::Mat output(out_h, out_w, CV_8UC3, msg.data.data(), msg.step);
    if (frame.cols == out_w && frame.rows == out_h) {frame.copyTo(output);}
    else {cv::resize(frame, output, output.size(), 0, 0, cv::INTER_AREA);}
    return true;
  }

  void decode_loop()
  {
    const bool limit_fps = fps_ > 0.0;
    const auto period = limit_fps ? std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / fps_)) : Clock::duration::zero();
    auto next_frame = Clock::now();
    while (true) {
      if (limit_fps) {
        if (!wait_until(next_frame)) {break;}
      } else if (stop_ || !rclcpp::ok()) {
        break;
      }
      JpegFrame jpeg;
      if (!jpeg_slot_.take(jpeg)) {continue;}
      if (limit_fps) {
        next_frame = Clock::now() + period;
      }
      try {
        auto msg = std::make_unique<sensor_msgs::msg::Image>();
        if (!decode(jpeg.data, *msg)) {continue;}
        msg->header.stamp = jpeg.stamp;
        msg->header.frame_id = jpeg.frame_id.empty() ? frame_id_ : jpeg.frame_id;
        image_slot_.put(std::move(msg));
      } catch (const std::exception &) {
      }
    }
  }

  void publish_loop()
  {
    while (!stop_ && rclcpp::ok()) {
      std::unique_ptr<sensor_msgs::msg::Image> msg;
      if (!image_slot_.take(msg) || !msg) {continue;}
      try {
        publisher_->publish(std::move(msg));
      } catch (const std::exception &) {
      }
    }
  }

  std::string in_topic_, out_topic_, frame_id_;
  int max_width_{320}, max_height_{240};
  double fps_{10.0};
  tjhandle tj_{nullptr};
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  LatestSlot<JpegFrame> jpeg_slot_;
  LatestSlot<std::unique_ptr<sensor_msgs::msg::Image>> image_slot_;
  std::atomic<bool> stop_{false};
  std::thread decoder_thread_, publisher_thread_;
  std::mutex wait_mutex_;
  std::condition_variable wait_cv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<CompressedToRaw>();
    rclcpp::spin(node);
    node->close();
  } catch (const std::exception &) {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
