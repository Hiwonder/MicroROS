#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <vector>
#include <thread>
#include <mutex>

#include "node_lidar.h"
#include "msg_recept.h"
#include "serial_port.h"
#include "lidar_data_processing.h"
#include "point_cloud_optimize.h"
#include "lidar_information.h"
#include "mtime.h"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include <rclcpp/rclcpp.hpp>


//#include "interface/Error.hpp"
using namespace std;

node_lidar_t node_lidar;

/* /esp32_scan 分片元数据重组（chunk_seq / byte_offset） */
struct Esp32ScanStreamState
{
	bool stream_valid = false;
	uint32_t last_seq = 0;
	uint32_t last_offset = 0;
	uint32_t last_length = 0;
	uint64_t gap_count = 0;
	uint64_t dup_count = 0;
	uint64_t missing_meta_count = 0;
	std::mutex mutex;
};

static Esp32ScanStreamState g_esp32_scan_stream;
/* /esp32_scan gap 日志开关，默认关闭 */
static std::atomic<bool> g_log_chunk_gaps{false};

static bool find_layout_u32(
	const std_msgs::msg::UInt8MultiArray &msg,
	const char *label,
	uint32_t &value)
{
	for (const auto &dim : msg.layout.dim)
	{
		if (dim.label == label)
		{
			value = static_cast<uint32_t>(dim.size);
			return true;
		}
	}
	return false;
}

static void esp32_scan_resync_and_push(const uint8_t *data, size_t length)
{
	if (!node_lidar.serial_port)
	{
		return;
	}
	/* 分片不连续：清缓冲、重置解析，并丢弃正在组装的一圈 */
	node_lidar.drop_partial_scan.store(true);
	node_lidar.serial_port->clear_rx_buffer();
	node_lidar.lidar_data_processing.reset_stream_state();
	node_lidar.serial_port->push_bytes(data, length);
}

static void handle_esp32_scan_chunk(
	const std_msgs::msg::UInt8MultiArray::SharedPtr msg,
	bool require_chunk_meta)
{
	if (!node_lidar.serial_port || !msg || msg->data.empty())
	{
		return;
	}

	uint32_t chunk_seq = 0;
	uint32_t byte_offset = 0;
	const bool has_meta =
		find_layout_u32(*msg, "chunk_seq", chunk_seq) &&
		find_layout_u32(*msg, "byte_offset", byte_offset);

	if (!has_meta)
	{
		std::lock_guard<std::mutex> lock(g_esp32_scan_stream.mutex);
		g_esp32_scan_stream.missing_meta_count++;
		if (require_chunk_meta)
		{
			if ((g_esp32_scan_stream.missing_meta_count % 50) == 1)
			{
				RCLCPP_WARN(
					rclcpp::get_logger("sclidar_topic"),
					"/esp32_scan missing layout chunk_seq/byte_offset, drop chunk (count=%llu)",
					static_cast<unsigned long long>(g_esp32_scan_stream.missing_meta_count));
			}
			return;
		}
		/* 兼容旧固件：无元数据时按到达顺序拼接 */
		node_lidar.serial_port->push_bytes(msg->data.data(), msg->data.size());
		return;
	}

	const uint32_t data_len = static_cast<uint32_t>(msg->data.size());
	std::lock_guard<std::mutex> lock(g_esp32_scan_stream.mutex);

	if (!g_esp32_scan_stream.stream_valid)
	{
		g_esp32_scan_stream.stream_valid = true;
		g_esp32_scan_stream.last_seq = chunk_seq;
		g_esp32_scan_stream.last_offset = byte_offset;
		g_esp32_scan_stream.last_length = data_len;
		esp32_scan_resync_and_push(msg->data.data(), msg->data.size());
		return;
	}

	const uint32_t expected_seq =
		static_cast<uint32_t>(g_esp32_scan_stream.last_seq + 1U);
	const uint32_t expected_offset = static_cast<uint32_t>(
		g_esp32_scan_stream.last_offset + g_esp32_scan_stream.last_length);

	if (chunk_seq == expected_seq && byte_offset == expected_offset)
	{
		node_lidar.serial_port->push_bytes(msg->data.data(), msg->data.size());
		g_esp32_scan_stream.last_seq = chunk_seq;
		g_esp32_scan_stream.last_offset = byte_offset;
		g_esp32_scan_stream.last_length = data_len;
		return;
	}

	if (chunk_seq == g_esp32_scan_stream.last_seq &&
		byte_offset == g_esp32_scan_stream.last_offset)
	{
		g_esp32_scan_stream.dup_count++;
		if ((g_esp32_scan_stream.dup_count % 20) == 1)
		{
			RCLCPP_WARN(
				rclcpp::get_logger("sclidar_topic"),
				"/esp32_scan duplicate chunk_seq=%u byte_offset=%u (count=%llu)",
				chunk_seq, byte_offset,
				static_cast<unsigned long long>(g_esp32_scan_stream.dup_count));
		}
		return;
	}

	g_esp32_scan_stream.gap_count++;
	if (g_log_chunk_gaps.load())
	{
		RCLCPP_WARN(
			rclcpp::get_logger("sclidar_topic"),
			"/esp32_scan gap: got seq=%u offset=%u len=%u, expect seq=%u offset=%u (gaps=%llu)",
			chunk_seq, byte_offset, data_len, expected_seq, expected_offset,
			static_cast<unsigned long long>(g_esp32_scan_stream.gap_count));
	}

	g_esp32_scan_stream.stream_valid = true;
	g_esp32_scan_stream.last_seq = chunk_seq;
	g_esp32_scan_stream.last_offset = byte_offset;
	g_esp32_scan_stream.last_length = data_len;
	esp32_scan_resync_and_push(msg->data.data(), msg->data.size());
}

//#define ENCRYPTION_T

// using std::placeholders::_1;

node_lidar_t::~node_lidar_t(){
  	if(scan_node_buf)
	{
		delete[] scan_node_buf;
		scan_node_buf = NULL;
	}
	if (globalRecvBuffer)
	{
		delete[] globalRecvBuffer;
		globalRecvBuffer = NULL;
	}
	printf("Lidar Closed");
	if (node_lidar.serial_port)
	{
		node_lidar.serial_port->close();
	}
	node_lidar.lidar_status.lidar_ready = false;
	node_lidar.lidar_status.close_lidar = true;
	flushSerial();

}

/*清空缓存区数据*/
void flushSerial()
{
	if (!node_lidar.lidar_status.isConnected || !node_lidar.serial_port){
		return;
	}
	
	size_t len = node_lidar.serial_port->available();
	
	if (len)
	{
		uint8_t *buffer = static_cast<uint8_t *>(alloca(len * sizeof(uint8_t)));
		size_t bytes_read = node_lidar.serial_port->read_data(buffer, len);
		(void)bytes_read;
	}

	sleep_ms(20);
}

/*激光雷达启动状态判断函数*/
bool lidar_state_judgment()
{
	static bool status_judge = false;     //整体状态判断
	static bool lidar_flush = false;      //是否已经下发雷达启动指令
	static bool wait_speed_right = false; //是否获取到调速信息
	static bool lidar_start_flag = false; //下发雷达启动指令后的雷达反馈标志

	static uint64_t lidar_status_time = 0; //收到启动指令或者重启指令的时间


	if(node_lidar.lidar_status.lidar_ready != node_lidar.lidar_status.lidar_last_status || node_lidar.lidar_status.close_lidar)
	{
		printf("状态切换\n");
		// RCLCPP_INFO(get_logger(), "状态切换\n");
		node_lidar.lidar_status.close_lidar = false;
		node_lidar.lidar_status.lidar_last_status = node_lidar.lidar_status.lidar_ready;

		lidar_flush = false;
		wait_speed_right = false;
		lidar_start_flag = false;

		lidar_status_time = current_times();
		flushSerial();
	}
	if(node_lidar.lidar_status.lidar_trap_restart)
	{
		printf("状态异常重新启动 %lld\n",lidar_status_time);
		
		node_lidar.lidar_status.lidar_trap_restart = false;

		
		wait_speed_right = false;
		lidar_flush = false;
		lidar_start_flag = false;

		lidar_status_time = current_times();
		node_lidar.serial_port->write_data(end_lidar,4);
	}
	if(node_lidar.lidar_status.lidar_ready && !wait_speed_right)
	{
		
		if(current_times() - lidar_status_time > 1000 && !lidar_flush)
		{
			switch (node_lidar.lidar_general_info.version)
			{
				case M1C1_Mini_v1:
					// printf("V1版本启动雷达\n");
					node_lidar.serial_port->write_data(start_lidar,4);
					wait_speed_right = true;
					break;
				
				case M1C1_Mini_v2:
					// printf("V2版本启动雷达\n");
					node_lidar.serial_port->write_data(start_lidar,4);
					wait_speed_right = true;
					break;
				
				case M1CT_TOF:
					// printf("D2版本启动雷达\n");
					node_lidar.serial_port->write_data(start_lidar,4);
					wait_speed_right = true;
					break;
				
				default:
					break;
			}
		}
		node_lidar.lidar_time.lidar_frequence_abnormal_time = current_times();
		node_lidar.lidar_time.system_start_time = current_times();
	}
	return wait_speed_right;
}

/************************************************************************/
/*  激光数据解析线程　Laser data analysis thread                           */
/************************************************************************/
int read_forever()
{	
	node_info  local_buf[128];
	size_t     count = 128;
	node_info  local_scan[1000];
	size_t     scan_count = 0;
	result_t   ans = RESULT_FAIL;
	
	memset(local_scan, 0, sizeof(local_scan));

	node_lidar.lidar_time.scan_time_record = current_times();

	while (1)
	{
		bool state_jugde = lidar_state_judgment();
		if(state_jugde)
		{
			count = 128;
			ans = node_lidar.lidar_data_processing.waitScanData(local_buf, count);
			if(!IS_OK(ans))
			{
				if(current_times()-node_lidar.lidar_time.system_start_time > 3000 )
				{
					if(!node_lidar.lidar_status.lidar_restart_try)
					{
						printf("尝试重启雷达\n");
						node_lidar.lidar_status.lidar_restart_try = true;
						node_lidar.lidar_status.lidar_trap_restart = true;
					}else{
						printf("@@@雷达被卡住\n");
						node_lidar.lidar_status.lidar_abnormal_state |= 0x01;
						usleep(100);
					}
				}	
			}else{
				node_lidar.lidar_status.lidar_restart_try = false;
				node_lidar.lidar_time.system_start_time = current_times();
			}
			for (size_t pos = 0; pos < count; ++pos)
			{
				if (local_buf[pos].sync_flag & LIDAR_RESP_MEASUREMENT_SYNCBIT)
				{
					if ((local_scan[0].sync_flag & LIDAR_RESP_MEASUREMENT_SYNCBIT))
					{
						local_scan[0].stamp = local_buf[pos].stamp;
						local_scan[0].scan_frequence = local_buf[pos].scan_frequence;
		
						/*频率异常超过30秒，触发异常状态*/
						/*
						if(local_scan[0].scan_frequence > 103 || local_scan[0].scan_frequence < 97)
						{
							if(current_times()-node_lidar.lidar_time.lidar_frequence_abnormal_time > 30000)
							{
								node_lidar.lidar_status.lidar_abnormal_state |= 0x02;
							}
						}else{
							node_lidar.lidar_time.lidar_frequence_abnormal_time = current_times();
						}*/
						
						
						/* 分片间隙/点数异常的圈静默丢弃，不发布 */
						const bool drop_scan =
							node_lidar.drop_partial_scan.exchange(false) ||
							scan_count < node_lidar.min_scan_points ||
							scan_count > node_lidar.max_scan_points;
						if (!drop_scan)
						{
							node_lidar._lock.lock();
							if((node_lidar.lidar_time.scan_time_current - node_lidar.lidar_time.scan_time_record) > 2000)
							{
								// printf("full----- count=%d,time=%lld\n",scan_count,current_times());
								node_lidar.lidar_time.scan_time_record = node_lidar.lidar_time.scan_time_current;
							}
							memcpy(node_lidar.scan_node_buf, local_scan, scan_count * sizeof(node_info));
							node_lidar.scan_node_count = scan_count;
							node_lidar.lidar_time.scan_time_current = current_times();
							node_lidar._dataEvent.set();
							node_lidar._lock.unlock();
						}
					}
					scan_count = 0;
				}
				local_scan[scan_count++] = local_buf[pos];
				if (scan_count == _countof(local_scan))
				{
					scan_count -= 1;
				}
			}
		}
		else{
			flushSerial();
			delay(100);
		}
		
	}
	return RESULT_OK;
}

/*线程事件同步函数*/
result_t grabScanData(uint32_t timeout) {
	switch (node_lidar._dataEvent.wait(timeout)) {
		case Event::EVENT_TIMEOUT:
			return RESULT_TIMEOUT;

		case Event::EVENT_OK: 
			{
				node_lidar._lock.lock();
				if (node_lidar.scan_node_count == 0) {
					node_lidar._lock.unlock();
					return RESULT_FAIL;
				}
				node_lidar._lock.unlock();
			}
			return RESULT_OK;

		default:
			return RESULT_FAIL;
	}
}

/*处理雷达的线程*/
bool data_handling(LaserScan &outscan)
{
	//node_lidar.lidar_time.tim_scan_start = getTime();	
	if(grabScanData(2000)==RESULT_OK)
	{
		send_lidar_data(outscan);
		// RCLCPP_INFO(rclcpp::get_logger("sclidar"),"data_handling true");
		return true;
	}else{
		// RCLCPP_INFO(rclcpp::get_logger("sclidar"),"data_handling false");
		return false;
	}	
}


/*处理最新一圈雷达的数据*/
int send_lidar_data(LaserScan &outscan)
{
	node_lidar._lock.lock();

	size_t count = node_lidar.scan_node_count;

	if(count < MAX_SCAN_NODES && count > 0)
	{	
		node_lidar.lidar_time.tim_scan_end = getTime();
		uint64_t scan_time = node_lidar.lidar_general_info.m_PointTime * (count - 1);
		node_lidar.lidar_time.tim_scan_start = node_lidar.lidar_time.tim_scan_end -  scan_time ;

		node_lidar.lidar_block.lidar_zero_count = 0;


		outscan.config.angle_increment = (2.0*M_PI/count);
		outscan.config.min_angle = 0;
		outscan.config.max_angle = 2*M_PI;
		outscan.config.min_range = 0.10;
		outscan.config.max_range = 10.0; //测量的最远距离是10m
		outscan.config.scan_time =  static_cast<float>(scan_time * 1.0 / 1e9);
    	outscan.config.time_increment = outscan.config.scan_time / (double)(count - 1);
		outscan.stamp = node_lidar.lidar_time.tim_scan_start;
		//scan_msg->header.frame_id = node_lidar.lidar_general_info.frame_id;
		//scan_msg->header.stamp = ros::Time::now();

		if(node_lidar.lidar_status.isConnected)
		{
			//outscan.points.clear();
			float range = 0;
			float angle = 0.0;
			uint16_t intensity = 0;
			for (int i = 0; i < count; i++)
			{
				LaserPoint point;
				LaserPoint point_check;
				angle = static_cast<float>((node_lidar.scan_node_buf[i].angle_q6_checkbit >>
											LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) /64.0f);
				
				// angle = 360.0f - angle;
				range = (node_lidar.scan_node_buf[i].distance_q2/1000.0f);
				intensity = node_lidar.scan_node_buf[i].sync_quality;
				// printf("%.02f ",angle);
				point_check.angle = angle;
				point_check.range = range;
				point_check.intensity = intensity;
				
				if(0 <= angle && angle <= 360){
					point.range = range;
					point.angle = angle;
					point.intensity = intensity;
				}else{
					point.range = 0.0;
					point.intensity = 0;
					point.angle = 0.0;
				}

				if(range < 0.1)
				{
					node_lidar.lidar_block.lidar_zero_count++;
				}
				outscan.points.push_back(point);
			}
			// printf(" %d\r\n",count);
			node_lidar._lock.unlock();

			/*雷达被遮挡判断*/
			
			// node_lidar.optimize_lidar.lidar_blocked_judge(count);


			// if (node_lidar.lidar_status.FilterEnable)
			// {
			// 	node_lidar.optimize_lidar.PointCloudFilter(&outscan);
			// }


		}
	}
	// RCLCPP_INFO(rclcpp::get_logger("sclidar"),"unlock");
	node_lidar._lock.unlock();
	return 1;
}

/*设置串口信息的函数*/
bool lidar_set_port()
{
	if (node_lidar.lidar_status.isConnected)
	{
		return true;
	}

	std::cout << "***" << node_lidar.lidar_general_info.port << std::endl;
	node_lidar.serial_port=make_shared<Serial_Port>(node_lidar.lidar_general_info.port,
							node_lidar.lidar_general_info.m_SerialBaudrate,Timeout::simpleTimeout(DEFAULT_TIMEOUT));
	if (!node_lidar.serial_port->open())
	{
		return false;
	}
	node_lidar.lidar_status.isConnected=true;
	sleep_ms(100);
    node_lidar.serial_port->setDTR(0);
	return true;
}

/*设置话题数据源（ESP32 原始串口字节）*/
bool lidar_set_topic()
{
	if (node_lidar.lidar_status.isConnected)
	{
		return true;
	}

	node_lidar.serial_port = make_shared<Serial_Port>("",
							node_lidar.lidar_general_info.m_SerialBaudrate,
							Timeout::simpleTimeout(DEFAULT_TIMEOUT));
	if (!node_lidar.serial_port->open_topic(node_lidar.lidar_general_info.m_SerialBaudrate))
	{
		return false;
	}
	node_lidar.lidar_status.isConnected = true;
	sleep_ms(100);
	return true;
}

static bool initialize_common(bool use_topic)
{
	if(node_lidar.lidar_status.optimize_enable)
	{
		//求雷达安装位置到扫地机边缘的距离
		node_lidar.optimize_lidar.lidar_blocked_init();
	}

	switch (node_lidar.lidar_general_info.version)
	{
	case M1C1_Mini_v1:
		printf("version M1C1_Mini_v1\n");
		node_lidar.lidar_general_info.m_SerialBaudrate = 115200;
		node_lidar.lidar_data_processing.PackageSampleBytes = 2;
		break;

	case M1C1_Mini_v2:
		printf("version M1C1_Mini_v2\n");
		node_lidar.lidar_general_info.m_SerialBaudrate = 150000;
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		node_lidar.lidar_general_info.m_intensities = true;
		break;

	case M1CT_Coin_Plus:
		printf("version M1CT_Coin_Plus\n");
		node_lidar.lidar_general_info.m_SerialBaudrate = 115200;
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		break;
	
	case M1CT_TOF:
		printf("version M1CT_D2\n");
		node_lidar.lidar_general_info.m_SerialBaudrate = 230400;
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		node_lidar.lidar_general_info.m_intensities = true;
		break;
	
	default:
		break;
	}

	if (use_topic)
	{
		if (!lidar_set_topic())
		{
			printf("lidar_set_topic wrong\n");
			return false;
		}
	}
	else
	{
		if (!lidar_set_port())
		{
			printf("lidar_set_port wrong\n");
			return false;
		}
	}

	node_lidar.lidar_general_info.trans_delay = node_lidar.serial_port->getByteTime();
	node_lidar.scan_node_buf = new node_info[1000];
	node_lidar.globalRecvBuffer = new uint8_t[sizeof(node_packages)];
	return true;
}

/*初始化函数（串口）*/
bool initialize()
{
	return initialize_common(false);
}

/*初始化函数（话题）*/
bool initialize_topic()
{
	return initialize_common(true);
}

static void publish_scan_loop(
	const rclcpp::Node::SharedPtr &node,
	const rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr &laser_pub,
	const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr &error_pub)
{
	std_msgs::msg::String pubdata;
	bool recovering = false;  // 话题模式下处于"等数据恢复"状态

	while(rclcpp::ok())
	{
		if(node_lidar.lidar_status.lidar_abnormal_state != 0)
		{
			if(node_lidar.lidar_status.lidar_abnormal_state & 0x01)
			{
				pubdata.data="node_lidar is trapped\n";
				error_pub->publish(pubdata);
				printf("异常状态1---trapped\n");
			}
			if(node_lidar.lidar_status.lidar_abnormal_state & 0x02)
			{
				pubdata.data="node_lidar frequence abnormal\n";
				error_pub->publish(pubdata);
				printf("异常状态2---frequence abnormal\n");
			}
			if(node_lidar.lidar_status.lidar_abnormal_state & 0x04)
			{
				pubdata.data="node_lidar is blocked\n";
				error_pub->publish(pubdata);
				printf("异常状态3---blocked\n");
			}
			if (node_lidar.serial_port && node_lidar.serial_port->is_topic_mode())
			{
				/* 话题模式（原始字节来自 ESP32 的 esp32_scan）：本机没有可停/可重启的雷达。
				 * 原逻辑置 lidar_ready=false 后没有任何地方再置回 true，
				 * 数据断流几秒（WiFi 抖动、ESP32 晚于本节点上线）就永久不出 scan。
				 * 这里只上报并清掉异常标志，读线程继续等数据，恢复后自动出帧。 */
				if (!recovering)
				{
					RCLCPP_WARN(node->get_logger(),
						"lidar abnormal state 0x%02x in topic mode: waiting for raw data to resume",
						node_lidar.lidar_status.lidar_abnormal_state);
				}
				recovering = true;
				node_lidar.lidar_status.lidar_abnormal_state = 0;
			}
			else
			{
				node_lidar.serial_port->write_data(end_lidar,4);
				node_lidar.lidar_status.lidar_ready = false;
			}

			sleep(1);
		}
		LaserScan scan;
		if(data_handling(scan))
		{
			if (recovering)
			{
				RCLCPP_INFO(node->get_logger(), "lidar raw data resumed, publishing scan again");
				recovering = false;
			}
			auto scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();

			scan_msg->ranges.resize(scan.points.size());
			scan_msg->intensities.resize(scan.points.size());

			scan_msg->header.stamp = node->now();
			scan_msg->header.frame_id = node_lidar.lidar_general_info.frame_id;

			scan_msg->angle_min = scan.config.min_angle;
			scan_msg->angle_max = scan.config.max_angle;
			scan_msg->angle_increment = scan.config.angle_increment;
			scan_msg->scan_time = scan.config.scan_time;
			scan_msg->time_increment = scan.config.time_increment;
			scan_msg->range_min = scan.config.min_range;
			scan_msg->range_max = scan.config.max_range;

			uint8_t counter = 0;
			for(int8_t i = 0;i<100;i++){
				if(scan.points[i].angle < 5.0){
					counter = i;
					break;
				}
			}
			for(int8_t i = counter-1;i>0;i--){
				scan_msg->ranges[counter-i] = scan.points[i].range;
				scan_msg->intensities[counter-i] = scan.points[i].intensity;
			}
			for(int i=counter; i < scan.points.size(); i++) {
				scan_msg->ranges[i] = scan.points[scan.points.size()-i-1+counter].range;
				scan_msg->intensities[i] = scan.points[scan.points.size()-i-1+counter].intensity;
			}

			laser_pub->publish(*scan_msg);
    	}
	}
	node_lidar.serial_port->write_data(end_lidar,4);
}

int node_start(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = rclcpp::Node::make_shared("sclidar");
	
	node->declare_parameter("port","/dev/ttyTHS1");
	node->get_parameter("port", node_lidar.lidar_general_info.port);

	node->declare_parameter("baudrate",230400);
	node->get_parameter("baudrate", node_lidar.lidar_general_info.m_SerialBaudrate);

	node->declare_parameter("frame_id","laser_frame");
	node->get_parameter("frame_id", node_lidar.lidar_general_info.frame_id);

	node->declare_parameter("version",4);
	node->get_parameter("version", node_lidar.lidar_general_info.version);

	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr error_pub;
	error_pub = node->create_publisher<std_msgs::msg::String>("lsd_error", 10);
	std_msgs::msg::String pubdata;	
	
	bool ret_init = initialize();

	if(!ret_init)
	{
		RCLCPP_ERROR(rclcpp::get_logger("sclidar"),"node_lidar init error");
		pubdata.data="node_lidar init error\n";
		error_pub->publish(pubdata);
		return -1;
	}
	RCLCPP_INFO(rclcpp::get_logger("sclidar"),"sclidar start scan (serial)");
	/*读取激光雷达数据的线程*/
	thread t1(read_forever);
	t1.detach();
	
	node_lidar.lidar_status.lidar_ready = true;
	rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub;
	laser_pub = node->create_publisher<sensor_msgs::msg::LaserScan>(
		"scan", rclcpp::SensorDataQoS().keep_last(1));

	publish_scan_loop(node, laser_pub, error_pub);
	return 0;
}

int node_start_topic(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = rclcpp::Node::make_shared("sclidar_topic");

	node->declare_parameter("baudrate", 230400);
	node->get_parameter("baudrate", node_lidar.lidar_general_info.m_SerialBaudrate);

	node->declare_parameter("frame_id", std::string("lidar_frame"));
	node->get_parameter("frame_id", node_lidar.lidar_general_info.frame_id);

	node->declare_parameter("version", 4);
	node->get_parameter("version", node_lidar.lidar_general_info.version);

	std::string raw_topic = "/esp32_scan";
	node->declare_parameter("raw_topic", raw_topic);
	node->get_parameter("raw_topic", raw_topic);

	/* 按 ESP32 分片元数据协议校验连续性；旧固件可设 false */
	bool require_chunk_meta = true;
	node->declare_parameter("require_chunk_meta", require_chunk_meta);
	node->get_parameter("require_chunk_meta", require_chunk_meta);

	bool log_chunk_gaps = false;
	node->declare_parameter("log_chunk_gaps", log_chunk_gaps);
	node->get_parameter("log_chunk_gaps", log_chunk_gaps);
	g_log_chunk_gaps.store(log_chunk_gaps);

	int raw_qos_depth = 50;
	node->declare_parameter("raw_qos_depth", raw_qos_depth);
	node->get_parameter("raw_qos_depth", raw_qos_depth);
	if (raw_qos_depth < 1)
	{
		raw_qos_depth = 50;
	}

	int min_scan_points = 380;
	int max_scan_points = 500;
	node->declare_parameter("min_scan_points", min_scan_points);
	node->get_parameter("min_scan_points", min_scan_points);
	node->declare_parameter("max_scan_points", max_scan_points);
	node->get_parameter("max_scan_points", max_scan_points);
	if (min_scan_points < 1)
	{
		min_scan_points = 380;
	}
	if (max_scan_points < min_scan_points)
	{
		max_scan_points = 500;
	}
	node_lidar.min_scan_points = static_cast<size_t>(min_scan_points);
	node_lidar.max_scan_points = static_cast<size_t>(max_scan_points);
	node_lidar.drop_partial_scan.store(false);

	auto error_pub = node->create_publisher<std_msgs::msg::String>("lsd_error", 10);
	std_msgs::msg::String pubdata;

	bool ret_init = initialize_topic();
	if (!ret_init)
	{
		RCLCPP_ERROR(rclcpp::get_logger("sclidar_topic"), "node_lidar topic init error");
		pubdata.data = "node_lidar topic init error\n";
		error_pub->publish(pubdata);
		return -1;
	}

	{
		std::lock_guard<std::mutex> lock(g_esp32_scan_stream.mutex);
		g_esp32_scan_stream.stream_valid = false;
		g_esp32_scan_stream.last_seq = 0;
		g_esp32_scan_stream.last_offset = 0;
		g_esp32_scan_stream.last_length = 0;
		g_esp32_scan_stream.gap_count = 0;
		g_esp32_scan_stream.dup_count = 0;
		g_esp32_scan_stream.missing_meta_count = 0;
	}

	/* Best Effort + KEEP_LAST，与 ESP32 发布端兼容 */
	auto raw_qos = rclcpp::SensorDataQoS().keep_last(static_cast<size_t>(raw_qos_depth));
	auto raw_sub = node->create_subscription<std_msgs::msg::UInt8MultiArray>(
		raw_topic, raw_qos,
		[require_chunk_meta](const std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
			handle_esp32_scan_chunk(msg, require_chunk_meta);
		});

	std::thread spin_thread([node]() {
		rclcpp::spin(node);
	});
	spin_thread.detach();

	thread t1(read_forever);
	t1.detach();

	node_lidar.lidar_status.lidar_ready = true;
	/* SensorDataQoS=BEST_EFFORT：与 AMCL/costmap 一致，避免 WiFi 上 RELIABLE 重传把多机 DDS 打爆 */
	auto laser_pub = node->create_publisher<sensor_msgs::msg::LaserScan>(
		"scan", rclcpp::SensorDataQoS().keep_last(1));

	publish_scan_loop(node, laser_pub, error_pub);
	return 0;
}

