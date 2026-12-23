#!/usr/bin/env python3
# Four-channel line follower sensor viewer.
import sys
import time

import cv2
import numpy as np

try:
    import sdk.FourInfrared as infrared
except ImportError:
    sys.path.append('/home/ubuntu/ros2_ws/src/driver/sdk')
    import sdk.FourInfrared as infrared

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    Image = None
    ImageDraw = None
    ImageFont = None


WINDOW_NAME = 'Line Follower Sensor Viewer'
SENSOR_LABELS = ('Sensor1', 'Sensor2', 'Sensor3', 'Sensor4')
POLL_INTERVAL = 0.05  # 20 Hz is enough for human-readable sensor feedback.
RECONNECT_INTERVAL = 1.0
WIDTH = 720
HEIGHT = 288
SENSOR_X = (124, 280, 440, 596)
EXIT_BUTTON = (600, 246, 684, 274)
BOARD_RECT = (56, 72, 664, 200)
FONT_REGULAR = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
FONT_MONO = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
FONT_CACHE = {}
AA_SCALE = 4


def get_font(size, bold=False, mono=False):
    if ImageFont is None:
        return None

    path = FONT_MONO if mono else (FONT_BOLD if bold else FONT_REGULAR)
    key = (path, size)
    if key not in FONT_CACHE:
        try:
            FONT_CACHE[key] = ImageFont.truetype(path, size)
        except OSError:
            FONT_CACHE[key] = ImageFont.load_default()
    return FONT_CACHE[key]


def draw_text(img, text, position, size, color, bold=False, mono=False):
    if Image is None:
        cv2.putText(img, text, position, cv2.FONT_HERSHEY_SIMPLEX,
                    size / 28.0, color, 1, cv2.LINE_AA)
        return

    pil_img = Image.fromarray(img)
    drawer = ImageDraw.Draw(pil_img)
    drawer.text(position, text, font=get_font(size, bold=bold, mono=mono), fill=color)
    img[:] = np.asarray(pil_img)


def text_size(text, size, bold=False, mono=False):
    if Image is None:
        scale = size / 28.0
        (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        return w, h

    font = get_font(size, bold=bold, mono=mono)
    bbox = font.getbbox(text)
    return bbox[2] - bbox[0], bbox[3] - bbox[1]


def draw_centered_text(img, text, rect, size, color, bold=False, mono=False):
    x1, y1, x2, y2 = rect
    text_w, text_h = text_size(text, size, bold=bold, mono=mono)
    x = x1 + (x2 - x1 - text_w) // 2
    y = y1 + (y2 - y1 - text_h) // 2 - 1
    draw_text(img, text, (x, y), size, color, bold=bold, mono=mono)


def draw_rounded_rect(img, top_left, bottom_right, radius, color, thickness=-1):
    x1, y1 = top_left
    x2, y2 = bottom_right
    x1 = max(0, min(img.shape[1] - 1, x1))
    y1 = max(0, min(img.shape[0] - 1, y1))
    x2 = max(0, min(img.shape[1] - 1, x2))
    y2 = max(0, min(img.shape[0] - 1, y2))
    if x2 <= x1 or y2 <= y1:
        return

    radius = min(radius, (x2 - x1) // 2, (y2 - y1) // 2)

    if Image is not None:
        w = x2 - x1 + 1
        h = y2 - y1 + 1
        crop = img[y1:y2 + 1, x1:x2 + 1]
        high_res = cv2.resize(crop, (w * AA_SCALE, h * AA_SCALE), interpolation=cv2.INTER_LINEAR)
        pil_img = Image.fromarray(high_res)
        drawer = ImageDraw.Draw(pil_img)
        rect = (0, 0, w * AA_SCALE - 1, h * AA_SCALE - 1)
        scaled_radius = radius * AA_SCALE

        if thickness < 0:
            drawer.rounded_rectangle(rect, radius=scaled_radius, fill=color)
        else:
            line_width = max(1, thickness * AA_SCALE)
            inset = line_width // 2
            rect = (inset, inset, w * AA_SCALE - 1 - inset, h * AA_SCALE - 1 - inset)
            drawer.rounded_rectangle(rect, radius=max(0, scaled_radius - inset),
                                     outline=color, width=line_width)

        resampling = getattr(Image, 'Resampling', Image)
        smoothed = pil_img.resize((w, h), resampling.LANCZOS)
        img[y1:y2 + 1, x1:x2 + 1] = np.asarray(smoothed)
        return

    if thickness < 0:
        cv2.rectangle(img, (x1 + radius, y1), (x2 - radius, y2), color, -1)
        cv2.rectangle(img, (x1, y1 + radius), (x2, y2 - radius), color, -1)
        cv2.circle(img, (x1 + radius, y1 + radius), radius, color, -1)
        cv2.circle(img, (x2 - radius, y1 + radius), radius, color, -1)
        cv2.circle(img, (x1 + radius, y2 - radius), radius, color, -1)
        cv2.circle(img, (x2 - radius, y2 - radius), radius, color, -1)
        return

    cv2.line(img, (x1 + radius, y1), (x2 - radius, y1), color, thickness, cv2.LINE_AA)
    cv2.line(img, (x1 + radius, y2), (x2 - radius, y2), color, thickness, cv2.LINE_AA)
    cv2.line(img, (x1, y1 + radius), (x1, y2 - radius), color, thickness, cv2.LINE_AA)
    cv2.line(img, (x2, y1 + radius), (x2, y2 - radius), color, thickness, cv2.LINE_AA)
    cv2.ellipse(img, (x1 + radius, y1 + radius), (radius, radius), 180, 0, 90, color, thickness, cv2.LINE_AA)
    cv2.ellipse(img, (x2 - radius, y1 + radius), (radius, radius), 270, 0, 90, color, thickness, cv2.LINE_AA)
    cv2.ellipse(img, (x2 - radius, y2 - radius), (radius, radius), 0, 0, 90, color, thickness, cv2.LINE_AA)
    cv2.ellipse(img, (x1 + radius, y2 - radius), (radius, radius), 90, 0, 90, color, thickness, cv2.LINE_AA)


def draw_shadow(img, rect, radius, offset=(6, 7), blur=15, color=(0, 0, 0), alpha=0.18):
    x1, y1, x2, y2 = rect
    dx, dy = offset
    mask = np.zeros((img.shape[0], img.shape[1]), dtype=np.uint8)
    draw_rounded_rect(mask, (x1 + dx, y1 + dy), (x2 + dx, y2 + dy), radius, 255, -1)
    kernel = blur if blur % 2 == 1 else blur + 1
    mask = cv2.GaussianBlur(mask, (kernel, kernel), 0).astype(np.float32) / 255.0
    mask *= alpha
    shadow_color = np.array(color, dtype=np.float32)
    img_float = img.astype(np.float32)
    img[:] = (img_float * (1.0 - mask[..., None]) + shadow_color * mask[..., None]).astype(np.uint8)


def point_in_rect(point, rect):
    x, y = point
    x1, y1, x2, y2 = rect
    return x1 <= x <= x2 and y1 <= y <= y2


def map_window_point_to_canvas(x, y):
    if 0 <= x <= WIDTH and 0 <= y <= HEIGHT and point_in_rect((x, y), EXIT_BUTTON):
        return x, y

    try:
        win_x, win_y, win_w, win_h = cv2.getWindowImageRect(WINDOW_NAME)
    except cv2.error:
        if 0 <= x <= WIDTH and 0 <= y <= HEIGHT:
            return x, y
        return None

    if win_w <= 0 or win_h <= 0:
        return None

    if 0 <= x <= win_w and 0 <= y <= win_h:
        rel_x = x
        rel_y = y
    else:
        rel_x = x - win_x
        rel_y = y - win_y

    if rel_x < 0 or rel_y < 0 or rel_x > win_w or rel_y > win_h:
        if 0 <= x <= WIDTH and 0 <= y <= HEIGHT:
            return x, y
        return None

    canvas_x = int(rel_x * WIDTH / win_w)
    canvas_y = int(rel_y * HEIGHT / win_h)
    return canvas_x, canvas_y


def window_is_open():
    try:
        visible = cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE)
        return visible >= 1
    except cv2.error:
        return False


def draw_exit_button(img):
    x1, y1, x2, y2 = EXIT_BUTTON
    draw_shadow(img, EXIT_BUTTON, 7, offset=(3, 3), blur=9, alpha=0.16)
    draw_rounded_rect(img, (x1, y1), (x2, y2), 7, (42, 42, 42), -1)
    draw_rounded_rect(img, (x1, y1), (x2, y2), 7, (20, 20, 20), 1)
    draw_centered_text(img, 'Exit', EXIT_BUTTON, 14, (255, 255, 255), bold=True)


def create_static_view():
    img = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    img[:] = (245, 245, 245)

    # Board body inspired by the black 4-channel sensor module.
    draw_shadow(img, BOARD_RECT, 34, offset=(8, 9), blur=21, alpha=0.2)
    draw_rounded_rect(img, (BOARD_RECT[0], BOARD_RECT[1]), (BOARD_RECT[2], BOARD_RECT[3]), 34, (18, 18, 18), -1)
    draw_centered_text(img, 'Line Follower', (0, 22, WIDTH, 54), 23, (35, 35, 35), bold=True)

    for label, x in zip(SENSOR_LABELS, SENSOR_X):
        draw_centered_text(img, label, (x - 54, 146, x + 54, 174), 15, (236, 236, 236))

    draw_text(img, 'ON = detected. Q/ESC to exit.', (56, 251), 14, (30, 30, 30))
    draw_exit_button(img)
    return img


def draw_leds(static_img, sensor_data, error_text=''):
    img = static_img.copy()

    # Clear dynamic text area only.
    cv2.rectangle(img, (56, 218), (664, 246), (245, 245, 245), -1)

    for state, x in zip(sensor_data, SENSOR_X):
        led_color = (255, 230, 90) if state else (45, 45, 45)  # BGR: light blue when ON.
        border_color = (255, 230, 90) if state else (95, 95, 95)

        draw_rounded_rect(img, (x - 29, 88), (x + 29, 119), 9, led_color, -1)
        draw_rounded_rect(img, (x - 29, 88), (x + 29, 119), 9, border_color, 1)

        status = 'ON' if state else 'OFF'
        status_color = (255, 230, 90) if state else (130, 130, 130)
        draw_centered_text(img, status, (x - 34, 174, x + 34, 194), 14, status_color, bold=True)

    values = ' '.join(f'S{i + 1}={int(value)}' for i, value in enumerate(sensor_data))
    draw_text(img, values, (56, 223), 16, (0, 0, 0), mono=True)

    if error_text:
        draw_text(img, error_text[:64], (250, 224), 13, (35, 35, 220))

    return img


def connect_sensor():
    try:
        return infrared.FourInfrared(), ''
    except Exception as exc:
        return None, f'Sensor init failed: {exc}'


def create_window():
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, WIDTH, HEIGHT)


def main():
    line, error_text = connect_sensor()
    create_window()

    static_img = create_static_view()
    exit_requested = {'value': False}

    def on_mouse(event, x, y, flags, param):
        canvas_point = map_window_point_to_canvas(x, y)
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_LBUTTONUP) and canvas_point and point_in_rect(canvas_point, EXIT_BUTTON):
            exit_requested['value'] = True

    cv2.setMouseCallback(WINDOW_NAME, on_mouse)
    last_data = [False, False, False, False]
    last_drawn_data = None
    last_drawn_error = None
    last_render_time = 0.0
    last_connect_time = time.monotonic()
    window_visible_once = False

    while True:
        loop_start = time.monotonic()
        if window_visible_once and not window_is_open():
            break

        if line is None:
            if loop_start - last_connect_time >= RECONNECT_INTERVAL:
                line, error_text = connect_sensor()
                last_connect_time = loop_start
        else:
            try:
                data = line.readData()
                if len(data) == 4:
                    last_data = [bool(value) for value in data]
                    error_text = ''
                else:
                    error_text = f'Unexpected sensor data: {data}'
            except Exception as exc:
                line = None
                error_text = f'Read failed: {exc}'
                last_connect_time = loop_start

        now = time.monotonic()
        should_render = (
            last_data != last_drawn_data or
            error_text != last_drawn_error or
            now - last_render_time >= 0.25
        )
        if should_render:
            cv2.imshow(WINDOW_NAME, draw_leds(static_img, last_data, error_text))
            last_drawn_data = last_data[:]
            last_drawn_error = error_text
            last_render_time = now

        key = cv2.waitKey(1) & 0xFF
        if window_is_open():
            window_visible_once = True

        if exit_requested['value'] or key in (27, ord('q'), ord('Q')):
            break

        sleep_time = POLL_INTERVAL - (time.monotonic() - loop_start)
        if sleep_time > 0:
            time.sleep(sleep_time)

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
