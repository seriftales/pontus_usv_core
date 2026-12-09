#!/usr/bin/env python3
from datetime import datetime
from pathlib import Path
import numpy as np
import cv2
from cv_bridge import CvBridge

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

from pontus_interfaces.msg import MissionSecondPerception, MissionThirdPerception
from pontus_interfaces.srv import SetMode, SetTargetColor


COLOR_BGR_MAP = {
    'orange': (0, 140, 255),
    'yellow': (0, 255, 255),
    'red': (0, 0, 255),
    'green': (0, 220, 0),
    'blue': (255, 120, 0),
}


class PontusPerceptionNode(Node):
    """ZED RGB-D akisindan 2. ve 3. gorev icin renk + derinlik cikartimi yapar ve video kaydeder."""

    def __init__(self) -> None:
        super().__init__('pontus_perception')

        # Topic ve kayit parametreleri
        self.declare_parameter('rgb_topic', '/wamv/sensors/cameras/zed_camera_sensor/image_raw')
        self.declare_parameter('depth_topic', '/wamv/sensors/cameras/zed_camera_sensor/depth')
        self.declare_parameter('loop_rate_hz', 15.0)
        self.declare_parameter('record_video', True)
        self.declare_parameter('video_dir', str(Path.home() / 'vrx_ws/src/pontus/logs'))

        # Mod ve hedef renk parametreleri
        self.declare_parameter('active_mode', 0)
        self.declare_parameter('target_color', 'red')

        # Goruntu kirpma ve mesafe sinirlari
        self.declare_parameter('roi_top_ratio', 0.20)
        self.declare_parameter('roi_bottom_ratio', 0.85)
        self.declare_parameter('min_valid_depth', 0.5)
        self.declare_parameter('max_valid_depth', 28.0)
        self.declare_parameter('min_contour_area', 35.0)

        # HSV esikleri
        self.declare_parameter('orange_low', [5, 110, 90])
        self.declare_parameter('orange_high', [22, 255, 255])

        self.declare_parameter('yellow_low', [23, 100, 100])
        self.declare_parameter('yellow_high', [38, 255, 255])

        self.declare_parameter('green_low', [40, 80, 60])
        self.declare_parameter('green_high', [88, 255, 255])

        self.declare_parameter('blue_low', [100, 165, 70])
        self.declare_parameter('blue_high', [130, 255, 255])

        self.declare_parameter('red_low1', [0, 110, 70])
        self.declare_parameter('red_high1', [10, 255, 255])
        self.declare_parameter('red_low2', [170, 110, 70])
        self.declare_parameter('red_high2', [180, 255, 255])

        self.bridge = CvBridge()
        self.latest_rgb_bgr: np.ndarray | None = None
        self.latest_rgb_stamp = None
        self.latest_depth: np.ndarray | None = None
        self.latest_depth_stamp = None

        self.video_writer: cv2.VideoWriter | None = None
        self.video_path: str | None = None

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        rgb_topic = self.get_parameter('rgb_topic').get_parameter_value().string_value
        depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value

        self.create_subscription(Image, rgb_topic, self._rgb_callback, sensor_qos)
        self.create_subscription(Image, depth_topic, self._depth_callback, sensor_qos)

        # Yayincilar
        self.pub_m2 = self.create_publisher(MissionSecondPerception, '/pontus/perception/mission2', 10)
        self.pub_m3 = self.create_publisher(MissionThirdPerception, '/pontus/perception/mission3', 10)

        # Servisler
        self.srv_mode = self.create_service(SetMode, '/pontus/perception/set_mode', self._handle_set_mode)
        self.srv_color = self.create_service(
            SetTargetColor, '/pontus/perception/set_target_color', self._handle_set_target_color
        )

        rate_hz = self.get_parameter('loop_rate_hz').get_parameter_value().double_value
        period = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(period, self._process_loop)

        self.get_logger().info('pontus_perception dugumu baslatildi.')

    def _init_video_writer(self, width: int, height: int) -> None:
        if self.video_writer is not None:
            return
        if not self.get_parameter('record_video').get_parameter_value().bool_value:
            return

        video_dir = Path(self.get_parameter('video_dir').get_parameter_value().string_value)
        video_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.video_path = str(video_dir / f'camera_{stamp}.avi')

        fps = self.get_parameter('loop_rate_hz').get_parameter_value().double_value
        fourcc = cv2.VideoWriter_fourcc(*'MJPG')
        self.video_writer = cv2.VideoWriter(self.video_path, fourcc, max(fps, 1.0), (width, height))
        self.get_logger().info(f'Kamera kaydi baslatildi: {self.video_path}')

    def _rgb_callback(self, msg: Image) -> None:
        try:
            if msg.encoding == 'rgb8':
                img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            else:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest_rgb_bgr = bgr
            self.latest_rgb_stamp = msg.header.stamp
        except Exception as exc:
            self.get_logger().warn(f'RGB donusum hatasi: {exc}')

    def _depth_callback(self, msg: Image) -> None:
        try:
            if msg.encoding != '32FC1':
                self.get_logger().warn_once(f'Beklenmeyen derinlik encoding: {msg.encoding}')
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
            self.latest_depth = depth
            self.latest_depth_stamp = msg.header.stamp
        except Exception as exc:
            self.get_logger().warn(f'Derinlik donusum hatasi: {exc}')

    def _handle_set_mode(self, request: SetMode.Request, response: SetMode.Response) -> SetMode.Response:
        valid_modes = {0: 'IDLE', 1: 'GOREV_1', 2: 'GOREV_2', 3: 'GOREV_3', 4: 'BITIS'}
        if request.mode not in valid_modes:
            response.success = False
            response.message = f'Gecersiz mod: {request.mode}. Gecerli degerler: 0..4'
            return response

        self.set_parameters([rclpy.parameter.Parameter('active_mode', rclpy.Parameter.Type.INTEGER, request.mode)])
        response.success = True
        response.message = f'Mod {valid_modes[request.mode]} ({request.mode}) olarak ayarlandi.'
        self.get_logger().info(response.message)

        if request.mode == 4:
            self._close_video()
            self.create_timer(0.5, self._shutdown_node)

        return response
    
    def _close_video(self) -> None:
        if self.video_writer is not None:
            self.video_writer.release()
            self.video_writer = None
            print(f'[pontus_perception] Kamera kaydi kapatildi: {self.video_path}')

    def _shutdown_node(self) -> None:
        print('[pontus_perception] Gorevler tamamlandi, dugum kapatiliyor.')
        rclpy.shutdown()

    def _handle_set_target_color(
        self, request: SetTargetColor.Request, response: SetTargetColor.Response
    ) -> SetTargetColor.Response:
        color = request.color.strip().lower()
        supported = {'red', 'green', 'blue'}
        if color not in supported:
            response.success = False
            response.message = f'Desteklenmeyen renk: {request.color}. Gecerli renkler: red, green, blue'
            return response

        self.set_parameters([rclpy.parameter.Parameter('target_color', rclpy.Parameter.Type.STRING, color)])
        response.success = True
        response.message = f'Hedef renk "{color}" olarak ayarlandi.'
        self.get_logger().info(response.message)
        return response

    def _get_color_mask(self, hsv: np.ndarray, color_name: str) -> np.ndarray:
        kernel = np.ones((3, 3), np.uint8)
        if color_name == 'red':
            l1 = np.array(self.get_parameter('red_low1').value, dtype=np.uint8)
            h1 = np.array(self.get_parameter('red_high1').value, dtype=np.uint8)
            l2 = np.array(self.get_parameter('red_low2').value, dtype=np.uint8)
            h2 = np.array(self.get_parameter('red_high2').value, dtype=np.uint8)
            mask = cv2.bitwise_or(cv2.inRange(hsv, l1, h1), cv2.inRange(hsv, l2, h2))
        else:
            param_map = {
                'orange': ('orange_low', 'orange_high'),
                'yellow': ('yellow_low', 'yellow_high'),
                'green': ('green_low', 'green_high'),
                'blue': ('blue_low', 'blue_high'),
            }
            if color_name not in param_map:
                return np.zeros(hsv.shape[:2], dtype=np.uint8)
            low_key, high_key = param_map[color_name]
            low = np.array(self.get_parameter(low_key).value, dtype=np.uint8)
            high = np.array(self.get_parameter(high_key).value, dtype=np.uint8)
            mask = cv2.inRange(hsv, low, high)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
        return mask

    def _extract_valid_depths(self, depth_img: np.ndarray, mask: np.ndarray) -> np.ndarray:
        d_min = self.get_parameter('min_valid_depth').get_parameter_value().double_value
        d_max = self.get_parameter('max_valid_depth').get_parameter_value().double_value

        active = mask > 0
        if not np.any(active):
            return np.empty(0, dtype=np.float32)

        if depth_img.shape[:2] != mask.shape[:2]:
            depth_resized = cv2.resize(depth_img, (mask.shape[1], mask.shape[0]), interpolation=cv2.INTER_NEAREST)
        else:
            depth_resized = depth_img

        vals = depth_resized[active].astype(np.float32)
        valid = np.isfinite(vals) & (vals >= d_min) & (vals <= d_max)
        return vals[valid]

    def _extract_detections(
        self, hsv: np.ndarray, depth_img: np.ndarray, color_name: str, min_area: float
    ) -> list[tuple[float, float, float, tuple[int, int, int, int]]]:
        mask = self._get_color_mask(hsv, color_name)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        width = float(hsv.shape[1])
        detections: list[tuple[float, float, float, tuple[int, int, int, int]]] = []

        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < min_area:
                continue

            x, y, w, h = cv2.boundingRect(cnt)
            if w > width * 0.35 or (w > h * 1.5):
                continue
            sub_mask = np.zeros_like(mask)
            sub_mask[y : y + h, x : x + w] = mask[y : y + h, x : x + w]
            depths = self._extract_valid_depths(depth_img, sub_mask)
            if depths.size == 0:
                continue

            dist_m = float(np.median(depths))
            cx = x + w * 0.5
            cx_norm = ((cx / max(width, 1.0)) * 2.0) - 1.0
            detections.append((cx_norm, dist_m, area, (x, y, w, h)))

        return detections

    def _draw_detections(
        self,
        frame: np.ndarray,
        y_offset: int,
        color_name: str,
        detections: list[tuple[float, float, float, tuple[int, int, int, int]]],
    ) -> None:
        bgr = COLOR_BGR_MAP.get(color_name, (255, 255, 255))
        for cx_norm, dist_m, area, (x, y, w, h) in detections:
            y_abs = y + y_offset
            cv2.rectangle(frame, (x, y_abs), (x + w, y_abs + h), bgr, 2)
            label = f'{color_name.upper()} {dist_m:.1f}m | A:{int(area)} | x:{cx_norm:+.2f}'
            cv2.putText(
                frame,
                label,
                (x, max(y_abs - 6, 15)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                bgr,
                1,
                cv2.LINE_AA,
            )

    def _process_loop(self) -> None:
        if self.latest_rgb_bgr is None or self.latest_depth is None:
            return

        h_full, w_full = self.latest_rgb_bgr.shape[:2]
        self._init_video_writer(w_full, h_full)

        mode = self.get_parameter('active_mode').get_parameter_value().integer_value
        target_color = self.get_parameter('target_color').get_parameter_value().string_value.strip().lower()
        top_r = self.get_parameter('roi_top_ratio').get_parameter_value().double_value
        bot_r = self.get_parameter('roi_bottom_ratio').get_parameter_value().double_value
        min_area = self.get_parameter('min_contour_area').get_parameter_value().double_value

        y0 = max(0, min(h_full - 1, int(h_full * top_r)))
        y1 = max(y0 + 1, min(h_full, int(h_full * bot_r)))

        vis_frame = self.latest_rgb_bgr.copy()
        cv2.line(vis_frame, (0, y0), (w_full, y0), (180, 180, 180), 1)
        cv2.line(vis_frame, (0, y1), (w_full, y1), (180, 180, 180), 1)

        hud_text = f'MODE: {mode} | TARGET: {target_color.upper()} | {datetime.now().strftime("%H:%M:%S")}'
        cv2.putText(vis_frame, hud_text, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)

        if mode in (2, 3):
            rgb_roi = self.latest_rgb_bgr[y0:y1, :]
            depth_roi = self.latest_depth[y0:y1, :] if self.latest_depth.shape[:2] == (h_full, w_full) else self.latest_depth
            hsv = cv2.cvtColor(rgb_roi, cv2.COLOR_BGR2HSV)
            stamp = self.latest_rgb_stamp if self.latest_rgb_stamp is not None else self.get_clock().now().to_msg()

            if mode == 2:
                msg2 = MissionSecondPerception()
                msg2.header.stamp = stamp
                msg2.header.frame_id = 'wamv/zed_camera_link'
                msg2.right_orange_distance = -1.0
                msg2.left_orange_distance = -1.0
                msg2.closest_yellow_distance = -1.0
                msg2.is_yellow_on_right = False
                msg2.has_valid_data = False

                oranges = self._extract_detections(hsv, depth_roi, 'orange', min_area)
                self._draw_detections(vis_frame, y0, 'orange', oranges)

                left_dists = [d for cx, d, _, _ in oranges if cx < 0.0]
                right_dists = [d for cx, d, _, _ in oranges if cx >= 0.0]
                if left_dists:
                    msg2.left_orange_distance = min(left_dists)
                if right_dists:
                    msg2.right_orange_distance = min(right_dists)

                yellows = self._extract_detections(hsv, depth_roi, 'yellow', min_area)
                self._draw_detections(vis_frame, y0, 'yellow', yellows)

                if yellows:
                    closest_yellow = min(yellows, key=lambda item: item[1])
                    msg2.closest_yellow_distance = closest_yellow[1]
                    msg2.is_yellow_on_right = closest_yellow[0] >= 0.0

                msg2.has_valid_data = bool(left_dists or right_dists or yellows)
                self.pub_m2.publish(msg2)

            elif mode == 3:
                msg3 = MissionThirdPerception()
                msg3.header.stamp = stamp
                msg3.header.frame_id = 'wamv/zed_camera_link'
                msg3.target_detected = False
                msg3.target_error_x = 0.0
                msg3.target_distance = -1.0
                msg3.detected_color = target_color

                dets = self._extract_detections(hsv, depth_roi, target_color, min_area)
                self._draw_detections(vis_frame, y0, target_color, dets)

                if dets:
                    best = min(dets, key=lambda item: item[1])
                    msg3.target_detected = True
                    msg3.target_error_x = max(-1.0, min(1.0, best[0]))
                    msg3.target_distance = best[1]

                self.pub_m3.publish(msg3)

        if self.video_writer is not None:
            self.video_writer.write(vis_frame)

    def destroy_node(self) -> None:
        self._close_video()
        super().destroy_node()

def main(args=None) -> None:
    rclpy.init(args=args)
    node = PontusPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()