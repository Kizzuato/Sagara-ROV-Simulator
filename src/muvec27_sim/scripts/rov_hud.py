#!/usr/bin/env python3
"""
MUVEC27 Operator Dual-Camera HUD & Mission Assist.

Displays front and bottom camera streams side-by-side with alignment reticles,
live telemetry (depth, heading, hold modes, 3-axis gripper, floor/flare contact),
and real-time OpenCV QR code detection + snapshot capture ('S' key).
"""

import json
import math
import os
import time
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class RovHud(Node):
    def __init__(self):
        super().__init__('rov_hud')
        self.bridge = CvBridge()
        self.front_img = None
        self.bottom_img = None
        self.status = {}
        self.pos = (0.0, 0.0, 0.8)
        self.floor_contact = False
        self.flare_touched = False
        self.qr_detector = cv2.QRCodeDetector()
        self.last_qr_text = ''
        self.last_qr_check = 0.0
        self.snap_dir = os.path.expanduser('~/ros2_ws/snapshots')
        os.makedirs(self.snap_dir, exist_ok=True)

        self.create_subscription(Image, '/rov/front_cam/image_color', self._on_front, qos_profile_sensor_data)
        self.create_subscription(Image, '/rov/bottom_cam/image_color', self._on_bottom, qos_profile_sensor_data)
        self.create_subscription(String, '/rov/controller_status', self._on_status, 10)
        self.create_subscription(Odometry, '/rov/odom', self._on_odom, 10)

        self.create_timer(0.05, self._render_hud)  # 20 Hz UI refresh
        self.get_logger().info('MUVEC27 HUD started. Press S in HUD window to save snapshot.')

    def _on_front(self, msg: Image) -> None:
        self.front_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _on_bottom(self, msg: Image) -> None:
        self.bottom_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _on_status(self, msg: String) -> None:
        try:
            self.status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.pos = (p.x, p.y, p.z)
        self.floor_contact = (p.z + 0.145) >= 1.79
        if math.hypot(p.x - 3.5, p.y - 16.3) <= 0.32 and 0.35 <= p.z <= 1.75:
            self.flare_touched = True

    def _draw_reticle(self, img: np.ndarray, label: str) -> np.ndarray:
        out = img.copy()
        h, w = out.shape[:2]
        cx, cy = w // 2, h // 2
        cv2.line(out, (cx - 25, cy), (cx + 25, cy), (0, 255, 0), 1)
        cv2.line(out, (cx, cy - 25), (cx, cy + 25), (0, 255, 0), 1)
        cv2.circle(out, (cx, cy), 45, (0, 255, 0), 1)
        cv2.putText(out, label, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
        return out

    def _prepare_pane(self, img: np.ndarray | None, pane_w: int, pane_h: int, label: str) -> np.ndarray:
        if img is None:
            return np.zeros((pane_h, pane_w, 3), dtype=np.uint8)
        resized = img if (img.shape[1] == pane_w and img.shape[0] == pane_h) else cv2.resize(img, (pane_w, pane_h))
        return self._draw_reticle(resized, label)

    def _render_hud(self) -> None:
        pane_w, pane_h = 640, 360
        front = self._prepare_pane(self.front_img, pane_w, pane_h, 'FRONT CAM')
        bottom = self._prepare_pane(self.bottom_img, pane_w, pane_h, 'BOTTOM CAM')

        # Throttle QR detection to 2 Hz so UI rendering stays smooth
        now = time.time()
        if now - self.last_qr_check >= 0.5:
            self.last_qr_check = now
            for src in (self.bottom_img, self.front_img):
                if src is not None:
                    val, _, _ = self.qr_detector.detectAndDecode(src)
                    if val:
                        self.last_qr_text = val
                        break

        combined = np.hstack([front, bottom])
        bar = np.zeros((95, pane_w * 2, 3), dtype=np.uint8)

        d = self.status.get('depth', 0.0)
        td = self.status.get('target_depth', 0.0)
        dh = 'ON' if self.status.get('depth_hold', False) else 'OFF'
        yaw = self.status.get('yaw_deg', 0.0)
        tyaw = self.status.get('target_yaw_deg', 0.0)
        hh = 'ON' if self.status.get('heading_hold', False) else 'OFF'
        lights = 'ON' if self.status.get('lights', False) else 'OFF'

        line1 = (
            f'Depth: {d:.2f}m (tgt {td:.2f}m, Hold:{dh}) | '
            f'Heading: {yaw:.1f}deg (tgt {tyaw:.1f}deg, Hold:{hh}) | Lights: {lights}'
        )
        line2 = (
            f"Gripper 3-Axis -> Yaw: {self.status.get('arm_yaw', 0.0):.2f} rad | "
            f"Pitch: {self.status.get('arm_pitch', 0.0):.2f} rad | "
            f"Jaw: {self.status.get('gripper_jaw', 0.0):.2f} rad | Press [S] Snapshot"
        )
        cv2.putText(bar, line1, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (230, 230, 230), 1)
        cv2.putText(bar, line2, (14, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 220, 255), 1)

        alerts = [(f'Pos(NED): ({self.pos[0]:.2f}, {self.pos[1]:.2f}, {self.pos[2]:.2f})', (200, 200, 200))]
        if self.floor_contact:
            alerts.append(('FLOOR CONTACT!', (0, 0, 255)))
        if self.flare_touched:
            alerts.append(('FLARE TOUCHED (+10)!', (0, 255, 0)))
        if self.last_qr_text:
            alerts.append((f'QR: {self.last_qr_text}', (0, 255, 180)))

        x_off = 14
        for txt, col in alerts:
            cv2.putText(bar, txt, (x_off, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.60, col, 2)
            x_off += len(txt) * 12 + 25

        frame = np.vstack([combined, bar])
        cv2.imshow('MUVEC27 Operator HUD', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('s'):
            ts = int(time.time())
            if self.front_img is not None:
                cv2.imwrite(f'{self.snap_dir}/front_{ts}.png', self.front_img)
            if self.bottom_img is not None:
                cv2.imwrite(f'{self.snap_dir}/bottom_{ts}.png', self.bottom_img)
            self.get_logger().info(f'Saved snapshots to {self.snap_dir} (ts={ts})')


def main(args=None):
    rclpy.init(args=args)
    node = RovHud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
