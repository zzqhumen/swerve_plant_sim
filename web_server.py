#!/usr/bin/env python3
"""HTTP + polling JSON API for swerve sim visualization (no extra pip deps)."""

from __future__ import annotations

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState


MODULE_LABELS = ['FL', 'RL', 'RR', 'FR']
STEER_ANGLE_MIN_DEG = -360.0
STEER_ANGLE_MAX_DEG = 360.0


class SnapshotStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._data: Dict[str, Any] = {
            'cmd_vel': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
            'body_twist': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
            'chassis': {'length_m': 0.815, 'width_m': 0.680},
            'modules': [
                {
                    'label': label,
                    'steer_cmd_deg': 0.0,
                    'steer_fb_deg': 0.0,
                    'steer_display_deg': 0.0,
                    'drive_cmd_rpm': 0.0,
                    'drive_fb_rpm': 0.0,
                }
                for label in MODULE_LABELS
            ],
            'module_geometry': {
                'wheel_radius': 0.075,
                'module_center_distances': [0.5307130] * 4,
                'module_azimuths': [
                    0.6953414124, 2.4462512412, -2.4462512412, -0.6953414124
                ],
            },
            'desired_heading_deg': None,
        }

    def update(self, **kwargs: Any) -> None:
        with self._lock:
            self._data.update(kwargs)

    def get(self) -> Dict[str, Any]:
        with self._lock:
            payload = json.loads(json.dumps(self._data))
        payload['t'] = time.time()
        return payload


class PlantWebServer(Node):
    def __init__(self, store: SnapshotStore, web_root: Path) -> None:
        super().__init__('swerve_plant_web')
        self.store = store
        self.web_root = web_root

        self.declare_parameter('joint_state_topic', '/sim/joint_states')
        self.declare_parameter('joint_command_topic', '/sim/joint_commands')
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('body_twist_topic', 'chassis/body_twist')
        self.declare_parameter('steering_joints', ['steel1', 'steel2', 'steel3', 'steel4'])
        self.declare_parameter('drive_joints', ['wheel1', 'wheel2', 'wheel3', 'wheel4'])
        self.declare_parameter('steering_feedback_scale', 0.017453292519943295)
        self.declare_parameter('steering_limit_min_deg', [-180.0] * 4)
        self.declare_parameter('steering_limit_max_deg', [180.0] * 4)
        self.declare_parameter('wheel_radius', 0.075)
        self.declare_parameter('module_center_distances', [0.5307130] * 4)
        self.declare_parameter('module_azimuths', [
            0.6953414124, 2.4462512412, -2.4462512412, -0.6953414124
        ])
        self.declare_parameter('chassis_length_m', 0.815)
        self.declare_parameter('chassis_width_m', 0.680)
        self.declare_parameter('drive_direction_signs', [-1.0, -1.0, 1.0, 1.0])
        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 8765)

        js_topic = self.get_parameter('joint_state_topic').value
        cmd_topic = self.get_parameter('joint_command_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        body_twist_topic = self.get_parameter('body_twist_topic').value

        self.steering_joints: List[str] = list(self.get_parameter('steering_joints').value)
        self.drive_joints: List[str] = list(self.get_parameter('drive_joints').value)
        self.steer_scale = float(self.get_parameter('steering_feedback_scale').value)
        self.limit_min = list(self.get_parameter('steering_limit_min_deg').value)
        self.limit_max = list(self.get_parameter('steering_limit_max_deg').value)
        self.module_geometry = {
            'wheel_radius': float(self.get_parameter('wheel_radius').value),
            'module_center_distances': list(self.get_parameter('module_center_distances').value),
            'module_azimuths': list(self.get_parameter('module_azimuths').value),
        }
        self.chassis = {
            'length_m': float(self.get_parameter('chassis_length_m').value),
            'width_m': float(self.get_parameter('chassis_width_m').value),
        }
        signs = list(self.get_parameter('drive_direction_signs').value)
        if len(signs) != 4:
            self.get_logger().warn(
                f'drive_direction_signs length {len(signs)} != 4, padding with 1.0'
            )
        self.drive_direction_signs = [
            float(signs[i]) if i < len(signs) else 1.0 for i in range(4)
        ]

        self.steer_cmd = [0.0, 0.0, 0.0, 0.0]
        self.steer_fb = [0.0, 0.0, 0.0, 0.0]
        self.steer_min_deg: List[float | None] = [None, None, None, None]
        self.steer_max_deg: List[float | None] = [None, None, None, None]
        self.drive_cmd = [0.0, 0.0, 0.0, 0.0]
        self.drive_fb = [0.0, 0.0, 0.0, 0.0]
        self.cmd_vel = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self.body_twist = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}

        self.create_subscription(JointState, js_topic, self._on_joint_state, 10)
        self.create_subscription(JointState, cmd_topic, self._on_joint_command, 10)
        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
        self.create_subscription(TwistStamped, body_twist_topic, self._on_body_twist, 10)
        self.create_timer(0.1, self._publish_snapshot)

        self.web_host = str(self.get_parameter('web_host').value)
        self.web_port = int(self.get_parameter('web_port').value)

    def _kin_rad(self, hw_deg: float) -> float:
        return hw_deg * self.steer_scale

    def _display_deg(self, hw_deg: float) -> float:
        # joint position 已是硬件 °；scale=π/180 时 kin(rad)=hw_deg*scale，显示 θ°=degrees(kin)
        return math.degrees(self._kin_rad(hw_deg))

    def _clamp_steer_deg(self, deg: float) -> float:
        return max(STEER_ANGLE_MIN_DEG, min(STEER_ANGLE_MAX_DEG, deg))

    def _update_steer_extrema(self) -> None:
        for i in range(4):
            deg = self.steer_fb[i]
            if not math.isfinite(deg):
                continue
            deg = self._clamp_steer_deg(deg)
            if self.steer_min_deg[i] is None:
                self.steer_min_deg[i] = deg
                self.steer_max_deg[i] = deg
            else:
                self.steer_min_deg[i] = max(
                    STEER_ANGLE_MIN_DEG,
                    min(self.steer_min_deg[i], deg),
                )
                self.steer_max_deg[i] = min(
                    STEER_ANGLE_MAX_DEG,
                    max(self.steer_max_deg[i], deg),
                )

    def reset_steer_extrema(self) -> None:
        self.steer_min_deg = [None, None, None, None]
        self.steer_max_deg = [None, None, None, None]

    def _drive_dir_sign(self, index: int) -> float:
        return self.drive_direction_signs[index]

    def _drive_kin_rpm(self, index: int, motor_rpm: float) -> float:
        if not math.isfinite(motor_rpm):
            return 0.0
        return motor_rpm * self._drive_dir_sign(index)

    def _apply_joint_state(self, msg: JointState, steer: List[float], drive: List[float]) -> None:
        for idx, name in enumerate(msg.name):
            if name in self.steering_joints:
                joint_idx = self.steering_joints.index(name)
                if idx < len(msg.position) and math.isfinite(msg.position[idx]):
                    steer[joint_idx] = msg.position[idx]
            if name in self.drive_joints:
                joint_idx = self.drive_joints.index(name)
                if idx < len(msg.velocity) and math.isfinite(msg.velocity[idx]):
                    drive[joint_idx] = msg.velocity[idx]

    def _on_joint_state(self, msg: JointState) -> None:
        self._apply_joint_state(msg, self.steer_fb, self.drive_fb)
        self._update_steer_extrema()

    def _on_joint_command(self, msg: JointState) -> None:
        for idx, name in enumerate(msg.name):
            if name in self.steering_joints:
                joint_idx = self.steering_joints.index(name)
                if idx < len(msg.position) and math.isfinite(msg.position[idx]):
                    self.steer_cmd[joint_idx] = msg.position[idx]
            if name in self.drive_joints:
                joint_idx = self.drive_joints.index(name)
                if idx < len(msg.velocity) and math.isfinite(msg.velocity[idx]):
                    self.drive_cmd[joint_idx] = msg.velocity[idx]

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel = {'vx': msg.linear.x, 'vy': msg.linear.y, 'wz': msg.angular.z}

    def _on_body_twist(self, msg: TwistStamped) -> None:
        self.body_twist = {
            'vx': msg.twist.linear.x,
            'vy': msg.twist.linear.y,
            'wz': msg.twist.angular.z,
        }

    def _publish_snapshot(self) -> None:
        vx = self.cmd_vel['vx']
        vy = self.cmd_vel['vy']
        desired_heading = math.degrees(math.atan2(vy, vx)) if abs(vx) + abs(vy) > 1e-6 else None

        modules = []
        for i, label in enumerate(MODULE_LABELS):
            min_deg = self.steer_min_deg[i]
            max_deg = self.steer_max_deg[i]
            fb_deg = (
                self._clamp_steer_deg(self.steer_fb[i])
                if math.isfinite(self.steer_fb[i])
                else None
            )
            kin_cmd = self._drive_kin_rpm(i, self.drive_cmd[i])
            kin_fb = self._drive_kin_rpm(i, self.drive_fb[i])
            modules.append({
                'label': label,
                'steer_cmd_deg': self.steer_cmd[i],
                'steer_fb_deg': self.steer_fb[i],
                'steer_display_deg': self._display_deg(self.steer_fb[i]),
                'steer_fb_clamped_deg': fb_deg,
                'steer_min_deg': min_deg,
                'steer_max_deg': max_deg,
                'drive_motor_rpm': self.drive_cmd[i],
                'drive_motor_fb_rpm': self.drive_fb[i],
                'drive_cmd_rpm': kin_cmd,
                'drive_fb_rpm': kin_fb,
                'drive_direction_sign': self._drive_dir_sign(i),
                'limit_min_display': self.limit_min[i],
                'limit_max_display': self.limit_max[i],
            })

        self.store.update(
            cmd_vel=dict(self.cmd_vel),
            body_twist=dict(self.body_twist),
            chassis=dict(self.chassis),
            module_geometry=dict(self.module_geometry),
            drive_direction_signs=list(self.drive_direction_signs),
            modules=modules,
            desired_heading_deg=desired_heading,
        )


def _make_handler(store: SnapshotStore, web_root: Path, node: PlantWebServer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:  # noqa: A003
            return

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split('?', 1)[0]
            try:
                if path in ('/', '/index.html'):
                    content = (web_root / 'index.html').read_bytes()
                    self._respond(200, 'text/html; charset=utf-8', content)
                    return
                if path == '/app.js':
                    content = (web_root / 'app.js').read_bytes()
                    self._respond(200, 'application/javascript; charset=utf-8', content)
                    return
                if path == '/style.css':
                    content = (web_root / 'style.css').read_bytes()
                    self._respond(200, 'text/css; charset=utf-8', content)
                    return
                if path == '/api/state':
                    payload = json.dumps(store.get()).encode('utf-8')
                    self._respond(200, 'application/json; charset=utf-8', payload)
                    return
            except FileNotFoundError:
                self._respond(500, 'text/plain; charset=utf-8', b'web assets missing')
                return
            self._respond(404, 'text/plain; charset=utf-8', b'Not found')

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split('?', 1)[0]
            if path == '/api/reset_steer_range':
                node.reset_steer_extrema()
                self._respond(200, 'application/json; charset=utf-8', b'{"ok":true}')
                return
            self._respond(404, 'text/plain; charset=utf-8', b'Not found')

        def _respond(self, code: int, content_type: str, body: bytes) -> None:
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

    return Handler


def _resolve_web_root() -> Path:
    share = Path(get_package_share_directory('swerve_plant'))
    web_root = share / 'web'
    if not web_root.is_dir():
        raise RuntimeError(f'web assets not found at {web_root}')
    return web_root


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


def _start_http_server(node: PlantWebServer, handler) -> ReusableThreadingHTTPServer:
    try:
        httpd = ReusableThreadingHTTPServer((node.web_host, node.web_port), handler)
    except OSError as exc:
        node.get_logger().error(
            f'Cannot bind web UI on {node.web_host}:{node.web_port}: {exc}. '
            f'Port may be in use by a previous plant_web_server. '
            f'Try: pkill -f plant_web_server  OR  ros2 launch ... web_port:=8766'
        )
        raise SystemExit(1) from exc
    return httpd


def main(args=None) -> None:
    rclpy.init(args=args)
    store = SnapshotStore()
    web_root = _resolve_web_root()
    node = PlantWebServer(store, web_root)

    handler = _make_handler(store, web_root, node)
    httpd = _start_http_server(node, handler)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    node.get_logger().info(
        f'Plant web UI: http://127.0.0.1:{node.web_port}/  (bind {node.web_host})'
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
