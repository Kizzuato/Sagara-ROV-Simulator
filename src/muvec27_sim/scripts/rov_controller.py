#!/usr/bin/env python3
"""
MUVEC27 ROS 2 ROV Controller Node.

Bridges gamepad (/joy) and optional /cmd_vel inputs to Stonefish thrusters,
3-axis gripper servos, and front/bottom illumination lights, using the 4-DOF
PID (heading hold + depth hold) and yaw-prioritized thruster allocation from
muvec27_sim.py.
"""

import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, FluidPressure, JointState, Joy
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class PID:
    def __init__(self, kp: float, ki: float, kd: float, out_lim: float, i_lim: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_lim = out_lim
        self.i_lim = i_lim
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def step(self, error: float, rate: float, dt: float) -> float:
        self.integral = float(np.clip(self.integral + error * dt, -self.i_lim, self.i_lim))
        output = self.kp * error + self.ki * self.integral - self.kd * rate
        return float(np.clip(output, -self.out_lim, self.out_lim))


class RovController(Node):
    def __init__(self):
        super().__init__('rov_controller')

        # Declare parameters
        self.declare_parameter('robot_name', 'MUVEC27')
        self.declare_parameter('water_density', 997.0)
        self.declare_parameter('tmax', 20.0)
        self.declare_parameter('arm_length', 0.15)
        self.declare_parameter('net_buoy_n', 2.0)
        self.declare_parameter('deadband', 0.08)

        self.robot_name = self.get_parameter('robot_name').value
        self.rho = float(self.get_parameter('water_density').value)
        self.tmax = float(self.get_parameter('tmax').value)
        self.arm_l = float(self.get_parameter('arm_length').value)
        self.net_buoy = float(self.get_parameter('net_buoy_n').value)
        self.deadband = float(self.get_parameter('deadband').value)

        # Thruster allocation matrix B for Stonefish NED order:
        # [ThrusterFR, ThrusterFL, ThrusterRR, ThrusterRL]
        c = math.sqrt(0.5)
        l = self.arm_l
        self.B = np.array([
            [c, c, c, c],                 # Fx (+forward)
            [-c, c, c, -c],               # Fy (+right)
            [-2 * l * c, 2 * l * c, -2 * l * c, 2 * l * c],  # Mz (+clockwise yaw)
        ])
        self.Bpinv = np.linalg.pinv(self.B)

        # Controllers (tuned around muvec27_sim.py baseline)
        self.head_pid = PID(kp=3.5, ki=0.3, kd=1.2, out_lim=10.0, i_lim=3.0)
        self.depth_pid = PID(kp=40.0, ki=8.0, kd=26.0, out_lim=30.0, i_lim=3.0)
        self.max_surge_force = 32.0
        self.max_sway_force = 28.0
        self.max_manual_yaw_torque = 6.0
        self.max_manual_heave_force = 24.0

        # State
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.depth = 0.8
        self.prev_depth = 0.8
        self.depth_rate = 0.0
        self.imu_ready = False
        self.pressure_ready = False

        self.depth_hold = True
        self.heading_hold = True
        self.target_depth = 0.8
        self.target_yaw = 0.0
        self.lights_on = True

        # Gripper 3-axis state [arm_yaw, arm_pitch, gripper_jaw]
        self.arm_yaw = 0.0
        self.arm_pitch = 0.15
        self.gripper_jaw = -0.60

        # Command state from gamepad or cmd_vel
        self.cmd_surge = 0.0
        self.cmd_sway = 0.0
        self.cmd_yaw = 0.0
        self.cmd_heave = 0.0
        self.cmd_arm_yaw = 0.0
        self.cmd_arm_pitch = 0.0
        self.cmd_jaw = 0.0
        self.prev_buttons = []
        self.last_joy_time = self.get_clock().now()
        self.last_cmd_vel_time = self.get_clock().now()

        # Publishers & Subscribers
        self.thruster_pub = self.create_publisher(Float64MultiArray, '/rov/thruster_setpoints', 10)
        self.servo_pub = self.create_publisher(JointState, '/rov/servo_setpoints', 10)
        self.status_pub = self.create_publisher(String, '/rov/controller_status', 10)

        self.create_subscription(Imu, '/rov/imu', self._on_imu, 20)
        self.create_subscription(FluidPressure, '/rov/pressure', self._on_pressure, 20)
        self.create_subscription(Joy, '/joy', self._on_joy, 20)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        # Light service clients
        self.front_light_cli = self.create_client(SetBool, '/rov/front_light/set_enabled')
        self.bottom_light_cli = self.create_client(SetBool, '/rov/bottom_light/set_enabled')

        self.dt = 0.02  # 50 Hz
        self.create_timer(self.dt, self._control_loop)
        self.get_logger().info(
            'MUVEC27 controller started (Depth Hold: ON, Heading Hold: ON). '
            'Gamepad: LS=Surge/Sway, RS=Yaw/Heave, DPad=Arm Yaw/Pitch, LB/RB=Gripper, '
            'A=DepthHold, B=HeadingHold, X=180deg, Y=Ascend, Start=Lights, Back=ResetArm'
        )

    def _apply_deadband(self, val: float) -> float:
        if abs(val) < self.deadband:
            return 0.0
        return float(np.sign(val) * (abs(val) - self.deadband) / (1.0 - self.deadband))

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.yaw_rate = msg.angular_velocity.z
        if not self.imu_ready:
            self.target_yaw = self.yaw
            self.imu_ready = True

    def _on_pressure(self, msg: FluidPressure) -> None:
        new_depth = max(0.0, msg.fluid_pressure / (self.rho * 9.80665))
        self.depth_rate = (new_depth - self.prev_depth) / max(self.dt, 1e-3)
        self.prev_depth = new_depth
        self.depth = new_depth
        if not self.pressure_ready:
            self.target_depth = max(0.2, min(1.5, new_depth))
            self.pressure_ready = True

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.last_cmd_vel_time = self.get_clock().now()
        # Only apply /cmd_vel if gamepad wasn't used in the last 0.5 s
        if (self.last_cmd_vel_time - self.last_joy_time).nanoseconds > 5e8:
            self.cmd_surge = float(np.clip(msg.linear.x, -1.0, 1.0))
            self.cmd_sway = float(np.clip(-msg.linear.y, -1.0, 1.0))
            self.cmd_heave = float(np.clip(-msg.linear.z, -1.0, 1.0))
            self.cmd_yaw = float(np.clip(-msg.angular.z, -1.0, 1.0))

    def _on_joy(self, msg: Joy) -> None:
        self.last_joy_time = self.get_clock().now()
        axes = msg.axes
        btns = msg.buttons

        def axis(idx: int, default: float = 0.0) -> float:
            return float(axes[idx]) if idx < len(axes) else default

        def rising_edge(idx: int) -> bool:
            if idx >= len(btns):
                return False
            prev = self.prev_buttons[idx] if idx < len(self.prev_buttons) else 0
            return btns[idx] == 1 and prev == 0

        # Standard Linux XInput layout
        self.cmd_surge = self._apply_deadband(axis(1))
        self.cmd_sway = self._apply_deadband(-axis(0))

        # Support 4-axis or 6+ axis gamepads for right stick
        yaw_idx = 3 if len(axes) >= 5 else 2
        heave_idx = 4 if len(axes) >= 5 else 3
        self.cmd_yaw = self._apply_deadband(-axis(yaw_idx))
        self.cmd_heave = self._apply_deadband(-axis(heave_idx))  # stick up (+1) -> heave -1 (ascend)

        # D-Pad (axes 6, 7) for Gripper Axis 1 (Yaw) & Axis 2 (Pitch)
        self.cmd_arm_yaw = self._apply_deadband(-axis(6)) if len(axes) > 6 else 0.0
        self.cmd_arm_pitch = self._apply_deadband(-axis(7)) if len(axes) > 7 else 0.0

        # LB (4) = open jaw (-), RB (5) = close jaw (+)
        lb = btns[4] if len(btns) > 4 else 0
        rb = btns[5] if len(btns) > 5 else 0
        self.cmd_jaw = float(rb - lb)

        if rising_edge(0):  # A: Depth Hold
            self.depth_hold = not self.depth_hold
            self.target_depth = self.depth
            self.depth_pid.reset()
        if rising_edge(1):  # B: Heading Hold
            self.heading_hold = not self.heading_hold
            self.target_yaw = self.yaw
            self.head_pid.reset()
        if rising_edge(2):  # X: 180-deg turnaround macro
            self.heading_hold = True
            self.target_yaw = wrap_angle(self.target_yaw + math.pi)
        if rising_edge(3):  # Y: Fast ascend away from pool floor
            self.depth_hold = True
            self.target_depth = max(0.35, self.depth - 0.45)
        if rising_edge(6):  # Back: Reset gripper
            self.arm_yaw = 0.0
            self.arm_pitch = 0.15
            self.gripper_jaw = -0.60
        if rising_edge(7):  # Start: Toggle lights
            self.lights_on = not self.lights_on
            self._set_lights(self.lights_on)

        self.prev_buttons = list(btns)

    def _set_lights(self, enabled: bool) -> None:
        req = SetBool.Request()
        req.data = enabled
        for cli in (self.front_light_cli, self.bottom_light_cli):
            if cli.service_is_ready():
                cli.call_async(req)

    def _allocate_thrusters(self, fx: float, fy: float, mz: float, fz_down: float) -> np.ndarray:
        """Yaw-prioritized thruster allocation (returns thrust in Newtons for SimpleThruster)."""
        tm = self.tmax
        t_yaw = self.Bpinv @ np.array([0.0, 0.0, mz])
        t_tr = self.Bpinv @ np.array([fx, fy, 0.0])

        k = 1.0
        for _ in range(20):
            t_h = t_yaw + k * t_tr
            if np.max(np.abs(t_h)) <= tm:
                break
            k *= 0.9
        t_h = np.clip(t_yaw + k * t_tr, -tm, tm)

        # Vertical thrusters push UP (+Z_ned negative) when positive setpoint
        t_v = np.clip(np.array([-fz_down / 2.0, -fz_down / 2.0]), -tm, tm)
        return np.concatenate([t_h, t_v])

    def _control_loop(self) -> None:
        # 1. Translational & yaw forces
        fx = self.cmd_surge * self.max_surge_force
        fy = self.cmd_sway * self.max_sway_force

        if self.heading_hold and self.imu_ready:
            if abs(self.cmd_yaw) > 0.0:
                self.target_yaw = wrap_angle(self.target_yaw + self.cmd_yaw * 1.4 * self.dt)
            mz = self.head_pid.step(wrap_angle(self.target_yaw - self.yaw), self.yaw_rate, self.dt)
        else:
            mz = self.cmd_yaw * self.max_manual_yaw_torque

        if self.depth_hold and self.pressure_ready:
            if abs(self.cmd_heave) > 0.0:
                self.target_depth = float(np.clip(self.target_depth + self.cmd_heave * 0.45 * self.dt, 0.15, 1.65))
            fz_down = self.depth_pid.step(self.target_depth - self.depth, self.depth_rate, self.dt) + self.net_buoy
        else:
            fz_down = self.cmd_heave * self.max_manual_heave_force + self.net_buoy

        setpoints = self._allocate_thrusters(fx, fy, mz, fz_down)
        thr_msg = Float64MultiArray()
        thr_msg.data = [float(x) for x in setpoints]
        self.thruster_pub.publish(thr_msg)

        # 2. 3-axis gripper servo integration
        self.arm_yaw = float(np.clip(self.arm_yaw + self.cmd_arm_yaw * 0.9 * self.dt, -0.70, 0.70))
        self.arm_pitch = float(np.clip(self.arm_pitch + self.cmd_arm_pitch * 0.9 * self.dt, -0.40, 1.15))
        self.gripper_jaw = float(np.clip(self.gripper_jaw + self.cmd_jaw * 1.2 * self.dt, -0.85, 0.30))

        srv_msg = JointState()
        srv_msg.header.stamp = self.get_clock().now().to_msg()
        srv_msg.name = [
            f'{self.robot_name}/arm_yaw',
            f'{self.robot_name}/arm_pitch',
            f'{self.robot_name}/gripper_jaw',
        ]
        srv_msg.position = [self.arm_yaw, self.arm_pitch, self.gripper_jaw]
        self.servo_pub.publish(srv_msg)

        # 3. Controller telemetry status for HUD
        status = String()
        status.data = json.dumps({
            'depth': round(self.depth, 3),
            'target_depth': round(self.target_depth, 3),
            'depth_hold': self.depth_hold,
            'yaw_deg': round(math.degrees(self.yaw), 1),
            'target_yaw_deg': round(math.degrees(self.target_yaw), 1),
            'heading_hold': self.heading_hold,
            'lights': self.lights_on,
            'arm_yaw': round(self.arm_yaw, 2),
            'arm_pitch': round(self.arm_pitch, 2),
            'gripper_jaw': round(self.gripper_jaw, 2),
        })
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = RovController()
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
