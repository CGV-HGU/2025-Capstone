#!/usr/bin/env python3
import json
import math
import os
import shlex
import sys
import time
import argparse


def _ensure_ros2_env():
    """Auto-source ROS 2 Humble and workspace setup if invoked without sourced env."""
    try:
        import rclpy  # noqa: F401
        return
    except ImportError:
        if os.environ.get("_ROS2_ENV_SOURCED") == "1":
            raise
    ws_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    setup_cmds = ["source /opt/ros/humble/setup.bash"]
    ws_setup = os.path.join(ws_dir, "install", "setup.bash")
    if os.path.isfile(ws_setup):
        setup_cmds.append(f"source {shlex.quote(ws_setup)}")
    cmd = " && ".join(setup_cmds) + " && exec " + " ".join(
        shlex.quote(a) for a in [sys.executable, os.path.abspath(__file__), *sys.argv[1:]]
    )
    env = os.environ.copy()
    env["_ROS2_ENV_SOURCED"] = "1"
    os.execvpe("bash", ["bash", "-c", cmd], env)


_ensure_ros2_env()

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

class AvoidanceGoalSender(Node):
    def __init__(self, rel_x=10.0, rel_y=0.0, rel_yaw_deg=0.0, timeout_sec=60.0, out_json=None, trial_id=None):
        super().__init__('avoidance_goal_sender')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.done = False
        self.cancel_future = None
        self.rel_x = rel_x
        self.rel_y = rel_y
        self.rel_yaw_rad = math.radians(rel_yaw_deg)
        self.timeout_sec = timeout_sec
        self.out_json = out_json
        self.trial_id = trial_id
        self.timeout_timer = None
        self.goal_handle = None
        self.goal_accepted_time_ns = None
        self.result_or_cancel_time_ns = None
        self.goal_end_event = None

        # 순수 주행 정밀 측정을 위한 변수
        self.t_script_start = time.time()
        self.t_motion_start = None
        self.t_motion_end = None
        self.motion_started = False
        self.motion_ended = False
        self.start_pose = None
        self.max_x = 0.0
        self.max_y_deviation = 0.0
        self.max_v = 0.0
        self.max_w = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def initialize_and_send_goal(self):
        # 1) Publish initial pose to map (0, 0, 0)
        self.get_logger().info('Checking robot pose initialization...')
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
        init_msg.header.stamp = self.get_clock().now().to_msg()
        init_msg.pose.pose.position.x = 0.0
        init_msg.pose.pose.position.y = 0.0
        init_msg.pose.pose.orientation.w = 1.0
        init_msg.pose.covariance[0] = 0.25
        init_msg.pose.covariance[7] = 0.25
        init_msg.pose.covariance[35] = 0.06

        for _ in range(3):
            self.init_pose_pub.publish(init_msg)
            rclpy.spin_once(self, timeout_sec=0.1)

        # 2) Wait for action server
        self.get_logger().info('Waiting for /navigate_to_pose action server...')
        t_start = time.time()
        while not self._action_client.wait_for_server(timeout_sec=0.5):
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.time() - t_start > 10.0:
                self.get_logger().error('Nav2 Action server not available. Is navigation2 running?')
                return False

        # 3) Spin to fill TF buffer
        t_start = time.time()
        while time.time() - t_start < 1.0:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Current robot pose lookup
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link',
                rclpy.time.Time()
            )
            cur_x = t.transform.translation.x
            cur_y = t.transform.translation.y
            qx = t.transform.rotation.x
            qy = t.transform.rotation.y
            qz = t.transform.rotation.z
            qw = t.transform.rotation.w
            siny_cosp = 2 * (qw * qz + qx * qy)
            cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            self.get_logger().info(f'Current robot pose: x={cur_x:.2f}, y={cur_y:.2f}, yaw={math.degrees(yaw):.1f} deg')
        except Exception as e:
            self.get_logger().warn(f'TF lookup: {e}, using origin (0, 0).')
            cur_x, cur_y, yaw = 0.0, 0.0, 0.0

        # Relative transformation to map frame
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        target_x = cur_x + self.rel_x * cos_yaw - self.rel_y * sin_yaw
        target_y = cur_y + self.rel_x * sin_yaw + self.rel_y * cos_yaw
        target_yaw = yaw + self.rel_yaw_rad

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = target_x
        goal_msg.pose.pose.position.y = target_y
        goal_msg.pose.pose.position.z = 0.0

        goal_msg.pose.pose.orientation.z = math.sin(target_yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(target_yaw / 2.0)

        self.get_logger().info(
            f'Sending Nav2 Goal: Relative (dx={self.rel_x:.2f}m, dy={self.rel_y:.2f}m, d_yaw={math.degrees(self.rel_yaw_rad):.1f} deg) '
            f'-> Target Map Pose (x={target_x:.2f}, y={target_y:.2f}, yaw={math.degrees(target_yaw):.1f} deg)'
        )

        send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)
        return True

    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = abs(msg.twist.twist.angular.z)
        v = math.sqrt(vx * vx + vy * vy)

        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y

        if self.start_pose is None:
            self.start_pose = (px, py)

        dx = px - self.start_pose[0]
        dy = abs(py - self.start_pose[1])
        dist_from_start = math.sqrt(dx * dx + dy * dy)

        # 실제 바퀴가 구르기 시작한 순간(v > 0.02 m/s 또는 이동 3cm 이상)을 정밀 포착
        if (not self.motion_started and not self.motion_ended and self.goal_handle is not None
                and (v > 0.02 or dist_from_start > 0.03)):
            self.motion_started = True
            self.t_motion_start = time.time()
            self.get_logger().info('🚀 로봇 실제 주행 시작 감지! [순수 주행 시간 정밀 타이머 START]')

        if self.motion_started and not self.motion_ended:
            self.max_v = max(self.max_v, v)
            self.max_w = max(self.max_w, wz)
            self.max_x = max(self.max_x, dx)
            self.max_y_deviation = max(self.max_y_deviation, dy)

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if self.motion_ended:
            if self.goal_handle.accepted and self.cancel_future is None:
                self.cancel_future = self.goal_handle.cancel_goal_async()
            return
        if not self.goal_handle.accepted:
            self.get_logger().error('Goal rejected by Nav2. Please ensure Nav2 lifecycle is active.')
            self.record_terminal_event("goal_rejected")
            self.print_summary(outcome_str="Nav2 goal rejected", nav_status="REJECTED")
            return

        self.goal_accepted_time_ns = self.get_clock().now().nanoseconds
        if self.timeout_sec > 0:
            self.get_logger().info(f'Goal accepted! Navigation timeout: {self.timeout_sec:.1f}s.')
            self.timeout_timer = self.create_timer(self.timeout_sec, self.timeout_callback)
        else:
            self.get_logger().info('Goal accepted! No overall navigation timeout.')
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def record_terminal_event(self, event):
        if self.motion_ended:
            return False
        self.motion_ended = True
        self.t_motion_end = time.time()
        self.result_or_cancel_time_ns = self.get_clock().now().nanoseconds
        self.goal_end_event = event
        self.done = True
        return True

    def timeout_callback(self):
        if not self.record_terminal_event("timeout"):
            return
        self.get_logger().error(f'Navigation TIMED OUT after {self.timeout_sec:.1f}s! Robot stuck or unable to reach goal.')
        if self.timeout_timer:
            self.timeout_timer.cancel()
        if self.goal_handle:
            self.get_logger().info('Canceling active goal and awaiting Nav2 acknowledgment...')
            self.cancel_future = self.goal_handle.cancel_goal_async()
        self.print_summary(outcome_str=f"❌ 타임아웃 중도 정지 ({self.timeout_sec:.1f}s 초과)", nav_status="TIMEOUT")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        dist_remain = feedback.distance_remaining
        self.get_logger().info(f'Distance remaining: {dist_remain:.2f}m', throttle_duration_sec=1.0)

    def get_result_callback(self, future):
        if not self.record_terminal_event("nav2_result"):
            return
        if self.timeout_timer:
            self.timeout_timer.cancel()
        status = future.result().status
        if status == 4:
            outcome_str = "✅ 목표 도달 완주 성공 (SUCCESS)"
            nav_status = "SUCCEEDED"
        else:
            outcome_str = f"⚠️ 중도 종료 (Nav2 Status: {status})"
            nav_status = f"STATUS_{status}"
        self.print_summary(outcome_str=outcome_str, nav_status=nav_status)

    def finish_and_stop(self, interrupted=False):
        if self.timeout_timer:
            self.timeout_timer.cancel()
        interrupted_now = interrupted and self.record_terminal_event("operator_interrupt")
        if interrupted_now and self.goal_handle is not None and self.goal_handle.accepted and self.cancel_future is None:
            self.get_logger().warn('Interrupted — canceling active Nav2 goal...')
            self.cancel_future = self.goal_handle.cancel_goal_async()

        if self.cancel_future is not None:
            deadline = time.time() + 2.0
            while rclpy.ok() and not self.cancel_future.done() and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

        stop_twist = Twist()
        for _ in range(5):
            if not rclpy.ok():
                break
            self.cmd_pub.publish(stop_twist)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.03)

        if interrupted_now:
            self.print_summary(outcome_str="🛑 사용자 중단 (CANCELED)", nav_status="CANCELED")

    def print_summary(self, outcome_str="", nav_status="UNKNOWN"):
        pure_duration = (self.t_motion_end - self.t_motion_start) if (self.t_motion_start and self.t_motion_end) else 0.0
        init_delay = (self.t_motion_start - self.t_script_start) if (self.t_script_start and self.t_motion_start) else 0.0
        total_duration = (self.t_motion_end - self.t_script_start) if self.t_motion_end else 0.0

        print("\n" + "=" * 65)
        print("🏁 [주행 완료 - 순수 주행 정밀 실측 결과 (Pure Motion Report)]")
        print("=" * 65)
        print(f"⏱️  순수 주행 시간 (Pure Motion Time) : {pure_duration:.2f} 초 (준비 대기 {init_delay:.2f}초 제외)")
        print(f"📏  전진 주행 거리 (Travel X)         : {self.max_x:.2f} m")
        print(f"↔️  최대 회피 이탈폭 (Max Lateral Y)  : {self.max_y_deviation:.3f} m")
        print(f"🏎️  최고 선속도 (Max Linear Speed)   : {self.max_v:.2f} m/s (설정 0.30 m/s)")
        print(f"🔄  최고 각속도 (Max Angular Speed)  : {self.max_w:.3f} rad/s")
        print(f"📌  최종 판정 (Navigation Outcome)   : {outcome_str}")
        print("=" * 65 + "\n")

        if self.out_json:
            os.makedirs(os.path.dirname(os.path.abspath(self.out_json)), exist_ok=True)
            payload = {
                "trial_id": self.trial_id,
                "nav_status": nav_status,
                "outcome": outcome_str,
                "goal_accepted_time_ns": self.goal_accepted_time_ns,
                "result_or_cancel_time_ns": self.result_or_cancel_time_ns,
                "goal_end_event": self.goal_end_event,
                "goal_rel_x_m": self.rel_x,
                "goal_rel_y_m": self.rel_y,
                "goal_rel_yaw_deg": round(math.degrees(self.rel_yaw_rad), 2),
                "timeout_sec": self.timeout_sec or None,
                "pure_motion_s": round(pure_duration, 3),
                "total_duration_s": round(total_duration, 3),
                "init_delay_s": round(init_delay, 3),
                "travel_x_m": round(self.max_x, 3),
                "max_lat_y_m": round(self.max_y_deviation, 3),
                "max_v_mps": round(self.max_v, 3),
                "max_w_rps": round(self.max_w, 3),
            }
            with open(self.out_json, "w", encoding="utf-8") as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
            print(f"💾 Trial outcome JSON saved: {self.out_json}")

def main():
    parser = argparse.ArgumentParser(description='Send relative navigation goal (straight or cornering) for avoidance test.')
    parser.add_argument('-d', '--distance', type=float, default=None, help='Straight distance in meters (shortcut for -x)')
    parser.add_argument('-x', type=float, default=10.0, help='Forward distance in meters (default: 10.0m)')
    parser.add_argument('-y', type=float, default=0.0, help='Lateral distance in meters (+: left, -: right, default: 0.0m)')
    parser.add_argument('-a', '--angle', type=float, default=0.0, help='Heading angle in degrees (+: left/CCW, -: right/CW, default: 0.0)')
    parser.add_argument('--corner', choices=['left', 'right'], default=None, help='Preset corner turn (e.g. --corner left sets x=4.0, y=3.0, a=90)')

    parser.add_argument('-t', '--timeout', type=float, default=90.0,
                        help='Navigation timeout in seconds (default: 90.0; 0 disables the timeout)')
    parser.add_argument('--out-json', type=str, default=None, help='Save structured Nav2 outcome JSON to file')
    parser.add_argument('--trial-id', type=str, default=None, help='Optional trial ID for JSON record')

    args, _ = parser.parse_known_args()
    if not math.isfinite(args.timeout) or args.timeout < 0:
        parser.error('--timeout must be finite and non-negative')

    rel_x = args.x
    rel_y = args.y
    rel_angle = args.angle

    if args.distance is not None:
        rel_x = args.distance
        rel_y = 0.0
        rel_angle = 0.0

    if args.corner == 'left':
        rel_x = 4.0
        rel_y = 3.0
        rel_angle = 90.0
    elif args.corner == 'right':
        rel_x = 4.0
        rel_y = -3.0
        rel_angle = -90.0

    # Leave SIGINT to Python so the cancel RPC can complete before ROS shuts down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    sender = AvoidanceGoalSender(
        rel_x=rel_x,
        rel_y=rel_y,
        rel_yaw_deg=rel_angle,
        timeout_sec=args.timeout,
        out_json=args.out_json,
        trial_id=args.trial_id,
    )
    interrupted = False
    if sender.initialize_and_send_goal():
        try:
            while rclpy.ok() and not sender.done:
                rclpy.spin_once(sender, timeout_sec=0.1)
        except KeyboardInterrupt:
            interrupted = True
        finally:
            sender.finish_and_stop(interrupted=interrupted)
    sender.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
