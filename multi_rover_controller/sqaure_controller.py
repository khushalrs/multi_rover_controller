#!/usr/bin/env python3
import math
from dataclasses import dataclass
from typing import Dict, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

# NOTE on frames:
# MAVROS local position is ENU (x=East, y=North, z=Up). We stay in ENU consistently.

@dataclass
class RoverState:
    ns: str
    connected: bool = False
    armed: bool = False
    mode: str = ""
    pose_x: float = 0.0
    pose_y: float = 0.0
    pose_z: float = 0.0
    wp_idx: int = 0
    offboard_sent: bool = False
    arm_sent: bool = False

class SquareFormationMavros(Node):
    def __init__(self):
        super().__init__("square_formation_mavros")

        # ---------------- Parameters ----------------
        self.declare_parameter("namespaces", ["rover1", "rover2"])  # change to your two rover namespaces
        self.declare_parameter("side_length", 10.0)              # meters (square edge length)
        self.declare_parameter("diag_separation", 8.0)           # meters between rovers along the diagonal
        self.declare_parameter("center_x", 0.0)                  # ENU frame
        self.declare_parameter("center_y", 0.0)
        self.declare_parameter("center_z", 0.0)                  # keep at 0 for ground rover
        self.declare_parameter("square_yaw_deg", 0.0)            # rotate entire square CCW in ENU
        self.declare_parameter("accept_radius", 0.7)             # meters to switch waypoint
        self.declare_parameter("publish_rate_hz", 20.0)          # must be > 2 Hz for OFFBOARD
        self.declare_parameter("yaw_align_to_path", True)        # set body yaw along motion
        self.declare_parameter("preoffboard_setpoints", 40)      # how many setpoints to send before OFFBOARD

        self.ns_list = list(self.get_parameter("namespaces").get_parameter_value().string_array_value)
        if len(self.ns_list) != 2:
            raise RuntimeError("Provide exactly two namespaces in 'namespaces' (e.g., ['rover1', 'rover2']).")

        self.L = float(self.get_parameter("side_length").value)
        self.dsep = float(self.get_parameter("diag_separation").value)
        # clamp diagonal separation to the square's diagonal
        max_diag = math.sqrt(2.0) * self.L
        if self.dsep > max_diag:
            self.get_logger().warn(f"diag_separation ({self.dsep}) > square diagonal ({max_diag:.2f}). Clamping.")
            self.dsep = max_diag

        self.cx = float(self.get_parameter("center_x").value)
        self.cy = float(self.get_parameter("center_y").value)
        self.cz = float(self.get_parameter("center_z").value)
        self.square_yaw = math.radians(float(self.get_parameter("square_yaw_deg").value))
        self.accept_radius = float(self.get_parameter("accept_radius").value)
        self.rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.align_yaw = bool(self.get_parameter("yaw_align_to_path").value)
        self.pre_sp = int(self.get_parameter("preoffboard_setpoints").value)

        # Precompute the square corners (before rotation)
        half = self.L / 2.0
        local_corners = [
            (self.cx + half, self.cy + half),
            (self.cx - half, self.cy + half),
            (self.cx - half, self.cy - half),
            (self.cx + half, self.cy - half),
        ]
        # Apply rotation around center if needed
        self.corners = [self._rot_about_center(pt, (self.cx, self.cy), self.square_yaw) for pt in local_corners]

        # Offsets along diagonal to separate vehicles (opposite corners)
        delta = (self.dsep / 2.0) / math.sqrt(2.0)
        # Rotate offsets with the square too:
        off0 = self._rot_vec((+delta, +delta), self.square_yaw)
        off1 = self._rot_vec((-delta, -delta), self.square_yaw)
        self.offsets: Dict[str, Tuple[float, float]] = {
            self.ns_list[0]: off0,
            self.ns_list[1]: off1,
        }

        # Per-vehicle comms
        self.rovers: Dict[str, RoverState] = {}
        self.state_subs = {}
        self.pose_subs = {}
        self.setpoint_pubs = {}
        self.arming_cli = {}
        self.mode_cli = {}
        self.sent_sp_count = {ns: 0 for ns in self.ns_list}

        for ns in self.ns_list:
            self.rovers[ns] = RoverState(ns=ns)

            # Use sensor-data QoS to be compatible with MAVROS publishers (BEST_EFFORT)
            self.state_subs[ns] = self.create_subscription(
                State, f"/{ns}/state", lambda msg, ns=ns: self._on_state(msg, ns), qos_profile_sensor_data
            )
            self.pose_subs[ns] = self.create_subscription(
                PoseStamped, f"/{ns}/local_position/pose", lambda msg, ns=ns: self._on_pose(msg, ns), qos_profile_sensor_data
            )
            self.setpoint_pubs[ns] = self.create_publisher(
                PoseStamped, f"/{ns}/setpoint_position/local", 10
            )

            self.arming_cli[ns] = self.create_client(CommandBool, f"/{ns}/cmd/arming")
            self.mode_cli[ns] = self.create_client(SetMode, f"/{ns}/set_mode")

        self.timer = self.create_timer(1.0 / self.rate_hz, self._on_timer)

        self.get_logger().info(
            f"SquareFormationMavros up. Rovers={self.ns_list}, side={self.L} m, diag_sep={self.dsep} m, "
            f"center=({self.cx},{self.cy}), rot={math.degrees(self.square_yaw):.1f}°."
        )

    # ---------------- Callbacks ----------------
    def _on_state(self, msg: State, ns: str):
        st = self.rovers[ns]
        st.connected = msg.connected
        st.armed = msg.armed
        st.mode = msg.mode

    def _on_pose(self, msg: PoseStamped, ns: str):
        st = self.rovers[ns]
        st.pose_x = msg.pose.position.x
        st.pose_y = msg.pose.position.y
        st.pose_z = msg.pose.position.z

    # ---------------- Helpers ----------------
    @staticmethod
    def _rot_about_center(p: Tuple[float, float], c: Tuple[float, float], theta: float) -> Tuple[float, float]:
        x, y = p; cx, cy = c
        dx, dy = x - cx, y - cy
        rx = dx * math.cos(theta) - dy * math.sin(theta)
        ry = dx * math.sin(theta) + dy * math.cos(theta)
        return (cx + rx, cy + ry)

    @staticmethod
    def _rot_vec(v: Tuple[float, float], theta: float) -> Tuple[float, float]:
        x, y = v
        return (x * math.cos(theta) - y * math.sin(theta),
                x * math.sin(theta) + y * math.cos(theta))

    @staticmethod
    def _yaw_to_quat(yaw: float):
        # roll=pitch=0, yaw around Z (ENU)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        return (0.0, 0.0, sy, cy)  # x,y,z,w

    def _current_targets(self, ns: str):
        st = self.rovers[ns]
        base_wp = self.corners[st.wp_idx % 4]
        next_wp = self.corners[(st.wp_idx + 1) % 4]
        ox, oy = self.offsets[ns]
        tx, ty = base_wp[0] + ox, base_wp[1] + oy
        nx, ny = next_wp[0] + ox, next_wp[1] + oy
        return (tx, ty), (nx, ny)

    def _maybe_advance_wp(self, ns: str, tx: float, ty: float):
        st = self.rovers[ns]
        dist = math.hypot(tx - st.pose_x, ty - st.pose_y)
        if dist <= self.accept_radius:
            st.wp_idx = (st.wp_idx + 1) % 4

    # ---------------- Offboard + Arming ----------------
    def _try_set_mode_offboard(self, ns: str):
        st = self.rovers[ns]
        if st.mode == "OFFBOARD" or st.offboard_sent is True:
            return
        if not self.mode_cli[ns].service_is_ready():
            return
        req = SetMode.Request(custom_mode="OFFBOARD")
        future = self.mode_cli[ns].call_async(req)
        future.add_done_callback(lambda f, ns=ns: self._on_mode_resp(f, ns))
        st.offboard_sent = True

    def _on_mode_resp(self, future, ns: str):
        try:
            resp = future.result()
            if resp.mode_sent:
                self.get_logger().info(f"[{ns}] OFFBOARD mode request sent.")
            else:
                self.get_logger().warn(f"[{ns}] OFFBOARD mode not accepted.")
        except Exception as e:
            self.get_logger().error(f"[{ns}] OFFBOARD service call failed: {e}")

    def _try_arm(self, ns: str):
        st = self.rovers[ns]
        if st.armed or st.arm_sent is True:
            return
        if not self.arming_cli[ns].service_is_ready():
            return
        req = CommandBool.Request(value=True)
        future = self.arming_cli[ns].call_async(req)
        future.add_done_callback(lambda f, ns=ns: self._on_arm_resp(f, ns))
        st.arm_sent = True

    def _on_arm_resp(self, future, ns: str):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f"[{ns}] Arming request sent.")
            else:
                self.get_logger().warn(f"[{ns}] Arming rejected.")
        except Exception as e:
            self.get_logger().error(f"[{ns}] Arming service call failed: {e}")

    # ---------------- Main Loop ----------------
    def _on_timer(self):
        now = self.get_clock().now()

        for ns in self.ns_list:
            st = self.rovers[ns]

            # Always stream setpoints
            (tx, ty), (nx, ny) = self._current_targets(ns)
            yaw = math.atan2(ny - ty, nx - tx) if self.align_yaw else 0.0
            qx, qy, qz, qw = self._yaw_to_quat(yaw)

            sp = PoseStamped()
            sp.header.stamp = now.to_msg()
            sp.header.frame_id = "map"  # or "local_origin" per your TF setup
            sp.pose.position.x = float(tx)
            sp.pose.position.y = float(ty)
            sp.pose.position.z = float(self.cz)  # 0.0 for ground rover
            sp.pose.orientation.x = qx
            sp.pose.orientation.y = qy
            sp.pose.orientation.z = qz
            sp.pose.orientation.w = qw

            self.setpoint_pubs[ns].publish(sp)

            # Count pre-offboard setpoints; then request OFFBOARD and Arm
            if self.sent_sp_count[ns] < self.pre_sp:
                self.sent_sp_count[ns] += 1
            else:
                # PX4 requires continuous >2Hz setpoint stream; we're doing that.
                self._try_set_mode_offboard(ns)
                self._try_arm(ns)

            # Waypoint progression once we have pose
            self._maybe_advance_wp(ns, tx, ty)


def main():
    rclpy.init()
    node = SquareFormationMavros()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
