#!/usr/bin/env python3
import math
from dataclasses import dataclass
from typing import Dict, Tuple, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
import tf2_ros
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


@dataclass
class RoverState:
    ns: str
    connected: bool = False
    armed: bool = False
    mode: str = ""
    pose_x: float = 0.0
    pose_y: float = 0.0
    pose_z: float = 0.0


class OppositeCornerSquareController(Node):
    """
    Controls two rovers to traverse the same square path while remaining at opposite
    corners at all times. The size of the square is set via its diagonal length.

    Topics (per-namespace):
      - Sub:  /<ns>/state                       (mavros_msgs/State)
      - Sub:  /<ns>/local_position/pose         (geometry_msgs/PoseStamped)
      - Pub:  /<ns>/setpoint_position/local     (geometry_msgs/PoseStamped)
      - Srv:  /<ns>/cmd/arming                  (mavros_msgs/CommandBool)
      - Srv:  /<ns>/set_mode                    (mavros_msgs/SetMode)
    """

    def __init__(self):
        super().__init__("opposite_corner_square_controller")

        # Parameters
        self.declare_parameter("namespaces", ["rover1", "rover2"])  # exactly two rovers
        self.declare_parameter("diagonal_length", 10.0)               # square diagonal (meters)
        self.declare_parameter("center_x", 0.0)
        self.declare_parameter("center_y", 0.0)
        self.declare_parameter("center_z", 0.0)                       # keep at 0.0 for ground
        self.declare_parameter("square_yaw_deg", 0.0)                 # rotate square CCW in ENU
        self.declare_parameter("accept_radius", 0.7)                  # meters to accept a corner
        self.declare_parameter("publish_rate_hz", 20.0)               # >2Hz for OFFBOARD
        self.declare_parameter("yaw_align_to_path", True)
        self.declare_parameter("preoffboard_setpoints", 40)           # stream before OFFBOARD request
        self.declare_parameter("global_frame", "map")                 # global frame for square center
        # If omitted, defaults to ['odom_<ns1>','odom_<ns2>']
        self.declare_parameter("odom_frames", [])

        self.ns_list = list(self.get_parameter("namespaces").get_parameter_value().string_array_value)
        if len(self.ns_list) != 2:
            raise RuntimeError("Provide exactly two namespaces in 'namespaces' (e.g., ['rover1', 'rover2']).")

        diag = float(self.get_parameter("diagonal_length").value)
        self.L = diag / math.sqrt(2.0)  # side length from diagonal
        self.cx = float(self.get_parameter("center_x").value)
        self.cy = float(self.get_parameter("center_y").value)
        self.cz = float(self.get_parameter("center_z").value)
        self.square_yaw = math.radians(float(self.get_parameter("square_yaw_deg").value))
        self.accept_radius = float(self.get_parameter("accept_radius").value)
        self.rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.align_yaw = bool(self.get_parameter("yaw_align_to_path").value)
        self.pre_sp = int(self.get_parameter("preoffboard_setpoints").value)
        self.global_frame = str(self.get_parameter("global_frame").value)
        odom_param = list(self.get_parameter("odom_frames").get_parameter_value().string_array_value)
        if len(odom_param) == 2:
            self.odom_frames = {self.ns_list[0]: odom_param[0], self.ns_list[1]: odom_param[1]}
        else:
            self.odom_frames = {ns: f"odom_{ns}" for ns in self.ns_list}

        # Compute CCW square corners around center before rotation
        half = self.L / 2.0
        local_corners = [
            (self.cx + half, self.cy + half),  # 0: NE
            (self.cx - half, self.cy + half),  # 1: NW
            (self.cx - half, self.cy - half),  # 2: SW
            (self.cx + half, self.cy - half),  # 3: SE
        ]
        self.corners = [self._rot_about_center(pt, (self.cx, self.cy), self.square_yaw) for pt in local_corners]

        # Per-vehicle wiring
        self.rovers: Dict[str, RoverState] = {}
        self.state_subs = {}
        self.pose_subs = {}
        self.setpoint_pubs = {}
        self.arming_cli = {}
        self.mode_cli = {}
        self.sent_sp_count = {ns: 0 for ns in self.ns_list}

        # TF for global->odom transforms
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        for ns in self.ns_list:
            self.rovers[ns] = RoverState(ns=ns)
            self.state_subs[ns] = self.create_subscription(
                State, f"/{ns}/state", lambda msg, ns=ns: self._on_state(msg, ns), qos_profile_sensor_data
            )
            self.pose_subs[ns] = self.create_subscription(
                PoseStamped, f"/{ns}/local_position/pose", lambda msg, ns=ns: self._on_pose(msg, ns), qos_profile_sensor_data
            )
            self.setpoint_pubs[ns] = self.create_publisher(PoseStamped, f"/{ns}/setpoint_position/local", 10)
            self.arming_cli[ns] = self.create_client(CommandBool, f"/{ns}/cmd/arming")
            self.mode_cli[ns] = self.create_client(SetMode, f"/{ns}/set_mode")

        # Shared corner index to keep rovers opposite always
        self.corner_idx = 0  # rover1 -> idx, rover2 -> idx+2

        self.timer = self.create_timer(1.0 / self.rate_hz, self._on_timer)
        self.get_logger().info(
            f"OppositeCornerSquareController up. Rovers={self.ns_list}, diag={diag:.2f} m (side={self.L:.2f} m), "
            f"center=({self.cx},{self.cy}), rot={math.degrees(self.square_yaw):.1f}°."
        )

    # ---------- Callbacks ----------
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

    # ---------- Geometry helpers ----------
    @staticmethod
    def _rot_about_center(p: Tuple[float, float], c: Tuple[float, float], theta: float) -> Tuple[float, float]:
        x, y = p; cx, cy = c
        dx, dy = x - cx, y - cy
        rx = dx * math.cos(theta) - dy * math.sin(theta)
        ry = dx * math.sin(theta) + dy * math.cos(theta)
        return (cx + rx, cy + ry)

    @staticmethod
    def _yaw_to_quat(yaw: float):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        return (0.0, 0.0, sy, cy)  # x,y,z,w (roll=pitch=0)

    # ---------- Control logic ----------
    def _targets_for_rovers(self):
        i1 = self.corner_idx % 4
        i2 = (self.corner_idx + 2) % 4
        n1 = (self.corner_idx + 1) % 4
        n2 = (i2 + 1) % 4  # advance same direction
        c1, c2, c1n, c2n = self.corners[i1], self.corners[i2], self.corners[n1], self.corners[n2]
        return (c1, c1n), (c2, c2n)

    @staticmethod
    def _quat_conj(q):
        x, y, z, w = q
        return (-x, -y, -z, w)

    @staticmethod
    def _quat_mul(q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return (
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2,
        )

    @staticmethod
    def _rot_vec_by_quat(q, v):
        # Rotate 3D vector v by unit quaternion q
        vx, vy, vz = v
        qv = (vx, vy, vz, 0.0)
        qc = OppositeCornerSquareController._quat_conj(q)
        qr = OppositeCornerSquareController._quat_mul(OppositeCornerSquareController._quat_mul(q, qv), qc)
        return (qr[0], qr[1], qr[2])

    def _lookup_map_to_odom(self, ns: str) -> Optional[TransformStamped]:
        target_frame = self.odom_frames[ns]
        try:
            return self.tf_buffer.lookup_transform(target_frame, self.global_frame, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed for {self.global_frame}->{target_frame}: {e}")
            return None

    def _map_xy_to_odom_xy(self, ns: str, px: float, py: float) -> Optional[Tuple[float, float]]:
        tf = self._lookup_map_to_odom(ns)
        if tf is None:
            return None
        # tf is transform from map->odom: expresses odom in map, i.e., p_map = R * p_odom + t
        # We want p_odom = R^T * (p_map - t)
        t = tf.transform.translation
        q = tf.transform.rotation
        q_tuple = (q.x, q.y, q.z, q.w)
        dx = px - t.x
        dy = py - t.y
        dz = 0.0 - t.z
        rx, ry, _ = self._rot_vec_by_quat(self._quat_conj(q_tuple), (dx, dy, dz))
        return (rx, ry)

    def _both_reached(self, t1, t2) -> bool:
        ns1, ns2 = self.ns_list[0], self.ns_list[1]
        st1, st2 = self.rovers[ns1], self.rovers[ns2]
        d1 = math.hypot(t1[0] - st1.pose_x, t1[1] - st1.pose_y)
        d2 = math.hypot(t2[0] - st2.pose_x, t2[1] - st2.pose_y)
        return (d1 <= self.accept_radius) and (d2 <= self.accept_radius)

    def _try_set_mode_offboard(self, ns: str):
        st = self.rovers[ns]
        if st.mode == "OFFBOARD":
            return
        if not self.mode_cli[ns].service_is_ready():
            return
        req = SetMode.Request(custom_mode="OFFBOARD")
        future = self.mode_cli[ns].call_async(req)
        future.add_done_callback(lambda f, ns=ns: self._on_mode_resp(f, ns))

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
        if st.armed:
            return
        if not self.arming_cli[ns].service_is_ready():
            return
        req = CommandBool.Request(value=True)
        future = self.arming_cli[ns].call_async(req)
        future.add_done_callback(lambda f, ns=ns: self._on_arm_resp(f, ns))

    def _on_arm_resp(self, future, ns: str):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f"[{ns}] Arming request sent.")
            else:
                self.get_logger().warn(f"[{ns}] Arming rejected.")
        except Exception as e:
            self.get_logger().error(f"[{ns}] Arming service call failed: {e}")

    def _publish_setpoint(self, ns: str, target_xy: Tuple[float, float], next_xy: Tuple[float, float]):
        now = self.get_clock().now()
        # Transform map targets to rover's odom frame
        odom_xy = self._map_xy_to_odom_xy(ns, target_xy[0], target_xy[1])
        odom_next = self._map_xy_to_odom_xy(ns, next_xy[0], next_xy[1])
        if odom_xy is None or odom_next is None:
            return
        tx, ty = odom_xy
        nx, ny = odom_next
        yaw = math.atan2(ny - ty, nx - tx) if self.align_yaw else 0.0
        qx, qy, qz, qw = self._yaw_to_quat(yaw)

        sp = PoseStamped()
        sp.header.stamp = now.to_msg()
        sp.header.frame_id = self.odom_frames[ns]
        sp.pose.position.x = float(tx)
        sp.pose.position.y = float(ty)
        sp.pose.position.z = float(self.cz)
        sp.pose.orientation.x = qx
        sp.pose.orientation.y = qy
        sp.pose.orientation.z = qz
        sp.pose.orientation.w = qw
        self.setpoint_pubs[ns].publish(sp)

    def _on_timer(self):
        # Stream setpoints for both rovers
        (t1, n1), (t2, n2) = self._targets_for_rovers()
        ns1, ns2 = self.ns_list[0], self.ns_list[1]

        self._publish_setpoint(ns1, t1, n1)
        self._publish_setpoint(ns2, t2, n2)

        # Count pre-offboard setpoints then request OFFBOARD + Arm
        for ns in self.ns_list:
            if self.sent_sp_count[ns] < self.pre_sp:
                self.sent_sp_count[ns] += 1
            else:
                self._try_set_mode_offboard(ns)
                self._try_arm(ns)

        # Advance only when BOTH have reached their corners
        if self._both_reached(t1, t2):
            self.corner_idx = (self.corner_idx + 1) % 4


def main():
    rclpy.init()
    node = OppositeCornerSquareController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
