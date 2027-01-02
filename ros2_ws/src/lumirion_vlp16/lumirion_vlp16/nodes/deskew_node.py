#!/usr/bin/env python3
"""Live per-point deskew for the VLP-16 rotating head.

Subscribes:  /velodyne_points (velodyne_pointcloud, XYZIRT, lidar frame)
             /rotating_platform/joint_state (encoder_bridge, stamped head angle)
Publishes:   /scan/deskewed   every cloud in the base frame, each point rotated by the
                              head angle at its own firing time
             /scan/sweep      merged cloud after every sweep_deg of head rotation
TF:          base -> head (encoder), head -> velodyne / camera optical frames (rig, static)

Optional: save_dir writes every sweep as a binary PLY. Camera colorization runs
offline (tools/vlp16_bag_to_ply.py), because it needs the full sweep and the
thermal latency estimate.
"""

from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from lumirion_vlp16.config import camera_setup, load_rig
from lumirion_vlp16.deskew import HeadModel
from lumirion_vlp16.geometry import matrix_to_quat
from lumirion_vlp16.live import LiveDeskewer
from lumirion_vlp16.ply import write_ply
from lumirion_vlp16.pointcloud import array_to_cloud_parts, cloud_to_array, make_struct

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover
    get_package_share_directory = None


def default_rig() -> str:
    if get_package_share_directory is not None:
        try:
            return str(Path(get_package_share_directory('lumirion_vlp16')) / 'config' /
                       'rig_vlp16.yaml')
        except Exception:
            pass
    return str(Path(__file__).resolve().parents[2] / 'config' / 'rig_vlp16.yaml')


def to_stamp(t: float):
    sec = int(np.floor(t))
    return sec, int((t - sec) * 1e9)


def transform_msg(T: np.ndarray, parent: str, child: str, t: float) -> TransformStamped:
    m = TransformStamped()
    m.header.stamp.sec, m.header.stamp.nanosec = to_stamp(t)
    m.header.frame_id = parent
    m.child_frame_id = child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (
        float(v) for v in T[:3, 3])
    qx, qy, qz, qw = matrix_to_quat(T[:3, :3])
    m.transform.rotation.x, m.transform.rotation.y = float(qx), float(qy)
    m.transform.rotation.z, m.transform.rotation.w = float(qz), float(qw)
    return m


class DeskewNode(Node):
    def __init__(self):
        super().__init__('vlp16_deskew')
        p = self.declare_parameter
        p('rig_file', default_rig())
        p('points_topic', '/velodyne_points')
        p('joint_state_topic', '/rotating_platform/joint_state')
        p('deskewed_topic', '/scan/deskewed')
        p('sweep_topic', '/scan/sweep')
        p('base_frame', 'scanner_base')
        p('head_frame', 'scanner_head')
        p('stamp_mode', 'auto')
        p('sweep_deg', -1.0)     # <0: from the rig file
        p('voxel_m', -1.0)
        p('max_sweep_points', 0)  # <=0: from the rig file, else the LiveDeskewer default
        p('publish_tf', True)
        p('publish_deskewed', True)
        p('save_dir', '')
        g = self.get_parameter

        rig = load_rig(g('rig_file').value)
        self.rig = rig
        self.head = HeadModel.from_config(rig)
        lidar = rig.get('lidar', {}) or {}
        sweep = rig.get('sweep', {}) or {}
        sweep_deg = g('sweep_deg').value
        voxel = g('voxel_m').value
        self.live = LiveDeskewer(
            self.head,
            time_offset=float(lidar.get('time_offset_s', 0.0)),
            min_range=float(lidar.get('min_range', 0.0)),
            max_range=float(lidar.get('max_range', np.inf)),
            sweep_deg=float(sweep_deg if sweep_deg >= 0 else sweep.get('sweep_deg', 360.0)),
            voxel_m=float(voxel if voxel >= 0 else sweep.get('voxel_m', 0.0)),
            stamp_mode=g('stamp_mode').value,
        )
        max_points = int(g('max_sweep_points').value)
        if max_points <= 0:
            max_points = int(sweep.get('max_points', 0))
        if max_points > 0:
            self.live.max_sweep_points = max_points
        self.base_frame = g('base_frame').value
        self.head_frame = g('head_frame').value
        self.lidar_frame = lidar.get('frame_id', 'velodyne')
        self.publish_deskewed = bool(g('publish_deskewed').value)
        save_dir = g('save_dir').value
        self.save_dir = Path(save_dir).expanduser() if save_dir else None
        if self.save_dir:
            self.save_dir.mkdir(parents=True, exist_ok=True)

        self.pub_deskewed = self.create_publisher(PointCloud2, g('deskewed_topic').value, 5)
        self.pub_sweep = self.create_publisher(PointCloud2, g('sweep_topic').value, 2)
        # Reliable (as velodyne_transform_node publishes): best-effort loses most ~1 MB
        # clouds to DDS fragmentation, leaving holes in every sweep.
        cloud_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                               history=HistoryPolicy.KEEP_LAST, depth=20)
        self.create_subscription(PointCloud2, g('points_topic').value, self.on_cloud, cloud_qos)
        self.create_subscription(JointState, g('joint_state_topic').value, self.on_joint, 200)

        self.tf = TransformBroadcaster(self) if g('publish_tf').value else None
        if self.tf is not None:
            self.static_tf = StaticTransformBroadcaster(self)
            self.publish_static_tf()
        self.create_timer(0.02, self.tick)
        self.create_timer(10.0, self.log_stats)
        self.get_logger().info(
            f'deskewing {g("points_topic").value} with {g("joint_state_topic").value}, '
            f'sweep {self.live.sweep_deg:.0f} deg, rig {g("rig_file").value}')

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_static_tf(self):
        now = self.now_s()
        msgs = [transform_msg(self.head.T_head_lidar, self.head_frame, self.lidar_frame, now)]
        for name in (self.rig.get('cameras') or {}):
            try:
                cam = camera_setup(self.rig, name, self.head)
            except Exception as e:  # missing intrinsics file etc.
                self.get_logger().warn(f'camera {name}: {e}')
                continue
            if cam is not None:
                msgs.append(transform_msg(cam.T_head_cam, self.head_frame,
                                          f'camera_{name}_optical', now))
        self.static_tf.sendTransform(msgs)

    def on_joint(self, msg: JointState):
        if not msg.position:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.live.add_encoder(t, msg.position[0])

    def on_cloud(self, msg: PointCloud2):
        try:
            arr = cloud_to_array(msg)
        except Exception as e:
            self.get_logger().error(f'bad PointCloud2: {e}', throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.live.add_cloud(arr, stamp, self.now_s())

    def tick(self):
        clouds, sweeps = self.live.process(self.now_s())
        if self.tf is not None:
            latest = self.live.latest_angle()
            if latest is not None:
                t, theta = latest
                self.tf.sendTransform(transform_msg(self.head.T_base_head(theta),
                                                    self.base_frame, self.head_frame, t))
        if self.publish_deskewed:
            for c in clouds:
                self.pub_deskewed.publish(self.make_cloud(c.xyz, c.intensity, c.ring,
                                                          c.time, c.stamp))
        for sw in sweeps:
            self.pub_sweep.publish(self.make_cloud(sw.xyz, sw.intensity, sw.ring, sw.time,
                                                   sw.end_time))
            st = self.live.stats
            self.get_logger().info(
                f'sweep {sw.index}: {len(sw.xyz)} points, '
                f'{np.rad2deg(sw.end_angle - sw.start_angle):.0f} deg '
                f'(clouds in {st.clouds_in} out {st.clouds_out} '
                f'dropped {st.dropped_no_encoder + st.dropped_stale})')
            if self.save_dir:
                path = self.save_dir / f'sweep_{sw.index:04d}_{sw.end_time:.0f}.ply'
                write_ply(path, {'x': sw.xyz[:, 0].astype(np.float32),
                                 'y': sw.xyz[:, 1].astype(np.float32),
                                 'z': sw.xyz[:, 2].astype(np.float32),
                                 'intensity': sw.intensity.astype(np.float32),
                                 'ring': sw.ring.astype(np.uint16),
                                 'time': sw.time.astype(np.float64)},
                          comments=['Lumirion VLP-16 live deskewed sweep'])

    def make_cloud(self, xyz, intensity, ring, time, stamp) -> PointCloud2:
        arr = make_struct(x=xyz[:, 0].astype(np.float32), y=xyz[:, 1].astype(np.float32),
                          z=xyz[:, 2].astype(np.float32),
                          intensity=np.asarray(intensity, np.float32),
                          ring=np.asarray(ring, np.uint16),
                          time=(np.asarray(time) - stamp).astype(np.float32))
        fields, step, data = array_to_cloud_parts(arr)
        msg = PointCloud2()
        msg.header.stamp.sec, msg.header.stamp.nanosec = to_stamp(stamp)
        msg.header.frame_id = self.base_frame
        msg.height = 1
        msg.width = len(arr)
        msg.fields = [PointField(name=f.name, offset=f.offset, datatype=f.datatype,
                                 count=f.count) for f in fields]
        msg.is_bigendian = False
        msg.point_step = step
        msg.row_step = step * len(arr)
        msg.data = data
        msg.is_dense = True
        return msg

    def log_stats(self):
        s = self.live.stats
        self.get_logger().info(
            f'clouds in {s.clouds_in} out {s.clouds_out} no-encoder {s.dropped_no_encoder} '
            f'stale {s.dropped_stale} sweeps {s.sweeps} cut-short {s.sweeps_cut_short} '
            f'idle-points-dropped {s.idle_points_dropped}')


def main(args=None):
    rclpy.init(args=args)
    node = DeskewNode()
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
