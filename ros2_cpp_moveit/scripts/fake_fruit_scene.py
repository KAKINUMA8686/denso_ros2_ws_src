#!/usr/bin/env python3
# bottom_insert のシミュレーション確認用。疑似的な果実と枝葉を publish する。
#   /fruit_center      (PointStamped)  果実中心
#   /fruit_direction   (PoseStamped)   +Z 軸 = 中心→花落ち部
#   /env_points        (PointCloud2)   枝葉の点群 (x, y, z, other_fruit)。other_fruit = 1 は他の果実の点
#   /fake_scene/markers (MarkerArray)  RViz 表示用の果実
# 3つのトピックは同じ header.stamp で出す（bottom_insert はこれで組を揃える）
#
# 例: python3 fake_fruit_scene.py --ros-args -p use_sim_time:=true -p fruit_x:=0.45

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray


def quaternion_from_z_axis(z):
    # +Z を z に向ける最小回転 (x, y, z, w)
    z = z / np.linalg.norm(z)
    ref = np.array([0.0, 0.0, 1.0])
    axis = np.cross(ref, z)
    s = np.linalg.norm(axis)
    c = float(np.dot(ref, z))
    if s < 1e-9:
        return (0.0, 0.0, 0.0, 1.0) if c > 0 else (1.0, 0.0, 0.0, 0.0)
    axis /= s
    half = np.arctan2(s, c) / 2.0
    return (*(axis * np.sin(half)), np.cos(half))


class FakeFruitScene(Node):
    def __init__(self):
        super().__init__('fake_fruit_scene')
        self.frame = self.declare_parameter('frame_id', 'base_link').value
        self.center = np.array([
            self.declare_parameter('fruit_x', 0.45).value,
            self.declare_parameter('fruit_y', 0.0).value,
            self.declare_parameter('fruit_z', 0.55).value,
        ])
        # 中心→花落ち部。差し込みはこの逆向き
        bottom = np.array([
            self.declare_parameter('bottom_dir_x', -1.0).value,
            self.declare_parameter('bottom_dir_y', 0.0).value,
            self.declare_parameter('bottom_dir_z', 0.0).value,
        ])
        self.bottom_dir = bottom / np.linalg.norm(bottom)
        self.fruit_radius = self.declare_parameter('fruit_radius', 0.035).value
        self.seed = self.declare_parameter('seed', 0).value
        # 0 なら1回だけ出す。正ならこの周期 [s] で出し続ける
        self.period = self.declare_parameter('period', 0.0).value
        # 'default': いろいろな向きの枝葉 / 'diagonal': 差し込み方向から見て branch_angle_deg に傾いた枝が並ぶ
        # 'other_fruit': 隣に他の果実があり、果実を避けると小枝に当たる（他の果実の優先回避の確認用）
        self.scene = self.declare_parameter('scene', 'default').value
        self.branch_angle = np.deg2rad(self.declare_parameter('branch_angle_deg', 45.0).value)
        # false なら他の果実の点も other_fruit = 0（枝葉扱い）で出す。今までの動作との比較用
        self.label_other_fruit = self.declare_parameter('label_other_fruit', True).value
        self.other_centers = []

        self.center_pub = self.create_publisher(PointStamped, '/fruit_center', 1)
        self.direction_pub = self.create_publisher(PoseStamped, '/fruit_direction', 1)
        self.env_pub = self.create_publisher(PointCloud2, '/env_points', 5)
        self.marker_pub = self.create_publisher(MarkerArray, '/fake_scene/markers', 1)

        self.points, self.labels = self.make_obstacles()
        self.published = False
        self.timer = self.create_timer(0.5, self.on_timer)

    def make_obstacles(self):
        # 差し込み方向 d と、それに直交する u（水平）, v で枝葉を置く
        rng = np.random.default_rng(self.seed)
        d = -self.bottom_dir
        u = np.cross([0.0, 0.0, 1.0], d)
        if np.linalg.norm(u) < 1e-6:
            u = np.cross([0.0, 1.0, 0.0], d)
        u /= np.linalg.norm(u)
        v = np.cross(d, u)
        c = self.center

        def branch(start, end, radius, n):
            t = rng.uniform(0.0, 1.0, n)[:, None]
            p = start + t * (end - start)
            return p + rng.normal(0.0, radius / 2.0, (n, 3))

        def leaf(center, normal, radius, n):
            normal = normal / np.linalg.norm(normal)
            a = np.cross(normal, [0.3, 0.5, 0.8])
            a /= np.linalg.norm(a)
            b = np.cross(normal, a)
            r = radius * np.sqrt(rng.uniform(0.0, 1.0, n))
            th = rng.uniform(0.0, 2.0 * np.pi, n)
            p = center + (r * np.cos(th))[:, None] * a + (r * np.sin(th))[:, None] * b
            return p + rng.normal(0.0, 0.002, (n, 3)) * normal

        if self.scene == 'diagonal':
            # 差し込み方向から見て w 方向に走る枝を、果実の両脇（法線 n 方向に ±8cm）に並べる。
            # 板を w と平行に傾けたときだけ、板が枝の間をすり抜けられる
            w = np.cos(self.branch_angle) * u + np.sin(self.branch_angle) * v
            n = -np.sin(self.branch_angle) * u + np.cos(self.branch_angle) * v
            parts = []
            for s_d, off in ((-0.03, 0.08), (-0.08, 0.085), (-0.05, -0.08), (-0.10, -0.085)):
                base = c + s_d * d + off * n
                parts.append(branch(base - 0.25 * w, base + 0.25 * w, 0.008, 400))
            # 果実の両脇（w 方向に ±4.5cm）を差し込み方向に沿って伸びる小枝。
            # 板が w と平行なら2枚の間に収まり、直交すると板に当たる
            for side in (1.0, -1.0):
                parts.append(branch(c - 0.10 * d + side * 0.045 * w,
                                    c - 0.045 * d + side * 0.045 * w, 0.004, 150))
            # 枝と同じ向きに広がる葉
            parts.append(leaf(c - 0.06 * d + 0.10 * n + 0.08 * w, n, 0.035, 250))
            parts.append(leaf(c - 0.04 * d - 0.10 * n - 0.10 * w, n, 0.035, 250))
            points = np.vstack(parts).astype(np.float32)
            return points, np.zeros(len(points), np.float32)

        if self.scene == 'other_fruit':
            # 隣の果実: 中心が u 方向に 9cm、少し手前。カメラ（-d 側）から見える半球の表面だけを点にする。
            # 板の向き (J7 の y 軸) を u に合わせると板がこの果実に当たる
            other_c = c + 0.09 * u - 0.025 * d
            self.other_centers = [other_c]
            r = self.fruit_radius
            dirs = rng.normal(size=(600, 3))
            dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
            dirs = dirs[dirs @ d < 0.2][:250]
            fruit_pts = other_c + r * dirs
            # 果実の上下 (v 方向に ±7.8cm) を差し込み方向に沿って伸びる小枝。
            # 板の向きを v に合わせると板が小枝に当たる。点数は果実より多い
            twigs = [branch(c - 0.10 * d + side * 0.078 * v, c - 0.03 * d + side * 0.078 * v,
                            0.004, 300) for side in (1.0, -1.0)]
            branch_pts = np.vstack(twigs)
            points = np.vstack([branch_pts, fruit_pts]).astype(np.float32)
            labels = np.concatenate([np.zeros(len(branch_pts)), np.ones(len(fruit_pts))])
            if not self.label_other_fruit:
                labels[:] = 0.0
            return points, labels.astype(np.float32)

        # 板が通るのは果実の手前（-d 側、花落ち部側）なので、主にそこへ置く
        parts = [
            # 差し込み経路の上を水平（u 方向）に横切る太い枝
            branch(c - 0.07 * d + 0.05 * v - 0.25 * u, c - 0.07 * d + 0.05 * v + 0.25 * u, 0.01, 600),
            # 果実の上（果柄側）から手前上方へ伸びる細い枝
            branch(c + 0.03 * v, c - 0.15 * d + 0.15 * v + 0.05 * u, 0.006, 300),
            # 葉
            leaf(c - 0.05 * d - 0.06 * v + 0.03 * u, v + 0.3 * d, 0.035, 250),
            leaf(c - 0.09 * d + 0.01 * v - 0.06 * u, u, 0.04, 250),
            leaf(c + 0.00 * d + 0.07 * u - 0.02 * v, u + 0.5 * v, 0.03, 200),
            leaf(c + 0.10 * d - 0.05 * u + 0.08 * v, v, 0.03, 200),
        ]
        points = np.vstack(parts).astype(np.float32)
        return points, np.zeros(len(points), np.float32)

    def on_timer(self):
        now = self.get_clock().now()
        if self.published and (
                self.period <= 0.0 or (now - self.last_publish).nanoseconds < self.period * 1e9):
            return
        # bottom_insert が購読を始めるまで待つ
        if self.env_pub.get_subscription_count() == 0 or \
                self.center_pub.get_subscription_count() == 0:
            self.get_logger().info('Waiting for bottom_insert subscriptions...', once=True)
            return
        self.publish_scene()
        self.published = True
        self.last_publish = now

    def publish_scene(self):
        stamp = self.get_clock().now().to_msg()

        center = PointStamped()
        center.header.stamp = stamp
        center.header.frame_id = self.frame
        center.point.x, center.point.y, center.point.z = map(float, self.center)

        direction = PoseStamped()
        direction.header = center.header
        direction.pose.position = center.point
        qx, qy, qz, qw = quaternion_from_z_axis(self.bottom_dir)
        direction.pose.orientation.x = float(qx)
        direction.pose.orientation.y = float(qy)
        direction.pose.orientation.z = float(qz)
        direction.pose.orientation.w = float(qw)

        cloud = PointCloud2()
        cloud.header = center.header
        cloud.height = 1
        cloud.width = int(self.points.shape[0])
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='other_fruit', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = np.column_stack((self.points, self.labels)).astype(np.float32).tobytes()

        # 点群を先に出し、bottom_insert が center/direction を受けた時点で揃っているようにする
        self.env_pub.publish(cloud)
        self.center_pub.publish(center)
        self.direction_pub.publish(direction)
        self.marker_pub.publish(self.make_markers(center.header))
        self.get_logger().info(
            f'Published fruit at {self.center.round(3).tolist()}, '
            f'bottom dir {self.bottom_dir.round(3).tolist()}, {cloud.width} obstacle points '
            f'({int(self.labels.sum())} labeled as other fruit)')

    def make_markers(self, header):
        fruit = Marker()
        fruit.header = header
        fruit.ns = 'fruit'
        fruit.type = Marker.SPHERE
        fruit.pose.position.x, fruit.pose.position.y, fruit.pose.position.z = \
            map(float, self.center)
        fruit.pose.orientation.w = 1.0
        fruit.scale.x = fruit.scale.y = fruit.scale.z = 2.0 * self.fruit_radius
        fruit.color.r, fruit.color.g, fruit.color.b, fruit.color.a = 1.0, 0.5, 0.0, 0.9

        arrow = Marker()
        arrow.header = header
        arrow.ns = 'bottom_dir'
        arrow.type = Marker.ARROW
        arrow.pose.orientation.w = 1.0
        start = self.center
        end = self.center + self.bottom_dir * 0.08
        for p in (start, end):
            pt = PointStamped().point
            pt.x, pt.y, pt.z = map(float, p)
            arrow.points.append(pt)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.006, 0.012, 0.015
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 1.0, 0.0, 1.0
        markers = [fruit, arrow]
        for i, oc in enumerate(self.other_centers):
            other = Marker()
            other.header = header
            other.ns = 'other_fruit'
            other.id = i
            other.type = Marker.SPHERE
            other.pose.position.x, other.pose.position.y, other.pose.position.z = map(float, oc)
            other.pose.orientation.w = 1.0
            other.scale.x = other.scale.y = other.scale.z = 2.0 * self.fruit_radius
            other.color.r, other.color.g, other.color.b, other.color.a = 0.8, 0.1, 0.8, 0.6
            markers.append(other)
        return MarkerArray(markers=markers)


def main():
    rclpy.init()
    node = FakeFruitScene()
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
