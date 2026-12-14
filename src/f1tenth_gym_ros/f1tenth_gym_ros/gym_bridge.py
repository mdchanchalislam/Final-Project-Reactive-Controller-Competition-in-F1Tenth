#!/usr/bin/env python3
"""ROS 2 bridge for 1-4 F1TENTH Gym agents."""
import math
import rclpy
import gym
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Bool
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')
        defaults = {
            'num_agent': 4,
            'agent_names': ['ego_racecar', 'opp_racecar', 'car3_racecar', 'car4_racecar'],
            'scan_topics': ['/scan', '/opp_scan', '/car3_scan', '/car4_scan'],
            'drive_topics': ['/drive', '/opp_drive', '/car3_drive', '/car4_drive'],
            'odom_topics': ['/ego_racecar/odom', '/opp_racecar/odom', '/car3_racecar/odom', '/car4_racecar/odom'],
            'spawn_x': [0.2264, -4.7556, -9.7370, -14.7196],
            'spawn_y': [0.0221, -0.4008, -0.8316, -1.2471],
            'spawn_yaw': [-3.0561, -3.0523, -3.0649, -3.0480],
            'map_path': '', 'map_img_ext': '.png', 'scan_fov': 4.7,
            'scan_beams': 1080, 'scan_distance_to_base_link': 0.0,
            'sim_speedup': 1.0, 'kb_teleop': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.n = int(self.get_parameter('num_agent').value)
        if self.n < 1 or self.n > 4:
            raise ValueError('num_agent must be between 1 and 4')
        self.names = list(self.get_parameter('agent_names').value)[:self.n]
        self.scans = list(self.get_parameter('scan_topics').value)[:self.n]
        self.drives = list(self.get_parameter('drive_topics').value)[:self.n]
        self.odoms = list(self.get_parameter('odom_topics').value)[:self.n]
        self.x0 = list(self.get_parameter('spawn_x').value)[:self.n]
        self.y0 = list(self.get_parameter('spawn_y').value)[:self.n]
        self.yaw0 = list(self.get_parameter('spawn_yaw').value)[:self.n]
        if not all(len(v) == self.n for v in (self.names, self.scans, self.drives, self.odoms, self.x0, self.y0, self.yaw0)):
            raise ValueError('Every agent parameter list must contain num_agent entries')

        self.env = gym.make('f110_gym:f110-v0', map=self.get_parameter('map_path').value,
                            map_ext=self.get_parameter('map_img_ext').value, num_agents=self.n)
        poses = np.asarray(list(zip(self.x0, self.y0, self.yaw0)), dtype=np.float64)
        self.obs, _, self.done, _ = self.env.reset(poses)
        self.pose = [[self.x0[i], self.y0[i], self.yaw0[i]] for i in range(self.n)]
        self.speed = [[0.0, 0.0, 0.0] for _ in range(self.n)]
        self.steer = [0.0] * self.n
        self.command_speed = [0.0] * self.n
        self.command_seen = [False] * self.n
        self.scan_data = [list(self.obs['scans'][i]) for i in range(self.n)]
        self.scan_pub = [self.create_publisher(LaserScan, self.scans[i], 10) for i in range(self.n)]
        self.odom_pub = [self.create_publisher(Odometry, self.odoms[i], 10) for i in range(self.n)]
        self.collision_pub = [self.create_publisher(Bool, f'/{self.names[i]}/collision', 10) for i in range(self.n)]
        self.any_collision_pub = self.create_publisher(Bool, '/ego_collision', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/car_markers', 10)
        self.drive_sub = [self.create_subscription(AckermannDriveStamped, self.drives[i],
                            lambda msg, j=i: self._drive_cb(msg, j), 10) for i in range(self.n)]
        self.br = TransformBroadcaster(self)
        self.fov = float(self.get_parameter('scan_fov').value)
        self.beams = int(self.get_parameter('scan_beams').value)
        self.angle_min = -self.fov / 2.0
        self.angle_max = self.fov / 2.0
        self.angle_inc = self.fov / max(1, self.beams - 1)
        self.scan_offset = float(self.get_parameter('scan_distance_to_base_link').value)
        speedup = max(0.5, min(5.0, float(self.get_parameter('sim_speedup').value)))
        self.create_timer(0.01 / speedup, self.step_callback)
        self.create_timer(0.006 if speedup > 1.0 else 0.004, self.publish_callback)
        self.get_logger().info(f'Four-agent bridge ready: {self.names}')

    def _drive_cb(self, msg, idx):
        self.command_speed[idx] = float(msg.drive.speed)
        self.steer[idx] = float(msg.drive.steering_angle)
        self.command_seen[idx] = True

    def step_callback(self):
        # Wait for each controller to publish at least one command, including zero-speed startup commands.
        if all(self.command_seen):
            action = np.asarray([[self.steer[i], self.command_speed[i]] for i in range(self.n)], dtype=np.float64)
            self.obs, _, self.done, _ = self.env.step(action)
        for i in range(self.n):
            self.pose[i] = [float(self.obs['poses_x'][i]), float(self.obs['poses_y'][i]), float(self.obs['poses_theta'][i])]
            self.speed[i] = [float(self.obs['linear_vels_x'][i]), float(self.obs['linear_vels_y'][i]), float(self.obs['ang_vels_z'][i])]
            self.scan_data[i] = list(self.obs['scans'][i])
        collision = any(bool(c) for c in self.obs['collisions'])
        self.any_collision_pub.publish(Bool(data=collision))
        for i, c in enumerate(self.obs['collisions']):
            self.collision_pub[i].publish(Bool(data=bool(c)))

    def publish_callback(self):
        stamp = self.get_clock().now().to_msg()
        for i, name in enumerate(self.names):
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = f'{name}/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = 30.0
            scan.ranges = self.scan_data[i]
            self.scan_pub[i].publish(scan)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'map'
            odom.child_frame_id = f'{name}/base_link'
            odom.pose.pose.position.x = self.pose[i][0]
            odom.pose.pose.position.y = self.pose[i][1]
            q = euler.euler2quat(0.0, 0.0, self.pose[i][2], axes='sxyz')
            odom.pose.pose.orientation.x, odom.pose.pose.orientation.y = q[1], q[2]
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = q[3], q[0]
            odom.twist.twist.linear.x = self.speed[i][0]
            odom.twist.twist.linear.y = self.speed[i][1]
            odom.twist.twist.angular.z = self.speed[i][2]
            self.odom_pub[i].publish(odom)

            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'map'
            tf.child_frame_id = f'{name}/base_link'
            tf.transform.translation.x = self.pose[i][0]
            tf.transform.translation.y = self.pose[i][1]
            tf.transform.rotation.x, tf.transform.rotation.y = q[1], q[2]
            tf.transform.rotation.z, tf.transform.rotation.w = q[3], q[0]
            self.br.sendTransform(tf)

            laser_tf = TransformStamped()
            laser_tf.header.stamp = stamp
            laser_tf.header.frame_id = f'{name}/base_link'
            laser_tf.child_frame_id = f'{name}/laser'
            laser_tf.transform.translation.x = self.scan_offset
            laser_tf.transform.rotation.w = 1.0
            self.br.sendTransform(laser_tf)

            for side in ('left', 'right'):
                wheel_tf = TransformStamped()
                wheel_tf.header.stamp = stamp
                wheel_tf.header.frame_id = f'{name}/front_{side}_hinge'
                wheel_tf.child_frame_id = f'{name}/front_{side}_wheel'
                wq = euler.euler2quat(0.0, 0.0, self.steer[i], axes='sxyz')
                wheel_tf.transform.rotation.x, wheel_tf.transform.rotation.y = wq[1], wq[2]
                wheel_tf.transform.rotation.z, wheel_tf.transform.rotation.w = wq[3], wq[0]
                self.br.sendTransform(wheel_tf)

        self._publish_car_markers(stamp)

    def _publish_car_markers(self, stamp):
        colors = [
            (0.10, 0.55, 1.00),
            (1.00, 0.55, 0.05),
            (0.15, 0.85, 0.30),
            (0.85, 0.25, 0.95),
        ]
        labels = ['EGO', 'OPP', 'CAR3', 'CAR4']
        arr = MarkerArray()
        for i, name in enumerate(self.names):
            r, g, b = colors[i % len(colors)]
            q = euler.euler2quat(0.0, 0.0, self.pose[i][2], axes='sxyz')

            box = Marker()
            box.header.stamp = stamp
            box.header.frame_id = 'map'
            box.ns = 'cars'
            box.id = i * 2
            box.type = Marker.CUBE
            box.action = Marker.ADD
            box.pose.position.x = self.pose[i][0]
            box.pose.position.y = self.pose[i][1]
            box.pose.position.z = 0.22
            box.pose.orientation.x, box.pose.orientation.y = q[1], q[2]
            box.pose.orientation.z, box.pose.orientation.w = q[3], q[0]
            box.scale.x, box.scale.y, box.scale.z = 1.4, 0.75, 0.40
            box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.95
            arr.markers.append(box)

            txt = Marker()
            txt.header.stamp = stamp
            txt.header.frame_id = 'map'
            txt.ns = 'car_labels'
            txt.id = i * 2 + 1
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = self.pose[i][0]
            txt.pose.position.y = self.pose[i][1]
            txt.pose.position.z = 1.8
            txt.pose.orientation.w = 1.0
            txt.scale.z = 2.0
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 1.0
            txt.text = labels[i] if i < len(labels) else name
            arr.markers.append(txt)

        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = GymBridge()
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
