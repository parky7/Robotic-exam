import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, PointStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

class Simulator(Node):
    def __init__(self):
        super().__init__('robot_simulator')
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.collision = False
        self.last = self.get_clock().now()
        self.command_time = self.last
        self.target = self.create_publisher(PointStamped, '/camera/target_point', 10)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.env = self.create_publisher(MarkerArray, '/environment', qos)
        self.robot = self.create_publisher(MarkerArray, "/robot", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.command, 10)
        self.create_timer(0.05, self.update)
        self.create_timer(0.1, self.publish_target)
        self.create_timer(1.0, self.publish_environment)
        self.create_timer(0.1, self.publish_robot)
        self.create_timer(1.0, self.status)
        self.publish_environment()

    def command(self, msg):
        if self.collision:
            return
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.v = self.w = 0.0
            return
        self.v = max(-0.2, min(0.2, msg.linear.x))
        self.w = max(-0.5, min(0.5, msg.angular.z))
        self.command_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = max(0.0, min(0.1, (now-self.last).nanoseconds * 1e-9))
        self.last = now
        # Watchdog: stop if commands disappear for 0.5 s.
        if (now-self.command_time).nanoseconds > 500_000_000:
            self.v = self.w = 0.0
        old_pose = (self.x, self.y, self.yaw)
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        # Conservative wall contact guard using the robot footprint.
        extent = 0.30*abs(math.cos(self.yaw)) + 0.26*abs(math.sin(self.yaw))
        if self.x + extent >= 3.0:
            self.x, self.y, self.yaw = old_pose
            self.v = self.w = 0.0
            if not self.collision:
                self.get_logger().error("COLLISION: mission failed; restart simulator.")
            self.collision = True
        qz, qw = math.sin(self.yaw/2), math.cos(self.yaw/2)
        o = Odometry()
        o.header.stamp = now.to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        o.pose.pose.position.z = 0.20
        o.pose.pose.orientation.z = qz
        o.pose.pose.orientation.w = qw
        o.twist.twist.linear.x = self.v
        o.twist.twist.angular.z = self.w
        self.odom.publish(o)
        t = TransformStamped()
        t.header = o.header
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.20
        t.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(t)

    def publish_target(self):
        # Central optical ray intersecting the docking station face.
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        if c <= 1e-6:
            return
        depth = (3.0 - self.x - 0.25*c)/c
        hit_y = self.y + (0.25 + depth)*s
        if not (0.05 <= depth <= 5.0 and abs(hit_y) <= 1.0):
            return
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_depth_optical_frame'
        msg.point.z = depth
        self.target.publish(msg)

    def status(self):
        self.get_logger().info(
            f'x={self.x:.3f} m | y={self.y:.3f} m | '
            f'yaw={math.degrees(self.yaw):.1f} deg | '
            f'v={self.v:.2f} m/s | w={self.w:.2f} rad/s | '
            f'actual clearance (aligned)={2.70-self.x:.3f} m | collision={self.collision}')

    def publish_robot(self):
        # All physical geometry is attached to base_link, NOT camera_depth_optical_frame.
        # Thus an erroneous student TF cannot move the physical sensor marker.
        markers = []
        def add(kind, xyz, scale, color, quat=(0.,0.,0.,1.)):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = Time().to_msg()
            m.ns, m.id = 'robot', len(markers)
            m.type, m.action = kind, Marker.ADD
            m.frame_locked = True
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = quat
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = color
            markers.append(m)
        add(Marker.CUBE, (0.,0.,0.05), (0.60,0.40,0.30), (0.25,0.45,0.75,1.))
        for y in (-0.23,0.23):
            add(Marker.CYLINDER, (0.,y,-0.10), (0.20,0.20,0.06), (0.12,0.12,0.12,1.), (math.sqrt(0.5),0.,0.,math.sqrt(0.5)))
        add(Marker.CUBE, (0.25,0.,0.25), (0.04,0.04,0.10), (0.5,0.5,0.5,1.))
        add(Marker.CUBE, (0.25,0.,0.30), (0.025,0.09,0.025), (0.1,0.7,0.9,1.))
        self.robot.publish(MarkerArray(markers=markers))

    def publish_environment(self):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = Time().to_msg()
        m.ns, m.id = 'station', 0
        m.type, m.action = Marker.CUBE, Marker.ADD
        m.pose.position.x = 3.025
        m.pose.position.z = 0.5
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 0.05, 2.0, 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.8, 0.2, 0.7
        self.env.publish(MarkerArray(markers=[m]))

def main():
    rclpy.init()
    node = Simulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
