# Complete only the TODO sections for your exam part.
# Replace pass with your implementation where it appears in a TODO.
# Do not modify the remaining code.
# Complete part (b) before running; part (c) is for graduate students only.
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point


class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.clearance = None
        self.camera_time = None
        self.x0 = self.y0 = None
        self.distance = None
        self.odom_time = None
        self.stage = 'DOCK'
        self.wait_start = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        # TODO (b.1): Create a publisher for robot velocity commands.
        # Store it in self.pub.
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # TODO (b.2): Create a subscriber for depth camera measurements.
        # Use self.camera_callback as the callback function.
        self.subs_depth = self.create_subscription(
            PointStamped,
            'camera/target_point',
            self.camera_callback,
            10)

        # TODO (c.1): Create a subscriber for robot odometry.
        # Use self.odom_callback as the callback function.
        # Graduate students only; leave blank for part (b).
        # self.subs_odom = self.create_subscription(
        #     nav_msgs/msgs/Odometry,
        #     'topic',
        #     self.listener_callback,
        #     10)

        self.create_timer(0.05, self.control)

    def camera_callback(self, msg):
        # TODO (b.3): Transform msg into the robot frame using
        # self.transform_to_base(msg). Store the result in point.
        point = self.transform_to_base(msg)
        if point is None:
            self.clearance = None
            return
        point = point.point
        # TODO (b.4): Calculate front clearance from point and
        # the robot dimensions. Store it in self.clearance.
        self.clearance = point.x - 0.25
        self.camera_time = self.get_clock().now()

    def odom_callback(self, msg):
        # TODO (c.2): Extract current planar position from msg.
        # Store the coordinates in x and y.
        if x is None or y is None:
            return
        # Provided: record initial position before motion.
        if self.x0 is None:
            self.x0, self.y0 = x, y
        # TODO (c.3): Calculate distance from (self.x0, self.y0)
        # to (x, y). Store the result in self.distance.
        self.odom_time = self.get_clock().now()

    def docking_velocity(self, cmd):
        # TODO (b.5): Set the forward linear velocity in cmd
        # using self.clearance and the docking requirements.
        # cmd is initialized to zero before this function is called.
        if(self.clearance is None):
            return
        if(self.clearance > 0.5):
            cmd.linear.x = 0.2
        pass

    def return_velocity(self, cmd):
        # TODO (c.4): Set the backward linear velocity in cmd
        # using self.distance and the return requirements.
        # cmd is initialized to zero before this function is called.
        pass

    def publish_velocity(self, cmd):
        # TODO (b.6): Publish cmd using the publisher created in (b.1).
        self.pub.publish(cmd)
        # This function is reused in part (c).
        pass

    # Supporting functions (provided): no modifications required.
    def transform_to_base(self, msg):
        try:
            tf = self.buffer.lookup_transform('base_link', msg.header.frame_id, Time())
            point = do_transform_point(msg, tf)
            if all(math.isfinite(v) for v in (point.point.x, point.point.y, point.point.z)):
                return point
        except TransformException:
            pass
        return None

    def fresh(self, stamp):
        return stamp is not None and 0 <= (self.get_clock().now()-stamp).nanoseconds < 500_000_000

    def control(self):
        # ROS 2 retains subscriptions even without a user-defined variable.
        # Detect the odometry callback before allowing the robot to move.
        graduate = any(sub.callback == self.odom_callback for sub in self.subscriptions)
        cmd = Twist()  # All velocities initially zero.
        now = self.get_clock().now()
        odom_ready = not graduate or (self.fresh(self.odom_time) and self.distance is not None)
        odom_ready = False
        if odom_ready:
            if self.stage == 'DOCK' and self.fresh(self.camera_time) and self.clearance is not None:
                self.docking_velocity(cmd)
                if cmd.linear.x == 0.0 and self.clearance <= 0.50:
                    if self.clearance < 0.45:
                        self.stage = 'FAILED'
                    else:
                        self.stage = 'WAIT' if graduate else 'STOP'
                        self.wait_start = now
            elif self.stage == 'WAIT':
                if (now - self.wait_start).nanoseconds >= 2_000_000_000:
                    self.stage = 'RETURN'
            elif self.stage == 'RETURN':
                self.return_velocity(cmd)
                if cmd.linear.x == 0.0 and self.distance <= 0.05:
                    self.stage = 'STOP'
        self.docking_velocity(cmd)
        self.publish_velocity(cmd)
        clearance = '--' if self.clearance is None else f'{self.clearance:.3f}'
        distance = '--' if self.distance is None else f'{self.distance:.3f}'
        self.get_logger().info(
            f'{self.stage} | Clearance: {clearance} m | Distance: {distance} m | Velocity: {cmd.linear.x:.2f} m/s',
            throttle_duration_sec=0.5)


def main():
    rclpy.init()
    node = RobotController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and hasattr(node, "pub"):
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
