from math import hypot, atan2, inf, cos, sin, nan, isnan, pi

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_services_default
from geometry_msgs.msg import PoseStamped, TwistStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class Controller(Node):

    def __init__(self, node_name="controller"):
        # Node Constructor =============================================================
        super().__init__(node_name)

        # Lookahead subscriber
        # self._sub_lookahead = self.create_subscription(PoseStamped, "lookahead", self._callback_sub_lookahead, 2)

        # Tf2
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # cmd vel publisher
        self._pub_cmd_vel = self.create_publisher(TwistStamped, "cmd_vel", 2)

        # lookahead publisher
        self._pub_lookahead = self.create_publisher(PoseStamped, "lookahead", 2)

        # path subscriber
        self._path = []
        self._sub_path = self.create_subscription(Path, "path", self._callback_sub_path, 2)

        # States
        self.lookahead_x = 0.1
        self.lookahead_y = 0.0
        self.goal_ang = 0.0
        self.rbt_x = 0.0
        self.rbt_y = 0.0
        self.rbt_ang = 0.0

        # constants
        self.LOOKAHEAD_DISTANCE = 0.15 # lookahead to next point.
        self.ANGLE_THRESHOLD = pi / 180.0 * 15.0 # if the robot is facing the lookahead point (within this angle threshold), the robot will begin to move forward towards it.
        self.DISTANCE_LO_THRESHOLD = 0.02 # this distance should be smaller or equal to DISTANCE_THRESHOLD in behavior.
        self.DISTANCE_HI_THRESHOLD = 0.05 # this distance must be smaller than the lookahead distance
        self.FINAL_ANGLE_THRESHOLD = pi / 180.0 * 2.0 # this distance should be the same as the the FINAL_ANGLE_THRESHOLD in behavior.
        # initialize the distance threshold
        self.distance_threshold = self.DISTANCE_LO_THRESHOLD

        # begin controller
        self._timer = self.create_timer(0.05, self.controller)

    def controller(self):
        '''
        The motion controller. Three general states:
        1. If the robot is not facing the lookahead point, 
            rotate towards the point until it is roughly facing the point 
            (determined by ANGLE_THRESHOLD). Control only the angular velocity.
        2. If the robot is roughly facing the lookahead point, move towards it. 
            Control the linear and angular velocities.
        3. If the robot is very close to the lookahead point 
            (i.e. reaches the goal point), rotate towards the final angle. 
            Control the angular velocity.
        '''
        # Get the smoothly interpolated robot frame (and thus its position and heading)
        if not self.try_get_rbt_pose():
            return # wait for robot to be ready

        # Gets the lookahead based on the current path
        self.lookahead_x, self.lookahead_y, self.goal_ang = self.get_lookahead_and_angle()

        # publishes the lookahead so RViz can see it
        self.publish_lookahead(self.lookahead_x, self.lookahead_y, self.goal_ang)

        # Get angular error: the difference in angle between the robot and the lookahead
        dx = self.lookahead_x - self.rbt_x
        dy = self.lookahead_y - self.rbt_y
        ang_err = ang_diff(atan2(dy, dx), self.rbt_ang)

        # Get distance error: the distance from the robot to the lookahead
        distance_err = hypot(dx, dy)

        if distance_err > self.distance_threshold:
            self.distance_threshold = self.DISTANCE_LO_THRESHOLD

            ang_vel = 0.5 * ang_err
            ang_vel = clamp(ang_vel, -1.0, 1.0)

            lin_vel = 1.0 * distance_err
            lin_vel = clamp(lin_vel, -0.22, 0.22)

            # Adjust lin vel if robot is not facing lookahead point. Improve this with a smooth function!
            if abs(ang_err) > self.ANGLE_THRESHOLD:
                lin_vel = 0

        else: # Robot is very close (distance wise) to the goal point.
            # Temporarily set the distance threshold higher (hysteresis) so it doesn't trigger the previous if statement if it momentarily moves out of the preivous distance threshold
            self.distance_threshold = self.DISTANCE_HI_THRESHOLD

            # Rotate towards the goal_ang (the angle specified by the lookahead) if close to the lookahead
            goal_ang_err = ang_diff(self.goal_ang, self.rbt_ang)
            ang_vel = 1.0 * goal_ang_err
            ang_vel = clamp(ang_vel, -1.0, 1.0)

            lin_vel = 0

        self.move(lin_vel, ang_vel)

    def move(self, lin_vel: float, ang_vel: float):
        '''
        Moves the robot at a linear velocity and angular velocity
        
        :param lin_vel: Meters per second. Positive to move forward, negative to move back.
        :type lin_vel: float
        :param ang_vel: Radians per second. Positive to rotate left, negative to rotate right.
        :type ang_vel: float
        '''

        msg_cmd_vel = TwistStamped()
        msg_cmd_vel.header.stamp = self.get_clock().now().to_msg()
        msg_cmd_vel.twist.linear.x = float(lin_vel)
        msg_cmd_vel.twist.angular.z = float(ang_vel)
        self._pub_cmd_vel.publish(msg_cmd_vel)

    # def _callback_sub_lookahead(self, msg: PoseStamped):
    #     '''
    #     Copies the lookahead coordinates and the final angle to the controller everytime they are received from behavior.
        
    #     :param msg: The received message.
    #     :type msg: PoseStamped
    #     '''
    #     self.lookahead_x = msg.pose.position.x
    #     self.lookahead_y = msg.pose.position.y

    #     q = msg.pose.orientation
    #     sy_cp = 2.0 * q.w * q.z # x and y are zero
    #     cy_cp = 1.0 - 2.0 * q.z * q.z # y is zero
    #     self.goal_ang = atan2(sy_cp, cy_cp)

    def try_get_rbt_pose(self):
        '''
        Returns true if the robot pose is available, false otherwise.
        '''

        # Get the smoothly interpolated robot frame (and thus its position and heading)
        try:
            t = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except:
            self.get_logger().info("Waiting for robot tf to become available...")
            self.move(0.05, 0) # apply a small motion so that amcl starts publishing
            return False

        self.rbt_x = t.transform.translation.x
        self.rbt_y = t.transform.translation.y
        q = t.transform.rotation
        sy_cp = 2.0 * (q.w * q.z + q.x * q.y) # x and y are zero
        cy_cp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z) # y is zero
        self.rbt_ang = atan2(sy_cp, cy_cp)
        return True


    def publish_lookahead(self, lookahead_x: float, lookahead_y: float, goal_ang: float):
        '''
        Publishes the lookahead point and the a "final" angle for the robot to turn to.
        If the robot is able to reach the coordinates before another lookahead is published, the controller will turn the robot towards the final angle.
        
        :param lookahead_x: The x-coordinate (meters) of the lookahead point in the world frame.
        :type lookahead_x: float
        :param lookahead_y: The y-coordinate (meters) of the lookahead point in the world frame.
        :type lookahead_y: float
        :param goal_ang: The final angle (radians) to face in the world frame
        :type goal_ang: float
        '''

        lookahead_pose = PoseStamped()
        lookahead_pose.header.frame_id = "map"
        lookahead_pose.header.stamp = self.get_clock().now().to_msg()
        lookahead_pose.pose.position.x = lookahead_x
        lookahead_pose.pose.position.y = lookahead_y
        goal_ang = (goal_ang + pi) % (2*pi) - pi
        q = lookahead_pose.pose.orientation
        q.w = cos(goal_ang * 0.5)
        q.z = sin(goal_ang * 0.5)
        self._pub_lookahead.publish(lookahead_pose)

    def get_lookahead_and_angle(self):
        '''
        Gets the lookahead point that is a lookahead distance away from the robot. This point is in the direction of the goal along the path, from the closest point to the robot.
        If the goal (last point on the path) is closer than the lookahead distance, the goal point is chosen.
        If the path has not yet been received, the robot's coordinates are chosen.

        '''
        if not self._path:
            return (self.rbt_x, self.rbt_y, 0.0)
        
        # Get closest
        min_dist = inf
        min_idx = len(self._path) - 1
        for i, pose in enumerate(self._path):
            dx = pose.pose.position.x - self.rbt_x
            dy = pose.pose.position.y - self.rbt_y
            dist = hypot(dx, dy)
            if min_dist > dist:
                min_dist = dist
                min_idx = i

        # Get lookahead
        for i in range(min_idx, len(self._path)):
            pos = self._path[i].pose.position
            dx = pos.x - self.rbt_x
            dy = pos.y - self.rbt_y
            dist = hypot(dx, dy)
            if dist > self.LOOKAHEAD_DISTANCE:
                return (pos.x, pos.y, 0.0)
            
        goal_pose = self._path[-1]
        q = goal_pose.pose.orientation
        sy_cp = 2.0 * q.w * q.z # x and y are zero
        cy_cp = 1.0 - 2.0 * q.z * q.z # y is zero
        return (goal_pose.pose.position.x, goal_pose.pose.position.y, atan2(sy_cp, cy_cp))

    def _callback_sub_path(self, msg: Path):
        '''
        Subscriber callback that is called everytime a path is received from the path planner.
        
        :param msg: Description
        :type msg: Path
        '''
        self._path = msg.poses


def clamp(value: float | int, low: float | int, high: float | int):
    '''
    This function can be used to constrain `value` to be within `low` and `high` inclusive.
    If `value` is smaller than `low`, `low` is returned.
    If `value` is larger than `high`, `high` is returned.
    Otherwise, `value` is returned.

    :example:
    ```
    constrained_value = clamp(0.5, -0.3, 0.4) # 0.4 is returned.
    ```
    
    :param value: The value to constrain.
    :type value: float | int
    :param low: The lower bound, inclusive.
    :type low: float | int
    :param high: The higher bound, inclusive.
    :type high: float | int
    '''
    return max(min(value, high), low)

def ang_diff(goal_angle: float, initial_angle: float):
    '''
    Calculates the angular difference (radians) between the two angles. It is given by `goal_angle - initial_angle`, and with additional processing to ensure that the difference never exceeds -pi and pi radians.
    This has the effect of finding the shortest angular difference between the two angles.
    **This function should be used every time angles are subtracted**.

    :param goal_angle: An angle.
    :param initial_angle: The angle to subtract from `goal_angle`.
    '''
    diff = float(goal_angle) - float(initial_angle)
    return (diff + pi) % (2*pi) - pi


    

# Main Boiler Plate =============================================================
def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(Controller())
    rclpy.shutdown()


if __name__ == "__main__":
    main()