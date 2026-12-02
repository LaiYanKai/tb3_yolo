from math import hypot, cos, sin, atan2, pi, inf
from enum import Enum
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_services_default
from rclpy.time import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Int64MultiArray
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class State(Enum):
    END = 0
    GO_TO_SIGN_1 = 1
    GO_TO_SIGN_2 = 2
    GO_TO_SIGN_3 = 3
    GO_TO_END = 4

    CAPTURE = 10
    GO_TO_NEXT_SIGN = 11

    LEFT = 20
    RIGHT = 21

    SPIN_LEFT_A = 31
    SPIN_LEFT_B = 32
    SPIN_RIGHT_A = 33
    SPIN_RIGHT_B = 34

class Behavior(Node):

    def __init__(self, node_name="behavior"):
        # Node Constructor =============================================================
        super().__init__(node_name)

        # Parameters (hardcoded)
        self._plan_period = Duration(seconds=0.5)

        # Tf2
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # YOLO Result Subscriber
        self._sub_yolo_result = self.create_subscription(Int64MultiArray, "yolo/result", self._callback_yolo_result, 2)

        # Path request publisher
        self._pub_path_request = self.create_publisher(Path, "path_request", 2)

        # Handles: Timers
        # Start the initial delay
        self._timer = self.create_timer(1.0, self.delay_start) # every 1s, call self.delay_start()
        self._cnt_delay_start = 5 # number of times self.delay_start() will be called

        # Other Instance Variables
        self._last_plan_time = self.get_clock().now()
        
        self.rbt_x = 0.0
        self.rbt_y = 0.0
        self.rbt_ang = 0.0
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_ang = 0.0
        self.state = None
        self.at_sign = 0
        
        # constants
        self.GOAL_ANGLE_THRESHOLD = np.pi / 180.0 * 2.0 # 2 degree
        self.DISTANCE_THRESHOLD = 0.05 # 5 cm
        
        # Transition to the first sign
        self.transition_state_to(State.GO_TO_SIGN_1)


    def transition_state_to(self, new_state: State):
        '''
        Called every time a state completes and is ready to transition to the next state. 
        The goal point for the next state should be tuned in this function.
        
        :param new_state: The state to transition to.
        :type new_state: State
        '''
        # overwrite the current state
        self.state = new_state

        # set the goal point before transition to the new state
        if new_state == State.GO_TO_SIGN_1:
            self.goal_x = 0.3 # 2.0
            self.goal_y = -0.1 # 0.2
            self.goal_ang = - pi / 180.0 * 2.0
        elif new_state == State.GO_TO_SIGN_2:
            self.goal_x = 0.5 # 3.0
            self.goal_y = -0.1 # 1.0
            self.goal_ang = -pi / 180 * 175
        elif new_state == State.GO_TO_SIGN_3:
            self.goal_x = 0.4 # 2.0
            self.goal_y = 0.0 # 1.0
            self.goal_ang = pi/2
        elif new_state == State.GO_TO_END:
            self.goal_x = 0.0
            self.goal_y = 0.0
            self.goal_ang = 0.0
        elif new_state == State.LEFT:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang + pi
        elif new_state == State.RIGHT:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang - pi
        elif new_state == State.SPIN_LEFT_A:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang - pi * 0.75 # 135 deg right
        elif new_state == State.SPIN_LEFT_B:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang - pi * 0.75 # 135 deg right
        elif new_state == State.SPIN_RIGHT_A:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang + pi * 0.75 # 135 deg right
        elif new_state == State.SPIN_RIGHT_B:
            self.goal_x = self.rbt_x
            self.goal_y = self.rbt_y
            self.goal_ang = self.rbt_ang + pi * 0.75 # 135 deg right
        elif new_state == State.CAPTURE:
            pass
        elif new_state == State.GO_TO_NEXT_SIGN:
            pass
        elif new_state == State.END:
            pass
        self.get_logger().info(f"Transitioned to [{self.state.name}]")


    def finite_state_machine(self):
        '''
        The callback implementing the state machine. The callback should complete quickly and within 0.05s.
        The callback checks if the terminating condition for each state is reached, before calling `transition_state_to()` to transition to the next state.
        '''

        if not self.try_get_rbt_pose():
            return # wait until the robot is ready.
        
        if self.state == State.GO_TO_SIGN_1:
            if self.rbt_close_to_goal(self.DISTANCE_THRESHOLD) and self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.at_sign = 1
                self.transition_state_to(State.CAPTURE)
        
        elif self.state == State.GO_TO_SIGN_2:
            if self.rbt_close_to_goal(self.DISTANCE_THRESHOLD) and self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.at_sign = 2
                self.transition_state_to(State.CAPTURE)

        elif self.state == State.GO_TO_SIGN_3:
            if self.rbt_close_to_goal(self.DISTANCE_THRESHOLD) and self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.at_sign = 3
                self.transition_state_to(State.CAPTURE)

        elif self.state == State.GO_TO_END:
            if self.rbt_close_to_goal(self.DISTANCE_THRESHOLD) and self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.END)

        elif self.state == State.CAPTURE:
            self.transition_state_to(State.GO_TO_NEXT_SIGN)
            if self.image_class == 0: # class 0 seen
                self.get_logger().info(f"Saw Image Class={self.image_class}")
                self.transition_state_to(State.SPIN_LEFT_A)
            elif self.image_class == 1: # class 1 seen
                self.get_logger().info(f"Saw Image Class={self.image_class}")
                self.transition_state_to(State.SPIN_RIGHT_A)
            else: # nothing seen
                self.get_logger().info(f"Saw nothing")
                self.transition_state_to(State.GO_TO_NEXT_SIGN)
        
        elif self.state == State.GO_TO_NEXT_SIGN:
            if self.at_sign == 1:
                self.transition_state_to(State.GO_TO_SIGN_2)
            elif self.at_sign == 2:
                self.transition_state_to(State.GO_TO_SIGN_3)
            else:
                self.transition_state_to(State.GO_TO_END)

        elif self.state == State.LEFT:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.GO_TO_NEXT_SIGN)

        elif self.state == State.RIGHT:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.GO_TO_NEXT_SIGN)

        elif self.state == State.SPIN_LEFT_A:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.SPIN_LEFT_B)

        elif self.state == State.SPIN_LEFT_B:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.GO_TO_NEXT_SIGN)

        elif self.state == State.SPIN_RIGHT_A:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.SPIN_RIGHT_B)

        elif self.state == State.SPIN_RIGHT_B:
            if self.rbt_ang_close_to_goal_ang(self.GOAL_ANGLE_THRESHOLD):
                self.transition_state_to(State.GO_TO_NEXT_SIGN)

        elif self.state == State.END:
            self.get_logger().info("COMPLETE!!!")
            self.destroy_timer(self._timer)

        else:
            self.get_logger().warn("STATE IS NOT CODED! NOTHING DONE!")

        # Request a path at regular intervals (by default, a plan is requested every 1s)
        self._request_plan(self.rbt_x, self.rbt_y, self.goal_x, self.goal_y, self.goal_ang)
            
    def rbt_close_to_goal(self, threshold=0.05):
        '''
        Returns true if the robot is at the goal point.
        
        :param threshold: If the robot is within this threshold distance (meters) from the goal point, the robot is considered to be on the goal point.
        '''
        return hypot(self.goal_x - self.rbt_x, self.goal_y - self.rbt_y) < threshold

    def rbt_ang_close_to_goal_ang(self, threshold=0.034):
        '''
        Returns true if the robot is facing the same direction as the final goal angle.
        
        :param threshold: If the robot's heading is within a threshold angle (radians) from the final goal angle, the robot is considered to be facing the same direction.
        '''
        return abs(ang_diff(self.goal_ang, self.rbt_ang)) < threshold
    
    def try_get_rbt_pose(self):
        '''
        Returns true if the robot pose is available, false otherwise.
        '''

        # Get the smoothly interpolated robot frame (and thus its position and heading)
        try:
            t = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except:
            self.get_logger().info("Waiting for robot tf to become available...")
            return False
        self.rbt_x = t.transform.translation.x
        self.rbt_y = t.transform.translation.y
        q = t.transform.rotation
        sy_cp = 2.0 * (q.w * q.z + q.x * q.y) # x and y are zero
        cy_cp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z) # y is zero
        self.rbt_ang = atan2(sy_cp, cy_cp)
        return True
    
    def _request_plan(self, rbt_x: float, rbt_y: float, goal_x: float, goal_y: float, goal_ang: float):
        '''
        Requests for a path at regular intervals, determined by self._plan_period. The path found accounts for inflation zones.
        
        :param rbt_x: The x-coordinate (meters) of the starting point in the world frame.
        :type rbt_x: float
        :param rbt_y: The y-coordinate (meters) of the starting point in the world frame.
        :type rbt_y: float
        :param goal_x: The x-coordinate (meters) of the goal point in the world frame.
        :type goal_x: float
        :param goal_y: The y-coordinate (meters) of the goal point in the world frame.
        :type goal_y: float
        :param goal_ang: The yaw (radians) of the goal point in the world frame.
        :type goal_ang: float
        '''
        # silently return if none of the coords are received from the subscribers
        
        # return if not time to replan
        if self.get_clock().now() - self._last_plan_time < self._plan_period:
            return
        
        # set next time to plan
        while self._last_plan_time < self.get_clock().now():
            self._last_plan_time += self._plan_period

        # create a new message for publishing
        msg_path_request = Path()
        msg_path_request.header.stamp = self.get_clock().now().to_msg()
        msg_path_request.header.frame_id = "map"
        rbt_pose = PoseStamped()
        rbt_pose.pose.position.x = rbt_x
        rbt_pose.pose.position.y = rbt_y
        goal_pose = PoseStamped()
        goal_pose.pose.position.x = goal_x
        goal_pose.pose.position.y = goal_y
        goal_pose.pose.orientation.w = cos(goal_ang / 2.0)
        goal_pose.pose.orientation.z = sin(goal_ang / 2.0)
        msg_path_request.poses = [rbt_pose, goal_pose]

        # publish the message
        # self.get_logger().info(f"Sending Path Planning Request from Rbt @ ({rbt_x:7.3f}, {rbt_y:7.3f}) to Goal @ ({goal_x:7.3f}, {goal_y:7.3f})")
        self._pub_path_request.publish(msg_path_request)

    def delay_start(self):
        self.get_logger().info(f"Starting in {self._cnt_delay_start}...")
        self._cnt_delay_start -= 1

        # start fsm when delay completes
        if self._cnt_delay_start <= 0:
            self.destroy_timer(self._timer)
            self._timer = self.create_timer(0.2, self.finite_state_machine) 

    
    def _callback_yolo_result(self, msg: Int64MultiArray):
        '''
        Subscriber callback for YOLO sign classes
        '''

        self.image_class = msg.data[0]

    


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
    rclpy.spin(Behavior())
    rclpy.shutdown()


if __name__ == "__main__":
    main()