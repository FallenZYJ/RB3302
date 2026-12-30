import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus  # MODIFIED: check navigation result
import yaml
import time
import math

class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')


        #read landmarks.yaml
        with open('/home/ubuntu/rb3302_final_proj_code/student_ws/maps/landmarks.yaml') as f:
            self.landmarks = yaml.safe_load(f)

        #publish initial pose
        self.initial_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )

        #for sudden stop
        self.cmd_pub = self.create_publisher(
            Twist, 'cmd_vel', 10
        )

        #action client for navigation
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.get_logger().info('waiting for /navigate_to_pose action server...')
        self.nav_client.wait_for_server()
        self.get_logger().info('connect to /navigate_to_pose')

    def publish_initial_pose(self, square, yaw_deg = 0.0, yaw_cov = 0.5):
        #publish initial pose to the center of start square
        if square not in self.landmarks:
            self.get_logger().error(f'unknown start square {square}')
            return
        x = self.landmarks[square]['x']
        y = self.landmarks[square]['y']
        yaw = math.radians(yaw_deg)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw/2.0)
        msg.pose.pose.orientation.w = math.cos(yaw/2.0)

        msg.pose.covariance[0] = 0.05 #x
        msg.pose.covariance[7] = 0.05 #y
        msg.pose.covariance[35] = yaw_cov #yaw

        self.initial_pub.publish(msg)
        self.get_logger().info(f'publish initial pose {square}: x={x:.2f}, y={y:.2f}, yaw={yaw_deg} degree')


    def wait_for_amcl(self, timeout = 8.0):
        #can subscribe /amcl_pose to judge whether it has finished or not
        self.get_logger().info('waiting for amcl...')
        time.sleep(timeout)

    def navigate_to(self, square):
        #send navigation goal to the center of target square
        if square not in self.landmarks:
            self.get_logger().error(f'unknown start square {square}')
            return False

        x = self.landmarks[square]['x']
        y = self.landmarks[square]['y']

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0 #default orientation, can change

        self.get_logger().info(f'send goals {square}: x ={x:.2f}, y = {y:.2f}')
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error(f'target {square} rejected')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        # MODIFIED: check actual navigation result
        result = result_future.result()

        if result is None:
            self.get_logger().error(f'target {square}: no navigation result')
            return False

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'reach {square}')
            return True
        else:
            self.get_logger().error(
                f'target {square} navigation failed, status={result.status}'
            )
            return False

    def stop_robot(self):
        msg = Twist()
        self.cmd_pub.publish(msg)
        self.get_logger().info('send stop command')

    def run (self, start_square, rough_yaw, targets):
        #do a full task
        self.publish_initial_pose(start_square, rough_yaw)
        self.wait_for_amcl(timeout = 8.0)

        start_time = time.time()
        total_timeout = 160.0 #the total time cannot greater than 3min

        for target in targets:
            if time.time() - start_time > total_timeout:
                self.get_logger().warn('over 3 minutes, mission stop')
                break

            self.get_logger().info(f'towards goal {target}')
            success = self.navigate_to(target)
            if success:
                self.stop_robot()
                time.sleep(3.0)
            else:
                # MODIFIED: stop mission instead of skipping failed target
                self.get_logger().warn(f'target {target} fail, mission stop')
                break

        self.stop_robot()
        self.get_logger().info('mission complete')

def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    node.run(start_square = 'X', rough_yaw  = 1.0, targets = ['I', 'A', 'N', 'T'])#customise here!
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()