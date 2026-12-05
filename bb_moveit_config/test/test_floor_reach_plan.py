"""
MoveIt plans and runs a reach to a floor point beside the base, and back to stow.

It launches the mock robot and move_group, asks pick_ik for a pose with the tool
point 6 cm past the deck edge and 3 cm above the floor, gripper pointing down,
plans to it with OMPL, runs it on arm_controller, and then plans and runs the
stow pose from robot.yaml.
"""
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan, GetPositionIK, ServoCommandType
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
import yaml

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
START_TIMEOUT = 90.0


def robot_yaml():
    return os.path.join(get_package_share_directory('bb_description'), 'config', 'robot.yaml')


@pytest.mark.launch_test
def generate_test_description():
    bringup = get_package_share_directory('bb_bringup')
    moveit = get_package_share_directory('bb_moveit_config')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'mock_robot.launch.py')),
            launch_arguments={'control': 'auto'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(moveit, 'launch', 'move_group.launch.py')),
            launch_arguments={'servo': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFloorReachPlan(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_floor_reach_plan')
        with open(robot_yaml()) as stream:
            cls.robot = yaml.safe_load(stream)
        cls.joints = {}
        cls.node.create_subscription(
            JointState, '/joint_states',
            lambda msg: cls.joints.update(zip(msg.name, msg.position)), 10)
        cls.ik = cls.node.create_client(GetPositionIK, '/compute_ik')
        cls.plan = cls.node.create_client(GetMotionPlan, '/plan_kinematic_path')
        cls.execute = ActionClient(cls.node, ExecuteTrajectory, '/execute_trajectory')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def call(self, client, request, timeout=30.0):
        self.assertTrue(client.wait_for_service(timeout_sec=START_TIMEOUT), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), f'{client.srv_name} did not answer')
        return future.result()

    def wait_for_robot(self):
        """Wait until the arm controller is up and the arm's joint states arrive."""
        controller = ActionClient(
            self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.assertTrue(controller.wait_for_server(timeout_sec=START_TIMEOUT),
                        'arm_controller did not start')
        controller.destroy()
        end = time.monotonic() + START_TIMEOUT
        while time.monotonic() < end and not all(j in self.joints for j in ARM_JOINTS):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(all(j in self.joints for j in ARM_JOINTS), 'no arm joint states')
        time.sleep(2.0)  # let move_group's state monitor catch up with the controllers

    def plan_and_run(self, goal):
        """Plan the arm to {joint: value} from where it is, run it, and check it got there."""
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = 'arm'
        plan.pipeline_id = 'ompl'
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = 10.0
        plan.max_velocity_scaling_factor = 0.5
        plan.max_acceleration_scaling_factor = 0.5
        plan.start_state.is_diff = True
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(value), tolerance_above=0.01,
                            tolerance_below=0.01, weight=1.0)
            for name, value in goal.items()])]
        # OMPL samples at random. Now and then a path that passed OMPL's own collision checks
        # fails move_group's denser ValidateSolution check after time parameterisation
        # (INVALID_MOTION_PLAN), so plan again a couple of times, as a skill would.
        for _ in range(3):
            response = self.call(self.plan, request).motion_plan_response
            if response.error_code.val != MoveItErrorCodes.INVALID_MOTION_PLAN:
                break
        self.assertEqual(response.error_code.val, MoveItErrorCodes.SUCCESS)
        self.assertGreater(len(response.trajectory.joint_trajectory.points), 1)

        self.assertTrue(self.execute.wait_for_server(timeout_sec=START_TIMEOUT))
        goal_future = self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=response.trajectory))
        rclpy.spin_until_future_complete(self.node, goal_future, timeout_sec=10.0)
        handle = goal_future.result()
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=60.0)
        self.assertTrue(result_future.done(), 'the trajectory did not finish')
        self.assertEqual(result_future.result().result.error_code.val, MoveItErrorCodes.SUCCESS)

        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if all(abs(self.joints.get(n, 1e9) - v) < 0.02 for n, v in goal.items()):
                return
        self.fail(f'arm did not reach {goal}: {self.joints}')

    def test_reach_floor_beside_the_base_then_stow(self):
        self.wait_for_robot()
        geo = self.robot['geometry']
        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.pose.position.x = geo['footprint_length'] / 2 + 0.06
        target.pose.position.z = 0.03
        # Gripper pointing straight down: the tool frame's z axis along -z of base_link.
        target.pose.orientation.y = 1.0
        target.pose.orientation.w = 0.0

        request = GetPositionIK.Request()
        request.ik_request.group_name = 'arm'
        request.ik_request.ik_link_name = 'tcp'
        request.ik_request.avoid_collisions = True
        request.ik_request.robot_state.is_diff = True
        request.ik_request.pose_stamped = target
        request.ik_request.timeout = Duration(sec=2)
        response = self.call(self.ik, request)
        self.assertEqual(response.error_code.val, MoveItErrorCodes.SUCCESS,
                         'pick_ik found no collision-free reach to the floor point')
        solution = dict(zip(response.solution.joint_state.name,
                            response.solution.joint_state.position))
        self.plan_and_run({name: solution[name] for name in ARM_JOINTS})

        self.plan_and_run(dict(zip(ARM_JOINTS, self.robot['arm_poses']['stow'])))

    def test_servo_is_up_for_jogging(self):
        client = self.node.create_client(ServoCommandType, '/servo_node/switch_command_type')
        self.assertTrue(client.wait_for_service(timeout_sec=START_TIMEOUT))
        response = self.call(client, ServoCommandType.Request(
            command_type=ServoCommandType.Request.JOINT_JOG))
        self.assertTrue(response.success)
