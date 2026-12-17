"""Blocking helpers over Nav2, MoveIt, the gripper and the base."""
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PointStamped, PoseStamped, TwistStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from . import kinematics

BASE = 'base_footprint'
FINGERS = ['left_finger_joint', 'right_finger_joint']
GRIPPER_LINKS = ['gripper_base', 'left_finger', 'right_finger']


class StepFailed(Exception):
    """A mission step did not achieve its goal."""


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def primitive(object_id, kind, dimensions, frame, xyz):
    obj = CollisionObject(id=object_id, operation=CollisionObject.ADD)
    obj.header.frame_id = frame
    obj.primitives = [SolidPrimitive(type=kind, dimensions=dimensions)]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.w = 1.0
    obj.primitive_poses = [pose]
    return obj


class Robot(Node):
    def __init__(self, name):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    'gripper_controller/follow_joint_trajectory')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.nav_active = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.cmd = self.create_publisher(TwistStamped, 'diff_drive_controller/cmd_vel', 5)
        self.joints = {}
        self.seen = {}
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10)
        for target in ('object', 'drop_pad'):
            self.create_subscription(PointStamped, f'detections/{target}',
                                     lambda m, t=target: self.seen.__setitem__(t, m), 5)

    def _on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    # --- time and plumbing -------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin(self, seconds=0.0):
        """Process callbacks for at least this much simulated time."""
        end = self.now() + seconds
        rclpy.spin_once(self, timeout_sec=0.05)
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, ready, timeout, what):
        """Poll `ready` for up to `timeout` wall-clock seconds."""
        end = time.monotonic() + timeout
        while not ready():
            if time.monotonic() > end:
                raise StepFailed(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def _await(self, future, timeout, what):
        self.wait_until(future.done, timeout, what)
        return future.result()

    def _run_action(self, client, goal, timeout, what):
        if not client.wait_for_server(timeout_sec=60.0):
            raise StepFailed(f'{what}: action server unavailable')
        handle = self._await(client.send_goal_async(goal), 30, f'{what} acceptance')
        if not handle.accepted:
            raise StepFailed(f'{what}: goal rejected')
        try:
            return self._await(handle.get_result_async(), timeout, what)
        except StepFailed:
            self._await(handle.cancel_goal_async(), 10, f'{what} cancellation')
            raise

    def wait_ready(self, timeout=240):
        self._wait_nav_active(timeout)
        self.wait_until(self.move_group.server_is_ready, timeout, 'MoveIt')
        self.wait_until(lambda: set(kinematics.JOINTS + FINGERS) <= set(self.joints),
                        timeout, 'joint states')
        self.wait_until(lambda: self.tf.can_transform('map', BASE, Time()), timeout, 'localization')

    def _wait_nav_active(self, timeout):
        """The action server exists before Nav2 is active, and rejects goals until then."""
        end = time.monotonic() + timeout
        self.wait_until(self.nav_active.service_is_ready, timeout, 'Nav2')
        while not self._await(self.nav_active.call_async(Trigger.Request()), 30, 'Nav2 status').success:
            if time.monotonic() > end:
                raise StepFailed('Nav2 did not become active')
            rclpy.spin_once(self, timeout_sec=0.5)

    # --- base --------------------------------------------------------------------------
    def pose(self, frame):
        try:
            t = self.tf.lookup_transform(frame, BASE, Time()).transform
        except TransformException as e:
            raise StepFailed(f'no {frame} pose: {e}') from e
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def go_to(self, x, y, yaw, timeout=600):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        result = self._run_action(self.nav, goal, timeout, 'navigation')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise StepFailed(f'navigation ended with status {result.status}')

    def drive(self, v, w=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = BASE
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    def stop(self):
        for _ in range(5):
            self.drive(0.0)
            self.spin(0.05)
        self.spin(0.5)

    def back_up(self, distance, speed=0.15):
        x0, y0, _ = self.pose('odom')
        deadline = self.now() + 3 * distance / speed
        try:
            while True:
                x, y, _ = self.pose('odom')
                if math.hypot(x - x0, y - y0) >= distance:
                    return
                if self.now() > deadline:
                    raise StepFailed('backing up made no progress')
                self.drive(-speed)
                self.spin(0.05)
        finally:
            self.stop()

    # --- perception --------------------------------------------------------------------
    def look_for(self, target, timeout=6.0):
        """Average three fresh detections, taken while standing still: (x, y, z) in BASE."""
        start, samples, last = self.now(), [], None
        while len(samples) < 3:
            if self.now() - start > timeout:
                raise StepFailed(f'{target} not visible')
            self.spin(0.05)
            msg = self.seen.get(target)
            if msg is not None and msg is not last and Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 > start:
                samples.append((msg.point.x, msg.point.y, msg.point.z))
                last = msg
        return tuple(sum(axis) / len(samples) for axis in zip(*samples))

    def approach(self, target, distance, timeout=40.0):
        """Drive until the target is `distance` ahead, re-aiming on each detection."""
        goal, last = None, None
        start = self.now()
        self.look_for(target)
        try:
            while True:
                if self.now() - start > timeout:
                    raise StepFailed(f'could not approach {target}')
                x, y, yaw = self.pose('odom')
                msg = self.seen[target]
                if msg is not last:
                    # Anchor the target in odom so motion between frames is accounted for
                    try:
                        t = self.tf.lookup_transform('odom', BASE, Time.from_msg(msg.header.stamp)).transform
                        a = yaw_of(t.rotation)
                        goal = (t.translation.x + msg.point.x * math.cos(a) - msg.point.y * math.sin(a),
                                t.translation.y + msg.point.x * math.sin(a) + msg.point.y * math.cos(a))
                        last = msg
                    except TransformException:
                        pass
                if goal is None:
                    self.spin(0.05)
                    continue
                dx, dy = goal[0] - x, goal[1] - y
                error = math.hypot(dx, dy) - distance
                bearing = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
                if abs(error) < 0.01 and abs(bearing) < 0.06:
                    return
                v = max(-0.1, min(0.18, 0.8 * error)) if abs(bearing) < 0.25 else 0.0
                if 0.0 < abs(v) < 0.03:
                    v = math.copysign(0.03, v)
                if abs(error) < 0.01:
                    v = 0.0
                self.drive(v, max(-0.5, min(0.5, 1.5 * bearing)))
                self.spin(0.05)
        finally:
            self.stop()

    # --- arm ---------------------------------------------------------------------------
    def move_arm(self, q, direct=False, speed=0.5):
        """Plan and execute to joint angles. `direct` uses a straight joint-space move."""
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = 'arm'
        r.pipeline_id = 'pilz_industrial_motion_planner' if direct else 'ompl'
        r.planner_id = 'PTP' if direct else ''
        r.num_planning_attempts = 3
        r.allowed_planning_time = 10.0
        r.max_velocity_scaling_factor = speed
        r.max_acceleration_scaling_factor = speed
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(p), tolerance_above=0.002,
                            tolerance_below=0.002, weight=1.0)
            for n, p in zip(kinematics.JOINTS, q)])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        code = self._run_action(self.move_group, goal, 240, 'arm motion').result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise StepFailed(f'arm motion failed with MoveIt code {code}')

    def move_tcp(self, x, y, z, **kwargs):
        """Move the grasp point, gripper pointing straight down."""
        q = kinematics.inverse(x, y, z)
        if q is None:
            raise StepFailed(f'({x:.2f}, {y:.2f}, {z:.2f}) is out of reach')
        self.move_arm(q, **kwargs)

    def set_gripper(self, opening, seconds=1.5):
        """Move each finger to `opening` metres from the centre line."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = FINGERS
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[opening, opening],
            time_from_start=DurationMsg(sec=int(seconds), nanosec=int(seconds % 1 * 1e9)))]
        self._run_action(self.gripper, goal, 120, 'gripper')
        self.spin(0.7)

    def gripper_width(self):
        return sum(self.joints[f] for f in FINGERS)

    # --- planning scene ----------------------------------------------------------------
    def _apply(self, objects=(), attached=()):
        if not self.scene.wait_for_service(timeout_sec=30.0):
            raise StepFailed('planning scene service unavailable')
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        scene.robot_state.attached_collision_objects = list(attached)
        result = self._await(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)),
                             30, 'planning scene')
        if not result.success:
            raise StepFailed('planning scene update rejected')

    def add_table(self, x, y, top):
        """Block out the table under a target that sits 9 cm in from its front edge."""
        height = top - 0.01
        self._apply([primitive('table', SolidPrimitive.BOX, [0.40, 0.60, height],
                               BASE, (x + 0.11, y, height / 2))])

    def clear_scene(self):
        self._apply([CollisionObject(id='', operation=CollisionObject.REMOVE)])

    def attach_object(self):
        obj = primitive('held', SolidPrimitive.CYLINDER, [0.10, 0.025], 'tcp', (0, 0, 0.01))
        self._apply(attached=[AttachedCollisionObject(
            link_name='tcp', object=obj, touch_links=GRIPPER_LINKS)])

    def detach_object(self):
        gone = AttachedCollisionObject(link_name='tcp')
        gone.object.id = 'held'
        gone.object.operation = CollisionObject.REMOVE
        self._apply(attached=[gone])
        self._apply([CollisionObject(id='held', operation=CollisionObject.REMOVE)])
