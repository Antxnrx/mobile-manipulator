"""Mission: navigate, detect, approach, pick, transport, release, return home."""
import math
import sys

import rclpy
from std_msgs.msg import String

from .robot import Robot, StepFailed

# Where to stand to look at each table, in the map frame. The object and the drop pad
# themselves are located by the camera.
HOME = (0.0, 0.0, 0.0)
PICK_VIEW = (4.20, -1.50, 0.0)
DROP_VIEW = (0.50, -1.40, -math.pi / 2)

STOW = (0.0, -0.6, 2.0, 1.2)
REACH = 0.45            # distance from base centre to target when manipulating
OPEN = 0.04
OBJECT_HEIGHT = 0.10
GRASP_BELOW_TOP = 0.04
CLEARANCE = 0.10        # hover height above grasp and release points
HELD_WIDTH = (0.040, 0.060)   # finger gap when holding the 50 mm object


class Mission(Robot):
    def __init__(self):
        super().__init__('mission')
        self.state_pub = self.create_publisher(String, 'mission/state', 10)

    def holding(self):
        return HELD_WIDTH[0] < self.gripper_width() < HELD_WIDTH[1]

    def require_held(self, when):
        self.spin(0.3)
        if not self.holding():
            raise StepFailed(f'object not held {when} (finger gap {self.gripper_width():.3f} m)')

    # --- steps -------------------------------------------------------------------------
    def navigate_to_object(self):
        self.go_to(*PICK_VIEW)

    def detect_object(self):
        self.get_logger().info('object at x=%.3f y=%.3f, top z=%.3f' % self.look_for('object'))

    def approach_object(self):
        self.approach('object', REACH)

    def pick(self):
        x, y, top = self.look_for('object')
        grasp_z = top - GRASP_BELOW_TOP
        self.add_table(x, y, top - OBJECT_HEIGHT)
        self.set_gripper(OPEN)
        self.move_tcp(x, y, grasp_z + CLEARANCE)
        self.move_tcp(x, y, grasp_z, direct=True, speed=0.2)
        self.set_gripper(0.0)
        self.require_held('after closing')
        self.attach_object()
        self.move_tcp(x, y, grasp_z + CLEARANCE, direct=True, speed=0.2)
        self.require_held('after lifting')
        self.move_arm(STOW, speed=0.3)
        self.require_held('after stowing')
        self.back_up(0.45)
        self.clear_scene()

    def recover_pick(self):
        """Let go, stow and back off so the next attempt starts with a clear view."""
        self.detach_object()
        self.set_gripper(OPEN)
        self.clear_scene()
        self.move_arm(STOW, speed=0.3)
        self.back_up(0.35)
        self.approach('object', REACH)

    def transport(self):
        self.go_to(*DROP_VIEW)
        self.require_held('after transport')

    def approach_drop_pad(self):
        self.approach('drop_pad', REACH)

    def release(self):
        x, y, top = self.look_for('drop_pad')
        z = top + OBJECT_HEIGHT - GRASP_BELOW_TOP + 0.005
        self.add_table(x, y, top)
        self.move_tcp(x, y, z + CLEARANCE, speed=0.3)
        self.move_tcp(x, y, z, direct=True, speed=0.2)
        self.require_held('before release')
        self.set_gripper(OPEN)
        self.detach_object()
        self.move_tcp(x, y, z + CLEARANCE, direct=True, speed=0.2)
        self.move_arm(STOW)
        self.clear_scene()
        self.set_gripper(0.0)
        ox, oy, _ = self.look_for('object')
        error = math.hypot(ox - x, oy - y)
        self.get_logger().info(f'object released {error * 100:.1f} cm from the pad centre')
        if error > 0.07:
            raise StepFailed('object is not on the drop pad')
        self.back_up(0.45)

    def return_home(self):
        self.go_to(*HOME)
        self.spin(1.0)   # let the base and the localization settle before reporting
        x, y, yaw = self.pose('map')
        self.get_logger().info(f'home: x={x:.3f} y={y:.3f} yaw={yaw:.3f}')

    # --- runner ------------------------------------------------------------------------
    def run(self):
        self.get_logger().info('waiting for the robot')
        self.wait_ready()
        # (step, attempts, recovery between attempts)
        plan = [
            (self.navigate_to_object, 3, None),
            (self.detect_object, 3, None),
            (self.approach_object, 2, None),
            (self.pick, 3, self.recover_pick),
            (self.transport, 1, None),
            (self.approach_drop_pad, 2, None),
            (self.release, 1, None),
            (self.return_home, 3, None),
        ]
        start = self.now()
        for step, attempts, recover in plan:
            name = step.__name__.upper()
            self.state_pub.publish(String(data=name))
            for attempt in range(1, attempts + 1):
                self.get_logger().info(f'[{self.now() - start:6.1f}s] {name} ({attempt}/{attempts})')
                try:
                    step()
                    break
                except StepFailed as e:
                    self.get_logger().warn(f'{name}: {e}')
                    if attempt == attempts:
                        raise
                    if recover:
                        recover()
        self.state_pub.publish(String(data='COMPLETE'))
        self.get_logger().info(f'[{self.now() - start:6.1f}s] MISSION COMPLETE')


def main():
    rclpy.init()
    mission = Mission()
    try:
        mission.run()
    except StepFailed as e:
        mission.state_pub.publish(String(data='FAILED'))
        mission.get_logger().error(f'MISSION FAILED: {e}')
        sys.exit(1)
    except KeyboardInterrupt:
        pass
