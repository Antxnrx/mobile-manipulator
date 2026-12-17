"""Drive a tour of both rooms so SLAM can build the map (run with slam:=true)."""
import math
import sys

import rclpy

from .robot import Robot, StepFailed

TOUR = [(1.2, 0.8, 0.0), (3.5, 0.5, 0.0), (5.3, 0.3, math.pi / 2), (5.3, 2.2, math.pi),
        (4.2, -0.6, -math.pi / 2), (4.2, -1.5, 0.0), (3.4, -2.3, math.pi / 2),
        (3.5, 0.5, math.pi), (1.2, 0.8, math.pi), (-0.7, 1.8, -math.pi / 2),
        (-0.7, -1.8, 0.0), (0.5, -1.4, -math.pi / 2), (1.6, -1.0, math.pi / 2), (0.0, 0.0, 0.0)]


def main():
    rclpy.init()
    robot = Robot('map_tour')
    robot.wait_ready()
    missed = 0
    for stop in TOUR:
        try:
            robot.go_to(*stop)
            robot.get_logger().info('reached %.1f %.1f' % stop[:2])
        except StepFailed as e:
            missed += 1
            robot.get_logger().warn(f'skipping {stop[:2]}: {e}')
    robot.get_logger().info(f'TOUR DONE, {missed} stops missed')
    sys.exit(1 if missed > 3 else 0)
