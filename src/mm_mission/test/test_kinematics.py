import math
import subprocess
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory

from mm_mission import kinematics as k


@pytest.mark.parametrize('x', [0.38, 0.42, 0.45, 0.50])
@pytest.mark.parametrize('y', [-0.08, 0.0, 0.08])
@pytest.mark.parametrize('z', [0.32, 0.42])
def test_inverse_round_trips_over_the_grasp_region(x, y, z):
    q = k.inverse(x, y, z)
    assert q is not None
    assert k.forward(q) == pytest.approx((x, y, z, math.pi), abs=1e-9)


def test_unreachable_target_is_rejected():
    assert k.inverse(1.5, 0.0, 0.3) is None


def test_dimensions_and_limits_match_the_urdf():
    urdf = get_package_share_directory('mm_description') + '/urdf/mobile_manipulator.urdf.xacro'
    root = ET.fromstring(subprocess.check_output(['xacro', urdf]))
    joints = {j.get('name'): j for j in root.findall('joint')}

    def height(name):
        return float(joints[name].find('origin').get('xyz').split()[2])

    shoulder = sum(map(height, ['base_joint', 'arm_column_joint', 'arm_yaw_joint', 'shoulder_joint']))
    assert shoulder == pytest.approx(k.SHOULDER_Z)
    assert height('elbow_joint') == pytest.approx(k.UPPER)
    assert height('wrist_joint') == pytest.approx(k.FOREARM)
    assert height('tcp_joint') == pytest.approx(k.TCP)
    for name, limits in zip(k.JOINTS, k.LIMITS):
        limit = joints[name].find('limit')
        assert (float(limit.get('lower')), float(limit.get('upper'))) == pytest.approx(limits)
