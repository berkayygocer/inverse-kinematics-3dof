"""Unit tests for the kinematics module. Run with: pytest"""
import numpy as np
import pytest

from kinematics import L1, L2, L3, forward_kinematics, inverse_kinematics


def test_fk_zero_pose_points_along_x():
    np.testing.assert_allclose(forward_kinematics(0, 0, 0), [L2 + L3, 0, L1], atol=1e-12)


def test_fk_arm_straight_up():
    np.testing.assert_allclose(forward_kinematics(0, np.pi / 2, 0), [0, 0, L1 + L2 + L3], atol=1e-12)


@pytest.mark.parametrize("elbow_up", [True, False])
def test_ik_fk_round_trip(elbow_up):
    """IK followed by FK must return to the original target for random reachable points."""
    rng = np.random.default_rng(seed=0)
    for _ in range(200):
        angles = [rng.uniform(-np.pi, np.pi),
                  rng.uniform(-np.pi / 2, np.pi / 2),
                  rng.uniform(-np.pi + 0.1, -0.1)]
        target = forward_kinematics(*angles)
        solution = inverse_kinematics(*target, elbow_up=elbow_up)
        np.testing.assert_allclose(forward_kinematics(*solution), target, atol=1e-9)


def test_unreachable_target_raises():
    with pytest.raises(ValueError):
        inverse_kinematics(0.5, 0, 0.1)
