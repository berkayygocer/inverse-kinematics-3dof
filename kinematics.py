"""Forward and inverse kinematics of a 3-DOF robot arm.

Arm layout:
    theta1 - base rotation around the z axis (yaw)
    theta2 - shoulder pitch, measured from the horizontal
    theta3 - elbow pitch, measured relative to the upper arm
"""
import numpy as np

np.set_printoptions(precision=4, suppress=True)

# Link lengths (meters)
L1 = 0.10  # base height
L2 = 0.15  # upper arm
L3 = 0.10  # forearm


def forward_kinematics(theta1, theta2, theta3):
    """Return the end-effector position (x, y, z) for the given joint angles (radians)."""
    # Side view: a planar 2-link arm
    r = L2 * np.cos(theta2) + L3 * np.cos(theta2 + theta3)
    z = L1 + L2 * np.sin(theta2) + L3 * np.sin(theta2 + theta3)

    # Top view: rotate the horizontal reach r by the base angle
    x = r * np.cos(theta1)
    y = r * np.sin(theta1)

    return np.array([x, y, z])


def inverse_kinematics(x, y, z, elbow_up=True):
    """Return the joint angles (radians) that place the end-effector at (x, y, z).

    Raises ValueError if the target is outside the arm's workspace.
    """
    # 1) Base angle: top view
    theta1 = np.arctan2(y, x)

    # 2) Reduce to a 2D problem: side view
    r = np.hypot(x, y)  # horizontal distance from the base
    s = z - L1          # height relative to the shoulder

    # 3) Elbow angle: law of cosines
    D = (r**2 + s**2 - L2**2 - L3**2) / (2 * L2 * L3)
    if abs(D) > 1:
        raise ValueError(f"Target out of reach: ({x}, {y}, {z})")

    sin3 = np.sqrt(1 - D**2)
    if elbow_up:
        sin3 = -sin3
    theta3 = np.arctan2(sin3, D)

    # 4) Shoulder angle
    theta2 = np.arctan2(s, r) - np.arctan2(L3 * np.sin(theta3),
                                           L2 + L3 * np.cos(theta3))

    return np.array([theta1, theta2, theta3])


if __name__ == "__main__":
    target = np.array([0.15, 0.10, 0.20])
    print("Target:          ", target)

    for elbow_up in (True, False):
        angles = inverse_kinematics(*target, elbow_up=elbow_up)
        reached = forward_kinematics(*angles)
        label = "elbow-up  " if elbow_up else "elbow-down"
        print(f"{label} angles (deg): {np.degrees(angles)}"
              f"  -> FK check: {reached}  ok={np.allclose(target, reached)}")
