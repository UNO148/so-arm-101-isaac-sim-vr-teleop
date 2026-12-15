"""SO-ARM-101 forward kinematics and position-first inverse kinematics."""

import numpy as np
from scipy.spatial.transform import Rotation

import vr_config as cfg


def transform(position, rotation):
    pose = np.eye(4)
    pose[:3, :3] = rotation.as_matrix()
    pose[:3, 3] = position
    return pose


# Fixed transforms from the URDF, in ARM_JOINTS order. Each joint turns about local Z.
JOINT_OFFSETS = np.array([
    [0.0388353, -8.97657e-09, 0.0624],
    [-0.0303992, -0.0182778, -0.0542],
    [-0.11257, -0.028, 1.73763e-16],
    [-0.1349, 0.0052, 3.62355e-17],
    [5.55112e-17, -0.0611, 0.0181],
])
JOINT_ROTATIONS = Rotation.from_euler("xyz", [
    [3.14159, 4.18253e-17, -3.14159],
    [-1.5708, -1.5708, 0.0],
    [-3.63608e-16, 8.74301e-16, 1.5708],
    [4.02456e-15, 8.67362e-16, -1.5708],
    [1.5708, 0.0486795, 3.14159],
]).as_matrix()
TOOL_OFFSET = transform([-0.0079, -0.000218121, -0.0981274], Rotation.from_euler("y", 3.14159))


def pose_and_jacobian(joints, base):
    """Compute tool pose and both Jacobian blocks in the frame of base."""
    pose = base.copy()
    origins = np.empty_like(JOINT_OFFSETS)
    axes = np.empty_like(JOINT_OFFSETS)
    rotations = JOINT_ROTATIONS @ Rotation.from_euler("z", joints[:, None]).as_matrix()
    for index, rotation in enumerate(rotations):
        pose[:3, 3] += pose[:3, :3] @ JOINT_OFFSETS[index]
        pose[:3, :3] = pose[:3, :3] @ rotation
        origins[index] = pose[:3, 3]
        axes[index] = pose[:3, 2]
    tool = pose @ TOOL_OFFSET
    linear = np.cross(axes, tool[:3, 3] - origins)
    return tool, linear.T, axes.T


def joint_limits(joints):
    """Preserve the elbow bend direction when calibration starts away from straight."""
    lower = np.array(cfg.JOINT_MIN) + cfg.JOINT_MARGIN
    upper = np.array(cfg.JOINT_MAX) - cfg.JOINT_MARGIN
    elbow = cfg.ARM_JOINTS.index("elbow_flex")
    if joints[elbow] >= cfg.ELBOW_CAPTURE:
        lower[elbow] = max(lower[elbow], cfg.ELBOW_GUARD)
    elif joints[elbow] <= -cfg.ELBOW_CAPTURE:
        upper[elbow] = min(upper[elbow], -cfg.ELBOW_GUARD)
    return lower, upper


def solve_ik(joints, base, limits, target_position, target_rotation):
    tool, linear, angular = pose_and_jacobian(joints, base)
    position_error = target_position - tool[:3, 3]
    rotation_error = target_rotation * Rotation.from_matrix(tool[:3, :3]).inv()

    # Reuse the position SVD for damping, the least-squares step and its null space.
    left, values, right_t = np.linalg.svd(linear)
    proximity = max(0.0, 1.0 - values[-1] / cfg.SINGULARITY_THRESHOLD)
    damping = cfg.DLS_DAMPING + proximity * (cfg.MAX_DAMPING - cfg.DLS_DAMPING)
    weights = values / (values**2 + damping**2)
    position_step = right_t[:3].T @ (weights * (left.T @ position_error))

    # Only the two remaining joint directions may adjust orientation.
    basis = right_t[3:].T
    projected = angular @ basis
    rotation_step = basis @ np.linalg.solve(
        projected.T @ projected + damping**2 * np.eye(2),
        projected.T @ rotation_error.as_rotvec(),
    )
    step = cfg.STEP_GAIN * (cfg.POSITION_GAIN * position_step + cfg.ROTATION_GAIN * rotation_step)
    command = joints + np.clip(step, -cfg.MAX_JOINT_STEP, cfg.MAX_JOINT_STEP)
    return np.clip(command, *limits)
