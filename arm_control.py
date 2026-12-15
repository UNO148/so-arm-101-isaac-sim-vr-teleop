"""Map one tracked hand to one simulated SO-ARM-101."""

import carb
import numpy as np
from isaacsim.core.prims import Articulation, RigidPrim
from isaacsim.core.utils.types import ArticulationActions
from scipy.spatial.transform import Rotation

import vr_config as cfg
from arm_kinematics import joint_limits, pose_and_jacobian, solve_ik, transform

HAND_AXES = Rotation.from_matrix(cfg.HAND_TO_ROBOT)


def as_vector(value):
    if hasattr(value, "numpy"):
        value = value.numpy()
    return np.asarray(value, dtype=float).reshape(-1)


def set_drive(robot, indices, stiffness, damping, effort):
    shape = (robot.count, len(indices))
    robot.set_gains(
        kps=np.full(shape, stiffness), kds=np.full(shape, damping),
        joint_indices=indices, save_to_usd=False,
    )
    robot.set_max_efforts(np.full(shape, effort), joint_indices=indices)


def find_tool(stage, robot_path, body_names):
    link = next((name for name in cfg.TOOL_LINKS if name in body_names), None)
    for prim in stage.Traverse():
        if prim.GetName() == link and str(prim.GetPath()).startswith(robot_path + "/"):
            return str(prim.GetPath())
    raise RuntimeError(f"Missing tool link under {robot_path}. Expected one of {cfg.TOOL_LINKS}")


class Gripper:
    def __init__(self, robot, index):
        self.robot = robot
        self.indices = np.array([index])
        set_drive(robot, self.indices, cfg.GRIPPER_STIFFNESS, cfg.GRIPPER_DAMPING, cfg.GRIPPER_EFFORT)
        self.previous = None
        self.hold_angle = None

    def set_effort(self, effort):
        self.robot.set_max_efforts(np.array([[effort]]), joint_indices=self.indices)

    def target_angle(self, desired, measured):
        if self.hold_angle is not None:
            if desired <= measured + cfg.RELEASE_GAP:
                return self.hold_angle
            self.set_effort(cfg.GRIPPER_EFFORT)
            self.hold_angle = None

        if desired >= measured:
            self.previous = None
            return desired

        # On a stall, return to the angle just before the last closing movement.
        if self.previous is None:
            self.safe_angle = measured
        elif self.previous - measured >= cfg.MIN_PROGRESS:
            self.safe_angle = self.previous
        elif measured - desired >= cfg.STALL_GAP:
            safe = max(measured, self.safe_angle)
            self.hold_angle = max(cfg.GRIPPER_CLOSED, safe - cfg.HOLD_PRELOAD)
            self.set_effort(cfg.HOLD_EFFORT)
            return self.hold_angle

        self.previous = measured
        return desired

    def update(self, trigger):
        desired = np.interp(trigger, [0, 1], [cfg.GRIPPER_CLOSED, cfg.GRIPPER_OPEN])
        measured = as_vector(self.robot.get_joint_positions(joint_indices=self.indices))[0]
        angle = self.target_angle(desired, measured)
        self.robot.apply_action(ArticulationActions(
            joint_positions=np.array([[angle]]), joint_indices=self.indices,
        ))


def limit_rotation(current, target):
    angle = (target * current.inv()).magnitude()
    if angle < cfg.ROTATION_DEADBAND:
        return current
    if angle <= cfg.MAX_ROTATION_STEP:
        return target

    # Interpolate along the shorter quaternion arc and normalize the result.
    start, end = current.as_quat(), target.as_quat()
    if start @ end < 0:
        end = -end
    return Rotation.from_quat(start + (end - start) * (cfg.MAX_ROTATION_STEP / angle))


class ArmController:
    def __init__(self, side, path, stage):
        self.side = side
        self.robot = Articulation(prim_paths_expr=path, name=f"arm_{side}", reset_xform_properties=False)
        self.robot.initialize()
        names = list(self.robot.dof_names)
        missing = set(cfg.ARM_JOINTS) - set(names)
        if missing:
            raise RuntimeError(f"Missing joints on {path}: {sorted(missing)}")
        self.indices = np.array([names.index(name) for name in cfg.ARM_JOINTS])
        set_drive(self.robot, self.indices, cfg.ARM_STIFFNESS, cfg.ARM_DAMPING, cfg.ARM_EFFORT)
        self.gripper = None
        if cfg.GRIPPER_JOINT in names:
            self.gripper = Gripper(self.robot, names.index(cfg.GRIPPER_JOINT))

        tool_path = find_tool(stage, path, self.robot.body_names)
        self.tool = RigidPrim(prim_paths_expr=tool_path, name=f"tool_{side}", reset_xform_properties=False)
        self.tool.initialize()
        self.hold_joints = self.read_joints()
        self.pressed_at = None
        self.calibrated = False
        self.ready_at = None
        self.hand_start = None
        self.moving = False
        self.last_update = 0.0
        self.hold()

    def read_joints(self):
        return as_vector(self.robot.get_joint_positions(joint_indices=self.indices)).copy()

    def hold(self):
        # Cancel residual velocity while waiting for deliberate hand movement.
        self.robot.apply_action(ArticulationActions(
            joint_positions=self.hold_joints[None, :],
            joint_velocities=np.zeros((1, len(self.indices))),
            joint_indices=self.indices,
        ))

    def calibrate(self, grip, now):
        if grip < cfg.GRIP_THRESHOLD:
            self.pressed_at = None
            if self.calibrated:
                self.ready_at = now + cfg.SETTLE_SECONDS
                carb.log_info(f"[{self.side}] Control enabled")
        elif self.pressed_at is None:
            self.pressed_at = now
        elif not self.calibrated and now - self.pressed_at >= cfg.GRIP_SECONDS:
            self.hold_joints = self.read_joints()
            self.limits = joint_limits(self.hold_joints)
            tool_pose, _, _ = pose_and_jacobian(self.hold_joints, np.eye(4))
            self.base_in_tool = np.linalg.inv(tool_pose)
            self.calibrated = True
            carb.log_info(f"[{self.side}] Calibrated. Release Grip")

    def set_reference(self, hand):
        # Keep the captured joints fixed as the measured tool pose settles.
        position, quaternion = self.tool.get_world_poses()
        self.tool_start = as_vector(position).copy()
        self.tool_rotation = Rotation.from_quat(as_vector(quaternion), scalar_first=True)
        self.base_pose = transform(self.tool_start, self.tool_rotation) @ self.base_in_tool
        self.hand_start = hand.position.copy()
        self.hand_rotation = hand.rotation
        self.target_position = self.tool_start.copy()
        self.target_rotation = self.tool_rotation

    def track_hand(self, hand):
        movement = hand.position - self.hand_start
        rotation = hand.rotation * self.hand_rotation.inv()
        if not self.moving:
            if np.linalg.norm(movement) < cfg.START_DISTANCE and rotation.magnitude() < cfg.START_ANGLE:
                self.hold()
                return
            self.moving = True

        desired = self.tool_start + cfg.MOVE_SCALE * HAND_AXES.apply(movement)
        offset = desired - self.target_position
        distance = np.linalg.norm(offset)
        if distance >= cfg.POSITION_DEADBAND:
            self.target_position += offset * min(1.0, cfg.MAX_POSITION_STEP / distance)
        desired_rotation = HAND_AXES * rotation * HAND_AXES.inv() * self.tool_rotation
        self.target_rotation = limit_rotation(self.target_rotation, desired_rotation)
        command = solve_ik(
            self.read_joints(), self.base_pose, self.limits, self.target_position, self.target_rotation,
        )
        self.robot.apply_action(ArticulationActions(
            joint_positions=command[None, :], joint_indices=self.indices,
        ))

    def update(self, hand, now):
        if self.ready_at is None:
            if hand is not None:
                self.calibrate(hand.grip, now)
            if self.ready_at is None:
                self.hold()
                return
        elif hand is None or now - self.last_update < 1 / cfg.CONTROL_HZ:
            return

        self.last_update = now
        if self.hand_start is None or now < self.ready_at:
            self.set_reference(hand)
            self.hold()
            return
        self.track_hand(hand)
        if self.gripper is not None:
            self.gripper.update(hand.trigger)
