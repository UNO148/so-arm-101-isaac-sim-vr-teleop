"""SO-ARM-101 settings. Distances are in meters, angles in radians."""

import os
from pathlib import Path

ASSETS = Path(__file__).resolve().parent / "assets"
SIM_ROOT = Path(os.getenv("ISAAC_SIM_ROOT") or os.getenv("ISAAC_PATH") or Path.home() / "isaac_sim_6.0")
XR_EXPERIENCE = Path(os.getenv("XR_EXPERIENCE") or SIM_ROOT / "apps/isaacsim.exp.base.xr.vr.kit")
USD_STAGE = Path(os.getenv("USD_STAGE_PATH") or ASSETS / "soarm_6.0.usd")
ROBOT_PATHS = {"left": "/World/so_arm_101_left", "right": "/World/so_arm_101_right"}
TOOL_LINKS = ("gripper_frame_link", "gripper_link")
ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
GRIPPER_JOINT = "gripper"

VIEW_POSITION = (-1.2, 0.0, 1.0)
VIEW_TARGET = (-0.2, 0.0, 0.0)
PHYSICS_HZ = 120
RENDER_HZ = 60
CONTROL_HZ = 90

# OpenXR (x, y, z) -> robot (-z, -x, y)
HAND_TO_ROBOT = ((0, 0, -1), (-1, 0, 0), (0, 1, 0))
GRIP_THRESHOLD = 0.75
GRIP_SECONDS = 1.0
SETTLE_SECONDS = 0.5
MOVE_SCALE = 0.8
START_DISTANCE = 0.006
START_ANGLE = 0.04
POSITION_DEADBAND = 0.002
ROTATION_DEADBAND = 0.012
MAX_POSITION_STEP = 0.06
MAX_ROTATION_STEP = 0.25

# Arm drive and inverse kinematics
ARM_STIFFNESS = 8000.0
ARM_DAMPING = 800.0
ARM_EFFORT = 80.0
JOINT_MIN = (-1.91986, -1.74533, -1.69, -1.65806, -2.74385)
JOINT_MAX = (1.91986, 1.74533, 1.69, 1.65806, 2.84121)
JOINT_MARGIN = 0.017453
ELBOW_CAPTURE = 0.16
ELBOW_GUARD = 0.10
MAX_JOINT_STEP = 0.085
POSITION_GAIN = 2.4
ROTATION_GAIN = 0.35
STEP_GAIN = 1.4
DLS_DAMPING = 0.05
MAX_DAMPING = 0.16
SINGULARITY_THRESHOLD = 0.045

# Gripper drive and contact response
GRIPPER_CLOSED = -0.174533
GRIPPER_OPEN = 1.74533
GRIPPER_STIFFNESS = 2500.0
GRIPPER_DAMPING = 300.0
GRIPPER_EFFORT = 2.0
HOLD_EFFORT = 1.5
MIN_PROGRESS = 0.0002
STALL_GAP = 0.02
HOLD_PRELOAD = 0.006
RELEASE_GAP = 0.02
