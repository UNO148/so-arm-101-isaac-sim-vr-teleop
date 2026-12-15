"""Run dual-arm SO-ARM-101 teleoperation in Isaac Sim."""

import time
from typing import NamedTuple

import vr_config as cfg

for path in (cfg.USD_STAGE, cfg.XR_EXPERIENCE):
    if not path.is_file():
        raise SystemExit(f"Required file not found: {path}")

from isaacsim import SimulationApp

# Kit must start before importing the simulator and XR extensions.
simulation = SimulationApp(
    {
        "headless": False,
        "extra_args": [
            "--/xr/vr/enabled=false",
            "--/renderer/multiGpu/enabled=false",
            "--/renderer/activeGpu=0",
            "--/physics/cudaDevice=0",
            "--/log/channels/omni.usd.multitick.render=warn",
        ],
    },
    experience=str(cfg.XR_EXPERIENCE),
)

import carb
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from isaacsim.core.api import SimulationContext
from pxr import Gf
from scipy.spatial.transform import Rotation

from arm_control import ArmController


class HandPose(NamedTuple):
    position: np.ndarray
    rotation: Rotation
    grip: float
    trigger: float


def read_button(device, inputs, *names):
    value = 0.0
    for name in names:
        if name in inputs:
            gestures = set(map(str, device.get_input_gesture_names(name)))
            for gesture in gestures & {"value", "click"}:
                value = max(value, float(device.get_input_gesture_value(name, gesture)))
    return value


def read_hand(device):
    if device is None:
        return None
    poses = set(map(str, device.get_pose_names()))
    pose = device.get_raw_pose("grip" if "grip" in poses else "aim")
    position = np.asarray(pose.ExtractTranslation())
    if not np.isfinite(position).all():
        return None
    quaternion = pose.ExtractRotationQuat()
    rotation = Rotation.from_quat([*quaternion.GetImaginary(), quaternion.GetReal()])
    inputs = set(map(str, device.get_input_names()))
    return HandPose(
        position, rotation,
        read_button(device, inputs, "squeeze", "grip"),
        read_button(device, inputs, "trigger"),
    )


def load_arms(app):
    context = omni.usd.get_context()
    if not context.open_stage(str(cfg.USD_STAGE)):
        raise RuntimeError(f"USD load failed: {cfg.USD_STAGE}")
    for _ in range(30):
        app.update()
    stage = context.get_stage()
    for path in cfg.ROBOT_PATHS.values():
        if not stage.GetPrimAtPath(path).IsValid():
            raise RuntimeError(f"Missing robot: {path}")
    physics = SimulationContext.instance() or SimulationContext()
    physics.initialize_physics()
    physics.set_simulation_dt(physics_dt=1 / cfg.PHYSICS_HZ, rendering_dt=1 / cfg.RENDER_HZ)
    return [ArmController(side, path, stage) for side, path in cfg.ROBOT_PATHS.items()]


def start_vr(app, arms):
    from omni.kit.xr.core import XRCore, XRSettings

    settings = XRSettings.get_singleton()
    settings.set_setting(("profile/persistent/system/display", "vr"), "OpenXR")
    settings.set_setting(("profile/persistent/adjustForUserHeight", "vr"), False)
    XRCore.request_enable_profile("vr")
    xr = XRCore.get_singleton()
    deadline = time.monotonic() + 30
    while not xr.is_xr_enabled():
        if not simulation.is_running():
            raise KeyboardInterrupt
        if time.monotonic() >= deadline:
            raise RuntimeError("OpenXR session timeout")
        for arm in arms:
            arm.hold()
        app.update()
        time.sleep(0.01)

    view = Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(*cfg.VIEW_POSITION), Gf.Vec3d(*cfg.VIEW_TARGET), Gf.Vec3d(0, 0, 1),
    )
    xr.schedule_set_camera(view.GetInverse())
    return xr


def main():
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    try:
        arms = load_arms(app)
        timeline.play()
        for _ in range(10):
            for arm in arms:
                arm.hold()
            app.update()
        xr = start_vr(app, arms)
        print(f"Hold Grip for {cfg.GRIP_SECONDS:g}s and release. Trigger opens the gripper.")
        last_warning = {}
        while simulation.is_running() and timeline.is_playing():
            app.update()
            now = time.monotonic()
            for arm in arms:
                try:
                    hand = read_hand(xr.get_input_device(f"/user/hand/{arm.side}"))
                except Exception as error:
                    hand = None
                    if now - last_warning.get(arm.side, 0) >= 3:
                        carb.log_warn(f"[{arm.side}] OpenXR input error: {error}")
                        last_warning[arm.side] = now
                arm.update(hand, now)
            time.sleep(1 / cfg.PHYSICS_HZ)
    except KeyboardInterrupt:
        pass
    finally:
        timeline.stop()
        simulation.close()


if __name__ == "__main__":
    main()
