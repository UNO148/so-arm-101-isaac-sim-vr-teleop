# SO-ARM-101 VR Teleoperation

[English](#english) · [한국어](#한국어)

## English

Control two SO-ARM-101 arms in Isaac Sim 6.0 with OpenXR controllers. Each hand drives the arm and gripper on the same side. The bundled scene includes both robots, a table, a cube and a basket. The app does not record video.

![After Grip calibration, hand motion controls the arm through inverse kinematics, Trigger controls the gripper, and Isaac Sim sends the live view to the headset.](docs/control-flow-en.svg)

### Quick start

Use Linux with Isaac Sim 6.0, an active OpenXR runtime, a VR headset and two tracked controllers. Connect the headset and controllers before launching. The launcher uses Isaac Sim’s `python.sh` with its bundled NumPy and SciPy.

After cloning the repository, open a terminal in the project root (the folder containing `run.sh`) and run the launcher.

```bash
bash run.sh
```

The default installation directory is `$HOME/isaac_sim_6.0`. For another installation, specify the directory that contains `python.sh`.

```bash
ISAAC_SIM_ROOT=/path/to/isaac-sim bash run.sh
```

### Controls

1. Wait for the VR view. Hold **Grip** for at least one second, then release. Calibrate each hand separately.
2. Keep your hand still for 0.5 seconds, then move or rotate it to guide the arm.
3. Squeeze **Trigger** to open the gripper proportionally. Release to close. If the gripper stalls while closing, it reduces the holding force.
4. Close the Isaac Sim window or press `Ctrl+C` in the terminal to exit.

With the default `MOVE_SCALE` of 0.8, moving a controller 10 cm shifts the target by 8 cm. The five-joint arm prioritizes position and uses the remaining freedom to follow rotation.

### Scene and configuration

Keep the entire [assets](assets/) directory together. The scene uses relative references, so you can move the project without editing USD files.

| Path | Purpose |
| --- | --- |
| [assets/soarm_6.0.usd](assets/soarm_6.0.usd) | Default scene opened at startup |
| [assets/so_arm_101/](assets/so_arm_101/) | Shared robot model, meshes, materials and physics settings |
| [assets/basket.usd](assets/basket.usd) | Basket model |
| [teleop.py](teleop.py) | Scene loading, OpenXR session and controller input |
| [arm_control.py](arm_control.py) | Calibration, hand tracking and gripper control |
| [arm_kinematics.py](arm_kinematics.py) | Forward kinematics, Jacobian and inverse kinematics |
| [vr_config.py](vr_config.py) | Robot paths, motion scale, joint limits and drive settings |

To open a different SO-ARM-101 scene, run the command below. The default robot paths are `/World/so_arm_101_left` and `/World/so_arm_101_right`. If your paths differ, edit `ROBOT_PATHS` in `vr_config.py`.

```bash
USD_STAGE_PATH=/path/to/scene.usd bash run.sh
```

The default XR experience is `$ISAAC_SIM_ROOT/apps/isaacsim.exp.base.xr.vr.kit`. Set `XR_EXPERIENCE` to override it. If you see `OpenXR session timeout` after 30 seconds, check the active runtime and headset connection.

---

## 한국어

Isaac Sim 6.0에서 OpenXR 컨트롤러로 SO-ARM-101 두 대를 조작합니다. 왼손은 왼쪽 팔과 그리퍼를, 오른손은 오른쪽 팔과 그리퍼를 제어합니다. 기본 장면에는 두 로봇과 테이블, 큐브, 바구니가 포함됩니다. 영상은 녹화하지 않습니다.

![Grip으로 보정한 뒤 손의 움직임은 역기구학을 거쳐 팔 관절을 제어하고 Trigger는 그리퍼를 제어합니다. 헤드셋으로 Isaac Sim의 동작을 확인합니다.](docs/control-flow-ko.svg)

### 실행 방법

Linux에서 Isaac Sim 6.0과 OpenXR 런타임을 준비하고, 실행 전에 VR 헤드셋과 양손 컨트롤러를 연결합니다. 실행 스크립트는 Isaac Sim의 `python.sh`와 기본 제공되는 NumPy, SciPy를 사용합니다.

저장소를 복제한 뒤 `run.sh`가 있는 프로젝트 루트에서 아래 명령을 실행합니다.

```bash
bash run.sh
```

기본 설치 경로는 `$HOME/isaac_sim_6.0`입니다. 다른 곳에 설치했다면 `python.sh`가 있는 폴더를 지정합니다.

```bash
ISAAC_SIM_ROOT=/path/to/isaac-sim bash run.sh
```

### 조작 방법

1. VR 화면이 열리면 **Grip**을 1초 이상 누른 뒤 놓습니다. 양손은 각각 보정합니다.
2. 손을 0.5초 동안 가만히 둔 다음 움직이거나 회전하면 같은 쪽 팔이 따라갑니다.
3. **Trigger**를 누른 만큼 그리퍼가 열리고, 놓으면 닫힙니다. 닫히는 도중 움직임이 막히면 힘을 낮춰 잡습니다.
4. Isaac Sim 창을 닫거나 터미널에서 `Ctrl+C`를 눌러 종료합니다.

기본 이동 배율인 `MOVE_SCALE`은 0.8입니다. 손을 10cm 움직이면 말단의 목표 위치가 8cm 이동합니다. 5축 팔은 위치를 우선 추종하고, 그 위치를 유지할 수 있는 범위에서 회전을 반영합니다.

### 장면과 설정

장면은 상대 경로로 에셋을 불러옵니다. [assets](assets/) 폴더의 내부 구조를 유지하면 프로젝트를 옮겨도 USD 경로를 수정할 필요가 없습니다.

| 경로 | 역할 |
| --- | --- |
| [assets/soarm_6.0.usd](assets/soarm_6.0.usd) | 실행 시 열리는 기본 장면 |
| [assets/so_arm_101/](assets/so_arm_101/) | 양팔이 공유하는 로봇 모델, 메시, 재질, 물리 설정 |
| [assets/basket.usd](assets/basket.usd) | 바구니 모델 |
| [teleop.py](teleop.py) | 장면 로드, OpenXR 연결과 컨트롤러 입력 처리 |
| [arm_control.py](arm_control.py) | 보정, 손 움직임 추적, 그리퍼 제어 |
| [arm_kinematics.py](arm_kinematics.py) | 순기구학, Jacobian, 역기구학 계산 |
| [vr_config.py](vr_config.py) | 로봇 경로, 이동 배율, 관절 제한, 구동 설정 |

다른 SO-ARM-101 장면을 사용하려면 아래 명령으로 실행합니다. 기본 로봇 경로는 `/World/so_arm_101_left`와 `/World/so_arm_101_right`입니다. 경로가 다르면 `vr_config.py`의 `ROBOT_PATHS`를 수정합니다.

```bash
USD_STAGE_PATH=/path/to/scene.usd bash run.sh
```

기본 XR 설정 파일은 `$ISAAC_SIM_ROOT/apps/isaacsim.exp.base.xr.vr.kit`입니다. 다른 파일은 `XR_EXPERIENCE`로 지정합니다. 30초 후 `OpenXR session timeout`이 표시되면 활성 OpenXR 런타임과 헤드셋 연결을 확인합니다.
