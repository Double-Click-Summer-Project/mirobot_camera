# Mirobot Camera

ROS 2 Humble에서 웹캠과 MediaPipe 손동작으로 WLKATA Mirobot의 펌프, 관절 `0 rad` 복귀와 XYZ 미세 이동을 제어하는 프로젝트다.

전체 시스템은 기본적으로 Serial을 열지 않는 dry-run과 자동 Home으로 시작한다. 실제 모드에서도 전체 launch가 Home 완료를 확인한 뒤 모션을 자동 허용한다. 키보드 XYZ 이동은 안정된 `Open_Palm`이 카메라에 계속 보이는 동안에만 사용할 수 있다.

## 폴더 구조

```text
mirobot_camera/
├── src/
│   ├── mirobot_driver/                 # Serial, Home, Joint, XYZ, Pump 제어
│   │   ├── config/mirobot.yaml
│   │   ├── launch/mirobot.launch.py
│   │   ├── mirobot_driver/
│   │   │   ├── driver.py
│   │   │   └── protocol.py
│   │   └── LICENSE                     # MIT
│   └── mirobot_gesture_control/         # MediaPipe 인식과 제스처 제어
│       ├── config/gesture_control.yaml
│       ├── launch/
│       │   ├── gesture_recognition.launch.py
│       │   └── gesture_system.launch.py
│       ├── mirobot_gesture_control/
│       │   ├── control_logic.py
│       │   ├── gesture_logic.py
│       │   ├── keyboard_protocol.py
│       │   ├── gesture_recognizer_node.py
│       │   ├── gesture_controller.py
│       │   ├── webcam_test.py
│       │   └── mediapipe_gesture_test.py
│       ├── models/
│       │   ├── gesture_recognizer.task
│       │   └── README.md
│       └── test/
├── LICENSE                              # Apache-2.0
└── README.md
```

RViz, Gazebo, Master/Slave와 YOLO 패키지는 이 제어 흐름에 필요하지 않아 포함하지 않는다.

## 설치 및 빌드

이 PC에서 `rosdep`을 처음 사용하는 경우에만 초기화한다.

```bash
sudo rosdep init
rosdep update
```

```bash
cd ~
git clone https://github.com/Double-Click-Summer-Project/mirobot_camera.git
cd mirobot_camera

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --upgrade \
  -r src/mirobot_gesture_control/requirements.txt

colcon build --symlink-install \
  --packages-select mirobot_driver mirobot_gesture_control
source install/setup.bash
```

새 터미널에서는 다음 환경을 다시 적용한다.

```bash
cd ~/mirobot_camera
source /opt/ros/humble/setup.bash
source install/setup.bash
```

MediaPipe 모델은 저장소에 포함되며 설치 후 `share/mirobot_gesture_control/models/gesture_recognizer.task`에 있다. 모델이 없거나 비어 있을 때만 다시 내려받고 빌드한다.

```bash
mkdir -p src/mirobot_gesture_control/models
curl -L \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task \
  -o src/mirobot_gesture_control/models/gesture_recognizer.task

colcon build --symlink-install \
  --packages-select mirobot_gesture_control
source install/setup.bash
```

모델 출처와 체크섬은 `src/mirobot_gesture_control/models/README.md`에서 확인한다.

## 손동작과 실제 동작

| 손동작 | 의미 | 실제 제어 |
| --- | --- | --- |
| `Thumb_Up` | `PUMP_ON` | 안정화되면 펌프 ON을 직접 요청 |
| `Thumb_Down` | `PUMP_OFF` | 안정화되면 펌프 OFF를 직접 요청 |
| `Victory` | `RETURN_TO_START` | 여섯 관절 모두 `0 rad`인 `JointState`를 한 번 전송 |
| `Open_Palm` | `KEYBOARD_CONTROL` | 안정된 손바닥이 보이는 동안만 XYZ 키보드 제어 활성화 |
| `Closed_Fist` | 지원하지 않음 | `Unsupported`로 처리하고 로봇 명령을 보내지 않음 |

`Thumb_Up`, `Thumb_Down`, `Victory`는 `Open_Palm`을 먼저 보여 줄 필요가 없는 직접 명령이다. 각 제스처는 한 번 안정화된 연속 구간에서 한 번만 발행되므로, 같은 명령을 다시 실행하려면 손을 내리거나 다른 모양으로 바꾼 뒤 다시 보여 준다.

`Victory`는 Driver의 Home 명령이 아니다. 현재 자세와 관계없이 모든 관절의 절대 목표를 `0 rad`으로 지정하므로 로봇이 크게 움직일 수 있으며, 펌프 상태는 바꾸지 않는다.

### Open_Palm 키보드 XYZ 제어

| 키 | 이동 |
| --- | --- |
| `W` / `S` | `+X` / `-X` |
| `A` / `D` | `+Y` / `-Y` |
| `R` / `F` | `+Z` / `-Z` |

기본 한 번 이동량은 `0.005 m`, 즉 `5 mm`다. 실제 모드의 한 키 입력은 최근 `0.5초` 안에 받은 Driver XYZ에 해당 증분을 더한 목표 한 개를 만든다. feedback이 없거나 오래됐으면 이동을 차단한다. Driver dry-run은 `[0.200, 0.000, 0.220] m`에서 시작하는 내부 모의 위치에 입력을 누적한다. dry-run에서 `Victory`가 처리되면 모의 XYZ도 이 시작값으로 초기화되어 다음 키 입력이 시작 위치를 기준으로 계산된다. 이전 이동이 끝난 것을 확인하면서 키를 한 번씩 누른다.

키 입력은 터미널이 아니라 영상이 표시되는 OpenCV 창에서 받는다. 반드시 그 창을 마우스로 클릭해 focus를 둔다. `show_window:=false`이면 활성 상태는 발행하지만 키 입력은 발행하지 않는다.

키보드 활성 조건은 다음과 같다.

- 점수와 유지시간 조건을 만족한 안정된 `Open_Palm`이 매 프레임 계속 보여야 한다.
- 손이 사라지거나, 다른 제스처로 바뀌거나, 점수가 기준보다 낮아지면 그 프레임에서 바로 잠긴다.
- Controller도 활성 heartbeat가 기본 `0.3초` 동안 갱신되지 않으면 잠근다.
- 손바닥이 잠시 가려진 상태에서 누른 키는 나중에 재사용되지 않는다.

손 소실은 새 키 입력만 차단한다. 이미 Driver에 전달된 이동은 계속될 수 있고 펌프 상태도 자동으로 바뀌지 않으므로, 펌프 해제는 `Thumb_Down`으로 별도 요청한다.

## 1. 웹캠 연결 확인

Mirobot 전원이나 USB Serial 연결 없이 실행한다.

```bash
ros2 run mirobot_gesture_control webcam_test
```

다른 카메라는 번호를 바꾼다.

```bash
ros2 run mirobot_gesture_control webcam_test --camera-index 1
```

`q`, `ESC` 또는 `Ctrl+C`로 종료한다.

## 2. MediaPipe 손동작 인식 단독 테스트

이 테스트는 ROS 2 노드, Driver, Serial, Home, Topic, 로봇 이동과 펌프 제어를 실행하지 않는다.

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test
```

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --camera-index 1 \
  --min-score 0.7 \
  --hold-seconds 0.7 \
  --max-frame-gap-seconds 0.5 \
  --width 1280 \
  --height 720
```

다른 모델은 `--model-path /absolute/path/gesture_recognizer.task`로 지정한다.

영상은 거울처럼 좌우 반전되며 한 손의 21개 Landmark, 연결선과 손 영역을 표시한다.

| 화면 항목 | 의미 |
| --- | --- |
| `Gesture` | 안정화 전에도 매 프레임 표시하는 현재 결과 |
| `Score` | MediaPipe 신뢰도 |
| `Hold Time` | 기준 점수 이상의 같은 동작을 연속 유지한 시간 |
| `Stable` | 점수와 유지시간 조건 충족 여부 |
| `Mapped Action` | 화면 안내용 의미이며 실제 명령이 아님 |
| `FPS` | 현재 처리 속도 |

손이 없으면 `No hand detected`, 판별하지 못하면 `Gesture: Unknown`, 점수가 낮으면 `Low confidence`가 표시된다. 안정화 중에는 `Hold gesture...`, 완료되면 `Stable: YES`, `Closed_Fist`를 포함한 대상 밖 제스처는 `Unsupported: 이름`으로 표시된다.

### 다섯 가지 손 모양 만드는 법

- `Thumb_Up`: 엄지를 제외한 네 손가락을 접고 엄지만 위로 올린다.
- `Thumb_Down`: 엄지를 제외한 네 손가락을 접고 엄지만 아래로 내린다.
- `Closed_Fist`: 다섯 손가락을 모두 접어 주먹을 쥔다. 인식은 시험할 수 있지만 현재 로봇 제어에서는 `Unsupported`이며 명령을 보내지 않는다.
- `Victory`: 검지와 중지만 펴서 V자를 만들고 나머지 손가락은 접는다.
- `Open_Palm`: 다섯 손가락을 모두 펴고 손바닥을 카메라 쪽으로 보인다.

## 3. ROS 2 인식 Topic 확인

이 단계는 Driver와 Controller를 실행하지 않으므로 로봇이 움직이지 않는다.

### 터미널 1 - 인식 노드

```bash
ros2 launch mirobot_gesture_control gesture_recognition.launch.py
```

다른 카메라는 `camera_index:=1`처럼 지정한다.

### 터미널 2 - 안정 제스처

```bash
ros2 topic echo /gesture_cmd
```

```text
Topic: /gesture_cmd
Type:  std_msgs/msg/String
Data:  Thumb_Up | Thumb_Down | Victory | Open_Palm
QoS:   RELIABLE, VOLATILE
```

기본 점수 `0.7`, 유지시간 `0.7초`를 만족한 지원 제스처만 안정화 순간에 한 번 발행한다. 프레임 처리 공백이 기본 `0.5초`를 넘으면 후보와 유지시간을 초기화한다.

키보드용 Topic도 Driver와 무관하게 확인할 수 있다.

```bash
ros2 topic echo /gesture_keyboard_active
ros2 topic echo /gesture_keyboard_cmd
```

두 Topic은 모두 `std_msgs/msg/String`을 사용하며, 페이로드에 버전, `time.monotonic_ns()` 기준 프레임 시각과 활성 구간 ID를 함께 담는다.

```text
/gesture_keyboard_active: v1:<timestamp_ns>:<activation_ns>:1|0
/gesture_keyboard_cmd:    v1:<timestamp_ns>:<activation_ns>:w|s|a|d|r|f
```

`/gesture_keyboard_active`는 매 처리 프레임에 발행되며, 안정된 `Open_Palm`이면 `1`, 그 외에는 `0`이다. `timestamp_ns`는 해당 프레임의 monotonic 시각이다. `activation_ns`는 `Open_Palm`이 비활성에서 활성으로 바뀌는 상승 프레임의 monotonic 시각으로 만든 구간 ID이며, 새 활성 구간마다 다시 만든다. OpenCV 창의 활성 프레임에서 누른 키는 그 프레임의 `timestamp_ns`와 현재 `activation_ns`를 함께 담아 `/gesture_keyboard_cmd`로 발행된다.

Controller는 버전, 프레임 시각과 현재 활성 구간 ID가 모두 맞을 때만 키를 실행한다. 따라서 이전 구간의 비활성 `0` heartbeat가 DDS에서 누락되더라도, 이전 `activation_ns`를 가진 stale key는 새 `Open_Palm` 구간에서 실행되지 않는다.

## 제어 흐름과 인터페이스

```text
Webcam → Gesture Recognizer → /gesture_cmd ───────────────┐
                             /gesture_keyboard_active ───┤
OpenCV key → Recognizer → /gesture_keyboard_cmd ─────────┤
                                                         ↓
                         Gesture Controller → Mirobot Driver → Serial → Mirobot
```

Controller는 Serial을 직접 열지 않고 Driver의 ROS 인터페이스만 사용한다.

| 인터페이스 | 타입 | 용도 |
| --- | --- | --- |
| `/gesture_keyboard_active` | `std_msgs/msg/String` | `v1:<timestamp_ns>:<activation_ns>:1|0` 형식의 프레임별 Open-Palm 활성 heartbeat |
| `/gesture_keyboard_cmd` | `std_msgs/msg/String` | `v1:<timestamp_ns>:<activation_ns>:<key>` 형식의 XYZ 키 명령 |
| `/mirobot/joint_command` | `sensor_msgs/msg/JointState` | `Victory`의 여섯 관절 `0 rad` 목표 |
| `/mirobot/xyz_command` | `geometry_msgs/msg/Point` | 키 한 번으로 만든 meter 단위 XYZ 목표 |
| `/mirobot/xyz` | `geometry_msgs/msg/Point` | 증분 계산에 사용하는 Driver XYZ feedback |
| `/mirobot/set_pump` | `std_srvs/srv/SetBool` | 직접 펌프 ON/OFF 요청 |
| `/mirobot/home` | `std_srvs/srv/Trigger` | 자동 Home을 끈 경우 수동 Home |
| `/mirobot/set_motion_enabled` | `std_srvs/srv/SetBool` | 자동 Home을 끈 경우 모션 허용 또는 새 명령 차단 |
| `/mirobot/dry_run` | `std_msgs/msg/Bool` | Controller와 Driver 실행 모드 확인 |
| `/mirobot/hardware_enabled` | `std_msgs/msg/Bool` | 하드웨어 게이트 상태 |
| `/mirobot/connected` | `std_msgs/msg/Bool` | Serial 연결 상태 |
| `/mirobot/motion_enabled` | `std_msgs/msg/Bool` | 모션 허용 상태 |
| `/mirobot/is_busy` | `std_msgs/msg/Bool` | Driver 작업 상태 |

Driver 모드 불일치, 실제 모드의 연결 해제, 모션 비활성화, busy, 오래된 상태나 범위를 벗어난 목표는 차단된다. 키보드 XYZ 이동과 `Victory`는 Controller뿐 아니라 Driver의 하드웨어, Home, 연결, 상태와 작업 중 여부 검사를 다시 통과해야 한다. 펌프 ON도 실제 모드에서는 하드웨어와 상태 게이트를 통과해야 하며, 펌프 OFF는 연결된 장치에 안전 해제를 시도한다.

## 4. 전체 시스템 dry-run

Serial을 열지 않고 인식, 키 입력, Controller와 Driver G-code 변환까지 확인한다.

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  driver_dry_run:=true \
  hardware_enabled:=false
```

전체 launch의 `auto_home` 기본값은 `true`다. dry-run에서는 `$H`가 로그에만 표시되고 실제 로봇은 움직이지 않는다. Home 흐름이 끝나면 전체 launch가 `/mirobot/motion_enabled`를 자동으로 `true`로 바꾼다.

다른 터미널에서 다음 상태를 확인한다.

```bash
ros2 topic echo --once /mirobot/dry_run
ros2 topic echo --once /mirobot/motion_enabled
```

각각 `true`, `true`가 된 뒤 다음 순서로 시험한다.

1. OpenCV 창에 focus를 둔다.
2. `Open_Palm`을 안정화하고 손바닥을 계속 보인 채 `w/s/a/d/r/f`를 한 번씩 누른다.
3. 손을 내린 뒤 같은 키를 눌러도 XYZ 명령이 나오지 않는지 확인한다.
4. `Thumb_Up`, `Thumb_Down`이 각각 펌프 ON/OFF 로그를 직접 만드는지 확인한다.
5. `Victory`가 여섯 관절 `0 rad` 명령을 만드는지 확인한다.
6. `Closed_Fist`가 `Unsupported`로 표시되고 로봇 명령을 만들지 않는지 확인한다.

Serial은 열리지 않으며 모든 Home, 관절, XYZ와 펌프 명령은 로그로만 확인한다.

## 5. 실제 Mirobot 연결

웹캠·인식 Topic·전체 dry-run을 먼저 완료하고 Serial 포트, 권한, 로봇 작업 공간과 물리적 정지 방법을 확인한다. `Victory`의 관절 0 자세와 각 XYZ 방향이 설치 환경에서 안전한지도 반드시 확인한다.

포트 권한이 없으면 다음 명령을 실행하고 다시 로그인한다.

```bash
sudo usermod -aG dialout $USER
```

손을 카메라에서 내리고 Home 경로와 작업 공간을 비운 뒤 실행한다.

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  port:=/dev/ttyUSB0 \
  driver_dry_run:=false \
  hardware_enabled:=true
```

전체 launch는 최신의 완전한 안전 상태를 받은 뒤 `$H`를 자동 전송한다. Home 완료가 확인되기 전에는 어떤 제어 제스처나 키도 사용하지 않는다.

```bash
ros2 topic echo --once /mirobot/dry_run
ros2 topic echo --once /mirobot/hardware_enabled
ros2 topic echo --once /mirobot/connected
ros2 topic echo /mirobot/status
# Home의 non-Idle -> Idle 확인 후 Ctrl+C
ros2 topic echo --once /mirobot/is_busy
ros2 topic echo --once /mirobot/motion_enabled
ros2 topic echo --once /mirobot/xyz
```

순서대로 `dry_run: false`, `hardware_enabled: true`, `connected: true`, Home 완료, `is_busy: false`, `motion_enabled: true`와 최신 XYZ feedback을 확인한다. 전체 launch는 Home 완료 뒤 모션을 자동 허용하므로 별도의 `/mirobot/set_motion_enabled` 호출은 필요하지 않다. Serial 재연결 시에는 새 연결에 대해 자동 Home과 완료 확인을 다시 수행한다.

실제 제어는 작은 단위로 시험한다.

1. OpenCV 창에 focus를 둔다.
2. 안정된 `Open_Palm`을 계속 보이며 한 번에 키 하나만 누른다.
3. 매번 `is_busy: false`와 실제 위치를 확인한 뒤 다음 키를 누른다.
4. 손을 내리면 즉시 키보드가 잠기는지 확인한다.
5. 펌프 직접 제스처와 `Victory`는 주변을 다시 확인한 뒤 별도로 시험한다.

### 자동 Home을 끈 경우

전체 launch에 `auto_home:=false`를 추가하면 자동 Home과 자동 모션 허용을 모두 생략한다. 연결 확인 후 직접 진행한다.

```bash
ros2 service call /mirobot/home \
  std_srvs/srv/Trigger "{}"

# non-Idle -> Idle과 is_busy: false를 확인한 뒤 호출
ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

## 정지와 비상 대응

정상 종료 전 펌프 OFF와 새 모션 명령 차단을 요청한다.

```bash
ros2 service call /mirobot/set_pump \
  std_srvs/srv/SetBool "{data: false}"

ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

응답과 실제 펌프 상태를 확인한 뒤 전체 시스템 터미널에서 `Ctrl+C`를 누른다. `set_motion_enabled: false`는 새 명령만 막으며 이미 진행 중인 동작을 비상 정지하지 않는다.

Driver의 `pump_off_on_shutdown` 기본값은 `true`다. 종료 중 펌프 OFF 전송은 장치 응답이나 실제 OFF를 보장하지 않는 best-effort 처리이며 진행 중인 로봇 동작도 멈추지 않는다.

**비상 상황에서는 소프트웨어 Topic, 서비스 또는 종료 처리에 의존하지 말고 Mirobot의 물리적 비상 정지, 전원 차단과 진공 해제 절차를 사용한다.**

## 권장 실습 순서

```text
1. webcam_test로 카메라 연결 확인
2. mediapipe_gesture_test로 손동작과 인식 점수 확인
3. gesture_recognizer_node로 /gesture_cmd 발행 확인
4. 전체 시스템을 dry-run으로 확인
5. 검증된 좌표로 실제 Mirobot 연결
```

## 테스트

자동 테스트는 실제 웹캠이나 Mirobot 연결을 요구하지 않는다.

```bash
colcon test --packages-select mirobot_driver mirobot_gesture_control
colcon test-result --verbose
```

실제 영상 품질, OpenCV focus, Serial 연결, Home, 이동 방향, 펌프 흡착과 물리적 정지는 장치가 연결된 환경에서 직접 확인해야 한다.

## 라이선스와 모델 출처

프로젝트 자체 작성 코드의 기본 라이선스는 Apache License 2.0이며 `src/mirobot_driver`는 해당 디렉터리의 MIT License를 따른다. 포함된 MediaPipe 모델의 출처, 체크섬과 확인 사항은 `src/mirobot_gesture_control/models/README.md`를 확인한다.
