# Mirobot Camera

ROS 2 Humble에서 웹캠과 MediaPipe 손동작으로 WLKATA Mirobot을 단계적으로 시험하고 제어하는 프로젝트다.

전체 시스템은 기본적으로 Serial을 열지 않는 dry-run과 자동 Home으로 시작한다. dry-run에서는 시작할 때 `$H`를 로그로만 확인하며 실제 로봇은 움직이지 않는다. 실제 로봇은 단독 인식과 dry-run을 끝내고 검증된 좌표를 설정한 뒤에만 연결한다.

## 폴더 구조

```text
mirobot_camera/
├── src/
│   ├── mirobot_driver/                 # Serial, Home, XYZ, Pump 제어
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

RViz, Gazebo, Master/Slave와 YOLO 패키지는 이 손동작 제어에 필요하지 않아 포함하지 않는다.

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

MediaPipe 모델은 저장소에 포함되며 설치 후 다음 위치에 있다.

```text
share/mirobot_gesture_control/models/gesture_recognizer.task
```

모델이 없거나 비어 있을 때는 다시 내려받고 빌드한다.

```bash
mkdir -p src/mirobot_gesture_control/models
curl -L \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task \
  -o src/mirobot_gesture_control/models/gesture_recognizer.task

colcon build --symlink-install \
  --packages-select mirobot_gesture_control
source install/setup.bash
```

모델 출처와 체크섬은 `src/mirobot_gesture_control/models/README.md`에 기록하며 설치 후 모델과 같은 `share/.../models/README.md`에서 확인할 수 있다.

## 손동작과 동작

| 손동작 | 만드는 방법 | 의미 |
| --- | --- | --- |
| `Thumb_Up` | 엄지를 제외한 네 손가락을 접고 엄지만 위로 올림 | `PUMP_ON` |
| `Thumb_Down` | 엄지를 제외한 네 손가락을 접고 엄지만 아래로 내림 | `PUMP_OFF` |
| `Closed_Fist` | 다섯 손가락을 모두 접어 주먹을 쥠 | `MOVE_TO_PICK` |
| `Victory` | 검지와 중지만 펴서 V자를 만들고 나머지는 접음 | `RETURN_TO_START` |
| `Open_Palm` | 다섯 손가락을 펴고 손바닥을 카메라 쪽으로 보임 | `READY` |

## 1. 웹캠 연결 확인

Mirobot과 USB Serial 연결 없이 실행한다.

```bash
ros2 run mirobot_gesture_control webcam_test
```

카메라가 열리지 않으면 번호를 바꾼다.

```bash
ros2 run mirobot_gesture_control webcam_test --camera-index 1
```

`q`, `ESC` 또는 `Ctrl+C`로 종료한다.

## 2. MediaPipe 손동작 인식 단독 테스트

이 테스트는 ROS 2 노드, Driver, Serial, Home, Topic, 로봇 이동과 펌프 제어를 실행하지 않는다. Mirobot 전원과 USB Serial 연결 없이 사용할 수 있다.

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
| `Gesture` | 안정화 전에도 매 프레임 바로 표시하는 현재 결과 |
| `Score` | 현재 제스처의 MediaPipe 신뢰도 |
| `Hold Time` | 기준 점수 이상의 같은 동작을 유지한 실제 시간 |
| `Stable` | 점수와 유지시간 조건을 모두 만족했는지 여부 |
| `Mapped Action` | 화면 안내용 의미이며 실제 명령이 아님 |
| `FPS` | 현재 처리 속도 |

손이 없으면 `No hand detected`, 판별하지 못하면 `Gesture: Unknown`, 점수가 낮으면 `Low confidence`가 표시된다. 안정화 중에는 `Hold gesture...`, 완료되면 `Stable: YES`, 대상이 아닌 제스처는 `Unsupported: 이름`이 표시된다.

인식이 불안정하면 역광을 피하고 손 전체와 손목 일부가 보이게 거리를 조절한다. 손가락이 겹치지 않게 방향을 바꾸고 같은 모양을 `0.7초` 이상 유지한다.

## 3. ROS 2 인식 Topic 확인

이 단계도 Driver와 Controller를 실행하지 않으므로 로봇이 움직이지 않는다.

### 터미널 1 - 인식 노드

```bash
ros2 launch mirobot_gesture_control gesture_recognition.launch.py
```

다른 카메라는 `camera_index:=1`처럼 지정한다.

### 터미널 2 - Topic

```bash
ros2 topic echo /gesture_cmd
```

```text
Topic: /gesture_cmd
Type:  std_msgs/msg/String
Data:  Thumb_Up | Thumb_Down | Closed_Fist | Victory | Open_Palm
QoS:   RELIABLE, VOLATILE
```

기본 점수 `0.7`, 유지시간 `0.7초`를 만족한 지원 제스처만 안정화 순간에 한 번 발행한다. 손을 내리거나 다른 동작으로 바꿔야 같은 제스처를 다시 발행할 수 있다.

프레임 처리 공백이 기본 `0.5초`를 넘으면 이전 후보와 유지시간을 초기화하므로, 일시 정지 뒤 곧바로 안정된 명령으로 판정하지 않는다.

## 제어 흐름과 안전 상태

```text
Webcam → Gesture Recognizer → /gesture_cmd → Gesture Controller
       → Mirobot Driver ROS API → Serial → Mirobot
```

Controller는 Serial을 직접 열지 않고 Driver의 ROS 인터페이스만 사용한다.

| 인터페이스 | 타입 | 용도 |
| --- | --- | --- |
| `/mirobot/xyz_command` | `geometry_msgs/msg/Point` | meter 단위 XYZ 목표 |
| `/mirobot/set_pump` | `std_srvs/srv/SetBool` | 펌프 ON/OFF |
| `/mirobot/home` | `std_srvs/srv/Trigger` | `auto_home` 비활성화 시 수동 Home 또는 Home 재시도 |
| `/mirobot/set_motion_enabled` | `std_srvs/srv/SetBool` | 이동 명시적 허용/차단 |
| `/mirobot/dry_run` | `std_msgs/msg/Bool` | Driver 실제 실행 모드 확인과 Controller handshake |
| `/mirobot/hardware_enabled` | `std_msgs/msg/Bool` | Driver 하드웨어 게이트 상태 |
| `/mirobot/connected` | `std_msgs/msg/Bool` | Serial 연결 상태 |
| `/mirobot/motion_enabled` | `std_msgs/msg/Bool` | 이동 허용 상태 |
| `/mirobot/is_busy` | `std_msgs/msg/Bool` | Driver 작업 상태 |

`/mirobot/dry_run`과 `/mirobot/hardware_enabled`는 transient-local 상태 Topic이다. Controller는 설정값만 믿지 않고 `/mirobot/dry_run`으로 실제 Driver 모드를 확인한다. 첫 상태를 받기 전이거나 예상 모드와 다르면 능동 명령을 차단한다.

| 실행 상태 | 결과 |
| --- | --- |
| Controller 단독 `dry_run=true` | Driver API로 펌프·XYZ 명령을 보내지 않음 |
| Driver `dry_run=true` | Serial을 열지 않고 명령을 로그로만 확인 |
| Driver `dry_run=false`, `hardware_enabled=false` | Serial은 열 수 있지만 Home, 모션 허용, 이동과 펌프 ON을 차단 |
| Driver `dry_run=false`, `hardware_enabled=true` | 추가 상태 게이트를 모두 만족한 명령만 실제 전송 |

펌프 OFF는 실제 Serial이 연결돼 있으면 READY, Home, 모션과 하드웨어 게이트 없이 시도할 수 있다.

### READY 5초 규칙

MediaPipe의 `0.7초`는 제스처 인식 안정화 시간이고, Controller의 `5초`는 명령 권한의 유효시간이다.

- `Open_Palm`으로 다음 능동 명령 한 번을 최대 `5초` 동안 허용한다.
- `Thumb_Up`, `Closed_Fist`, `Victory`의 실행 시도 한 번이 READY를 소비한다. 상태 문제로 거부된 시도도 포함한다.
- `Thumb_Down`은 READY 없이 펌프 OFF를 요청하며 READY도 해제한다.
- Driver 모드 불일치, 실제 모드의 연결 해제, 모션 비활성화, busy 상태 같은 안전하지 않은 상태 변화는 READY를 해제한다.
- 시간이 지났거나 명령이 거부되면 상태를 바로잡은 뒤 `Open_Palm`부터 다시 보여 준다.

## 이동 좌표 설정

`Closed_Fist`와 `Victory`는 각각 pick과 start 위치로 이동한다. 기본값은 dry-run 로그용 예시이며 실제 로봇에서 검증된 좌표가 아니다.

`src/mirobot_gesture_control/config/gesture_control.yaml`을 수정한다.

```yaml
pick_position_m: [0.200, 0.000, 0.150]
start_position_m: [0.200, 0.000, 0.220]
pick_position_configured: false
start_position_configured: false
ready_timeout_s: 5.0
```

좌표 단위는 meter이다. 실제 환경에서 저속으로 검증한 뒤에만 좌표와 해당 `configured` 값을 `true`로 바꾸고 다시 빌드한다.

```bash
colcon build --symlink-install \
  --packages-select mirobot_gesture_control
source install/setup.bash
```

## 4. 전체 시스템 dry-run

Serial을 열지 않고 인식 → Topic → Controller → Driver 흐름을 확인한다.

### 터미널 1 - 전체 시스템

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  driver_dry_run:=true \
  hardware_enabled:=false
```

`gesture_system.launch.py`의 `auto_home` 기본값은 `true`다. `driver_dry_run:=true`에서는 Serial을 열지 않으므로 시작 시 Home 명령 `$H`도 로그에만 표시되고 실제 로봇은 움직이지 않는다. 전체 launch는 자동 Home이 끝나면 `/mirobot/motion_enabled`를 자동으로 `true`로 바꾼다.

### 상태 확인과 제스처 시험

```bash
ros2 topic echo /mirobot/motion_enabled
```

`/mirobot/dry_run: true`와 `/mirobot/motion_enabled: true`가 확인되기 전에는 손동작을 보여 주지 않는다. 확인 후 `Open_Palm`을 보여 주고 5초 안에 `Thumb_Up`, `Closed_Fist` 또는 `Victory`를 시험한다. 예시 좌표와 펌프 명령은 로그까지만 전달된다.

## 5. 실제 Mirobot 연결

다음 조건을 모두 만족한 뒤 진행한다.

- 웹캠, MediaPipe 단독 테스트와 `/gesture_cmd` 확인 완료
- 전체 시스템 dry-run 완료
- pick/start 좌표를 실제 환경에서 검증하고 두 `configured` 값을 `true`로 변경
- 실제 Serial 포트, 권한, 로봇 작업 공간과 물리적 정지 방법 확인

포트 권한이 없으면 다음 명령을 실행하고 다시 로그인한다.

```bash
sudo usermod -aG dialout $USER
```

### 터미널 1 - 실제 모드

손을 카메라에서 내리고 로봇 주변을 확인한 뒤 실행한다.

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  port:=/dev/ttyUSB0 \
  driver_dry_run:=false \
  hardware_enabled:=true
```

### 터미널 2 - Home 완료와 모션 상태 확인

다음 상태가 차례로 확인될 때만 진행한다.

```bash
ros2 topic echo --once /mirobot/dry_run
ros2 topic echo --once /mirobot/hardware_enabled
ros2 topic echo --once /mirobot/connected
```

각각 `false`, `true`, `true`여야 한다. 이 두 실행 옵션을 모두 만족한 실제 모드에서만 Driver가 시작 시 `$H`를 자동 전송한다. `driver_dry_run:=false`이더라도 `hardware_enabled:=false`이면 자동 Home을 실제로 전송하지 않는다.

`auto_home:=true`이면 Driver는 최신의 완전한 상태를 받은 뒤 `$H`를 보내며 Serial이 재연결될 때마다 자동 Home을 다시 수행한다. 작업 공간을 항상 비워 두거나 자동 이동이 안전하지 않으면 `auto_home:=false`를 사용한다.

```bash
ros2 topic echo /mirobot/status
# non-Idle -> Idle 확인 후 Ctrl+C
ros2 topic echo --once /mirobot/is_busy
ros2 topic echo --once /mirobot/motion_enabled
```

Home 상태가 `non-Idle -> Idle`로 바뀌고 `is_busy: false`가 되면 전체 launch가 `motion_enabled: true`로 자동 전환한다. 이 세 가지를 모두 확인하기 전에는 어떤 제어 손동작도 보여 주지 않는다. 자동 Home이 실패하거나 완료 판정을 받지 못하면 모션은 계속 차단된다.

기본 Home 판정은 Home 명령 뒤 `non-Idle → Idle` 상태 변화를 요구한다. `allow_idle_only_homing_confirmation`은 기본 `false`이며, 해당 펌웨어 동작을 직접 검증하지 않았다면 켜지 않는다.

### 자동 Home을 끈 경우

전체 launch에 `auto_home:=false`를 추가하면 자동 Home과 자동 모션 허용이 모두 실행되지 않는다. `mirobot_driver`를 단독으로 실행할 때도 `auto_home`과 `enable_motion_after_auto_home`의 기본값은 각각 `false`다. 이 경우 연결을 확인한 뒤 다음 순서로 직접 진행한다.

```bash
ros2 service call /mirobot/home \
  std_srvs/srv/Trigger "{}"

# non-Idle -> Idle과 is_busy: false를 확인한 뒤 호출
ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

실제 Driver는 `hardware_enabled=true`, 열린 Serial, 최신의 완전한 상태, Home 완료, 모션 허용, Idle, not-busy 조건을 다시 검사한다. 펌프 ON과 XYZ 이동은 Controller의 READY까지 모두 만족해야 한다. `Victory`는 설정된 start 위치로 이동하는 명령이며 Home이 아니다.

## 정지와 비상 대응

정상 종료 전 펌프 OFF와 새 모션 명령 차단을 명시적으로 요청한다.

```bash
ros2 service call /mirobot/set_pump \
  std_srvs/srv/SetBool "{data: false}"

ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

서비스 응답과 실제 펌프 상태를 확인한 뒤 전체 시스템 터미널에서 `Ctrl+C`를 누른다. `set_motion_enabled: false`는 새 명령을 막을 뿐 이미 진행 중인 동작을 비상 정지하지 않는다.

Driver의 `pump_off_on_shutdown` 기본값은 `true`이며, 실제 Serial이 열려 있으면 종료 중 펌프 OFF를 한 번의 제한된 Serial 쓰기로 시도한다. 장치 ACK를 기다리거나 실제 펌프 OFF를 확인하지 않는 best-effort 처리이며, 진행 중인 로봇 동작도 정지시키지 않는다.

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

실제 영상 품질, 카메라 번호, Serial 연결, Home, 좌표 이동, 펌프 흡착과 물리적 정지는 장치가 연결된 환경에서 직접 확인해야 한다.

## 라이선스와 모델 출처

프로젝트 자체 작성 코드의 기본 라이선스는 Apache License 2.0이며 `src/mirobot_driver`는 해당 디렉터리의 MIT License를 따른다. 이 설명은 포함된 MediaPipe 모델의 라이선스를 주장하지 않는다. 모델의 출처, 체크섬과 확인 사항은 `src/mirobot_gesture_control/models/README.md`를 확인한다.
