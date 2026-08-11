# mirobot_gesture_control

MediaPipe 손동작을 독립적으로 시험하고, 안정된 제스처와 OpenCV 키 입력을 ROS 2 Topic으로 전달해 Mirobot Driver를 제어하는 패키지다.

## 패키지 구조

```text
mirobot_gesture_control/
├── config/gesture_control.yaml
├── launch/
│   ├── gesture_recognition.launch.py
│   └── gesture_system.launch.py
├── mirobot_gesture_control/
│   ├── control_logic.py
│   ├── gesture_logic.py
│   ├── keyboard_protocol.py
│   ├── gesture_recognizer_node.py
│   ├── gesture_controller.py
│   ├── webcam_test.py
│   └── mediapipe_gesture_test.py
├── models/
│   ├── gesture_recognizer.task
│   └── README.md
├── test/
├── package.xml
└── setup.py
```

## 실행 파일

| 실행 파일 | 역할 | 실제 로봇 명령 |
| --- | --- | --- |
| `webcam_test` | 웹캠 영상만 확인 | 없음 |
| `mediapipe_gesture_test` | Landmark, 인식 점수와 안정화 독립 확인 | 없음 |
| `gesture_recognizer_node` | 안정 제스처, 키보드 활성 heartbeat와 키를 Topic으로 발행 | 없음 |
| `gesture_controller` | 제스처·키 Topic을 Driver의 펌프·Joint·XYZ 인터페이스로 변환 | 안전 설정에 따라 실행 |

실행 파일명과 launch 파일명은 기존과 같다.

## 의존성, 모델과 빌드

```bash
cd ~/mirobot_camera
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --upgrade \
  -r src/mirobot_gesture_control/requirements.txt

colcon build --symlink-install \
  --packages-select mirobot_driver mirobot_gesture_control
source install/setup.bash
```

기본 모델은 `share/mirobot_gesture_control/models/gesture_recognizer.task`에 설치된다. 모델 출처와 체크섬을 기록한 `models/README.md`도 함께 설치된다.

모델이 없거나 비어 있을 때만 다시 내려받고 빌드한다.

```bash
mkdir -p src/mirobot_gesture_control/models
curl -L \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task \
  -o src/mirobot_gesture_control/models/gesture_recognizer.task

colcon build --symlink-install \
  --packages-select mirobot_gesture_control
source install/setup.bash
```

## 웹캠 연결 확인

```bash
ros2 run mirobot_gesture_control webcam_test
```

다른 카메라는 `--camera-index 1`처럼 지정한다. 이 실행 파일은 ROS 2 노드나 로봇 코드를 사용하지 않는다.

## MediaPipe 손동작 인식 단독 테스트

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test
```

이 테스트에서는 Mirobot이 움직이지 않는다. Mirobot 전원과 USB Serial 연결 없이 실행할 수 있으며 Driver, Home, 이동, 펌프와 ROS Topic을 실행하지 않는다.

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --camera-index 1 \
  --model-path /absolute/path/gesture_recognizer.task \
  --min-score 0.7 \
  --hold-seconds 0.7 \
  --max-frame-gap-seconds 0.5 \
  --width 1280 \
  --height 720
```

`--model-path`를 생략하면 설치된 기본 모델을 사용한다. `q`, `ESC` 또는 `Ctrl+C`로 종료한다.

| 화면 항목 | 의미 |
| --- | --- |
| `Gesture` | 안정화 전에도 매 프레임 표시하는 현재 인식 결과 |
| `Score` | MediaPipe 신뢰도 |
| `Hold Time` | 기준 점수 이상의 같은 동작을 유지한 실제 시간 |
| `Stable` | 점수와 유지시간 조건 충족 여부 |
| `Mapped Action` | 화면 안내용이며 실제 로봇 명령이 아님 |
| `FPS` | 현재 처리 속도 |

### 다섯 가지 손 모양 만드는 법

- `Thumb_Up`: 엄지를 제외한 네 손가락을 접고 엄지만 위로 올린다.
- `Thumb_Down`: 엄지를 제외한 네 손가락을 접고 엄지만 아래로 내린다.
- `Closed_Fist`: 다섯 손가락을 모두 접어 주먹을 쥔다. 인식은 시험할 수 있지만 현재 로봇 제어에서는 `Unsupported`이며 명령을 보내지 않는다.
- `Victory`: 검지와 중지만 펴서 V자를 만들고 나머지 손가락은 접는다.
- `Open_Palm`: 다섯 손가락을 모두 펴고 손바닥을 카메라 쪽으로 보인다.

## 손동작 매핑

| 제스처 | 동작 |
| --- | --- |
| `Thumb_Up` | `PUMP_ON`: 안정화되면 펌프 ON 직접 요청 |
| `Thumb_Down` | `PUMP_OFF`: 안정화되면 펌프 OFF 직접 요청 |
| `Victory` | `RETURN_TO_START`: 모든 관절이 `0 rad`인 `JointState`를 한 번 발행 |
| `Open_Palm` | `KEYBOARD_CONTROL`: 안정된 손바닥이 보이는 동안 키보드 XYZ 제어 활성화 |
| `Closed_Fist` | 지원하지 않음: `Unsupported`이며 로봇 출력 없음 |

펌프 제스처와 `Victory`는 `Open_Palm` 없이 직접 실행된다. 안정 제스처 이벤트는 한 연속 구간에 한 번만 발행되므로 같은 동작을 다시 실행하려면 손을 내리거나 모양을 바꾼 뒤 다시 보여 준다.

`Victory`는 Home이 아니라 여섯 관절의 절대 `0 rad` 목표다. 펌프 상태는 바꾸지 않으며 현재 자세에 따라 큰 이동이 될 수 있다.

## Open_Palm 키보드 제어

| 키 | XYZ 증분 |
| --- | --- |
| `W` / `S` | `+X` / `-X` |
| `A` / `D` | `+Y` / `-Y` |
| `R` / `F` | `+Z` / `-Z` |

`keyboard_step_m` 기본값은 `0.005`, 즉 `5 mm`다. 실제 모드에서는 `xyz_feedback_timeout_s` 기본 `0.5초` 안에 받은 최신 `/mirobot/xyz` feedback에 키 증분을 더해 `/mirobot/xyz_command` 목표를 만든다. feedback이 없거나 오래됐으면 차단한다. Driver dry-run에서는 `dry_run_initial_xyz_m` 기본 `[0.200, 0.000, 0.220] m`에서 시작하는 내부 모의 위치에 입력을 누적한다. dry-run에서 `Victory`가 처리되면 모의 XYZ도 이 시작값으로 초기화되어 다음 키 입력이 시작 위치를 기준으로 계산된다.

키는 터미널이 아니라 recognizer의 OpenCV 창에서 읽는다. 키 입력 전에 창을 클릭해 focus를 둬야 한다. 인식 노드는 매 처리 프레임에 `/gesture_keyboard_active`를 발행하고, 안정된 `Open_Palm`이면 `1`, 그 외에는 `0`을 담는다. 활성 프레임에서 누른 `w/s/a/d/r/f`만 `/gesture_keyboard_cmd`로 보낸다.

손 소실, 다른 제스처, 낮은 점수는 해당 프레임에서 바로 활성 값을 `0`으로 만든다. Controller도 heartbeat가 `keyboard_active_timeout_s` 기본 `0.3초` 동안 갱신되지 않으면 키보드를 잠근다. `show_window:=false`이면 활성 heartbeat는 계속 발행하지만 OpenCV 키 명령은 발행하지 않는다.

두 Topic은 모두 `std_msgs/msg/String`이며 `time.monotonic_ns()` 기준 프레임 시각과 활성 구간 ID를 포함한다.

```text
/gesture_keyboard_active: v1:<timestamp_ns>:<activation_ns>:1|0
/gesture_keyboard_cmd:    v1:<timestamp_ns>:<activation_ns>:w|s|a|d|r|f
```

`timestamp_ns`는 해당 프레임의 monotonic 시각이다. `activation_ns`는 `Open_Palm`이 비활성에서 활성으로 바뀌는 상승 프레임의 monotonic 시각을 구간 ID로 사용한 값이며, 새 활성 구간마다 다시 만든다. 키 명령은 그 키를 읽은 활성 프레임의 `timestamp_ns`와 현재 `activation_ns`를 함께 사용한다. Controller는 프로토콜 버전, 프레임 시각과 현재 활성 구간 ID가 모두 맞을 때만 키를 실행한다. 따라서 이전 구간의 비활성 `0` heartbeat가 DDS에서 누락되더라도, 이전 `activation_ns`를 가진 stale key는 새 구간에서 실행되지 않는다.

이 잠금은 새 키 명령만 막는다. 이미 Driver에 전달된 이동은 계속될 수 있고 펌프 상태도 자동으로 바뀌지 않으므로, 펌프 해제는 `Thumb_Down`으로 별도 요청한다.

## ROS 2 인식 노드

### 터미널 1

```bash
ros2 launch mirobot_gesture_control gesture_recognition.launch.py
```

### 터미널 2

```bash
ros2 topic echo /gesture_cmd
```

```text
Topic: /gesture_cmd
Type:  std_msgs/msg/String
Data:  Thumb_Up | Thumb_Down | Victory | Open_Palm
QoS:   RELIABLE, VOLATILE
```

기본 점수 `0.7`, 유지시간 `0.7초`를 만족한 지원 제스처만 안정화 순간에 한 번 발행한다. 프레임 처리 공백이 기본 `0.5초`를 넘으면 후보와 유지시간을 초기화한다. 이 launch는 Driver와 Controller를 실행하지 않으므로 로봇이 움직이지 않는다.

```bash
ros2 topic echo /gesture_keyboard_active
ros2 topic echo /gesture_keyboard_cmd
```

두 Topic은 모두 `std_msgs/msg/String`이다. 첫 Topic은 `v1:<timestamp_ns>:<activation_ns>:1|0` 형식의 프레임별 heartbeat, 두 번째는 `v1:<timestamp_ns>:<activation_ns>:<key>` 형식의 활성 프레임 키 명령이다.

## Controller와 Driver 계약

Controller는 Serial을 직접 열지 않고 Driver의 ROS 인터페이스만 사용한다.

| 인터페이스 | 용도 |
| --- | --- |
| `/gesture_keyboard_active` | `v1:<timestamp_ns>:<activation_ns>:1|0` 형식의 프레임별 Open-Palm 활성 heartbeat |
| `/gesture_keyboard_cmd` | `v1:<timestamp_ns>:<activation_ns>:<key>` 형식의 XYZ 키 명령 |
| `/mirobot/joint_command` | `Victory`의 여섯 관절 `0 rad` 목표 |
| `/mirobot/xyz_command` | 키 입력으로 계산한 meter 단위 XYZ 목표 |
| `/mirobot/xyz` | XYZ 증분 계산용 feedback |
| `/mirobot/set_pump` | 펌프 ON/OFF 서비스 |
| `/mirobot/home` | 자동 Home을 끈 경우 수동 Home 서비스 |
| `/mirobot/set_motion_enabled` | 자동 Home을 끈 경우 모션 허용/차단 서비스 |
| `/mirobot/dry_run` | 실제 Driver 모드 handshake |
| `/mirobot/hardware_enabled` | Driver 하드웨어 게이트 상태 |
| `/mirobot/connected` | Serial 연결 상태 |
| `/mirobot/motion_enabled` | 모션 허용 상태 |
| `/mirobot/is_busy` | Driver 작업 상태 |

| 실행 상태 | 결과 |
| --- | --- |
| Controller 단독 `dry_run=true` | Driver의 펌프·Joint·XYZ 출력 없음 |
| Driver `dry_run=true` | Serial을 열지 않고 G-code를 로그로만 확인 |
| Driver `dry_run=false`, `hardware_enabled=false` | Home, 모션 허용, 이동과 펌프 ON 차단 |
| Driver `dry_run=false`, `hardware_enabled=true` | 연결, Home, 최신 Idle, 모션 허용, not-busy 등 모든 게이트를 통과한 명령만 전송 |

키보드 활성은 이동 권한을 대신하지 않는다. Controller와 Driver가 실행 모드, 연결, Home, 모션 허용, 최신 상태와 busy를 각각 검사한다. 실제 XYZ 증분에는 최신 feedback도 필요하다. 펌프 ON은 하드웨어와 상태 게이트를 통과해야 하고, 펌프 OFF는 연결된 장치에 안전 해제를 직접 시도한다.

## 전체 시스템 dry-run

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  driver_dry_run:=true \
  hardware_enabled:=false
```

전체 launch는 `auto_home:=true`로 시작하고 Home 흐름이 끝나면 모션을 자동 허용한다. dry-run에서는 `$H`와 이후 명령이 로그에만 표시되고 Serial은 열리지 않는다.

```bash
ros2 topic echo --once /mirobot/dry_run
ros2 topic echo --once /mirobot/motion_enabled
```

두 값이 모두 `true`인지 확인한 다음 OpenCV 창에 focus를 둔다. 안정된 `Open_Palm`을 계속 보이며 `w/s/a/d/r/f`를 한 번씩 눌러 5 mm XYZ 로그를 확인한다. 손을 내린 뒤에는 키가 무시되어야 한다. 이어서 펌프 제스처, `Victory`, 그리고 출력이 없어야 하는 `Closed_Fist`를 각각 확인한다.

## 실제 Mirobot

웹캠, 인식 Topic과 전체 dry-run을 먼저 완료한다. Home 경로와 작업 공간을 비우고, 관절 0 자세와 각 XYZ 방향이 실제 설치에서 안전한지 확인한다.

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  port:=/dev/ttyUSB0 \
  driver_dry_run:=false \
  hardware_enabled:=true
```

전체 launch는 최신 안전 상태를 받은 뒤 자동 Home을 실행하며, Home 완료가 확인되면 `/mirobot/motion_enabled: true`로 자동 전환한다. 따라서 정상적인 전체 launch에서는 모션 허용 서비스를 따로 호출하지 않는다.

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

Home 완료, `is_busy: false`, `motion_enabled: true`와 최신 XYZ를 모두 확인한 뒤 OpenCV 창에 focus를 둔다. 안정된 `Open_Palm`을 계속 보이며 키를 한 번씩 누르고, 매 이동 완료를 확인한다. 손을 내리면 즉시 잠기는지도 먼저 시험한다. 펌프 직접 제스처와 `Victory`는 주변을 다시 확인한 뒤 별도로 시험한다.

`auto_home:=false`를 사용하면 자동 Home과 자동 모션 허용을 모두 생략한다. 이 경우 수동으로 실행한다.

```bash
ros2 service call /mirobot/home \
  std_srvs/srv/Trigger "{}"

# non-Idle -> Idle과 is_busy: false를 확인한 뒤 호출
ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

## 정지

```bash
ros2 service call /mirobot/set_pump \
  std_srvs/srv/SetBool "{data: false}"

ros2 service call /mirobot/set_motion_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

응답과 실제 상태를 확인한 뒤 전체 시스템 터미널에서 `Ctrl+C`를 누른다. 모션 비활성화는 새 명령만 막으며 이미 진행 중인 동작을 정지시키지 않는다.

`pump_off_on_shutdown: true`이면 실제 연결된 Driver가 종료 중 펌프 OFF를 best-effort로 시도한다. 장치 ACK나 실제 OFF를 보장하지 않으며 진행 중인 로봇 동작도 멈추지 않는다.

**비상 상황에서는 소프트웨어 종료에 의존하지 말고 Mirobot의 물리적 비상 정지, 전원 차단과 진공 해제 절차를 사용한다.**

## 인식이 잘되지 않을 때

- 손과 배경이 구분되도록 조명을 밝게 하고 역광을 피한다.
- 손 전체와 손목 일부가 보이도록 거리를 조절한다.
- 손가락이 겹치지 않게 방향을 조금씩 바꾼다.
- 같은 손 모양을 `0.7초` 이상 유지한다.
- 키가 반응하지 않으면 OpenCV 창 focus와 `/gesture_keyboard_active`를 확인한다.
- `--camera-index 1`, `2`처럼 카메라 번호를 바꾼다.

## 권장 실습 순서

```text
1. webcam_test로 카메라 연결 확인
2. mediapipe_gesture_test로 손동작과 인식 점수 확인
3. gesture_recognizer_node로 /gesture_cmd 발행 확인
4. 전체 시스템을 dry-run으로 확인
5. 검증된 좌표로 실제 Mirobot 연결
```

## 테스트 범위

```bash
colcon test --packages-select mirobot_driver mirobot_gesture_control
colcon test-result --verbose
```

자동 테스트는 카메라를 요구하지 않는다. 실제 웹캠 영상, OpenCV focus, Serial, Home, 이동 방향, 펌프와 물리적 정지는 장치가 연결된 환경에서 확인해야 한다.

## 라이선스와 모델 출처

프로젝트 자체 작성 코드는 Apache-2.0, `mirobot_driver`는 MIT를 따른다. 포함된 MediaPipe 모델의 출처와 확인 사항은 `models/README.md`를 따른다.
