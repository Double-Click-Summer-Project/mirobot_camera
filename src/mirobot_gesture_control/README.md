# mirobot_gesture_control

MediaPipe 손동작을 독립적으로 시험하거나 ROS 2 Topic을 거쳐 Mirobot Driver로 전달하는 패키지다.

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
| `gesture_recognizer_node` | 안정된 제스처를 `/gesture_cmd`로 한 번 발행 | 없음 |
| `gesture_controller` | `/gesture_cmd`를 Driver 펌프·XYZ 명령으로 변환 | 안전 설정에 따라 실행 |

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

기본 모델은 `share/mirobot_gesture_control/models/gesture_recognizer.task`에 설치된다. 모델 출처와 체크섬을 기록한 `models/README.md`도 같은 설치 디렉터리에 포함된다.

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

이 테스트에서는 Mirobot이 움직이지 않는다. Mirobot 전원과 USB Serial 연결 없이 실행할 수 있으며 Driver, Home, 이동, 펌프와 `/gesture_cmd`를 전혀 실행하지 않는다.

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

영상은 좌우 반전되며 한 손의 21개 Landmark, 연결선과 손 영역을 표시한다.

| 화면 항목 | 의미 |
| --- | --- |
| `Gesture` | 안정화 전에도 매 프레임 표시하는 현재 인식 결과 |
| `Score` | 현재 제스처의 MediaPipe 신뢰도 |
| `Hold Time` | 기준 점수 이상의 같은 동작을 유지한 실제 시간 |
| `Stable` | 점수와 유지시간 조건을 모두 만족했는지 여부 |
| `Mapped Action` | 화면 안내용 의미이며 실제 명령이 아님 |
| `FPS` | 현재 처리 속도 |

손이 없으면 `No hand detected`, 판별하지 못하면 `Gesture: Unknown`, 점수가 낮으면 `Low confidence`를 표시한다. 안정화 중에는 `Hold gesture...`, 완료되면 `Stable: YES`, 다른 제스처는 `Unsupported: 이름`으로 표시한다.

## 손동작과 매핑

| 제스처 | 손 모양 | 동작 |
| --- | --- | --- |
| `Thumb_Up` | 엄지를 제외한 네 손가락을 접고 엄지만 위로 올림 | `PUMP_ON` |
| `Thumb_Down` | 엄지를 제외한 네 손가락을 접고 엄지만 아래로 내림 | `PUMP_OFF` |
| `Closed_Fist` | 다섯 손가락을 모두 접어 주먹을 쥠 | `MOVE_TO_PICK` |
| `Victory` | 검지와 중지만 펴서 V자를 만들고 나머지는 접음 | `RETURN_TO_START` |
| `Open_Palm` | 다섯 손가락을 펴고 손바닥을 카메라 쪽으로 보임 | `READY` |

단독 테스트의 `Mapped Action`은 표시용이다. 실제 제어는 ROS 2 인식 노드, Controller와 Driver를 모두 실행했을 때만 가능하다.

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
Data:  Thumb_Up | Thumb_Down | Closed_Fist | Victory | Open_Palm
QoS:   RELIABLE, VOLATILE
```

기본 점수 `0.7`, 유지시간 `0.7초`를 만족한 지원 제스처만 안정화 순간에 한 번 발행한다. 이 launch는 Driver와 Controller를 실행하지 않으므로 로봇이 움직이지 않는다.

프레임 처리 공백이 기본 `0.5초`를 넘으면 후보와 유지시간을 초기화한다.

## Controller와 Driver 계약

Controller는 Serial을 직접 열지 않고 Driver의 ROS 인터페이스만 사용한다.

| 인터페이스 | 용도 |
| --- | --- |
| `/mirobot/xyz_command` | meter 단위 XYZ 목표 |
| `/mirobot/set_pump` | 펌프 ON/OFF 서비스 |
| `/mirobot/home` | `auto_home` 비활성화 시 수동 Home 또는 Home 재시도 서비스 |
| `/mirobot/set_motion_enabled` | 이동 허용/차단 서비스 |
| `/mirobot/dry_run` | 실제 Driver 모드 handshake |
| `/mirobot/hardware_enabled` | Driver 하드웨어 게이트 상태 |
| `/mirobot/connected` | Serial 연결 상태 |
| `/mirobot/motion_enabled` | 이동 허용 상태 |
| `/mirobot/is_busy` | Driver 작업 상태 |

`/mirobot/dry_run`과 `/mirobot/hardware_enabled`는 transient-local 상태 Topic이다. Controller는 `/mirobot/dry_run`을 받아 실제 Driver 모드를 확인한다. 첫 모드 상태를 받기 전이거나 설정과 실제 모드가 다르면 능동 명령을 차단한다.

| 실행 상태 | 결과 |
| --- | --- |
| Controller 단독 `dry_run=true` | 펌프 서비스와 XYZ Topic을 보내지 않음 |
| Driver `dry_run=true` | Serial을 열지 않고 G-code를 로그로만 확인 |
| Driver `dry_run=false`, `hardware_enabled=false` | Home, 모션 허용, 이동과 펌프 ON을 차단 |
| Driver `dry_run=false`, `hardware_enabled=true` | 모든 Driver 상태 게이트를 만족한 명령만 실제 전송 |

실제 Serial이 연결된 경우 펌프 OFF는 READY, Home, 모션과 하드웨어 게이트 없이 시도할 수 있다.

## READY와 명령 게이트

인식 안정화 `0.7초`와 READY 유효시간 `5초`는 서로 다른 조건이다.

- `Open_Palm`은 다음 능동 명령 한 번을 최대 `5초` 동안 허용한다.
- `Thumb_Up`, `Closed_Fist`, `Victory`의 실행 시도는 성공 여부와 관계없이 READY를 소비한다.
- `Thumb_Down`은 READY 없이 펌프 OFF를 요청하고 READY를 해제한다.
- Driver 모드 불일치, 실제 모드의 연결 해제, 모션 비활성화와 busy 상태는 READY를 해제한다.
- 시간이 지났거나 명령이 거부되면 상태를 확인하고 `Open_Palm`부터 다시 보여 준다.

직접 `gesture_controller`만 실행하면 `dry_run: true`이므로 펌프 서비스와 XYZ Topic을 보내지 않는다. 전체 launch는 Controller가 Driver로 명령을 전달하도록 이 값을 해제하지만 Driver 자체는 기본 `driver_dry_run:=true`이다.

## 이동 좌표

`config/gesture_control.yaml`의 좌표 단위는 meter이다.

```yaml
pick_position_m: [0.200, 0.000, 0.150]
start_position_m: [0.200, 0.000, 0.220]
pick_position_configured: false
start_position_configured: false
ready_timeout_s: 5.0
```

기본 좌표는 dry-run 로그용 예시다. 실제 환경에서 저속으로 검증한 좌표를 넣은 뒤에만 각 `configured` 값을 `true`로 바꾼다.

## 전체 시스템 dry-run

### 터미널 1

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  driver_dry_run:=true \
  hardware_enabled:=false
```

전체 launch의 `auto_home` 기본값은 `true`다. dry-run에서는 Serial을 열지 않으므로 시작 시 Home 명령 `$H`도 로그에만 표시되고 실제 로봇은 움직이지 않는다. 자동 Home이 끝나면 `/mirobot/motion_enabled`도 자동으로 `true`가 된다.

### 상태 확인과 제스처 시험

```bash
ros2 topic echo /mirobot/motion_enabled
```

`/mirobot/dry_run: true`와 `/mirobot/motion_enabled: true`가 확인되기 전에는 손동작을 보여 주지 않는다. 확인 후 `Open_Palm`을 보여 주고 5초 안에 동작을 시험한다. Serial은 열리지 않고 G-code 로그만 출력된다.

## 실제 Mirobot 실행

단독 인식, Topic과 dry-run을 완료하고 검증된 pick/start 좌표를 설정한 뒤에만 실행한다.

### 터미널 1

손을 카메라에서 내리고 로봇 주변을 확인한다.

```bash
ros2 launch mirobot_gesture_control gesture_system.launch.py \
  port:=/dev/ttyUSB0 \
  driver_dry_run:=false \
  hardware_enabled:=true
```

### 터미널 2

`/mirobot/dry_run: false`, `/mirobot/hardware_enabled: true`, `/mirobot/connected: true`를 먼저 확인한다. 이 두 실행 옵션을 모두 만족한 실제 모드에서만 Driver가 시작 시 `$H`를 자동 전송한다. `driver_dry_run:=false`이더라도 `hardware_enabled:=false`이면 자동 Home을 실제로 전송하지 않는다.

`auto_home:=true`이면 Driver는 최신의 완전한 상태를 받은 뒤 `$H`를 보내며 Serial이 재연결될 때마다 자동 Home을 다시 수행한다. 작업 공간을 항상 비워 두거나 자동 이동이 안전하지 않으면 `auto_home:=false`를 사용한다.

```bash
ros2 topic echo /mirobot/status
# non-Idle -> Idle 확인 후 Ctrl+C
ros2 topic echo --once /mirobot/is_busy
ros2 topic echo --once /mirobot/motion_enabled
```

Home 상태가 `non-Idle -> Idle`로 바뀌고 `is_busy: false`가 되면 전체 launch가 `motion_enabled: true`로 자동 전환한다. 이 세 가지를 모두 확인하기 전에는 어떤 제어 손동작도 보여 주지 않는다. 자동 Home이 실패하거나 완료 판정을 받지 못하면 모션은 계속 차단된다.

Driver는 `hardware_enabled=true`, 열린 Serial, 최신의 완전한 상태, Home 완료, 모션 허용, Idle과 not-busy를 다시 검사한다. 기본 Home 확인은 명령 뒤 `non-Idle → Idle`을 요구하며 `allow_idle_only_homing_confirmation` 기본값은 `false`다. `Victory`는 start 좌표 이동이지 Home이 아니다.

### 자동 Home을 끈 경우

전체 launch에 `auto_home:=false`를 추가하면 자동 Home과 자동 모션 허용이 모두 실행되지 않는다. `mirobot_driver`를 단독으로 실행할 때도 `auto_home`과 `enable_motion_after_auto_home`의 기본값은 각각 `false`다. 이 경우 연결을 확인한 뒤 다음 순서로 직접 진행한다.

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

응답과 실제 상태를 확인한 뒤 전체 시스템 터미널에서 `Ctrl+C`를 누른다. `set_motion_enabled: false`는 새 명령만 막으며 이미 진행 중인 동작을 정지시키지 않는다.

`pump_off_on_shutdown: true`이면 실제 연결된 Driver가 종료 중 펌프 OFF를 한 번의 제한된 Serial 쓰기로 시도한다. 장치 ACK나 실제 OFF를 확인하지 않는 best-effort 처리이며 진행 중인 로봇 동작도 정지시키지 않는다.

**비상 상황에서는 소프트웨어 종료에 의존하지 말고 Mirobot의 물리적 비상 정지, 전원 차단과 진공 해제 절차를 사용한다.**

## 인식이 잘되지 않을 때

- 손과 배경이 구분되도록 조명을 밝게 하고 역광을 피한다.
- 손 전체와 손목 일부가 보이도록 거리를 조절한다.
- 손가락이 겹치지 않게 방향을 조금씩 바꾼다.
- 같은 손 모양을 `0.7초` 이상 유지한다.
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

자동 테스트는 카메라를 요구하지 않는다. 실제 웹캠 영상, Serial, Home, 좌표 이동, 펌프와 물리적 정지는 장치가 연결된 환경에서 확인해야 한다.

## 라이선스와 모델 출처

프로젝트 자체 작성 코드는 Apache-2.0, `mirobot_driver`는 MIT를 따른다. 포함된 MediaPipe 모델의 라이선스는 별도로 주장하지 않으며 `models/README.md`의 출처와 확인 사항을 따른다.
