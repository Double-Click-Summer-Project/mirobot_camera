# mirobot_gesture_control

웹캠과 MediaPipe를 이용해 손동작을 인식하고, 검증이 끝난 뒤 ROS2 기반 Mirobot 제어로 단계적으로 확장하기 위한 패키지입니다.

## 패키지 구조

이 기능과 관련된 핵심 파일은 다음과 같습니다.

```text
mirobot_gesture_control/
├── mirobot_gesture_control/
│   ├── gesture_logic.py
│   ├── webcam_test.py
│   └── mediapipe_gesture_test.py
├── models/
│   └── gesture_recognizer.task  # 기본 인식 모델
├── test/
│   └── test_gesture_logic.py
├── setup.py
└── README.md
```

- `gesture_logic.py`: 제스처 매핑, 점수 판정, 실제 경과시간 기반 안정화 및 모델 경로 검증을 제공하는 ROS2 비의존 공통 로직
- `webcam_test.py`: 손동작 인식 없이 웹캠 연결과 영상만 확인하는 프로그램
- `mediapipe_gesture_test.py`: 웹캠, MediaPipe Gesture Recognizer와 화면 표시만 실행하는 독립 프로그램
- `test/test_gesture_logic.py`: 실제 웹캠이나 MediaPipe 모델 없이 공통 판단 로직을 검증하는 단위 테스트

## 실행 파일

| 실행 파일 | 용도 |
| --- | --- |
| `webcam_test` | 웹캠 연결과 영상 입력만 확인 |
| `mediapipe_gesture_test` | MediaPipe 손동작, 점수, 유지시간과 Landmark를 독립적으로 확인 |

```bash
ros2 run mirobot_gesture_control webcam_test
ros2 run mirobot_gesture_control mediapipe_gesture_test
```

`ros2 run`은 설치된 Python 콘솔 실행 파일을 찾기 위해서만 사용됩니다. `mediapipe_gesture_test.py` 자체는 ROS2 노드가 아니며 `rclpy`, ROS 메시지, Mirobot Driver, Gesture Controller 또는 Serial 제어 모듈을 import하거나 실행하지 않습니다. ROS2 Topic을 구독하거나 발행하지 않고, Serial Port를 열지 않으며, Home·로봇 이동·펌프 제어를 포함한 어떤 로봇 명령도 실행하지 않습니다.

## MediaPipe 손동작 인식 단독 테스트

이 테스트는 다음 경로만 실행합니다.

```text
웹캠 영상 입력
→ MediaPipe Gesture Recognizer 실행
→ 손의 21개 Landmark와 연결선 표시
→ 현재 손동작, 점수와 안정화 상태를 화면에 표시
```

실제 Mirobot은 움직이지 않습니다. Mirobot 전원이나 USB Serial 연결 없이 실행할 수 있으며, `/gesture_cmd`를 포함한 ROS2 Topic과 로봇 제어 명령은 전혀 사용하지 않습니다. 화면의 `Mapped Action`은 제스처가 나중에 어떤 의미로 사용되는지를 보여주는 문자열일 뿐이며 해당 동작을 실행하지 않습니다.

영상은 거울을 보는 것처럼 좌우 반전됩니다. 한 손만 인식하며, 손의 21개 Landmark와 연결선 및 손 영역을 원본 프레임 비율 위에 표시합니다.

### 의존성 설치

ROS2 워크스페이스를 빌드하기 전에 MediaPipe Python 패키지를 설치합니다. 이 PyPI 의존성은 `rosdep`이나 `colcon build`가 자동으로 설치하지 않으므로 아래 명령을 반드시 먼저 실행합니다. OpenCV는 `package.xml`의 `python3-opencv` 의존성으로 준비할 수 있습니다.

```bash
cd ~/mirobot_camera
python3 -m pip install --upgrade \
  -r src/mirobot_gesture_control/requirements.txt
```

### 모델 준비

모델 경로를 지정하지 않으면 설치된 패키지에서 다음 파일을 찾습니다.

```text
share/mirobot_gesture_control/models/gesture_recognizer.task
```

저장소에 포함된 `models/gesture_recognizer.task`는 빌드할 때 위 경로로 설치됩니다. 파일이 없거나 크기가 0이라면 빈 파일을 만들지 말고 MediaPipe의 공식 Gesture Recognizer 모델을 내려받은 뒤 다시 빌드하십시오.

```bash
cd ~/mirobot_camera
mkdir -p src/mirobot_gesture_control/models
curl -L \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task \
  -o src/mirobot_gesture_control/models/gesture_recognizer.task

colcon build --packages-select mirobot_gesture_control
source install/setup.bash
```

다른 위치의 정상적인 모델을 사용할 때는 `--model-path`로 직접 지정할 수 있습니다.

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --model-path /absolute/path/to/gesture_recognizer.task
```

모델이 없거나 로딩할 수 없으면 프로그램은 사용한 실제 경로와 다운로드 안내를 출력하고 종료합니다.

### 실행 방법

기본 실행:

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test
```

카메라 번호 변경:

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --camera-index 1
```

점수 기준과 유지시간 변경:

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --min-score 0.7 \
  --hold-seconds 0.7
```

카메라가 요청할 해상도 변경:

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --width 1280 \
  --height 720
```

지원하는 CLI 옵션은 다음과 같습니다.

| 옵션 | 설명 |
| --- | --- |
| `--camera-index` | OpenCV가 열 웹캠 번호 |
| `--model-path` | 사용할 `gesture_recognizer.task`의 직접 경로 |
| `--min-score` | 제스처 후보로 인정할 최소 점수, 기본값 `0.7` |
| `--hold-seconds` | 안정 상태가 되기 위한 연속 유지시간, 기본값 `0.7`초 |
| `--width` | 웹캠에 요청할 영상 너비 |
| `--height` | 웹캠에 요청할 영상 높이 |

`q` 또는 `ESC`를 누르면 종료할 수 있고 `Ctrl+C`도 정상 처리됩니다.

### 테스트할 손 모양

한 번에 한 손만 카메라에 보이도록 하고 다음 모양을 만드십시오.

`Thumb_Up`:
엄지를 제외한 네 손가락을 접고 엄지만 위로 올림

`Thumb_Down`:
엄지를 제외한 네 손가락을 접고 엄지만 아래로 내림

`Closed_Fist`:
다섯 손가락을 모두 접어 주먹을 쥠

`Victory`:
검지와 중지만 펴서 V자를 만들고 나머지 손가락은 접음

`Open_Palm`:
다섯 손가락을 모두 펴고 손바닥을 카메라 쪽으로 보임

MediaPipe가 그 밖의 기본 제스처를 반환해도 프로그램은 계속 실행되며 `Unsupported: 제스처명`으로 표시합니다.

### 화면 정보

현재 인식 결과는 안정화가 끝날 때까지 숨기지 않고 매 프레임 즉시 갱신됩니다. 안정화 결과는 별도의 `Stable` 항목으로 표시됩니다.

| 항목 | 의미 |
| --- | --- |
| `Gesture` | 현재 프레임에서 MediaPipe가 인식한 제스처 이름 |
| `Score` | 현재 제스처에 대한 MediaPipe 신뢰도 |
| `Hold Time` | 점수 기준을 만족한 같은 지원 제스처가 연속으로 유지된 실제 경과시간 |
| `Stable` | 점수 기준과 유지시간을 모두 만족했는지 여부 |
| `Mapped Action` | 사용자에게 보여주기 위한 제스처 의미이며 실제 로봇 명령이 아님 |
| `FPS` | 현재 영상 처리 속도 |

기본 설정에서는 점수가 `0.7` 이상인 같은 제스처를 `0.7`초 동안 유지해야 `Stable: YES`가 됩니다. 손이 사라지거나 다른 제스처로 바뀌면 유지시간은 처음부터 다시 계산합니다. 프레임 수가 아니라 실제 경과시간을 사용하므로 카메라 FPS가 달라져도 같은 기준을 적용합니다.

상태 문구는 다음과 같이 표시됩니다.

| 상황 | 표시 |
| --- | --- |
| 손이 보이지 않음 | `No hand detected` |
| 손은 있지만 제스처를 판별하지 못함 | `Gesture: Unknown` |
| 점수가 기준보다 낮음 | `Low confidence` |
| 점수는 충분하지만 유지시간이 부족함 | `Hold gesture...` |
| 점수와 유지시간을 모두 만족함 | `Stable: YES` |
| 대상이 아닌 제스처를 인식함 | `Unsupported: 제스처명` |

안정된 동작은 초록색, 인식 중이거나 점수가 낮은 동작은 노란색, 미지원 동작과 화면에 표시할 수 있는 오류 상태는 빨간색으로 표시합니다. 일반 정보와 FPS는 흰색으로 표시하며, 밝거나 어두운 배경에서도 읽을 수 있도록 반투명 정보 영역을 사용합니다. 모델·카메라·GUI 초기화처럼 화면을 열 수 없는 치명적 오류는 터미널에 `Error:`와 실제 경로 또는 카메라 번호를 출력한 뒤 종료합니다.

### 제스처별 표시 의미

| 제스처 | `Mapped Action` |
| --- | --- |
| `Thumb_Up` | `PUMP_ON` |
| `Thumb_Down` | `PUMP_OFF` |
| `Closed_Fist` | `MOVE_TO_PICK` |
| `Victory` | `RETURN_TO_START` |
| `Open_Palm` | `READY` |

이 표의 값은 화면 안내용입니다. 단독 테스트는 펌프, 로봇 또는 Topic에 어떠한 명령도 보내지 않습니다.

### 인식이 잘되지 않을 때

- 손과 배경이 잘 구분되도록 앞이나 옆에서 충분한 조명을 비추고, 강한 역광은 피합니다.
- 손 전체와 손목 일부가 프레임 안에 들어오도록 카메라와의 거리를 조절합니다.
- 손가락이 서로 가려지지 않도록 손 방향을 조금씩 바꾸고, 엄지 방향과 손바닥 면이 카메라에서 분명히 보이게 합니다.
- 손을 빠르게 움직이지 말고 같은 모양을 기본 유지시간인 `0.7`초 이상 유지합니다.
- 화면이 나오지 않으면 `--camera-index 1`, `--camera-index 2`처럼 번호를 바꾸어 실제 웹캠 번호를 찾습니다.
- 다른 프로그램이 웹캠을 사용 중인지 확인하고, 필요하면 해당 프로그램을 종료한 뒤 다시 실행합니다.

### 권장 실습 순서

1. `webcam_test`로 카메라 연결 확인
2. `mediapipe_gesture_test`로 손동작과 인식 점수 확인
3. `gesture_recognizer_node`로 `/gesture_cmd` 발행 확인
4. 전체 시스템을 dry-run으로 확인
5. 검증된 좌표로 실제 Mirobot 연결

1단계와 2단계에서는 Mirobot Driver, Serial Port 또는 실제 Mirobot 연결이 필요하지 않습니다. 단독 테스트에서 다섯 동작의 이름, 점수와 안정화 상태를 먼저 확인한 뒤에만 ROS2 인식 노드 단계로 넘어가십시오.

3단계의 `gesture_recognizer_node`는 전체 제어 패키지에 해당 ROS2 인식 노드가 준비된 뒤 실행하는 후속 단계입니다. 현재 단독 테스트 실행 파일은 그 노드를 import하거나 자동 실행하지 않습니다.
