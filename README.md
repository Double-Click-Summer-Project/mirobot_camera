# Mirobot Camera

ROS 2 Humble에서 웹캠과 MediaPipe로 손동작을 독립적으로 확인하는 프로젝트다.

## 폴더 구조

```text
mirobot_camera/
├── src/
│   └── mirobot_gesture_control/
│       ├── mirobot_gesture_control/
│       │   ├── gesture_logic.py
│       │   ├── webcam_test.py
│       │   └── mediapipe_gesture_test.py
│       ├── models/
│       │   └── gesture_recognizer.task  # 기본 인식 모델
│       ├── test/
│       │   └── test_gesture_logic.py
│       ├── package.xml
│       ├── requirements.txt
│       └── setup.py
└── README.md
```

## 설치 및 빌드

```bash
cd ~
git clone https://github.com/Double-Click-Summer-Project/mirobot_camera.git
cd mirobot_camera

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --upgrade \
  -r src/mirobot_gesture_control/requirements.txt
```

기본 MediaPipe Gesture Recognizer 모델은 저장소에 포함되어 있다. 파일이
없거나 크기가 0인 경우에만 다음 명령으로 다시 내려받는다.

```bash
mkdir -p src/mirobot_gesture_control/models
curl -L \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task \
  -o src/mirobot_gesture_control/models/gesture_recognizer.task
```

패키지를 빌드한다.

```bash
colcon build --packages-select mirobot_gesture_control
source install/setup.bash
```

모델 경로를 따로 지정하지 않으면 설치된 다음 파일을 사용한다.

```text
share/mirobot_gesture_control/models/gesture_recognizer.task
```

모델이 없거나 비어 있으면 임시 파일을 만들지 않고 실제 경로와 다운로드 방법을 출력한 뒤 종료한다.

## 웹캠 연결 확인

손동작 인식 없이 카메라 영상만 확인한다.

```bash
cd ~/mirobot_camera
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run mirobot_gesture_control webcam_test
```

카메라가 열리지 않으면 번호를 바꿔 실행한다.

```bash
ros2 run mirobot_gesture_control webcam_test --camera-index 1
```

## MediaPipe 손동작 인식 단독 테스트

이 테스트는 Mirobot과 USB Serial 연결 없이 실행할 수 있으며 실제 Mirobot은 움직이지 않는다.

```bash
cd ~/mirobot_camera
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run mirobot_gesture_control mediapipe_gesture_test
```

영상은 거울처럼 좌우 반전된다. 한 손의 21개 Landmark, 연결선, 손 영역과 현재 인식 결과를 실시간으로 표시한다.

`q` 또는 `ESC`를 누르면 종료하며 `Ctrl+C`로도 정상 종료할 수 있다.

### 실행 옵션

```bash
ros2 run mirobot_gesture_control mediapipe_gesture_test \
  --camera-index 1 \
  --model-path /absolute/path/to/gesture_recognizer.task \
  --min-score 0.7 \
  --hold-seconds 0.7 \
  --width 1280 \
  --height 720
```

- `--camera-index`: 사용할 웹캠 번호
- `--model-path`: 직접 사용할 `gesture_recognizer.task` 경로
- `--min-score`: 최소 인식 점수, 기본값 `0.7`
- `--hold-seconds`: 안정 판정 유지시간, 기본값 `0.7`초
- `--width`, `--height`: 카메라에 요청할 영상 크기

## 테스트할 손 모양

한 번에 한 손만 카메라에 보이도록 한다.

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

## 화면 정보

| 항목 | 의미 |
| --- | --- |
| `Gesture` | 현재 프레임에서 인식한 손동작 |
| `Score` | 현재 손동작에 대한 MediaPipe 신뢰도 |
| `Hold Time` | 기준 점수 이상인 같은 손동작을 연속으로 유지한 실제 시간 |
| `Stable` | 점수와 유지시간을 모두 만족했는지 여부 |
| `Mapped Action` | 제스처의 의미를 보여주는 화면용 문자열 |
| `FPS` | 현재 영상 처리 속도 |

현재 제스처는 안정화 전에도 매 프레임 즉시 표시한다. 손이 사라지거나 제스처가 바뀌면 `Hold Time`을 처음부터 다시 계산한다.

| 제스처 | `Mapped Action` |
| --- | --- |
| `Thumb_Up` | `PUMP_ON` |
| `Thumb_Down` | `PUMP_OFF` |
| `Closed_Fist` | `MOVE_TO_PICK` |
| `Victory` | `RETURN_TO_START` |
| `Open_Palm` | `READY` |

손이 없으면 `No hand detected`, 판별하지 못하면 `Gesture: Unknown`, 점수가 낮으면 `Low confidence`로 표시한다. 유지시간이 부족하면 `Hold gesture...`, 조건을 모두 만족하면 `Stable: YES`로 표시한다. 다른 기본 제스처는 `Unsupported: 제스처명`으로 표시하고 계속 실행한다.

안정된 손동작은 초록색, 인식 중이거나 점수가 낮은 상태는 노란색, 미지원 제스처와 오류는 빨간색, 일반 정보와 FPS는 흰색으로 표시한다.

## 인식이 잘되지 않을 때

- 손과 배경이 구분되도록 밝은 조명을 사용하고 강한 역광을 피한다.
- 손 전체와 손목 일부가 보이도록 카메라와의 거리를 조절한다.
- 손가락이 겹치지 않도록 손 방향을 바꾸고 손바닥을 카메라 쪽으로 향한다.
- 손을 빠르게 움직이지 말고 같은 모양을 `0.7`초 이상 유지한다.
- 화면이 나오지 않으면 `--camera-index 1`, `--camera-index 2`처럼 번호를 바꾼다.
- 다른 프로그램이 웹캠을 사용 중인지 확인한다.
- 모델 오류가 나면 출력된 실제 경로를 확인하거나 `--model-path`로 모델을 직접 지정한다.

## 카메라 없이 테스트

점수 기준, 유지시간, 상태 초기화, 제스처 변경, 동작 매핑, 미지원 제스처와 모델 경로 오류는 웹캠 없이 검사할 수 있다.

```bash
cd ~/mirobot_camera
source /opt/ros/humble/setup.bash

colcon test --packages-select mirobot_gesture_control
colcon test-result --verbose
```

## 안전 범위

`ros2 run`은 설치된 콘솔 실행 파일을 찾는 데만 사용한다. `mediapipe_gesture_test`는 ROS 2 노드가 아니며 Mirobot Driver 실행, Serial Port 연결, Home, 로봇 이동, 펌프 제어, `/gesture_cmd` Topic 발행 또는 기타 ROS 2 제어 명령을 수행하지 않는다.

화면의 `Mapped Action`은 의미를 보여주는 문자열일 뿐 실제 로봇 명령이 아니다.
