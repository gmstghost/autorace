# autorace

TurtleBot3와 CSI 카메라로 오토레이스 미션을 수행하는 **ROS 2 (Jazzy)** 패키지입니다.
Lifecycle 기반 미션 구조를 바탕으로, 각 미션의 인식·주행 로직을 구성하고 있습니다.

신호등, 차선 주행, 갈림길(방향 표지판) 미션을 각각 **ROS 2 Lifecycle Node**로 구현해서, 미션 진행에 맞춰 필요한 노드만 켜고 끌 수 있습니다.
영상 처리는 OpenCV의 HSV 색 분리와 컨투어 분석을 사용합니다.

> [!NOTE]
> **개발 중인 패키지입니다.** 원본의 미션 중 일부만 재작업을 마쳤고, 미션 구성, 토픽, 파라미터, 실행 방법이 바뀔 수 있습니다. 진행 상황은 [개발 현황](#개발-현황)을 참고하세요.

## 개발 현황

**작업 완료**

- [x] 신호등 미션 (`traffic_light`)
- [x] 차선 주행, 갈림길 차선 선택 (`line_tracing`)
- [x] 갈림길 방향 표지판 미션 (`intersection`)
- [x] 세 미션 노드의 Lifecycle 전환 (`configure` / `activate` / `deactivate` / `cleanup` / `shutdown`)
- [x] HSV 보정 도구 (`color_picker`), 표지판 판독 디버그 도구 (`intersection_debug`)

**작업 필요**

- [ ] 미션 순차 관리 노드 `core`: `/mission_state`를 받아 다음 미션을 configure·activate하고, `/mission_change`로 미션을 건너뜁니다
- [ ] 공사 구간 미션 (`construction_sign`, `construction`)
- [ ] 주차 미션 (`parking_sign`, `parking`)
- [ ] 차단바 미션 (`blockbar`)
- [ ] 터널 미션 (`tunnel_sign`, `tunnel_nav2`)
- [ ] launch 파일 (`autorace_bringup_launch.py`, `missions_launch.py`)
- [ ] `/line_motor_state`의 `stop` 등 `play` 외의 값 처리. 원본에서는 다른 미션이 주행을 넘겨받을 때 이 값을 씁니다

**정리 필요**

- [ ] `package.xml`에 `cv_bridge`, `sensor_msgs`, `geometry_msgs`, OpenCV, numpy 의존성 추가
- [ ] `intersection_debug`를 `setup.py` entry point에 등록
- [ ] `color_picker`의 저장 경로(`PARAM_FILE`)를 고정 경로가 아닌 방식으로 변경
- [ ] 차선 주행 게인·속도(`kp`, `base_speed`)를 ROS 파라미터로 분리
- [ ] `traffic_light`의 `frame_skip` 파라미터 적용 또는 제거
- [ ] 패키지 설명과 라이선스 명시 (`package.xml`, `setup.py`)

## 주요 특징

- **미션별 Lifecycle Node**: `traffic_light`, `line_tracing`, `intersection` 세 노드가 각자 `configure → activate → deactivate → cleanup` 상태를 가집니다.
- **신호등 출발**: 초록불이 연속 N 프레임 감지되면 차선 주행 노드에 출발 신호를 보냅니다.
- **차선 주행**: 노란 차선(왼쪽)과 흰 차선(오른쪽)의 전방 목표점을 따라가는 P 제어 주행입니다.
- **갈림길 방향 판단**: 파란 원형 표지판 안의 화살표 꼬리 위치로 좌/우를 판독하고, 차선 주행 노드가 해당 방향의 갈림길 차선을 고르게 합니다.
- **보정·디버그 도구**: 카메라 영상을 클릭해 HSV 범위를 잡는 `color_picker`, 표지판 판독 근거를 실시간으로 보여주는 `intersection_debug`를 포함합니다.

## 시스템 구성

```mermaid
flowchart LR
    CAM["CSI Camera<br/>/csi_camera_1/compressed"]
    TL["traffic_light<br/>(LifecycleNode)"]
    IN["intersection<br/>(LifecycleNode)"]
    LT["line_tracing<br/>(LifecycleNode)"]
    TB3["TurtleBot3"]
    MGR["CLI (ros2 lifecycle set)<br/>core 노드는 이식 예정"]

    CAM --> TL
    CAM --> IN
    CAM --> LT
    TL -- "/line_motor_state: play" --> LT
    IN -- "/direction: left / right / straight" --> LT
    LT -- "/cmd_vel (TwistStamped)" --> TB3
    TL -- "/mission_state: traffic_light" --> MGR
    IN -- "/mission_state: intersection" --> MGR
    MGR -. "configure / activate / deactivate" .-> TL
    MGR -. "configure / activate / deactivate" .-> IN
    MGR -. "configure / activate / deactivate" .-> LT
```

> 원본의 미션 관리 노드 `core`는 아직 이 저장소로 옮기지 않았습니다.
> 지금은 [실행 방법](#실행-방법)처럼 `/mission_state`를 확인하면서 CLI로 상태를 전환합니다.

## Lifecycle 설계

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure
    Inactive --> Active: activate
    Active --> Inactive: deactivate
    Inactive --> Unconfigured: cleanup
    Unconfigured --> Finalized: shutdown
    Inactive --> Finalized: shutdown
    Active --> Finalized: shutdown
    Finalized --> [*]
```

| 전환 | 콜백 | 이 패키지에서 하는 일 |
|---|---|---|
| configure | `on_configure` | 파라미터 읽기, lifecycle publisher 생성, 카메라 subscription 생성 |
| activate | `on_activate` | 판단용 카운터·후보 방향 초기화, 영상 처리 플래그 켜기, publisher 활성화 |
| deactivate | `on_deactivate` | 영상 처리 플래그 끄기, OpenCV 창 닫기 (노드별 추가 동작은 아래 참고) |
| cleanup | `on_cleanup` | publisher와 subscription 제거 |
| shutdown | `on_shutdown` | 영상 처리 중단 |

## 노드 상세

### `traffic_light` — 신호등

- 화면 세로 가운데 1/3에서 빨강·초록 영역을 HSV로 찾습니다. 둘 다 보이면 넓은 쪽을 택합니다.
- 초록불이 `confirm_frames`번 연속 감지되면 `/line_motor_state`에 `play`, `/mission_state`에 `traffic_light`를 한 번 발행합니다.

### `line_tracing` — 차선 주행

- 화면 아래쪽에서 노란 차선(왼쪽)과 흰 차선(오른쪽)을 찾아 두 차선 앞쪽 끝의 중점을 따라갑니다. 한쪽만 보이면 차선 폭의 절반만큼 옮긴 점을 씁니다.
- 목표점 각도 θ로 P 제어합니다: `linear.x = 0.1`, `angular.z = -0.012 × θ`
- `/line_motor_state`로 `play`를 받기 전까지는 정지해 있습니다.
- `/direction`이 `left`면 바깥 노란 차선(가장 왼쪽 노랑), `right`면 바깥 흰 차선(가장 오른쪽 흰색) 하나만 `lane_width/2` 간격을 두고 따라갑니다. 그 밖의 값이면 일반 차선(노랑+흰색)을 따라갑니다.

### `intersection` — 갈림길 표지판

- 파란 원형 표지판 안의 화살표를 찾아, 꼬리가 오른쪽으로 치우치면 `left`, 왼쪽이면 `right`로 판단합니다.
- 같은 방향이 `confirm_frames`번 연속 감지되면 `/direction`에 발행하고, `hold_sec` 뒤에 `straight`와 `/mission_state`의 `intersection`을 발행합니다.

## 토픽

| 토픽 | 타입 | 발행 | 구독 | 내용 |
|---|---|---|---|---|
| `/csi_camera_1/compressed` | `sensor_msgs/CompressedImage` | 카메라 노드 | 모든 미션 노드 | 입력 영상 (`image_topic` 파라미터로 변경 가능) |
| `/line_motor_state` | `std_msgs/String` | `traffic_light` | `line_tracing` | `play`: 주행 시작 |
| `/direction` | `std_msgs/String` | `intersection` | `line_tracing` | `left` / `right` / `straight` |
| `/mission_state` | `std_msgs/String` | `traffic_light`, `intersection` | (`core`, 이식 예정) | 완료된 미션 이름 |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | `line_tracing` | TurtleBot3 | 주행 속도 명령 |
| `/detect/image_output/compressed` | `sensor_msgs/CompressedImage` | `traffic_light`, `intersection` | — | 검출 결과 시각화 영상 |
| `/detect/image_output_sub1/compressed` | `sensor_msgs/CompressedImage` | `traffic_light` | — | 빨강 마스크 (캘리브레이션 모드) |
| `/detect/image_output_sub3/compressed` | `sensor_msgs/CompressedImage` | `traffic_light` | — | 초록 마스크 (캘리브레이션 모드) |

## 디렉토리 구조

```
autorace/
├── autorace/
│   ├── missions/
│   │   ├── traffic_light.py    # 신호등 미션 (LifecycleNode)
│   │   ├── line_tracing.py     # 차선 주행 (LifecycleNode)
│   │   └── intersection.py     # 갈림길 표지판 미션 (LifecycleNode)
│   ├── detector.py             # 차선 검출, 화살표 표지판 판독
│   ├── tracker.py              # 컨투어 추출·정렬 유틸리티
│   ├── color_params.py         # HSV 임계값 (color_picker가 덮어씀)
│   ├── color_picker.py         # HSV 범위 보정 GUI
│   └── intersection_debug.py   # 표지판 판독 디버그 뷰어
├── test/                       # ament 린트 테스트 (flake8, pep257, copyright)
├── package.xml
├── setup.py
└── setup.cfg
```

## 설치 및 빌드

### 환경

- Ubuntu 24.04 + ROS 2 Jazzy
- TurtleBot3 (`/cmd_vel`을 `TwistStamped`로 받는 구성)
- `CompressedImage`를 발행하는 CSI 카메라 노드 (예: `ros2 run csi_cam cam1`)

### 의존성

`package.xml`에는 `rclpy`, `std_msgs`만 선언되어 있어 `rosdep`으로는 나머지가 설치되지 않습니다. 아래 패키지를 직접 설치합니다.

```bash
sudo apt install ros-jazzy-cv-bridge python3-opencv python3-numpy python3-tk
```

### 빌드

```bash
cd ~/turtlebot3_ws/src
git clone https://github.com/gmstghost/autorace.git

cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select autorace
source install/setup.bash
```

`color_picker`가 소스 폴더의 `color_params.py`를 직접 고치므로 `--symlink-install`로 빌드하는 것을 권장합니다. 그래야 다시 빌드하지 않아도 저장한 HSV 값이 다음 노드 실행부터 적용됩니다.

## 실행 방법

### 1. 노드 실행

카메라 노드를 먼저 띄운 뒤 터미널마다 미션 노드를 실행합니다. 노드는 **Unconfigured** 상태로 시작하므로 실행만으로는 아무 동작도 하지 않습니다.

```bash
ros2 run autorace traffic_light
ros2 run autorace line_tracing
ros2 run autorace intersection
```

파라미터는 실행 시 넘깁니다.

```bash
ros2 run autorace intersection --ros-args -p hold_sec:=20.0 -p confirm_frames:=3
ros2 run autorace traffic_light --ros-args -p is_calibration_mode:=true
```

### 2. Lifecycle 상태 전환

```bash
ros2 lifecycle nodes                              # lifecycle 노드 목록
ros2 lifecycle get /traffic_light                 # 현재 상태 확인
ros2 lifecycle set /traffic_light configure       # Unconfigured → Inactive
ros2 lifecycle set /traffic_light activate        # Inactive → Active
ros2 lifecycle set /traffic_light deactivate      # Active → Inactive
ros2 lifecycle set /traffic_light cleanup         # Inactive → Unconfigured
ros2 lifecycle set /traffic_light shutdown        # → Finalized
```

### 3. 미션 진행 예시

```bash
# 세 노드 모두 configure
for n in traffic_light line_tracing intersection; do
  ros2 lifecycle set /$n configure
done

# 신호등 미션 시작. line_tracing은 'play'를 받을 때까지 정지 상태로 대기
ros2 lifecycle set /traffic_light activate
ros2 lifecycle set /line_tracing activate

# 미션 완료 신호 확인
ros2 topic echo /mission_state
```

1. 초록불이 확정되면 `line_tracing`이 주행을 시작하고 `/mission_state`에 `traffic_light`가 들어옵니다.
2. 신호등 노드를 끄고 갈림길 노드를 켭니다.
   ```bash
   ros2 lifecycle set /traffic_light deactivate
   ros2 lifecycle set /intersection activate
   ```
3. 표지판 방향이 확정되면 `line_tracing`이 해당 갈림길 차선을 따라가고, `hold_sec` 후 일반 주행으로 돌아오며 `/mission_state`에 `intersection`이 들어옵니다.
4. `ros2 lifecycle set /intersection deactivate`로 갈림길 노드를 끕니다.

> 미션 노드는 Active 상태에서 OpenCV 창(`cv2.imshow`)을 띄우므로 디스플레이가 있는 환경(데스크톱 또는 X11 포워딩)에서 실행해야 합니다. 창에서 `q`를 누르면 노드가 종료됩니다.

## 보정·디버그 도구

### `color_picker` — HSV 범위 보정

```bash
ros2 run autorace color_picker
```

1. 설정 창에서 보정할 색(RED, YELLOW, GREEN, WHITE, BLUE)을 고릅니다.
2. `blended` 창의 카메라 영상에서 해당 색 부분을 왼쪽 클릭하면, 클릭한 픽셀이 들어가도록 HSV 최소·최대값이 넓어지고 마스크 영역이 영상 위에 겹쳐 표시됩니다.
3. **Save**를 누르면 `color_params.py`를 덮어씁니다. **Reset**은 현재 색의 범위를 비웁니다.

| 색 | 쓰이는 곳 |
|---|---|
| WHITE, YELLOW | 차선 (`line_tracing`) |
| RED, GREEN | 신호등 (`traffic_light`) |
| BLUE | 방향 표지판 (`intersection`) |

> 저장 경로가 `color_picker.py`의 `PARAM_FILE`에 `/home/jibak/turtlebot3_ws/src/autorace/autorace/color_params.py`로 고정되어 있습니다. 다른 환경에서는 이 경로를 먼저 수정하세요.
> `color_params.py`는 노드가 시작될 때 import되므로, 저장한 값은 미션 노드를 다시 실행해야 반영됩니다.

### `intersection_debug` — 표지판 판독 확인

카메라만 구독하고 아무것도 발행하지 않으므로 주행에 영향을 주지 않습니다. `setup.py`의 entry point에 등록되어 있지 않아 파이썬으로 직접 실행합니다.

```bash
python3 ~/turtlebot3_ws/src/autorace/autorace/intersection_debug.py \
  --ros-args -p confirm_frames:=5 -p min_sign_area:=400
```

- 파란 물체마다 통과(초록) 또는 거부 사유(빨강)를 표시합니다. 거부 사유는 `too small`, `not round`, `no hole`, `bad hole size`, `tail centered`입니다.
- 넓이, 원형도, 화살표 비율, 꼬리 오프셋, 표지판의 HSV 중앙값을 함께 보여줘 임계값 조정에 쓸 수 있습니다.
- 화면 상단에 연속 감지 횟수, FPS, 누적 통계(L / R / conflict / none)를 표시합니다.
- 키: `q` 종료, `r` 통계 초기화, `s` 현재 원본 프레임 저장

> Wayland 환경에서 OpenCV 또는 Tkinter 창이 뜨지 않으면 `GDK_BACKEND=x11`을 앞에 붙여 실행하세요.