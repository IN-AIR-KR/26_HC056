# A.R.M.S.

![main](images/main.png)

<p align="center"><em>Anti-drone Reusable Modular System</em></p>

현대 방공망을 위협하는 소형 무인기와 FPV 드론에 대응하기 위해, 본 프로젝트는 기존의 고가 지대공 미사일을 대체할 수 있는 초저가형 비전 기반 자율 추적 및 재사용 가능한 모듈형 대드론 방어 시스템을 개발을 목적으로 한다.

이 저장소의 기준 브랜치는 `main` 이다. 소프트웨어는 ROS 2 Humble 위에서 동작하고, 기본 유도는 **PID 추적** (`control.guidance_mode: 0`) 이다.

## 구성

| 구분 | 내용 |
| --- | --- |
| 지상 | Jetson Orin Nano, FPV USB 캡처, ELRS TX, ESP32-S3 조종기, 오퍼레이터 UI |
| 기체 | 커스텀 요격 드론, Pixhawk 계열 FC, ELRS RX |
| 온보드 제어 | 지상 Jetson 이 영상·검출·유도를 계산하고 CRSF 로 FC 에 RC 를 보낸다 |
| 시뮬 | PX4 SITL + Gazebo Harmonic |

```
ARMS/
├── README.md
├── images/
├── HW/                  # 기체·발사기·전장
└── SW/
    ├── README.md
    ├── docs/            # DESIGN, SETUP, TODO, HOW_TO_GIT
    ├── esp32/           # ESP32-S3 조종기 펌웨어
    └── arms_ws/src/
        ├── arms_bringup
        ├── arms_video
        ├── arms_detection
        ├── arms_command
        ├── arms_control
        ├── arms_sim
        ├── arms_ui
        └── arms_msgs
```

## 소프트웨어 한 줄 흐름

```
카메라 → /arms/image_raw → 검출 → /arms/detections
조종기 → /arms/command
                ↓
        arms_control_node  (상태머신 + PID + CRSF)
                ↓
     SITL: /tmp/crsf_tx → sitl_bridge → PX4
     실기체: /dev/ttyUSB0 @ 115200 → ELRS TX → FC
```

상태: `IDLE → SEARCH → LOCK → TRACK → FIRE → RTL`

- 기본 유도: 정규화 픽셀 오차 PID → 각속도 명령. PX4 자동 모드는 ACRO.
- 수동 모드: 스틱 패스스루. FC 는 Stabilized(자동수평, 고도유지 없음).
- 실기체 CRSF: USB-UART `/dev/ttyUSB0`, 115200 baud.
- 실기체 조종기: ESP32-S3 USB CDC (`/dev/ttyACM0` 또는 by-id).

자세한 노드·토픽·상태머신은 [SW/docs/DESIGN.md](SW/docs/DESIGN.md), 설치·실행은 [SW/docs/SETUP.md](SW/docs/SETUP.md) 를 본다.

## 빠른 시작

### SITL

```bash
cd SW
./setup_sim.sh
source arms_ws/install/setup.bash
ros2 launch arms_bringup arms_sitl.launch.py
```

SITL 검출 기본값은 호스트 in-process YOLO (`detection:=host`) 이다. 컨테이너로 돌리려면 `detection:=docker`.

### 실기체

```bash
source /opt/ros/humble/setup.bash
source SW/arms_ws/install/setup.bash
ros2 launch arms_bringup arms.launch.py
```

`arms.launch.py` 가 영상, ESP32 조종기, 제어, UI, detection 컨테이너를 같이 띄운다.

## 문서

| 문서 | 설명 |
| --- | --- |
| [SW/docs/DESIGN.md](SW/docs/DESIGN.md) | 소프트웨어 구조, 토픽, 상태머신, PID, CRSF |
| [SW/docs/SETUP.md](SW/docs/SETUP.md) | 실기체·SITL 설치와 실행 |
| [SW/README.md](SW/README.md) | SW 폴더 안내 |
| [SW/esp32/README.md](SW/esp32/README.md) | ESP32-S3 조종기 |
