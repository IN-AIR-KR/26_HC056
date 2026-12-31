# A.R.M.S. 소프트웨어 설계 문서

_Anti-drone Reusable Modular System — Software Architecture_

## 목차

1. [시스템 개요](#1-시스템-개요)
2. [ROS 패키지 구조](#2-ros-패키지-구조)
3. [노드 및 토픽 구조](#3-노드-및-토픽-구조)
4. [상태 머신](#4-상태-머신-arms_control-내부)
5. [영상 수신 (arms_video)](#5-영상-수신-arms_video)
6. [객체 인식 (arms_detection)](#6-객체-인식-arms_detection)
7. [비행 제어 및 통신 (arms_control)](#7-비행-제어-및-통신-arms_control)
8. [조종 입력 (arms_command)](#8-조종-입력-arms_command)
9. [오퍼레이터 UI (arms_ui)](#9-오퍼레이터-ui-arms_ui)
10. [런치 파일 구조](#10-런치-파일-구조)
11. [전체 데이터 흐름 요약](#11-전체-데이터-흐름-요약)

## 1. 시스템 개요

### 1.1 물리 구성

![architecture](architecture.png)

### 1.2 소프트웨어 레이어

```
+----------------------------------------------------------+
|                    Operator Interface                    |
|                    (Monitor Display)                     |
+----------------------------------------------------------+
|   Video Pipeline   |  Detection  |      Control         |
|  (V4L2 -> ROS)     |  (YOLO)     |  PID + State Machine |
|                    |             |  CRSF serial output  |
+----------------------------------------------------------+
|              ROS 2 Middleware (Humble)                   |
+----------------------------------------------------------+
|         Jetson Hardware (CUDA, V4L2, UART/ELRS)          |
+----------------------------------------------------------+
```

## 2. ROS 패키지 구조

```
arms_ws/
└── src/
    ├── arms_bringup/          # 최상위 런치 파일 및 설정
    ├── arms_video/            # 영상 소스 추상화 (v4l2_camera / gz_ros2_bridge)
    ├── arms_detection/        # 검출 노드 (HSV 후보 → ROI YOLO 검증 + KF 필터, Docker)
    ├── arms_command/          # 조종 입력 → /arms/command (SITL 가상 조종기 / 실기체 ESP32-S3 USB CDC)
    ├── arms_sim/              # SITL 전용: 표적 심판(referee) + 튜닝/심판 콘솔(panel)
    ├── arms_control/          # 상태 머신 + PID + CRSF 출력 (C++/Python hybrid)
    │     ├── src/             #   C++: arms_control_node, crsf_output
    │     └── arms_control/    #   Python: sitl_bridge_node (SITL 전용)
    ├── arms_ui/               # 오퍼레이터 디스플레이 (OpenCV 오버레이)
    └── arms_msgs/             # 커스텀 메시지 정의
```

## 3. 노드 및 토픽 구조

### 3.1 노드 그래프

```mermaid
graph TD
    GAZEBO["Gazebo Camera<br/>(SITL)"]
    V4L2["USB FPV capture<br/>(v4l by-id)"]

    subgraph arms_video ["arms_video"]
        VN_REAL["arms_video_node<br/>(v4l2_camera) 실기체"]
        VN_SITL["arms_video_node<br/>(gz_ros2_bridge) SITL"]
    end

    IMAGE(["/arms/image_raw"])

    subgraph arms_detection ["arms_detection"]
        DN_FUSION["arms_detection_node<br/>(HSV 후보 → ROI YOLO 검증<br/>+ KF 필터)"]
    end

    subgraph arms_command ["arms_command"]
        CMD_GUI["arms_command_node<br/>(가상 조종기, tkinter) SITL"]
        CMD_JOY["arms_command_hw_node<br/>(ESP32-S3 USB CDC) 실기체"]
    end

    subgraph arms_sim ["arms_sim (SITL 전용)"]
        PANEL["panel<br/>(튜닝/심판 콘솔)"]
        REFEREE["referee<br/>(표적 비행 + /arms/hit)"]
    end

    ESP32["ESP32-S3<br/>(짐벌 ADC + GPIO 스위치<br/>USB CDC → Jetson)"]
    JOY(["/arms/command"])

    DETECTIONS(["/arms/detections"])
    MISSION_STATE(["/arms/mission_state"])
    CRSF_SERIAL(["CRSF serial<br/>/tmp/crsf_tx (SITL)<br/>/dev/ttyUSB0 @ 115200 (실기체)"])

    subgraph arms_control ["arms_control"]
        CN["arms_control_node (C++)<br/>State Machine + PID + CRSF output"]
        BRIDGE["sitl_bridge_node (Python)<br/>CRSF→MAVLink bridge  SITL only"]
    end

    subgraph arms_ui ["arms_ui"]
        UN["arms_ui_node"]
    end

    FC_SITL["PX4 SITL<br/>(ACRO/Stabilized, CH6)"]
    FC_HW["Flight Controller<br/>(ELRS RX → ACRO/Stabilized)"]
    ELRS_TX["ELRS TX module<br/>(USB-UART 115200)"]

    V4L2 -->|V4L2 capture| VN_REAL
    GAZEBO -->|gz topic| VN_SITL
    ESP32 -->|USB CDC| CMD_JOY
    CMD_JOY --> JOY
    CMD_GUI --> JOY
    VN_REAL --> IMAGE
    VN_SITL --> IMAGE
    IMAGE --> DN_FUSION
    IMAGE --> UN
    DN_FUSION --> DETECTIONS
    DETECTIONS --> CN
    DETECTIONS --> UN
    JOY --> CN
    CN --> MISSION_STATE
    CN --> CRSF_SERIAL
    MISSION_STATE --> UN
    MISSION_STATE --> PANEL
    PANEL -.->|ros2 param set| CN
    PANEL -.->|ros2 param set| REFEREE
    CRSF_SERIAL -->|SITL: socat PTY| BRIDGE
    BRIDGE -->|RC_CHANNELS_OVERRIDE UDP| FC_SITL
    CRSF_SERIAL -->|실기체: UART| ELRS_TX
    ELRS_TX -->|RF| FC_HW
```

| 노드                   | subscribe                                                                                    | publish                                                                                   |
| ---------------------- | -------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------- |
| `arms_video_node`      | —                                                                                            | `/arms/image_raw`                                                                         |
| `arms_detection_node`  | `/arms/image_raw` 또는 `/arms/image_raw/compressed`                                          | `/arms/detections`<br/>`/arms/detections_raw`<br/>(구독 있을 때만) `/arms/debug_image`·`/arms/hsv_debug_image`·`/arms/detector_status` |
| `arms_command_node`    | —                                                                                            | `/arms/command` (가상 조종기, SITL)                                                       |
| `arms_command_hw_node` | —                                                                                            | `/arms/command` (실기체 ESP32-S3 USB CDC)                                                 |
| `panel` (`arms_sim`)   | `/arms/mission_state`                                                                        | — (`ros2 param set` 으로 튜닝/심판 제어)                                                  |
| `referee` (`arms_sim`) | `/arms/reset`                                                                                | `/arms/hit` (Gazebo 접촉). 표적 비행은 gz set_pose                                         |
| `arms_control_node`    | `/arms/detections`<br/>`/arms/command`<br/>`/arms/hit`<br/>`/arms/reset`                     | `/arms/mission_state`<br/>`/arms/control_debug`<br/>`/arms/debug_looming`<br/>`/arms/crsf_rx`<br/>`/arms/crsf_tx`<br/>CRSF serial |
| `sitl_bridge_node`     | CRSF serial (`/tmp/crsf_rx`)                                                                 | MAVLink RC_CHANNELS_OVERRIDE → PX4                                                        |
| `arms_ui_node`         | `/arms/image_raw`<br/>`/arms/detections`<br/>`/arms/mission_state`<br/>`/arms/control_debug`<br/>`/arms/command`<br/>`/arms/crsf_rx` | `/arms/ui_image` |

### 3.2 노드별 역할

| 노드                   | 패키지           | 역할                                                                                                                                                                            | 실행 환경                     |
| ---------------------- | ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------- |
| `arms_video_node`      | `arms_video`     | 영상 소스 추상화. 실기체는 v4l2_camera, SITL은 gz_ros2_bridge로 `/arms/image_raw` 발행                                                                                          | 호스트                        |
| `arms_detection_node`  | `arms_detection` | HSV로 붉은 후보를 제안하고 ROI YOLO로 검증(+전체화면 fallback), KF로 평활한 단일 표적을 `/arms/detections`로 발행. **YOLO가 최종 판정자**(HSV 단독 발행 금지 → YOLO 없으면 검출 없음). 실기체는 GPU Docker, SITL 기본은 호스트 in-process | 실기체 Docker / SITL host |
| `arms_command_node`    | `arms_command`   | **SITL 가상 조종기.** 드래그 스틱·KILL/ARM/MODE/LAUNCH 버튼으로 `/arms/command`(Joy) 발행. 실기체 물리 조종기의 SITL 쌍둥이 (발행자는 이 노드 하나뿐 → 레이스 방지)             | 호스트 (SITL)                 |
| `arms_command_hw_node` | `arms_command`   | ESP32-S3 가 짐벌 ADC 4축 + GPIO 스위치를 읽어 USB CDC 로 Jetson 에 전달 → `sensor_msgs/Joy` `/arms/command` 발행. 300 ms 무패킷이면 kill failsafe | 호스트 (실기체)               |
| `panel`                | `arms_sim`       | **SITL 전용 튜닝/심판 콘솔.** PID·τ·PN 등 arms_control 파라미터 + 표적 고도/속도 등 referee 파라미터를 `ros2 param set` 으로 실시간 제어. 미션 상태 표시. 노드별로 묶은 그룹 UI | 호스트 (SITL)                 |
| `referee`              | `arms_sim`       | **SITL 전용 표적.** 표적을 gz set_pose 로 비행시키고, Gazebo 접촉 시 `/arms/hit` 을 발행한다. `hit_rtl_via_referee=true` 이면 control 이 RTL 로 간다 | 호스트 (SITL)                 |
| `arms_control_node`    | `arms_control`   | 상태 머신 + PID 제어. `/arms/command`에서 조종 입력을 받아 auto/manual 모드 전환. CRSF 프레임을 시리얼로 직접 출력                                                              | 호스트                        |
| `sitl_bridge_node`     | `arms_control`   | **SITL 전용.** 가상 시리얼(`/tmp/crsf_rx`)에서 CRSF 수신 → MAVLink `RC_CHANNELS_OVERRIDE` 50Hz → PX4. CH5=arm(레벨), CH6=flight mode(ACRO/Stabilized)                             | 호스트 (SITL)                 |
| `arms_ui_node`         | `arms_ui`        | 카메라 영상에 바운딩박스·상태·오차값 오버레이해서 OpenCV 윈도우로 표시                                                                                                          | 호스트                        |

## 4. 상태 머신 (arms_control 내부)

### 4.1 상태별 동작 정의

| 상태       | 드론 동작                       | CRSF 출력                                                      | 서보 잠금장치              | UI 표시                   |
| ---------- | ------------------------------- | -------------------------------------------------------------- | -------------------------- | ------------------------- |
| **IDLE**   | 정지 대기                       | CH3=min, CH1/2=center, CH5=disarm                              | **OPEN**(진입 시)          | 회색 테두리               |
| **SEARCH** | 타겟 탐색 중                    | CH3=min, **CH5=arm** (현재 `auto_arm_states` 포함)             | **LOCK**(IDLE→SEARCH 엣지) | 노란색, "Searching..."    |
| **LOCK**   | 타겟 포착 확인 중 (잠금 타이머) | CH3=min, **CH5=arm**                                           | LOCK 유지                  | 주황색 박스, "Locking..." |
| **TRACK**  | 위치 보정 추적                  | **CH5=arm** + PID → CH1/2 + track_throttle → CH3               | **OPEN**(LOCK→TRACK 엣지)  | 빨간 박스, "LOCKED"       |
| **FIRE**   | 추적 유지 + 페이로드 신호       | CH5=arm, PID 유지 (전용 fire 채널 없음; mission_state로 신호)  | OPEN 유지                  | 빨간 박스, "FIRED!"       |
| **RTL**    | 조종사 인계 후 착륙             | CH5=arm, CH6=Stabilized, 스틱 패스스루 (전용 land 채널 없음)   | OPEN 유지                  | "Returning..."            |

> **자동 모드 arm(CH5)은 상태머신 상태로 결정**(스위치와 분리). 현재 yaml 기본은
> `control.auto_arm_states = [SEARCH, LOCK, TRACK, FIRE, RTL]` 이다. SEARCH/LOCK 에서
> throttle 은 0 이고, TRACK 부터 PID·추력이 나간다. 수동 모드 CH5 는 arm 스위치.

> **서보 잠금장치(발사 클램프)**: 발사 전 기체를 발사기에 고정하고 발사 순간에만 놓아준다.
> 방아쇠(launch 버튼)가 아니라 **상태 전이 엣지**로 제어한다(SEARCH 중 방아쇠를 눌러도 안 풀림).
> · IDLE 진입 → OPEN(무조건 열림, 기체 장착/탈거) · IDLE→SEARCH(auto) → LOCK · LOCK→TRACK(발사) → OPEN.
> 자세한 하드웨어/구현은 [7.8](#78-발사-잠금장치-서보-servo-lock) 참고.

### 4.2 상태 전이 다이어그램

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCH
    SEARCH --> IDLE
    SEARCH --> LOCK
    LOCK --> SEARCH
    LOCK --> TRACK
    TRACK --> SEARCH
    TRACK --> FIRE
    FIRE --> RTL
    RTL --> IDLE
```

### 4.3 상태 전이 조건

```mermaid
stateDiagram-v2
    [*] --> IDLE

    IDLE --> SEARCH : auto 모드 + effective_arm(ARM 스위치 상승, 재토글 래치 해제)

    SEARCH --> LOCK : 연속 감지 >= lock_duration_sec<br/>(confidence > threshold, 현재 1.0 s)
    LOCK --> SEARCH : 타겟 소실 detection_timeout_sec

    LOCK --> TRACK : joy buttons[3] launch<br/>(SITL 은 sitl_auto_launch 타이머)
    TRACK --> SEARCH : 타겟 소실

    TRACK --> FIRE : looming_fire_enabled 이고<br/>비전 looming τ < tau_fire_sec + 정렬
    TRACK --> RTL : SITL hit_rtl_via_referee 이고 /arms/hit
    FIRE --> RTL : 페이로드 트리거 즉시 (mission_state 신호)

    RTL --> IDLE : ARM 스위치 OFF
```

### 4.4 전이 조건 파라미터

```yaml
# arms_control/config/control_params.yaml
mission:
  detection_confidence_threshold: 0.32   # 실기체 hw_overrides 는 0.25
  detection_timeout_sec: 1.0
  lock_duration_sec: 1.0
  tau_fire_sec: 0.3 # 비전 looming: 충돌까지 시간(τ) 임계 [s] → FIRE
  fire_align_tol: 0.2 # FIRE 정렬 허용오차
  loom_s_min: 0.1 # FIRE 최소 bbox 크기(정규화)
  loom_size_alpha: 0.3
  loom_rate_alpha: 0.3
  sitl_auto_launch: true # SITL 만. 실기체는 hw_overrides.yaml 이 false 로 덮어씀
  auto_launch_delay_sec: 0.5
  hit_rtl_via_referee: true      # SITL. 실기체는 false
  looming_fire_enabled: false    # 현재 SITL·실기체 모두 false
```

> 현재 기본값에서 TRACK 은 추격만 한다. SITL 은 `/arms/hit` 수신 시 RTL 로 가고,
> 실기체는 `looming_fire_enabled` 가 꺼져 있어 FIRE 로 들어가지 않는다.

> 제어 게인(유도/PID/acro)은 [7.5](#75-유도제어-track--fire-상태에서-활성) 및
> `control_params.yaml` 참고.

## 5. 영상 수신 (arms_video)

### 5.1 구성

arms_video_node는 영상 소스에 따라 두 가지 모드로 동작한다.
어느 모드든 `/arms/image_raw`를 동일하게 발행하므로 downstream 노드(detection, UI)는 소스를 알 필요가 없다.

**실기체 모드**

- FPV 수신기 → USB Video Capture 장치 (`/dev/v4l/by-id/usb-MACROSIL_AV_TO_USB2.0-video-index0`)
- `v4l2_camera`(C++) 노드로 프레임 수신 → `/arms/image_raw` 발행
- 아날로그→USB 캡처 동글(MS210x/EasierCAP)은 프레임 간격을 stepwise 로
  보고해 `usb_cam` 이 포맷 열거에 실패한다. 그래서 `v4l2_camera` 를 사용.
  (파이썬+OpenCV 캡처도 가능하나 대형 프레임에서 rclpy 오버헤드로 지연이 커
  C++ 드라이버를 쓴다.)
- 아날로그 신호 락에 ~5초 걸릴 수 있어 기동 직후 몇 초는 검은 화면(정상).

**SITL 모드**

- Gazebo가 발행하는 카메라 토픽을 구독
- `/arms/image_raw`로 relay 발행 (포맷 변환만 수행)

### 5.2 런치 파라미터

```yaml
# arms_video/config/video_params.yaml  (v4l2_camera 파라미터)
/**:
  ros__parameters:
    video_device: "/dev/v4l/by-id/usb-MACROSIL_AV_TO_USB2.0-video-index0"
    pixel_format: "YUYV" # 캡처 동글은 YUYV만 출력
    image_size: [720, 480] # NTSC=720x480 / PAL=720x576
    output_encoding: "rgb8" # YUYV → rgb8 변환 발행
    camera_info_url: "package://arms_video/config/camera_info.yaml"
```

`/arms/image_raw` 로의 remapping 은 `launch/video.launch.py` 에서 수행한다.
캘리브레이션은 `config/camera_info.yaml`(기본 미보정 플레이스홀더)에서 로드하며,
실측 보정 시 이 파일을 교체한다.

## 6. 객체 인식 (arms_detection)

### 6.1 Docker 통합 구조

```
/arms/image_raw (sensor_msgs/Image)
        |
        | DDS (network_mode: host)  — ARMS_INPUT_COMPRESSED=1 이면 압축(JPEG) 입력
        v
    arms_detection_node.py (Docker 내부, GPU)
        |
    HSV 후보 제안 → ROI YOLO 검증 (+ 전체화면 YOLO fallback)
        |
    KF 평활 + 이상치 게이트 (단일 표적)
        |
    BoundingBox (normalized coords)
        |
        v
/arms/detections (arms_msgs/DetectionArray)
  [+ 구독자 있을 때만: /arms/debug_image,
     /arms/hsv_debug_image, /arms/detector_status]
```

> **파라미터 소스**: `config/detection.yaml`(기본=실외)을 docker compose 가 `--params-file`
> 로 로드한다. 실내 등은 `detection.indoor.yaml` override 를 `ARMS_DET_CONFIG` 로 위에 얹는다
> (SETUP.md A-5). yaml 값은 노드 `declare_parameter` 기본값과 동기 유지 — config 없이 띄워도
> 동일 동작. 런타임 변경은 `ros2 param set /arms_detection_node ...`. YOLO 모델 경로·conf·iou·
> imgsz·입력형식은 컨테이너·엔진에 종속이라 환경변수(`ARMS_MODEL` 등, docker-compose)로 관리한다.

### 6.2 검출: HSV 후보 → ROI YOLO 검증

딥러닝 검출(YOLO)과 색 기반 후보(HSV)를 역할 분담한다. **YOLO가 최종 판정자**이고,
HSV는 YOLO가 볼 곳을 좁혀주는 **후보 제안**만 한다(단독 발행 금지 — 안전 설계).

1. **HSV 후보 제안**: 각 픽셀의 붉은 정도를 hard threshold 가 아닌 연속 확률 $P_{\text{red}}\in[0,1]$
   로 평가한다 — 색상·채도·명도 가중을 곱한다:

$$
P_{\text{red}} = S_{\text{hue}}\cdot S_{\text{sat}}\cdot S_{\text{val}}, \qquad
S_{\text{hue}} = \exp\!\left(-\frac{1}{2}\left(\frac{d_H}{\sigma_H}\right)^{2}\right),\quad
d_H = \min(H,\; 180-H)
$$

   핵심은 색상항 $S_{\text{hue}}$ — 빨강이 HSV 색상환의 $0/180$ 경계에 걸쳐 있으므로 경계까지의
   거리 $d_H$ 에 대한 **원형 Gaussian** 으로 평가해 경계 문제를 없앤다($\sigma_H$ = 허용 폭).
   채도항 $S_{\text{sat}}$·명도항 $S_{\text{val}}$ 는 시그모이드 가중으로, 채도가 높을수록 올리고
   너무 어둡거나 과포화된(조명) 픽셀은 낮춘다. 이 확률맵을 임계화·모폴로지 후 윤곽선을 뽑아,
   면적 하한·원형도·질감(Laplacian 분산)으로 걸러 점수 상위 `hsv.max_candidates`개를 낸다.
   면적 **상한은 없다** — 표적에 접근할수록 화면에서 커지는 게 정상(요격 성공 조건)이라 잘라내면 안 됨.
2. **ROI YOLO 검증**: HSV 후보 crop 들을 YOLO로 확인해 **승인된 것만 채택**. HSV가 못 잡거나
   ROI가 다 거부하면 `yolo.full_fallback_interval`(기본 1=매프레임)마다 전체화면 YOLO로 보완.
3. **YOLO 승인 박스만 발행**. HSV confidence 는 후보 품질일 뿐 발행·순위에는 쓰지 않는다.

| 검출기 | 방식 | 역할 | on/off |
| --- | --- | --- | --- |
| **YOLO** | in-process ultralytics 추론 | **최종 판정** | 모델 로드되면 항상 on (없으면 검출 없음) |
| **HSV** | 붉은색 확률 + 형상·질감 | 후보 제안 (단독 LOCK 금지) | `use_hsv` (off=순수 전체화면 YOLO) |

> **YOLO 로드·워밍업**: 시작 시 워밍업 `predict()` 1회로 엔진 로드·CUDA 컨텍스트·오토튜닝을
> 끝낸다 — (1) 첫 프레임 지연 스파이크 제거, (2) OOM/버전불일치면 여기서 바로 판정. 정적 엔진은
> 로드 때 메모리를 다 잡으므로 여기서 통과하면 운영 중 자기 추론으로 OOM 나지 않는다. 런타임
> predict 예외는 그 프레임만 miss 처리(노드는 유지 — 재시작→'device busy' 폭주 방지).
>
> **효율 주의**: Jetson 정적 엔진은 batch=1 이라 HSV 후보를 **순차 추론**한다(후보 N개 = N회).
> crop 도 풀프레임과 같은 imgsz 로 resize 되어 배치·저해상도 이득이 없으므로 후보가 많으면
> 비싸다 → `hsv.max_candidates` 로 조절(단일 표적이면 1로 충분).

### 6.3 표적 필터 (KF 평활 + 이상치 게이트)

매 프레임 전체 검출 결과를 **칼만 필터(등속도 모델, 정규화 좌표)로 평활**하고, 확정된 표적에서
크게 튄 검출(오인식)을 걸러 **단일 표적**을 낸다(`_TargetFilter`). control 엔 투명 — 더 연속적인
`/arms/detections` 를 낼 뿐이다.

> CSRT/KCF **트래커는 쓰지 않는다.** 트래커가 표적에서 드리프트해 락이 풀리는 문제가 있어,
> 매 프레임 재검출 + KF 평활·이상치 게이트 방식으로 바꿨다.

**상태 NEW → TRACKED ⇄ LOST → REMOVED**

```mermaid
stateDiagram-v2
    [*] --> NEW
    NEW --> TRACKED : 같은 위치 연속검출 confirm_frames 회<br/>(중심이동 confirm_dist 이내)
    TRACKED --> TRACKED : 검출이 예측 근처(jump_gate 이내) → KF 평활 발행
    TRACKED --> LOST : 미검출 또는 예측서 jump_gate 밖(이상치)
    LOST --> TRACKED : 검출 복귀(예측 근처)
    LOST --> LOST : KF 예측으로 외삽(coast) 발행
    LOST --> REMOVED : 연속 miss max_age 회
    REMOVED --> NEW : 다음 검출로 새 표적 시작
```

| 상태 | 발행 | 설명 |
| --- | --- | --- |
| **NEW** | 실검출 박스 | 확정 전. 직전과 중심이 가까운 검출이 연속돼야 확정(스푸리어스 배제) |
| **TRACKED** | KF 평활 박스 | 검출이 KF 예측 근처면 채택·평활. 예측서 크게 튀면 기각(이상치 게이트) |
| **LOST** | KF 예측 박스 | 순간 놓침. 예측으로 외삽(coast). 검출 복귀하면 TRACKED |
| **REMOVED** | 없음(None) | `max_age` 넘게 놓침 → 표적 제거. 다음 검출은 NEW → control 이 마지막값 홀드 |

> 좌표는 전 과정 **정규화(0~1)** 로 처리한다(해상도 독립). 중심 평활·예측(1스텝 외삽)은
> `_CenterKalman` 이 담당한다.

**파라미터** (`filter.*`)

| 파라미터 | 기본 | 전이 |
| --- | --- | --- |
| `filter.confirm_frames` / `confirm_dist` | 3 / 0.035 | NEW→TRACKED 확정 연속수 / 중심이동 허용(정규화) |
| `filter.jump_gate` | 0.4 | TRACKED 유지 게이트: 예측 대비 급변 차단(0=off) |
| `filter.max_age` | 8 | LOST→REMOVED: 연속 miss 이만큼이면 제거 |

### 6.4 Docker Compose

```bash
# Jetson
docker compose -f docker-compose.jetson.yml up --build

# 노트북 (x86)
docker compose -f docker-compose.laptop.yml up --build
```

### 6.5 Dockerfile 구성

- base image
  - Jetson : `ultralytics/ultralytics:latest-jetson-jetpack6`
  - Laptop : `ultralytics/ultralytics:latest`
- 구성
  - ROS2 Humble (rclpy, sensor_msgs, rosidl)
  - arms_msgs (소스 COPY 후 colcon build)
  - arms_detection_node.py

### 6.6 YOLO 모델 학습 및 변환

- 데이터셋: [Roboflow — Balloon Project](https://universe.roboflow.com/balloon-kutdi/balloon-project-az6w8)에서 다운로드. 풍선을 단일 클래스로 학습
- 모델: YOLOv11 small
- 모델 포맷

| 플랫폼       | 포맷      | 비고                                       |
| ------------ | --------- | ------------------------------------------ |
| 노트북 (x86) | `.pt`     | PyTorch, ultralytics가 직접 로드           |
| Jetson (ARM) | `.engine` | TensorRT 변환 후 사용 (`trtexec`, JetPack) |

## 7. 비행 제어 및 통신 (arms_control)

### 7.1 아키텍처 개요

`arms_control`이 제어와 통신 출력을 모두 담당한다.
FC와의 인터페이스는 **CRSF 시리얼 프로토콜** 하나로 통일된다.

```
실기체:
  arms_control_node → CRSF serial (UART) → ELRS TX → [RF] → ELRS RX → FC

SITL:
  arms_control_node → CRSF serial (/tmp/crsf_tx)
                              ↓ socat PTY pair
  sitl_bridge_node  ← CRSF serial (/tmp/crsf_rx)
                              ↓
                       RC_CHANNELS_OVERRIDE (MAVLink UDP) → PX4
```

### 7.2 CRSF 채널 매핑

| CH  | 기능        | 값                                                        | PX4 RC_MAP (실기체) |
| --- | ----------- | --------------------------------------------------------- | ------------------- |
| 1   | roll        | -1..1 → 172..1811                                         | RC_MAP_ROLL=1       |
| 2   | pitch       | -1..1 → 172..1811                                         | RC_MAP_PITCH=2      |
| 3   | throttle    | 0..1 → 172..1811                                          | RC_MAP_THROTTLE=3   |
| 4   | yaw         | -1..1 → 172..1811 (auto: 992)                             | RC_MAP_YAW=4        |
| 5   | arm switch  | disarm=172, arm=1811 (auto=상태머신, manual=arm 스위치)   | RC_MAP_ARM_SW=5     |
| 6   | flight mode | ACRO=172(auto), Stabilized=1811(manual/RTL)               | RC_MAP_FLTMODE=6    |
| 7   | kill switch | 정상=172, kill=1811 (상태 머신 무관, FC가 직접 모터 차단) | RC_MAP_KILL_SW=7    |
| 8   | (미사용)    | 172 고정                                                  | —                   |

> - **CH6 flight mode**는 오퍼레이터 모드 스위치(joy buttons[2])와 1:1이다.
>   auto(영상유도)=PX4 **ACRO**(172, 각속도/자동수평 없음), manual(손제어)=PX4 **Stabilized**(1811, 자동수평·고도유지 없음).
>   실기체는 `RC_MAP_FLTMODE=6` + `COM_FLTMODE*` 슬롯에서 **CH6 low 슬롯=ACRO, high 슬롯=Stabilized**
>   로 설정. SITL 은 sitl_bridge 가 CH6 low 를 **ACRO**, high 를 **Stabilized** 로 매핑한다
>   (예전의 `autonomous_acro` / `control.acro_mode` 짝은 유효값이 하나뿐이라 둘 다 삭제됨).
> - **CH5 arm**은 모드에 따라 소스가 다르다. **auto**: 스위치와 분리 — 상태머신 상태 기반
>   (`control.auto_arm_states`, 기본 발사 TRACK 부터). **manual**: arm 스위치(buttons[1]) +
>   재토글 안전장치(모드 전환/부팅 직후 재토글 전까지 disarm). 자세히는 [7.3](#73-auto--manual-모드).
>   자동 모드의 buttons[1] 은 arm 이 아니라 미션 상태(IDLE↔SEARCH)만 제어한다.
> - **launch 버튼(buttons[3])** 과 **land/fire** 는 CRSF 채널로 내보내지 않는다.
>   launch는 상태 머신 LOCK→TRACK 전이 트리거로만 쓰이고, CH8은 비워 둔다.

CRSF 프레임 포맷: `[0xC8][24][0x16][22 bytes: 16ch × 11bit][CRC8-DVB-S2]`  
전송 속도: 코드 기본값 400000 baud. **현재 실기체 오버레이는 `/dev/ttyUSB0` @ 115200** (`hw_overrides.yaml`). SITL 은 `/tmp/crsf_tx`.

### 7.3 auto / manual 모드

모드 스위치(`joy buttons[2]`, **레벨 스위치**)로 arms_control_node 내부에서 전환한다.
오퍼레이터 관점의 두 모드이며, 모드 스위치가 CH1-4 소스와 CH6 flight mode를 함께 결정한다.

- **auto (영상유도)**: 젯슨이 FPV 영상으로 **각속도** 명령 생성. PX4는 **ACRO** 모드(자동수평 없음).
  상태 스위치(buttons[1])는 **미션 상태(IDLE↔SEARCH)만** 제어하고, **arm(CH5)은 스위치와 분리**되어
  상태머신 상태로 컨트롤 노드가 결정한다.
- **manual (손제어)**: 사람이 스틱으로 직접 조종. PX4는 **Stabilized** 모드(자동수평, 고도유지 없음, throttle 직결).
  arm은 arm 스위치(buttons[1])를 따름(재토글 안전장치 적용).

| 모드   | PX4 flight mode | CH1-4 소스                                                                 | CH5 arm                                | buttons[1] 역할 |
| ------ | --------------- | -------------------------------------------------------------------------- | -------------------------------------- | --------------- |
| auto   | **ACRO**        | 유도(기본 추적/PN) → **각속도**(roll/pitch), throttle=추격상승, yaw rate 0 | **상태머신 상태 기반** (스위치와 분리) | IDLE↔SEARCH     |
| manual | Stabilized      | Mode2 스틱 패스스루 (아래 축 재배치)                                       | arm 스위치 (재토글 안전장치)           | ARM/DISARM      |

> **자동 모드 = 스위치와 arm 분리**: 자동 모드에서 상태 스위치(buttons[1])는 미션 상태
> (IDLE↔SEARCH)만 제어하고 FC arm(CH5)은 건드리지 않는다. arm 은 상태머신 상태로 컨트롤 노드가
> 결정한다 — 현재 yaml 은 `control.auto_arm_states = [SEARCH, LOCK, TRACK, FIRE, RTL]`.
>
> **재토글 안전장치 (자동·수동 공통)**: 모드 전환/부팅 직후 상태 스위치가 올라가 있어도 즉시
> 적용되지 않게 하는 래치(`effective_arm = joy_arm_ && !require_arm_reset_`). `require_arm_reset_`
> 는 **모드 전환·부팅 시** 걸리고, 스위치를 **DISARM(아래)로 내리면 해제**된다.
> · **자동**: idle/search 진입에 적용 — manual→auto 로 왔을 때 스위치가 SEARCH(위)여도 **기본 IDLE**,
> 내렸다 다시 올려야 SEARCH 진입. (자동 모드 안에서 한 번 재토글한 뒤엔 자유롭게 idle↔search 토글)
> · **수동**: CH5 arm 에 적용 — auto→manual 로 왔을 때 스위치가 위여도 **기본 DISARM**, 재토글해야 arm.
> 두 경우 매커니즘이 동일하다(모드 전환 시 상태 스위치는 반드시 기본 위치에서 다시 올려야 작동).
>
> **수동 모드 = 상태머신 IDLE 고정**: manual 에서는 미션 상태가 의미 없으므로 상태머신을 IDLE 로
> 둔다(서보 열림). 영상/방아쇠로 미션이 멋대로 진행되는 것도 막는다.

manual 모드 축→채널 매핑 (Mode2 조종기 → AETR 채널 순서):

| CH           | joy axis | Mode2 스틱 |
| ------------ | -------- | ---------- |
| CH1 roll     | axes[2]  | R-stick X  |
| CH2 pitch    | axes[3]  | R-stick Y  |
| CH3 throttle | axes[1]  | L-stick Y  |
| CH4 yaw      | axes[0]  | L-stick X  |

> GUI 좌측 스틱의 세로(throttle, axes[1])는 실제 조종기처럼 **기본 바닥(-1.0,
> CRSF 172 ≈ 988µs), 놓아도 그 자리 유지**한다(가로 yaw만 중앙 복귀). 나머지
> 축(roll/pitch/yaw)은 스프링 복귀형(중앙=992 ≈ 1500µs). QGC RC 캘리브레이션은
> 각 스틱을 최소↔최대로 끝까지 훑으면 CH별 172~1811(≈988~2012µs)이 잡힌다.

### 7.4 좌표계 및 오차 정의

```
  Image Frame (sky-facing camera, drone body frame)

        ^ pitch+ (drone forward)
        |
        |
  ------+------> roll+ (drone right)
        |
  (0,0) = image center

  error_x = (bbox_cx - img_cx) / img_w    [-0.5, +0.5]
  error_y = (bbox_cy - img_cy) / img_h    [-0.5, +0.5]
```

### 7.5 유도·제어 (TRACK / FIRE 상태에서 활성)

파이프라인 (매 control_rate_hz 틱):

1. **LOS = 픽셀 오차** (`filt_err_x/y`, LPF) → 중앙 데드존.
   (예전의 자세보정 LOS는 **제거** — acro 전환으로 attitude 의존 삭제.)
2. **alpha-beta 필터** (`pn_alpha`/`pn_beta`) 로 매끈한 LOS + **시선각속도(LOS rate)** 추정.
3. **유도** (`control.guidance_mode`) — 출력은 **각속도[deg/s]** 다:
   - **0 = 기본 추적 (기본값)**: `roll_pid`/`pitch_pid` PID(kp·ki·kd)로 LOS 오차
     - 시간기반 리드(`lead_gain`) → 각속도 명령.
   - **1 = 비례항법(PN)**: `각속도 = pn_nav_gain × 시선각속도 + pn_center_gain × LOS`.
     시선각속도를 0으로 만들어 미래 충돌점을 앞질러 겨냥(빠른 표적에 유리). PID 미사용.

   출력은 `±max_cmd_rate_dps`(227.5 deg/s) 로 제한한다.

4. **스로틀(추격 궤적)**: 표적이 화면 중앙에 가까울수록(`center_q↑`) `hover_throttle`→`track_throttle`
   로 상승 → 표적을 향해 대각선 돌진.
5. **CRSF 출력**: 각속도 명령 / `max_rate_dps`(400) → CH1/CH2.
   CH3=스로틀, CH4=중앙(yaw rate 0). PX4 ACRO 가 그 각속도로 직접 회전한다.
6. **수동 모드**: PX4 **Stabilized**, 스틱 패스스루 (FC 자동수평, 고도유지 없음).

### 7.6 sitl_bridge_node 동작 (SITL 전용)

```
CRSF serial (/tmp/crsf_rx)
  └─ decode frame → channels[0..15]
        │
        ├─ CH5 레벨 (arm 스위치) → 실제 armed 상태와 다르면 재전송
        │       MAV_CMD_COMPONENT_ARM_DISARM (arm/disarm)
        ├─ CH6 에지 → MAV_CMD_DO_SET_MODE
        │       low(<1500)=ACRO(auto, 고정), high(≥1500)=Stabilized(manual)
        └─ CH1-4, CH7 → RC_CHANNELS_OVERRIDE (50Hz, UDP → PX4)
```

> 실기체는 PX4가 CRSF를 직접 읽으므로 이 브리지가 없다. flight mode는
> PX4 `RC_MAP_FLTMODE=6` + `COM_FLTMODE*` 슬롯으로 CH6를 매핑해 처리한다.

### 7.7 arms_control_node 내부 구조

```
arms_control_node
  |
  +-- [Subscribers]
  |     /arms/detections   (DetectionArray → 검출 + 비전 looming τ)
  |     /arms/command      (Joy → 조종 입력 + 버튼)
  |     /arms/hit          (SITL 심판 접촉. hit_rtl_via_referee 이면 RTL)
  |     /arms/reset        (SITL 실험 리셋 → IDLE)
  |
  +-- [Publishers]
  |     /arms/mission_state   (MissionState, 50Hz)
  |     /arms/control_debug   (Vector3 — UI 화살표용. x,y = 각속도[deg/s], z = throttle)
  |     /arms/debug_looming   (Vector3 — x=τ, y=bbox크기, z=팽창률; τ 튜닝용, 구독 중에만 발행)
  |     /arms/crsf_rx         (CrsfTelemetry — FC 텔레메트리)
  |     /arms/crsf_tx         (Int16MultiArray — 송신 채널, 구독 중에만 발행)
  |
  +-- [Serial Output]
  |     CRSF frames → crsf.port (50Hz)
  |
  +-- [State Machine]
  |     evaluate detections → update state
  |     auto arm: effective_arm(ARM 스위치+재토글 래치) → IDLE → SEARCH
  |     launch button (joy buttons[3]) → LOCK→TRACK
  |     비전 looming: looming_fire_enabled 일 때만 τ + 정렬 → FIRE
  |       (현재 yaml 은 false. SITL 은 /arms/hit + hit_rtl_via_referee 로 RTL)
  |
  +-- [유도·제어]  (TRACK / FIRE 상태에서 활성)
  |     LOS(픽셀오차) → alpha-beta 필터 → 유도(기본 추적=PID / PN)
  |       → 각속도[deg/s] → clamp(max_cmd_rate_dps) → ÷max_rate_dps → CH1/CH2
  |       (각도 단계 없음. ACRO 고정, 자세 피드백 없음)
  |     스로틀: hover→track (center_q 기반 추격 상승) → CH3
  |
  +-- [ServoLock]  (발사 잠금장치, sysfs 하드웨어 PWM)
        상태 전이 엣지 → lock() / open()
```

### 7.8 발사 잠금장치 서보 (Servo Lock)

발사 전 기체를 발사기에 고정(LOCK)하고 발사 순간에만 놓아주는(OPEN) 클램프 서보다.
별도 노드/토픽 없이 **`arms_control_node`(C++) 내부에 통합**되어 있다 — 개폐 판정이 상태머신
상태·모드 스위치에 달려 있어 제어 노드가 소유하는 것이 자연스럽기 때문이다. 구동은 `ServoLock`
클래스(`include/arms_control/servo_lock.hpp`, `src/servo_lock.cpp`)가 담당한다.

**제어 규칙 (상태 전이 엣지로만 판정)**

| 트리거 (전이)                  | 동작                                       |
| ------------------------------ | ------------------------------------------ |
| IDLE 진입 (어느 상태에서든)    | OPEN — IDLE 은 무조건 열림(기체 장착/탈거) |
| IDLE → SEARCH (auto, 상승엣지) | LOCK — 발사기에 고정                       |
| LOCK → TRACK (발사)            | OPEN — 기체를 놓아줌                       |

- 방아쇠(launch 버튼)가 아니라 **LOCK→TRACK 전이**가 OPEN 트리거다(SEARCH 에서 방아쇠를 눌러도
  안 풀림). SEARCH/LOCK/TRACK 은 auto 모드에서만 발생하므로 전이만으로 판정 가능.
- LOCK→SEARCH(표적 소실)·TRACK→SEARCH 등은 서보를 건드리지 않는다. 시작 상태 IDLE → 기본 OPEN.
- 판정은 `control_loop` 말미에서 in-tick 전이(arm/disarm) 반영 후 최신 `sm_->state()` 로 한다.

**하드웨어 (Jetson Orin Nano)**

- 물리 **핀 15 = GPIO12 / GP88_PWM1 → `3280000.pwm` → `/sys/class/pwm/pwmchip0` 채널 0**
  (Jetson.GPIO `gpio_pin_data.py` 기준, 본 기기 sysfs 실측 확인).
- 원본 파이썬 드라이버(`arms_command/servo/servo_motor.py`, Jetson.GPIO)와 **동일한 신호**를 C++ 에서
  sysfs 로 직접 쓴다: 50Hz(period 20ms), 90°=1.5ms(LOCK 기본), 180°=2.5ms(OPEN 기본).
- 시퀀스: `export` → `duty_cycle=0` → `period` → `duty_cycle` → `enable=1`. duty 는 값이 바뀔 때만 기록.
- 노드 종료 시 unexport/disable 하지 않는다 → 마지막 잠금 위치 유지(종료·크래시에 클램프가 풀리지 않게).
- **전제**: jetson-io 로 핀15 PWM1 pinmux 설정 + `/sys/class/pwm` 쓰기 권한(`99-gpio.rules` udev).
  (README_SERVO_TEST.md 의 파이썬 경로와 동일 요건.) 미충족/비-Jetson/SITL 에서는 경고 1회 후 no-op.

**파라미터** (`arms_control_node`, `control_params.yaml` / 실기체 `hw_overrides.yaml` 오버레이)

```yaml
servo:
  enabled: false # 기본 off(SITL). 현재 hw_overrides.yaml 도 false
  chip_path: "/sys/class/pwm/pwmchip0"
  channel: 0
  period_ns: 20000000 # 50Hz
  lock_duty_ns: 1500000 # 90°  = LOCK (기본)
  open_duty_ns: 2500000 # 180° = OPEN
```

> 조립 방향(어느 각도가 잠금인지)이 반대면 `lock_duty_ns`/`open_duty_ns` 값을 스왑한다.

## 8. 조종 입력 (arms_command)

오퍼레이터의 스틱·버튼 입력을 `sensor_msgs/Joy` `/arms/command` 로 발행한다.
arms_control 이 이걸 구독해 auto/manual 모드·arm·미션을 제어한다.

### 8.1 구성 (실기체 / SITL)

| 노드                                 | 환경   | 입력원                                             |
| ------------------------------------ | ------ | -------------------------------------------------- |
| `arms_command_hw_node` (C++)         | 실기체 | ESP32-S3 USB CDC (짐벌 ADC 4축 + GPIO 스위치) |
| `arms_command_node` (Python tkinter) | SITL   | 화면 가상 조종기 (드래그 스틱 + 버튼)              |

> **발행자는 한 노드뿐.** 둘 다 `/arms/command` 를 발행하므로 동시에 띄우면 레이스가 난다.
> 튜닝/심판 콘솔(arms_sim/panel)은 파라미터만 만지고 `/arms/command` 는 건드리지 않는다.

### 8.2 /arms/command (Joy) 인터페이스

```
axes[0] = yaw       (L-stick X)   스프링 중앙 복귀
axes[1] = throttle  (L-stick Y)   놓아도 그 자리 유지 (SITL 기본 중앙=Stabilized 호버)
axes[2] = roll      (R-stick X)   스프링 중앙 복귀
axes[3] = pitch     (R-stick Y)   스프링 중앙 복귀

buttons[0] = KILL   buttons[1] = ARM
buttons[2] = MODE   buttons[3] = LAUNCH
```

> Mode2 조종기 배치. auto 모드에선 유도가 축을 대체하므로 스틱은 manual 전용이다.
> 화면 버튼 배치 순서(MODE/KILL/ARM)와 인덱스 순서(0=KILL,1=ARM,2=MODE)는 다르다.

### 8.3 버튼별 역할

| 버튼       | 인덱스     | 종류       | auto 모드                                                 | manual 모드                       |
| ---------- | ---------- | ---------- | --------------------------------------------------------- | --------------------------------- |
| **MODE**   | buttons[2] | 레벨(토글) | 모드 자체 (auto) → CH6=ACRO                               | 모드 자체 (manual) → CH6=Stabilized |
| **ARM**    | buttons[1] | 레벨(토글) | **미션 상태만** (IDLE↔SEARCH). CH5 arm 은 상태머신이 결정 | **CH5 arm 스위치**                |
| **KILL**   | buttons[0] | 레벨(토글) | CH7 kill (FC 직접 모터 차단)                              | 동일                              |
| **LAUNCH** | buttons[3] | 순간       | LOCK→TRACK 전이 트리거 (CRSF 채널로 안 나감)              | (무의미)                          |

- **MODE**: 0=auto(영상유도, PX4 ACRO) / 1=manual(손제어, PX4 Stabilized). CH6 flight mode 와 1:1.
- **LAUNCH**: 순간 눌림(약 300ms 만 1). LOCK 상태에서 눌러야 TRACK(발사)으로 넘어간다.
- **KILL**: 상태·모드 무관 즉시 모터 차단(비상). **공중에서도 듣는다** — 실수로 누르지 말 것.

### 8.4 안전장치

기본 상태는 **모드=자동 · ARM=DISARM · KILL=off** 다. 전원/모드 전환 직후 의도치 않은
무장·급발진을 막기 위해 아래 안전장치가 있다.

**① 재토글 상승엣지 (모드 전환·부팅 직후)**
모드를 전환하거나 부팅한 직후에는 ARM 스위치가 **이미 위(ARM)에 있어도 무시**된다.
반드시 한 번 **DISARM(아래)로 내렸다가 다시 올려야**(상승엣지) 적용된다.
`require_arm_reset_` 래치로 구현 — 모드 전환/부팅 시 걸리고, 스위치를 내리면 풀린다.

- **auto**: manual→auto 로 오면 스위치가 위여도 **기본 IDLE**, 재토글해야 SEARCH 진입.
- **manual**: auto→manual 로 오면 스위치가 위여도 **기본 DISARM**, 재토글해야 arm.

**② 수동 arm pre-arm idle (급상승/오발 방지)**
manual 모드에서 ARM 하는 순간 **스틱이 idle** 이어야만 실제로 무장된다:
`throttle ≤ prearm_throttle_max(-0.85, 최저)` **그리고** `roll/pitch/yaw 중앙(±prearm_stick_tol)`.
안 지키면 arm 이 막히고 UI 에 `ARM DENIED - STICKS NOT IDLE` 배너가 뜬다(조용히 실패 X).

- idle 확인은 **arm 직전 1회뿐** — 한 번 무장된 뒤엔 스틱을 자유롭게 움직여도 된다.
- SITL 가상 조종기는 throttle 스틱 기본이 **중앙**(호버)이라, ARM 전에 throttle 을 한 번
  맨 아래로 내려야 통과한다. auto arm 은 상태머신이 결정하므로 무관하다.

**③ KILL 스위치** — buttons[0]. 상태·모드 무관, FC 가 직접 모터를 끊는다(공중 포함).

> 제어 노드 측 처리(래치 `effective_arm`, auto/manual arm 소스 분기)는 [7.3](#73-auto--manual-모드) 참고.

### 8.5 SITL 가상 조종기 (arms_command_node)

tkinter 창 하나 = 스틱 2개(L: yaw/throttle, R: roll/pitch) + MODE/KILL/ARM 버튼 + LAUNCH.
throttle 스틱은 실제 조종기처럼 **놓아도 그 자리 유지**(가로 yaw 만 중앙 복귀)라, 자동→수동
인계 시 스틱을 안 건드리면 그 자리에 뜬 채로 있다. 튜닝·표적 제어는 여기 없다(arms_sim/panel).

## 9. 오퍼레이터 UI (arms_ui)

### 9.1 상태 전환 효과음

오퍼레이터에게 모드·상태 변화를 소리로 알린다. `ffplay`(비동기, UI 렌더링 non-blocking)로
`arms_ui/sounds/*.mp3` 를 재생하며, 파일 경로는 ROS 파라미터로 교체 가능하다.

| 이벤트            | 소스 (콜백)                                | 파일 / 파라미터                  |
| ----------------- | ------------------------------------------ | -------------------------------- |
| 모드 → 수동       | `/arms/command` buttons[2] (`_cb_command`) | `manual.mp3` / `ui.sound_manual` |
| 모드 → 자동       | `/arms/command` buttons[2] (`_cb_command`) | `auto.mp3` / `ui.sound_auto`     |
| 수동: arm         | `MissionState.armed` 엣지 (`_cb_state`)    | `arm.mp3` / `ui.sound_arm`       |
| 수동: disarm      | `MissionState.armed` 엣지 (`_cb_state`)    | `disarm.mp3` / `ui.sound_disarm` |
| 자동: IDLE→SEARCH | `MissionState.state` 엣지 (`_cb_state`)    | `search.mp3` / `ui.sound_search` |
| 자동: SEARCH→IDLE | `MissionState.state` 엣지 (`_cb_state`)    | `idle.mp3` / `ui.sound_idle`     |

> - 수동 arm/disarm 은 `MissionState.armed`(= `effective_arm`, 재토글 래치 반영)를 따르므로
>   래치로 막힌 동안엔 소리가 나지 않는다. 자동 idle/search 는 `MissionState.state` 를 따른다.
>   (이를 위해 `MissionState` 에 `armed`, `manual_mode` 필드를 추가했다.)
> - 모드가 막 바뀐 틱에서는 arm/state 값이 동시에 튀므로 `_cb_state` 가 상태 효과음을 억제한다
>   (모드 전환음과 중복 방지).

## 10. 런치 파일 구조

### 9.1 SITL 런치

```
# arms_bringup/launch/arms_sitl.launch.py  (메인 SITL 런치)

include:
  - arms_sim/launch/px4_sitl.launch.py   PX4 SITL + Gazebo (px4:=false 로 생략 가능)
      기동 전 px4/gz 잔여 프로세스 kill + 월드/모델 링크 갱신 → PX4 바이너리 -d 실행
      → 15s 후 mavlink_shell.py 로 param set → OnShutdown 시 px4/gz sim 정리
processes:
  - socat PTY,link=/tmp/crsf_tx PTY,link=/tmp/crsf_rx   (CRSF 가상 시리얼)

nodes:
  - arms_detection_node     (arms_detection) detection:= host(기본, ARMS_MODEL in-process) | docker
  - arms_control_node       (arms_control)   상태머신 + PID + CRSF → /tmp/crsf_tx
  - sitl_bridge_node        (arms_control)   /tmp/crsf_rx → MAVLink UDP → PX4
  - arms_ui_node            (arms_ui)
  - arms_command_node       (arms_command)   tkinter GUI → /arms/command 발행
  - panel                   (arms_sim)       튜닝/심판 콘솔
  - referee                 (arms_sim)       표적 비행 + /arms/hit

detection:=docker 일 때만 컨테이너를 띄운다. 호스트 노드와 동시에 띄우면 안 된다.

# arms_control/launch/control_sitl.launch.py  (단독 실행용)
  arms_control_node + sitl_bridge_node
```

### 9.2 실기체 런치

```
# arms_bringup/launch/arms.launch.py

include / nodes:
  - arms_video_node         (arms_video)     v4l2 → /arms/image_raw
  - arms_command_hw_node    (arms_command)   ESP32-S3 USB CDC → /arms/command
  - arms_control_node       (arms_control)   상태머신 + PID + CRSF → /dev/ttyUSB0 @ 115200
      파라미터: control_params.yaml → hw_overrides.yaml → crsf_port 인자
  - arms_ui_node            (arms_ui)
  - ui_image_republish      (image_transport) /arms/ui_image → compressed
  - flight_recorder         (arms_ui)        auto_save:=true 일 때만

검출:
  docker compose -f docker-compose.jetson.yml up -d
  (런치가 start_detection:=true 이면 자동 기동. 기본 모델 /models/balloon_nano_v8.engine)

# arms_control/launch/control.launch.py  (단독 실행용)
  arms_control_node only (control_params.yaml + hw_overrides.yaml 오버레이)
```

## 11. 전체 데이터 흐름 요약

```
FPV Receiver (USB)          Gazebo Camera (SITL)
      |                             |
      | V4L2                        | gz topic
      v                             v
arms_video_node  ──────────────────────────────────────
      |
      | /arms/image_raw  [sensor_msgs/Image]
      +──────────────────────────────> arms_ui_node (display)
      |
      v
arms_detection_node  (SITL 기본=호스트 YOLO, 실기체=Docker.
                      HSV 후보 → ROI YOLO 검증 + KF 필터)
      |
      | /arms/detections  [arms_msgs/DetectionArray]
      +──────────────────────────────> arms_ui_node (overlay boxes)
      |
      v
arms_control_node  (state machine + PID, 기본 guidance_mode=0)
      |
      | /arms/mission_state  [arms_msgs/MissionState, 50Hz]
      +──────────────────────────────> arms_ui_node (state display)
      |
      | CRSF serial (50Hz)
      |   CH1: roll   CH2: pitch      CH3: throttle   CH4: yaw
      |   CH5: arm    CH6: flightmode CH7: kill        CH8: (미사용)
      |
      +─── SITL ──────────────────────────────────────────────
      |    /tmp/crsf_tx → [socat] → /tmp/crsf_rx
      |         sitl_bridge_node
      |           ├─ CH5 레벨 → ARM/DISARM (MAVLink)
      |           ├─ CH6 에지 → SET_MODE ACRO(low)/Stabilized(high)
      |           └─ CH1-4,7 → RC_CHANNELS_OVERRIDE (50Hz UDP)
      |                              → PX4 (ACRO/Stabilized)
      |
      +─── 실기체 ─────────────────────────────────────────────
           /dev/ttyUSB0 (USB-UART 115200)
                → ELRS TX module → [RF]
                       → ELRS RX → FC (CH6로 ACRO/Stabilized 전환)
                                     └─ ESC → Motors
```

---

_Document version: 0.12 — 2027-01-01_
