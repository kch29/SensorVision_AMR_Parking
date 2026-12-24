# vision · 센서로 보고 판단하는 프로그램

라이다와 하중 센서로 앞차를 찾고, 차 밑으로 들어가고, 인양이 안전한지 판단하고, 주차장에서 로봇 위치를 찾아 주차면 앞까지 간다. 시뮬레이터의 정답 좌표는 쓰지 않는다.

키 조작과 화면 표시의 뜻은 [사용 설명서](../docs/manual.md#센서), 만든 이유와 시험 결과는 [비전 개발 정리](../docs/vision-progress.md)에 있다.

## 실행

이 폴더의 프로그램은 하나씩 켜지 않는다. `start.sh`가 `sensors.launch.py`를 통해 필요한 것을 함께 켠다. 컨테이너 안의 프로젝트 폴더에서 실행한다.

| 명령 | 켜지는 기능 |
|---|---|
| `bash start.sh drive sensors` | 앞차 찾기, 차 밑 진입, 인양 확인 |
| `bash start.sh drive locate` | 위 기능 + 저장한 지도에서 로봇 위치 찾기, 주차면까지 이동 |
| `bash start.sh drive mapping` | 위의 `sensors` 기능 + 지도 새로 그리기 |

## 흐름

앞차를 찾아 들어 올리기까지:

```mermaid
flowchart LR
  L[앞뒤 라이다] --> D[tire_detector.py]
  D -->|앞차 위치| C[align_controller.py]
  D -->|앞차 위치| M[lift_monitor.py]
  W[하중·높이 센서] --> M
  C -->|제안 속도| K[scripts/drive.py]
  M -->|제안 높이, 주행 허용| K
  K --> R[로봇]
```

지도에서 위치를 찾아 주차면까지 가기 (`locate`):

```mermaid
flowchart LR
  L[앞뒤 라이다] --> S[scan_merger.py]
  S -->|360° 스캔| O[scan_odometry.py]
  S -->|360° 스캔| B[bay_filter.py]
  B -->|주차된 차를 뺀 스캔| A[AMCL]
  O -->|움직인 거리| A
  P[maps/ 지도] --> A
  A -->|로봇 위치| T[route_controller.py]
  S -->|장애물| T
  G[RViz에서 고른 주차면] --> T
  T -->|제안 속도| K[scripts/drive.py]
```

**이 폴더의 프로그램은 제안만 하고 로봇을 직접 움직이지 않는다.** 로봇에 명령을 보내고 안전을 확인하는 곳은 `scripts/drive.py` 하나다.

## 파일

**ROS** 표시가 있는 파일은 토픽을 주고받는 프로그램이고, **계산** 표시가 있는 파일은 ROS 없이 동작해 Gazebo를 켜지 않고도 시험할 수 있다.

### 공통

| 파일 | 하는 일 |
|---|---|
| [sensors.py](sensors.py) | 센서의 위치와 성능. Gazebo 모델과 ROS 좌표가 모두 이 값을 쓴다 |
| [sensors.launch.py](sensors.launch.py) | 모드에 맞는 프로그램을 함께 켠다 |
| [bridge.yaml](bridge.yaml) | Gazebo와 ROS 2 사이에 주고받는 토픽 목록 |
| [sensors.rviz](sensors.rviz), [mapping.rviz](mapping.rviz) | RViz 화면. 뒤의 것은 `locate`와 `mapping`에서 쓴다 |

### 앞차 찾기와 차 밑 진입 (A 키)

| 파일 | 종류 | 하는 일 |
|---|---|---|
| [tire_detector.py](tire_detector.py) | ROS | 라이다 점을 모아 앞차의 위치를 발행하고 RViz에 그린다 |
| [tire_fit.py](tire_fit.py) | 계산 | 타이어 점에서 차의 중심, 각도, 크기를 구한다 |
| [car_tracker.py](car_tracker.py) | 계산 | 타이어가 2개만 보이는 구간에서도 같은 차를 따라간다 |
| [align_controller.py](align_controller.py) | ROS | A를 누르는 동안 진입 속도를 제안한다 |
| [align_logic.py](align_logic.py) | 계산 | 정렬, 확인, 진입, 후진 중 무엇을 할지 정한다 |

### 인양 확인 (I, K 키)

| 파일 | 종류 | 하는 일 |
|---|---|---|
| [lift_monitor.py](lift_monitor.py) | ROS | 라이다와 하중 센서 값을 모아 리프트 높이와 주행 허용 여부를 제안한다 |
| [lift_logic.py](lift_logic.py) | 계산 | 들어도 되는지, 운반 중 미끄러졌는지 판단한다 |

### 지도 그리기 (`mapping`)

| 파일 | 종류 | 하는 일 |
|---|---|---|
| [scan_merger.py](scan_merger.py) | ROS | 앞뒤 라이다를 360° 스캔 하나로 합친다. `locate`에서도 쓴다 |
| [slam.yaml](slam.yaml) | 설정 | 달리는 동안 지도를 그리는 `slam_toolbox` 설정 |
| [map_recorder.py](map_recorder.py) | ROS | 주행 중 스캔과 위치를 `results/map_drive.npz`에 모은다 |
| [map_refiner.py](map_refiner.py) | 계산 | 모은 스캔을 한꺼번에 다시 맞춰 지도를 곧게 편다 |
| [save_map.py](save_map.py) | 명령 | 주차된 차를 지우고 지도를 저장한다. 기본 저장 위치는 `maps/car_park`라 기존 지도를 덮어쓴다 |

### 위치 찾기 (`locate`)

| 파일 | 종류 | 하는 일 |
|---|---|---|
| [scan_odometry.py](scan_odometry.py) | ROS | 스캔을 비교해 로봇이 실제로 움직인 거리를 잰다. 바퀴가 헛돌아도 속지 않는다 |
| [bay_filter.py](bay_filter.py) | ROS | 주차면 안의 점을 뺀다. 타이어를 기둥으로 착각하지 않게 한다 |
| [locate.yaml](locate.yaml) | 설정 | 스캔과 지도를 비교하는 AMCL 설정과 시작 위치 |

### 주차면까지 이동 (G 키, `locate`)

| 파일 | 종류 | 하는 일 |
|---|---|---|
| [route_controller.py](route_controller.py) | ROS | 클릭한 주차면을 받아 갈 길을 그리고 속도를 제안한다. M 작업에서는 단계에 따라 옮길 차나 빈 주차면으로 간다. 순서는 `scripts/job_logic.py`가 정한다. 리프트가 올라가 있으면 차를 실은 것으로 본다 |
| [route_logic.py](route_logic.py) | 계산 | 통로를 따라 길을 정하고, 달리기, 돌기, 장애물 앞 정지, 위치를 놓쳤는지 판단한다. 차를 실으면 빈 주차면인지 보고 안으로 들어간다 |

## 주요 토픽

| 토픽 | 보내는 곳 | 내용 |
|---|---|---|
| `/front_lidar/scan`, `/rear_lidar/scan` | 센서 | 앞뒤 라이다 |
| `/odom` | 센서 | 바퀴로 잰 움직임 |
| `/lift/load`, `/lift/joints` | 센서 | 패드에 실린 하중, 리프트 높이 |
| `/target_car/pose`, `/target_car/status`, `/target_car/state` | tire_detector | 로봇 기준 위치, 사람이 읽는 상태, 다른 프로그램용 값 |
| `/align/active` | drive.py | A 키를 누르고 있는지 |
| `/align/cmd_vel`, `/align/state` | align_controller | 제안 속도, 진행 단계 |
| `/lift/request` | drive.py | I, K 키로 요청한 상태 |
| `/lift/state` | lift_monitor | 단계, 제안 높이, 주행 허용 여부 |
| `/scan` | scan_merger | 합친 360° 스캔 |
| `/scan_fixed` | bay_filter | `/scan`에서 주차된 차를 뺀 것 |
| `/clicked_point` | RViz | 지도에서 클릭한 곳 |
| `/route/active` | drive.py | G나 M으로 출발해 스스로 가는 중인지 |
| `/route/job` | drive.py | M으로 시작한 작업의 단계. 없으면 빈 글자 |
| `/route/cmd_vel`, `/route/state` | route_controller | 제안 속도, 진행 상태와 남은 거리 |

## 값을 바꿀 때

| 바꿀 것 | 파일 | 바꾼 뒤 돌릴 시험 |
|---|---|---|
| 센서 위치와 성능 | `sensors.py` | `tests/verify_sensors.py`와 아래 전부 |
| 차 크기 범위, 인식 거리 | `tire_fit.py` | `tests/tire_cases.py`, `tests/verify_tire_detector.py` |
| 진입 속도와 허용 오차 | `align_logic.py` | `tests/align_cases.py`, `tests/verify_align.py` |
| 무게와 미끄러짐 기준 | `lift_logic.py` | `tests/lift_cases.py`, `tests/verify_align.py lift refuse slip` |
| 지도 그리기 | `slam.yaml`, `map_refiner.py` | `tests/map_cases.py`, `tests/verify_map.py` |
| 위치 찾기 | `locate.yaml`, `scan_odometry.py`, `bay_filter.py` | `tests/map_cases.py`, `tests/verify_locate.py` |
| 이동 속도, 통로 위치, 장애물 거리 | `route_logic.py` | `tests/route_cases.py`, `tests/verify_route.py` |

`*_cases.py`는 Gazebo 없이 도는 계산 시험이고, `verify_*.py`는 화면 없는 Gazebo에서 정답과 비교한다. 컨테이너에서 `source /opt/ros/jazzy/setup.bash` 후 `python3 tests/파일이름`으로 실행한다.

## 고칠 때 주의할 점

- **로봇에 직접 속도를 보내지 않는다.** 안전 확인을 건너뛰게 된다. `drive.py`에 제안하는 방식을 유지한다.
- **`locate`에서는 두 가지 움직임 값이 있다.** 지도 위치는 `scan_odometry.py`가 보내는 `/tf`를, A·I 키 기능은 바퀴 기준인 `/odom`과 `/wheel_tf`를 쓴다. 한 기능에서 둘을 섞으면 바퀴가 미끄러질 때 위치가 어긋난다.
- **주차면 밖의 차와 사람은 걸러내지 못한다.** `bay_filter.py`는 `data/bays.csv`의 주차면 위치만 안다.
- **카메라는 달려 있지만 아직 계산에 쓰지 않는다.**
