# ROS 개발 문서

이 프로젝트에서 ROS 2 Jazzy를 어디에 어떻게 썼고, 어떤 순서로 만들었는지 정리한다. 알고리즘의 원리는 [총정리](README.md), 파일별 설명은 [vision/README](../vision/README.md)에 있다.

## ROS 2가 맡은 일

| 맡은 일 | ROS 2 기능 |
|---|---|
| 센서값을 여러 프로그램에 나눠 주기 | 토픽 |
| 센서, 로봇, 지도의 좌표 연결 | TF2 |
| 지도 그리기, 위치 찾기 | `slam_toolbox`, `nav2_amcl`, `nav2_map_server` |
| 여러 프로그램을 한 번에 켜기 | launch |
| 보여주고 클릭 받기 | RViz |
| Gazebo와 연결 | `ros_gz_bridge` |

**로봇에 보내는 최종 명령은 ROS를 거치지 않는다.** `scripts/drive.py`가 Gazebo에 직접 보낸다. ROS 쪽이 죽어도 정지와 하차(K)가 동작하게 하려는 것이다.

## 전체 연결

`locate` 모드에서 주요 토픽의 흐름이다. 사각형이 프로그램이다.

```mermaid
flowchart TB
  subgraph Gazebo
    GS[센서와 로봇]
    DR["scripts/drive.py (Gazebo 통신)"]
  end
  BR[ros_gz_bridge]
  GS --> BR
  BR -->|/front_lidar/scan, /rear_lidar/scan| TD[tire_detector] -->|/target_car/state| AC[align_controller]
  TD -->|/target_car/state| LM[lift_monitor]
  BR -->|/lift/load, /lift/joints| LM
  BR -->|/front_lidar/scan, /rear_lidar/scan| SM[scan_merger]
  SM -->|/scan| SO[scan_odometry]
  SM -->|/scan| BF[bay_filter] -->|/scan_fixed| AM[amcl]
  SO -->|/tf| AM
  MS[map_server] -->|/map| AM
  AM -->|/tf| RC[route_controller]
  SM -->|/scan| RC
  RV[RViz] -->|/clicked_point| RC
  AC -->|/align/cmd_vel| BR
  LM -->|/lift/state| BR
  RC -->|/route/cmd_vel| BR
  BR <--> DR
  DR -->|속도, 리프트| GS
```

## 설계에서 정한 것

### 패키지로 만들지 않고 스크립트로 실행

`colcon build`가 없다. `sensors.launch.py`가 `ExecuteProcess`로 `vision/*.py`를 바로 실행한다. 파일을 고치고 다시 켜면 바로 반영되고, 원래 저장소의 구조를 그대로 쓸 수 있다. 대신 `ros2 run`으로는 실행할 수 없고, 다른 ROS 작업 공간에서 가져다 쓰려면 패키지로 묶어야 한다.

### 새 메시지 타입을 만들지 않음

상태처럼 정해진 타입이 없는 값은 `std_msgs/String`에 JSON이나 짧은 글로 담았다. 빌드가 필요 없고 `ros2 topic echo`로 바로 읽힌다. 단점은 틀린 이름을 써도 미리 걸러지지 않는 것이다.

### 계산과 노드를 분리

`route_logic.py`(계산)와 `route_controller.py`(ROS)처럼 짝을 이룬다. 계산 쪽은 시각과 값을 받아 결과를 돌려주기만 한다. 그래서 `tests/*_cases.py`가 ROS와 Gazebo 없이 많은 상황을 시험한다.

### 시뮬레이션 시간

모든 노드가 `use_sim_time`을 켜고 `/clock`을 따른다. 시뮬레이션이 느려져도 "0.6초 동안 못 봄" 같은 판단이 달라지지 않는다. 스캔을 쌓아두는 `tire_detector`와 `scan_merger`는 시간이 거꾸로 가면(시뮬레이션을 다시 시작한 경우) 쌓아둔 값을 지운다.

## 좌표계 (TF)

어떤 모드인지에 따라 같은 연결을 보내는 프로그램이 다르다. **한 연결은 한 프로그램만 보내야 한다.** 둘이 보내면 위치가 두 값 사이를 오간다.

| 연결 | `sensors` | `mapping` | `locate` |
|---|---|---|---|
| `map → odom` | 없음 | `slam_toolbox` | `amcl` |
| `odom → base_link` | 바퀴 (Gazebo) | 바퀴 (Gazebo) | `scan_odometry` |
| `base_link → 라이다, 카메라` | 고정값 | 고정값 | 고정값 |

`locate`에서는 바퀴 쪽 TF를 `/wheel_tf`로 돌린다. 진입과 인양은 이 토픽과 `/odom`으로 바퀴 기준의 계산을 계속한다. 센서 위치는 `vision/sensors.py` 한 곳에 적혀 있고, Gazebo 모델과 TF가 함께 그 값을 쓴다.

## Gazebo와 연결하기

`vision/bridge.yaml`에 주고받는 토픽을 모두 적었다. 한 줄이 토픽 하나이고, 방향도 한쪽으로 정한다.

- `/amr/cmd_vel`과 `/amr/lift`는 **일부러 넣지 않았다.** ROS 프로그램이 안전 확인을 건너뛰고 로봇을 움직이지 못하게 한다.
- 카메라는 `lazy: true`다. 보는 프로그램이 있을 때만 그림을 만들어 계산을 아낀다.
- `/clock`은 `start.sh`가 따로 연결한다.

## 토픽 설정 (QoS)

| 토픽 | 설정 | 이유 |
|---|---|---|
| 라이다 | 센서용 Best Effort | 늦은 값을 다시 받는 것보다 새 값이 낫다 |
| 카메라 | Reliable | 이미지는 여러 조각으로 나뉘어, 하나만 잃어도 전체를 못 쓴다 |
| `/map`, `/route/bays` | Transient Local | 한 번만 보내도 나중에 켠 프로그램이 받는다 |
| 명령과 상태 | Reliable, 짧은 대기열 | 밀린 옛 값을 쓰지 않는다 |

## 가져다 쓴 ROS 패키지

| 패키지 (시험한 버전) | 쓰임 | 설정 |
|---|---|---|
| `ros_gz_bridge` 1.0.25 | Gazebo와 토픽 연결 | `vision/bridge.yaml` |
| `slam_toolbox` 2.8.5 | 지도를 그리는 동안의 위치와 미리보기 | `vision/slam.yaml` |
| `nav2_amcl` 1.3.14 | 지도에서 위치 찾기 | `vision/locate.yaml` |
| `nav2_map_server` 1.3.14 | 저장한 지도 보내기 | `maps/car_park_amcl.yaml` |
| `nav2_lifecycle_manager` 1.3.14 | 위 두 개를 차례로 켜기 | 자동 시작 |
| `tf2_ros`, `rviz2` | 좌표 연결, 화면 | `vision/*.rviz` |

Nav2 중에서 위치 찾기만 쓰고, **경로 계획과 제어는 쓰지 않는다.** 정해진 통로만 다니면 되고, Nav2의 도킹 기능은 `cmd_vel`을 직접 보내 `drive.py`의 안전 확인과 맞지 않았다.

`amcl`과 `map_server`는 **수명 주기 노드**다. 켜기만 해서는 동작하지 않고, 설정 → 활성화 단계를 거쳐야 한다. 관리자가 이 일을 맡는다.

## 개발 과정

날짜는 커밋 기준이다.

| 날짜 | 한 일 | ROS에서 배운 점 |
|---|---|---|
| 12-22 | 원래 저장소. ROS는 `/clock`과 월드 제어 서비스만 연결 | |
| 12-22 | 센서와 브리지, TF, launch, RViz. 앞차 찾기 → 진입 → 인양 순서로 노드 추가 | 노드는 제안만, 명령은 `drive.py` 하나로 |
| 12-23 | `slam_toolbox`로 지도. 정확도가 부족해 기록과 다시 맞추기를 추가 | 패키지 설정만으로 부족하면 결과를 받아 후처리한다 |
| 12-23 | AMCL로 위치 찾기. 헛바퀴에서 실패해 `scan_odometry` 추가 | `odom → base_link`를 보내는 곳을 하나로 정리 |
| 12-23 | 만차에서 실패해 `bay_filter` 추가 | AMCL을 고치지 않고 **입력 스캔을 고쳤다** |
| 12-23 | G 키. RViz의 클릭을 받아 이동 | `Publish Point`만으로 화면 입력을 만든다 |
| 12-23 | 차를 싣고 주차 | 리프트 높이로 실었는지 판단해 같은 노드를 다시 쓴다 |
| 12-24 | M 키. 여섯 단계를 이어서 | 상태에 단계 이름을 붙여 늦게 온 신호를 거른다 |

매번 순서는 같았다. **① 계산을 ROS 없이 만들고 → ② 빠른 시험 → ③ 노드로 감싸기 → ④ 창 없는 Gazebo에서 정답과 비교 → ⑤ 사람이 직접 조종해 확인.**

## 겪은 문제

| 증상 | 원인 | 해결 |
|---|---|---|
| 시험 두 개를 함께 돌리자 인양이 실패 | `ROS_DOMAIN_ID`가 같아 서로의 토픽을 들음 | 시험마다 번호를 나눔 |
| 이미지가 가끔 통째로 빠짐 | Best Effort에서 조각 하나를 잃음 | 카메라는 Reliable로 구독 |
| 위치가 늘 2.5 cm 치우침 | AMCL이 칸의 모서리를 중심으로 읽음 | 원점을 반 칸 옮긴 yaml을 따로 둠 |
| `ros2 launch`를 꺼도 RViz가 남음 | 부모만 종료됨 | `setsid`로 묶어 그룹 전체를 종료 |

## 직접 들여다보기

시뮬레이션을 켠 상태에서 컨테이너에 하나 더 들어가 실행한다. 읽기만 하는 명령이라 로봇에 영향이 없다.

```bash
ros2 topic list
```

```bash
ros2 topic echo /route/state
```

```bash
ros2 topic hz /scan
```

```bash
ros2 run tf2_ros tf2_echo map base_link
```

## 새 기능을 넣을 때

1. 계산을 `이름_logic.py`에 ROS 없이 만들고 `tests/이름_cases.py`로 시험한다.
2. 노드는 값을 받아 계산에 넘기고 결과를 보내기만 한다. 속도는 **제안 토픽**으로 보낸다.
3. Gazebo와 주고받을 토픽은 `bridge.yaml`에, 실행은 `sensors.launch.py`에 추가한다.
4. `drive.py`에서 상한과 정지 조건을 확인한 뒤 연결한다. 신호가 끊기면 멈추는지 꼭 시험한다.
