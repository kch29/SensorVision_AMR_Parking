# AMR Parking 총정리

낮은 로봇(AMR)이 주차된 차 밑으로 들어가 차를 들어 올리고, 다른 주차면으로 옮기는 시뮬레이션이다. Gazebo Harmonic과 ROS 2 Jazzy에서 동작한다. **로봇은 시뮬레이터의 정답 좌표가 아니라 라이다와 하중 센서로 판단한다.** 2026-12-24의 `main`을 기준으로 정리했다.

![주차된 차 앞의 로봇](images/amr/approach.png)

## 어떤 문서를 읽을까

| 하고 싶은 일 | 문서 |
|---|---|
| 설치해서 직접 움직여 보기 | [튜토리얼](tutorial.md) |
| 어떤 원리로 동작하는지 알기 | 이 문서와 아래 파트별 이론 |
| ROS 2를 어떻게 썼는지 보기 | [ROS 개발 문서](ros-development.md) |
| Gazebo를 어떻게 썼는지 보기 | [Gazebo 개발 문서](gazebo-development.md) |
| 알고리즘을 어디서 가져왔고 무엇을 만들었는지 보기 | [알고리즘 개발 문서](algorithms.md) |
| 시험 수치와 실패한 기록까지 보기 | [비전 개발 정리](vision-progress.md) |
| 키와 화면 표시의 뜻 찾기 | [전체 README](../README.md) |

## 한 번 옮길 때 일어나는 일

RViz에서 옮길 차와 빈 주차면을 고르고 M을 누르면 여섯 단계가 이어진다.

```mermaid
flowchart LR
  A["1. 차 앞까지 이동"] --> B["2. 차 밑으로 진입"] --> C["3. 무게를 재며 인양"] --> D["4. 빈 주차면으로 운반"] --> E["5. 하차"] --> F["6. 빠져나오기"]
```

단계마다 필요한 질문이 다르고, 답하는 기술도 다르다.

| 로봇이 답해야 할 질문 | 쓰는 센서 | 쓰는 기술 | 이론 |
|---|---|---|---|
| 나는 주차장 어디에 있나? | 라이다, 바퀴 | 지도, 스캔 정합, AMCL | [5](theory/5-mapping.md), [6](theory/6-localization.md) |
| 어느 길로 가나? 길이 비었나? | 라이다 | 통로 경로, 선 추종, 장애물 정지 | [7](theory/7-navigation.md) |
| 앞차는 정확히 어디에 있나? | 라이다 | 타이어 네 개 맞추기, 추적 | [2](theory/2-car-detection.md) |
| 어떻게 똑바로 들어가나? | 라이다, 바퀴 | 중심선 추종, 상태 기계 | [3](theory/3-alignment-control.md) |
| 들어도 되나? 차가 미끄러졌나? | 힘·토크 센서 | 무게와 하중 중심 | [4](theory/4-lifting.md) |
| 다음 단계로 가도 되나? | 위의 결과 전부 | 작업 순서, 안전 확인 | [8](theory/8-job-and-safety.md) |

## 전체 구성

```mermaid
flowchart TB
  subgraph GZ[Gazebo]
    S[라이다 2개, 하중·높이 센서, 바퀴 오도메트리]
    R[로봇의 바퀴와 리프트]
  end
  subgraph V["vision/ : 보고 판단해서 제안"]
    T[앞차 찾기] --> A[정렬과 진입]
    T --> L[인양 판단]
    M[스캔 합치기] --> P[위치 찾기] --> N[주차면까지 이동]
  end
  subgraph D["scripts/ : 확인하고 명령"]
    K[조종 창] --> C["drive.py"]
    J[작업 순서] --- C
  end
  S --> T
  S --> L
  S --> M
  A -->|제안 속도| C
  L -->|제안 높이, 주행 허용| C
  N -->|제안 속도| C
  C -->|바퀴 속도, 리프트 높이| R
```

구성에는 두 가지 원칙이 있다.

- **제안과 명령을 나눈다.** `vision/`의 프로그램은 속도와 높이를 제안만 한다. 로봇에 명령을 보내는 곳은 `scripts/drive.py` 하나이고, 속도 상한과 정지 조건도 여기서 지킨다.
- **계산과 ROS를 나눈다.** `*_logic.py`, `tire_fit.py`, `car_tracker.py`, `map_refiner.py`의 계산은 ROS 없이 돈다. 그래서 Gazebo를 켜지 않고도 많은 상황을 빠르게 시험한다.

## 파트별 이론

| 파트 | 다루는 내용 | 주요 파일 |
|---|---|---|
| [1. 센서와 좌표계](theory/1-sensors-and-frames.md) | 라이다가 타이어만 보는 이유, 좌표 변환, 바퀴 오도메트리 | `vision/sensors.py`, `scan_merger.py` |
| [2. 앞차 찾기와 추적](theory/2-car-detection.md) | 점 묶기, 네 바퀴 배치 최소제곱, 두 바퀴만 보일 때 | `tire_fit.py`, `car_tracker.py` |
| [3. 정렬과 진입 제어](theory/3-alignment-control.md) | 중심선 추종의 안정성, 진입 조건, 재시도 | `align_logic.py` |
| [4. 인양과 적재 판단](theory/4-lifting.md) | 힘과 토크로 무게와 하중 중심 구하기, 미끄러짐 | `lift_logic.py` |
| [5. 지도 만들기 (SLAM)](theory/5-mapping.md) | 그래프 SLAM, 전체 스캔 최소제곱, 점유 격자 | `slam.yaml`, `map_refiner.py`, `save_map.py` |
| [6. 위치 찾기](theory/6-localization.md) | 스캔 정합 오도메트리, 파티클 필터, 주차된 차 빼기 | `scan_odometry.py`, `bay_filter.py`, `locate.yaml` |
| [7. 이동과 장애물](theory/7-navigation.md) | 통로 경로, 속도 계획, 위치를 놓쳤는지 확인 | `route_logic.py` |
| [8. 작업 순서와 안전](theory/8-job-and-safety.md) | 여섯 단계의 전환 조건, 끊긴 신호 처리 | `scripts/job_logic.py`, `drive.py` |

## 직접 만든 것과 가져온 것

- **가져온 것:** Gazebo와 물리 엔진, `ros_gz_bridge`, `slam_toolbox`, `nav2_amcl`, `nav2_map_server`, RViz
- **직접 만든 것:** 앞차 찾기와 추적, 진입 제어, 인양 판단, 지도 다시 맞추기, 스캔 정합 오도메트리, 주차된 차 빼기, 경로와 주행, 작업 순서. 최소제곱 같은 잘 알려진 방법을 numpy로 구현했다.

자세한 구분과 출처는 [알고리즘 개발 문서](algorithms.md)에 있다.

## 확인된 성능

모두 Gazebo 8.16.0에서 정답 좌표와 비교한 값이다. 조건과 나머지 시험은 [비전 개발 정리](vision-progress.md)에 있다.

| 항목 | 결과 | 기준 |
|---|---|---|
| 차 밑 진입 후 위치 | 앞뒤 7 mm, 좌우 1 mm 이내 | 앞뒤 30 mm, 좌우 20 mm |
| 지도의 벽·기둥 위치 (95%) | 55 mm | 100 mm |
| 달리는 동안 위치 오차 최대 | 71 mm (빈 주차장부터 만차까지) | 100 mm |
| 차를 싣고 주차한 위치 | 앞뒤 42 mm, 좌우 10 mm 이내, 각도 약 0.1° | 150 mm, 3° |
| M 키로 연달아 옮기기 | 같은 차를 세 곳으로, 모두 성공 | |

## 알아둘 한계

- **실제 로봇이나 실제 센서로는 시험하지 않았다.**
- 라이다는 바닥에서 7.5 cm 높이만 본다. 더 높거나 낮은 물체와 로봇 바로 옆은 보지 못한다. **회전 중 옆에서 다가오는 사람도 보지 못한다.**
- 장애물 앞에서 멈출 뿐 돌아서 가지 않는다. 움직이는 장애물은 시험하지 않았다.
- 주행용 월드에서 들 수 있는 차는 F1-A02 한 대다.
- 출발 위치를 알려줘야 한다. 기둥이 똑같이 반복되어 처음 위치를 스스로 찾지 못한다.
- 카메라는 달려 있지만 계산에 쓰지 않는다.
