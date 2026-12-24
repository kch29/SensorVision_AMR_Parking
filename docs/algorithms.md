# 알고리즘 개발 문서

이 프로젝트에 쓰인 알고리즘을 **어디서 가져왔는지, 무엇을 직접 만들었는지** 정리한다. 원리와 수식은 [파트별 이론](README.md#파트별-이론)에 있다.

## 세 가지로 나누면

| 구분 | 뜻 |
|---|---|
| **패키지** | 공개된 프로그램을 그대로 설치하고 설정만 바꿈 |
| **구현** | 논문이나 교과서로 잘 알려진 방법을 numpy로 직접 작성 |
| **규칙** | 이 로봇과 주차장에 맞춰 정한 조건과 순서 |

다른 저장소의 코드를 복사해 넣지는 않았다. "구현"의 참고 문헌은 **그 방법이 알려진 곳**을 적은 것이며, 논문의 코드나 세부 절차를 그대로 따랐다는 뜻은 아니다.

## 한눈에 보기

| 기능 | 알고리즘 | 구분 | 파일 | 이론 |
|---|---|---|---|---|
| 앞차 찾기 | 단일 연결 군집화 | 구현 | `tire_fit.py` | [2](theory/2-car-detection.md) |
| | 네 바퀴 배치의 비선형 최소제곱 | 구현 | `tire_fit.py` | [2](theory/2-car-detection.md) |
| 추적 | 크기를 기억하고 이전 위치로 당기는 최소제곱 | 구현 | `car_tracker.py` | [2](theory/2-car-detection.md) |
| 진입 | 중심선 추종 비례 제어 | 구현 | `align_logic.py` | [3](theory/3-alignment-control.md) |
| | 정렬 → 확인 → 진입 → 재시도 | 규칙 | `align_logic.py` | [3](theory/3-alignment-control.md) |
| 인양 | 힘과 토크로 무게와 하중 중심 | 구현 | `lift_logic.py` | [4](theory/4-lifting.md) |
| | 두 번 재기, 미끄러짐 판단 | 규칙 | `lift_logic.py` | [4](theory/4-lifting.md) |
| 지도 | 그래프 SLAM | **패키지** `slam_toolbox` | `slam.yaml` | [5](theory/5-mapping.md) |
| | 전체 스캔 최소제곱 정합 | 구현 | `map_refiner.py` | [5](theory/5-mapping.md) |
| | 점유 격자 | 구현 | `map_refiner.py` | [5](theory/5-mapping.md) |
| | 도면에 맞추기, 차 지우기 | 규칙 | `save_map.py` | [5](theory/5-mapping.md) |
| 위치 | 적응형 몬테카를로 위치 추정 | **패키지** `nav2_amcl` | `locate.yaml` | [6](theory/6-localization.md) |
| | 점-선 ICP 스캔 정합 | 구현 | `scan_odometry.py` | [6](theory/6-localization.md) |
| | 헛바퀴 판단, 주차된 차 빼기 | 규칙 | `scan_odometry.py`, `bay_filter.py` | [6](theory/6-localization.md) |
| 이동 | 정해진 통로 경로 | 규칙 | `route_logic.py` | [7](theory/7-navigation.md) |
| | 선 추종, 멈출 거리로 속도 정하기 | 구현 | `route_logic.py` | [7](theory/7-navigation.md) |
| | 장애물 기억, 위치 신뢰 확인 | 규칙 | `route_logic.py` | [7](theory/7-navigation.md) |
| 작업 | 유한 상태 기계 | 구현 + 규칙 | `job_logic.py` | [8](theory/8-job-and-safety.md) |

`vision/`의 계산은 numpy만 쓴다. scipy, OpenCV, 학습 모델은 쓰지 않는다.

## 가져온 패키지

### slam_toolbox

- **무엇:** 라이다 스캔으로 지도를 그리는 ROS 2 패키지. 스캔 정합은 Karto 계열이고, 최적화는 Ceres를 쓴다. 라이선스는 LGPL이다.
- **출처:** Macenski, Jambrecic, *SLAM Toolbox: SLAM for the dynamic world*, JOSS 6(61), 2783, 2021. [논문](https://doi.org/10.21105/joss.02783), [저장소](https://github.com/SteveMacenski/slam_toolbox)
- **바꾼 것:** 설정만 바꿨다. 루프 후보를 4 m로 줄여 반복되는 기둥을 헷갈리지 않게 했고, 바퀴 오도메트리를 더 믿게 했다.
- **부족했던 점:** 각도를 0.2° 단위로 맞춰 긴 통로 끝에서 오차가 컸다. 그래서 `map_refiner.py`를 만들었다.

### nav2_amcl

- **무엇:** 저장된 지도에서 위치를 찾는 파티클 필터. 라이선스는 LGPL 2.1 이상이다.
- **출처:** [Nav2 AMCL 문서](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/), [소스](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_amcl)
- **바탕이 된 논문:** 몬테카를로 위치 추정은 [Fox 외, AAAI 1999](https://www.ri.cmu.edu/publications/monte-carlo-localization-efficient-position-estimation-for-mobile-robots/), 후보 수를 바꾸는 KLD 표본추출은 [Fox, NIPS 2001](https://papers.nips.cc/paper_files/paper/2001/hash/c5b2cebf15b205503560c4e8e6d1ea78-Abstract.html)
- **바꾼 것:** 채점 방식을 `likelihood_field_prob`로, 움직임 모델을 `OmniMotionModel`로 바꾸고, 후보를 지도 전체에 뿌리는 기능은 껐다. 이론 문서의 식은 Jazzy 소스에서 확인했다.
- **부족했던 점:** 헛바퀴와 만차에서 실패했다. AMCL은 그대로 두고 **들어가는 값**(이동량, 스캔)을 직접 만든 것으로 바꿨다.

## 직접 구현한 것

### 앞차 찾기 (`tire_fit.py`)

낮은 라이다에 보이는 타이어 네 개를 차 모양에 맞춘다. 만들기 전에 비슷한 사례를 조사했다.

- [Siemens 특허 EP2836854B1](https://patents.google.com/patent/EP2836854B1/en): 바닥 5~15 cm 높이에서 바퀴만 보고 차량 모델에 맞춘다.
- [Janota 학사논문, 체코 공대 2021](https://wiki.control.fel.cvut.cz/mediawiki/images/a/ab/Bp_2021_janota_jiri.pdf): 타이어를 묶어 고정 크기 사각형에 맞춘다. 잘못 찾지 않으려면 네 바퀴가 모두 필요하다고 한다.

**다르게 한 점:** 차 크기를 고정하지 않고 위치와 함께 구한다. 찾을 때는 3개까지 허용하고, **진입하기 직전에는 4개를 모두 요구**한다.

### 진입 제어 (`align_logic.py`)

비례 제어와 상태 기계다. 차 밖에서 맞추고 곧게 들어가며, 벗어나면 물러나 다시 하는 흐름은 도킹에서 흔히 쓰인다.

- [Nav2 도킹 서버](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_docking_server/): 준비 위치 → 접근 → 실패 시 다시 시도
- [Zhang 외 프리프린트, 2026](https://arxiv.org/pdf/2611.24191): 대상을 0.6초 못 보면 정지, 3초면 중단

**가져온 것은 흐름과 시간 기준**이고 코드는 새로 썼다. Nav2 도킹을 그대로 쓰지 않은 이유는 두 가지다. 완료 판정에서 좌우와 각도를 따로 보지 않고, 속도 명령을 직접 보내 `drive.py`의 안전 확인을 건너뛴다.

### 지도 다시 맞추기 (`map_refiner.py`)

모든 스캔의 자세를 한꺼번에 최적화한다. 다음 방법을 합친 것이다.

- 스캔들의 상대 위치를 모아 전체를 맞추는 방법: [Lu, Milios, 1997](https://doi.org/10.1023/A:1008854305733)
- 점과 선의 거리로 스캔을 맞추는 방법: [Censi, ICRA 2008](https://doi.org/10.1109/ROBOT.2008.4543181)
- 잘못된 짝의 힘을 빼는 게먼-매클루어 가중치

**다르게 한 점:** Lu-Milios처럼 스캔 쌍마다 상대 자세를 먼저 구하지 않고, 겹친 점의 오차를 전체 식에 바로 넣는다. 크기가 작아 희소 행렬 라이브러리 없이 푼다.

### 스캔 정합 오도메트리 (`scan_odometry.py`)

위의 점-선 거리를 스캔 두 장에 적용한 ICP다. 바퀴 값을 약한 조건으로 넣는다.

**이 프로젝트에서 더한 것:** 바퀴 값, 정지, 직전 움직임의 세 곳에서 시작해 비교하고, 차이가 뚜렷할 때만 바퀴를 버린다. 들고 있는 차의 타이어도 뺀다.

### 이동 (`route_logic.py`)

길은 통로 좌표로 만드는 규칙이다. A*나 다익스트라 같은 경로 탐색을 쓰지 않는다. 갈림길이 양쪽 세로 통로 둘뿐이라 비교만 하면 된다. 선 추종과 속도 식은 기본적인 제어와 등가속도 운동 공식이다.

### 인양 판단 (`lift_logic.py`)

무게와 하중 중심은 정역학의 토크 식이다. 기준값과 두 번 재는 순서는 이 모델에서 측정해 정했다. 적재를 센서로 확인한 뒤 움직이는 방식은 자율 지게차 등에서도 쓰인다.

## 어떻게 발전했나

처음부터 지금 모습은 아니었다. 대부분 **시험이 실패해서** 바뀌었다.

| 처음 | 드러난 문제 | 지금 |
|---|---|---|
| 정렬하며 23°까지 돌기 | 인식 한계와 같아 차를 놓침 | 17°로 제한 |
| 미끄러짐 기준 30 mm 하나 | 출발할 때 49 mm 쏠려 잘못 멈춤 | 가감속 중에는 120 mm |
| `slam_toolbox` 지도 그대로 | 95% 오차 92~132 mm | 전체를 다시 맞춰 55 mm |
| 바퀴 + AMCL | 헛바퀴에서 최대 41 m | 스캔 정합으로 51 mm |
| 헛바퀴 기준 0.10 | 긴 벽 옆에서 멈췄다고 착각, 844 mm | 0.20 |
| 모든 점을 AMCL에 | 만차에서 1,881 mm | 주차면 안의 점을 빼서 67 mm |
| 지도와 맞는지만 확인 | 위치가 4 m 뛰어도 6.6 m를 더 감 | 갑자기 뛰면 바로 정지 |

**얻은 교훈:** 부드럽게 달리는 시험만 통과했을 때는 완성된 것처럼 보였다. 급하게 조종하고, 차를 가득 채우고, 프로그램을 죽여 보고서야 약점이 드러났다. 자세한 기록은 [비전 개발 정리](vision-progress.md)에 있다.

## 쓰지 않은 것

| 방법 | 이유 |
|---|---|
| 학습 기반 인식 (YOLO 등) | 라이다로 보이는 모양이 단순해 기하 계산으로 충분했다 |
| 카메라 | 달려 있지만 아직 쓰지 않는다. 번호판이나 사람 인식에 쓸 수 있다 |
| Nav2 경로 계획 | 통로가 정해져 있고, 움직임을 예측하기 쉬운 쪽을 골랐다 |
| 칼만 필터 | 매번 최소제곱을 풀어 이전 위치를 약한 조건으로 넣는 것으로 대신했다 |
