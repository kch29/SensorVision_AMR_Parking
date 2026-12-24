# AMR Parking

낮은 로봇(AMR)이 주차된 차 밑으로 들어가 차를 들어 올리고, 다른 주차면으로 옮기는 시뮬레이션이다. Gazebo Harmonic과 ROS 2 Jazzy로 만들었고 Docker에서 실행한다.

![주차된 차 앞의 로봇](docs/images/robot.png)

**처음이라면 [튜토리얼](docs/tutorial.md)부터 따라 한다.** 설치부터 차를 옮기는 것까지 차례로 안내한다.

## 할 수 있는 일

- **위치 찾기:** 라이다와 저장된 지도로 주차장 어디에 있는지 계산한다.
- **스스로 이동:** 고른 주차면까지 통로를 따라가고, 길이 막히면 멈춘다.
- **차 밑 진입:** 앞차의 타이어를 찾아 중심을 맞추고 들어간다.
- **인양:** 무게와 하중 중심을 재서 이상이 없을 때만 들어 올린다.
- **한 번에 옮기기:** 옮길 차와 빈 주차면을 고르고 M을 누르면 위의 일을 이어서 한다.

센서 모드의 로봇은 시뮬레이터의 정답 좌표를 쓰지 않는다. 라이다, 바퀴, 하중 센서로 판단한다.

## 빠른 실행

Docker가 설치된 Linux 또는 WSL에서 실행한다. 처음 한 번은 이미지를 만드느라 오래 걸린다.

```bash
git clone https://github.com/kch29/SensorVision_AMR_Parking.git
cd SensorVision_AMR_Parking
bash docker/run.sh
```

컨테이너로 들어가서 시뮬레이션을 켠다.

```bash
docker exec -it -w /opt/amr-parking gazebo-lab bash
bash start.sh drive locate
```

| 명령 | 켜지는 것 |
|---|---|
| `bash start.sh` | 센서 없이 키보드로 운전 |
| `bash start.sh drive sensors` | 센서로 진입하고 인양 (A, I, K) |
| `bash start.sh drive locate` | 위의 기능에 더해 위치 찾기와 자동 이동 (G, M) |
| `bash start.sh drive mapping` | 지도 새로 그리기 |

## 키

조종 창을 클릭한 뒤 누른다.

| 키 | 하는 일 |
|---|---|
| 방향키 | 직접 운전 |
| A (누르고 있기) | 앞차에 맞춰 차 밑으로 진입 |
| I / K | 들어 올리기 / 내리기 |
| G | RViz에서 고른 주차면까지 이동 |
| M | RViz에서 고른 차를 빈 주차면으로 옮기기 |
| Space | 정지. G와 M으로 가는 중에는 아무 키나 눌러도 멈춘다 |

화면 표시의 뜻과 자세한 사용법은 [사용 설명서](docs/manual.md)에 있다.

## 문서

| 문서 | 내용 |
|---|---|
| [튜토리얼](docs/tutorial.md) | 설치부터 차 옮기기까지 따라 하기 |
| [사용 설명서](docs/manual.md) | 모드별 사용법, 표시의 뜻, 시험 명령 |
| [총정리](docs/README.md) | 전체 구성과 파트별 이론 |
| [ROS](docs/ros-development.md) · [Gazebo](docs/gazebo-development.md) · [알고리즘](docs/algorithms.md) | 개발 문서 |
| [비전 개발 정리](docs/vision-progress.md) | 단계별 결정, 시험 결과, 실패 기록 |

## 폴더

| 경로 | 내용 |
|---|---|
| [vision/](vision/README.md) | 센서, 앞차 찾기, 진입, 인양 판단, 지도, 위치 찾기, 이동 |
| scripts/ | 조종, 작업 순서, 실행 준비, 모델 생성 |
| worlds/, models/, config/ | 주차장 월드, 로봇 모델, Gazebo 화면 설정 |
| data/ | 주차면과 차량 제원 CSV |
| [maps/](maps/README.md) | 벽과 기둥만 있는 주차장 지도 |
| [docker/](docker/README.md) | 개발 환경 |
| tests/ | 계산 시험과 Gazebo 시험 |
| results/ | 시험 결과와 로그 |

## 알아둘 한계

- 시뮬레이션에서만 확인했다. 실제 장비의 안전이나 하중 성능을 보증하지 않는다.
- 라이다는 바닥에서 7.5 cm 높이만 본다. 회전 중 옆에서 다가오는 사람은 보지 못한다.
- 기본 월드(`drive`)에서 들 수 있는 차는 F1-A02 한 대다. 나머지는 바닥에 고정된 모형이다.

## 참고 자료

이 저장소는 [ajtwlsms12-cloud/SensorVision_AMR_Parking](https://github.com/ajtwlsms12-cloud/SensorVision_AMR_Parking)에서 fork했다. 주차장, 차, 로봇 모델과 기본 조종은 원본 저장소에서 왔다.

| 구분 | 자료 |
|---|---|
| 사용한 패키지 | [Gazebo](https://gazebosim.org), [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox), [Nav2 AMCL](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_amcl) |
| 지도 | [SLAM Toolbox (Macenski, Jambrecic, 2021)](https://doi.org/10.21105/joss.02783), [스캔 전체 맞추기 (Lu, Milios, 1997)](https://doi.org/10.1023/A:1008854305733) |
| 위치 찾기 | [몬테카를로 위치 추정 (Fox 외, 1999)](https://www.ri.cmu.edu/publications/monte-carlo-localization-efficient-position-estimation-for-mobile-robots/), [점-선 ICP (Censi, 2008)](https://doi.org/10.1109/ROBOT.2008.4543181) |
| 앞차 찾기 | [Siemens 특허 EP2836854B1](https://patents.google.com/patent/EP2836854B1/en), [Janota 학사논문 (2021)](https://wiki.control.fel.cvut.cz/mediawiki/images/a/ab/Bp_2021_janota_jiri.pdf) |

논문과 특허는 방법을 참고한 출처이며, 그 코드를 가져온 것은 아니다. 직접 만든 부분과 나머지 자료는 [알고리즘 개발 문서](docs/algorithms.md)에 있다.

## 라이선스

[Apache License 2.0](LICENSE). `slam_toolbox`와 Nav2 AMCL은 LGPL이며, 이 저장소에 코드를 넣지 않고 Docker 이미지에 설치해서 쓴다.
