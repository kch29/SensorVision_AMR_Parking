# AMR Parking · Ubuntu 24.04

**처음이라면 [튜토리얼](docs/tutorial.md)부터, 원리와 구성이 궁금하면 [총정리](docs/README.md)를 읽는다.**

Gazebo Harmonic과 ROS 2 Jazzy로 저상 AMR의 차량 운반을 시험한다. 기존 gazebo-lab 컨테이너에서 확인했다. 프로젝트는 Bash, Python 3, Tkinter, Gazebo Python 바인딩, ros_gz_bridge, X11 화면 연결을 사용한다. Windows 전용 실행 도구는 필요 없다.

## 실행

호스트 터미널에서 이미 실행 중인 컨테이너에 들어간다. 꺼져 있으면 먼저 `docker start gazebo-lab`을 실행한다.

```bash
docker exec -it -w /opt/amr-parking gazebo-lab bash
```

Ubuntu 안에서 아래 명령을 실행한다. 터미널을 열어 두고 Gazebo가 표시되면 **AMR 01 | Ubuntu** 창을 클릭한다.

```bash
bash start.sh
```

| 명령 | 동적 차량 | 물리 계산 간격 |
|---|---|---|
| bash start.sh drive (기본) | F1-A02, 나머지 49대는 단순화한 고정 차량 | 2 ms |
| bash start.sh lite | F1-A02, 나머지 49대는 상세 고정 차량 | 1 ms |
| bash start.sh full | 50대 전부, 실행 속도가 느릴 수 있음 | 1 ms |

모드를 바꿀 때는 Gazebo 창을 먼저 닫는다. Gazebo를 닫으면 조종 창과 ROS 브리지도 종료된다. Esc로 조종 창만 닫았다면 같은 폴더에서 `python3 scripts/keyboard.py`로 다시 연다.

## 운전

- 방향키로 전후진·회전한다. Space로 정지하고 C로 현재 AMR을 다시 본다. 정지 명령 이후 감속 거리가 있다.
- 출발 위치에서 A를 누른 채 READY가 되면 놓는다. 정지 후 I로 올리고 CARRY가 되면 후진한다. 주차 칸에서 완전히 나온 뒤 회전한다. 정지한 뒤 K로 내리고 리프트가 0 mm가 되면 직선으로 빠져나온다.
- 센서 없이 실행하면 A는 시뮬레이터 좌표를 이용한 직선 정렬 보조다. 센서 모드에서는 라이다로 정렬하고 진입한다(아래 차 밑 진입). 카메라 인식은 구현되지 않았고, 장애물은 A로 진입할 때 앞뒤의 낮은 물체만 감지한다. 차체와 리프트는 시뮬레이션 모델이며 실제 장비의 하중 성능을 보증하지 않는다.
- 다른 터미널에서 `python3 scripts/control.py status`로 위치를 읽고 `python3 scripts/camera.py 0`으로 전체 주차장을 볼 수 있다. ROS 명령은 `source /opt/ros/jazzy/setup.bash` 후 사용한다.

## 컨테이너 새로 만들기

gazebo-lab 컨테이너가 없는 Linux 또는 WSL에서는 프로젝트 폴더에서 아래 명령을 한 번 실행한다. `docker/Dockerfile`로 이미지를 만들고 이 폴더를 `/opt/amr-parking`에 연결한 컨테이너를 켠다. 같은 이름의 컨테이너가 이미 있으면 새로 만들지 않고 켜기만 한다.

```bash
bash docker/run.sh
```

이후에는 위 실행 방법과 같다. 패키지를 추가할 때는 컨테이너 안에 직접 설치하지 말고 Dockerfile에 적어 함께 관리한다. Dockerfile을 바꾸면 컨테이너를 지우고 다시 실행해야 반영된다. 프로젝트 폴더는 호스트에 있으므로 컨테이너를 지워도 남는다.

## 센서

모드 뒤에 `sensors`를 붙이면 라이다 2개와 RGB-D 카메라를 단 AMR, ROS 브리지, RViz가 함께 실행된다. 붙이지 않으면 센서 없이 기존과 같게 실행된다. 렌더링이 추가되므로 더 느리다.

```bash
bash start.sh drive sensors
```

| ROS 토픽 | 내용 |
|---|---|
| /front_lidar/scan, /rear_lidar/scan | 앞뒤 180° 2D 라이다. 높이 0.075 m라 차량은 타이어만 보인다 |
| /camera/image, /camera/depth_image, /camera/camera_info | 전방 RGB-D 카메라 640×360. 색과 거리의 픽셀이 같다 |
| /odom, /tf | 바퀴 오도메트리. 시뮬레이터 정답이 아니며 오차가 쌓인다 |

센서 위치와 성능은 `vision/sensors.py`에서 바꾼다. 이미지는 크기가 커서 Best Effort로 받으면 유실될 수 있으므로 Reliable로 구독한다. 시험은 `source /opt/ros/jazzy/setup.bash` 후 `python3 tests/verify_sensors.py`로 실행한다.

### 앞차 위치 표시

센서 모드에서는 `vision/tire_detector.py`가 함께 실행되어, 라이다에 보이는 타이어로 로봇 앞 차량의 중심과 각도를 계산한다. 이 프로그램은 표시만 하며 로봇을 움직이지 않는다. RViz에 타이어(초록), 차체 윤곽, 중심선(노랑)이 나타난다. 계산에 시뮬레이터 좌표를 쓰지 않는다.

| ROS 토픽 | 내용 |
|---|---|
| /target_car/pose | 로봇 기준 차량 중심과 각도. 찾았을 때만 발행한다 |
| /target_car/status | FOUND와 값, 또는 NOT FOUND와 이유 |
| /target_car/markers | RViz 표시 |

처음 찾을 때는 타이어가 3개 이상 보여야 한다. 한 번 찾은 차는 크기를 기억해 계속 추적하므로, 차 밑으로 들어가 2개만 보이는 구간에서도 위치가 이어진다(TRACKING). 차량 앞뒤는 구분하지 않는다. `python3 tests/tire_cases.py`는 다른 차량 크기, 꺾인 바퀴, 가림, 센서 오차를 계산으로 만든 스캔으로 시험하고, `python3 tests/verify_tire_detector.py`는 Gazebo의 실제 위치와 비교한다.

### 차 밑 진입 (A 키)

`vision/align_controller.py`가 앞차 위치로 정렬과 진입 속도를 계산해 `/align/cmd_vel`로 제안하고, A를 누르고 있는 동안 `scripts/drive.py`가 속도 상한을 확인해 로봇에 보낸다. 키를 놓거나 제안이 0.5초 넘게 끊기면 정지한다. 이때 시뮬레이터 좌표 방식으로 되돌아가지 않는다. RViz에서 대상 차가 맞는지 먼저 확인하고 A를 누른다. DONE이 나오면 키를 놓고 I로 올린다(아래 인양 확인).

조종 창에는 ALIGN이 LINE-UP, BACK이 RETRY로 표시된다. 앞이 막히면 BLOCKED, 제안이 없으면 WAIT가 나온다. LOST나 FAILED에서는 키를 놓고 위치를 확인한 뒤 다시 누른다.

| 상태 | 동작 |
|---|---|
| ALIGN | 차 중심 3.6 m 앞까지 중심선을 따라간다 |
| CHECK | 멈춰서 타이어 4개, 좌우 15 mm, 각도 0.5° 이내를 5번 연속 확인한다 |
| ENTER | 0.2 m/s, 마지막 0.3 m는 0.05 m/s로 들어간다 |
| DONE | 차 중심. ready to lift가 나오면 인양할 수 있는 위치다 |
| BACK | 30 mm 또는 1.5°를 넘게 벗어나면 후진해 다시 맞춘다. 최대 3번 |
| LOST, FAILED | 차를 3초 넘게 못 봤거나 재시도를 다 썼다. 멈추고 사람을 기다린다 |

진행 방향 0.5 m 안에 라이다 높이(7.5 cm)의 물체가 보이면 멈춘다. 더 높거나 낮은 물체와 로봇 옆은 보지 못한다. `python3 tests/align_cases.py`는 계산으로 만든 모의 주행, `python3 tests/verify_align.py`는 Gazebo 주행 시험이다. 그중 lift는 실제 `drive.py`로 진입부터 하차까지, crash는 진입 중 제어 프로그램이 죽는 상황, refuse는 어긋난 위치에서의 인양 거부, slip은 운반 중 미끄러짐과 인양 판단 프로그램이 죽는 상황을 시험한다.

### 인양 확인 (I, K 키)

센서 모드에서는 `vision/lift_monitor.py`가 라이다와 패드 아래 하중 센서로 인양을 판단한다. I를 한 번 누르면 아래 순서로 진행하고, `scripts/drive.py`가 제안된 높이로 리프트를 움직인다.

| 단계 | 확인 | 맞지 않으면 |
|---|---|---|
| 시작 | 정지, 타이어 4개, 앞뒤 30 mm, 좌우 20 mm(각도 포함) 이내 | ALIGN 표시, 올리지 않음 |
| 180 mm에서 정지 (WEIGH) | 무게 1,000~2,500 kg, 하중 중심 좌우 45 mm, 앞뒤 300 mm 이내 | REJECT 표시, 스스로 내림 |
| 230 mm (WEIGH) | 같은 조건을 다시 확인 | BADLOAD 표시, 주행 금지 |
| 운반 (CARRY) | 하중 중심 이동 30 mm(가속·감속 중 120 mm), 무게 변화 30% 이내 | SLIP 표시, 주행 금지 |

BADLOAD와 SLIP에서는 주변을 확인하고 K로 내린다. K는 정지 상태라면 비전 프로그램이 멈춰도 동작한다. 하중이 남아 있으면 내린 뒤에도 주행하지 않는다. 기준값은 `vision/lift_logic.py`에 있다. `python3 tests/lift_cases.py`는 계산으로 만든 하중으로 판단을 시험한다.

센서 모드의 조종 창에는 차량 이름 대신 SENSOR가 나온다. Offset은 라이다로 잰 차 중심이며, 운반 중에는 인양 직후부터 하중 중심이 움직인 거리다. 값이 없으면 -로 나온다.

### 주차장 지도 그리기

벽과 기둥만 있는 지도 `maps/car_park.png`와 `maps/car_park.yaml`을 저장소에 넣어 두었다. `car_park_amcl.yaml`은 같은 그림을 위치 찾기(AMCL)에 맞게 반 칸 옮긴 것이다. 좌표는 `data/bays.csv`와 같다. 벽이나 기둥이 바뀌었을 때만 다시 그린다.

자동으로 그릴 때는 화면 없이 통로 595 m를 돌며, 실제 벽·기둥 위치와 비교해 통과한 지도만 저장한다. 20분쯤 걸린다.

```bash
python3 tests/verify_map.py save
```

직접 운전해 그릴 때는 아래 명령으로 실행하고 방향키로 모든 통로를 천천히 돈다. RViz에 그려지는 지도는 미리보기라서 조금 휘어 보일 수 있다. 바깥 통로를 먼저 한 바퀴 돌아 출발점으로 온 뒤 안쪽을 돌면 더 정확하다.

```bash
bash start.sh drive mapping
```

다 돌면 같은 컨테이너에서 저장한다. Gazebo를 닫은 뒤에 해도 되고 1분쯤 걸린다. 기존 지도를 덮어쓰므로 시험 삼아 그릴 때는 뒤에 `results/my_map`처럼 다른 이름을 붙인다.

```bash
python3 vision/save_map.py
```

| 순서 | 프로그램 | 하는 일 |
|---|---|---|
| 1 | `vision/scan_merger.py` | 앞뒤 라이다를 360° 스캔 `/scan`으로 합친다. 14 m까지만 쓴다 |
| 2 | `slam_toolbox` (`vision/slam.yaml`) | 달리는 동안 로봇 위치와 미리보기 지도 `/map`을 계산한다 |
| 3 | `vision/map_recorder.py` | 스캔과 위치를 `results/map_drive.npz`에 모은다. 지도 모드를 다시 시작하면 새로 쓴다 |
| 4 | `vision/save_map.py`, `map_refiner.py` | 모든 스캔을 한꺼번에 다시 맞춰 지도를 그리고, 주차면 안의 타이어를 지운다 |

주차된 차를 지우므로 차가 바뀌어도 지도를 계속 쓸 수 있다. 지도 그리기는 정해진 출발 위치에서 시작해야 한다. `python3 tests/map_cases.py`는 스캔 합치기, 다시 맞추기, 지도 정리를 Gazebo 없이 시험한다.

### 지도에서 로봇 위치 찾기

```bash
bash start.sh drive locate
```

센서 모드의 기능에 더해, 라이다로 로봇의 움직임을 재고 저장한 지도와 비교해 위치를 계산한다(AMCL). 벽에 막혀 바퀴가 헛돌아도 위치를 유지한다. RViz에 주차장 지도와 로봇 위치가 나오고, 빨간 점이 벽과 기둥에 겹치면 위치가 맞는 것이다. 주차된 차의 타이어는 지도에 없으므로 겹치지 않는 것이 정상이다. 이 위치는 아래의 주차면까지 이동에 쓴다.

위치 찾기는 정해진 출발 위치에서 시작한다고 가정한다. 기둥이 13.5 m마다 똑같이 반복되어 스스로 처음 위치를 알아낼 수 없기 때문이다. 다른 곳에서 시작했거나 빨간 점이 벽과 어긋나면 RViz 위쪽의 **2D Pose Estimate**를 누르고, 지도에서 로봇이 있는 곳을 누른 채 앞쪽으로 끌어 알려준다. 설정은 `vision/locate.yaml`에 있다.

```bash
python3 tests/verify_locate.py
```

화면 없이 통로 3개, 약 217 m를 달리며 정답과 비교한다. 7~11분 걸린다. 뒤에 `north`를 붙이면 다른 통로 186 m, `start`는 시작 위치를 틀리게 알려주는 시험, `rough`는 최고 속도와 급회전, 벽에 막힌 헛바퀴, `carry`는 차를 싣고 달리는 시험이다. 그 뒤에 `moved`(차 50대가 다른 자리), `empty`(빈 주차장), `full`(만차)을 붙이면 주차된 차를 바꿔 시험한다. 예: `python3 tests/verify_locate.py carry full`. 만차는 20분 넘게 걸린다. 기준은 위치 100 mm, 각도 2°이고 회전 중에만 4°다.

### 주차면까지 스스로 이동 (G 키)

`locate` 모드에서만 동작한다. 빈 로봇은 통로를 따라 고른 주차면 앞까지 가고, 차를 실은 로봇은 빈 주차면 안까지 들어간다.

RViz 지도에서 **파란 상자가 로봇, 파란 화살표가 앞쪽**이다. 칸마다 적힌 이름은 `data/bays.csv`의 이름에서 `F1-`을 뺀 것이다. 마우스 휠로 확대한다.

1. RViz 위쪽의 **Publish Point**를 누르고 지도에서 주차면을 클릭한다. 고른 주차면과 갈 길이 초록색으로 표시된다. 주차면이 아닌 곳은 no bay here, 이동 중에는 stop first가 잠깐 나오고 바뀌지 않는다.
2. 조종 창을 클릭하고 G를 한 번 누른다. 누르고 있지 않아도 된다.
3. 주차면 중심에서 5.4 m 앞에 주차면을 보고 서면 ARRIVED가 나온다. 차가 있으면 이어서 A로 들어간다.

**아무 키나 누르거나 조종 창을 클릭하면 멈춘다.** 다시 G를 누르면 이어서 간다. 키는 조종 창이 선택되어 있을 때만 전달되므로, 달리는 동안에는 조종 창을 선택해 둔다. 다른 주차면은 멈춘 뒤에 고른다.

| 표시 | 뜻 |
|---|---|
| TURN, GO | 제자리에서 도는 중, 달리는 중 (최고 1.2 m/s, 차를 실으면 0.8 m/s) |
| BLOCKED | 길에 물체가 있어 멈춤. 없어지면 1초 뒤 스스로 다시 간다. 돌아서 가지는 않는다 |
| CHECK | 차를 싣고 주차면 앞에 서서 비어 있는지 보는 중 |
| FULL | 주차면에 물체가 있어 들어가지 않음. 다른 주차면을 고르고 G를 다시 누른다 |
| ARRIVED | 도착 |
| LOST | 라이다가 지도와 맞지 않거나, 위치가 갑자기 바뀌거나, 위치 정보가 끊김. RViz의 2D Pose Estimate로 위치를 알려준 뒤 G를 다시 누른다 |
| FAILED | 길에서 벗어났거나, 움직이지 못하거나, 여기서 출발할 수 없음. 방향키로 통로에 옮긴 뒤 다시 누른다 |
| NOGOAL, NO-MAP | 주차면을 고르지 않음, `locate` 모드가 아님 |

장애물은 라이다 높이(7.5 cm)에서만 보인다. 그보다 높거나 낮은 물체는 보지 못하므로 실제 안전장치를 대신하지 못한다.

#### 차를 싣고 주차하기

1. A로 차 밑에 들어가 I로 올린다. CARRY가 나올 때까지 기다린다. RViz에서 로봇 둘레에 파란 차 테두리가 생긴다.
2. RViz에서 빈 주차면을 클릭하고, 조종 창에서 G를 한 번 누른다. 후진으로 나와 통로를 따라간다.
3. 주차면 앞에 멈춰 비어 있는지 확인한 뒤 0.2 m/s로 들어간다. ARRIVED가 나오면 K로 내린다.
4. 다른 주차면을 고르고 G를 누르면 차를 두고 후진으로 빠져나온다.

- 주차면 안에서 아무 키나 눌러 멈췄다가 G를 다시 누르면, 통로로 후진한 뒤 다시 맞춰 들어간다.
- 회전할 자리에 물체가 있었는데 지금은 라이다로 볼 수 없으면 BLOCKED로 멈추고 스스로 출발하지 않는다. 직접 보고 치운 뒤 아무 키나 누르고, 6초 뒤 G를 다시 누른다. **회전 중 옆에서 다가오는 사람은 보지 못한다.**
- 들 수 있는 차는 F1-A02 한 대다. 다른 차는 바닥에 고정된 모형이라 DONE까지는 나와도 I를 누르면 REJECT로 내려간다.
- SLIP이 나오면 차가 패드 위에서 움직인 것이다. G와 방향키가 듣지 않으며 K로 내린다.

#### 차 옮기기를 한 번에 (M 키)

이동, 진입, 인양, 운반, 하차, 빠져나오기를 이어서 한다.

1. RViz에서 Publish Point로 **옮길 차, 빈 주차면** 순서로 클릭한다. 옮길 차는 주황색, 빈 주차면은 초록색으로 표시된다. 잘못 골랐으면 두 곳을 다시 클릭한다. 마지막 두 번의 클릭을 쓴다.
2. 조종 창을 클릭하고 M을 한 번 누른다. 이름 옆의 (1/6)~(6/6)은 몇 번째 단계인지다.
3. 차를 내려두고 주차면 앞으로 나와 서면 FINISHED가 나온다.

아무 키나 누르면 멈추고 스스로 다시 시작하지 않는다. M을 다시 누르면, 차를 실은 상태에서는 운반부터, 옮길 차 밑에 READY로 서 있으면 그 자리에서 인양부터, 아니면 옮길 차로 가는 것부터 한다.

올리거나 내리는 중에 멈추면 리프트가 그 높이에 서고 HALT가 나온다. 차 밑을 확인하고 K로 내린다. 올리던 중이었으면 READY가 나온 뒤 M을 눌러 그 자리에서 다시 올린다. 내리던 중이었으면 하차는 끝난 것이므로 M 대신 방향키나 G로 빠져나온다.

| 표시 | 뜻 |
|---|---|
| NO-CAR | 옮길 차로 고른 주차면에 차가 보이지 않음 |
| ALIGN | 차 밑에 섰지만 인양 조건이 맞지 않음 |
| REJECT | 무게가 맞지 않아 다시 내림 |
| FULL | 빈 주차면으로 고른 곳에 물체가 있음. 차를 실은 채 서 있으니 다른 곳을 클릭하고 M을 누른다 |
| SLIP | 운반 중 차가 움직임. K로 내린다 |

`python3 tests/job_cases.py`는 단계가 넘어가는 순서를 Gazebo 없이 시험한다.

`python3 tests/route_cases.py`는 250면 전체의 길과 모의 주행을 Gazebo 없이 시험한다. `python3 tests/verify_route.py`는 실제 `drive.py`로 다른 통로의 차까지 가서 A로 진입하기(enter), 가장 먼 주차면(far), 장애물(obstacle), 틀린 위치(lost), 정지(stop)를 Gazebo에서 시험한다. 차를 싣고는 좁은 주차면에 넣고 빠져나오기(park), 찬 주차면 거부(full), 가려진 물체(hidden), 미끄러짐(slip)을 시험한다. M 키로는 세 곳에 연달아 옮기기(moves), 단계마다 정지하고 다시 하기(halt), 못 드는 차와 찬 주차면, 미끄러짐(wrong)을 시험한다. 뒤에 이름을 붙이면 그것만 돌린다.

## 파일 위치

| 경로 | 내용 |
|---|---|
| worlds/ | 1층 250면 주차장 SDF 3종과 OBJ, MTL |
| models/low_amr/ | AMR 물리 모델과 외형 |
| config/ | Gazebo 화면 설정 |
| data/ | 주차 칸과 차량 제원 CSV |
| [maps/](maps/README.md) | 벽과 기둥만 남긴 주차장 지도 |
| [docker/](docker/README.md) | 개발 환경 Dockerfile과 컨테이너 실행 |
| scripts/ | 모델 생성, 실행 준비, 조종, 카메라 |
| [vision/](vision/README.md) | 센서 정의, 앞차 위치 계산, 지도 그리기, 위치 찾기, 주차면까지 이동, ROS 브리지 설정, 실행 파일, RViz 화면 |
| tests/ | 배치·인양·진입·물리·센서 시험 |
| results/ | 시험 결과와 로그. previous/는 이전 결과 |
| [docs/](docs/README.md) | 총정리, [튜토리얼](docs/tutorial.md), 파트별 이론, [ROS](docs/ros-development.md)·[Gazebo](docs/gazebo-development.md)·[알고리즘](docs/algorithms.md) 개발 문서, [비전 개발 정리](docs/vision-progress.md), 화면 이미지와 과거 작업 기록. history/의 예전 경로는 참고용 |
| archive/ | 바탕화면 보관본에만 있는 정리 전 원본과 과거 백업 |

## 확인 및 재생성

```bash
python3 tests/validate.py
python3 tests/verify_lift.py
```

두 번째 시험은 별도 Gazebo 공간에서 실행되고 results/server.log와 results/driver.log를 갱신한다. 추가 시험은 `python3 tests/bench.py`, `python3 tests/fleet.py worlds/parking.sdf 100`, `bash tests/insertion.sh`로 실행한다.

아래 명령은 생성된 월드, 모델, CSV를 덮어쓴다. 수작업 수정이 있다면 먼저 별도 보관한다.

```bash
python3 scripts/build.py
python3 scripts/build_drive.py
python3 scripts/build_amr.py
python3 tests/validate.py
```

## Docker 공유 폴더

현재 gazebo-lab은 호스트의 `C:\Users\User\Desktop\AMR-PARKING`을 Ubuntu의 `/opt/amr-parking`에 읽기·쓰기 가능한 bind mount로 연결한다. 양쪽에서 같은 파일을 사용한다. 저장·이름 변경·삭제가 모두 반영되므로 중요한 작업은 별도 위치에 백업한다. 실행 중인 Gazebo의 모델 변경은 시뮬레이션을 다시 시작해야 보일 수 있다.

컨테이너를 정지했다가 다시 시작해도 연결은 유지된다. 컨테이너를 삭제하고 새로 만들 경우 기존 그래픽·장치 옵션과 함께 아래 옵션을 docker run에 다시 지정한다.

```powershell
--mount "type=bind,source=C:\Users\User\Desktop\AMR-PARKING,target=/opt/amr-parking" --workdir /opt/amr-parking
```

전환 전 컨테이너 gazebo-lab-before-bind-4be53abd322d는 정지 상태로 보관한다. 이전 컨테이너의 프로젝트 사본은 공유되지 않는다. 전환 직전 양쪽 실행 로그는 archive/before-bind-4be53abd322d/에 보존했다.
