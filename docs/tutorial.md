# 튜토리얼: 설치부터 차 옮기기까지

이 저장소를 처음 보는 사람이 설치부터 M 키로 차를 옮기는 것까지 따라 하는 문서다. 위에서부터 차례로 하면 된다. 명령이 나오면 한 상자씩 복사해 실행한다.

| 순서 | 내용 | 걸리는 시간 (어림) |
|---|---|---|
| [1](#1-준비물)~[3](#3-개발-환경-만들기) | Docker 설치, 내려받기, 환경 만들기 | 인터넷 속도에 따라 다름. 이미지가 약 4 GB |
| [4](#4-제대로-설치됐는지-확인하기) | 창 없이 확인 | 1분 |
| [5](#5-첫-실행-키보드로-운전하기) | 키보드로 운전 | 5분 |
| [6](#6-센서로-차-들어-올리기) | 센서로 진입하고 인양 | 10분 |
| [7](#7-주차면까지-스스로-가기) | 주차면까지 스스로 이동 | 10분 |
| [8](#8-한-번에-옮기기) | 한 번에 옮기기 | 10분 |

시뮬레이션은 CPU로 그려서 **실제 시간보다 느리게 움직인다.** 실제의 0.2~0.4배 정도이고 컴퓨터마다 다르다. 느린 것은 고장이 아니다.

## 1. 준비물

- **운영체제:** Ubuntu 24.04, 또는 Windows 11의 WSL2에 설치한 Ubuntu 24.04. 이 문서는 WSL2에서 확인했다. 일반 Ubuntu에서는 아직 시험하지 않았다.
- **메모리:** 센서를 켠 시뮬레이션 하나가 약 2 GB를 쓴다. 전체 8 GB 이상을 권한다.
- **디스크:** 10 GB 이상의 빈 공간

ROS 2나 Gazebo를 직접 설치할 필요는 없다. 모두 Docker 안에 들어간다.

Windows라면 먼저 PowerShell에서 Ubuntu를 설치하고, 그 뒤의 명령은 모두 **Ubuntu 터미널**에서 실행한다.

```powershell
wsl --install -d Ubuntu-24.04
```

## 2. Docker 설치하고 내려받기

이미 `docker run hello-world`가 되면 설치는 건너뛴다.

```bash
sudo apt update && sudo apt install -y docker.io git
```

`sudo` 없이 쓰도록 현재 사용자를 `docker` 그룹에 넣는다.

```bash
sudo usermod -aG docker $USER
```

**터미널을 닫고 다시 연다.** 그래도 권한 오류가 나면 로그아웃했다가 다시 로그인한다(WSL은 PowerShell에서 `wsl --shutdown` 후 다시 열기). 그다음 확인한다.

```bash
docker run --rm hello-world
```

`Hello from Docker!`가 나오면 된다. 이제 저장소를 받는다.

```bash
git clone https://github.com/kch29/SensorVision_AMR_Parking.git
```

```bash
cd SensorVision_AMR_Parking
```

WSL에서는 `/mnt/c/...`가 아니라 홈 폴더 아래에 받는 것이 빠르다.

## 3. 개발 환경 만들기

```bash
bash docker/run.sh
```

처음에는 이미지를 만드느라 오래 걸린다. `Ready. Enter it with:`가 나오면 끝이다. `gazebo-lab`이라는 컨테이너가 만들어지고, 지금 폴더가 그 안의 `/opt/amr-parking`에 연결된다. VS Code에서 파일을 고치면 컨테이너에도 바로 반영된다.

컨테이너 안으로 들어간다. **앞으로의 명령은 모두 이 안에서 실행한다.**

```bash
docker exec -it -w /opt/amr-parking gazebo-lab bash
```

컴퓨터를 껐다 켠 뒤에는 `docker start gazebo-lab`을 먼저 실행하고 위 명령으로 들어간다.

## 4. 제대로 설치됐는지 확인하기

창을 띄우지 않는 시험이다. 몇 초면 끝난다.

```bash
python3 tests/validate.py
```

```bash
python3 tests/job_cases.py
```

첫 명령은 월드마다 `checks passed`를, 둘째는 `PASS 21/21`을 보여주면 정상이다.

## 5. 첫 실행: 키보드로 운전하기

센서 없이 가장 가볍게 실행한다.

```bash
bash start.sh
```

Gazebo 창과 **AMR 01 | Ubuntu**라는 작은 조종 창이 뜬다. **조종 창을 클릭해야 키가 전달된다.**

![조종 창](images/tutorial/control-window.png)

1. 방향키로 움직여 본다. Space는 정지, C는 로봇을 따라 화면을 옮긴다.
2. 끝내려면 Gazebo 창을 닫는다. 조종 창도 함께 닫힌다.

로봇이 처음 바라보는 차가 **F1-A02**다. 이 차만 들 수 있고, 나머지 49대는 바닥에 고정된 모형이다.

## 6. 센서로 차 들어 올리기

```bash
bash start.sh drive sensors
```

이번에는 RViz 창도 뜬다. RViz는 **로봇이 센서로 본 것**을 보여준다. 앞차의 타이어에 초록색 상자가 겹쳐 보이면 차를 찾은 것이다.

방향키로 움직이지 않은 처음 위치에서 시작한다.

1. 조종 창을 클릭하고 **A를 계속 누른다.** LINE-UP → CHECK → ENTER를 거쳐 차 밑으로 들어간다. 1분 넘게 걸릴 수 있다.
2. `DONE`이 나오면 A를 놓는다. 차 중심에 선 것이다.
3. **I를 한 번** 누른다. 올라가다 180 mm에서 멈춰 무게를 재고, 이상이 없으면 끝까지 올린다. `CARRY`가 나오면 성공이다.
4. **↓**로 곧게 후진해 주차면에서 완전히 나온다. 그 전에 돌면 옆 차에 닿는다.
5. 멈춘 뒤 **K를 한 번** 눌러 내린다. 높이가 0 mm가 되면 ↓로 빠져나온다.

`REJECT`가 나오면 무게나 위치가 맞지 않아 스스로 내린 것이다. 다른 차 밑에서 I를 누르면 늘 이렇게 된다.

끝나면 Gazebo 창을 닫는다.

## 7. 주차면까지 스스로 가기

```bash
bash start.sh drive locate
```

이 모드에서는 RViz에 주차장 지도가 나온다. RViz를 닫을 때 저장할지 물으면 저장하지 않는다.

![RViz 지도](images/tutorial/rviz-map.png)

| 표시 | 뜻 |
|---|---|
| 파란 상자와 화살표 (`AMR`) | 로봇과 앞쪽 방향 |
| 빨간 점 | 라이다에 보이는 것. 벽과 기둥에 겹치면 위치가 맞는 것이다 |
| 주차면 안의 빨간 점 4개 | 주차된 차의 타이어 |
| 초록색 칸 | 마지막에 고른 주차면 |
| 주황색 칸 | 그 전에 고른 주차면. M 키에서 옮길 차가 된다 |

1. RViz 위쪽의 **Publish Point**를 누르고 `A07` 칸을 클릭한다. 칸과 갈 길이 초록색이 된다. 마우스 휠로 확대할 수 있다.
2. **조종 창을 클릭하고 G를 한 번** 누른다. 누르고 있지 않아도 된다.
3. 로봇이 통로 가운데로 후진한 뒤 돌아서 출발한다. 주차면 앞에 서면 `ARRIVED`가 나온다.

가는 동안 아무 키나 누르거나 조종 창을 클릭하면 멈춘다. G를 다시 누르면 이어서 간다.

## 8. 한 번에 옮기기

이제 이동, 진입, 인양, 운반, 하차를 한 번에 한다. A02의 차를 B02로 옮겨 본다. 7번에서 이어서 해도 된다.

1. **Publish Point**를 누르고 `A02`를 클릭한다. **옮길 차가 먼저다.**
2. **Publish Point**를 다시 누르고 `B02`를 클릭한다.
3. **A02가 주황색, B02가 초록색**인지 확인한다. 반대라면 두 칸을 순서대로 다시 클릭한다. 위 그림이 바로 순서가 반대로 된 예다.
4. 조종 창을 클릭하고 **M을 한 번** 누른다. 이름 옆에 (1/6)부터 (6/6)까지 단계가 나온다.
5. 차를 내려두고 빠져나와 `FINISHED`가 나오면 끝이다.

### 멈췄다면

| 표시 | 할 일 |
|---|---|
| 단계 표시가 사라지고 멈춤 | 키나 클릭으로 멈춘 것이다. M을 다시 누른다 |
| `HALT` | 리프트가 움직이다 멈췄다. 차 밑을 보고 K로 내린다. 올리던 중이었으면 `READY`가 나온 뒤 M |
| `NO-CAR` | 주황색 칸에 차가 없다. 두 칸을 다시 고른다 |
| `FULL` | 초록색 칸이 비어 있지 않다. 다른 빈 칸을 클릭하고 M |
| `REJECT` | 들 수 없는 차다. A02의 차를 고른다 |
| `LOST` | 위치를 놓쳤다. RViz의 **2D Pose Estimate**로 로봇 위치와 방향을 알려주고 다시 누른다 |
| `SLIP` | 차가 패드 위에서 움직였다. K로 내린다 |

모든 표시의 뜻은 [전체 README](../README.md#주차면까지-스스로-이동-g-키)에 있다.

## 9. 자동 시험 돌려보기

실제 시험은 창 없이 Gazebo를 띄우고 정답 좌표와 비교한다. 직접 켠 시뮬레이션은 먼저 끈다.

| 명령 | 확인하는 것 | 시간 (어림) |
|---|---|---|
| `python3 tests/align_cases.py` | 진입 제어 모의 주행. Gazebo 불필요 | 1분 |
| `python3 tests/route_cases.py` | 길과 이동 판단. Gazebo 불필요 | 1분 |
| `python3 tests/verify_sensors.py` | 센서값이 실제 위치와 맞는지 | 몇 분 |
| `python3 tests/verify_align.py` | 진입과 인양 | 10분 |
| `python3 tests/verify_locate.py` | 위치 찾기 | 7~11분 |
| `python3 tests/verify_route.py enter` | 주차면까지 이동하고 진입 | 몇 분 이상 |

`verify_*.py`를 여러 개 함께 돌리지 않는다. 메모리가 부족해지거나 서로의 신호를 들을 수 있다.

## 10. 자주 나오는 문제

| 증상 | 해결 |
|---|---|
| `permission denied ... docker.sock` | `docker` 그룹이 아직 적용되지 않았다. 터미널을 다시 열거나 다시 로그인한다 |
| `Cannot connect to the Docker daemon` | `sudo systemctl start docker` |
| `DISPLAY is not set` | 데스크톱이나 WSL의 터미널에서 실행한다. SSH로는 창이 뜨지 않는다 |
| 창이 안 뜨고 `could not connect to display` | 일반 Ubuntu라면 컨테이너 밖에서 `xhost +si:localuser:$USER`를 실행해 본다(시험하지 않은 방법) |
| `Close the running parking world first.` | 이미 시뮬레이션이 켜져 있다. 그 Gazebo 창을 닫는다 |
| 키를 눌러도 움직이지 않음 | 조종 창을 클릭했는지, Gazebo가 일시정지 상태가 아닌지 본다 |
| G를 누르면 `NO-MAP` | `locate` 모드가 아니다. `bash start.sh drive locate`로 실행한다 |
| 조종 창을 Esc로 닫음 | 컨테이너에 하나 더 들어가 `python3 scripts/keyboard.py` |
| 처음부터 다시 하고 싶음 | Gazebo를 닫고 `start.sh`를 다시 실행한다. 로봇과 차가 처음 자리로 돌아간다 |

## 다음에 볼 것

- 원리가 궁금하면 [총정리](README.md)와 파트별 이론
- 코드를 고치려면 [vision/README](../vision/README.md)의 "값을 바꿀 때"와 [ROS 개발 문서](ros-development.md)
- 주차장이나 로봇 모델을 바꾸려면 [Gazebo 개발 문서](gazebo-development.md)
