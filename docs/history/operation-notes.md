# AMR-PARKING 작업 기록과 수동 운전 안내

2026-12-16 기준. 작업 기준 폴더는 바탕화면 AMR-PARKING이며 HINT 안의 이전 사본과 구분한다.

## 방향키로 운전하기

1. Docker Desktop을 켜고 엔진이 준비될 때까지 기다린다. 다른 Gazebo 예제가 열려 있으면 먼저 닫는다.
2. 바탕화면 AMR-PARKING에서 Drive-AMR.cmd를 더블클릭한다. Start-AMR.cmd 메뉴가 열려 있으면 7을 눌러도 된다. 둘 중 한 방법만 쓴다.
3. Gazebo가 일시정지 상태이면 ▶를 누른다. AMR 01 / DRIVE 창을 클릭한 뒤 키보드 방향키를 누른다.
4. ↑ 전진, ↓ 후진, ← 제자리 좌회전, → 제자리 우회전. ↑와 ← 또는 →를 함께 누르면 곡선 주행한다.
5. 모든 방향키를 떼거나 Space를 누르면 감속한다. Esc로 수동 조종을 끝낸다. Gazebo 창을 클릭하면 정지하므로 다시 조종 창을 선택한다.

차량 아래에서는 ↓로 먼저 빠져나온다. 새로 배치했을 때 F1-A02 차량을 향하므로 처음에는 ↑를 짧게 누른 뒤 놓아 본다. 충돌 회피 기능이 없고 관찰 시점은 고정이다. 기존 월드의 AMR은 이전 위치를 유지한다. 초기 위치 복원이 필요하면 조종과 주차장 월드를 종료한 뒤 다시 실행한다. 자동 진입 메뉴 1과 후진 메뉴 2는 원래 차선에 정렬된 상태에서만 사용한다.

## 개발 현황

- 목표는 지정 주차면, 낮은 카메라 시점과 AMR 간 통신을 이용한 자동차 운반이다. 현재는 3단 리프트와 적재 주행 시험 단계다.
- Docker gazebo-lab, Ubuntu 24.04, Gazebo Harmonic, ROS 2 Jazzy. Intel 그래픽 충돌로 CPU 렌더링을 사용한다. docker run gazebo는 기본 도형 예제를 연다.
- 단층 주차장, 250면 중 50대 주차. 전체 물리는 Full-Physics.cmd, 방향키 운전은 Drive-AMR.cmd로 연다. bays.csv는 초기 좌표와 점유 상태다. 경량 월드에서 F1-A02 차량은 동적이다.
- Low-AMR 모델은 2.12 × 1.12 × 0.14 m, 120 kg이다. F1-A02의 중앙 통로 대표 지점은 정차 시 약 180 mm이며 140 mm 로봇과의 차이는 약 40 mm다. 가상 설계값이다.
- Low-AMR/Drive.ps1이 조종 창을 담당하고 drive.py가 Gazebo Transport /amr/cmd_vel로 빈 상태에서 ±1.50 m/s와 ±0.80 rad/s, 적재 시 ±0.80 m/s와 ±0.40 rad/s를 보낸다. 0.25초 이상 입력이 끊기면 제어기가 정지 명령을 보낸다.
- control.py의 자동 진입과 후진은 시뮬레이터 좌표를 사용한다. 이전 직선 시험에서 차량 중심까지 약 12 mm 차이로 정지했다. 자율 인식 성능을 뜻하지 않는다.
- 카메라 센서 기반 주행, 다중 AMR 협업은 아직 구현하지 않았다. 상세 구조는 README.md와 Low-AMR/README.md에서 확인한다.
2026-12-17 · Drive-AMR.cmd에서 A를 길게 눌러 정렬 → 놓고 I로 인양 → 적재 완료 후 방향키로 주행 → 정지 후 K로 하차한다. Low-AMR/README.md 참조.

## Docker 공유 폴더 (원래 Windows PC 기준)

2026-12-24에 전체 README에서 옮겼다. 처음 만든 PC에만 맞는 내용이며, 지금은 [docker/README](../../docker/README.md)의 방법을 쓴다.

현재 gazebo-lab은 호스트의 `C:\Users\User\Desktop\AMR-PARKING`을 Ubuntu의 `/opt/amr-parking`에 읽기·쓰기 가능한 bind mount로 연결한다. 양쪽에서 같은 파일을 사용한다. 저장·이름 변경·삭제가 모두 반영되므로 중요한 작업은 별도 위치에 백업한다. 실행 중인 Gazebo의 모델 변경은 시뮬레이션을 다시 시작해야 보일 수 있다.

컨테이너를 정지했다가 다시 시작해도 연결은 유지된다. 컨테이너를 삭제하고 새로 만들 경우 기존 그래픽·장치 옵션과 함께 아래 옵션을 docker run에 다시 지정한다.

```powershell
--mount "type=bind,source=C:\Users\User\Desktop\AMR-PARKING,target=/opt/amr-parking" --workdir /opt/amr-parking
```

전환 전 컨테이너 gazebo-lab-before-bind-4be53abd322d는 정지 상태로 보관한다. 이전 컨테이너의 프로젝트 사본은 공유되지 않는다. 전환 직전 양쪽 실행 로그는 archive/before-bind-4be53abd322d/에 보존했다.
