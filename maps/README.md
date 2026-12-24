# maps · 주차장 지도

벽과 기둥만 남긴 주차장 지도다. 주차된 차는 지웠으므로 차가 바뀌어도 그대로 쓴다. `bash start.sh drive locate`에서 로봇 위치를 찾을 때 사용한다.

![주차장 지도](car_park.png)

검정은 벽과 기둥, 흰색은 빈 공간, 회색은 지도를 그릴 때 라이다가 보지 못한 곳이다. 회색은 주로 주차된 차에 가린 곳이며 오류가 아니다.

## 파일

| 파일 | 내용 |
|---|---|
| [car_park.png](car_park.png) | 지도 그림. 1픽셀이 5 cm, 전체 약 86 × 96 m |
| [car_park.yaml](car_park.yaml) | 그림의 크기와 좌표. RViz나 다른 ROS 프로그램에서 쓴다 |
| [car_park_amcl.yaml](car_park_amcl.yaml) | 같은 그림을 AMCL에 맞게 반 칸(2.5 cm) 옮긴 좌표. 위치 찾기는 이 파일을 쓴다 |

두 yaml의 `origin`이 다른 것은 실수가 아니다. AMCL은 칸의 모서리를 중심으로 읽어서, 옮기지 않으면 위치가 늘 2.5 cm씩 치우친다.

좌표는 `data/bays.csv`와 같고 단위는 미터다. 그래서 주차면의 위치를 지도에서 그대로 쓸 수 있다.

## 정확도

실제 벽·기둥 위치와 비교해 95%가 55 mm 이내였고, 기둥 24개를 모두 찾았다. 자세한 결과는 [비전 개발 정리](../docs/vision-progress.md)에 있다.

## 다시 그리기

벽이나 기둥이 바뀌었을 때만 필요하다. 컨테이너 안의 프로젝트 폴더에서 실행한다. 20분쯤 걸리고, 합격한 지도만 저장해 **기존 지도를 덮어쓴다.**

```bash
source /opt/ros/jazzy/setup.bash && python3 tests/verify_map.py save
```

직접 운전해 그리는 방법은 [사용 설명서](../docs/manual.md#주차장-지도-그리기)에 있다. 그림이나 yaml을 손으로 고치면 다음에 그릴 때 사라진다.
