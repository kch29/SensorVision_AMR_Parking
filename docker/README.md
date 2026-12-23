# docker · 개발 환경

Gazebo, ROS 2와 필요한 패키지를 담은 컨테이너를 만든다. 누구나 같은 버전으로 실행하기 위한 것이다. Linux 또는 WSL에서 쓴다.

| 파일 | 내용 |
|---|---|
| [Dockerfile](Dockerfile) | 설치할 것의 목록. Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, RViz, slam_toolbox, AMCL |
| [run.sh](run.sh) | 이미지를 만들고 `gazebo-lab` 컨테이너를 켠다 |

## 처음 한 번

Docker가 설치된 컴퓨터의 프로젝트 폴더에서 실행한다. `gazebo-lab`이 이미 있으면 새로 만들지 않고 켜기만 한다.

```bash
bash docker/run.sh
```

## 들어가서 실행하기

```bash
docker exec -it -w /opt/amr-parking gazebo-lab bash
```

그다음 컨테이너 안에서 `bash start.sh drive sensors`처럼 실행한다. 컴퓨터를 껐다 켰다면 먼저 `docker start gazebo-lab`을 실행한다.

## 파일은 어디에 있나

프로젝트는 이미지에 복사되지 않는다. 컴퓨터의 프로젝트 폴더가 컨테이너의 `/opt/amr-parking`에 그대로 연결된다. VS Code에서 저장하면 컨테이너에도 바로 반영되고, 컨테이너를 지워도 프로젝트 파일은 남는다.

## 패키지를 추가할 때

1. 컨테이너 안에 직접 설치하지 말고 `Dockerfile`에 적는다. 그래야 다른 사람도 같은 환경을 쓴다.
2. 아래 명령으로 컨테이너를 지우고 새로 만든다. `run.sh`만 다시 실행하면 기존 컨테이너를 켤 뿐이라 바뀐 내용이 반영되지 않는다.

```bash
docker rm -f gazebo-lab
```

```bash
bash docker/run.sh
```

**주의:** `docker rm`은 연결된 프로젝트 폴더는 남기지만 컨테이너 안에 직접 설치하거나 저장한 것은 지운다. 이 Dockerfile로 만들지 않은 `gazebo-lab`을 쓰고 있다면, 그 안에만 있는 것이 없는지 먼저 확인한다.

## 알아둘 점

- 화면은 GPU 대신 CPU로 그린다. 어느 컴퓨터에서나 똑같이 동작하는 대신 느리다.
- `DISPLAY is not set`이 나오면 창을 띄울 화면이 연결되지 않은 것이다. 데스크톱이나 WSL의 터미널에서 실행한다.
- `permission denied`가 나오면 현재 사용자가 `docker` 그룹에 없는 것이다. 그룹에 추가한 뒤 다시 로그인한다.
