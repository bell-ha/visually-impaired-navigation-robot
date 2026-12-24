# setup — 리포 밖에 깔아야 하는 파일

로봇에서 실제로 쓰던 파일의 사본이다(2026-12-16). 리포를 새로 받았으면 아래 자리에 복사한다.

| 파일 | 놓을 곳 | 없으면 |
|---|---|---|
| `fastdds_no_shm.xml` | `~/.ros/fastdds_no_shm.xml` | 노드는 보이는데 데이터가 안 오는 고장이 다시 난다 |
| `99-ros2-udp-buffers.conf` | `/etc/sysctl.d/` (sudo, 그다음 `sudo sysctl --system`) | 지도(5MB) 같은 큰 메시지가 조각나 유실된다 |
| `bashrc.snippet` | `~/.bashrc` 끝에 붙임 | ROS 환경·DDS 설정이 안 잡힌다 |
| `../src/blind_nav_system/rviz/robot_view.rviz` | `~/robot_view.rviz` | 대시보드의 RViz 버튼이 빈 RViz 를 띄운다(동작은 함) |

```bash
cd ~/GitHub/visually-impaired-navigation-robot/setup
cp fastdds_no_shm.xml ~/.ros/
sudo cp 99-ros2-udp-buffers.conf /etc/sysctl.d/ && sudo sysctl --system
cat bashrc.snippet >> ~/.bashrc
cp ../src/blind_nav_system/rviz/robot_view.rviz ~/
```

전체 설치 순서와 그 밖의 준비물(Nav2 포크 · ffmpeg · Vosk 한국어 모델 · OCR-RCNN 모델 · API 키)은 통합 인수인계서 [docs/handover/SoNA_인수인계서.pdf](../docs/handover/SoNA_인수인계서.pdf)의 '처음 설치' 장(저장소 밖 준비물).
