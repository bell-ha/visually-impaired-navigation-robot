# 실행 매뉴얼 (RUNBOOK)

로봇 앞에서 바로 보는 문서. 모든 실행 명령어를 여기에 모았다.
처음 읽는 사람은 [HANDOVER.md](HANDOVER.md) 부터. 처음 설치(리포에 없는 것 받기)는 HANDOVER 2절과 [setup/](../setup/).
하드웨어 사양과 알려진 이슈는 [HARDWARE.md](HARDWARE.md), 숫자 · 설정값은 [FACTS.md](FACTS.md).

평소에는 **대시보드 하나만 띄운다.** 음성 인터페이스(`interface.py`) · 시각 보조(`vision_assistant.py`) · 주행 진단은 대시보드가 자식 프로세스로 띄우고,
엘리베이터 앱은 여정이 켜고 끈다. 따로 띄우는 것은 런치(대시보드 버튼으로도 됨)와 사람 추적뿐이다.
프로세스 사이 명령 경로는 [HANDOVER 4절](HANDOVER.md#4-실행-구조와-명령-경로).

| 순서 | 무엇 | 절 |
|---|---|---|
| 1 | 로봇 점검 · 홈 | 1 |
| 2 | 대시보드 | 3 |
| 3 | 런치 (대시보드 버튼 또는 터미널) | 4 |
| 4 | RViz 초기 위치 → 대시보드 현재 층 | 5 |
| 5 | 사람 추적 (보행 흐름 주행을 쓸 때만) | 6 |
| 6 | 목적지 → 출발 | 3 |
| 끝 | 종료 순서 | 8 |

---

## 0. 경로 약어

```bash
REPO=~/GitHub/visually-impaired-navigation-robot
PKG=$REPO/src/blind_nav_system
APP=$PKG/blind_nav_system
```

---

## 1. 로봇 점검 · 홈 (켤 때마다)

```bash
stretch_robot_battery_check.py
stretch_free_robot_process.py
stretch_robot_home.py
stretch_robot_stow.py      # 팔을 접어 둘 때 (선택)
```

대시보드 오른쪽 패널의 배터리 확인 · 프로세스 정리 · 홈 위치 버튼도 같은 일을 한다.

---

## 2. 가상환경 · `.env`

가상환경을 만드는 것은 설치 때 한 번이다([HANDOVER 2절](HANDOVER.md#2-처음-설치-새-로봇-또는-리포를-새로-받았을-때)). 평소에는 활성화만 한다.

```bash
source $PKG/venv/bin/activate

# 의존성이 바뀌었을 때만 (활성화 후)
pip install -r $PKG/requirements.txt
```

`.env` (필수) — `src/.env`
```
OPENAI_API_KEY=sk-...
```

---

## 3. 관제 대시보드

평소의 진입점이다. `interface.py --no-hw` · `vision_assistant.py` · `robot_diag_nav.py` 를 자식 프로세스로 띄우고, 손잡이 시리얼을 읽고, 엘리베이터 자동 여정을 관리한다.

```bash
source /opt/ros/humble/setup.bash
source $PKG/venv/bin/activate
cd $APP
python3 main.py
```

브라우저: `http://localhost:8080`, 현장(핫스팟)에서는 `http://<로봇IP>:8080`

| 화면 | 하는 일 |
|---|---|
| 안내 | 현재 층 선택 · 목적지 · 출발 · 확인(다음) · 취소 |
| 관제 로그 | 단계와 판정 기록 (주행 · 엘베 · 메인 · 인터페이스 필터) |
| 엘리베이터 화면 | 그리퍼 카메라 · 버튼 인식 · 누르기 |
| 보행 흐름 주행 | 사람 추적과 경유지 |
| 오른쪽 패널 | ROS2 Launch · RViz2 시작과 정지, 배터리 확인 · 프로세스 정리 · 홈 위치 |

- **현재 층을 고르지 않으면 엘리베이터 여정이 거부된다.** 여정이 정상 완료로 끝나지 않았으면 다음 여정 전에 다시 고른다.
- 화면의 정지는 **누르는 중인 팔을 멈추지 못한다.** 팔은 로봇의 런스톱 버튼으로만 멈춘다(누르면 팔이 떨어진다).
- 로봇이 연결되지 않은 상태에서는 상태 칸이 '연결 끊김'으로 나온다.

---

## 4. 런치 (네비게이션 스택)

**런치는 한 번 켜고 유지한다.** 잦은 재시작은 리얼센스를 얼린다. 대시보드의 ROS2 Launch 버튼도 같은 파일을 띄운다.

```bash
ros2 launch $PKG/launch/stretch_robot_process.launch.xml
```

포함 노드: `stretch_driver` · RPLidar · RealSense 2대(몸체 D435if · 그리퍼 D405) · `map_server` · AMCL · Nav2.
`people_tracker` 는 포함돼 있지 않다(6절).

`blind_nav_system` 은 ROS 패키지로 등록돼 있지 않으므로 `ros2 launch blind_nav_system ...` 형태로는 안 뜬다 — 파일 경로로 띄운다.

---

## 5. RViz2 — 초기 위치 · 현재 층

```bash
rviz2 -d ~/robot_view.rviz      # 대시보드의 RViz2 버튼과 같다. 설정 파일은 setup/README 대로 복사
```

1. RViz 에서 **2D Pose Estimate** 로 로봇 초기 위치를 지정한다. 여정은 초기 위치를 스스로 잡지 않는다.
2. 대시보드 안내 화면에서 **현재 층**을 고른다. 둘은 서로를 대신하지 못한다.

---

## 6. 사람 추적 (people_tracker)

보행 흐름 주행(접근자 회피 · 동행자 합류)을 쓸 때만 띄운다. 런치에 없고 대시보드도 띄우지 않는다.
발행자가 없으면 구독자는 조용히 아무것도 하지 않는다 — 대시보드의 보행 흐름 칸이 '미기동'이면 이것부터 본다.

```bash
cd $APP/people_tracker
./run.sh          # venv 활성화까지 스크립트가 한다
```

띄운 뒤 대시보드의 **보행 흐름 주행** 토글을 켠다.

발행 토픽
- `/people_tracker/markers` — RViz 시각화 (빨강 접근자 / 초록 동행자 / 파랑 미분류)
- `/people_tracker/people` — JSON (위치 · 속도 · 분류 · 거리 · depth_estimated)

---

## 7. 엘리베이터 앱 (:5000)

**평소에는 직접 띄우지 않는다.** 자동 여정이 필요할 때 켜고 끝나면 끈다(제어권 회수 → 정지 → 종료 순서).
직접 실행은 버튼 티칭 · 디버그 때만 한다. 이때 주행을 같이 돌리지 않는다(과부하로 센서가 밀린다).
이미 떠 있으면 여정이 그 프로세스를 다시 쓴다 — 디버그가 끝나면 끈다.

```bash
source /opt/ros/humble/setup.bash
source $PKG/venv/bin/activate
python3 $APP/elevator_button_press/main.py
```

브라우저: `http://localhost:5000` (자동으로 열림), 현장에서는 `http://<로봇IP>:5000`.
런치는 유지하고 이 앱만 재시작하면 된다.

---

## 8. 종료

1. **여정 종료** — 완료를 기다리거나 대시보드 안내 화면의 ✖ 취소. 엘리베이터 앱은 여정이 끈다. ④·⑥ 실패로 구조 모드(`_rescue_hold`)가 되면 엘리베이터 앱이 살아 있으므로, 로봇을 안전한 곳으로 옮긴 뒤 대시보드에서 직접 끈다.
2. **런치 정지** — 대시보드 오른쪽 패널의 ROS2 Launch 정지 (터미널로 띄웠으면 그 터미널에서 Ctrl+C).
3. **대시보드 종료** — `main.py` 터미널에서 Ctrl+C. 자기가 띄운 자식(`interface.py` · `vision_assistant.py` · `robot_diag_nav.py`)을 정리한다. 엘리베이터 앱은 건드리지 않는다.
4. **남은 프로세스 확인**

```bash
pgrep -af interface.py                       # 비어 있어야 한다
pgrep -af "vision_assistant|elevator_button_press|people_tracker"
kill <PID>                                   # 남아 있으면 PID 를 보고 하나씩
```

`interface.py` 가 남아 있으면 다음 대시보드가 하나를 더 띄워 Nav2 에 목표를 보내는 쪽이 둘이 된다. 사람 추적은 그 터미널에서 Ctrl+C.

---

## 9. 디버그 전용 단독 실행

평소에는 대시보드가 띄운다. **대시보드가 떠 있는 동안 따로 띄우지 않는다.**

```bash
source /opt/ros/humble/setup.bash
source $PKG/venv/bin/activate
cd $APP

# 음성 인터페이스 단독 — 손잡이 시리얼을 직접 읽는다(--hw-port 기본값 = 대시보드 SERIAL_PORT 와 같은 경로)
python3 interface.py

# 시각 보조 단독 — Enter 키를 누르면 몸체 카메라로 전방을 분석해 음성으로 안내
python3 vision_assistant.py
```

---

## 10. 엘리베이터 캐빈 매핑

**런치는 켜둔 채로 둔다.** AMCL이 살아 있어야 앵커를 얻는다.
`cabin_capture.py`는 `cmd_vel`을 발행하지 않는다 — 이동은 100% 사람(게임패드)이 한다.

```bash
# 게임패드
ros2 run joy joy_node
ros2 run teleop_twist_joy teleop_node \
    --ros-args --params-file <xbox.config.yaml> \
    -r /cmd_vel:=/stretch/cmd_vel

# 캡처 (기록 전용)
cd $APP/cabin_mapping
python3 cabin_capture.py

# 렌더 (오프라인, 몇 번이든 재실행 가능)
python3 cabin_render.py
```

---

## 11. 진단 · 디버그 도구

| 명령 | 용도 |
|---|---|
| `python3 $APP/tools/journey_report.py` | 여정 블랙박스 판독 — 최신 1건, `--all` 이면 전체 표 |
| `python3 $APP/tools/press_lit_report.py` | 누르기 점등 집계 |
| `python3 $APP/robot_diag.py` | 로봇 상태 진단 |
| `python3 $APP/robot_diag_nav.py` | 주행 관련 진단 (`/rosout` 실패 이력). 평소에는 대시보드가 띄운다 |
| `python3 $APP/tools/audio_web_test.py` | 오디오 진단 웹 툴 (마이크 레벨 · 스피커 440Hz) |
| `python3 $APP/tools/mouse_teleop.py` | 마우스 텔레오퍼레이션 (스크롤 전후진 · 버튼 회전) |
| `python3 $APP/tools/armleft.py` | 팔 · 리프트 제어 |
| `python3 $APP/tools/run_test_panels.py` | 엘리베이터 버튼 패널 배치 추론 · 결과 이미지 저장 |
| `python3 $APP/tools/hardware/input.py` | 아두이노 시리얼 읽기 · 시각화 (대시보드가 같은 포트를 읽고 있으면 끄고 쓴다) |
| `python3 $APP/tools/hardware/input_bridge.py` | 압력 센서 → Python 브릿지 |

---

## 12. 설정 파일

| 파일 | 내용 |
|---|---|
| `$PKG/config/location.yaml` | 목적지 이름 → Nav2 좌표 매핑(호실 111곳 + 엘리베이터 3항목). 코드가 읽는 설정은 이 파일 하나다(옛 목적지 표는 git 기록에만 있다 — docs/HANDOVER.md '정리하며 지운 것') |
| `$PKG/maps/*.pgm` + `*.yaml` | 층별 지도 `floor1`~`floor5` (2026-11-11부터, floor5 좌표계로 통일) · `itrc` (시연장) |
| `$APP/elevator_button_press/scene_targets.yaml` | 문 앞 · 캐빈 좌표 목표 |
| `$APP/elevator_button_press/button_layout.json` | 버튼 패널 배치 |
| `$APP/elevator_button_press/aim_trim.json` | 조준 보정값 |
| `~/.ros/fastdds_no_shm.xml` | FastDDS SHM 비활성 (UDP 강제). 사본은 `setup/` |

---

## 13. 자주 겪는 문제

| 증상 | 조치 |
|---|---|
| 엘리베이터 여정이 거부됨 | 대시보드에서 현재 층 선택 (층 미확정) |
| 보행 흐름 주행이 '미기동' | `people_tracker/run.sh` 실행 후 토글 (6절) |
| 주행 중인데 바퀴가 안 돎 | 드라이버가 position 모드에 남음 — navigation 모드로 전환 (`ros2 service call /switch_to_navigation_mode std_srvs/srv/Trigger`) |
| 음성 인터페이스가 둘 이상 | `interface.py` 를 따로 띄우지 않는다(대시보드가 띄움). 남은 것은 8절대로 확인 |
| '목적지 도착 실패' 표시 | 주행 실패와 다르다. 여정 기록의 종료 원인(`run_end.exit_cause`)부터 본다 |
| 카메라가 USB에서 사라짐 | 웜 리부트 무효. **종료 후 메인 전원 30초 차단(콜드 리셋)** |
| 리얼센스가 얼음 | 런치 재시작을 줄이고 **앱만** 재시작 |
| 몸체와 그리퍼 카메라가 뒤바뀜 | 런치에서 `serial_no` 고정 확인 ([HARDWARE.md](HARDWARE.md)) |
| 유령 참가자 노드 | `~/.ros/fastdds_no_shm.xml` 적용 확인 (사본 `setup/`) |
| 배터리 `pct` NaN | voltage 기준으로 판단 |
| 주행 중 잦은 멈춤 | 주행과 엘리베이터 앱을 동시에 돌리고 있지 않은지, 뎁스 포인트클라우드 UDP 부하(transform 캐시 드롭) 확인 |
| 아두이노 포트 인식 실패 | 대시보드 `main.py` 의 `SERIAL_PORT` — `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0` |

---

## 14. 관련 문서

- [HANDOVER.md](HANDOVER.md) — 처음 읽을 문서 · 실행 구조 · 열린 결함 Top 10 · 하지 말 것
- [FACTS.md](FACTS.md) — 숫자 · 설정값 원장
- [HARDWARE.md](HARDWARE.md) — 하드웨어 사양 · 카메라 시리얼 · 물리 제약
- [NAVIGATION.md](NAVIGATION.md) — Navigation & SLAM 가이드
- [../src/blind_nav_system/blind_nav_system/elevator_button_press/README.md](../src/blind_nav_system/blind_nav_system/elevator_button_press/README.md)
- [../src/blind_nav_system/blind_nav_system/people_tracker/README.md](../src/blind_nav_system/blind_nav_system/people_tracker/README.md)
- [../src/blind_nav_system/blind_nav_system/cabin_mapping/README.md](../src/blind_nav_system/blind_nav_system/cabin_mapping/README.md)
- [../src/blind_nav_system/blind_nav_system/interface-spec.md](../src/blind_nav_system/blind_nav_system/interface-spec.md)
