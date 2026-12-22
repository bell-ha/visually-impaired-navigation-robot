# 인수인계 (HANDOVER)

이 프로젝트를 이어받는 사람을 위한 문서다. 2026-12-22 기준.
처음 한 번 끝까지 읽고, 그다음부터는 [RUNBOOK](RUNBOOK.md)을 옆에 두고 쓴다.
숫자와 설정값은 [FACTS](FACTS.md)(코드와 대조한 원장)를 따른다. 문서끼리 숫자가 다르면 FACTS 가 맞다.

---

## 1. 한 장 요약

- **무엇** — Hello Robot Stretch SE3 위에서 시각장애인을 손잡이로 안내하고, 엘리베이터 버튼을 팔로 눌러 층을 옮기는 시스템.
- **어디까지** — 자동 여정 62회 중 도착 안내까지 간 것 2회. 엘리베이터를 거친 것은 11/13(3층→5층) 1회, 11/18 은 같은 층 주행이다.
  여정 기록 이전인 8/13 에 1층→5층 504호 전 구간을 이은 영상이 있다(README). 대부분은 개발 중 시험 주행이었다.
- **무엇으로** — 파이썬 프로세스 셋(대시보드 `:8080` · 엘리베이터 앱 `:5000` · 음성 인터페이스) + ROS2 Humble Nav2.
  colcon 패키지가 **아니다**. `python3` 로 직접 실행한다. 평소에는 대시보드 하나만 띄우면 나머지는 대시보드와 여정이 띄운다.
- **로봇 쪽 설정** — Nav2 파라미터는 이 리포가 아니라 포크 [bell-ha/stretch_ros2](https://github.com/bell-ha/stretch_ros2) 의 `bell-ha/human-nav` 브랜치에 있다.
- **기술 보고서** — [docs/report/](report/) (작성 중).

---

## 2. 처음 설치 (새 로봇, 또는 리포를 새로 받았을 때)

### 경로는 바꾸지 않는다

코드 여러 곳이 아래 절대경로를 그대로 쓴다. Stretch 의 기본 사용자 `hello-robot` 과 이 위치를 지키면 고칠 것이 없다.

| 경로 | 쓰는 곳 |
|---|---|
| `/home/hello-robot/GitHub/visually-impaired-navigation-robot` | 런치 파일의 지도 경로, 대시보드의 런치 버튼, `interface.py` 의 `.env` 경로 |
| `/home/hello-robot/ament_ws/src/stretch_ros2` | 런치 파일의 Nav2 파라미터, `navigation_client.py` 의 BT xml, `main.py` 의 파라미터 읽기 |

다른 위치에 두려면 `git grep -n /home/hello-robot -- '*.py' '*.xml'` 로 나오는 줄을 전부 고쳐야 한다(2026-12-22 기준 6개 파일 13줄 — 런치 파일 3, 대시보드 `main.py` 5, `interface.py` · `navigation_client.py` · `tools/ablation.py`(2줄) · `snapshots/vlm_mapping/grasp_offset.py`).

### 리포에 없어서 따로 받아야 하는 것

| # | 무엇 | 하는 법 |
|---|---|---|
| 1 | 이 리포 | `git clone git@github.com:bell-ha/visually-impaired-navigation-robot.git ~/GitHub/visually-impaired-navigation-robot` |
| 2 | Nav2 설정 포크 | Hello Robot 기본 설치의 `~/ament_ws/src/stretch_ros2` 를 포크로 바꾼다 — `git remote add mine git@github.com:bell-ha/stretch_ros2.git && git fetch mine && git checkout -b bell-ha/human-nav mine/bell-ha/human-nav`, 그다음 `cd ~/ament_ws && colcon build` |
| 3 | 시스템 설정 4개 | [`setup/`](../setup/) 의 README 대로 복사 (DDS 공유메모리 끄기 · UDP 버퍼 · bashrc · RViz 설정) |
| 4 | 파이썬 가상환경 | `cd src/blind_nav_system && python3 -m venv --system-site-packages venv && source venv/bin/activate && pip install -r requirements.txt` |
| 5 | OpenAI 키 | `src/.env` 에 `OPENAI_API_KEY=...` 한 줄. **커밋 금지**(.gitignore 에 있음) |
| 6 | 버튼 인식 모델 OCR-RCNN v2 | `cd src/blind_nav_system/blind_nav_system/elevator_button_press && git clone https://github.com/zhudelong/ocr-rcnn-v2.git` → 그 리포 README 의 [model 링크](https://drive.google.com/file/d/1FVXI-G-EsCrkKbknhHL-9Y1pBshY7JCv/view?usp=sharing)를 받아 풀고, `detection_graph_640x480.pb` · `ocr_graph.pb` 를 `ocr-rcnn-v2/src/button_recognition/scripts/ocr_rcnn_lib/frozen_model/` 에 둔다 |

그 밖에 리포 밖에서 깔 것:

| 무엇 | 하는 법 · 쓰는 곳 |
|---|---|
| ffmpeg | `sudo apt install ffmpeg` — 음성 합성 결과 변환(`interface.py` · `vision_assistant.py`) |
| Vosk 한국어 모델 | `vosk-model-small-ko-0.22` 를 받아 `~/.cache/vosk/vosk-model-small-ko-0.22` 에 푼다 — 오프라인 음성 인식(`interface.py`) |
| RViz 설정 | `~/robot_view.rviz` — setup/README 대로 복사(위 3번에 포함) |
| 사람 추적 모델 `yolov8n.pt` | `people_tracker/` 에서 실행하면 ultralytics 가 첫 실행 때 받는다(인터넷 필요). 리포의 `yolov8n.pt` 두 개는 쓰이지 않는다(아래 미사용 표) |

- `requirements.txt` 에는 `scipy` · `flask-socketio` 를 추가했다. 목록에 있지만 코드가 import 하지 않는 것(`open3d` · `typing_extensions` · `gdown` · `imageio`)도 있다 — 지우지 않았다.
- `ocr-rcnn-v2/` 는 `elevator_button_press/` 안에 clone 하는 별도 저장소다. `.gitignore` 에 있어 `git status` 에는 안 나온다. 이 리포에 커밋하지 않는다.

### 다른 Stretch 로 옮길 때만

이 로봇(`stretch-se3-3145`)에 묶인 값이다. 다른 기체면 바꾼다.

- 카메라 시리얼 2개 — `src/blind_nav_system/launch/stretch_robot_process.launch.xml` 의 `serial_no` (몸체 D435if · 그리퍼 D405). 확인은 `rs-enumerate-devices -s`. 자세한 것은 [HARDWARE](HARDWARE.md).
- 손잡이 아두이노 포트 — 대시보드 `main.py` 의 `SERIAL_PORT` (`/dev/serial/by-id/usb-FTDI_..._A5069RR4-...`). 손잡이 시리얼은 대시보드가 읽는다. `interface.py` 에도 같은 기본값(`--hw-port`)이 있지만 대시보드가 `--no-hw` 로 띄우므로 쓰이지 않는다.
- 버튼 높이표·조준 보정 — `elevator_button_press/main.py` 의 층별 높이표, `aim_trim.json`. 건물이 바뀌면 다시 잰다.
- 지도·좌표 — `maps/floor1~5`, `config/location.yaml`. 건물이 바뀌면 새로 만든다([NAVIGATION](NAVIGATION.md)).

---

## 3. 폴더 구조

```
visually-impaired-navigation-robot/
├── README.md                 프로젝트 소개 · 한계 · 문서 목록
├── docs/                     설계(DESIGN) · 실행(RUNBOOK) · 하드웨어 · 지도 · 사실 원장(FACTS) · 이 문서
│   ├── report/               기술 보고서 (작성 중)
│   ├── journal/              날짜별 실기 기록 · 보류 목록 · 버튼 높이표
│   ├── measurements/         줄자 실측 사진
│   └── figures/ images/      README 그림
├── setup/                    리포 밖에 깔아야 하는 시스템 설정 사본
├── src/
│   ├── .env                  (git 에 없음) OpenAI 키
│   ├── urdf/                 사용자 안전 영역 xacro
│   └── blind_nav_system/
│       ├── launch/           전체 기동 런치 (드라이버 · 라이다 · 카메라 2대 · AMCL · Nav2)
│       ├── maps/             층별 지도 floor1~5 (+ itrc 시연장)
│       ├── config/           location.yaml (목적지 좌표 — 호실 111곳, 코드가 읽는 유일한 설정) · 지도 작성용 설정
│       ├── rviz/             RViz 설정
│       ├── requirements.txt
│       └── blind_nav_system/          ← 실제 코드
│           ├── main.py                대시보드 :8080 · 자동 여정 오케스트레이터
│           ├── interface.py           음성 · 상태 기계 · Nav2 클라이언트 (main.py 가 띄움)
│           ├── vision_assistant.py    버튼 2 주변 설명 (main.py 가 띄움)
│           ├── robot_diag*.py         진단 기록 (robot_diag_nav.py 는 main.py 가 띄움)
│           ├── navigation_client.py   Nav2 래퍼
│           ├── navigation_modifier.py 사람 회피 경유지
│           ├── journey_log.py         여정 블랙박스 (~/.ros/journey)
│           ├── elevator_button_press/ 엘리베이터 앱 :5000 — 버튼 인식 · 정렬 · 누르기 · 씬 ①~⑥
│           ├── people_tracker/        사람 추적 (별도 프로세스, run.sh)
│           ├── cabin_mapping/         캐빈 지도 캡처 도구
│           ├── obstacle_pusher/       장애물 밀기 — 인터뷰 후 폐기, 코드만 남김
│           ├── tools/                 진단 · 분석 스크립트 (press_lit_report, journey_report, floor_points, map_align 등)
│           ├── web/                   대시보드 화면
│           └── snapshots/             버튼 사진 · 누르기 전후 사진 (분석 원자료)
├── model/                    손잡이 3D 출력 파일 (stl · 3mf)
├── files/                    참고 논문 · 발표 자료 · 인터뷰 · 영상
└── .claude/                  결함 목록(FINDINGS) · 설계 결정(DECISIONS) · AI 작업 규칙
```

코드는 세 파일에 몰려 있다(12/17 기준 줄 수): 엘리베이터 앱 `elevator_button_press/main.py` 8,505 · 대시보드 `main.py` 6,853 · `interface.py` 2,276.
처음 읽을 자리는 여정 흐름 `main.py` 의 `_auto_run`, 상태 전이 `interface.py` 의 `_handle_button` · `_handle_pull`, 엘리베이터 여섯 단계는 엘리베이터 앱의 씬 처리(`SCENE_MOVES` 근처)다.

### 미사용 · 폐기 코드

이번 정리에서 옮기거나 지우지 않았다. 손댈 때 참고한다.

| 무엇 | 상태 |
|---|---|
| `obstacle_pusher/` | 장애물 밀기 — 인터뷰 후 폐기. 아무도 import 하지 않는다. 다만 대시보드 `main.py` 의 `/obstacle_pusher/*` 구독(879-880줄), `/toggle_obstacle_push` 라우트(2087줄), `navigation_client.py` 의 `_obstacle_cb` 연결은 남아 있다 |
| `src/blind_nav_system/yolov8n.pt` | `obstacle_pusher/yolov8n.pt` 와 같은 파일. 코드 참조 0(정황) — 사람 추적은 `people_tracker/` 에서 따로 받는다 |
| `tools/hardware/` 시험 도구 (`input.py` · `input_bridge.py` · `web_test.py` 등) | RUNBOOK 에만 언급. 여정 코드는 쓰지 않는다 |
| `config/location_itrc.yaml` · `config/itrc.txt` · `maps/itrc.*` | 시연장용. 코드 참조 0 |
| `src/urdf/human_safety_zone.xacro` | Nav2 포크에 복사해 쓴다(정황). 이 리포의 코드는 읽지 않는다 |

### 정리하며 지운 것 (2026-12-22)

코드가 읽지 않는 것만 지웠다. 필요하면 git 기록에서 되살린다: `git checkout b831596 -- <경로>`

| 경로 | 무엇 |
|---|---|
| `archive/` | 지난 백업 — 7/24 Nav2 파라미터 편집 전후 사본과 그날 미커밋 대시보드(`backups-20260724/`), 7/15 두 번 누르기 성공 시점 엘리베이터 앱, 층별 좌표 도입(11/11) 이전 목적지 표 2개 |
| `tools/hardware/test.py` | 어디서도 참조하지 않던 임시 시험 스크립트 |

---

## 4. 실행 구조와 명령 경로

대시보드가 중심이다. 평소에는 대시보드만 띄운다. `interface.py` 를 따로 띄우면 Nav2 에 목표를 보내는 쪽이 둘이 된다.

```
손잡이 아두이노 ──시리얼──▶ 대시보드 main.py :8080   (버튼 · 당김 판정, 자동 여정)
                               │  자식 프로세스로 띄우고 stdin 한 줄 명령으로 전달
                               │  (/goto <호실>, /button, /pull, /vision)
                               ├──▶ interface.py --no-hw     음성 · 상태 기계 · Nav2 클라이언트
                               ├──▶ vision_assistant.py      버튼 2 주변 설명
                               └──▶ robot_diag_nav.py        주행 진단 기록
interface.py ──HTTP──▶ 대시보드   /auto_cancel · /auto_pause · /auto_confirm · /auto_resume
대시보드 ──HTTP──▶ 엘리베이터 앱 :5000   여정이 필요할 때 켜고, 끝나면 끈다
```

바퀴와 팔은 모두 ROS 를 거친다.

| 무엇 | 경로 |
|---|---|
| 주행 | `interface.py` 안 `NavigationClient` → Nav2 `NavigateToPose` / `NavigateThroughPoses` → `/cmd_vel` → `/stretch/cmd_vel`(리맵) → `stretch_driver` |
| 엘리베이터 구간 바퀴 | 엘리베이터 앱이 `/stretch/cmd_vel` 에 Twist 를 직접 보낸다(odom 폐루프, `/scan` 으로 여유 확인) |
| 팔 · 리프트 | `/stretch_controller/follow_joint_trajectory` 액션. 팔을 쓰면 드라이버가 position 모드가 되어 바퀴 명령을 거부한다 — 주행 전 대시보드가 `/switch_to_navigation_mode` 를 부른다 |
| 사람 추적 | `people_tracker/run.sh` 를 따로 띄운다 → `/people_tracker/people` |
| 런치 | 드라이버 · 라이다 · 카메라 2대 · AMCL · Nav2 |

`cmd_vel` 을 보내는 쪽이 8~9개인데 먹스(twist_mux)가 없다. 동시에 보내면 마지막 명령이 이긴다.
그래서 단계마다 제어권 플래그로 한쪽만 보내게 하고(FINDINGS #50), 주행과 엘리베이터 앱을 동시에 돌리지 않는다.
대시보드 화면의 탭 · 버튼은 [RUNBOOK 3절](RUNBOOK.md#3-관제-대시보드).

---

## 5. 매번 실행하는 순서

명령은 [RUNBOOK](RUNBOOK.md) 에 있다. 순서만 적는다.

1. 로봇 점검 · 홈 (켤 때마다)
2. 대시보드 `main.py` 실행 → 브라우저 `http://<로봇IP>:8080`. 음성 인터페이스 · 시각 보조 · 주행 진단은 대시보드가 띄운다
3. 대시보드에서 **런치** 기동 (또는 터미널에서 런치 파일 실행)
4. RViz 에서 **2D Pose Estimate** 로 초기 위치 — 여정은 초기 위치를 스스로 잡지 않는다
5. 대시보드에서 **현재 층 선택** — 안 하면 엘리베이터 여정이 거부된다
6. (보행 흐름 주행을 쓸 때만) `people_tracker/run.sh` 를 따로 띄우고 대시보드에서 켠다
7. 목적지 선택 → 출발. 엘리베이터 앱은 여정이 켜고 끈다

4와 5는 서로를 대신하지 못한다. 둘 다 한다.

**끌 때:** 여정 종료(완료 또는 대시보드 ✖ 취소) → 대시보드에서 런치 정지 → `main.py` 를 Ctrl+C → 남은 프로세스 확인(`pgrep -af interface.py`).
대시보드는 Ctrl+C 때 자기가 띄운 자식을 정리하지만 엘리베이터 앱은 건드리지 않는다(여정이 끈다). ④·⑥ 실패로 구조 모드(`_rescue_hold`)가 되면 엘리베이터 앱이 살아 있으므로, 로봇을 안전한 곳으로 옮긴 뒤 대시보드에서 직접 끈다. 명령은 [RUNBOOK 8절](RUNBOOK.md#8-종료).

---

## 6. 지금 상태 (2026-12-22)

### 실적

자동 여정 62회 (`~/.ros/journey/*.jsonl`, `tools/journey_report.py`).

| 끝난 곳 | 회 | 비고 |
|---|---|---|
| 도착 안내 | 2 | 둘 다 504호. 엘베를 거친 것은 11/13(3→5층) 1회, 11/18 은 같은 층 |
| 탑승지점까지 주행(엘리베이터 전) | 17 | 11/18 이후 7회 중 0회 |
| 목적지 주행 | 12 | **전부 사람이 대시보드에서 끊음.** 엘베를 잘 통과해서 끊은 회차와 층 이동이 안 돼서 포기한 회차가 섞여 있다 — 로그로는 못 가른다 |
| ① 호출 버튼 | 10 | |
| ⑤ 층 버튼 | 7 | |
| ② 문 앞 정렬 | 5 | |
| 하차 뒤 주행 시작 전 | 4 | Nav2 파라미터 복원 실패로 주행 거부. 11/18 이후 0회 |
| 캐빈 안 이동 중 | 2 | |
| ⑥ 하차 | 1 | |
| 기록 없음 | 2 | run_end 가 없다(도중 종료) |

하차 이후 단계까지 간 것은 18회다(같은 층 여정 일부 포함). 내린 것을 확인하고 끈 경우가 많았다.
메시지 "목적지 도착 실패" 를 주행 실패로 읽지 말 것. `run_end.exit_cause.kind` 와 `ev=human` 레코드를 먼저 본다.

### 실기에서 아직 안 돌려본 변경

- **누르기 재시도** (`6941371`, 12/01) — 버튼 불이 안 켜지면 같은 자리에서 한 번 더 누른다(①·⑤ 모두). 재시도도 실패하면 묻지 않고 진행한다. 그 뒤 여정 0회.
  엘베앱과 대시보드를 **둘 다** 재시작해야 적용된다.
- **주행 중 버튼 1 = 일시정지** (`728970d`, 11/18) — 실기 미확인.

### 알고 있는 문제 (안 고침)

| 문제 | 어디 | 메모 |
|---|---|---|
| 픽셀↔거리 환산 상수 420 (광학 실측 325.7, 29% 과대) | 엘베앱 이동 계산 | 정렬 루프가 이 값에 맞춰 돌고 있어 바꾸면 동작이 바뀐다. 여정을 모은 뒤에 |
| ⑥ 하차 회전 클램프 22° (`SCENE_CLAMP_TURN_DEG_BY_SCENE`) 에 걸려 좌표 하차가 거부되는 일이 있다 | 엘베앱 | 거부되면 고정 187.5 cm 후진으로 폴백. 여정을 더 모은 뒤에 |
| 반복 예산 4회 (`SCENE_MAX_ITERS`) | 엘베앱 씬 공용 루프 | 6으로 올리는 안을 미뤄둠 |
| 승강장 누르기 13/21회만 점등 | — | 같은 버튼·높이에서도 갈린다. 원인 미확정, 재시도로 대응 |
| 캐빈 진입 187.5 cm 를 문 닫히기 전에 못 끝낼 때가 있다 | 엘베앱 ④ | 사람이 열림 버튼을 눌러 줘야 할 때가 있다 |

### 다음 사람이 꼭 알아야 할 열린 결함 Top 10

[FINDINGS](../.claude/FINDINGS.md) 와 12/22 코드 감사(verifier)에서 물리 안전 · 조용한 실패 위주로 골랐다. **이번 정리에서는 코드로 고치지 않았다(로봇 미연결).** 고친 뒤에는 각 행의 실기 시험으로 확인한다.
FINDINGS 표는 246행(L · F11 포함, 마지막 번호 #246)이다. FINDINGS 머리말의 자동 집계로 닫힘 약 75건, 열림 · 대기 약 170건 — 상태 칸 문자열로 센 추정치다.
상태 칸은 9/23 뒤 대부분 갱신되지 않았다. 12/22에 일부만 코드로 재확인했으므로(#6 지도 전환 실패, #12 대시보드 종료 시 자식 정리 등 — FINDINGS 머리말 목록), 나머지는 코드에서 이미 고친 것이 '대기'로 남아 있을 수 있다. 12/22 감사에서 새로 찾은 다섯 건은 FINDINGS #242~#246 으로 올렸다.
파일 경로는 `src/blind_nav_system/blind_nav_system/` 기준, 줄 번호는 12/22 코드 기준이다.

| # | FINDINGS | 무엇이 일어나나 | 관련 파일 | 실기 시험 |
|---|---|---|---|---|
| 1 | 🔴 #242 | ④ 탑승 전진(187.5 cm) 중 당김 · ✖ 취소를 해도 엘리베이터 앱에 `/step_stop` 을 보내지 않는다. 안무가 계속 전진하는데 음성은 "다 타지 못했습니다". ⑥ 하차와 캐빈 안 취소는 `/step_stop` 을 먼저 보낸다 | `main.py:5215-5239` (비교 4296 · 4524) | 빈 복도에서 ④ 전진 중 당김 → `/odom` 이 계속 늘어나는지 |
| 2 | 🔴 #2 | Nav2 가 목표 수락을 알리기 전에 멈추면 취소가 나가지 않는다(`cleanup()` 이 `goal_handle` 이 있을 때만 취소). 목표가 주인 없이 계속 주행한다 | `navigation_client.py:560-574`, `interface.py:1043-1059` | 출발 직후 1초 안에 당김 → 로봇이 출발하는지, Nav2 목표가 살아 있는지 |
| 3 | 🔴 #243 (#44 연관) | 당김은 `_write("iface", "/pull")` 한 줄뿐이고 반환값을 안 본다. `interface.py` 가 죽어 있으면 당김이 아무것도 멈추지 못하는데 로그에는 "당김 감지"가 찍힌다 | `main.py:6766` | 로봇을 세워 둔 채 `interface.py` 를 kill → 당김 → 로그와 여정 상태 확인 |
| 4 | 🔴 #43 | 시리얼 읽기 중 예외가 나면 읽기 스레드가 끝나고 다시 붙지 않는다. 여정 중에도 음성 통보가 없다 → 당김을 영구히 잃는다 | `main.py:6735-6777` | 대시보드 기동 뒤 손잡이 USB 를 뽑았다 다시 꽂기 → 버튼 · 당김 이벤트가 돌아오는지 |
| 5 | 🟠 #244 | 주행 중 당김 → "일시정지되었습니다. 문제가 있으신가요?" 라고 묻고 마이크를 열지만, `/auto_cancel` 이 기본으로 `/cancel` 을 되돌려 보내 곧바로 LOCKED 가 된다. 묻고 안 듣고, 문구도 실제(취소)와 다르다 | `interface.py:1809-1816`, `main.py:5948-5955` | 같은 층 주행 중 당김 → 질문 뒤 대답이 무시되고 LOCKED 로 가는지 |
| 6 | 🟠 #245 | 같은 층 여정에서 도착 대기가 시간초과로 끝나도 Nav2 목표를 취소하지 않는다(`_nav_release_wheels` 누락) | `main.py:5040` | 목표 앞을 막아 시간초과를 유도 → '도착 실패' 뒤에도 로봇이 움직이는지 |
| 7 | 🟠 #246 | 시각 보조의 gTTS 가 실패하면(오프라인) `UnboundLocalError` 로 프로세스가 죽는다 → 버튼 2 먹통 | `vision_assistant.py:164-208, 228` | 네트워크를 끊고 버튼 2 → `pgrep -af vision_assistant` 로 살아 있는지 |
| 8 | 🟠 #45 | `_say` 가 동기 재생이라 안내를 말하는 동안 당김이 밀린다(출발 안내 중 약 3초). NAV 가 아니면 "안내를 멈췄습니다"를 다 말한 뒤에 여정 취소를 보낸다 | `interface.py:1324-1331, 1540-1554, 1809-1816` | 출발 안내가 나오는 중 당김 → 당김 시각과 정지 시각의 차이(블랙박스) |
| 9 | 🟠 #46 (#11 · #12 일부 해결) | 대시보드가 SIGKILL · OOM 으로 죽으면 `robot_diag_nav.py` 가 고아로 남는다. Ctrl+C · SIGTERM 은 정리된다 | `main.py:353-381` | 대시보드를 `kill -9` → `pgrep -af robot_diag_nav` |
| 10 | 🟠 #19 · #25 | `navigation_modifier` 의 사람 목록에 시각 정보가 없다. 추적기가 멈추면 마지막 접근자가 남아 회피가 계속 걸린다 | `navigation_modifier.py:64-71, 101-117` | 접근자가 잡힌 상태에서 `people_tracker` 를 Ctrl+C → 경유지 회피가 계속되는지 |

그 밖에 알아 둘 것:
- 🔴 #233 — 엘리베이터 안에서 여정이 취소 · 실패로 끝나도 출발층 '확정'이 풀리지 않는다(`main.py` `_floor_confirmed`). **운영수칙: 정상 종료가 아니면 다음 여정 전에 현재 층을 다시 고른다.**
- #209 는 닫혔다(화면 정지가 `interface.py` 에 `/cancel` 을 보낸다, `main.py:1143`). 다만 엘리베이터 앱의 누르기 시퀀스(`_press_sequence`)는 중단 신호를 보지 않는다 — 누르는 중인 팔은 런스톱으로만 멈춘다(7절).
- #9 · #79 — 여정을 취소해도 팔을 자동으로 접지 않는다. 취소 뒤에는 대시보드의 팔 수납을 직접 누른다.
- #173 — 엘리베이터 구간 이동 중 오도메트리가 없으면 시간으로 움직이고 명령값을 간 거리로 기록한다.
- #210 — 엘리베이터 앱 화면(:5000)에는 여정 중 잠금이 없다.
- 🟡 #4 노드 이름 충돌 · #10 저전압 경고 · 중단 없음(11/05 여정 중 전원 끊김) · #8 GPT 응답 대기 최대 35초 · #13 버튼 2 음성이 열린 마이크로 들어감 · #48 `pkill` 이름 매칭과 `/killall_robot` 에 여정 게이트 없음.

### 논문으로 가려면 없는 것

비교 기준(Nav2 기본 vs 이 시스템) · 조건당 20~30회 반복 · 실제 시각장애인 참가자.
기여가 될 자리는 "가이드 로봇의 엘리베이터 탑승" 이다 — 사람이 뒤에 붙어 있어 후진·제자리 회전이 막히고, 팔을 쓰려면 베이스 안전 가드를 스스로 꺼야 한다.

---

## 7. 하지 말 것

사람이 손잡이를 잡고 뒤에 서 있는 로봇이다. 아래는 사고가 났거나 날 뻔한 것들이다.

- **여정을 엘리베이터 안에서 시작하지 않는다.** 복도에서 시작한다. 캐빈 안에서 시작하면 하차가 좌표를 못 쓰고 고정 187.5 cm 후진으로 떨어진다.
- **이동 단계(② 문앞 · ④ 탑승 · ⑥ 하차)를 중간부터 재개하지 않는다.** 사람을 경계 자리로 옮긴 뒤 다음 단계부터.
- **주행과 엘리베이터 앱을 동시에 돌리지 않는다.** 컴퓨터가 과부하돼 센서가 밀리고 로봇이 멈춘다. 대시보드 토글로 한쪽씩.
- **`interface.py` 를 따로 띄우지 않는다.** 대시보드가 띄운다. 둘이 살면 Nav2 에 목표를 보내는 쪽도 둘이다.
- **누르는 중인 팔은 화면의 정지로 안 멈춘다.** 런스톱 버튼만 멈춘다. 런스톱은 팔이 떨어지므로 팔 아래에 사람이 없는지 본다.
- **이미 켜진 버튼을 다시 누르지 않는다.** 이 건물 버튼은 다시 누르면 취소된다.
- **누르기 깊이(15 mm)를 줄이지 않는다.** 그게 스트로크 전부다.
- **Nav2 footprint 뒤 0.9 m 꼬리를 줄이지 않는다.** 그 자리가 사용자다.
- **라이다 가드를 엘베 구간에서 켜지 않는다.** 팔을 쓰려면 꺼져 있어야 한다 — 켜면 버튼을 영영 못 누른다.
- **런치를 자주 재시작하지 않는다.** 리얼센스가 언다. 앱만 재시작한다.

---

## 8. 기록과 자료는 어디에

| 무엇 | 위치 | git |
|---|---|---|
| 여정 블랙박스 (단계 · 판정 · 사람 입력) | `~/.ros/journey/*.jsonl` | 없음 |
| 대시보드·주행·엘베 진단 로그 | `~/.ros/robot_diag/` | 없음 |
| ROS 런치 로그 | `~/.ros/log/` | 없음 |
| 로봇 보정값 | `~/stretch_user/` | 없음 (Hello Robot 제공) |
| LIMO 지도 원본 (1~4층) | 연구실 PC 바탕화면 `시각장애인맵들/` | 없음 |
| 층별 지도 | `src/blind_nav_system/maps/` (floor1~5, itrc) | 있음 |
| 호실 좌표 111곳 | `src/blind_nav_system/config/location.yaml` | 있음 |
| 누르기 전후 사진 (최근 40회) | `snapshots/press/` | 있음 |
| 결함 목록 · 설계 결정 | `.claude/FINDINGS.md` (246건) · `.claude/DECISIONS.md` (44건) | 있음 |
| 숫자 · 설정값 원장 | `docs/FACTS.md` | 있음 |

**로봇 · 연구실 PC 에만 있는 자료 — 인수인계 전에 복사할 것.** 로봇에 연결할 때 복사해 저장소나 공유 드라이브에 둔다.

- [ ] `~/.ros/journey/` — 여정 블랙박스 (62회의 근거)
- [ ] `~/.ros/robot_diag/` — 대시보드 · 주행 · 엘베 진단 로그
- [ ] `~/stretch_user/` — 로봇 보정값
- [ ] LIMO 1~4층 지도 원본 — 연구실 PC 바탕화면 `시각장애인맵들/`

이 넷은 로봇이나 PC 를 초기화하면 사라진다.

로그를 셀 때: 한 사건이 journey jsonl 에 2번(`step` + `human`), system 로그에 1번 찍힌다. 사건 수는 jsonl 의 `ev=="step"` 만 센다.
여정 한 건은 `python3 tools/journey_report.py`(최신 1건) · `--all`(전체 표)로 읽는다.

---

## 9. 자주 겪는 문제

증상별 조치 표는 [RUNBOOK 13절](RUNBOOK.md#13-자주-겪는-문제) 한 곳에 둔다.

---

## 10. 더 읽을 것

| 문서 | 언제 |
|---|---|
| [RUNBOOK](RUNBOOK.md) | 명령어 전부 · 종료 순서 · 자주 겪는 문제 |
| [FACTS](FACTS.md) | 숫자 · 설정값을 쓸 때 (코드와 대조한 원장) |
| [DESIGN](DESIGN.md) | 왜 이렇게 만들었나 |
| [HARDWARE](HARDWARE.md) | 카메라 시리얼 · 포트 · 물리 제약 |
| [NAVIGATION](NAVIGATION.md) | 지도 다시 만들기 · 호실 좌표 찍기 |
| [기술 보고서](report/) | PDF · DOCX · TEX, 빌드와 그림 출처는 report/README.md |
| [엘리베이터 앱 README](../src/blind_nav_system/blind_nav_system/elevator_button_press/README.md) | 버튼 인식 · 누르기 · 씬 |
| [사람 추적 README](../src/blind_nav_system/blind_nav_system/people_tracker/README.md) | 접근자 · 동행자 분류 · 발행 토픽 |
| [기능 명세](../src/blind_nav_system/blind_nav_system/interface-spec.md) | 상태 4개 · 전이 · 고정 음성 문구 |
| [FINDINGS](../.claude/FINDINGS.md) | 알려진 결함 246건 |
| [DECISIONS](../.claude/DECISIONS.md) | 설계 결정 44건 |
