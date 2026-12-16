# 인수인계 (HANDOVER)

이 프로젝트를 이어받는 사람을 위한 문서다. 2026-12-16 기준.
처음 한 번 끝까지 읽고, 그다음부터는 [RUNBOOK](RUNBOOK.md)을 옆에 두고 쓴다.

---

## 1. 한 장 요약

- **무엇** — Hello Robot Stretch SE3 위에서 시각장애인을 손잡이로 안내하고, 엘리베이터 버튼을 팔로 눌러 층을 옮기는 시스템.
- **어디까지** — 자동 여정 62회 중 완주 2회. 엘리베이터를 거친 완주는 11/13(3층→5층) 1회, 11/18 은 같은 층 주행이다.
  여정 기록 이전인 8/13 에 1층→5층 504호 전 구간을 이은 영상이 있다(README). 대부분은 개발 중 시험 주행이었다.
- **무엇으로** — 파이썬 프로세스 셋(대시보드 `:8080` · 엘리베이터 앱 `:5000` · 음성 인터페이스) + ROS2 Humble Nav2.
  colcon 패키지가 **아니다**. `python3` 로 직접 실행한다.
- **로봇 쪽 설정** — Nav2 파라미터는 이 리포가 아니라 포크 [bell-ha/stretch_ros2](https://github.com/bell-ha/stretch_ros2) 의 `bell-ha/human-nav` 브랜치에 있다.

---

## 2. 처음 설치 (새 로봇, 또는 리포를 새로 받았을 때)

### 경로는 바꾸지 않는다

코드 여러 곳이 아래 절대경로를 그대로 쓴다. Stretch 의 기본 사용자 `hello-robot` 과 이 위치를 지키면 고칠 것이 없다.

| 경로 | 쓰는 곳 |
|---|---|
| `/home/hello-robot/GitHub/visually-impaired-navigation-robot` | 런치 파일의 지도 경로, 대시보드의 런치 버튼, `interface.py` 의 `.env` 경로 |
| `/home/hello-robot/ament_ws/src/stretch_ros2` | 런치 파일의 Nav2 파라미터, `navigation_client.py` 의 BT xml, `main.py` 의 파라미터 읽기 |

다른 위치에 두려면 `git grep -n /home/hello-robot -- '*.py' '*.xml'` 로 나오는 줄을 전부 고쳐야 한다(2026-12-16 기준 5개 파일 12줄).

### 리포에 없어서 따로 받아야 하는 것

| # | 무엇 | 하는 법 |
|---|---|---|
| 1 | 이 리포 | `git clone git@github.com:bell-ha/visually-impaired-navigation-robot.git ~/GitHub/visually-impaired-navigation-robot` |
| 2 | Nav2 설정 포크 | Hello Robot 기본 설치의 `~/ament_ws/src/stretch_ros2` 를 포크로 바꾼다 — `git remote add mine git@github.com:bell-ha/stretch_ros2.git && git fetch mine && git checkout -b bell-ha/human-nav mine/bell-ha/human-nav`, 그다음 `cd ~/ament_ws && colcon build` |
| 3 | 시스템 설정 3개 | [`setup/`](../setup/) 의 README 대로 복사 (DDS 공유메모리 끄기 · UDP 버퍼 · bashrc) |
| 4 | 파이썬 가상환경 | `cd src/blind_nav_system && python3 -m venv --system-site-packages venv && source venv/bin/activate && pip install -r requirements.txt` |
| 5 | OpenAI 키 | `src/.env` 에 `OPENAI_API_KEY=...` 한 줄. **커밋 금지**(.gitignore 에 있음) |
| 6 | 버튼 인식 모델 OCR-RCNN v2 | `cd src/blind_nav_system/blind_nav_system/elevator_button_press && git clone https://github.com/zhudelong/ocr-rcnn-v2.git` → 그 리포 README 의 [model 링크](https://drive.google.com/file/d/1FVXI-G-EsCrkKbknhHL-9Y1pBshY7JCv/view?usp=sharing)를 받아 풀고, `detection_graph_640x480.pb` · `ocr_graph.pb` 를 `ocr-rcnn-v2/src/button_recognition/scripts/ocr_rcnn_lib/frozen_model/` 에 둔다 |

사람 추적용 `yolov8n.pt` 는 리포에 있고, 없으면 ultralytics 가 첫 실행 때 받는다.

### 다른 Stretch 로 옮길 때만

이 로봇(`stretch-se3-3145`)에 묶인 값이다. 다른 기체면 바꾼다.

- 카메라 시리얼 2개 — `src/blind_nav_system/launch/stretch_robot_process.launch.xml` 의 `serial_no` (몸체 D435if · 그리퍼 D405). 확인은 `rs-enumerate-devices -s`. 자세한 것은 [HARDWARE](HARDWARE.md).
- 손잡이 아두이노 포트 — `interface.py` 의 `/dev/serial/by-id/usb-FTDI_..._A5069RR4-...`.
- 버튼 높이표·조준 보정 — `elevator_button_press/main.py` 의 층별 높이표, `aim_trim.json`. 건물이 바뀌면 다시 잰다.
- 지도·좌표 — `maps/floor1~5`, `config/location.yaml`. 건물이 바뀌면 새로 만든다([NAVIGATION](NAVIGATION.md)).

---

## 3. 폴더 구조

```
visually-impaired-navigation-robot/
├── README.md                 프로젝트 소개 · 한계 · 문서 목록
├── docs/                     설계(DESIGN) · 실행(RUNBOOK) · 하드웨어 · 지도 · 이 문서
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
│       ├── config/           location.yaml (목적지 좌표 — 코드가 읽는 유일한 설정) · 지도 작성용 설정
│       ├── rviz/             RViz 설정
│       ├── requirements.txt
│       └── blind_nav_system/          ← 실제 코드
│           ├── main.py                대시보드 :8080 · 자동 여정 오케스트레이터
│           ├── interface.py           음성 · 손잡이 · 상태 기계 (main.py 가 띄움)
│           ├── navigation_client.py   Nav2 래퍼
│           ├── navigation_modifier.py 사람 회피 경유지
│           ├── journey_log.py         여정 블랙박스 (~/.ros/journey)
│           ├── elevator_button_press/ 엘리베이터 앱 :5000 — 버튼 인식 · 정렬 · 누르기 · 씬 ①~⑥
│           ├── people_tracker/        사람 추적 (별도 프로세스)
│           ├── cabin_mapping/         캐빈 지도 캡처 도구
│           ├── obstacle_pusher/       장애물 밀기 — 인터뷰 후 폐기, 코드만 남김
│           ├── tools/                 진단 · 분석 스크립트 (press_lit_report, journey_report 등)
│           ├── web/                   대시보드 화면
│           └── snapshots/             버튼 사진 · 누르기 전후 사진 (분석 원자료)
├── model/                    손잡이 3D 출력 파일 (stl · 3mf)
├── files/                    참고 논문 · 발표 자료 · 인터뷰 · 영상
├── archive/                  지난 백업 (코드가 읽지 않음, 되돌릴 때만)
└── .claude/                  결함 목록(FINDINGS) · 설계 결정(DECISIONS) · AI 작업 규칙
```

---

## 4. 매번 실행하는 순서

1. 로봇 점검·홈 — `stretch_robot_battery_check.py && stretch_free_robot_process.py && stretch_robot_home.py`
2. 대시보드 — `source src/blind_nav_system/venv/bin/activate && cd src/blind_nav_system/blind_nav_system && python3 main.py` → 브라우저 `http://<로봇IP>:8080`
3. 대시보드에서 **런치** 기동 (또는 터미널에서 `ros2 launch <리포>/src/blind_nav_system/launch/stretch_robot_process.launch.xml`)
4. RViz 에서 **2D Pose Estimate** 로 초기 위치 — 여정은 초기 위치를 스스로 잡지 않는다
5. 대시보드에서 **현재 층 선택** — 안 하면 엘리베이터 여정이 거부된다
6. 목적지 선택 → 출발

4와 5는 서로를 대신하지 못한다. 둘 다 한다.

---

## 5. 지금 상태 (2026-12-16)

### 실적

자동 여정 62회 (`~/.ros/journey/*.jsonl`, `tools/journey_report.py`).

| 끝난 곳 | 회 | 비고 |
|---|---|---|
| 완주 | 2 | 둘 다 504호. 엘베를 거친 것은 11/13(3→5층) 1회, 11/18 은 같은 층 |
| 엘리베이터 탑승(board) | 17 | 11/18 이후 7회 중 0회 |
| 목적지 주행 | 12 | **전부 사람이 대시보드에서 끊음.** 엘베를 잘 통과해서 끊은 회차와 층 이동이 안 돼서 포기한 회차가 섞여 있다 — 로그로는 못 가른다 |
| 호출 버튼 | 10 | |
| 층 버튼 | 7 | |
| 문 앞 정렬 | 5 | |
| 하차 뒤 주행 시작 전 | 4 | Nav2 파라미터 복원 실패로 주행 거부. 11/18 이후 0회 |
| 캐빈 안 이동 중 | 2 | |
| 하차 | 1 | |
| 기록 없음 | 2 | run_end 가 없다(도중 종료) |

메시지 "목적지 도착 실패" 를 주행 실패로 읽지 말 것. `run_end.exit_cause.kind` 와 `ev=human` 레코드를 먼저 본다.

### 실기에서 아직 안 돌려본 변경

- **누르기 재시도** (`6941371`, 12/01) — 버튼 불이 안 켜지면 같은 자리에서 한 번 더 누른다. 그 뒤 여정 0회.
  엘베앱과 대시보드를 **둘 다** 재시작해야 적용된다.

### 알고 있는 문제 (안 고침)

| 문제 | 어디 | 메모 |
|---|---|---|
| 픽셀↔거리 환산 상수 420 (광학 실측 325.7, 29% 과대) | 엘베앱 이동 계산 | 정렬 루프가 이 값에 맞춰 돌고 있어 바꾸면 동작이 바뀐다. 여정을 모은 뒤에 |
| ⑥ 하차 회전 클램프 22° (`SCENE_CLAMP_TURN_DEG_BY_SCENE`) 에 걸려 좌표 하차가 거부되는 일이 있다 | 엘베앱 | 거부되면 고정 186 cm 후진으로 폴백. 여정을 더 모은 뒤에 |
| 반복 예산 4회 (`SCENE_MAX_ITERS`) | 엘베앱 씬 공용 루프 | 6으로 올리는 안을 미뤄둠 |
| 승강장 누르기 13/21회만 점등 | — | 같은 버튼·높이에서도 갈린다. 원인 미확정, 재시도로 대응 |

### 논문으로 가려면 없는 것

비교 기준(Nav2 기본 vs 이 시스템) · 조건당 20~30회 반복 · 실제 시각장애인 참가자.
기여가 될 자리는 "가이드 로봇의 엘리베이터 탑승" 이다 — 사람이 뒤에 붙어 있어 후진·제자리 회전이 막히고, 팔을 쓰려면 베이스 안전 가드를 스스로 꺼야 한다.

---

## 6. 하지 말 것

사람이 손잡이를 잡고 뒤에 서 있는 로봇이다. 아래는 사고가 났거나 날 뻔한 것들이다.

- **여정을 엘리베이터 안에서 시작하지 않는다.** 복도에서 시작한다. 캐빈 안에서 시작하면 하차가 좌표를 못 쓰고 고정 186 cm 후진으로 떨어진다.
- **이동 단계(② 문앞 · ④ 탑승 · ⑥ 하차)를 중간부터 재개하지 않는다.** 사람을 경계 자리로 옮긴 뒤 다음 단계부터.
- **주행과 엘리베이터 앱을 동시에 돌리지 않는다.** 컴퓨터가 과부하돼 센서가 밀리고 로봇이 멈춘다. 대시보드 토글로 한쪽씩.
- **누르는 중인 팔은 화면의 정지로 안 멈춘다.** 런스톱 버튼만 멈춘다.
- **이미 켜진 버튼을 다시 누르지 않는다.** 이 건물 버튼은 다시 누르면 취소된다.
- **누르기 깊이(15 mm)를 줄이지 않는다.** 그게 스트로크 전부다.
- **Nav2 footprint 뒤 0.9 m 꼬리를 줄이지 않는다.** 그 자리가 사용자다.
- **라이다 가드를 엘베 구간에서 켜지 않는다.** 팔을 쓰려면 꺼져 있어야 한다 — 켜면 버튼을 영영 못 누른다.
- **런치를 자주 재시작하지 않는다.** 리얼센스가 언다. 앱만 재시작한다.

---

## 7. 기록은 어디에

| 무엇 | 위치 | git |
|---|---|---|
| 여정 블랙박스 (단계 · 판정 · 사람 입력) | `~/.ros/journey/*.jsonl` | 없음 |
| 대시보드·주행·엘베 진단 로그 | `~/.ros/robot_diag/` | 없음 |
| ROS 런치 로그 | `~/.ros/log/` | 없음 |
| 누르기 전후 사진 (최근 40회) | `snapshots/press/` | 있음 |
| 결함 목록 · 설계 결정 | `.claude/FINDINGS.md` · `.claude/DECISIONS.md` | 있음 |
| 로봇 보정값 | `~/stretch_user/` | 없음 (Hello Robot 제공) |

git 에 없는 셋(`~/.ros/journey`, `~/.ros/robot_diag`, `~/stretch_user`)은 로봇을 초기화하면 사라진다. 옮길 때 따로 복사한다.

로그를 셀 때: 한 사건이 journey jsonl 에 2번(`step` + `human`), system 로그에 1번 찍힌다. 사건 수는 jsonl 의 `ev=="step"` 만 센다.

---

## 8. 더 읽을 것

| 문서 | 언제 |
|---|---|
| [RUNBOOK](RUNBOOK.md) | 명령어 전부 · 자주 겪는 문제 |
| [DESIGN](DESIGN.md) | 왜 이렇게 만들었나 |
| [HARDWARE](HARDWARE.md) | 카메라 시리얼 · 포트 · 물리 제약 |
| [NAVIGATION](NAVIGATION.md) | 지도 다시 만들기 |
| [엘리베이터 앱 README](../src/blind_nav_system/blind_nav_system/elevator_button_press/README.md) | 버튼 인식 · 누르기 · 씬 |
| [기능 명세](../src/blind_nav_system/blind_nav_system/interface-spec.md) | 상태 4개 · 전이 · 고정 음성 문구 |
| [FINDINGS](../.claude/FINDINGS.md) | 알려진 결함 239건 |
