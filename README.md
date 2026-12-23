<div align="center">

# SoNA (Social Norm-Aware Indoor Navigation Assistant)

사회적 규범 인식 기반 실내 자율 안내 로봇 시스템

[![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Nav2](https://img.shields.io/badge/Nav2-AMCL%20%7C%20Costmap-1f6feb)](https://navigation.ros.org/)
[![Platform](https://img.shields.io/badge/Hello%20Robot-Stretch%20SE3-76B900)](https://hello-robot.com/)
[![Vision](https://img.shields.io/badge/YOLOv8%20%2B%20ByteTrack-OCR--RCNN-00FFFF)](https://docs.ultralytics.com/)

2025.12 ~ 진행 중 · ITRC 과제

포트폴리오: [bell-ha.github.io/projects/nav-robot](https://bell-ha.github.io/projects/nav-robot/)

</div>

---

## Impact

| | |
|---|---|
| **4 개의 상태** | LOCKED, READY, NAV, PAUSED 네 상태를 버튼과 음성으로만 이동 |
| **사회적 규범** | 사람의 방향을 탐지해 양보 및 추적 · 엘리베이터 1층→5층 이동 |
| **결함 관리** | 직접 기록한 결함 246건, 원인 세 가지로 묶어 안전부터 처리 |
| **당사자 인터뷰** | 요구 3건 전부 반영, 밀기 기능은 원치 않아 제거 |

---

## Background

ITRC 과제로 만든 사회적 규범 인식 기반 실내 자율 안내 로봇 시스템입니다.
시각장애인 사용자가 손잡이를 잡고 로봇을 따라 걸으면 목적지까지 데려다줍니다.

이전에도 시각장애인용 안내 로봇은 있었지만, **엘리베이터 버튼을 직접 누르는 것**과
**사회적 규범 인식**(주변 사람을 추적해 피하거나 따라가는 것)은 구현되지 않았습니다.

<div align="center">
<img src="docs/readme/fig4-gap.svg" width="880"/>
</div>

| 선행 연구 | 다층 | 시각장애인 | 로봇이 가압 |
|---|:---:|:---:|:---:|
| Schulze 2025, *Front. Robot. AI* | ✅ | ❌ | ✅ |
| Takagi 2025 — AI Suitcase (IBM·CMU) | 부분 | ✅ | ❌ |
| Cai et al. 2026, *HRI* — *Navigation beyond Wayfinding* | ✅ | ✅ | ❌ |
| Ozdamar 2026, *IJRR* | ❌ | ✅ | ❌ |
| Stals 2025, *HRI* | ❌ | ✅ | ❌ |
| **이 프로젝트** | ✅ | ✅ | ✅ |

버튼을 못 보는 사람에게 "앞까지 데려다 줄 테니 누르세요"는 문제를 옮긴 것입니다.

당사자 인터뷰를 통해 기능을 구체화했습니다.

- 마주 오는 사람은 방향을 보고 피하고, 같은 방향으로 가는 사람은 따라갈 것
- 엘리베이터는 스스로 타고 층을 넘을 것
- 사람과 부딪히는 일이 없어야 하고, 움직이기 전에 사용자의 결정을 따를 것

상용 제품(Hello Robot Stretch SE3) 위에 손잡이를 제작해 장착하고,
주행·사람 추적·음성·엘리베이터 기능과 이것들을 묶는 상태 기계를 구현한 시스템입니다.

---

## Architecture

<div align="center">
<img src="docs/readme/sona-arch.svg" width="880"/>
</div>

입력(손잡이·마이크)이 상태 전이를 움직이고, 대시보드가 **주행과 엘리베이터 중 한쪽에만 제어권**을 넘깁니다.
둘이 동시에 살아 있으면 바퀴를 같이 움직입니다 — 사람이 뒤에서 손잡이를 잡고 있으면 그대로 물리 사고입니다.

한 프로세스에 몰아넣지 않았습니다. **죽으면 안 되는 것부터 떼어냈습니다.**
ROS2 노드 35개 · Flask 서버 2개(`:8080` 관제 · `:5000` 버튼 앱) · 층·장소별 지도 6종(층별 5, 시연장 1).

프로세스를 어떻게 갈랐는지는 [인수인계서](docs/handover/SoNA_인수인계서.pdf) 5장(소프트웨어 구조)에 있습니다.

---

## Contributions

근거와 측정값은 [인수인계서](docs/handover/SoNA_인수인계서.pdf) 3~8장과 부록 A(숫자 원장)에 있습니다.

### 손잡이 — 버튼 둘과 압력센서

<img src="docs/readme/handle-hardware.png" width="220" align="right"/>

Autodesk Fusion으로 설계해 3D 출력합니다. 버튼 2개와 압력센서를 아두이노로 읽습니다.

- 버튼 하나는 주변 환경을 분석해 들려줌
- 다른 버튼은 GPT가 해석한 의도를 수락
- 손잡이를 당기면 로봇이 서고 여정 취소, 일시정지는 버튼 1

버튼을 늘리는 대신 **하나가 상태에 따라 뜻이 달라지게** 했습니다. 손으로 더듬어 찾는 버튼은 적을수록 좋습니다.
압력은 세기가 아니라 **올라가는 속도**로 당김을 가릅니다 — 걷는 내내 쥐고 있으니 세기는 신호가 못 됩니다.

<br clear="right"/>

### OCR-RCNN으로 층 버튼 인식과 가압

승강기는 제조사와 연식마다 제어 방식이 달라 연동에 쓸 수 있는 표준이 없습니다.
OCR-RCNN으로 그리퍼 카메라 영상에서 버튼을 인식해 직접 누릅니다.

- 호출 버튼을 누르고 탑승한 뒤, 캐빈 안에서 목표 층 버튼을 누름
- 글자를 못 읽은 버튼은 배치로 추정
- 층이 바뀌면 지도를 교체

### 사용자를 포함한 로봇 크기

손잡이를 쥐고 선 사용자까지 포함해 로봇 크기를 뒤로 0.9 m 확장하고 Nav2에 적용했습니다.
Nav2는 로봇만 보고 경로를 짜기 때문에, 로봇이 지나갈 수 있는 틈에서 뒤따르는 사람은 벽에 부딪힙니다.
**"사람이 뒤에 있다"를 알고리즘이 아니라 파라미터로 표현**했습니다.

### 사람 인식 기반 경로 수정

로봇이 향한 방향과 사람의 이동 방향을 비교해 주행합니다 (YOLOv8n + ByteTrack).

- **접근자** — 마주 오는 사람. Nav2 원칙으로 회피
- **동행자** — 같은 방향으로 가는 사람. 그 진행 방향을 경로에 40%만큼 반영 (`COMPANION_BLEND = 0.4`)

### 음성 해석과 실행 사이 물리 버튼

GPT는 말을 의도로 바꾸는 데까지만 사용합니다.

- 해석한 결과를 음성으로 들려주고, 손잡이 버튼을 눌러야 실행
- LLM이 오해석해도 로봇은 움직이지 않음

### 장애물 밀기 — 구현 후 폐기

경로 위의 물체가 밀 수 있는 것인지 종류로 판단해 밀고 지나가는 기능을 만들었습니다.
당사자 인터뷰에서 원하지 않는다는 답을 듣고 폐기했습니다.
사용자는 안내자의 한 발 뒤에 섭니다. **밀린 물건이 향하는 곳이 사용자의 발밑입니다.**

### 1층에서 5층까지

단국대학교 2공학관 1층에서 504호까지 주행을 완료했습니다.

- 목적지 선택 · 승차지점 주행 · 엘리베이터 시퀀스 · 지도 전환 · 5층 목적지 주행 · 도착 안내

2026년 8월 13일, 호출 가압 · 문 앞 정렬 · 문 열림 대기 · 탑승 · 층 가압 · 하차의
여섯 단계가 사람의 개입 없이 한 번에 이어졌습니다.

<div align="center">
<a href="https://www.youtube.com/watch?v=3vwIzmuHD_s">
<img src="https://img.youtube.com/vi/3vwIzmuHD_s/maxresdefault.jpg" width="560"/>
</a>
<br><sub>1층 → 엘리베이터 자율 탑승 → 5층 504호 전 구간 · <a href="https://youtu.be/3vwIzmuHD_s">youtu.be/3vwIzmuHD_s</a></sub>
</div>

### ITRC 인재양성대전 부스 시연

<div align="center">
<table>
<tr>
<td><img src="docs/readme/coex-demo.gif" height="250"/></td>
<td><img src="docs/readme/coex-explain.jpg" height="250"/></td>
</tr>
</table>
</div>

코엑스에서 열린 ITRC 인재양성대전에서 부스를 열고 시연했습니다.
관람객이 직접 체험하게 했고, 화면에 지도와 주행 로그를 함께 띄웠습니다.

<div align="center">
<a href="https://www.youtube.com/watch?v=SAGndz1JyPY">
<img src="https://img.youtube.com/vi/SAGndz1JyPY/maxresdefault.jpg" width="560"/>
</a>
<br><sub>음성 목적지 변경 · 손잡이 조작 (2공학관 촬영, 부스 상영) · <a href="https://youtu.be/SAGndz1JyPY">youtu.be/SAGndz1JyPY</a></sub>
</div>

---

## Troubleshooting

### 아래쪽 층 버튼을 못 찾음

- **문제** OCR-RCNN이 아래쪽 층 버튼을 자주 놓침
- **원인** 팔이 좌우로 움직이지 못해 도달 자체가 막힘. 스냅샷 24세트에서 `cam_x`가 전부 소수 4자리까지 동일. OCR-RCNN에는 깊이가 없어 인식 정확도를 올려도 안 풀림
- **해결** 각도와 거리를 달리해 여러 장을 찍음. 카메라 파라미터로 3차원 좌표를 복원. 못 읽은 버튼은 격자 보간으로 유추
- **결과** 촬영일·자세·거리가 다른 독립 3측정, 여섯 개 간격 전부 **4.8 mm** 안에서 일치

### 하드코딩한 이동 거리로 인한 오차

- **문제** 엘리베이터 시나리오의 바퀴 이동이 상수. 지금 값으로 ② 70 cm · ④ 187.5 cm · ⑥ 187.5 cm 후진. 미끄러지면 실제 이동량이 어긋남
- **원인** 오도메트리가 끊기면 간 거리를 모름. 그래서 명령한 값을 간 것으로 기록. 오차가 회차마다 쌓임
- **해결** 좌표 기반 3단 정렬로 교체. 고정 거리 의존 구간을 최소로 줄이고 나머지는 매 회차 다시 측정
- **결과** 캐빈 진입 좌우 오차 16.3 cm → 약 0.9 cm (시뮬레이션 50회 중앙값, 실기 값 아님). 고정 거리는 좌표 목표가 없을 때의 폴백으로 남음

### 자율주행 중 5초마다 멈춤

- **문제** 승차지점으로 가는 중 5초마다 멈추고, 30초씩 서 있음
- **원인** 엘리베이터 앱이 CPU 570%를 점유해 센서가 0.4초 늦어짐. 장애물 지도 갱신이 838회 밀림(엘리베이터 앱을 끄면 0회)
- **해결** 주행과 엘리베이터 앱 중 한쪽만 돌도록 대시보드에서 전환. 시각 보조는 요청이 있을 때만 실행
- **결과** 지도 갱신 밀림 0회, 정상 도착. 시각 보조의 대기 중 CPU 43% → 약 0%

### 결함을 목록으로 관리

결함을 목록으로 관리하며 안전 항목부터 처리합니다.
재현되지 않은 것은 취소로 표시해 남깁니다 — **확증과 정황을 한 칸에 적으면 목록 전체를 믿을 수 없습니다.**
증상은 코드가 아니라 사용자 관점으로 적습니다.

| # | 사용자가 겪는 증상 | 심각도 |
|---|---|---|
| L | 다른 층을 말했는데 현재 층 같은 자리에서 "도착했습니다" | 🔴 |
| 3 | 여정을 취소했는데 엘리베이터 앞으로 56.5 cm 전진 + 90° 회전 | 🔴 |
| 2 | 손잡이를 당겨 일시정지했는데 계속 감 | 🔴 |
| 6 | 지도 전환 실패해도 진행 → 4층인데 5층 지도로 주행 | 🔴 |

---

## 실행

로봇(Stretch SE3) 위에서 도는 시스템입니다. colcon 패키지가 아니라 `python3` 로 직접 실행합니다.

- **처음 읽을 문서** — [인수인계서 (PDF)](docs/handover/SoNA_인수인계서.pdf) · [Word](docs/handover/SoNA_인수인계서.docx). 14장(하지 말 것)과 15장(자주 겪는 문제)을 먼저 읽는다
- **Stretch 3가 처음이면** — 인수인계서 10장(Hello Robot Stretch 3와 ROS 2 기초)
- **처음 설치** — 리포에 없는 것(Nav2 설정 포크 · 시스템 설정 · 모델 · API 키)까지 인수인계서 11장
- **명령 전문 · 종료 순서** — 인수인계서 12장

```bash
# 1. 로봇 상태 점검 · 홈
stretch_robot_battery_check.py && stretch_free_robot_process.py && stretch_robot_home.py

# 2. 대시보드(:8080) — 음성 인터페이스·시각 보조를 띄우고, 런치·RViz 를 버튼으로 켠다.
#    엘리베이터 앱(:5000)은 여정이 켜고 끈다. interface.py 를 따로 띄우지 않는다
source src/blind_nav_system/venv/bin/activate
cd src/blind_nav_system/blind_nav_system && python3 main.py

# 3. 런치 (대시보드 버튼 대신 터미널로 띄울 때) — 드라이버 · 라이다 · 카메라 2대 · AMCL · Nav2
ros2 launch ~/GitHub/visually-impaired-navigation-robot/src/blind_nav_system/launch/stretch_robot_process.launch.xml

# 4. RViz 에서 2D Pose Estimate 로 초기 위치 → 대시보드에서 현재 층 선택 → 목적지

# 5. (보행 흐름 주행을 쓸 때만) 사람 추적을 따로 띄우고 대시보드에서 토글
cd src/blind_nav_system/blind_nav_system/people_tracker && ./run.sh

# 끌 때: 여정 종료 → 대시보드에서 런치 정지 → main.py Ctrl+C → pgrep -af interface.py 로 남은 것 확인
```

> [!NOTE]
> `people_tracker`는 런치에 포함돼 있지 않아 **기본 구성에서는 뜨지 않습니다.**
> `run.sh` 로 직접 실행해야 합니다. 발행자가 없으면 구독자는 조용히 아무것도 하지 않습니다.

---

## 한계

| 한계 | 왜 남아 있나 | 다음 |
|---|---|---|
| **도착 안내까지 간 여정 2회 (자동 여정 62회 중), 엘리베이터를 거친 것은 1회(11/13 3층→5층).** 하차 이후 단계까지 간 것은 18회. 조건별 반복 측정 없음 | 대부분 개발 중 시험 주행이다. 목적지 구간은 사람이 도중에 끊은 회차가 많다 | 조건당 20~30회 반복 |
| **탑승이 문 닫힘 시간을 못 맞출 때가 있다** | 캐빈 진입 187.5 cm를 문이 닫히기 전에 못 끝내 사람이 열림 버튼을 눌러 줘야 한다 | 속도·타이밍 조정 |
| **캐빈 진입 좌표 보정은 시뮬레이션 값** | 좌우 오차 약 0.9 cm 는 시뮬레이션 50회 중앙값이다. ② 문 앞 정렬만 AMCL 기준 2.0~3.6 cm 실적이 있다 | odom·AMCL 동시 로깅 |
| 거리 환산 상수 420 | 광학 실측 325.7 보다 29% 크다. 정렬 루프가 이 값에 맞춰 돌아 바로 못 바꾼다 | 여정을 모은 뒤 교체 |
| 버튼 매핑이 오프라인에 머문다 | 손끝 TF가 없고, 위치제어 팔이 **막혀도 도달했다고 보고**한다 | TF 추가 |
| **승강장 누르기 13/21회만 점등** | 같은 버튼·같은 높이에서도 결과가 갈린다(비결정적). 점등은 R>200 화소 비율로 켜짐 13.0~48.8% / 꺼짐 0.0~9.8% 로 갈린다 | '변화 없음'이면 같은 자리에서 1회 재누르기(①·⑤) 배선 — 실기 미검증 |
| 깊이 스케일 +6% 미해소 | 깊이 단위와 리프트 기구학 오차가 축퇴 | 알려진 치수 물체 촬영 |
| CPU 최적화 효과 미측정 | idle은 확인, 멈춤 감소는 미확인 | patience 초과 전후 대조 |
| 보행 흐름 주행 효과 미검증 | 접근자 회피 실기 1회(10/14), 동행자 1명 합류 실기 확인. 다인 합류와 효과는 정량 미검증 | Nav2만 / 이 시스템 / 기능 제외 비교 |
| 터치 패널 미대응 | 물리 가압의 원리적 한계 | 연동형 병행 검토 |

**한 번 이어진 것을 여러 번 이어지게 만들고, 시뮬에서 맞춘 것을 실기체에서 확인하는 것**이 다음입니다.

---

## 문서

| | |
|---|---|
| [**인수인계서** (PDF)](docs/handover/SoNA_인수인계서.pdf) · [Word](docs/handover/SoNA_인수인계서.docx) | **이어받는 사람은 여기부터** — 설계와 결과(1~9장), Stretch 3·ROS 2 기초(10장), 설치·실행·대시보드·하지 말 것·문제 해결·자료 위치(11~16장), 숫자 원장·코드 구조·설계 결정·개발 연표(부록) |
| [인수인계서 원본](docs/handover/SoNA_인수인계서.md) | 고칠 때는 이 파일만 고친다. 빌드: `cd docs/handover && ./build/build.sh` (규칙은 `docs/handover/build/`) |
| [기능 명세 (v3)](src/blind_nav_system/blind_nav_system/interface-spec.md) | 상태 4개 · 전이 규칙 · 고정 TTS 문구 |
| [결함 카탈로그 (FINDINGS)](.claude/FINDINGS.md) | 246건 · 확증/정황 구분 |
| [설계 결정 로그 (DECISIONS)](.claude/DECISIONS.md) | 상황 → 분석 → 결정 → 결과 |
| [버튼 3D 매핑 검증 (REPORT_B3)](src/blind_nav_system/blind_nav_system/snapshots/vlm_mapping/out_b3/REPORT_B3.md) | 독립 3측정 교차대조 전문 |
| [승강장 줄자 실측](docs/measurements/) | 3·4층 버튼 높이의 근거 사진 |
| [참고 문헌](files/) | 시각장애인 안내 · 엘리베이터 조작 |
| [프로젝트 소개 페이지](https://bell-ha.github.io/projects/nav-robot/) | 요약 · 도면 · 데모 |
