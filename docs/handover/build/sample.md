---
title-ko: "SoNA: 사회적 규범 인식 기반 실내 자율 안내 로봇 시스템"
title-en: "SoNA: A Social Norm-Aware Indoor Navigation Assistant with Autonomous Elevator Riding for Blind Users"
author: "이종하"
affiliation: "단국대학교"
date: "2026. 12."
abstract-ko: |
  이 문서는 빌드 시험용 견본이다. 시각장애인 안내 로봇 SoNA의 구조와 운영 방법을 교수님 논문 양식(국내 학술지 2단)으로 조판할 수 있는지 확인한다. 제목 블록, 2단 본문, 그림과 표의 두 줄 캡션, 1단 전환 이후의 코드 블록과 넓은 표, 참고문헌 모양을 차례로 시험한다. 내용은 실제 인수인계서와 무관하며 숫자는 예시다.
keywords-ko: "시각장애인 안내 로봇, 엘리베이터 자율 탑승, 보행 흐름 주행, 사용자 확정, 인수인계"
abstract-en: |
  This is a sample manuscript for testing the build pipeline. It checks whether the handover document of SoNA, a guide robot for blind users, can be typeset in the two-column journal template. The title block, two-column body, two-line captions of figures and tables, the switch to one column with code blocks and wide tables, and the reference list are exercised in turn.
keywords-en: "Guide robot, Visually impaired, Autonomous elevator riding, Social navigation, Handover"
---

# 1. 개요

SoNA는 Hello Robot Stretch 3를 바탕으로 시각장애인을 목적지까지 안내하고, 엘리베이터를 스스로 타서 층간 이동을 마치는 시스템이다. 사용자는 손잡이를 잡고 음성으로 목적지를 말하며, 로봇은 정해진 문구로 목적지를 다시 확인한 뒤 버튼 입력을 받아 출발한다[1].

이 견본은 2단 본문의 문단 들여쓰기, 양쪽 정렬, 한글 줄바꿈이 교수님 양식과 비슷하게 나오는지 보려고 문장을 조금 길게 썼다. Nav2, AMCL, YOLOv8n 같은 영문 약어가 한글 사이에 섞여도 줄 간격이 흐트러지지 않아야 한다[2], [3].

## 1.1 문제

실내 안내 로봇이 사람 옆에서 움직일 때 실패를 조용히 넘기면 사용자는 틀린 곳에 도착한 사실을 알아채지 못한다. 따라서 모든 실패는 음성으로 알리고, 취소된 여정은 안전한 상태로 되돌린다.

## 1.2 구성

그림 1은 전체 구성을 보인다. 대시보드가 여정을 지휘하고, 음성 인터페이스가 사용자와 대화하며, 엘리베이터 앱이 버튼을 인식해 누른다.

![그림 1 SoNA 전체 구성 | Fig. 1 Overall architecture of SoNA](../../report/figures/architecture.png){width=100%}

# 2. 하드웨어

로봇의 주요 부품은 표 1과 같다. 2단 영역의 표는 열을 세 개 이하로 두고 칸 글을 짧게 쓴다.

Table: 표 1 주요 하드웨어 | Table 1 Main hardware

| 부품 | 모델 | 연결 |
|:-----|:----:|:----:|
| 몸체 카메라 | D435if | USB3 |
| 그리퍼 카메라 | D405 | USB2 |
| 라이다 | RPLIDAR A1 | USB |
| 컴퓨터 | NUC 12 | — |

## 2.1 손잡이

손잡이에는 버튼 두 개와 압력 센서가 있다. 아두이노가 10 ms 주기로 상태를 보내며, 0.8초 안에 압력이 급히 오르면 당김으로 판정해 여정을 취소한다.

### 2.1.1 버튼 동작

버튼 1은 잠금 해제, 출발 확정, 일시정지, 하차 확정을 맡는다. 버튼 2는 주변 설명을 요청한다.

Table: 표 2 상태 기계 | Table 2 State machine

| 상태 | 뜻 |
|:----:|:---|
| LOCKED | 입력 대기 전 잠금 |
| READY | 목적지 확정 대기 |
| NAV | 주행 중 |
| PAUSED | 일시정지 |

# 3. 소프트웨어

이 장은 넓은 그림(`{.wide}`)을 시험한다. 2단 영역에서 넓은 그림 앞의 글은 두 단에 나뉘어 균형을 맞추고, 그림은 두 단 전체 폭으로 놓이며, 그림 뒤의 글은 다시 2단으로 이어져야 한다. 레벨 1 제목마다 새 쪽에서 시작하므로 이 장도 새 쪽 맨 위에서 시작해야 한다.

대시보드는 Flask 서버로 8080 포트에서 돌며, 운영자가 여정을 지휘한다. 음성 인터페이스는 표준 입력으로 명령을 받고, 엘리베이터 앱은 5000 포트에서 버튼 인식을 맡는다. 세 프로세스의 관계는 그림 2와 같다.

![그림 2 프로세스 구성과 명령 경로 | Fig. 2 Processes and command paths](../../report/figures/architecture.png){.wide width=100%}

그림 2에서 실선은 ROS 2 통신, 점선은 시리얼·표준 입력·HTTP 이다. 넓은 그림 뒤의 이 문단은 다시 2단으로 흘러야 한다. 상태 기계는 그림 3처럼 단 폭으로 들어간다.

![그림 3 상태 기계 | Fig. 3 State machine](../../report/figures/state-machine.png){width=100%}

이 문단은 2단 영역이 끝나기 전에 단 균형을 확인하려는 채움 문장이다. 2단 영역의 마지막 쪽에서는 두 단의 높이가 비슷하게 맞춰지고, 이어서 1단 영역은 장이 바뀌므로 새 쪽에서 시작해야 한다.

::: onecolumn
:::

# 10. 운영 매뉴얼

이 장부터는 1단이다. 명령어와 넓은 표는 이 영역에서만 쓴다.

## 10.1 실행

대시보드를 띄우면 음성 인터페이스와 보조 프로세스가 자식 프로세스로 함께 실행된다.

```bash
cd ~/visually-impaired-navigation-robot/src/blind_nav_system/blind_nav_system
python3 main.py --port 8080   # 대시보드 (자식: interface.py --no-hw, vision_assistant.py)
ros2 launch stretch_nav2 navigation.launch.py map:=$HOME/maps/floor5.yaml params_file:=nav2_params_human.yaml use_sim_time:=false
```

## 10.2 주요 설정

Table: 표 3 Nav2 설정 변경 | Table 3 Nav2 parameter changes

| 항목 | 기존 값 | 변경 값 | 이유 |
|:-----|:------:|:------:|:-----|
| footprint | 0.35 × 0.35 m | 1.075 × 0.65 m | 뒤에 선 사용자와 왼쪽 손잡이 공간까지 로봇 몸으로 보아, 좁은 문과 모서리에서 사용자가 부딪히지 않게 한다 |
| 후진 속도 상한 | −0.26 m/s | 0 | 사용자가 뒤에 있으므로 후진하면 사용자를 밀 수 있다 |
| PreferForward 감점 | 5 | 20 | 제자리 회전과 뒤로 가는 경로를 덜 고르게 한다 |
| 복구 동작 | 후진·회전 | 초기화 → 5초 대기 → 재계획 | 사람 옆에서 예측하기 어려운 움직임을 없앤다 |

# 11. 문제 해결

1단 영역의 두 번째 장이다. 1단 영역에서는 `{.wide}` 가 있어도 그림이 본문 폭으로 들어가야 한다(그림 4).

![그림 4 보행 흐름 주행 | Fig. 4 Flow-aware navigation](../../report/figures/flow.png){.wide width=80%}

로봇이 멈추면 먼저 대시보드의 상태 표시를 보고, 배터리 전압과 Nav2 상태를 확인한다.

# 참 고 문 헌

[1] H. Kim and J. Lee, "Indoor Guide Robot for the Visually Impaired," *Journal of Korea Robotics Society*, Vol. 18, No. 2, pp. 101-110, 2023.

[2] S. Macenski, F. Martín, R. White, and J. G. Clavero, "The Marathon 2: A Navigation System," *Proc. of the IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS)*, pp. 2718-2725, 2020. DOI: 10.1109/IROS45743.2020.9341207

[3] Hello Robot Inc. Stretch 3 Documentation [Online]. Available: https://docs.hello-robot.com/0.3/ (downloaded 2026, Dec. 1)
