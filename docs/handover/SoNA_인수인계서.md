---
title-ko: "SoNA: 사회적 규범 인식 기반 실내 자율 안내 로봇 시스템"
title-en: "SoNA: A Social Norm-Aware Indoor Navigation Assistant with Autonomous Elevator Riding for Blind Users"
author: "이종하"
affiliation: "단국대학교"
date: "2026. 12."
abstract-ko: |
  이 문서는 Hello Robot Stretch 3 위에 만든 시각장애인 안내 로봇 SoNA의 기술 보고서이자 인수인계서이다. 사용자가 손잡이를 잡고 뒤따르면, 로봇은 음성으로 받은 목적지까지 엘리베이터를 스스로 타고 안내한다. 엘리베이터 버튼은 로봇 팔이 누르고, 복도에서는 보행자의 흐름에 맞춰 주행하며, 출발과 하차는 사용자가 손잡이 버튼으로 확정한다. 승강장 버튼을 누르는 높이를 고정한 뒤 버튼 접촉 비율은 62%에서 90%로 올랐고, 이를 모든 버튼으로 넓혀 층별 버튼 높이 표를 만들었다. 기록된 자동 여정 62회 중 엘리베이터를 거쳐 도착 안내까지 이어진 것은 1회이다.
keywords-ko: "시각장애인 안내 로봇, 엘리베이터 자율 탑승, 보행 흐름 주행, 사용자 확정, 인수인계"
---

# 1. 개요

## 1.1 문제

시각장애인은 익숙한 길은 혼자 다니지만, 병원처럼 처음 가는 건물에서는 대부분 다른 사람의 도움을 받는다. 가장 어려운 곳은 엘리베이터이다. 버튼 위치를 찾아야 하고, 문이 열렸는지와 몇 층에 왔는지를 알아야 하기 때문이다.

안내 로봇 연구는 많지만 대부분 같은 층 안의 이동만 다룬다. 엘리베이터를 타는 연구도 버튼은 사용자가 직접 누르게 한다[1, 2].

사용자가 손잡이를 잡고 뒤따르는 로봇에는 일반 로봇에 없는 제약이 세 가지 있다.

- 로봇이 뒤로 가거나 제자리에서 돌면 뒤에 선 사용자와 부딪힌다.
- 로봇은 지나갈 수 있는 좁은 틈에서도 사용자는 벽에 닿을 수 있다.
- 사용자는 화면을 볼 수 없어서, 로봇이 실패해도 소리로 알려 주지 않으면 모른다.

## 1.2 기여

본 과제는 Hello Robot Stretch 3[14] 위에 안내 로봇 SoNA(Social Norm-Aware Indoor Navigation Assistant)를 구현했다. 기여는 세 가지이다.

1. **엘리베이터 자율 탑승.** 로봇 팔이 호출 버튼과 층 버튼을 직접 누른다. 누른 뒤에는 **점등 판정**, 곧 누르기 전후 사진을 비교해 버튼 불이 켜졌는지 보는 확인을 한다. 탑승 과정은 호출, 문 앞 정렬, 문 열림 대기, 탑승, 층 버튼, 하차의 여섯 단계로 나누었다(7장).
2. **보행 흐름 주행.** 주변 사람을 추적해, 마주 오는 사람은 오른쪽으로 비켜 가고 같은 방향으로 걷는 사람의 흐름에는 합류한다. 방법은 주행 프로그램 Nav2[15]의 목표 앞에 **경유지**(거쳐 가는 중간 지점)를 끼워 넣는 것이다(6장).
3. **사용자 버튼 확정 구조.** 언어 모델은 호실 목록 안에서 목적지 후보를 고르는 일만 한다. 로봇은 정해진 문구로 목적지를 되묻고, 사용자가 손잡이 버튼을 누른 뒤에만 움직인다. 손잡이를 급히 당기면 로봇이 서고 여정이 취소된다. 단, 이 정지가 듣지 않는 경우가 아직 남아 있다(9.2절).

## 1.3 읽는 순서

1~9장은 무엇을 왜 만들었는지와 그 결과이다. 10~16장은 로봇을 다루는 운영 매뉴얼이고, 부록은 숫자와 코드 구조를 모았다. 처음 받는 사람은 14장(하지 말 것)과 15장(자주 겪는 문제)을 먼저 읽는다. Stretch 3가 처음이면 10장(로봇과 ROS 2 기초)부터, 아니면 11장부터 순서대로 로봇을 띄운다.

# 2. 관련 연구

## 2.1 연구 구도

선행 연구를 두 축으로 나누면 그림 1과 같다. 한 축은 안내 대상이고, 다른 축은 엘리베이터 버튼을 누르는 주체이다.

- Cai 등[1]: 안내 로봇이 문과 엘리베이터 이용을 돕는다. 버튼은 사용자가 누른다.
- Takagi 등[2]의 AI Suitcase: 공공장소에서 자율 안내를 하고 사용자와 함께 엘리베이터에 타고 내린다. 호출과 층 버튼은 사용자가 누른다.
- Ozdamar 등[3]: 모바일 매니퓰레이터로 3차원 장애물을 피하며 안내한다. 주변 보행자의 규범은 반영하지 않았다.
- Stals 등[4]: 음성과 촉각으로 안내하는 투어 로봇에서 사용자 추적이 끊기는 문제를 보고했다.
- Schulze 등[5]: 배송 로봇이 문과 엘리베이터를 스스로 이용한다. 사람을 안내하지는 않는다.

![그림 1 선행 연구의 구도 | Fig. 1 Positioning of prior work](figures/deck/d01-quadrant.png){.wide width=70%}

엘리베이터 버튼 조작 자체는 일반 이동 로봇 분야에서 따로 연구되어 왔다. Klingbeil 등[11]은 처음 보는 버튼 패널을 인식하고 누르는 방법을 다루었다. Zhu 등은 손목 카메라 기반 버튼 조작[12]과 버튼 인식 모델 OCR-RCNN[13]을 제안했다. 본 과제는 OCR-RCNN을 버튼 위치 인식에 쓴다.

## 2.2 2026년 주요 학회 연구와 최근 공개 연구

표 1은 2026년 주요 학회의 시각장애인 안내 로봇 연구[6-8]와 2026년 12월 arXiv에 공개된 두 편[9, 10]을 본 과제와 비교한 것이다. EleNav는 엘리베이터 앞에서 타고 내리는 사람에게 양보하며 주행하지만, 사람을 안내하지는 않는다.

Table: 표 1 2026년 학회 연구와 12월 arXiv 공개 연구 | Table 1 Recent work in 2026

| 연구 | 게재 | 본 과제와의 차이 |
|:----------|:-------|:-----------------|
| GuideNav | HRI 2026 [6] | 카메라만 쓰는 안내, 버튼 조작 없음 |
| Hata 등 | CHI 2026 [7] | 주변인 상호작용 위임의 종단 연구 |
| CANINE | RSS 2026 [8] | 사용자 보행 지도, 주 실험은 눈가림 참가자 |
| EleNav | arXiv [9], 심사 전 | 엘리베이터 장면 주행, 실기 60회 중 56회, 사람 안내 없음 |
| CoEgoGuide | arXiv [10], 심사 전 | 사용자 시점 데이터, 오프라인 평가만 |

시각장애인 안내, 로봇 팔의 버튼 누르기, 엘리베이터 탑승을 함께 다룬 연구는 2026년 12월까지 없다.

# 3. 요구사항

## 3.1 당사자 인터뷰

기능을 정하기 전에, 실제 사용자가 무엇을 원하는지 시각장애인 참가자 1명을 인터뷰해 확인했다. 참가자의 신원은 공개하지 않는다. 표 2는 주제별 반응과 그에 따라 바꾼 설계이다.

Table: 표 2 인터뷰 반응과 설계 반영 | Table 2 Interview findings and design response

| 주제 | 반응 | 반영 |
|:------|:--------------------|:--------------|
| 흐름 기반 안내 | 긍정, 부딪혀 항의받은 경험 | 보행 흐름 주행 |
| 엘리베이터 | 물리 버튼 무난, 터치식은 스트레스, 연동형 제안 | 팔로 누르기, 연동형은 향후 |
| 장애물 밀기 | 반대 | 기능 폐기 |
| 전체 방향 | 기능 최소화, 음성 목적지 | 버튼 2개, 음성 입력 |
| 쓰일 곳 | 낯선 실내는 도움 필수 | 건물 안 호실 안내 |

장애물 밀기는 길을 막은 물건을 로봇이 밀어내는 기능으로 구현까지 마쳤지만, 안내자 한 발 뒤에 선 사용자의 발에 밀린 물건이 걸린다는 지적으로 뺐다.

## 3.2 기능 요구와 비기능 요구

인터뷰 결과와 "사용자가 화면을 볼 수 없다"는 조건에서 요구사항을 정했다. 기능 요구(F)는 시스템이 할 일이고, 비기능 요구(N)는 그 일을 할 때 지켜야 할 조건이다. 표 3은 각 요구와 이를 반영한 설계이다.

Table: 표 3 기능 요구(F)와 비기능 요구(N) | Table 3 Functional and non-functional requirements

| 번호 | 요구 | 반영한 설계 |
|:---|:------------------|:--------------------|
| F1 | 음성 목적지 입력 | Google STT, GPT-4o-mini |
| F2 | 건물 내 호실 안내 | Nav2, 층별 지도, 호실 111곳 |
| F3 | 보행자 흐름에 맞춘 주행 | 접근자 회피, 동행자 합류 |
| F4 | 엘리베이터 층간 이동 | 팔로 버튼 누르기, 6단계 |
| N1 | 뒤 사용자와 충돌 방지 | footprint 뒤 0.9 m, 후진·제자리 회전 금지 |
| N2 | 사용자 확정 후 이동 | 출발과 하차를 버튼으로 확정 |
| N3 | 언제든 정지 | 손잡이 당김(예외 #242) |
| N4 | 실패와 도착지 음성 전달 | 정해진 문구, 도착 호실 이름 |
| N5 | 운영자 확인과 개입 | 관제 대시보드, 여정 블랙박스 |

여정 블랙박스는 여정마다 단계, 판정, 사람 입력을 차례로 남기는 기록 파일이다(8.3절). #242 같은 번호는 결함 기록 `.claude/FINDINGS.md`의 번호이다.

## 3.3 설계 원칙

사용자는 로봇이 무엇을 알아들었는지 화면으로 확인할 수 없다. 언어 모델이 말을 잘못 알아듣고 그대로 로봇을 움직이면, 사용자는 엉뚱한 곳으로 가도 알 수 없다. 그래서 말을 해석하는 단계와 로봇을 움직이는 단계 사이에 신뢰 경계를 두었다(그림 2).

- 언어 모델은 발화를 호실 목록 안의 후보로 바꾸는 데까지만 관여한다.
- 상태 전이, 곧 로봇이 다음에 무엇을 할지는 코드가 정한다.
- 최종 확정은 사용자가 손잡이 버튼으로 한다.
- 실패는 화면이 아니라 음성으로 알린다.

![그림 2 해석과 실행 사이의 신뢰 경계 | Fig. 2 Trust boundary between interpretation and execution](figures/deck/d02-trust-boundary.png){.wide width=100%}

# 4. 하드웨어

## 4.1 로봇 사양

엘리베이터를 타려면 로봇이 이동과 버튼 누르기를 모두 해야 한다. 플랫폼은 Hello Robot Stretch 3(SE3)이다. 차동 구동 베이스에 세로 리프트와 수평 팔이 달려 있어, 바퀴로 버튼 앞까지 간 뒤 리프트와 팔로 누를 수 있다. 표 4는 주요 사양이고, 세부는 부록 A에 있다.

Table: 표 4 로봇 사양 | Table 4 Robot specifications

| 항목 | 사양 |
|:------|:----------------------------|
| 컴퓨터 | Intel NUC 12 (i5-1240P), RAM 16 GB, GPU 없음 |
| 주행 | 차동 구동, 최대 0.3 m/s (설정 0.26) |
| 팔 | 리프트 110 cm, 팔 뻗기 51 cm |
| 센서 | RPLIDAR A1, D435if(헤드), D405(그리퍼) |
| 입출력 | ReSpeaker 마이크, 스피커, 손잡이 |
| 소프트웨어 | Ubuntu 22.04, ROS 2 Humble, Nav2 |

GPU가 없다는 점에 주의한다. 버튼 인식, 사람 추적, 주행이 CPU 하나를 나눠 쓴다.

## 4.2 손잡이

사용자와 로봇을 잇는 손잡이는 맞는 기성품이 없어 직접 만들었다. Autodesk Fusion으로 설계하고 Bambu Lab X1 Carbon으로 출력했다(그림 3, `model/handle1.stl`, `handle2.stl`). 함께 쓰는 클램프 `model/clamp.3mf`는 직접 만든 것이 아니다. MakerWorld에 sweb3791이 올린 G-Clamp deeper(#504560, CC BY-NC-SA)를 그대로 썼다.

![그림 3 자체 제작 손잡이 | Fig. 3 Custom handle](figures/deck/d03-handle.png){width=100%}

**버튼 구성.** 사용자는 버튼을 손으로 더듬어 찾아야 하므로 버튼은 적을수록 좋다. 그래서 버튼을 2개만 두고, 버튼 1이 상태에 따라 다른 뜻을 갖게 했다(표 5).

Table: 표 5 손잡이 입력 | Table 5 Handle inputs

| 입력 | 기능 |
|:------|:----------------------------|
| 버튼 1 | 잠금 해제, 출발 확정, 주행 중 일시정지(실기 미확인), 하차 확정 |
| 버튼 2 | 전방 촬영 후 GPT-4o 설명 낭독 |
| 압력 | 0.8초 안 급상승이면 당김, 정지와 여정 취소 |

**신호 전달.** 손잡이 안의 아두이노(버튼 핀 18, 19, 압력 아날로그 39)가 115200 bps, 10 ms 주기로 한 줄씩 신호를 보낸다.

- 버튼이 눌린 순간: `TRIG,<버튼>,<압력>`
- 그 밖: `DATA,<버튼1>,<버튼2>,<압력>`

판정은 모두 파이썬 쪽(대시보드)이 한다.

**당김 판정.** 압력 센서는 사용자가 손잡이를 급히 당겨 로봇을 세우는 데 쓴다. 쥐고 있는지가 아니라 압력이 오르는 속도를 본다. 천천히 꽉 쥐는 것을 정지 요청으로 잘못 읽지 않기 위해서이다.

- 압력값이 3731에 이르면 판정을 시작한다(무장).
- 무장 뒤 0.80초 안에 4095에 닿으면 당김으로 본다.
- 3158 아래로 내려가면 다시 무장할 수 있다.

**오작동 막기.** 입력이 잘못 읽히지 않도록 세 가지를 막는다.

- 버튼을 누를 때도 압력이 튄다. 그래서 버튼을 누른 뒤 2초 동안은 당김 판정을 잠근다.
- 안내 문구가 나오는 동안 누른 버튼은 무시한다.
- 연타는 1.5초 가드로 막는다.

버튼 2는 "로봇은 정해진 문구만 말한다"는 원칙(5.3절)의 유일한 예외이다. GPT-4o가 만든 설명을 그대로 읽기 때문이다.

**고장 표시.** 기동 뒤 유예 시간이 지나도 손잡이 연결이 없으면 대시보드가 "고장"으로 표시한다.

## 4.3 카메라와 라이다

카메라는 두 대이고 쓰임이 다르다.

- 헤드 D435if(USB3, `/camera/camera/`): 사람 추적과 버튼 2의 전방 촬영.
- 그리퍼 D405(USB2 허브, `image_rect_raw`만 발행): 버튼 인식.

RPLIDAR A1은 주행과 엘리베이터 구간의 여유 거리 확인에 쓴다.

두 카메라는 런치에서 시리얼 번호로 고정한다. 고정하지 않으면 부팅 순서에 따라 몸체와 그리퍼 카메라가 뒤바뀐다.

## 4.4 알려진 물리 제약

하드웨어에는 소프트웨어로 피해 가야 하는 제약이 있다.

- **팔은 좌우로 움직이지 못한다.** 스냅샷 24세트에서 카메라 x좌표가 소수 넷째 자리까지 같았다. 그래서 버튼 정렬은 베이스 회전과 전진으로만 한다.
- **턱은 1 cm까지 넘는다.** 주행 속도 상한은 0.3 m/s이다.
- **배터리 퍼센트가 자주 NaN(값 없음)으로 온다.** 그래서 전압으로 판단한다. `round(NaN)`이 ROS 수신 스레드를 죽여 대시보드의 ROS 기능이 통째로 멎은 적이 있다.

운영 중 카메라, 통신, 부하 쪽 제약은 10.7절과 15.5절에 있다.

# 5. 소프트웨어 구조

그림 4는 전체 구성이다. 손잡이와 마이크의 입력이 상태 전이를 거쳐 대시보드로 간다. 대시보드는 제어권을 Nav2 주행과 엘리베이터 여섯 단계 중 한쪽에만 넘긴다. 그래서 바퀴와 팔에 명령을 보내는 쪽은 늘 하나이다. 그림 4의 ②, ③, ④, ⑥ 칸에 적힌 "고정 거리 기반"은 초기 방식이다. 지금 ②, ④, ⑥은 좌표 목표로 회전·전진·회전을 최대 4회 반복해 맞추고(7.1절), 고정 이동량은 좌표 목표가 없거나 위치를 못 읽을 때(⑥은 좌표 이동이 클램프로 거부될 때도)만 쓴다. ③은 라이다로 문 열림을 판정한다.

![그림 4 SoNA 전체 구성 | Fig. 4 Overall architecture of SoNA](figures/deck/d04-architecture.png){.wide width=100%}

## 5.1 프로세스와 명령 경로

중심은 관제 대시보드(`main.py`, Flask :8080)이다(부록 B 그림 15).

**대시보드가 하는 일.**

- 손잡이 시리얼을 읽어 버튼과 당김을 판정한다.
- 음성 인터페이스(`interface.py --no-hw`), 시각 보조(`vision_assistant.py`), 주행 진단 기록(`robot_diag_nav.py`)을 자식 프로세스로 띄운다.
- 자식에게 표준 입력으로 한 줄 명령(`/goto <호실>`, `/button`, `/pull`, `/vision`)을 넘긴다.
- 자동 여정 중 엘리베이터 앱(:5000)을 켜고 끈다.

음성 인터페이스는 여정의 취소, 일시정지, 확정, 재개를 HTTP(`/auto_cancel`, `/auto_pause`, `/auto_confirm`, `/auto_resume`)로 대시보드에 요청한다.

**로봇을 움직이는 길.** 바퀴와 팔은 모두 ROS 2를 거친다.

- 주행: 음성 인터페이스 안의 Nav2 클라이언트가 `NavigateToPose` 액션을 보낸다. Nav2가 내는 `/cmd_vel`은 `/stretch/cmd_vel`로 이름이 바뀌어(리맵) 드라이버에 간다.
- 엘리베이터 구간: 엘리베이터 앱이 `/stretch/cmd_vel`에 속도를 직접 보낸다. 바퀴 회전량(오도메트리)으로 이동을 확인하고, 라이다로 여유 거리를 본다.
- 팔: `follow_joint_trajectory` 액션으로 움직인다.

**두 가지 충돌.** 이 구조에서는 명령끼리 부딪힐 수 있다.

- 속도 명령을 보내는 프로그램이 8~9개인데, 이 중 하나만 골라 주는 중재 노드(먹스)가 없다. 그래서 제어권 플래그로 한쪽만 보내게 하고, 주행과 엘리베이터 앱을 동시에 돌리지 않는다.
- 팔을 쓰면 드라이버가 position 모드가 되어 바퀴 속도 명령을 거부한다. 그래서 주행 전에 대시보드가 navigation 모드 전환 서비스를 부른다.

**제어권 리스.** 엘리베이터 앱은 여정마다 제어권을 한 번 빌린다. 제어권은 이동권과 라이다 가드 해제를 묶은 것이다. 라이다 가드는 베이스의 안전 가드로, 팔로 버튼을 누르려면 꺼져 있어야 한다. 대시보드의 생존 신호(하트비트)가 끊기면 앱은 스스로 가드를 되살리고 선다.

**프로세스를 나눈 이유.** 프로세스를 하나로 합치지 않은 것은 의도이다.

- 버튼 인식 OCR은 CPU를 크게 쓴다.
- 진단 기록은 진단 대상과 함께 죽으면 안 된다.
- 먹통이 된 앱은 OS 수준에서 강제로 끊을 수 있어야 한다.

## 5.2 상태 기계

로봇이 지금 무엇을 하는 중인지는 상태로 관리한다. 상태가 많으면 어느 입력에서 로봇이 출발하는지 따라가기 어렵다. 그래서 음성 인터페이스는 네 상태만 둔다(그림 5).

- LOCKED: 처음 상태. 버튼 1을 누르면 목적지 입력을 시작한다.
- READY: 목적지를 듣고, 필요하면 후보를 다시 묻고, 출발 확인을 기다린다.
- NAV: 주행 중.
- PAUSED: 일시정지.

목적지 입력, 후보 재질문, 출발 확인은 상태를 늘리지 않고 READY 안의 하위 단계로 처리했다. 그래서 전이 규칙을 코드 한 곳(`interface.py`의 `_handle_button`, `_handle_pull`)에서 읽을 수 있다. 상세 명세는 `interface-spec.md`에 있다. 로봇을 출발시키는 전이는 모두 버튼 1이 필요하다.

![그림 5 상태 기계 | Fig. 5 State machine](figures/deck/d05-state-machine.png){.wide width=100%}

음성으로 받은 목적지는 대시보드의 **자동 여정**으로 넘어간다. 자동 여정은 목적지까지 주행, 엘리베이터 여섯 단계, 도착 안내를 이어서 실행하는 대시보드 기능이다. 당김은 로봇을 세우고 여정을 취소한다(8.4절에서 실기 확인). 주행 중 버튼 1의 일시정지는 실기로 확인하지 않았다.

## 5.3 음성 안내와 고정 문구

사용자는 음성으로만 로봇과 소통하므로, 로봇이 하는 말은 예측 가능해야 한다. 목적지 입력은 그림 6의 순서로 진행된다. LOCKED에서 버튼 1을 누르면 신호음과 함께 "버튼이 눌렸습니다. 어디로 가실 건가요?"라고 묻는다. Google STT가 말을 글자로, GPT-4o-mini가 호실 목록 안의 후보로 바꾸면, 로봇은 "504호(연구실)로 이동할까요? 맞으면 버튼을 눌러주세요."처럼 정해진 문구로 되묻고(모호하면 후보를 불러 다시 묻는다) 버튼 1을 기다린다.

GPT가 만든 자유 문장은 말하지 않는다. 로봇이 하는 말은 고정 문구 23개뿐이며, `interface-spec.md` 13절에 있다.

도착하면 "504호(연구실)에 도착했습니다."처럼 호실 이름을 말한다. 엉뚱한 곳에서 도착 안내를 들어도 사용자가 알아챌 수 있게 하기 위해서이다. 엘리베이터에서는 층 버튼을 누른 직후 "5층입니다. 버튼을 누르면 하차하겠습니다"라고 말한다. 그림 6은 출발부터 도착 안내까지 사용자, 로봇, 엘리베이터가 주고받는 순서이다.

![그림 6 사용자 사용 흐름 | Fig. 6 Interaction sequence from request to arrival](figures/deck/d12-user-flow.png){.wide width=100%}

# 6. 주행

## 6.1 Nav2 설정

Nav2는 로봇 혼자 움직인다고 가정한다. 그대로 쓰면 로봇이 후진하거나 제자리에서 돌아 뒤의 사용자와 부딪힌다. 이 조건을 알고리즘이 아니라 설정으로 표현했다(그림 7, 표 6). footprint, 곧 Nav2가 쓰는 로봇의 바닥 모양을 사용자까지 덮도록 늘리고, 후진과 제자리 회전을 없앴다.

설정은 이 저장소가 아니라 포크 `bell-ha/stretch_ros2`의 브랜치 `bell-ha/human-nav`에 있다. 파라미터 파일 `nav2_params_human.yaml`과 행동 트리 `*_no_backup.xml`이다. 표 6은 기본값에서 바꾼 항목이다.

![그림 7 사용자를 포함한 footprint | Fig. 7 Footprint including the user](figures/deck/d06-footprint.png){width=60%}

Table: 표 6 Nav2 설정 변경 | Table 6 Nav2 parameter changes

| 항목 | 설정 |
|:--------|:----------------------------|
| footprint | 뒤 0.9 m, 왼쪽 0.475 m 확장(1.075 × 0.65 m), 국소 padding 0.08 |
| 후진 | min_vel_x 0, PreferForward 감점 20(기존 5) |
| 복구 | 후진·제자리 회전 제거. 코스트맵 초기화, 5초 대기, 재계획 |
| inflation | 국소 0.35 m, 전역 0.55 m |
| 도착 허용 | 위치 0.03 m, 방향 0.05 rad(2.9°) |
| 속도 | max_vel_x 0.26 m/s, 회전 0.4 rad/s |
| 기타 | A*, bond_timeout 30 s, `human_safety_zone.xacro` |

표의 padding은 footprint 둘레에 더하는 여유이고, inflation은 장애물 둘레에 비용을 둘러 경로가 벽에서 떨어지게 하는 폭이다. 전역 inflation을 넓게 잡아 경로를 복도 중앙으로 유도했다.

**주의.** 궤적 채점(DWB critics)과 전역 경로(SmacPlanner2D)는 footprint를 보지 않아(#168), 사용자를 벽에서 떼어 놓는 보호가 표 6보다 약할 수 있다(9.1절).

**엘리베이터 구간은 Nav2를 쓰지 않는다.** 문 앞 정렬에는 3 cm 정밀도가 필요하다. 그런데 AMCL(라이다로 지도 위 위치를 추정하는 Nav2 구성 요소)의 위치 오차는 1σ 17.8 cm였다(#49). 그래서 문 앞 정렬을 엘리베이터 앱의 좌표 반복 정렬로 옮겼다. 이 구간에서는 후진과 제자리 회전을 허용한다.

## 6.2 보행 흐름 주행

복도에서 사람과 부딪히지 않으려면, 사람이 어느 쪽으로 움직이는지 보고 미리 비켜야 한다. 처리 순서는 다음과 같다.

1. D435if 영상에서 YOLOv8n[17]으로 사람을 검출한다.
2. ByteTrack[16]으로 추적해 지도 좌표의 위치와 속도를 구한다.
3. 로봇 진행 방향과 사람 진행 방향의 각도 차 Δ와 거리로 사람을 접근자, 동행자, 미분류로 나눈다.
4. 분류에 따라 Nav2 목표 앞에 경유지를 넣는다.

그림 8은 분류별 경유지와 동행자 방향의 반영 비율이다.

![그림 8 보행 흐름 주행: 접근자 회피, 동행자 합류, 동행자 반영 비율 | Fig. 8 Flow-aware navigation: yielding, joining, and companion blend ratio](figures/deck/d08-social-nav.png){.wide width=100%}

**접근자(마주 오는 사람, Δ > 90°).** 7 m 안에 들어오면 로봇 오른쪽 0.6 m에 경유지를 둔다. 그 자리가 막혀 있으면 다음 후보를 쓴다.

**동행자(같은 방향 사람, Δ ≤ 90°).** 4 m 안에 있으면 목표 방향 $\hat{g}$와 동행자 방향 $\hat{v}_c$를 섞은 방향 $\mathbf{b}$로 1.5 m 앞에 경유지 $\mathbf{w}_{\mathrm{comp}}$를 둔다. $\mathbf{p}_r$은 로봇 위치이다.

$$\mathbf{b} = (1 - 0.4\cos\theta)\,\hat{g} + 0.4\cos\theta\,\hat{v}_c$$

$$\mathbf{w}_{\mathrm{comp}} = \mathbf{p}_r + 1.5\,\mathbf{b}/\|\mathbf{b}\|$$

동행자 방향의 반영 비율은 $\theta = 0^\circ$에서 최대 40%(`COMPANION_BLEND = 0.4`)이고, $\theta \ge 90^\circ$이면 반영하지 않는다.

**주의.** 사람 추적은 런치에 없어 따로 띄워야 한다. 추적 결과가 발행되지 않으면 경유지 수정은 경고 없이 꺼진다. 엘리베이터 구간에서는 사람 추종을 끈다.

## 6.3 층별 지도와 호실 좌표

층을 옮기면 지도를 바꿔야 하는데, 층마다 좌표계가 다르면 엘리베이터 위치도 층마다 따로 관리해야 한다. 이를 피하려고 모든 층 지도를 5층 좌표계로 통일했다.

**지도 만들기.** 5층 지도를 기준으로, LIMO 로봇(ROS 1 `lidar_mapping`)으로 따로 찍은 1~4층을 5층 지도에 정렬하고 빈 캐빈과 복도를 채운 뒤 5층 좌표계로 옮겼다(그림 9, 절차는 11.4.2~11.4.3절, 회전값은 부록 A). 그 결과 엘리베이터 문 앞과 캐빈의 좌표는 다섯 층이 같다. 하차 뒤 지도를 바꿔도 캐빈 근처의 AMCL 위치가 그대로 유효하다. 자동 정렬이 1층에서 엘리베이터를 화장실 자리에 맞춘 적이 있어, 정렬 후보는 사람이 보고 고른다.

![그림 9 5층 좌표계로 옮긴 층별 지도와 호실 | Fig. 9 Floor maps in the floor-5 frame with registered rooms](figures/deck/d11-floor-maps.png){.wide width=100%}

**호실 좌표 찍기.** 로봇을 끌고 다니지 않고, 층별 지도 PDF에 문 앞을 표시한 뒤 클릭 도구로 좌표와 도착 방향을 찍었다(11.4.4절).

등록한 호실은 1층 12, 2층 17, 3층 27, 4층 27, 5층 28곳, 모두 111곳이다(그림 9). 지도 전환은 런치를 재시작하지 않고 지도 서버 서비스로 한다.

# 7. 엘리베이터 자율 탑승

## 7.1 여섯 단계

엘리베이터는 제조사와 제작 연도마다 제어 방식이 달라 표준 인터페이스에 기댈 수 없다. 그래서 본 시스템은 엘리베이터와 통신하지 않고, 카메라로 보고 팔로 누른다.

대표 시나리오는 1층 104호에서 출발해 1층 복도(약 10 m), 엘리베이터, 5층 복도(약 25 m)를 거쳐 504호에 도착하는 것이다(그림 10). 엘리베이터 구간은 표 7의 여섯 단계로 나뉘며, 코드에서는 장면 0~5로 부른다.

![그림 10 대표 시나리오와 엘리베이터 여섯 단계 | Fig. 10 Representative scenario and six elevator stages](figures/deck/d07-scenario.png){.wide width=100%}

Table: 표 7 엘리베이터 여섯 단계 | Table 7 Six stages of elevator riding

| 단계 | 방법 | 확인과 실패 처리 |
|:--------|:------------------|:------------------|
| ① 호출 | 버튼 앞 정렬, 팔로 15 mm 누르기 | 점등 판정, 변화 없으면 1회 재누르기 |
| ② 문 앞 | 좌표 기준 회전·전진·회전, 최대 4회 | AMCL 기준 2.0~3.6 cm 실적 |
| ③ 대기 | 라이다로 문 열림 판정 | 90초 넘으면 사람 확인 |
| ④ 탑승 | 캐빈 목표 자세(82.1°), 축별 판정 | 여유 거리를 못 재면 정지 |
| ⑤ 층 버튼 | 높이 표 리프트로 누르기, 층 안내 | 점등 판정, 1회 재누르기, 팔 한계면 거부 |
| ⑥ 하차 | 사용자 버튼 뒤 문 앞 좌표로 후진 | 좌표 거부 시 187.5 cm 고정 후진 |

**기본 이동량.** ②, ④, ⑥의 기본 이동량(`SCENE_MOVES`)은 70.0, +187.5, -187.5 cm이다. ②와 ④는 로그의 실측 중앙값(② n=9, ④ n=16)이다(`elevator_button_press/main.py` 2861–2863줄). ⑥은 ④와 같은 두 지점 사이를 반대로 가므로 크기를 맞췄다(⑥ 실측 중앙값 -188.0 cm, n=4). 좌표 목표가 있을 때도 이 값은 쓰인다. 좌표로 계산한 이동량을 이 값의 ±40 cm 안으로 묶는(클램프) 기준이 되기 때문이다. `.claude/` 기록에 나오는 185, 186 cm는 2026년 10월 12일 이전 값이다.

## 7.2 버튼 높이 표

팔이 좌우로 움직이지 못하므로, 베이스를 버튼 앞에 세우고 리프트를 정확한 높이에 맞춰야 누를 수 있다. 5층 승강장 버튼 높이를 고정해 얻은 효과(8.2절)를 모든 버튼으로 넓힌 것이 버튼 높이 표이다(9월 29일 확정).

**주행 중 쓰는 법.** OCR-RCNN이 그리퍼 영상에서 버튼 위치만 찾고, 높이는 표에서 읽는다.

**표를 만드는 법.** 기준 행 하나만 실제로 눌러 높이를 잰다. 다른 행은 사진에서 복원한 행 간 높이 차를 더해 구한다.

$$\mathrm{lift}_r = \mathrm{lift}_1 + (z_r - z_1)$$

절대 높이 대신 차이를 쓰면, 손끝 좌표 변환과 깊이 단위에서 생기는 오차(약 6%)가 지워진다. 그림 11의 왼쪽은 차내 패널의 세 행에 이 식을 적용한 예이다. 기준 행(버튼 2, 5)의 실측 0.930 m에 행 간 차이 +60.6 mm와 -56.8 mm를 더했다. 오른쪽은 7.3절의 점등 판정이다.

![그림 11 버튼 높이 표와 점등 판정 | Fig. 11 Button height table and lamp detection](figures/deck/d09-button-height-lit.png){.wide width=100%}

표 8이 현재 코드의 값이다.

Table: 표 8 버튼 높이 표(리프트, m) | Table 8 Button height table (lift, m)

| 위치 | 버튼 | 리프트 |
|:---------|:---------|:---------|
| 차내 위 행 | 문열림, 3 | 0.991 |
| 차내 기준 행 | 2, 5 | 0.930(실측) |
| 차내 아래 행 | 종, 1, 4 | 0.873 |
| 1층 승강장 | ▲ | 0.830 |
| 2층 승강장 | ▲ / ▼ | 0.944 / 0.884 |
| 3층 승강장 | ▲ / ▼ | 0.837 / 0.775 |
| 4층 승강장 | ▲ / ▼ | 0.855 / 0.794 |
| 5층 승강장 | ▼ | 0.933 |

**주의.**

- 높이는 개루프이다. 곧 리프트를 표값으로 보낼 뿐 센서로 다시 확인하지 않는다. 표가 틀리면 그 층에서는 무조건 실패한다.
- 3·4층 값은 2026년 10월 12일 줄자로 잰 버튼 중심 높이(3층 89.5/83.1 cm, 4층 91.3/85.2 cm)에서 5.75 cm를 뺀 것이다. 실기로 누른 적이 없다(±10 mm).
- 1·3·4층은 신형 패널, 2·5층은 구형 패널이라 높이가 다르다.
- 차내 배치는 `button_layout.json`을 따른다. 파일이 없으면 경고 없이 코드의 하드코딩 배치로 대체된다.

**사진에서 높이 차를 복원하는 법.** 표는 오프라인에서 한 번 만든다.

1. 그리퍼 스냅샷(컬러, 깊이, 카메라 내부값, TF)에서 원 검출로 버튼 후보를 뽑는다. 사진은 누를 때와 같은 팔 조건(리프트·팔 뻗기)에서 찍는다.
2. 후보에 안내판과 빈 칸이 섞이므로, VLM(이미지를 함께 읽는 언어 모델, Claude)에 후보 타일을 보여 버튼인지와 숫자를 판정하게 한다(그림 12).
3. 버튼 점을 3차원으로 복원해 평면을 맞추고, 행과 열로 정렬한다.

![그림 12 버튼 높이 표를 만드는 과정과 VLM이 고른 버튼 | Fig. 12 Pipeline for the button height table with VLM-labeled buttons](figures/deck/d17-height-table-pipeline.png){.wide width=100%}

검증 결과는 다음과 같다.

- 촬영일, 거리, 코드가 다른 독립 측정 3회에서 버튼 간격이 4.8 mm 안에서 일치했다.
- 평면 잔차는 18장 중 13장에서 0.2~0.7 mm였다.
- 표와 사진 복원값의 차이는 2.0~3.4 mm였다.

GPU가 없고 VLM은 클라우드 호출이라 주행 중에는 쓰지 않는다.

## 7.3 점등 판정과 재누르기

팔이 버튼에 닿았다고 엘리베이터가 호출된 것은 아니다. 그래서 누른 뒤 버튼 불이 켜졌는지 사진으로 확인한다.

**판정 방법.** 누르기 직전(A)과 2초 뒤(D)의 사진에서, 버튼 영역 중 밝은 화소(R > 200)의 비율 L을 구한다(그림 11 오른쪽). 다음 중 하나면 점등으로 본다.

- 증가량 ΔL이 10%p 이상이다.
- 누르기 전에는 11% 아래였는데, 누른 뒤 11% 이상이 되었다.

$$\Delta L = L_D - L_A \ge 10\,\%\mathrm{p}$$

저장된 사진에서 꺼진 버튼은 0~9.8%, 켜진 버튼은 13.0~48.8%로 겹치지 않았다. 11%는 두 분포 사이의 경계이다. 차내 패널은 평소에도 링이 빨갛고 그리퍼가 버튼을 가려, 이 방식으로 판정하기 어렵다.

**재누르기.** 변화가 없으면 같은 자리에서 한 번 더 누른다. ①과 ⑤에 모두 적용하며, 2026년 12월 1일 반영했고 실기로 확인하지 않았다.

- 두 번까지만 누른다. 이 건물 버튼은 켜진 상태에서 다시 누르면 취소되기 때문이다.
- 재시도도 실패하면 사람에게 묻지 않고 진행한다.
- 사용자에게 "불이 안 켜졌다"고 말하지 않는다. 변화가 없는데 엘리베이터가 온 회차도 있기 때문이다.

## 7.4 층 확정과 지도 전환

로봇은 자신이 몇 층에 있는지 스스로 알지 못한다. 층을 잘못 알면 틀린 층 지도로 주행해 엉뚱한 곳에 "도착"을 선언한다. 그래서 문이 열린 뒤 사용자가 버튼 1로 하차를 확인한 것을 층 확정의 근거로 삼는다.

1. 하차가 끝나면 현재 층을 목적 층으로 확정한다.
2. 그 층 지도로 바꾼다.
3. 지도 서버의 응답(`ok`, 층 번호)을 확인한다.
4. 확인한 뒤에야 목적지로 출발한다.

출발 층은 운영자가 대시보드에서 골라야 한다. 고르지 않으면 엘리베이터 여정이 거부된다.

# 8. 결과

이 장의 수치는 개발 중 시험에서 얻었다. 조건이 시험마다 달라 성능을 일반화하는 근거로 쓰기 어렵다.

## 8.1 항목별 개선

표 9는 문제를 고치기 전과 후를 항목별로 비교한 것이다. 그림 13은 그중 다섯 항목을 반올림해 막대로 보인 것이다.

![그림 13 주요 결과 | Fig. 13 Main results](figures/deck/d13-results.png){.wide width=100%}

Table: 표 9 항목별 개선 전후 | Table 9 Before-and-after comparison

| 항목 | 전 → 후 | 조건 |
|:------------|:----------|:------------------|
| 승강장 버튼 접촉 | 62% → 90% | 5층 ▼, 13/21 → 9/10, 실기 |
| 버튼 인식 CPU 시간 | 11.38 → 3.98 s | 스레드 4개 제한, 로봇 측정 |
| 한글 호수 인식 | 12/21 → 21/21 | 한글 수사 21건, 문장 시험 |
| 지도 전환 | 3.265 → 0.216 s | 3층, 서비스 호출, 로봇 측정 |
| 코스트맵 드롭 | 838 → 0회 | 8월 10일, 동시 실행 → 순차 운영 |
| 시각 보조 대기 CPU | 43% → 약 0% | 요청 시에만 인코딩 |
| 캐빈 진입 횡오차 | 16.3 → 약 0.9 cm | 좌표 반복 보정, 시뮬레이션 |

두 항목은 읽을 때 주의한다.

- 코스트맵 드롭이 사라진 원인은 주행과 엘리베이터 앱을 동시에 돌리던 부하를 없앤 것이다. 스레드 제한 때문이 아니다.
- 캐빈 횡오차의 개선 전 값은 실제 로그의 방향 오차 4.53°로 계산한 값이다. 개선 후 값은 시뮬레이션 50회의 중앙값(9.1 mm)이며 실기 값이 아니다.

## 8.2 버튼 접촉과 점등

버튼을 정확한 높이에서 누르는 것이 엘리베이터 단계의 첫 관문이다. 여기서는 **접촉 판정**을 쓴다. 팔이 명령한 깊이보다 5 mm 이상 덜 나가면, 무언가에 막힌 것이므로 버튼에 닿은 것으로 본다.

5층 승강장 ▼ 버튼의 누르기 31건을 높이 고정 전후로 나누면 다음과 같다.

- 9월 4일 전 21회: 리프트가 0.900~0.964 m에 흩어져 있었고, 13회 닿았다(62%).
- 9월 4일부터 0.930 m로 고정한 10회: 9회 닿았다(90%).

31건을 사진 복원값 0.9334 m 기준의 높이 차로 나누면, ±6 mm 안에서는 13회 중 12회 닿았다. 19 mm 이상 낮으면 13회 중 5회만 닿았다. 지금 표의 5층 ▼ 값은 0.933 m이다(표 8).

**점등.** 높이를 고정한 뒤 승강장 누르기 21회 중 13회에서 점등을 확인했다. 위 접촉 기준의 13/21과는 숫자만 같은 다른 표본이다. 재누르기를 포함한 기대 점등률은 두 시도가 독립이라는 가정에서 $1-(8/21)^2 \approx 86\%$이며, 실기로 확인하지 않았다.

그림 14의 왼쪽은 높이 고정 전후의 접촉 비율이다. 오른쪽은 고정 뒤 승강장 누르기 21회의 밝은 화소 비율을 누르기 직전과 2초 뒤로 이은 것이다.

![그림 14 높이 고정 전후의 접촉 비율과 고정 뒤 점등 | Fig. 14 Contact rate before and after fixing the lift height, and lamp change after fixing](figures/deck/d10-press-lit-graphs.png){.wide width=100%}

## 8.3 자동 여정 62회

대시보드는 자동 여정마다 단계, 판정, 사람 입력을 블랙박스에 남긴다. 표 10은 기록된 62회가 어느 단계에서 끝났는지 보여 준다.

Table: 표 10 자동 여정 62회의 종료 단계 | Table 10 Final stages of 62 logged journeys

| 끝난 단계 | 횟수 |
|:----------------------------|----:|
| 탑승 지점까지 주행 | 17 |
| ① 호출 / ② 문 앞 / ⑤ 층 버튼 | 10 / 5 / 7 |
| 캐빈 안 이동 중 / ⑥ 하차 | 2 / 1 |
| 하차 뒤 주행 시작 전 | 4 |
| 목적지 주행 | 12 |
| 도착 안내 | 2 |
| 기록 없음 | 2 |

**하차 이후 단계.** 표의 "하차 뒤 주행 시작 전", "목적지 주행", "도착 안내"를 합한 18회가 하차 이후 단계에 도달했다. 같은 층 여정이 일부 섞여 있다. 연구원은 내린 것을 확인한 뒤 여정을 끈 경우가 많다.

**도착 안내 2회.** 둘 다 504호이다. 엘리베이터를 거친 것은 11월 13일(3층에서 5층) 1회이고, 11월 18일은 같은 층 여정이다. 블랙박스 도입 전인 8월 13일 1층에서 5층 504호까지 전 구간 영상이 있고(16.2절), 9월 8일에는 엘리베이터 ①~⑥ 전 구간을 통과했다(연구원 확인, 기록 없음).

**해석에 주의할 줄.**

- 목적지 주행 12회는 모두 사람이 대시보드에서 끊었다. 잘 통과해서 끊은 회차와 포기한 회차를 로그로 가를 수 없다.
- 하차 뒤 주행 시작 전 4회는 Nav2 파라미터 복원에 실패해 주행이 거부된 경우로, 11월 18일 이후 0회이다.
- 11월 18일 이후 여정 7회 중 탑승 지점까지 주행에서 끝난 것은 없다.

## 8.4 보행 흐름 주행과 사용자 확정

보행 흐름 주행과 당김 정지는 실기로 동작을 확인했지만 정량 기록은 없다.

- 접근자 회피: 10월 14일 복도에서 1회 확인했다.
- 동행자 합류: 1명 합류를 실기로 확인했다.
- 여러 사람의 합류와 Nav2 기본 설정 대비 효과는 검증하지 않았다.
- 당김에 의한 정지와 여정 취소는 11월 18일 확인했다.

# 9. 한계와 향후 과제

## 9.1 한계

- **반복 신뢰성.** 같은 조건으로 반복한 시험이 없어 단계별 성공률을 말할 수 없다.
- **탑승 시간.** 문이 닫히기 전에 캐빈 진입 187.5 cm를 끝내지 못해, 사람이 열림 버튼을 눌러 줘야 할 때가 있다.
- **승강장 점등.** 같은 버튼과 높이에서도 21회 중 13회만 켜졌고, 원인을 모른다.
- **Nav2 보호의 실효.** 궤적 채점에 footprint가 쓰이지 않고(#168), velocity smoother(속도 명령을 부드럽게 다듬는 노드)가 기동되지 않는다(#170). 포크의 GitHub 브랜치 기준으로 확인했으며, 로봇에 체크아웃된 판과 같은지는 확인하지 않았다. 사용자 보호가 표 6만큼 강하지 않을 수 있다.
- **일반화.** 높이 표는 패널마다 새로 만들어야 하고, 터치식 패널은 누를 수 없다.
- **코드 구조.** 코드가 세 파일에 몰려 있다(표 28). "버그 먼저, 리팩터 나중" 원칙에 따라 분해는 남겼다.

## 9.2 열린 결함

결함 246건 중 약 170건이 열림 또는 대기이다(상태 칸 기준 추정). 가장 위험한 것은 손잡이 정지가 듣지 않는 #242(④ 탑승 전진 중)와 #243(음성 인터페이스가 죽었을 때)이다. 상위 10건과 실기 시험 방법은 15.2절에 있다.

## 9.3 향후 과제

논문을 투고하려면 조건을 고정한 검증이 필요하다. 같은 경로(1층 104호에서 5층 504호)로 표 11의 세 단계를 거친 뒤 투고한다. 그 전에 #242를 먼저 고친다.

Table: 표 11 향후 검증 계획 | Table 11 Planned evaluation

| 단계 | 방법 | 지표 |
|:-------------|:-------------|:--------------|
| 1. 엘리베이터 반복 | 로봇 단독 20회 이상 | 단계별 성공률, 시간, 실패 원인 |
| 2. 보행 흐름 비교 | Nav2만 / SoNA / 기능 제외 | 최소 거리, 마찰, 합류 |
| 3. 사용자 평가 | SoNA와 흰지팡이, 순서 교차 | NASA-TLX, SUS, 개입 횟수 |

::: onecolumn
:::

# 10. Hello Robot Stretch 3와 ROS 2 기초

이 장은 Stretch 3를 처음 만지는 사람이 이 프로젝트 코드보다 먼저 익힐 바탕이다.

Hello Robot의 공식 문서 주소가 바뀌었다는 점부터 알아 둔다. 2026년 12월 기준 `docs.hello-robot.com`은 Stretch 4 문서이고, 옛 주소(`docs.hello-robot.com/0.3/...`)는 "Page Not Found"를 낸다. Stretch 3 문서는 `docs-arch.hello-robot.com/0.3/`로 옮겨져 있다. 인터넷 예제의 링크가 깨져 있으면 주소의 앞부분만 이렇게 바꿔 본다.

## 10.1 로봇의 층 구조

로봇을 움직이는 명령은 여러 층을 거쳐 모터에 닿는다. 문제가 생겼을 때 어느 층에서 막혔는지 가려야 하므로 층을 먼저 익힌다(표 12).

Table: 표 12 Stretch 3의 층 | Table 12 Software layers of Stretch 3

| 층 | 무엇 | 이 프로젝트에서 만지는 방법 |
|:--|:----------------------|:--------------------------------------|
| 1 하드웨어 | 관절 5종, 센서, 런스톱 버튼 | 전원 스위치, 런스톱, 손으로 밀기(런스톱 중) |
| 2 펌웨어·보정 | 보드 펌웨어, 로봇별 보정값 | 만지지 않는다. `~/stretch_user/`를 백업만 한다 |
| 3 stretch_body | 시리얼로 보드와 통신하는 파이썬 라이브러리 | `stretch_robot_home.py` 같은 명령줄 도구로만 쓴다 |
| 4 stretch_driver | stretch_body를 감싸 ROS 2 인터페이스로 내놓는 노드 | 런치가 `mode:=navigation`으로 띄운다 |
| 5 ROS 2 노드 | 라이다·카메라 드라이버, 지도, 측위, Nav2 | 런치 `stretch_robot_process.launch.xml` 하나로 뜬다 |
| 6 이 프로젝트 | 대시보드, 음성, 엘리베이터 앱, 사람 추적 | `python3`로 직접 실행 |

세 가지를 기억한다.

- 이 프로젝트의 파이썬 코드는 stretch_body를 직접 부르지 않는다. 바퀴와 팔은 모두 stretch_driver를 거친다.
- 예외는 대시보드가 하위 프로세스로 부르는 명령줄 도구 셋(배터리 확인, 프로세스 정리, 홈)이다.
- stretch_body를 직접 쓰는 도구는 바디 락(로봇 하드웨어를 한 프로세스만 쓰게 하는 잠금)을 두고 드라이버와 다툰다(10.7절 2번).

## 10.2 전원을 켜고 처음 할 일

전원을 켠 뒤에는 점검, 정리, 홈의 순서로 한다. 아래 명령은 모두 로봇 터미널에서 런치를 띄우기 전에 실행한다.

```bash
stretch_system_check.py          # 하위 장치 점검, 홈 필요 여부 (처음 받았을 때, 이상할 때)
stretch_robot_battery_check.py   # 전압과 전류 (매번)
stretch_free_robot_process.py    # 다른 프로세스가 쥔 로봇 잠금 해제 (홈 전, 드라이버가 곧 죽을 때)
stretch_robot_home.py            # 관절 영점 찾기 (전원 켤 때마다 한 번, 약 30초, 끝나면 삑)
stretch_robot_stow.py            # 팔을 내리고 그리퍼를 베이스 안으로 (보관, 이동 전)
```

- **이름 차이.** 점검 도구는 문서에 따라 `stretch_robot_system_check.py`로도 적혀 있다. `stretch_`까지 치고 탭으로 깔린 이름을 확인한다.
- **홈.** 공식 문서는 전원을 켤 때마다 한 번 하라고 한다. 리프트, 팔, 손목이 부딪히지 않도록 주변을 비운다. 런스톱, 손으로 밀기, PC 재시작으로는 홈이 풀리지 않는다.
- **프로세스 정리.** 공식 목록에는 설명이 없다. 이 프로젝트에서는 바디 락을 푸는 용도로 쓴다. 대시보드도 런치를 끈 뒤 이 명령을 부른다(`main.py`).

**런스톱.** 런스톱(run-stop)은 헤드 옆의 빛나는 버튼이다. 사람이 손으로 누르는 하드웨어 정지 장치이다.

- 짧게 누르면 삑 소리와 함께 깜박이고, 베이스·리프트·팔의 움직임이 멈춘다. 관절이 손으로 밀리는 상태가 된다.
- 그래서 팔과 리프트가 아래로 내려앉을 수 있다. 누르기 전에 팔 아래에 사람이 없는지 본다.
- 풀 때는 버튼을 2~3초 길게 누른다. 다시 계속 빛나면 풀린 것이다.
- 런스톱 중에는 드라이버가 명령을 거부한다. 상태는 `/is_runstopped` 토픽으로 나온다.
- 이 프로젝트에서 이 토픽을 읽는 것은 엘리베이터 앱뿐이다. 대시보드와 음성 인터페이스는 런스톱이 눌린 줄 모른다(FINDINGS #198).

**수동 조작.** 사람이 로봇을 직접 모는 방법은 세 가지이다.

- 공식 게임패드 도구(`stretch_gamepad_teleop.py`, 드라이버 `mode:=gamepad`)는 쓰지 않는다(14장).
- 런치가 떠 있을 때는 ROS 2로 몬다. 게임패드는 `joy_node`와 `teleop_twist_joy`로 `/stretch/cmd_vel`에 보낸다(11.4.1절의 지도 찍기 명령).
- 키보드는 공식 튜토리얼의 `teleop_twist_keyboard`를 쓴다. 드라이버가 navigation 모드여야 한다.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard cmd_vel:=stretch/cmd_vel
```

수동 조작 중에는 여정을 돌리지 않는다. 속도 명령을 하나만 골라 주는 노드가 없어서 두 명령이 섞인다(5.1절).

**끄기.** 12.3절의 순서로 프로세스를 끈다. 팔을 접고, 운영체제를 종료한 뒤 전원 스위치를 끈다.

## 10.3 드라이버 모드

stretch_driver는 모드에 따라 받는 명령이 다르다(표 13). 모드를 모르면 "명령은 나가는데 로봇이 안 움직이는" 상황을 풀 수 없다.

Table: 표 13 stretch_driver 모드 | Table 13 stretch_driver modes

| 모드 | 공식 정의 | 이 프로젝트 |
|:------------|:-----------------------------------------------|:---------------------------|
| position | 기본 모드. 관절을 위치 명령으로 움직인다. 베이스는 정해진 거리만큼 가고 도는 방식이다 | 쓰지 않는다. 여기 남으면 주행이 안 된다 |
| navigation | position과 같되 베이스가 속도 명령(`cmd_vel`)을 받는다. 0.5초 동안 새 명령이 없으면 부드럽게 선다 | 런치가 이 모드로 띄운다 |
| runstopped | 런스톱이 눌렸다는 표시. 풀릴 때까지 명령을 거부한다 | 표시만 |

trajectory, gamepad 모드는 쓰지 않는다. homing, stowing은 홈·접기 중이라는 표시로, 끝나면 이전 모드로 돌아간다.

포크의 드라이버 코드에서 확인한 사실은 다음과 같다.

- 드라이버 런치의 기본 모드는 `position`이다. 그래서 이 프로젝트의 런치는 `mode:=navigation`을 명시한다.
- 속도 명령은 navigation 모드에서만 받는다. 다른 모드이면 `must be in navigation mode to receive a twist on cmd_vel` 오류를 찍고 버린다.
- 팔 궤적 액션(`follow_joint_trajectory`)은 position, trajectory, navigation 모드에서 모두 받는다.
- 모드 전환 서비스는 `/switch_to_<모드>_mode` 꼴로 navigation, position, trajectory, gamepad의 넷이다. 형은 모두 `std_srvs/srv/Trigger`이다.

**이 프로젝트에서 겪은 일.** 2026년 10월 14일 팔을 쓴 뒤 드라이버가 position 모드에 남아, 화면은 주행 중인데 약 4분 동안 속도 명령이 거부되어 바퀴가 서 있었다. 무엇이 모드를 바꿨는지는 모른다. 이 저장소에는 position 모드로 바꾸는 호출이 없다.

그래서 대시보드는 자동 모드로 바꿀 때와 출발 직전에 `/switch_to_navigation_mode`를 부른다(`main.py`의 `_ensure_navigation_mode`). 이미 navigation 모드여도 불러서 해가 없다. 손으로 되돌리고 확인하는 법은 다음과 같다.

```bash
ros2 service call /switch_to_navigation_mode std_srvs/srv/Trigger
ros2 topic list | grep mode        # 모드 토픽 이름 확인 (코드상 /mode, 공식 문서는 /stretch/mode)
ros2 topic echo /mode --once       # data: navigation 이어야 한다
```

## 10.4 이 프로젝트가 쓰는 ROS 2 인터페이스

ROS 2에서 프로그램은 세 가지 방법으로 주고받는다.

- 토픽: 한쪽이 계속 내보내고 여럿이 받아 본다(센서 값, 속도 명령).
- 서비스: 한 번 묻고 한 번 답을 받는다(모드 전환, 지도 교체).
- 액션: 오래 걸리는 일을 맡기고 진행과 결과를 받는다. 중간에 취소할 수 있다(목적지 주행, 팔 궤적).

표 14는 이 저장소 코드에서 직접 확인한 것만 적었다.

Table: 표 14 이 프로젝트의 ROS 2 인터페이스 | Table 14 ROS 2 interfaces used by this project

| 이름 | 종류, 보내는 쪽 → 받는 쪽, 용도 |
|:------------------------------------|:--------------------------------------------------|
| `/stretch/cmd_vel` | 토픽 Twist. Nav2(`/cmd_vel` 리맵), 엘리베이터 앱, 대시보드, 정지용 `navigation_client` → 드라이버. 바퀴 속도 |
| `/odom` | 토픽 Odometry. 드라이버 → 엘리베이터 앱, 주행 진단, Nav2. 바퀴 이동량. 런치의 `broadcast_odom_tf:=True`로 `odom→base_link` TF도 낸다 |
| `/scan` | 토픽 LaserScan. rplidar → AMCL, Nav2 코스트맵, 엘리베이터 앱. 라이다 거리 |
| `/battery` | 토픽 BatteryState. 드라이버 → 대시보드. 전압·전류. 퍼센트는 NaN일 때가 많다 |
| `/is_runstopped` | 토픽 Bool. 드라이버 → 엘리베이터 앱. 런스톱 상태 |
| `/stretch/joint_states`, `/joint_states` | 토픽 JointState. 드라이버 → joint_state_publisher → 엘리베이터 앱. 관절 값. `wrist_extension`은 `/stretch/joint_states`에만 있다 |
| `/stretch_controller/follow_joint_trajectory` | 액션. 대시보드(팔 수납), 엘리베이터 앱 → 드라이버. 리프트·팔·손목·그리퍼 |
| `/switch_to_navigation_mode` | 서비스 Trigger. 대시보드 → 드라이버. 모드 되돌리기 |
| `navigate_to_pose`, `navigate_through_poses` | 액션. `interface.py` 안의 `navigation_client` → Nav2. 목적지 주행(직행, 경유지) |
| `/amcl_pose` | 토픽. AMCL → 대시보드. 지도 위 현재 위치 |
| `/initialpose` | 토픽. 대시보드(층 전환 때), RViz 2D Pose Estimate → AMCL. 위치 다시 잡기 |
| `/map_server/load_map` | 서비스 LoadMap. 대시보드 → map_server. 층 지도 교체 |
| `/lifecycle_manager_localization/is_active`, `/lifecycle_manager_navigation/is_active` | 서비스 Trigger. 대시보드 → Nav2. 준비 상태 바 |
| `/global_costmap/clear_entirely_global_costmap` | 서비스. 런치의 `global_costmap_cleaner`(5초마다) → Nav2. 남은 장애물 지우기 |
| `/local_costmap/costmap` | 토픽. Nav2 → `navigation_modifier`. 경유지가 지나갈 수 있는 자리인지 확인 |
| `/camera/camera/color/image_raw` | 토픽 Image. D435if → 사람 추적, 시각 보조, 엘리베이터 앱. 헤드 컬러 영상 |
| `/camera/camera/aligned_depth_to_color/image_raw` | 토픽 Image. D435if → 사람 추적. 사람까지 거리 |
| `/camera/camera/depth/color/points` | 토픽 PointCloud2. D435if → Nav2 local costmap. 라이다 높이 밖 장애물 |
| `/camera/gripper_camera/color/image_rect_raw` | 토픽 Image. D405 → 엘리베이터 앱. 버튼 인식 |
| `/camera/gripper_camera/aligned_depth_to_color/image_raw` | 토픽 Image. D405 → 엘리베이터 앱. 버튼까지 거리 |
| `/people_tracker/people`, `/people_tracker/markers` | 토픽 String(JSON), MarkerArray. 사람 추적 → 대시보드, `navigation_modifier`, RViz. 보행 흐름 주행 |
| `/rosout` | 토픽 Log. 모든 노드 → 주행 진단. Nav2 실패 이력 기록 |

- 드라이버 쪽 이름은 포크 코드로 확인했다. 드라이버는 `cmd_vel`을 `/stretch/cmd_vel`로, `joint_states`를 `/stretch/joint_states`로 리맵해 띄운다.
- 드라이버는 이 밖에도 `/stop_the_robot`, `/home_the_robot`, `/stow_the_robot`(Trigger), `/runstop`(SetBool) 서비스를 낸다. 이 프로젝트 코드는 이것들을 부르지 않는다.
- 엘리베이터 앱은 그리퍼 토픽 이름이 부팅마다 달라질 수 있다고 보고, 후보 이름을 모두 구독한다(`elevator_button_press/main.py`의 `GRIPPER_TOPICS`).

## 10.5 작업 공간과 저장소

로봇에는 성격이 다른 폴더 셋이 있다(표 15). 무엇을 빌드하고 무엇을 지키는지가 다르다.

Table: 표 15 로봇 안의 세 폴더 | Table 15 Three locations on the robot

| 위치 | 무엇 | 다루는 법 |
|:-----------------------------------|:----------------------------|:--------------------------------------|
| `~/ament_ws/src/stretch_ros2` | Hello Robot ROS 2 패키지의 포크, 브랜치 `bell-ha/human-nav` | 고치면 `cd ~/ament_ws && colcon build` |
| `~/GitHub/visually-impaired-navigation-robot` | 이 저장소 | 빌드 없음. 가상환경에서 `python3`로 실행 |
| `~/stretch_user/` | 로봇별 보정값, 지도, 로그(Hello Robot 제공, git 밖) | 지우지 않는다. 백업한다 |

**포크.** `bell-ha/stretch_ros2`는 GitHub의 포크 관계가 아닌 독립 저장소이고, 브랜치는 `bell-ha/human-nav` 하나이다.

- 업스트림 `hello-robot/stretch_ros2`의 `humble` 브랜치 2025년 6월 24일 커밋(`24d0323`) 위에 커밋 8개를 얹었다(2026-08-04~12-16).
- 실제로 쓰는 변경은 `nav2_params_human.yaml`, 후진·제자리 회전을 뺀 행동 트리 2개, `navigation_launch.py`의 `bond_timeout` 30초이다. 무엇을 왜 바꿨는지는 포크 README 머리와 6.1절에 있다.
- 포크의 `stretch_description/batch/prince/urdf/stretch_main.xacro`는 이 저장소의 `src/urdf/human_safety_zone.xacro`를 절대경로로 불러온다. 이 xacro가 지금 쓰는 URDF에 반영됐는지는 확인하지 못했다.
- 업스트림은 그 뒤에도 바뀌었다. 2026년 5월에 Nav2 노드들의 `cmd_vel` 리맵을 바꾼 커밋 2건이 있고, 포크에는 없다. 업스트림을 합칠 때는 이 프로젝트 런치의 리맵(`/cmd_vel`→`/stretch/cmd_vel`)과 겹치지 않는지 본다.

**빌드할 때 주의.**

- 포크의 런치 파일은 `find-pkg-share`로 설치 폴더에서 읽힌다. 그래서 고친 뒤 `colcon build`를 해야 반영된다.
- Nav2 파라미터 파일은 이 프로젝트 런치가 `src` 안의 절대경로로 읽는다(`stretch_robot_process.launch.xml` 14줄). 파일을 고치면 런치를 다시 띄울 때 바로 반영된다.

**공식 업데이트.** 공식 문서의 업데이트 방법은 다음과 같다. 필요할 때만 한다.

```bash
pip3 install -U hello-robot-stretch-<패키지>     # 파이썬 라이브러리
REx_firmware_updater.py --recommended            # 펌웨어 권장 버전 확인
REx_firmware_updater.py --install                # 펌웨어 설치
```

- 공식 작업 공간 스크립트(`stretch_install`의 `./stretch_update_ros_workspace.sh`)는 작업 공간을 새로 만들거나 교체한다. 실행하면 포크 체크아웃이 바뀔 수 있다. 먼저 포크의 `git status`를 보고, 실행 뒤 `bell-ha/human-nav`로 돌아와 다시 빌드한다.
- `REx_`로 시작하는 도구는 공장 설정용이다. 공식 문서는 잘못 쓰면 사람이 다치거나 로봇이 상하고, 보정값을 덮어쓸 수 있다고 경고한다. 쓰지 않는다.

**`~/stretch_user/`.** 로봇별 보정 폴더는 `stretch-se3-3145`이고 다시 만들기 어려우므로 16.1절대로 복사한다.

**통신 설정.** `~/.bashrc`(사본 `setup/bashrc.snippet`)가 ROS 2 환경을 정한다.

- `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`이다.
- `FASTRTPS_DEFAULT_PROFILES_FILE`이 `~/.ros/fastdds_no_shm.xml`을 가리킨다. 이 파일은 공유메모리를 끄고, 통신을 이 로봇 안(127.0.0.1)으로만 묶는다.
- 이 설정을 읽지 않은 셸에서 `ros2` 명령을 쓰면 다른 설정으로 통신에 끼어든다. 터미널은 `~/.bashrc`가 적용된 새 창으로 연다.

## 10.6 ROS 2로 로봇 상태를 보는 법

화면이 정상으로 보여도 실제 데이터가 오는지는 따로 확인해야 한다. 아래 명령은 런치가 떠 있을 때 로봇 터미널에서 쓰고, 결과는 표 16으로 읽는다.

```bash
ros2 topic list --no-daemon                    # 어떤 토픽이 있는가
ros2 topic hz /scan                            # 라이다 값이 계속 들어오는가
ros2 topic hz /camera/camera/color/image_raw   # 헤드 카메라
ros2 topic hz /camera/gripper_camera/color/image_rect_raw   # 그리퍼 카메라
ros2 topic echo /mode --once                   # 드라이버 모드
ros2 topic echo /is_runstopped --once          # 런스톱
ros2 topic echo /battery --once                # voltage 를 본다
ros2 topic echo /amcl_pose --once              # 지도 위 위치 (2D Pose Estimate 이후)
ros2 run tf2_ros tf2_echo map base_link        # 지도→로봇 좌표 변환이 이어져 있는가
ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger
ros2 node list --no-daemon | grep camera       # 카메라 노드의 전체 이름
ros2 param get <카메라 노드> serial_no         # 시리얼 고정 확인
rviz2 -d ~/robot_view.rviz                     # 그림으로 보기
```

Table: 표 16 상태를 읽는 법 | Table 16 Reading robot state

| 확인할 것 | 정상 | 아니면 |
|:-------------------|:---------------------------------|:----------------------------------|
| 드라이버 모드 | `navigation` | 10.3절 서비스로 되돌린다 |
| 런스톱 | `false` | 헤드 버튼을 2~3초 눌러 푼다 |
| 배터리 | `voltage`에 값이 있음. `percentage`는 NaN이어도 정상 | 13장의 배터리 항목 |
| `/scan`, 카메라 | `hz`가 계속 숫자를 낸다 | 노드 로그, 아래 10.7절 |
| `map→base_link` | 변환이 출력된다 | RViz에서 2D Pose Estimate |
| Nav2 | `success: True` | 런치 로그에서 Nav2 기동 실패를 찾는다 |
| 카메라 시리얼 | 11.3절의 값 | 런치의 `serial_no` |

**`ros2 node list`를 믿지 않는다.** 이 명령은 기본으로 백그라운드 데몬(ros2 daemon)이 캐시한 목록을 보여 준다.

- 이 로봇에서 데몬이 예전 설정을 들고 있어, 멀쩡한 노드를 "안 보인다"고 답한 적이 있다.
- `ros2 daemon stop`을 한 번 해도 다음 `ros2` 명령이 데몬을 다시 띄운다. 진단은 늘 `--no-daemon`을 붙인다.
- 반대로 노드가 보여도 데이터는 안 올 수 있다. 프로세스가 모두 살아 있는데 `/scan`과 카메라가 끊긴 적이 있다(FINDINGS #35). 데이터는 `ros2 topic hz`로 본다.
- 드라이버 오류는 런치를 띄운 터미널이나 `~/.ros/log/`에 남는다. 바퀴가 안 돌면 `must be in navigation mode`를 먼저 찾는다.

## 10.7 처음 쓰는 사람이 빠지는 함정

각 항목은 증상, 이유, 대처 순서이다. 운영 중 증상별 조치는 15.1절에 있다.

1. **주행 중으로 보이는데 바퀴가 안 돈다.** 드라이버가 position 모드에 남은 것이다. 10.3절대로 되돌린다(FINDINGS F-D).
2. **런치를 띄우자 드라이버나 라이다가 곧 죽는다.** 다른 프로세스가 바디 락을 쥐고 있다. 이 로봇에서는 부팅 때 자동 시작된 `stretch_gamepad_teleop.py`였다. 자동 시작을 끄고 `stretch_free_robot_process.py`를 실행한다(FINDINGS #62).
3. **노드가 안 보이거나, 보이는데 데이터가 없다.** 데몬 캐시이거나 UDP 수신 버퍼가 작아 큰 메시지가 버려진 것이다. `--no-daemon`으로 다시 보고, `sysctl net.core.rmem_max`가 16 MB(16777216)인지 확인한다(FINDINGS #35, `setup/99-ros2-udp-buffers.conf`). 유령 참가자가 보이면 `~/.ros/fastdds_no_shm.xml`이 있는지도 본다.
4. **노트북에서 로봇 토픽이 안 보인다.** 통신을 로봇 안으로만 묶어 두었기 때문이다. 로봇에서 직접 본다. 꼭 원격으로 봐야 하면 `fastdds_no_shm.xml`의 `interfaceWhiteList` 블록을 지우고 전체를 재시작해야 한다.
5. **몸체와 그리퍼 카메라가 뒤바뀐다.** 같은 회사 카메라 둘이라 시리얼을 지정하지 않으면 부팅 순서대로 잡는다. `include` 방식은 인자가 노드까지 가지 않아 그리퍼 노드가 몸체 카메라를 잡은 적도 있다. 직접 `<node>`로 띄우고 `serial_no`를 고정한다(런치 66~73줄).
6. **그리퍼 카메라가 어떤 날은 뜨고 어떤 날은 안 뜬다.** D405가 지원하지 않는 6 fps를 요구했기 때문이다. 프로파일을 지정하지 않고 기본값(848×480, 10 fps)에 맡긴다(DECISIONS #9). D405는 USB2 허브에 물려 있어 대역폭 여유도 적다.
7. **카메라가 USB 목록에서 사라졌다.** 재부팅으로는 돌아오지 않는다. 전원을 끄고 메인 전원을 30초 끊는다. 런치를 자주 재시작하면 리얼센스가 언다. 런치는 두고 앱만 재시작한다.

## 10.8 배우는 순서

처음부터 이 프로젝트 코드를 열면 층이 섞여 보인다. 아래 순서로 아래층부터 올라온다. 1~2주차는 이 프로젝트의 런치와 대시보드를 띄우지 않은 상태에서 한다.

- **1주차 로봇과 안전.** 공식 Getting Started와 하드웨어 안내서, 10.2절 명령. 런스톱을 누르고 2~3초 눌러 푸는 연습은 팔을 내린 상태에서 한다. `~/stretch_user/`를 백업한다.
- **2주차 ROS 2와 드라이버.** ROS 2 튜토리얼(목차의 Getting Started부터 Follow Joint Trajectory까지). 드라이버를 `mode:=navigation`으로 띄워 키보드로 몰고, position 모드에서 주행이 거부되는 것을 직접 본다. 팔에는 주변을 비우고 작은 궤적만 보낸다.
- **3주차 센서와 Nav2.** 튜토리얼의 Sensors, Tf2, Nav Stack. 이 프로젝트 런치를 띄워 RViz에서 2D Pose Estimate와 목표 지정을 하고 10.6절 명령으로 토픽을 확인한다.
- **4주차 이 프로젝트.** 5·6장을 읽고 포크 README와 `nav2_params_human.yaml`을 비교한다. 12·14장을 읽은 뒤 같은 층 주행부터 한다.

참고 링크(Stretch 3 문서, 2026년 12월 확인):

- Getting Started: <https://docs-arch.hello-robot.com/0.3/getting_started/hello_robot/>
- 하드웨어 안내서: <https://docs-arch.hello-robot.com/0.3/hardware/hardware_guide_stretch_3/>
- 명령줄 도구: <https://docs-arch.hello-robot.com/0.3/developing/cli/>
- 소프트웨어 업데이트: <https://docs-arch.hello-robot.com/0.3/software/updating_software/>
- ROS 작업 공간 교체: <https://docs-arch.hello-robot.com/0.3/installation/ros_workspace/>
- ROS 2 튜토리얼 목차: <https://docs-arch.hello-robot.com/0.3/ros2/getting_started/>
- Robot Driver: <https://docs-arch.hello-robot.com/0.3/ros2/robot_drivers/>
- 업스트림 저장소: <https://github.com/hello-robot/stretch_ros2> (브랜치 `humble`)
- 이 프로젝트의 포크: <https://github.com/bell-ha/stretch_ros2/tree/bell-ha/human-nav>

# 11. 처음 설치

새 로봇에 설치하거나 저장소를 새로 받았을 때 한 번 한다. 이 저장소는 colcon 패키지가 아니라 `python3`로 직접 실행하는 스크립트 프로젝트이다. 대상은 Ubuntu 22.04와 ROS 2 Humble이 깔린 Stretch이고, 모든 작업은 로봇에서 직접 한다.

## 11.1 경로는 바꾸지 않는다

코드 여러 곳이 아래 절대경로를 그대로 쓴다. Stretch 기본 사용자 `hello-robot`과 이 위치를 지키면 고칠 것이 없다. 표 17은 그 경로와 쓰는 곳이다.

Table: 표 17 하드코딩된 경로 | Table 17 Hard-coded paths

| 경로 | 쓰는 곳 |
|:----------------------------------------------|:-------------------------------------------|
| `/home/hello-robot/GitHub/visually-impaired-navigation-robot` | 런치 파일의 지도 경로, 대시보드 런치 버튼, `interface.py`의 `.env` 경로 |
| `/home/hello-robot/ament_ws/src/stretch_ros2` | 런치 파일의 Nav2 파라미터, `navigation_client.py`의 BT xml, `main.py`의 파라미터 읽기 |

다른 위치에 두려면 `git grep -n /home/hello-robot -- '*.py' '*.xml'`로 나오는 13줄을 모두 고친다. 대상 파일은 6개이다: 런치 파일, `main.py`, `interface.py`, `navigation_client.py`, `tools/ablation.py`, `snapshots/vlm_mapping/grasp_offset.py`.

## 11.2 저장소 밖 준비물

저장소만 받아서는 돌지 않는다. 표 18은 따로 받거나 설정해야 하는 것이고, 번호는 아래 명령의 번호와 같다.

Table: 표 18 저장소에 없어 따로 받는 것 | Table 18 Items outside the repository

| 번호 | 무엇 | 하는 법 |
|:--|:-------------------|:---------------------------------------------------|
| 1 | 이 저장소 | 아래 1번 |
| 2 | Nav2 설정 포크 | 아래 2번 |
| 3 | 시스템 설정 4개 | 아래 3번(`setup/README.md`와 같음) |
| 4 | 파이썬 가상환경 | 아래 4번 |
| 5 | OpenAI 키 | `src/.env`에 `OPENAI_API_KEY=...` 한 줄. 커밋 금지(.gitignore에 있음) |
| 6 | 버튼 인식 모델 | 아래 6번 |
| 7 | ffmpeg | `sudo apt install ffmpeg`. 음성 합성 변환(`interface.py`, `vision_assistant.py`) |
| 8 | Vosk 한국어 모델 | `vosk-model-small-ko-0.22`를 `~/.cache/vosk/`에 풂. 오프라인 음성 인식 |
| 9 | 사람 추적 모델 | `people_tracker/`에서 처음 실행할 때 ultralytics가 `yolov8n.pt`를 받음(인터넷 필요) |

```bash
# 1. 저장소
git clone git@github.com:bell-ha/visually-impaired-navigation-robot.git \
    ~/GitHub/visually-impaired-navigation-robot

# 2. Nav2 설정 포크 (Hello Robot 기본 설치의 stretch_ros2 를 바꾼다)
cd ~/ament_ws/src/stretch_ros2
git remote add mine git@github.com:bell-ha/stretch_ros2.git && git fetch mine
git checkout -b bell-ha/human-nav mine/bell-ha/human-nav
cd ~/ament_ws && colcon build

# 3. 시스템 설정 (setup/README.md 와 같다)
cd ~/GitHub/visually-impaired-navigation-robot/setup
cp fastdds_no_shm.xml ~/.ros/
sudo cp 99-ros2-udp-buffers.conf /etc/sysctl.d/ && sudo sysctl --system
cat bashrc.snippet >> ~/.bashrc
cp ../src/blind_nav_system/rviz/robot_view.rviz ~/

# 4. 가상환경
cd ~/GitHub/visually-impaired-navigation-robot/src/blind_nav_system
python3 -m venv --system-site-packages venv
source venv/bin/activate && pip install -r requirements.txt

# 6. 버튼 인식 모델
cd blind_nav_system/elevator_button_press
git clone https://github.com/zhudelong/ocr-rcnn-v2.git
#   detection_graph_640x480.pb, ocr_graph.pb 를
#   ocr-rcnn-v2/src/button_recognition/scripts/ocr_rcnn_lib/frozen_model/ 에 둔다
```

- 6번의 모델 파일은 ocr-rcnn-v2 README가 가리키는 Google Drive에서 받는다: <https://drive.google.com/file/d/1FVXI-G-EsCrkKbknhHL-9Y1pBshY7JCv/view?usp=sharing>
- `ocr-rcnn-v2/`는 `.gitignore`에 있는 별도 저장소이다. 이 저장소에 커밋하지 않는다.
- `requirements.txt`에는 `scipy`, `flask-socketio`를 추가했다. 목록에 있지만 import하지 않는 것(`open3d`, `typing_extensions`, `gdown`, `imageio`)도 남아 있다.
- RViz가 snap 라이브러리 충돌로 안 뜨면 `~/.bashrc`에 다음 두 줄이 있는지 본다(`bashrc.snippet`에 포함).

```bash
export LD_LIBRARY_PATH=$(echo $LD_LIBRARY_PATH | tr ":" "\n" | grep -v "/snap/" | tr "\n" ":" | sed "s/:$//")
export LD_PRELOAD=/lib/x86_64-linux-gnu/libpthread.so.0
```

## 11.3 다른 Stretch로 옮길 때

아래 값은 이 로봇(`stretch-se3-3145`)의 하드웨어에 묶여 있다. 로봇이 바뀌면 각각 새 값으로 고친다.

- **카메라 시리얼.** `src/blind_nav_system/launch/stretch_robot_process.launch.xml`의 `serial_no`이다. 지금 값은 몸체 D435if `250222073610`, 그리퍼 D405 `130322271074`이다. 확인은 `rs-enumerate-devices -s`로 한다. D405 프로파일은 지정하지 않는다(지원: Depth 480×270의 60/30/15/5 fps, Color 1280×720의 15/10/5 fps, 6 fps 없음). 깊이 파라미터 이름은 `depth_module.depth_profile`이다.
- **손잡이 아두이노 포트.** 대시보드 `main.py`의 `SERIAL_PORT` = `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0`이다. by-id 경로라 재부팅해도 바뀌지 않는다. `interface.py`의 `--hw-port` 기본값도 같지만, 대시보드가 `--no-hw`로 띄우므로 쓰이지 않는다. 아두이노 스케치는 `tools/hardware/signal_to_python/signal_to_python.ino`이다.
- **마이크와 스피커.** ReSpeaker 4 Mic Array(index 5), 내장 HDA Intel PCH ALC256(index 0)이다. 시각 보조도 스피커 index 0을 쓴다.
- **로봇 보정값.** `~/stretch_user/`(Hello Robot 제공, git 밖).

## 11.4 건물이 바뀔 때

건물이 바뀌면 지도, 호실 좌표, 엘리베이터 좌표, 버튼 높이 표를 모두 다시 만든다. 아래 순서로 한다.

### 11.4.1 지도 찍기(SLAM)

로봇에서 직접 한다. 드라이버, 라이다, SLAM, RViz를 띄우고 게임패드로 천천히 몰며 찍은 뒤 저장한다.

```bash
ros2 launch stretch_core stretch_driver.launch.py mode:=navigation broadcast_odom_tf:=True
ros2 run rplidar_ros rplidar_composition --ros-args -p serial_port:=/dev/hello-lrf \
  -p serial_baudrate:=115200 -p frame_id:=laser -p angle_compensate:=true
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  -p odom_frame:=odom -p base_frame:=base_link -p scan_topic:=/scan -p mode:=mapping \
  -p use_sim_time:=false -p min_laser_range:=0.8 -p max_laser_range:=15.0 \
  -p minimum_travel_distance:=0.1 -p minimum_travel_heading:=0.1 \
  -p map_update_interval:=0.5 -p transform_timeout:=0.2
ros2 run rviz2 rviz2 -d src/blind_nav_system/config/mapping/mapview.rviz
# 조종: 게임패드(권장, LB 데드맨, 0.25 m/s) 또는 키보드
ros2 run joy joy_node
ros2 run teleop_twist_joy teleop_node --ros-args \
  --params-file src/blind_nav_system/config/mapping/gamepad_xbox.yaml -r /cmd_vel:=/stretch/cmd_vel
# 저장 (포즈그래프도 같이 저장해 두면 다음에 이어 찍을 수 있다)
ros2 run nav2_map_server map_saver_cli -f ~/GitHub/visually-impaired-navigation-robot/src/blind_nav_system/maps/<이름>
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '<경로>/<이름>'}"
```

확인할 것:

- **`angle_compensate:=true`를 빼지 않는다.** 빼면 빔 수가 950~956개로 흔들려, slam_toolbox가 "expected 942"를 내며 모든 스캔을 거부한다. 겉으로 보이는 증상은 "지도가 안 커진다"뿐이다. 켜면 1080개로 고정된다.
- **`min_laser_range`는 장소에 맞춘다.** 복도는 0.8, 엘리베이터 캐빈 같은 좁은 공간은 0.3이다. 0.8이면 캐빈 벽이 통째로 버려진다.
- **뒤따르는 사람이 벽으로 찍히면** `laser_filters`로 뒤 ±60°를 자른다(`config/mapping/laser_rear_cut.yaml`, 스캔 토픽 `/scan_rear_cut`). `replace_with_nan: true`가 필수이다. 라이다 0°가 로봇 뒤쪽이다(base_link→laser 180°).
- **기존 지도는 이어 찍을 수 없다.** 포즈그래프가 저장돼 있지 않기 때문이다. 지금 방법은 새로 찍은 뒤 이미지로 정합하는 것이다.

### 11.4.2 LIMO로 찍기(1~4층에 쓴 방법)

1~4층은 빌린 LIMO 로봇(ROS 1)으로 찍었다. 차번호 9313, 상자번호 2715이고, 사용자는 `wego`이다. 바탕화면 아이콘은 `~/limo_start_shortcut/bashes/`의 스크립트를 실행한다.

1. `limo_bringup_without_tf` 아이콘으로 로봇과 센서를 켠다. 창을 닫지 않는다.
2. `lidar_mapping` 아이콘으로 맵핑을 켜고, RViz를 보며 공간을 천천히 한 바퀴 돈다.
3. 두 창을 켜 둔 채 저장한다. 맵핑을 먼저 끄면 저장할 지도가 없다. 아이콘 저장은 늘 `test_map`으로 덮어쓰므로, 이름을 붙이려면 터미널에서 저장한다.

```bash
rosrun map_server map_saver -f "$(xdg-user-dir DESKTOP)/floor3_map"
```

4. 저장된 yaml의 `image:`는 절대경로이다. 저장소에 넣을 때 `image: floorN.pgm`으로 고친다.

### 11.4.3 정렬과 편집

LIMO 지도는 층마다 원점과 방향이 다르고 일부가 비어 있다. 5층 지도를 기준으로 채우고 5층 좌표계로 옮긴다. 도구는 `tools/map_align/`이다.

1. **정렬 후보 만들기.** `align_to_floor5.py --target floorN.yaml --out <폴더>`로 정렬 후보 그림을 낸다. 1등 후보가 틀릴 수 있으므로 사람이 보고 `--pick N`으로 고른다.
2. **GIMP 3로 붙이기.** 정렬본의 필요한 부분을 복사해 대상에 "제자리에 붙여넣기"(Cmd+Option+V) 하고 아래로 합친다. 손질은 연필(Hardness 100, dynamics 해제)로만 한다. 색은 길 254, 벽 0, 모름 205이다. 이미지 크기 변경과 자르기는 origin을 틀어지게 하므로 하지 않는다. 내보내기는 회색조 `.pgm` Raw이다.
3. **검사.** 값이 0/205/254뿐인지, 문 앞과 캐빈이 이어지는지 확인한다. 253이나 255로 칠한 칸은 254로 정리한다. map_server는 89 이하를 벽, 205 초과를 길, 나머지를 모름으로 읽는다.
4. **5층 좌표계로 옮기기.** 다음 명령으로 옮긴다: `reproject_to_floor5.py --src floorN.yaml --affine transforms_20261111.json --floor floorN`.

### 11.4.4 호실 좌표

도구는 `tools/floor_points/`이고, 원리와 주의는 그 폴더 README에 있다.

1. `make_map_pdf.py`로 층별 PDF를 만들고, 펜으로 문 앞을 표시한다.
2. `make_point_tool.py`로 만든 HTML에서 클릭(방향 0°) 또는 드래그(도착 방향)로 찍는다. 사각형이 빨강이면 벽에 닿은 것이니 방향을 돌린다. 사각형은 로봇과 사용자를 합친 모양(뒤 0.98 m, 왼쪽 0.56 m)이다.
3. 저장한 JSON을 `import_points.py <JSON>`으로 미리 보고, `--apply`로 `config/location.yaml`에 반영한다. `.bak-날짜` 사본이 남는다.
4. 층마다 몇 곳을 실제로 주행해 확인한다. 확인하기 전까지는 사람이 옆에서 지켜본다.

2026년 11월 11일 판의 PDF와 JSON은 `tools/floor_points/data/`에 있다. 다시 반영하면 지금 `location.yaml`과 같다.

### 11.4.5 엘리베이터 쪽

엘리베이터 관련 값은 다음 파일에 있다.

- 문 앞과 캐빈 목표: `elevator_button_press/scene_targets.yaml`
- 버튼 배치: `button_layout.json`, 조준 보정: `aim_trim.json`
- 높이 표: `elevator_button_press/main.py`의 `LIFT_HALL_BY_FLOOR`와 행 앵커(`LIFT_ROW1_M`)

좌표 목표를 옮기면 `SCENE_MOVES`도 같이 옮긴다. 캐빈 지도는 `cabin_mapping/`으로 만든다. 런치를 켠 채 게임패드로 사람이 움직이며 `cabin_capture.py`로 기록하고, `cabin_render.py`로 오프라인 렌더한다.

# 12. 실행과 종료

평소에는 대시보드 하나만 띄운다. 음성 인터페이스, 시각 보조, 주행 진단은 대시보드가 띄우고, 엘리베이터 앱은 여정이 켜고 끈다. 따로 띄우는 것은 런치(대시보드 버튼으로도 됨)와 사람 추적뿐이다.

## 12.1 매번 실행하는 순서

각 단계의 명령은 12.2절에 같은 번호로 있다.

1. **로봇 점검과 홈.** 배터리 전압을 확인하고 관절을 홈 위치로 보낸다.
2. **대시보드 실행.** 브라우저로 `http://<로봇IP>:8080`을 연다.
3. **런치 기동.** 대시보드의 ROS2 Launch 버튼(또는 터미널)으로 드라이버, 라이다, 카메라, 지도 서버, AMCL, Nav2를 띄운다.
4. **초기 위치 지정.** RViz에서 2D Pose Estimate로 로봇 위치를 찍는다. 여정은 초기 위치를 스스로 잡지 않기 때문이다.
5. **현재 층 선택.** 대시보드에서 고른다. 안 하면 엘리베이터 여정이 거부된다. 4와 5는 서로를 대신하지 못한다.
6. **사람 추적(보행 흐름 주행을 쓸 때만).** 사람 추적을 띄우고 대시보드 토글을 켠다.
7. **출발.** 대시보드가 자동 모드인지 확인하고 목적지를 골라 출발한다. 손잡이 버튼 1과 음성으로도 출발할 수 있다.

출발 전에 눈으로 네 가지를 본다.

- 로봇이 엘리베이터 밖 복도에 있는가.
- 팔이 접혀 있는가.
- 손잡이가 연결돼 있는가(대시보드 손잡이 칸). 손잡이가 끊겨 있어도 여정은 경고만 하고 시작된다. 그때 정지 수단은 대시보드 취소와 런스톱(로봇 몸체의 정지 버튼)뿐이다.
- 엘리베이터 여정이면 사람이 옆에서 런스톱에 손을 둘 수 있는가.

## 12.2 명령어

```bash
REPO=~/GitHub/visually-impaired-navigation-robot
PKG=$REPO/src/blind_nav_system
APP=$PKG/blind_nav_system

# 1. 점검과 홈: 10.2절의 명령 (대시보드 오른쪽 패널 버튼도 같은 일을 한다)

# 2. 대시보드
source /opt/ros/humble/setup.bash
source $PKG/venv/bin/activate
cd $APP && python3 main.py

# 3. 런치 (대시보드 버튼 대신 터미널로): 드라이버, 라이다, 카메라 2대, map_server, AMCL, Nav2
ros2 launch $PKG/launch/stretch_robot_process.launch.xml
#    ROS 패키지로 등록돼 있지 않아 'ros2 launch blind_nav_system ...' 형태로는 안 뜬다

# 4. RViz (대시보드 RViz2 버튼과 같다)
rviz2 -d ~/robot_view.rviz

# 6. 사람 추적
cd $APP/people_tracker && ./run.sh
```

- **사람 추적 확인.** `/people_tracker/people`(JSON: 위치, 속도, 분류, 거리)과 `/people_tracker/markers`(RViz, 빨강 접근자, 초록 동행자, 파랑 미분류)가 나와야 한다. 대시보드의 보행 흐름 칸이 '미기동'이면 이것부터 본다.
- **주행 속도.** 대시보드의 속도 슬라이더(0.10~0.30 m/s)는 Nav2의 `FollowPath.max_vel_x`와 `FollowPath.max_speed_xy`를 함께 바꾼다. velocity smoother가 기동되지 않으므로(9.1절), 0.26 m/s를 넘기면 실제로 빨라진다. 여정 중에는 바꿀 수 없다.

## 12.3 종료 순서

프로세스가 남으면 다음 실행 때 명령을 보내는 쪽이 둘이 된다. 아래 순서로 끄고 마지막에 남은 것을 확인한다.

1. **여정 종료.** 완료를 기다리거나 대시보드 안내 화면에서 취소한다. 엘리베이터 앱은 여정이 끈다. 다만 ④나 ⑥이 실패해 구조 모드(`_rescue_hold`)가 되면, 사람이 로봇을 빼낼 수 있도록 앱을 살려 둔다. 로봇을 안전한 곳으로 옮긴 뒤 대시보드에서 직접 끈다.
2. **런치 정지.** 대시보드 오른쪽 패널에서 끈다. 터미널로 띄웠으면 그 터미널에서 Ctrl+C.
3. **대시보드 종료.** `main.py` 터미널에서 Ctrl+C. 자기가 띄운 자식은 정리하지만 엘리베이터 앱은 건드리지 않는다.
4. **남은 프로세스 확인.** 아래 명령의 결과가 비어 있어야 한다.

```bash
pgrep -af interface.py                                   # 비어 있어야 한다
pgrep -af "vision_assistant|elevator_button_press|people_tracker|robot_diag_nav"
kill <PID>                                               # 남았으면 PID 를 보고 하나씩
```

## 12.4 디버그 전용 실행

아래는 부품 하나를 따로 시험할 때만 쓴다. 대시보드가 떠 있는 동안에는 띄우지 않는다. 이미 떠 있는 엘리베이터 앱은 여정이 그대로 다시 쓰므로, 디버그가 끝나면 끈다.

```bash
source /opt/ros/humble/setup.bash && source $PKG/venv/bin/activate && cd $APP
python3 interface.py                         # 음성 인터페이스 단독, 손잡이 시리얼을 직접 읽음
python3 vision_assistant.py                  # 시각 보조 단독, Enter 로 전방 분석
python3 elevator_button_press/main.py        # 엘리베이터 앱 :5000 (버튼 티칭, 디버그)
```

엘리베이터 앱 화면은 로봇에서 `http://localhost:5000`(자동으로 열림), 현장에서는 `http://<로봇IP>:5000`이다. 표 19는 문제를 찾을 때 쓰는 진단 도구이다.

Table: 표 19 진단 도구(`$APP` 기준) | Table 19 Diagnostic tools

| 명령 | 용도 |
|:-----------------------------------|:-----------------------------------------------|
| `tools/journey_report.py` | 여정 블랙박스 판독(최신 1건, `--all` 전체 표, `--no-logs` 빠르게) |
| `tools/press_lit_report.py` | 누르기 점등 집계 |
| `robot_diag.py`, `robot_diag_nav.py` | 로봇 상태 진단, 주행 진단(`/rosout` 실패 이력) |
| `tools/audio_web_test.py` | 마이크 레벨과 스피커 440 Hz 확인 웹 도구 |
| `tools/mouse_teleop.py`, `tools/armleft.py` | 마우스 원격 조종, 팔과 리프트 조작 |
| `tools/run_test_panels.py` | 버튼 패널 배치 추론 결과 이미지 저장 |
| `tools/hardware/input.py`, `input_bridge.py` | 아두이노 시리얼 읽기(대시보드가 같은 포트를 쓰면 끄고 쓴다) |

## 12.5 여정 기록 읽기

여정이 실패하면 블랙박스로 어디서 왜 멈췄는지 본다. 여정마다 `~/.ros/journey/*.jsonl`이 생긴다.

1. `python3 tools/journey_report.py`로 최신 1건을 본다.
2. `--all`로 실행별 한 줄 요약과 단계별 실패 빈도를 본다.
3. 범위를 좁히려면 `--before 30 --after 10 --max-lines 400`을 쓴다.

판독할 때 주의할 점은 다음과 같다.

- "목적지 도착 실패"를 주행 실패로 읽지 않는다. `run_end.exit_cause.kind`와 `ev=human` 레코드를 먼저 본다.
- 한 사건이 jsonl에 두 번(`step`, `human`), system 로그에 한 번 찍힌다. 사건 수는 `ev=="step"`만 센다.
- '기록 손실' 줄(dropped, write_errors, seq 구멍)이 0이 아니면 판독을 덜 믿는다. `run_end`가 없는 파일에는 이 줄이 안 나온다.
- '코드 정체'에 stale이 뜨면, 그 여정은 디스크의 지금 코드가 아닌 코드로 돈 것이다.

## 12.6 설정 파일

표 20은 운영 중 고칠 일이 있는 설정 파일과 그 내용이다.

Table: 표 20 설정 파일 | Table 20 Configuration files

| 파일 | 내용 |
|:-------------------------------------------|:-----------------------------------------------|
| `$PKG/config/location.yaml` | 목적지 이름 → 좌표(호실 111곳 + 엘리베이터 3항목). 코드가 읽는 유일한 목적지 표 |
| `$PKG/maps/floor1~5.*`, `itrc.*` | 층별 지도(5층 좌표계), 시연장 지도 |
| `$APP/elevator_button_press/scene_targets.yaml` | 문 앞(②⑥), 캐빈(④) 좌표 목표: 다섯 층 공용 |
| `$APP/elevator_button_press/button_layout.json`, `aim_trim.json` | 차내 버튼 배치, 조준 보정 |
| `~/.ros/fastdds_no_shm.xml` | FastDDS 공유메모리 끄기(사본 `setup/`). 대시보드가 환경 변수로 주입 |
| `~/ament_ws/src/stretch_ros2/stretch_nav2/config/nav2_params_human.yaml` | Nav2 설정(포크) |

# 13. 관제 대시보드

운영자는 대시보드 하나로 로봇을 다룬다. 브라우저 주소는 로봇에서 `http://localhost:8080`, 현장 핫스팟에서는 `http://<로봇IP>:8080`이다. 로봇이 연결되지 않으면 상태 칸이 '연결 끊김'으로 나온다. 표 21은 화면별로 하는 일이다.

Table: 표 21 대시보드 화면 | Table 21 Dashboard views

| 화면 | 하는 일 |
|:-----------------|:----------------------------------------------------------|
| 안내 | 현재 층 선택, 목적지, 출발, 확인(다음), 취소. 여정 중 지금 할 일을 크게 표시 |
| 관제 로그 | 단계와 판정 기록(주행, 엘리베이터, 메인, 인터페이스 필터) |
| 엘리베이터 | 그리퍼 카메라, 버튼 인식, 누르기 |
| 보행 흐름 주행 | 사람 추적, 분류, 경유지, 최근 판단 |
| 오른쪽 패널 | ROS2 Launch와 RViz2 시작·정지, 배터리 확인(전압, 전류), 프로세스 정리, 홈 위치 |

화면을 읽을 때 알아 둘 것:

- **준비 상태 바.** 상단에 측위(AMCL), 배터리, 손잡이, Nav2, 엘리베이터 앱, 그리퍼 카메라의 여섯 신호를 보여 준다. 손잡이 칸이 '고장'이면 당김 정지가 없는 상태이다.
- **배터리.** 전압만 표시하고 경고선은 없다. 로봇 LED가 2초 주기로 노랗게 깜박이면 저전압이다. 충전기는 NOCO Genius10(12 V AGM 모드)이다. 공식 문서는 로봇이 켜진 동안 충전기를 "Supply" 모드로 두라고 한다. 이 충전기에 같은 모드가 있는지는 설명서로 확인한다.
- **화면 밝기.** 로봇 화면을 밝게 하려면 `xrandr --output HDMI-1 --brightness 1.5`.

# 14. 하지 말 것

사람이 손잡이를 잡고 뒤에 서 있는 로봇이다. 아래는 사고가 났거나 날 뻔한 것, 또는 그럴 수 있는 것이다.

**여정과 엘리베이터**

- **여정을 엘리베이터 안에서 시작하지 않는다.** 복도에서 시작한다. 캐빈 안에서 시작하면 하차가 좌표를 쓰지 못하고 고정 187.5 cm 후진으로 떨어진다.
- **이동 단계(② 문 앞, ④ 탑승, ⑥ 하차)를 중간부터 재개하지 않는다.** 사람을 경계 자리로 옮긴 뒤 다음 단계부터 한다.
- **정상 완료가 아닌 여정 뒤에 현재 층을 그대로 두지 않는다.** 다음 여정 전에 대시보드에서 다시 고른다(#233, 15.3절).
- **⑥ 하차 때 사용자가 서는 자리를 정해 두지 않았다.** ⑥은 사용자를 태운 채 로봇이 후진하는 유일한 구간이다. 운영 중 사용자에게 로봇 옆으로 비켜서도록 안내했는지 기록이 없다. 다음 실기 전에 정한다.
- **엘리베이터 앱 화면(:5000)을 여정 중에 조작하지 않는다.** 앱에는 여정 잠금이 없다(#210). 9월 23일 사람이 앱 화면에서 단계를 바꿔, 베이스가 약 2.8 m 이동하고 300° 넘게 회전한 사고가 있었다.
- **라이다 가드를 엘리베이터 구간에서 켜지 않는다.** 팔을 쓰려면 꺼져 있어야 한다. 켜면 버튼을 누르지 못한다.

**프로세스**

- **주행과 엘리베이터 앱을 동시에 돌리지 않는다.** 과부하로 센서 데이터가 밀리고 로봇이 멈춘다.
- **`interface.py`를 따로 띄우지 않는다.** 둘이 살면 Nav2에 목표를 보내는 쪽도 둘이 된다.
- **런치를 자주 재시작하지 않는다.** 리얼센스가 언다. 앱만 재시작한다.
- **`~/.local/bin/stretch_gamepad_teleop.py`를 쓰지 않는다.** 로봇 바디 락과 시리얼을 물어 런치의 드라이버를 죽인다. 자동 시작(`~/.config/autostart/hello_robot_gamepad_teleop.desktop`)에도 등록돼 있으니 떠 있지 않은지 본다.

**팔과 정지**

- **누르는 중인 팔을 화면 정지로 멈출 수 있다고 믿지 않는다.** 팔은 런스톱으로만 멈춘다. 런스톱을 누르면 팔이 내려앉으므로, 누르기 전에 팔 아래에 사람이 없는지 본다(10.2절).
- **취소 뒤 팔이 자동으로 접힌다고 믿지 않는다.** 대시보드의 팔 수납을 직접 누른다(#9, #79).

**값**

- **이미 켜진 버튼을 다시 누르지 않는다.** 이 건물 버튼은 다시 누르면 취소된다.
- **누르기 깊이 15 mm를 줄이지 않는다.** 그것이 버튼 스트로크 전부이다.
- **Nav2 footprint 뒤 0.9 m를 줄이지 않는다.** 그 자리가 사용자이다.
- **높이 표의 앵커를 "성공한 누르기의 평균"으로 다시 잡지 않는다.** 접촉 판정은 "막혔다"는 뜻이지 "맞는 버튼을 눌렀다"는 뜻이 아니다. 성공한 높이가 64 mm나 흩어져 있다.
- **리프트 높이 문턱 세 개 중 하나만 바꾸지 않는다.** 순서는 명령 데드밴드 3 mm ≤ 판정 허용폭 3 mm < 누르기 게이트 19 mm이다. 데드밴드는 이보다 작은 차이로는 리프트를 움직이지 않는 폭, 판정 허용폭은 높이가 맞았다고 인정하는 폭, 게이트는 표값에서 이만큼 넘게 벗어나면 누르지 않는 폭이다. 판정 허용폭이 데드밴드보다 작아지면, 움직이기엔 작고 인정하기엔 먼 구간이 생겨 로봇이 영구히 멈춘다.

# 15. 자주 겪는 문제와 열린 결함

## 15.1 증상별 조치

표 22는 운영 중 자주 본 증상과 먼저 할 조치이다. 바퀴가 안 도는 드라이버 모드 문제, 카메라, ROS 2 통신처럼 로봇 자체의 증상은 10.7절에 있다.

Table: 표 22 증상별 조치 | Table 22 Troubleshooting

| 증상 | 조치 |
|:----------------------------|:----------------------------------------------------------------|
| 엘리베이터 여정이 거부됨 | 대시보드에서 현재 층 선택(층 미확정). 수동 모드이면 자동 모드로 |
| 첫 주행이 안 뜸, "Please set the initial pose" | RViz 2D Pose Estimate |
| 보행 흐름 주행이 '미기동' | `people_tracker/run.sh` 실행 후 토글 |
| 음성 인터페이스가 둘 이상 | 남은 것을 12.3절 4단계대로 정리 |
| '목적지 도착 실패' 표시 | 주행 실패와 다르다. `run_end.exit_cause`부터 본다 |
| 대시보드 ROS 기능만 멎음(웹은 정상) | 콜백 예외로 수신 스레드가 죽은 것. 배터리 NaN이 원인이었던 적 있음. 진단 로그 확인 |
| 주행 중 잦은 멈춤 | 엘리베이터 앱 동시 실행 여부, 포인트클라우드 부하, `Control loop missed its desired rate` 로그 |
| 층 전환 뒤 RViz 지도가 사라짐 | RViz Map·costmap 표시의 Durability를 Transient Local로 |
| 지도가 안 커짐(SLAM) | 라이다 `angle_compensate:=true` |
| 아두이노 포트 인식 실패 | `main.py`의 `SERIAL_PORT` 경로와 USB 연결 확인 |
| 대시보드 탭이 무거워짐 | 오래 열어 둔 탭을 새로고침 |

## 15.2 열린 결함 Top 10

다음 담당자가 로봇을 다시 연결하면 가장 먼저 고칠 목록이다. `.claude/FINDINGS.md`와 2026년 12월 22일 코드 감사에서 물리 안전과 조용한 실패 위주로 골랐다. 이번 정리에서는 코드로 고치지 않았다.

- 파일은 `src/blind_nav_system/blind_nav_system/` 기준이다.
- 줄 번호는 12월 22일 코드 기준이다.
- 고친 뒤에는 각 행의 실기 시험으로 확인한다.

Table: 표 23 열린 결함 상위 10건 | Table 23 Top 10 open defects

| 순위 | FINDINGS | 문제 | 관련 파일 | 실기 시험 |
|:-:|:----|:---------------------|:-----------------------|:----------------|
| 1 | #242 (위험) | ④ 탑승 전진(187.5 cm) 중 당김·취소가 엘리베이터 앱에 `/step_stop`을 보내지 않음. 계속 전진하는데 음성은 "다 타지 못했습니다". ⑥과 캐빈 안 취소는 보냄 | main.py 5215-5239(비교 4296, 4524) | 빈 복도에서 ④ 전진 중 당김, `/odom`이 계속 느는지 |
| 2 | #2 (위험) | Nav2가 목표 수락을 알리기 전에 멈추면 취소가 안 나가 목표가 주인 없이 주행 | navigation_client.py 560-574, interface.py 1043-1059 | 출발 1초 안에 당김, 로봇이 출발하는지 |
| 3 | #243 (위험) | 당김이 `_write("iface","/pull")` 한 줄뿐. `interface.py`가 죽어 있으면 아무것도 못 멈추는데 로그엔 "당김 감지" | main.py 6766 | 세워 둔 채 `interface.py` kill 후 당김 |
| 4 | #43 (위험) | 시리얼 읽기 예외 시 읽기 스레드가 끝나고 다시 붙지 않음. 음성 통보도 없어 당김을 영구히 잃음 | main.py 6735-6777 | 기동 뒤 손잡이 USB 뽑았다 꽂기 |
| 5 | #244 | 주행 중 당김 → "일시정지되었습니다. 문제가 있으신가요?" 묻고 마이크를 열지만 곧바로 LOCKED. 문구와 실제(취소)가 다름 | interface.py 1809-1816, main.py 5948-5955 | 같은 층 주행 중 당김 |
| 6 | #245 | 같은 층 여정의 도착 대기가 시간초과로 끝나도 Nav2 목표를 취소하지 않음 | main.py 5040 | 목표 앞을 막아 시간초과 유도, 그 뒤 로봇이 움직이는지 |
| 7 | #246 | 시각 보조의 gTTS 실패(오프라인) 시 `UnboundLocalError`로 프로세스가 죽어 버튼 2 먹통 | vision_assistant.py 164-208, 228 | 네트워크 끊고 버튼 2, 프로세스 생존 확인 |
| 8 | #45 | `_say`가 동기 재생이라 말하는 동안 당김이 밀림(출발 안내 중 약 3초). NAV가 아니면 안내를 다 말한 뒤 취소 | interface.py 1324-1331, 1540-1554, 1809-1816 | 출발 안내 중 당김, 당김과 정지 시각 차이 |
| 9 | #46 | 대시보드가 SIGKILL·OOM으로 죽으면 `robot_diag_nav.py`가 고아로 남음(Ctrl+C·SIGTERM은 정리됨) | main.py 353-381 | 대시보드 `kill -9` 후 `pgrep -af robot_diag_nav` |
| 10 | #19, #25 | 보행 흐름 사람 목록에 시각 정보가 없어 추적기가 멈추면 마지막 접근자가 남아 회피가 계속됨 | navigation_modifier.py 64-71, 101-117 | 접근자가 잡힌 상태에서 추적기 Ctrl+C |

## 15.3 그 밖에 알아 둘 결함

- **#233 (위험).** 엘리베이터 안에서 여정이 취소나 실패로 끝나도 출발 층 '확정'이 풀리지 않는다. 층마다 좌표 구조가 비슷해서, 다음 여정이 틀린 층의 같은 자리에 정확히 도착해 "도착"을 선언할 수 있다. 코드 대신 운영 수칙(14장)으로 막고 있다.
- **#209.** 화면 정지는 `interface.py`에 `/cancel`을 보내도록 고쳐졌다. 그러나 엘리베이터 앱의 누르기 시퀀스(`_press_sequence`)는 중단 신호를 보지 않는다. 이 구간의 `/step_stop`은 `stopped_press=False`와 사유를 돌려준다(11월 18일부터).
- **#173.** 엘리베이터 구간 이동 중 오도메트리가 없으면 시간으로 움직이고, 명령값을 간 거리로 기록한다.
- **#168, #170.** 9.1절의 Nav2 보호 문제이다. 고치기 전에 로봇에 체크아웃된 포크가 GitHub 브랜치와 같은지 먼저 확인한다.
- **그 밖.** #4 노드 이름 충돌, #8 GPT 응답 대기 최대 35초(그동안 버튼도 안 먹음), #10 저전압 경고와 중단 없음(11월 5일 여정 중 전원이 끊김), #13 버튼 2 음성이 열린 마이크로 들어감, #48 `pkill` 이름 매칭과 `/killall_robot`에 여정 게이트 없음.

FINDINGS의 상태 칸은 9월 23일 이후 대부분 갱신되지 않았다. 12월 22일에 일부만 코드로 다시 확인했으므로, 코드에서 이미 고친 것이 '대기'로 남아 있을 수 있다.

## 15.4 알고 있지만 미룬 값

표 24는 틀렸거나 바꿀 만하다는 것을 알지만, 바꾸면 동작이 달라져 실기 확인 뒤로 미룬 값이다.

Table: 표 24 알고 있지만 바꾸지 않은 값 | Table 24 Known values left unchanged

| 값 | 위치 | 미룬 이유 |
|:--------------------------|:----------------|:-------------------------------------------|
| 화소-거리 상수 420(광학 실측 325.7) | 엘리베이터 앱 이동 계산 | 정렬 루프가 이 값에 맞춰 돌아 바꾸면 동작이 바뀐다. 여정을 모은 뒤 |
| ⑥ 하차 회전 클램프 22°(`SCENE_CLAMP_TURN_DEG_BY_SCENE`) | 엘리베이터 앱 | 좌표 하차가 거부되면 187.5 cm 고정 후진으로 폴백. 여정을 더 모은 뒤 |
| 반복 예산 4회(`SCENE_MAX_ITERS`) | 엘리베이터 앱 씬 공용 루프 | 6으로 올리는 안을 미룸 |
| 승강장 높이 데드밴드 3 mm(`LIFT_HALL_DEADBAND_M`) | 엘리베이터 앱 | 근거 주석의 "σ 0.8 mm"는 표준오차이고 실제 표본σ는 약 1.8 mm. 값은 유지 |
| 1층 ▲ 0.830, 3·4층 승강장 | 높이 표 | 실기로 누른 적 없음. 4층 ▲를 0.855로 한 번 눌러 보는 것이 첫 확인 |

## 15.5 겉으로 드러나지 않는 동작

- **라이다 모터.** rplidar 프로세스가 SIGKILL 등으로 비정상 종료되면 모터 정지 명령이 나가지 않아 모터가 계속 돈다. 대시보드는 런치를 끈 뒤 시리얼로 모터를 직접 세운다(`main.py`의 `_stop_lidar_motor`). 대시보드를 거치지 않고 런치를 강제로 죽였다면 라이다가 도는지 본다.
- **다른 곳에서 띄운 런치와 RViz.** 대시보드는 자기가 띄우지 않은 런치와 RViz도 명령줄을 확인한 뒤 끌 수 있다. 실행 여부를 판정하지 못하면 409로 거부하므로, 그때는 터미널에서 끈다.
- **절제 실험 파일.** `/tmp/ablation_condition` 파일이 남아 있으면 보행 흐름 주행의 동작이 조용히 바뀐다(`navigation_modifier.py`, 값 FULL, A0~A4, A0 = 기본 Nav2만). 실험이 끝나면 파일을 지운다.
- **헤드 뎁스 424×240, 6 fps.** 런치는 D435if 뎁스를 이 프로파일로 둔다. 올리면 포인트클라우드가 약 0.4초 늦게 와 코스트맵이 대량으로 버려지고 주행이 중간중간 멈춘다.

# 16. 기록과 자료 위치

표 25는 기록과 자료의 위치이고, git 칸은 저장소에 들어 있는지를 뜻한다.

Table: 표 25 기록과 자료 위치 | Table 25 Locations of logs and data

| 무엇 | 위치 | git |
|:------------------------------|:---------------------------------------------|:-:|
| 여정 블랙박스(단계, 판정, 사람 입력) | `~/.ros/journey/*.jsonl` | 없음 |
| 대시보드·주행·엘리베이터 진단 로그 | `~/.ros/robot_diag/{system,nav,elevator}/` (자동 삭제 없음) | 없음 |
| ROS 런치 로그 | `~/.ros/log/` | 없음 |
| 로봇 보정값 | `~/stretch_user/` | 없음 |
| LIMO 1~4층 지도 원본 | 연구실 PC 바탕화면 `시각장애인맵들/` | 없음 |
| 3·4층 승강장 높이 근거(줄자 사진 9장, 판독값) | `docs/measurements/` | 있음 |
| 층별 지도 | `src/blind_nav_system/maps/` | 있음 |
| 호실 좌표 111곳 | `src/blind_nav_system/config/location.yaml` | 있음 |
| 누르기 전후 사진(최근 40회), 버튼 매핑 원자료 | `src/blind_nav_system/blind_nav_system/snapshots/` | 있음 |
| 결함 246건, 설계 결정 44건 | `.claude/FINDINGS.md`, `.claude/DECISIONS.md` | 있음 |
| 참고 논문, 발표 자료(최종 덱 `20261217_최종발표.pptx`), 인터뷰, 영상 | `files/` | 있음 |
| 손잡이 3D 출력 파일 | `model/` | 있음 |

## 16.1 인수인계 전에 복사할 것

표 25에서 git 칸이 "없음"인 줄 중 런치 로그를 뺀 넷(여정 블랙박스, 진단 로그, `~/stretch_user/`, LIMO 원본)은 로봇과 연구실 PC에만 있다. 초기화하면 사라지므로 로봇에 연결하면 먼저 복사해 저장소나 공유 드라이브에 둔다. 여정 블랙박스는 8장 62회의 근거이다.

## 16.2 영상

- 1층에서 5층 504호까지 전 구간(8월 13일, 2분 32초): youtu.be/3vwIzmuHD_s
- 음성 목적지 변경과 손잡이 조작(2분 8초): youtu.be/SAGndz1JyPY
- 보행 흐름 접근자 회피(10월 14일): `files/영상/20261014_보행흐름_접근자회피_성공.mp4`

코엑스 부스 원본 영상은 타인 얼굴이 있어 저장소에 넣지 않는다.

## 16.3 남는 문서

- `README.md`: 프로젝트 소개(그림은 `docs/readme/`)
- `setup/README.md`: 시스템 설정
- 코드 폴더 README: `blind_nav_system/`, `elevator_button_press/`, `people_tracker/`, `cabin_mapping/`, `obstacle_pusher/`, `tools/floor_points/`
- `interface-spec.md`: 상태, 전이, 고정 문구
- `.claude/`: 결함, 결정, 에이전트 규칙
- 지운 옛 문서와 백업: 문서는 `git checkout e640c78 -- <경로>`, `archive/` 등 코드 쪽은 `git checkout b831596 -- <경로>`로 되살린다.

숫자가 다르면 코드를 따른다.

# 부록 A. 숫자 원장

이 부록은 본문에 없는 세부값만 모았다. 2026년 12월 코드, 커밋, 측정 기록과 대조했다. 값이 바뀌면 코드를 먼저 고친다. Nav2 설정값은 표 6에 있다.

Table: 표 26 로봇과 하드웨어 세부 | Table 26 Robot and hardware details

| 항목 | 값 |
|:------------------|:--------------------------------------------------------------|
| 외형 | 24.5 kg, 330 × 340 × 1410 mm, 저장장치 480 GB SSD |
| 배터리 | 12 V SLA 2개(합계 18 Ah), 동작 약 2~5시간 |
| 베이스 | 스테퍼 2개 차동 구동, 턱 1 cm, 절벽 센서 Sharp GP2Y0A51SK0F 4개(2~15 cm), IMU BNO085 |
| 리프트, 팔 | 110 cm(5 kg), 51 cm 텔레스코핑 5단(3 kg) |
| 손목, 그리퍼 | yaw 330°, pitch 150°, roll 345°, 그리퍼 2 kg, 개구 15 cm |
| 헤드 | pan 346°(-234~+112°), tilt 115°(-25~+90°) |
| 센서 | D435if(최대 10 m), D405(최적 7~50 cm), Arducam OV9782 광각, RPLIDAR A1(0.15~12 m, 1°), ReSpeaker v2.0(4 마이크) |
| 기타 | 트렁크 전원 12 V 5 A, USB 3.0 4포트 |

Table: 표 27 본문에 없는 세부값 | Table 27 Values not given in the text

| 항목 | 값 |
|:------------------|:--------------------------------------------------------------|
| 당김 디바운스 | 0.25 s |
| 버튼 가드 | 연타 1.5 s(`interface.py`의 `BUTTON_GUARD_SEC`; `interface-spec.md`의 0.8과 다름, 코드가 맞음) |
| 신호음 | 시작 1350 Hz 110 ms, 끝 900 Hz 90 ms |
| footprint 좌표 | `[[0.175,-0.175],[0.175,0.475],[-0.9,0.475],[-0.9,-0.175]]` |
| inflation | cost_scaling 1.5 |
| 캐빈 문 폭 | 0.80 m |
| 엘리베이터 좌표 | 문 앞 (-48.228, 5.224), 캐빈 (-47.819, 7.057): 5층 좌표계, 다섯 층 공용 |
| 재누르기 | ①⑤ 같은 자리 1회(`_press_done_or_confirm`, `main.py` 3676줄, 호출 5140·5326줄, `6941371`) |
| 앱 기동 | 엘리베이터 앱 기동 대기 한도 20 s(실측 약 10.5 s) |
| 지도 크기(px), origin | 1층 1731×548 (-72.55, -11.35), 2층 1571×692 (-69.65, -20.30), 3층 1711×1254 (-69.10, -49.10), 4층 1718×1265 (-69.55, -49.10), 5층 2528×1984 (-77.20, -50.00) |
| 정렬 회전 | 1층 -99.5°, 2층 -84.6°, 3층 132.7°, 4층 5.9°(`550d6c5`, 11/11) |
| 호실 이름 규칙 | `101호`, `316-1` → `316다시1호` |
| 승강장 줄자(cm, 버튼 중심) | 1층 ▲ 88.7, 2층 ▲ 99.9 ▼ 93.9, 3층 ▲ 89.5 ▼ 83.1, 4층 ▲ 91.3 ▼ 85.2, 5층 ▼ 99.3 |

# 부록 B. 저장소와 코드 구조

코드를 처음 열 때 어디부터 읽을지 정하는 데 쓴다. 그림 15는 프로세스와 명령 경로이다(설명은 5.1절).

![그림 15 프로세스 구성과 명령 경로 | Fig. 15 Processes and command paths](figures/deck/d16-runtime-arch.png){width=100%}

```
visually-impaired-navigation-robot/
├── README.md                 프로젝트 소개
├── docs/handover/            이 문서, 그림, 빌드 도구
├── setup/                    저장소 밖에 깔 시스템 설정 사본
├── src/
│   ├── .env                  (git 없음) OpenAI 키
│   ├── urdf/                 사용자 안전 영역 xacro (포크에서 씀)
│   └── blind_nav_system/
│       ├── launch/           전체 기동 런치 (드라이버, 라이다, 카메라 2대, AMCL, Nav2)
│       ├── maps/             floor1~5, itrc
│       ├── config/           location.yaml, mapping/ (지도 작성 설정)
│       ├── rviz/             robot_view.rviz
│       ├── requirements.txt
│       └── blind_nav_system/ 실제 코드 (아래 표)
├── model/                    손잡이 3D 출력 파일
├── files/                    참고 논문, 발표 자료, 인터뷰, 영상
└── .claude/                  FINDINGS, DECISIONS, 에이전트 정의
```

Table: 표 28 주요 파일(`src/blind_nav_system/blind_nav_system/`, 줄 수는 2026년 12월 17일 기준) | Table 28 Main source files

| 파일 | 줄 | 역할 |
|:----------------------------------|------:|:----------------------------------------------|
| `elevator_button_press/main.py` | 8,505 | 엘리베이터 앱 :5000. 인식, 정렬, 누르기, 장면 0~5(`SCENE_MOVES` 근처) |
| `main.py` | 6,853 | 대시보드 :8080, 자동 여정 `_auto_run`, 손잡이 판정, 자식 프로세스 |
| `interface.py` | 2,276 | 음성, 상태 기계(`_handle_button`, `_handle_pull`), Nav2 클라이언트 호출 |
| `journey_log.py` | 949 | 여정 블랙박스 |
| `tools/journey_report.py` | 746 | 여정 판독 |
| `navigation_client.py` | 574 | Nav2 액션 래퍼, 재계획 |
| `robot_diag.py`, `robot_diag_nav.py` | 402, 189 | 진단 기록(주행 진단은 독립 프로세스) |
| `people_tracker/` (`main.py`, `tracker.py`, `ros_publisher.py`) | 314, 73, 340 | 사람 검출, 추적, 분류, 발행 |
| `navigation_modifier.py` | 307 | 보행 흐름 경유지 |
| `vision_assistant.py` | 290 | 버튼 2 주변 설명 |
| `tools/press_lit_report.py`, `tools/ablation.py` | 150, 86 | 점등 집계, 절제 실험 조건 |
| `coord_util.py`, `elevator_button_press/ocr_rcnn_server.py` | 85, 57 | 쿼터니언 변환, 버튼 인식 서버 |
| `web/`, `cabin_mapping/`, `tools/map_align/`, `tools/floor_points/`, `tools/hardware/`, `snapshots/` | | 대시보드 화면, 캐빈 기록, 지도 정렬, 호실 좌표, 손잡이 시험, 사진 원자료 |

표 29는 저장소에 남아 있지만 여정 코드가 쓰지 않는 것이다. 헷갈리지 않도록 상태를 적었다.

Table: 표 29 쓰지 않는 코드 | Table 29 Unused code

| 무엇 | 상태 |
|:----------------------------------|:-------------------------------------------------------------|
| `obstacle_pusher/` | 인터뷰 후 폐기. import하는 곳 없음. 단 `main.py`의 `/obstacle_pusher/*` 구독(879–880줄), `/toggle_obstacle_push` 라우트(2087줄), `navigation_client.py`의 `_obstacle_cb` 연결은 남음 |
| `src/blind_nav_system/yolov8n.pt` | `obstacle_pusher/yolov8n.pt`와 같은 파일. 코드 참조 없음 |
| `tools/hardware/` 시험 도구 | 여정 코드는 쓰지 않음 |
| `config/location_itrc.yaml`, `config/itrc.txt`, `maps/itrc.*` | 시연장용. 코드 참조 없음 |

# 부록 C. AI 에이전트 분업

2026년 8월부터 Claude Code 에이전트를 다섯 역할(오케스트레이터, advisor, code-editor, verifier, scribe)로 나누어 개발에 썼다(그림 16). 사용자와는 오케스트레이터만 이야기하고, advisor는 실행 전 계획을, verifier는 실행 후 코드를 비평한다. 방향 결정, 변경 승인, 실기 시험은 사람이 했고, 커밋에 AI 공동 저자 표기는 넣지 않는다. 정의는 `.claude/agents/`, 규칙은 `.claude/CLAUDE.md`에 있다.

![그림 16 AI 에이전트 조직도 | Fig. 16 Organization of AI agents](figures/deck/d15-agent-team.png){width=80%}

# 참 고 문 헌

[1] S. Cai, N. Janaka, A. Ram, J. Shehan, Y. Wan, K. Hara et al., "Navigation beyond Wayfinding: Robots Collaborating with Visually Impaired Users for Environmental Interactions," Proc. ACM/IEEE Int. Conf. Human-Robot Interaction (HRI), pp. 1201-1210, 2026. DOI: 10.1145/3757279.3785576

[2] H. Takagi, K. Naito, D. Sato et al., "Field Trials of Autonomous Navigation Robot for Visually Impaired People," Extended Abstracts of the CHI Conf. Human Factors in Computing Systems (CHI EA), 2025. DOI: 10.1145/3706599.3706663

[3] I. Ozdamar, D. Sirintuna, P. Balatti, L. Fortini, Y. Cho, F. J. Ruiz-Ruiz, M. Leonori, A. Ajoudani, "Robot-assisted navigation with adaptive impedance and path planning for visually occluded users," The International Journal of Robotics Research, 2026. DOI: 10.1177/02783649261433609

[4] S. Stals, L. Baillie, F. Jacob, "A Robot Tour Guide for People with Sight Loss in a Robotic Assisted Living Environment," Proc. 20th ACM/IEEE Int. Conf. Human-Robot Interaction (HRI), pp. 1644-1649, 2025. DOI: 10.1109/HRI61500.2025.10974064

[5] P. R. Schulze, S. Müller, T. Müller, H.-M. Gross, "On realizing autonomous transport services in multi story buildings with doors and elevators," Frontiers in Robotics and AI, Vol. 12, Art. 1546894, 2025. DOI: 10.3389/frobt.2025.1546894

[6] H. Hwang, S. Yang, J. S. Monon, N. A. Giudice, S. I. Lee, J. Biswas, D. Kim, "GuideNav: User-Informed Development of a Vision-Only Robotic Navigation Assistant for Blind Travelers," Proc. ACM/IEEE Int. Conf. Human-Robot Interaction (HRI), 2026. arXiv: 2512.06147

[7] R. Hata, M. Kuribayashi, A. Wang, H. Takagi, C. Asakawa, "How Does Delegation in Social Interaction Evolve Over Time? Navigation with a Robot for Blind People," Proc. CHI Conf. Human Factors in Computing Systems (CHI), 2026. DOI: 10.1145/3772318.3791439

[8] C. Yu, Z. Wang, A. Xiao, L. Li, D. Hsu, "CANINE: Coaching Visually Impaired Users for Interactive Navigation with a Robot Guide Dog," Robotics: Science and Systems (RSS), 2026. DOI: 10.15607/RSS.2026.XXII.114

[9] Y. Li, Z. Luo, L. Mei et al., "EleNav: Sim-to-Real Social Navigation in Dynamic Elevator Scenes with a Code World Model," arXiv: 2612.07016, 2026. (심사 전)

[10] R. Liu, W. Zhan, M. Li et al., "CoEgoGuide: Learning Handler-Aware Navigation for Robot Guide Dogs from Paired Robot and Human Egocentric Views," arXiv: 2612.19403, 2026. (심사 전)

[11] E. Klingbeil, B. Carpenter, O. Russakovsky, A. Y. Ng, "Autonomous Operation of Novel Elevators for Robot Navigation," Proc. IEEE Int. Conf. Robotics and Automation (ICRA), pp. 751-758, 2010. DOI: 10.1109/ROBOT.2010.5509466

[12] D. Zhu, Z. Min, T. Zhou, T. Li, M. Q.-H. Meng, "An Autonomous Eye-in-Hand Robotic System for Elevator Button Operation Based on Deep Recognition Network," IEEE Transactions on Instrumentation and Measurement, Vol. 70, Art. 2504113, 2021. DOI: 10.1109/TIM.2020.3043118

[13] D. Zhu, Y. Fang, Z. Min, D. Ho, M. Q.-H. Meng, "OCR-RCNN: An Accurate and Efficient Framework for Elevator Button Recognition," IEEE Transactions on Industrial Electronics, Vol. 69, No. 1, 2022. DOI: 10.1109/TIE.2021.3050357

[14] C. C. Kemp, A. Edsinger, H. M. Clever, B. Matulevich, "The Design of Stretch: A Compact, Lightweight Mobile Manipulator for Indoor Human Environments," Proc. IEEE Int. Conf. Robotics and Automation (ICRA), pp. 3150-3157, 2022. DOI: 10.1109/ICRA46639.2022.9811922

[15] S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A Navigation System," Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS), 2020. DOI: 10.1109/IROS45743.2020.9341207

[16] Y. Zhang, P. Sun, Y. Jiang et al., "ByteTrack: Multi-Object Tracking by Associating Every Detection Box," Proc. European Conf. Computer Vision (ECCV), 2022. arXiv: 2110.06864

[17] G. Jocher, A. Chaurasia, J. Qiu, "Ultralytics YOLOv8," 2023. https://github.com/ultralytics/ultralytics
