#!/usr/bin/env python3
"""
엘리베이터 버튼 추적 메인 스크립트

실행: python3 main.py
브라우저: http://localhost:5000
"""

import os, json, math, shutil, subprocess, tempfile, threading, time, webbrowser
import collections
import logging
import cv2
import numpy as np
# FastDDS 공유메모리 비활성화(UDP 강제) — 어느 터미널에서 시작해도 적용되도록
# 코드에서 직접 주입 (rclpy import 전이어야 함). SHM 반복 고장 방지 — 2026-07-24
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE",
                      os.path.expanduser("~/.ros/fastdds_no_shm.xml"))
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# ── 진단 로거 (간헐 버그 블랙박스) — 상위 패키지 폴더의 robot_diag.py 사용 ──
import sys as _sys
_sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
try:
    import robot_diag as _diag
except Exception as _e:          # 로거 없어도 본체는 정상 동작해야 함
    _diag = None
    print(f"[경고] robot_diag 로드 실패: {_e}")
_diaglog = None
# 여정 블랙박스의 코드 정체 — import 시점에 잰다(= 이 프로세스가 실제로 로드한 파일).
try:
    import journey_log as _jlog
    _SRC_ID = _jlog.src_fingerprint(os.path.abspath(__file__))
except Exception as _e:
    _jlog = None
    _SRC_ID = None
    print(f"[경고] journey_log 로드 실패: {_e}")
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState, LaserScan, CameraInfo
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from flask import Flask, Response, jsonify, request, render_template_string

VENV_PYTHON   = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../venv/bin/python3"))
INFER_SERVER  = os.path.join(os.path.dirname(__file__), "ocr_rcnn_server.py")

# 그리퍼 카메라 고정 자세 (전방을 향하는 값)
# [실험 C 2026-07-09] 정반사(glare) 회피: 기존 0.07에서 5° 하향(-0.02).
# "중앙 정렬 시에만 인식 실패" = 카메라⊥패널 정반사 기하 → 각도를 깨서 원인 제거.
# 효과 없으면 0.07로 번복. 변경 후 착지 세로 오차는 캘리브레이션 press 1회로 재보정 필요.
WRIST_PITCH_DEFAULT = -0.02
WRIST_YAW_DEFAULT   = 0.03
WRIST_YAW_IN        = 3.4    # 이동 단계(②③④⑥) 그리퍼 안쪽 수납 각 — 문틀 충돌 방지.
                             # tools/armleft.py의 검증값 (+3.4 rad = 몸통 안쪽)

# 영구 추론 프로세스 (모델을 한 번만 로딩)
_infer_proc = None
_infer_lock = threading.Lock()


# OCR 추론 스레드 상한. 🔴 안 주면 TF 가 코어 16개를 전부 잡는다 — 2026-11-05
# 여정 중 **전원이 끊긴** 사고 조사에서 나온 값이다. 승차지점 도착 직후 이 콜드
# 로딩이 시작되고 2.7초 뒤에 꺼졌고, 그 순간 Nav2 는 31노드 전부 살아 있었다.
# 실측 (16코어, 유휴 머신, 추론 3회씩 — tools 아님, 1회성 하네스):
#     스레드   로딩CPU   추론CPU(3회)   추론지연
#     무제한    12.1초     11.38초      336~381ms
#     8          7.9초      7.21초      422~448ms
#     6          6.7초      5.89초      486~519ms
#     4          5.5초      3.98초      354~436ms   ← 채택
#     2          4.7초      3.54초      605~628ms
#   → 4 에서 **추론 CPU 가 65% 줄고 지연은 거의 그대로**다. 2 는 CPU 이득이 작은데
#     지연이 1.7배로 뛴다. 로딩 시간은 오히려 짧아진다(4.5→3.8초) — 16코어에서는
#     스레드 경합 오버헤드가 이득을 먹고 있었다.
#   ⚠ 지연 수치는 3회 표본이라 비단조다(6 이 8 보다 나쁘게 나왔다). 단조로운 것은
#     CPU 쪽이고 채택 근거도 CPU 다 — 지연은 "크게 안 나빠진다"까지만 읽을 것.
#   🔴 상한이 콜드 로딩에만 듣는 게 아니다: 엘베앱은 추론을 1~2Hz 로 **계속** 돌린다
#     (로그의 `[OCR] tgt=... dets=[...]` 줄). 그래서 엘베 단계 **내내** 효과가 있고,
#     "평균지연 불변·최악지연 2배"로 알려진 OCR CPU vs 센서지연 문제도 같이 완화된다.
#   상주화(런치 때 미리 올리고 소켓으로 붙기)는 **하지 않았다** — 추론 서버는
#   `for line in sys.stdin:` 으로 블록해서 유휴 CPU 가 실측 0.00초였지만, RSS 1.34GB 를
#   런치 때부터 영구 점유하고 파이프→소켓 IPC 변경이 필요하다. 그 이득("로딩 4.5초를
#   주행과 안 겹치게")의 대부분을 이 상한이 이미 가져간다.
OCR_TF_THREADS = "4"


def start_infer_server():
    global _infer_proc
    print("OCR 모델 로딩 중... (최초 1회, 수초 소요)", flush=True)
    _infer_proc = subprocess.Popen(
        [VENV_PYTHON, INFER_SERVER],
        # 🔴 env 를 통째로 새로 주지 말고 **물려받은 환경에 얹는다** — VENV_PYTHON 이
        #   쓰는 PATH·LD_LIBRARY_PATH·ROS 환경이 빠지면 서버가 import 에서 죽는다.
        env={**os.environ,
             "OMP_NUM_THREADS":        OCR_TF_THREADS,
             "TF_NUM_INTRAOP_THREADS": OCR_TF_THREADS,
             "TF_NUM_INTEROP_THREADS": "1"},
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
        bufsize=1,
    )
    # ButtonRecognizer가 stdout에 초기화 메시지를 출력할 수 있으므로
    # "READY" 줄이 나올 때까지 읽어서 무시
    for _ in range(20):
        line = _infer_proc.stdout.readline().strip()
        if line == "READY":
            print("OCR 모델 준비 완료.", flush=True)
            return True
    print("OCR 서버 시작 타임아웃", flush=True)
    return False


# 추론 소요 집계 로그 주기(초). 매 추론마다 찍으면 초당 2줄이라 로그가 익사한다.
INFER_LOG_PERIOD = 10.0
# 라이다 섹터 구성 집계 주기(초). _clearance는 이동 중 15Hz로 불린다 — 매 호출
# 로그는 금지, 창 집계만.
SCAN_LOG_PERIOD = 10.0

# 사진모드(--no-ocr): 카메라만 보고 싶을 때 OCR 서버를 아예 띄우지 않는다.
# 프로세스 시작 인자로 고정한다 — 런타임 토글이 아니다. 앱을 껐다 켜는 것이
# 곧 전환 수단이고, "절반만 먹는 CPU"(샘플링·스로틀)는 간헐적으로 nav을 막아
# 지금보다 진단이 어려워진다. 끄거나 켜거나 둘 중 하나다.
_no_ocr = False


def infer_image(image_path: str) -> list:
    with _infer_lock:
        _infer_proc.stdin.write(image_path + "\n")
        _infer_proc.stdin.flush()
        line = _infer_proc.stdout.readline()
    return json.loads(line).get("detections", [])

# 두 카메라 동시 표시:
#   gripper(D405) — 버튼 인식/추적/거리 (OCR 대상)
#   body(D435i)   — 전방 모니터링 (멀리서 패널 찾기용, 표시만)
# gripper 토픽 이름이 실행 방식/부팅에 따라 달라질 수 있어 후보를 전부 구독하고
# 실제 프레임이 오는 쪽을 사용한다 (한쪽만 발행되므로 충돌 없음).
# 현재 런치(직접 노드 + 시리얼 고정) 기준: /camera/gripper_camera/color/image_rect_raw
GRIPPER_TOPICS = [
    "/camera/gripper_camera/color/image_rect_raw",
    "/camera/gripper_camera/color/image_raw",
    "/gripper_camera/color/image_raw",        # (구버전 include 방식 대비 예비)
    "/gripper_camera/color/image_rect_raw",
]
GRIPPER_DEPTH_TOPICS = [
    "/camera/gripper_camera/aligned_depth_to_color/image_raw",
    "/gripper_camera/aligned_depth_to_color/image_raw",   # (예비)
]
BODY_TOPIC    = "/camera/camera/color/image_raw"
# 스냅샷용 camera_info — 위 이미지 토픽들과 같은 네임스페이스 후보(부팅마다 갈릴 수 있음)
GRIPPER_INFO_TOPICS = [
    "/camera/gripper_camera/color/camera_info",
    "/gripper_camera/color/camera_info",   # (예비)
]
BODY_INFO_TOPIC = "/camera/camera/color/camera_info"

# ── 고립 관측(A5) — 주기 샘플 상수 ────────────────────────────────────────────
# 지금까지 드라이버 도달성·프레임 도착에 대한 "주기적" 관측이 하나도 없었다.
# 있던 건 명령을 쏜 순간에만 남는 사후 로그뿐 — 아무것도 안 누르는 동안 팔이
# 죽었는지 알 방법이 없었다(8/31 무증상 실패의 정확한 구멍). 여기는 관측·표시
# 전용이고, 이 값으로 재시작·복구 같은 행동을 하지 않는다.
OBS_PERIOD      = 1.0    # 샘플 주기(초)
OBS_STALE_SEC   = 5.0    # body/depth/드라이버 공통 신선도 한계 — 신호별 하드코딩 금지
OBS_BOOT_GRACE  = 10.0   # 기동 직후 유예(초) — 그전 미관측은 unknown(ok로 새면 안 됨)
OBS_NODES_EVERY = 5      # 노드이름 그래프질의 주기(틱) — detail 문자열 전용

# ── 스냅샷 TF 프레임명 — 2026-08-28 실측 확정 (오케 6e) ─────────────────────────
# 그리퍼 [-0.029,-0.341,0.604] / 몸체 [0.045,-0.003,1.322] (base_link 기준, 실측 대조).
# ★함정: 그리퍼 camera_info의 header.frame_id가 "camera_color_optical_frame"(몸체 것)으로
# 잘못 보고됨 — TF lookup에 camera_info의 frame_id를 절대 쓰지 말 것(그리퍼 버튼이 몸체
# 위치 z=1.322로 변환되는 3D 완전 오류가 남). intrinsics(K/D/w/h)는 정확하니 그건 그대로
# 쓰되, 프레임명은 반드시 이 CONFIG로만 (아래 코드도 camera_info.header.frame_id를 전혀
# 안 읽음 — SNAPSHOT_FRAMES만 사용).
SNAPSHOT_FRAMES = {
    "grip_color": "gripper_camera_color_optical_frame",
    "body_color": "camera_color_optical_frame",
    "base": "base_link",
    "odom": "odom",
    "map": "map",   # 측위 켜졌을 때만 lookup 성공 — 안 되면 null(정상, 실패 아님)
}

IMAGE_W, IMAGE_H = 640, 480
CX, CY    = IMAGE_W // 2, IMAGE_H // 2
# 지름 2cm 버튼 대응: 30cm 거리에서 15px ≈ ±1cm (기존 40px ≈ ±2.8cm는 버튼보다 컸음)
DEAD_ZONE = 15
# 탐지 기억: 라벨이 한 프레임 사라져도 이 시간 동안 목록·선택 유지 (깜빡임 방지)
# 유지 박스(~표시)로는 로봇이 움직이지 않으므로 길게 잡아도 안전
DET_PERSIST_SEC = 4.0
KP_LIFT   = 0.0003

# 조준 오프셋(픽셀): 카메라 광축과 "닫힌 손끝"의 위치가 달라서 생기는 고정 빗나감 보정.
# 캘리브레이션: 십자 표시된 종이에 press 테스트 → 손끝이 십자에서 (가로, 세로) 몇 cm
# 빗나갔는지 측정 → 30cm 거리 기준 1cm ≈ 14px 로 환산해 아래 값 조정.
# (양수 X = 조준점을 오른쪽으로, 양수 Y = 아래로 이동)
# [캘리브레이션 모델 2026-07-07] 손끝 착지 오프셋 = 거리의 함수 (사용자 아이디어: 1차 보정)
#   조준 오프셋(px) = A/d + B
#   - A/d 항: 카메라↔손끝 고정 물리 오프셋(cm) — 픽셀로는 1/d 로 줄어듦
#   - B 항 : 카메라 광축↔팔 진행축 각도 어긋남 — 픽셀로는 거리 무관 상수
# 실측 3점 최소제곱 fit (0.271m:+16px / 0.35m:-2.3px / 0.427m:-3.7px)
# → 전 구간(0.27~0.43m) 계통 오차 ±3mm 수준. 운용 press 거리는 0.25~0.45m 권장.
AIM_X_A, AIM_X_B = 4.3, 0.0     # 좌우: 고정 ~1cm 오프셋만
# [보정 2026-07-08] ROI 추적 도입 후 "항상 1cm 아래 누름" 실측 → 물리항 +1cm (4.2)
AIM_Y_A, AIM_Y_B = 9.0, -42.0   # 상하: 3점 fit + 실측 물리 보정
# 2026-07-10: 19.5 → 13.2 (실험실, "1.5cm 위 눌림" 실측) → 9.0 (실물 엘리베이터
# 홀 버튼에서 영점 트림 y-1.0cm으로 press 성공 확인 후 그 값을 기본값에 흡수).
# 현 상태 = 영점 트림 0 기준 정답 조준 — 트림은 "여기서 추가로 틀어질 때"만 사용.
# 재보정 환산: 1.0cm ≈ A ±4.2 (빗나간 방향으로 십자 이동 = 위로 눌리면 A 감소)
AIM_DIST_DEFAULT = 0.30          # 거리 미측정 시 가정값

# ── 영점 트림 (현장 자가 보정, 조준경 영점잡기) ──────────────────────────────
# press가 빗나가면 사용자가 UI 화살표로 "빗나간 방향 + cm"를 입력 → 십자가 그
# 방향으로 이동 (십자 = 실제 손끝 낙점이 되도록). 파일 영속 — 앱 재시작에도 유지.
AIM_TRIM_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "aim_trim.json")
_aim_trim = {"x_cm": 0.0, "y_cm": 0.0}   # +x=오른쪽, +y=아래 (화면 기준)
try:
    _aim_trim.update({k: float(v) for k, v in
                      json.load(open(AIM_TRIM_FILE)).items() if k in _aim_trim})
except Exception:
    pass

def _save_aim_trim():
    try:
        with open(AIM_TRIM_FILE, "w") as f:
            json.dump(_aim_trim, f)
    except Exception:
        pass

# ── 차내 버튼 배치 프로필 (버튼 맵) ──────────────────────────────────────────
# 실물 조작반의 버튼 배치(위→아래, 왼→오른쪽)를 사전지식으로 저장.
# 글자가 하나만 읽혀도(앵커) 나머지 버튼의 정체를 상대 위치로 확정하는 데 사용.
# UI에서 편집 가능 (다른 엘리베이터 재사용), 파일 영속.
# 오버레이(cv2) 전용 영문 별칭 — cv2 putText가 한글을 '?'로 깨뜨림. UI/로그는 한글 유지
_OVERLAY_ALIAS = {"문열림": "door", "종": "bell"}

LAYOUT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "button_layout.json")
# 격자형(엑셀식): 빈 칸("")으로 실물의 열 위치까지 표현 — 정합 정확도에 직접 기여.
# 기본 3x3, 시연 엘리베이터 실물 배치 (위→아래): 문열림·3 / ·2·5 / 종·1·4
# ("3 바로 아래가 2" — 사용자 실물 확인. 열 정렬은 현장에서 UI로 교정 가능)
_layout_rows = [["문열림", "3", ""], ["", "2", "5"], ["종", "1", "4"]]
try:
    _lr = json.load(open(LAYOUT_FILE)).get("rows")
    if isinstance(_lr, list) and all(isinstance(r, list) and r for r in _lr):
        _layout_rows = [[str(t) for t in r] for r in _lr]
except Exception:
    pass

def _aim_offsets(dist):
    """현재 목표 거리(m)에 맞는 조준 오프셋(px) 반환 (영점 트림 포함).
    1cm = 4.2/d px (px↔m 환산 상수 420 기준) — 트림은 고정 물리 오프셋이라 A/d형."""
    d = dist if (dist and 0.10 < dist < 1.0) else AIM_DIST_DEFAULT
    return (int(round(AIM_X_A / d + AIM_X_B + _aim_trim["x_cm"] * 4.2 / d)),
            int(round(AIM_Y_A / d + AIM_Y_B + _aim_trim["y_cm"] * 4.2 / d)))


# 허용 정렬 오차를 픽셀이 아니라 "실거리(cm)"로 고정 — 완전 정확 요구 대응.
# 픽셀 고정(15px)이면 0.4m에서 1.4cm나 허용돼 2cm 버튼 가장자리를 침.
TOL_CM = 0.6   # 어느 거리에서든 ±0.6cm 안에 들어야 CENTERED (사용자 요청으로 강화)

def _dead_zone_px(dist):
    """거리(m)에 따른 데드존 픽셀 수 (±TOL_CM 상당)."""
    d = dist if (dist and 0.10 < dist < 1.0) else AIM_DIST_DEFAULT
    return max(8, int(round(TOL_CM * 4.2 / d)))

# CENTERED 의 진입 문턱과 유지 문턱의 차(px). 진입은 `< dz`, 유지는 `<= dz + 이 값`.
# 2026-09-10: 이 간격이 **흡수 상태(덫)** 였다. 진입도 아니고 해제도 아닌 링
# [dz, dz+4] 안에서 _servo_step 이 그냥 return 해서 **접근·polish·재정렬이 하나도
# 돌지 않았다** — 로봇을 움직이는 코드가 한 줄도 없는 상태로 33.4초.
#   13:52:49~13:53:21  ex=-8 ey=+7~10 dz=8 → lift 0.98 / ext 0.06 28프레임 전부 동일
#   끝낸 것은 수습이 아니라 사용자의 수동 제어권 회수(13:53:23.9)였다.
# 상시 결함이었다 — 실기 7개 로그 OCR 551프레임 중 127(23%)이 이 링이고, CENTERED
# 이후 연속 체류가 9/4 에 5회(최장 8.2s), 9/8 에 2회(8.3s), 9/9 에 2회(10.5s) 있었다.
# 사용자가 말한 "조준만 하고 그리퍼가 다가가지도 않는 게 문제야"가 이것이다.
# 이제 링은 **유지 쪽에 흡수된다** — 접근과 polish 는 링 안에서도 돈다.
# 원래 의도(경계에서 모터 덜덜거림 방지)는 "큰 추적 보정만 건너뛴다"로 남긴다.
CENTER_HOLD_PAD = 4

# ── 누르기(press) 파라미터 ────────────────────────────────────────────
ARM_JOINT          = "wrist_extension"  # 팔 뻗기 관절 (실측 확인)
# [실측 보정 2026-07-09] press "허공" 판정 + 손끝이 표면 1cm 앞 정지 실측 → 2.5cm 하향
FINGER_STANDOFF    = 0.145  # m — 카메라 렌즈에서 닫힌 손가락 끝까지 거리
# m — 같은 거리의 **기하값**(도면 기준). 0.145 는 실기로 다듬은 **경험 보정값**이라 명령을
# 만들 때 쓰고, 아래 위생 검사는 "물리적으로 가능한가"를 묻는 것이라 보정하지 않은 값을 쓴다.
# 재측정 거리가 이보다 작다 = 손끝이 이미 패널 뒤에 있다 = 그런 값은 존재할 수 없다.
# 2026-09-09 13:54:57 차내 '1': 재측정 0.180 → 그 값으로 만든 명령이 허공(0mm)을 냈다.
# 광택 스테인리스 패널에서 D405 가 짧게 읽는 정황이다.
TIP_AHEAD_OF_CAM_M = 0.1715
PRESS_CLOSE_DIST   = 0.20   # m — 여기까지는 그리퍼 연 채 접근 (열린 손끝이 벽 ~3cm 앞)
PRESS_READY_DIST   = 0.25   # m — 자동 접근이 "누르기 직전"(PRESS_CLOSE_DIST 0.20)까지 끝난
                            #     상태에서만 누르기 활성 + 로봇 완전 동결 (사용자 최종 결정:
                            #     "버튼 정하면 진짜 누르기 직전까지 가고, 그때만 누르게")
DET_MAX_DEPTH      = 1.5    # m — 이보다 먼 탐지는 버튼일 수 없음 (팔 0.5m + 접근 여유로도 불가)
                            #     → 복도 건너편 표지판·반사 오탐을 depth로 제거

# ── 높이 사전 지식 (접근성 규정: 호출/조작반 0.8~1.2m) ──
# 실전 모드: 타겟 선택 시 lift를 규정 높이로 선점프 → 탐색 시간 대폭 단축.
# 실험실 태블릿(의자 높이 ~0.7m)에선 방해되므로 False. ★현장 나갈 때 True로★
USE_HEIGHT_PRIOR = False
LIFT_PRIOR_CALL  = 0.94   # 호출 버튼(▲▼) lift — 실측(2026-07-15): 실물 홀 press 0.92~0.97
LIFT_PRIOR_PANEL = 0.94   # 차내 층 버튼 lift — 실측: 실물 차내 press 0.91('5')~0.98('3' 부근)
# (실물 엘리베이터 실측 기반. 태블릿 연습 환경은 0.43~0.50이었음 — 장소 다르면 +/-로 조정)

# ── 차내 층버튼: 목표 버튼의 '행'에 맞춘 lift 높이 ───────────────────────────
# 위 LIFT_PRIOR_PANEL 은 "어느 버튼인지 모를 때" 쓰는 탐색 높이다. 버튼이 정해지면
# 그 버튼이 몇 번째 행인지는 이미 아는 정보이므로(배치 = button_layout.json) 높이를
# 바로 맞출 수 있다. 2026-09-08 실기에서 1층·3층이 "누르기"가 아예 안 켜진 원인이
# 이것이다 — 세 행을 한 높이(0.94)로 찾으려 했고, 팔이 틀린 행 앞에 서 있었다.
#
# 행 간격(m) — 스냅샷 3개 독립 측정의 중앙값.
#     20260828T180736   62.6 / 53.5 mm
#     20260828T180746   58.9 / 57.6 mm
#     20260902T183106   60.6 / 56.8 mm
#   → 중앙값 60.6 / 56.8 mm (표본 폭 3.7 / 4.1mm)
#   세 스냅샷 전부 fill [●●·/·●●/●●●], labels [문열림,3,2,5,종,1,4] 로 동일하다.
#   compare.py:147 의 pitches(rowc) 가 행 중심의 순차 차분이므로 이 둘은
#   [row0→row1, row1→row2] 순서다.
LIFT_ROW_PITCH_M = (0.0606, 0.0568)
# 기준점(앵커): 2026-09-08 실기 18:18:25~18:18:36, '5'가 ex=-3 / ey=-9 로 정조준되고
# 실제로 눌린 구간 내내 lift=0.930 으로 고정이었다(정렬 중·누르는 중·복귀 중 전부).
# '5'는 배치의 row1 이므로 이것이 row1 의 실측값이다.
# ※ 절대 높이 캘리브레이션을 하지 않는다. row1 실측을 앵커로 두고 행 간격만 더하고
#   뺀다(상대 앵커링). 절대 체인(base z + 카메라 오프셋 + 손끝 오프셋)은 세 오프셋이
#   섞여 들어오므로 쓰지 않는다. 상대 방식이면 그 셋이 전부 약분된다.
LIFT_ROW1_M = 0.930

# ── 승강장(홀) 버튼 높이 — 층별·방향별 ──────────────────────────────────────
# 위 LIFT_PRIOR_CALL(0.94) 단일값이 중간층에서 크게 빗나간다.
#
# 🔴 2026-10-06 갱신 — 2층을 오늘 실측으로 교체하고, 3·4층은 사용자 확인("2,3,4층은
# 같은 버튼")에 따라 2층 값을 그대로 물려받았다. 1층도 오늘 실측(잠정)으로 교체했다
# (이유는 아래). 사용자가 1층 ▲에서 막힌 뒤 각 층에서 lift 를 바꿔가며 직접 찍은
# 사진(1층 6장·2층 4장, base_link TF + 깊이 + K)을 **네 세션이 서로 연락 없이 독립
# 분석**했다.
#
#   2층 ▲ 0.944 / ▼ 0.813→0.884 — **확증, 적용함.** 네 세션 값: ▲ 0.942/0.945/0.944/
#     0.938, ▼ 0.884/0.886/0.880/0.879 — **앵커(아래)를 쓰든 안 쓰든 7mm 안에서 수렴**.
#     종전(옛 "중간층" 값 0.875/0.813) 대비 ▲▼ 모두 +64~74mm 높다. ▲−▼ 간격은
#     58~69mm 로 종전 62mm 와 정합 — 어긋난 건 **간격이 아니라 절대 높이**였다.
#     실기 로그(2층 ▲ 조준 ey=−101px) 교차검증도 같은 방향·크기.
#
#   1층 ▲ 0.830 — 2026-10-06, **교체함(잠정).** 종전 0.933 은 측정이 아니라 "5층과
#     같은 구조"라는 **증언**이었고, 네 세션 전부 틀렸다고 판정했다. 사용자도 10/6
#     현장에서 "1층은 더 낮아야 한다"고 직접 확인했다(그 자리에서 본인이 찍은 사진).
#     **채택 0.830** — cd 0.833(수정) · e0 0.830 · 3f 0.830, 3mm 안에 수렴. 분모:
#     1층 사진 6장.
#     🔴 **잠정값이다.** 1층은 촬영거리 0.45m 라 깊이 계통오차가 크다 — 3f 가 평평한
#     QR 스티커조차 +54mm 짧게 읽히는 것을 보였고, cd 는 같은 프레임 안에서 층표시기가
#     버튼보다 46~53mm 얕게 읽히는 것을 확인했다. 깊이 보정 전 0.845 → 보정 후
#     0.824~0.841 로 움직였다. **0.20~0.25m 근접 사진 1장이면 확증으로 좁혀진다**
#     (아직 없음).
#     🔴 **앵커 47mm "모순"은 해소됐다 — 애초에 모순이 아니었다.** 9f 가 "카메라-버튼
#     상대위치 부호가 반대"라고 본 건 **광축 피치(카메라가 아래로 11.88° 기울어 있는
#     것, TF 쿼터니언 14샘플 11.84~11.93°)를 빼고 계산**했기 때문이다. 피치를 넣으면
#     세 경로가 전부 "버튼이 카메라보다 아래"로 부호가 같다: 앵커 75.0mm · 조준 모델
#     (피치 포함) 73.6mm · 기존 손끝 오프셋 69.1mm — 폭 5.9mm. 피치 항만 빼면
#     0.214·tan(7.09°)=26.6mm 가 나오고 그 차(46.9mm)가 9f 가 보고한 "47mm"다.
#     **앵커는 쓸 수 있다.**
#     9f 의 0.877 은 그래서 소수 의견이 아니라 **배제된 값**이다 — e0 가 두 경로로
#     막았다: ① 0.877 이 성립하려면 촬영거리 D=0.343m 여야 하는데, 그 거리에서의
#     스윕 산포 σ=4.73mm 는 잡음바닥(σ=0.65mm, D=0.470m)의 8배. ② 같은 자료의
#     평평한 금속판 깊이는 0.418~0.454m 뿐이라 D=0.343 이려면 깊이가 100mm **길게**
#     읽혀야 하는데, 이 데이터의 편향은 전부(6/6) **짧게** 읽는 방향이다. 거기에
#     cd 가 확인한 "층표시기가 버튼보다 46~53mm 얕다"가 9f 의 두-특징법이 쓴
#     평면성 가정을 깬다는 점도 여전히 유효하다.
#     1층 값 재확인: e0 가 자기 상한 0.843 을 철회하고 **0.827(0.817~0.834)** 로
#     좁혔다(1층 깊이가 +42~53mm 짧게 읽힌다는 걸 스윕 역산으로 확인한 뒤) — 3f 의
#     0.830 과 **서로 다른 깊이-미사용 방법으로 3mm 안에서** 만난다. cd 의 원값
#     0.845 는 그 깊이 편향 폭(+15mm)과 정확히 맞아떨어진다(보정 후 0.833). **채택
#     0.830 은 이 군집의 한가운데다.**
#     0.933 과 0.830 중 어느 쪽이든, 추정 폭이 0.817~0.877 이므로 **0.830 은 최악
#     47mm 낮고 0.933 은 최악 103mm 높다** — 0.830 이 더 안전한 선택이다. 1층 ▲ 는
#     지금 실기 0회(5층→1층 여정은 돌아올 때만 쓴다). **확증으로 좁히는 법**: 1층 ▲ 를
#     0.20~0.25m 근접에서 리프트 2종으로 2장 찍으면 2층처럼 σ 0.3mm 급이 나와 ±2mm
#     로 확정된다(앵커가 해소됐으므로 이게 "5층 ▼ 재촬영"보다 우선순위가 높다).
#
#   3층·4층 0.944 / 0.884 — 2026-10-06, **2층과 같은 값으로 교체**. 근거는 실측이
#     아니라 **사용자 확인**("2,3,4층은 다 같은 버튼을 쓴다는 전제로 가자") — 이 건물을
#     직접 보고 다니는 사용자 관찰을 우선 신뢰한다는 이 프로젝트의 방침을 따른다.
#     2·3·4가 같은 패널이면 종전값(0.875/0.813)의 출처인 2026-09-09 사진 4장과
#     오늘 2층 실측이 **같은 물리 버튼을 잰 것**이 되므로 비교가 가능하다:
#         9/9  측정: ▲ 0.8748 ▼ 0.8124  (▲▼ 간격 62.2mm, 촬영거리 0.78m)
#         10/6 측정: ▲ 0.944  ▼ 0.884   (▲▼ 간격 58~69mm, 촬영거리 0.22m)
#                    +69.2mm  +71.6mm   ← 간격은 거의 같고 절대값만 ~70mm 평행이동
#     **간격이 맞는데 절대값만 어긋난다 = 둘 중 하나가 통째로 ~70mm 틀렸다는 뜻.**
#     단정은 아니지만 유력 후보: 9/9는 0.78m 원거리 촬영이고, 1층(0.45m)에서 3f가
#     평평한 QR 스티커조차 +54mm 짧게 읽히는 깊이 계통오차를 확인했다(거리² 로 커짐) —
#     0.78m면 그보다 더 클 수 있다. 즉 **9/9 쪽이 틀렸을 가능성**이 있지만 확정은 아니다.
#     패널 생김새 자체는 층마다 다르다고 사진으로 확인됐었다(1층=표시기 달린 세로 패널
#     ▲하나 / 2층=사다리꼴 판 ▲▼둘 / 5층=좁은 스테인리스 ▼하나) — 그래도 2·3·4가
#     "같은 버튼"이라는 건 패널 외형이 아니라 **버튼 높이**에 대한 사용자 확인이다.
#
#   5층 ▼ 0.933 — 변경 없음. 실측 + 점등 사진 확인 + 누르기 22/22 성공.
#
# (차내 앵커(0.1029)를 썼으면 8mm 가량 달랐을 것 — 버튼 지름 30mm 의 1/4 이라
#  홀 앵커 선택 자체가 실용상 무해하다는 뜻이지, 위 광축 피치 논의와는 별개다.)
LIFT_HALL_BY_FLOOR = {
    "1": {"^": 0.830},                  # 종점 — ▲ 하나. 2026-10-06 측정 — 종전 0.933(증언)에서 -103mm
    "2": {"^": 0.944, "s": 0.884},      # 2026-10-06 실측 — 네 세션 anchor-free 경로 7mm 안에서 수렴
    # 🔴 2026-10-12 — 3·4층을 줄자 실측으로 교체한다. 종전 0.944/0.884 는 **측정이 아니라
    #    "2·3·4층은 같은 패널"이라는 가정**으로 2층 값을 물려받은 것이고, 사용자가 10/12 에
    #    **그 가정을 직접 취소**했다. 사진 9장(`docs/measurements/2026-10-12-홈버튼-줄자/`,
    #    췬영 10/07 17:51~17:53)에서 줄자 눈금을 읽고, **실제로 눌러서 성공한 두 점**으로
    #    환산했다: 2F ▲ 줄자 99.9 ↔ lift 0.944 → 5.5cm / 5F ▼ 99.3 ↔ 0.933 → 6.0cm.
    #       lift = 줄자높이 − 5.75cm
    #    검증: 1F 0.830 · 2F 0.942/0.882 · 5F 0.935 — **기존 확정값과 2mm 안**. 3·4층만 9~11cm 벗어난다.
    #    🔴 **±10mm 밴드다. mm 자리를 믿지 마라** — 오프셋 산출이 5.5~6.7cm 로 벌어진다
    #    (두 앞커 값 5.5/6.0 에 누르기 순간 잔차 2~7mm 를 엹으면). 아래 세 자리수는 중앙값일 뿐이다.
    #    보강 증거 셋(독립):
    #      ① **패널이 두 세대로 똑친다** — 신형(표시기+휠체어+QR) 1F 88.4·3F 89.4·4F 91.25cm /
    #        구형 2F 99.86·5F 99.4cm. 1F·5F QR 이 **같은 ID 2009-563** = 엘리베이터 한 대.
    #        "층마다 제각각"이 아니라 **교체된 층만 접근성 높이(80~90cm)로 내려왔다.**
    #      ② 9/9 사진 4장(base_z ▲ 96.93 / ▼ 90.69cm)은 **2층이 아니라 3 또는 4층**이다 — 2층 가설은
    #        깊이 편향이 **음수**여야 하는데 이 파이프라인은 전사례 **양수**(거리가 멀수록 짧게 읽힌다).
    #        3F/4F 가설은 ▲·▼ 가 요구하는 편향이 0.9~2.4mm 안에서 일치한다(자기정합).
    #        → 881751b 가 그걸 0.944 로 덮으면서 **3·4층을 오히려 ~7cm 더 틀리게** 만들었다.
    #      ③ 비전 탐색이 스스로 아래를 가려 했고 **표가 막았다**: 10/7 17:41:50
    #        `⛔ 탐색 스윗 보정을 4층 '^' 표값 0.944m ±15mm 로 클램프 — 명령 0.894(-50mm) → 0.929(-15mm)`
    #      ④ 실기 분모가 정확히 배타적이다 — 표에서 **검증된 것(2F·5F)은 줄자와 일치**하고,
    #        **줄자가 반박하는 것(3F·4F)은 실기 확인 0건**이다(3층 시도 0회, 4층 시도 3회·누르기 0회).
    #    ⚠ **아직 실기 미확인이다.** 4층 ▲ 를 0.855 로 한 번 눌러 보는 것이 세 줄기를 한꾸번에 닫는다.
    #    🔴 그리고 **표가 틀리면 복구 경로가 없다** — `_servo_step` 의 세로 판정이
    #    `abs(lift − 표값) ≤ 3mm` 라 **ey(실제로 본 버튼 위치)가 판정에서 빠진다.** 누르기 게이트의
    #    `PRESS_EY_MAX_MM` 도 세 자리 전부 "기록만, 누르기 진행"이다. 즉 높이는 **전 구간 개루프**고,
    #    표 오류는 "느린 성능 저하"가 아니라 **무조건 실패**로 나타난다.
    "3": {"^": 0.837, "s": 0.775},      # 줄자 89.45 / 83.25cm − 5.75 (±10mm, 실기 미확인 — 시도 0회)
    "4": {"^": 0.855, "s": 0.794},      # 줄자 91.28 / 85.15cm − 5.75 (±10mm, 실기 미확인 — 누르기 0회)
    "5": {"s": 0.933},                  # 종점 — ▼ 하나 (실측·점등 확인)
}


def _lift_hall_for(floor, tok):
    """승강장 버튼 높이 → lift(m). 층이나 방향을 모르면 None(= 기존 0.94 유지).

    모르면 추측하지 않는다. 틀린 층 값으로 틀린 높이에 가는 것이 한 값으로 버티는
    것보다 나쁘기 때문이다.
    """
    t = (tok or "").strip()
    if t not in ("^", "s") or not floor:
        return None
    return LIFT_HALL_BY_FLOOR.get(str(floor), {}).get(t)
# 교차검증: 위 LIFT_PRIOR_PANEL 주석의 독립 실측이 "0.91('5')~0.98('3' 부근)"이다.
# 이 표의 계산값은 '5'=0.930 / '3'=0.991 — 각각 2cm·1cm 안에서 맞는다.
# 그리고 '3'이 '5'보다 높다는 것이 두 소스 모두에서 같다 = 위아래 부호가 맞다.
#
# 조작반 높이대 밖에서는 행 보정을 하지 않는다 — 큰 점프는 이 기능의 일이 아니다.
# (연습용 태블릿 환경은 0.43~0.50 이라 이 대역 밖이고, 따라서 영향을 받지 않는다)
# 서보가 행 기준값에서 벗어날 수 있는 최대치. 행 간격이 56.8mm 이므로 그 절반인
# 28.4mm 가 "이웃 행을 누르기 시작하는" 경계다. 2026-09-09 실기가 그 경계를 실증했다 —
# 실패판이 +27.9mm, 성공판이 +3.9mm 였다. ±15mm 면 경계까지 13mm 여유가 남는다.
# 사용자 결정: "완전 고정인데 상한 추천 괜찮은 거 같아 … 우리가 맵핑을 해서 얻어낸
# 정보로 간다는거니까" — 모델을 기준으로 삼고 보정은 상한 안에서만 허용한다.
# 모델 신뢰 근거: 3D 매핑 계산 vs 이 코드의 행 높이 모델이 최대 2.7mm,
#                3D 계산 vs 오늘 실제 눌린 lift 가 1.2mm (verifier 독립 검증).
LIFT_ROW_SERVO_MAX_M = 0.015
LIFT_PANEL_BAND     = (0.80, 1.10)
# 이 이하 차이면 안 움직인다. 행 간격의 절반(2.8cm)은 **상한**일 뿐 근거가 되지 못한다 —
# 걸러내야 할 것은 "이웃 행까지 가는 이동"이 아니라 "의미 없는 미세 이동"이고, 그 크기를
# 정하는 것은 행 간격이 아니라 **표 모델의 자기 오차**다.
# 🔴 2026-09-09 13:55:51 실측 사고 (승강장 15:08:13 과 같은 사고의 차내판):
#   인식 자세 기본값은 0.940 이고 차내 행 목표는 0.991 / 0.930 / 0.873 이다.
#   '2'·'5'(0.930)는 기본값과 10mm 차이라 **15mm 데드밴드에 먹혀 복귀가 막혔다** —
#   13:55:02 에 prior 가 0.877→0.930 을 냈는데 그 뒤 지글·서보가 0.940 으로 올렸고,
#   재선택 때 "이미 그 높이"로 읽혀 표값으로 돌아가지 않았다. 그 상태로 눌러 허공.
#   문열림·3(+51mm)과 종·1·4(−67mm)만 움직이고 가운데 행만 안 움직이는 모양이었다.
# 폭은 표 모델의 자기 오차보다 작아야 의미가 있다 — 표 vs 실제 눌린 lift 1.2mm,
# 3D 계산 vs 행 모델 최대 2.7mm, 사진 행 클러스터 σ 2.7~3.2mm. 3mm 면 그 오차대 안이라
# 미세 이동만 걸러내고, 기본값(10mm 떨어진 값)은 걸러내지 않는다.
# 승강장(LIFT_HALL_DEADBAND_M)이 같은 이유로 먼저 3mm 가 됐다 — 같은 값으로 맞춘다.
LIFT_ROW_DEADBAND_M = 0.003
# 승강장은 같은 상수를 쓸 수 없다. 행 모델이 아니라 **층·방향마다 3D 실측 한 값**이고,
# 피해야 할 "이웃 행" 이 없으므로 2.8cm 기준이 근거가 되지 못한다.
# 🔴 2026-09-10 15:08:13 실측 사고:
#     [PRIOR] 승강장 5층 's' 목표 lift 0.933 — 이미 그 높이 (0.940, 차이 -0.7cm)
#   0.940 은 "거의 맞는 높이"가 아니라 **인식 자세 기본값**이다. 7mm 차이를 "이미 그
#   높이"로 읽어서 3D 실측값으로 돌아가지 않았다. 기본값을 목표로 착각한 것이다.
# 폭은 표 모델의 자기 오차보다 작아야 의미가 있다 — 표 vs 실제 눌린 lift 1.2mm,
# 3D 계산 vs 모델 최대 2.7mm, 중간층 σ 0.8mm. 3mm 면 그 오차대 안이라 "의미 없는
# 미세 이동"만 걸러내고, 기본값(7mm 이상 떨어진 값)은 걸러내지 않는다.
LIFT_HALL_DEADBAND_M = 0.003
# 누르기 직전 허용 잔차 = dz × 이 배수. dz 는 ±0.6cm 정의이고, d≈0.20m 에서 13px=0.62cm.
# 2.0 (=1.24cm) 이면 **버튼 면을 벗어난다**(버튼 지름 2cm 대) — 두 버튼 사이를 누르는
# 2026-09-09 +27.9mm 사고가 그 모양이었다. 1.5 (=0.93cm) 는 버튼 반경 안이다.
PRESS_RESID_MAX_MULT = 1.5
# 누르기 직전 **세로** 게이트(mm). 표값과 실제 조준 높이가 이만큼 어긋나면 누르지 않는다.
# 근거(승강장 5층 ▼ 누르기 31건 전수 조사):
#   사진값 0.9334 기준 ±6mm 안 → 13건 중 12건 닿음(92%)
#                    19mm 이상 낮음 → 13건 중  5건 닿음(38%)
#   높이가 0.930 으로 고정된 뒤(9/4~) 10건 중 9건(90%), 그 전 0.900~0.964 로 떠돌 때
#   21건 중 13건(62%). 높이를 표에 못 박는 것만으로 62%→90% 였다.
# 픽셀(dz)이 아니라 mm 인 이유: 표는 mm 로 적힌 값이고, 기존 결과 게이트
# 1.5*dz2 는 d=0.20m 에서 9.3mm 라 표 이탈보다 훨씬 좁다 — 세로를 표에 못 박은
# 뒤의 판정은 "조준이 덜 됐나"가 아니라 **"표대로 왔나"** 여야 한다.
# 🔴 좌우(ex)에는 쓰지 않는다 — 표에는 높이만 있고 x 는 없다(좌우는 폐루프 유지).
PRESS_EY_MAX_MM = 19.0

# ── 표값 lift 전송 재시도 (2026-11-18 실기) ──────────────────────────────────
# 드라이버 트래젝토리 서버는 단일-goal 이고, **앞선 goal 이 돌고 있으면 새 goal 을
# 반려한다**(선점이 아니다 — 75ms 간격도 거부됐다). 그래서 타겟이 정해지는 순간
# 나가는 표값 lift 가 인식 자세(4관절) goal 에 밀려 버려졌다. 아래 두 값은
# `_send_lift_pinned` 가 쓰는 대기 상한이다(실측: 응답 44~100ms / 100mm 이동 1~2s).
_LIFT_SEND_WAIT_SEC = 3.0    # 직전 goal 이 끝나길 기다리는 상한
_LIFT_ACK_WAIT_SEC  = 0.4    # 수락/거부 응답을 기다리는 창
_LIFT_SEND_TRIES    = 3      # 거부 시 재시도 횟수


def _lift_for_row(ri, nrows):
    """행 인덱스 → lift(m). row1 앵커에서 행 간격을 누적한다. 모르면 None.

    측정한 배치(3행)가 아니면 None 을 준다 — UI 로 배치를 바꿔 행 수가 달라지면
    행 간격 표가 맞지 않으므로, 추측하지 않고 폴백시킨다.
    """
    if ri is None or nrows != len(LIFT_ROW_PITCH_M) + 1 or not (0 <= ri < nrows):
        return None
    h = LIFT_ROW1_M
    for i in range(ri, 1):        # ri < 1 → 위로 (lift 증가)
        h += LIFT_ROW_PITCH_M[i]
    for i in range(1, ri):        # ri > 1 → 아래로 (lift 감소)
        h -= LIFT_ROW_PITCH_M[i]
    return h


def _row_of_label(tok):
    """배치(_layout_rows)에서 그 라벨이 몇 번째 행인지. 없으면 None."""
    t = (tok or "").strip()
    if not t:
        return None
    for ri, row in enumerate(_layout_rows):
        if any(x.strip() == t for x in row):
            return ri
    return None


def _lift_row_clamp(node, want, where):
    """**눈 감고 움직이는** lift 명령만 확정 기준값 ±LIFT_ROW_SERVO_MAX_M 안으로 묶는다.

    🔴 **묶어야 할 것은 눈 감고 헤매는 것이지, 눈 뜨고 좁혀가는 것이 아니다.**
       · 탐색 스윕(`_scan_step`) — 관측 없이 패턴대로 움직인다. 기준점이 없으면
         래칫으로 끌려간다 ⇒ **묶는다.**
       · 추적 서보(`_servo_step` 의 polish·추적) — 실제 버튼을 보고 오차를 좁히는
         **폐루프**다. 절대 기준으로 묶으면 **수렴 자체가 불가능해진다** ⇒ 안 묶는다.
       표값은 "어디서 시작할지"의 사전값이고 "어디서 끝나야 하는지"가 아니다.
       주차 자세(피치·바닥 기울기)가 바뀌면 필요한 lift 가 1cm 이상 달라진다 —
       그 몫은 표가 아니라 현장에서 오고, 그걸 메우는 것이 폐루프의 일이다.
    실측 둘이 이 구분을 증명한다:
       · 2026-09-10 15:29 승강장: 서보가 0.952~0.953 을 계속 요구했는데 0.948 로 잘려
         ey 가 -9~-10 에 고정 → CENTERED·APPROACH·READY **0회**. 사용자: "팔이 앞으로
         안 가".
       · 2026-09-09 15:44 차내: 같은 일이 **이미 있었다**. 2행 기준 클램프가 8회 발동
         (명령 +18~20mm → +15mm), ey 가 -10~-19 에 머물고, 그 뒤 로그 310줄 동안
         CENTERED·APPROACH·READY **0회**. 오늘 만든 결함이 아니라 드러난 결함이다.
       반대로 클램프가 무언가를 **막아 준** 기록은 없다 — 2026-09-09 의 "두 행 사이를
       눌렀다"는 사고는 인식 자세 goal 의 덮어쓰기였고(8807edd 가 뿌리를 쳤다) 서보
       드리프트가 아니었다.
    ※ press 시퀀스 내부 보정(`접근 중 높이`·`근접 재정렬 높이`)에는 **지금 클램프가
      없다** — 2026-09-10 에 두 자리 다 제거됐다(그 자리 주석 참조). 게다가 표를 아는
      동안에는 그 두 보정 **자체가 생략된다**(`_lift_pin_skip`, 2026-09-29): 높이는 표가
      정하고, 이웃 행을 누르지 않는지는 묶기가 아니라 **결과 게이트**(세로 19mm ·
      좌우 1.5·dz2)가 본다. 이 독스트링이 말하는 클램프가 아직 사는 곳은 탐색
      스윕(`_scan_step`) 하나뿐이다.

    기준값은 측정으로 확정된 것만 쓴다(`_lift_prior_exact`):
      · 차내 — 목표 버튼의 행 높이(행 모델)
      · 승강장 — 그 층·그 방향의 표 값(LIFT_HALL_BY_FLOOR), **층이 확정일 때만**
    기준이 없으면(층 미확정 · 표에 없는 토큰 · 목표 미정 · 행 모델 밖) 그대로
    통과시킨다. 🔴 기준이 없는데 묶으면 버튼을 못 찾고 서 있게 된다.
    클램프가 걸리면 얼마나 벗어나려 했는지 로그로 남긴다(조용히 묶지 않는다).

    **2026-09-10: 승강장이 `place != "cab"` 한 줄로 통째로 빠져나가고 있었다.**
    그때는 홀 기준값이 없었고(이 독스트링도 "홀 패널도 행 모델이 없으므로 통과다"
    였다), 이제 층별 표가 실제로 쓰이므로 기준이 생겼다
    (15:08:01 `[PRIOR] 승강장 5층 's' → lift 0.873→0.933 (+6.0cm · 3D 실측 기준)`).
    그날 0.933 에서 잠금까지 성공했는데 높이가 0.994 까지(+6.1cm) 끌려갔다 —
    이 클램프가 살아 있었으면 0.918~0.948 안에 갇혔다.
    사용자 요청: "OCR이 높이를 왔다갔다 하는 것을 그렇게 강하게 할 수 없게 해줘".

    **폭은 차내와 같은 상수를 쓴다.** 표 값의 실측 정확도는 mm 급이다(9/9 press
    0.877 vs 표 0.8759 = 1.2mm · 3D 계산 vs 모델 최대 2.7mm · 중간층 σ 0.8mm).
    1.5cm 는 그보다 5배 넉넉한데, 그래도 더 좁히지 않는 이유:
      · 버튼 지름이 2cm 대다 — 중심에서 1cm 벗어나도 같은 버튼 안이다. 표 정확도가
        아니라 **버튼 크기**가 실제 여유의 하한이다.
      · 로봇 주차 자세(피치·바닥 기울기)가 카메라 높이를 바꾸고, 그 오차는 표가 아니라
        **현장**에서 온다. 표 정확도만으로 폭을 정하면 그 몫이 없다.
      · 새 상수를 만드는 것보다 이미 검증된 값을 공유하는 편이 낫다. 좁히는 것은
        "클램프가 실제로 몇 mm 에서 걸렸나"를 실기로 모은 뒤에 할 일이다.

    ⚠ **한계: 기준값 근처의 틀린 값은 못 막는다.** 인식 자세 기본값 0.940 은
    0.933±1.5cm 안이라 그대로 통과한다 — 2026-09-10 15:08 의 "씬 재개가 타겟·잠금을
    날려 0.933 에서 0.940 으로 되돌아간" 건이 그 경우다. 그건 클램프로 막을 일이
    아니라 **재개 경로가 타겟·잠금을 보존하는 것**으로 고쳐야 한다. 이 클램프는
    증상의 폭을 묶을 뿐 그 원인을 대신하지 못한다.
    """
    try:
        with state_lock:
            pl = state["place"]
        if pl not in ("hall", "cab"):
            return want
        base = _lift_prior_exact(pl)   # 확정 기준값만. 없으면 None = 묶을 근거 없음
        if base is None:
            return want
        # 차내 판정은 1비트도 바뀌지 않는다: 예전 코드의 `ri is None → 통과` 는
        # `_lift_for_row(...) is None → 통과` 와 같은 조건이고(ri 가 있어도 행 모델
        # 밖이면 _lift_prior_for 가 ri=None 을 돌려줬다), 기준값도 같은 함수다.
        # 로그에 행 번호를 싣기 위해서만 따로 구한다.
        lo, hi = base - LIFT_ROW_SERVO_MAX_M, base + LIFT_ROW_SERVO_MAX_M
        if lo <= want <= hi:
            return want
        out = max(lo, min(hi, want))
        if pl == "cab":
            with state_lock:
                _tok = state.get("target_text")
            _ri = _row_of_label(_tok) if _tok else None
            _basis = f"{_ri}행 기준 {base:.3f}m"
            _tail = " 행 간격 절반(28mm)을 넘으면 이웃 행을 누른다"
        else:
            with state_lock:
                _fl, _tok = state.get("floor"), state.get("target_text")
            _basis = f"승강장 {_fl}층 '{_tok}' 표값 {base:.3f}m"
            _tail = " 표값은 3D 실측이다 — 그보다 멀리 갈 근거가 없다"
        node._dlog(f"[LIFT] ⛔ {where} 보정을 {_basis} ±"
                   f"{LIFT_ROW_SERVO_MAX_M*1000:.0f}mm 로 클램프 — "
                   f"명령 {want:.3f}({(want-base)*1000:+.0f}mm) → {out:.3f}"
                   f"({(out-base)*1000:+.0f}mm)." + _tail)
        return out
    except Exception:
        return want


def _lift_prior_for(place):
    """그 시점에 써야 할 lift 규정 높이 → (높이, 행인덱스 또는 None, 사유 또는 None).

    세 번째 값은 로그용 한 조각이다. **왜 그 높이로 갔는지**를 남기기 위한 것 —
    2026-09-09 에 "중간층에서 찍은 스냅샷 4장의 meta.floor 가 전부 5" 인 사례가
    나왔다. 층 추적값이 낡을 수 있으므로, 어떤 층 값으로 어떤 높이를 골랐는지가
    로그에 남아야 나중에 "왜 그 높이였지"를 추적할 수 있다.

    목표 버튼이 이미 정해져 있으면 **그 버튼의 행 높이**를 쓴다. 목표가 없으면
    (아직 어느 버튼인지 모를 때) 기존 탐색 높이다.

    왜 이 함수가 필요한가 — 2026-09-09 실기 1층 1차 실패의 직접 원인:
        13:53:36.445  [PRIOR] '1' = 2행 → lift 0.933→0.873
        13:53:36.458  -> joint_lift=0.873                        ← 행별 PRIOR
        13:53:36.625  -> ...gripper, joint_lift=0.940            ← 167ms 뒤 덮어씀
        13:53:36.697  [GOAL] ⛔ 거부됨 — 로봇이 움직이지 않음
        press 실측 lift 0.9011 (목표 0.873 대비 +27.9mm) → 두 행 사이 평면을 눌렀다
    뒤의 0.940 은 인식 자세 goal 에 얹혀 나가는 일반 탐색 높이였다. 단일-goal 서버라
    앞의 lift goal 이 선점·유실됐다(_set_place 독스트링이 이미 경고하던 그 사고다).
    그래서 "lift 를 쏘는 모든 곳이 같은 함수로 높이를 구한다"로 고쳤다. 타임스탬프나
    유예 창을 쓰지 않는다 — 목표가 정해져 있으면 누가 언제 쏘든 같은 답이 나오므로
    두 goal 의 **순서와 무관하게** 올바른 높이로 수렴한다.
    """
    if place == "hall":
        with state_lock:
            _fl, _tk = state.get("floor"), state.get("target_text")
            _cf = bool(state.get("floor_confirmed"))
        # 🔴 **확정된 층에서만** 표를 쓴다. 미확정 층(대시보드 부팅 초기값 "5")으로
        #    높이를 고르면 틀린 높이로 가고, 그건 한 값으로 버티는 것보다 나쁘다
        #    (_lift_hall_for 독스트링). 버튼 제한과 같은 기준이어야 한다.
        _h = _lift_hall_for(_fl if _cf else None, _tk)
        if _h is not None:
            return _h, None, f"승강장 {_fl}층 '{_tk}'"
        return (LIFT_PRIOR_CALL, None,
                "승강장 기본값 (층="
                + (f"{_fl}(미확정)" if (_fl and not _cf) else (_fl or "미설정"))
                + f" 목표={_tk or '미정'} — 표에 없음)")
    with state_lock:
        tok = state.get("target_text")
    ri = _row_of_label(tok) if tok else None
    h = _lift_for_row(ri, len(_layout_rows))
    if h is not None:
        return h, ri, f"차내 '{tok}' = {ri}행"
    return LIFT_PRIOR_PANEL, None, "차내 탐색 높이 (목표 미정)"


def _hall_tokens_for(floor):
    """그 층 승강장에 **실제로 있는** 호출 버튼 토큰 집합. 모르면 None(= 제한 없음).

    LIFT_HALL_BY_FLOOR 의 키가 곧 가용성이다 — 1층은 ▲ 하나(종점), 5층은 ▼ 하나.
    button_layout.json 은 건드리지 않는다. 그건 패널의 **물리 배치**이고 가용성이
    아니다. 가용성은 층에서 파생시킨다 — 그래야 층이 바뀌면 같이 바뀐다.
    """
    if not floor:
        return None
    row = LIFT_HALL_BY_FLOOR.get(str(floor))
    return set(row.keys()) if row else None


def _floor_block_map(floor, confirmed):
    """{토큰: 막는 이유} — **층에서 파생된** 제한만. 장소 모드 제한은 포함하지 않는다.

    🔴 층을 모르거나 미확정이면 **빈 dict**다. 모른다고 잠그면 조용히 아무것도 못
       하는 상태가 된다 — 2026-09-10 의 링 덫과 같은 실수를 반복하지 않는다.
       막는 것은 '층이 확정됐고, 그 층에 그 버튼이 없다'가 둘 다 참일 때만이다.
    서버와 UI 가 같은 답을 쓰도록 **여기 하나만** 진실이다(/status 가 이걸 싣고,
    /select 가 이걸로 거부한다). JS 에 규칙을 복제하지 않는다.
    """
    out = {}
    if not floor or not confirmed:
        return out
    ok = _hall_tokens_for(floor)
    if ok is not None:
        for t, lab in (("^", "▲"), ("s", "▼")):
            if t not in ok:
                out[t] = f"{floor}층 승강장에는 '{lab}'가 없습니다 (종점)"
    out[str(floor)] = f"이미 {floor}층입니다 — 그 층 버튼은 누를 이유가 없습니다"
    return out


def _target_block_reason(place, floor, confirmed, tok):
    """그 타겟을 지금 고를 수 없는 이유(사람이 읽는 한 줄) 또는 None(= 고를 수 있다).
    장소 모드 제한 + 층 파생 제한을 합친 것. /select 가 쓰는 최종 판정이다."""
    t = (tok or "").strip()
    if (place == "hall") != (t in ("^", "s")):
        return "현재 장소 모드에서 선택할 수 없는 타겟"
    return _floor_block_map(floor, confirmed).get(t)


DASH_URL = "http://localhost:8080"   # 대시보드 — 이미 /armleft 를 이 주소로 호출한다


def _floor_ask_dashboard(why=""):
    """대시보드에 층을 한 번 물어본다(**보조** 경로) → 층 문자열 또는 None.

    주 경로는 push 다 — 대시보드가 POST /switch_map 에 성공하면 POST /floor 로
    밀어 넣는다. 그게 사용자 모델("내가 4층이라 설정하면 엘리베이터도 바뀐다")과
    맞고, 폴링과 달리 **사람이 실제로 고른 순간에만** 값이 흐른다.
    이 함수는 그 push 를 놓친 구간(엘베앱이 나중에 켜졌을 때)에 쓴다. 호출은
    _floor_poll_boot 가 **여러 번** 한다 — 1회는 부족했다(아래).

    🔴 그래서 confirmed 를 대시보드가 주는 대로 받는다. 대시보드의 _current_floor 는
       부팅 초기값이 "5" 하드코딩이므로(main.py:298), 확정 여부를 같이 받지 않으면
       **틀린 층을 확정된 층처럼 쓰게 된다** — 그건 층을 모르는 것보다 나쁘다
       (_lift_hall_for 독스트링).

    실패를 조용히 넘기지 않는다. '못 받았다'와 '물어보지도 않았다'가 로그에서
    구분돼야 한다 — 2026-09-10 에 "층=미수신" 한 줄만 있어서 진단이 늦었다.
    블로킹하지 않는다: timeout 2.0s, 예외는 먹고 None. 호출부가 배경 스레드
    (_floor_poll_boot)뿐이라 씬·주행 흐름을 막지 않는다 — 그래서 1.0s 에서 올렸다.
    2026-09-10 실기에 1.0s 가 `TimeoutError` 로 끝났다(대시보드·nav2·카메라가 동시에
    뜨는 구간이었다).
    """
    node = _node_ref[0]

    def _say(msg):
        if node:
            node._dlog("[PRIOR] " + msg + (f" [{why}]" if why else ""))

    try:
        import urllib.request
        r = urllib.request.urlopen(f"{DASH_URL}/switch_map", timeout=2.0)
        d = json.loads(r.read().decode() or "{}") or {}
        fl, cf = d.get("floor"), bool(d.get("confirmed", False))
    except Exception as e:
        _say(f"층 조회 실패({e!r}) — 규정 높이({LIFT_PRIOR_CALL:.2f}) 그대로")
        return None
    if fl in (None, ""):
        _say(f"층 조회 응답에 floor 가 없다 — 규정 높이({LIFT_PRIOR_CALL:.2f}) 그대로")
        return None
    with state_lock:
        state["floor"] = str(fl)
        state["floor_confirmed"] = cf
    _say(f"층 조회 → {fl}층 "
         + ("(확정)" if cf else "(잠정 — 대시보드도 아직 사람이 고른 값이 아니다. "
                               "높이표·버튼 제한은 쓰지 않는다)"))
    return str(fl)


def _floor_poll_boot():
    """기동 직후 층 보조 폴링 — **확정을 받을 때까지 여러 번** 물어본다.

    2026-09-10 실기: 기동 2초 뒤 딱 1회 물었고 그게 `TimeoutError` 로 끝나 그 뒤
    층을 영원히 몰랐다(`[PRIOR] 승강장 's' 높이를 모름 (층=미수신)`).
    1회는 부족하다 — 대시보드가 우리보다 늦게 뜰 수도 있고, 응답이 부팅 혼잡에
    밀릴 수도 있고, 사람이 아직 '이 층 확인'을 안 눌렀을 수도 있다.

    멈추는 조건은 **확정을 받았을 때**다. push(POST /floor)가 먼저 도착해도 멈춘다
    (같은 플래그를 본다). 잠정만 받으면 계속 물어본다 — 잠정은 쓰지 않는 값이라
    받아도 할 일이 남아 있다.
    마지막에 못 받았으면 그 사실을 남긴다. 조용히 포기하지 않는다.
    """
    _waits = (2.0, 3.0, 5.0, 10.0, 20.0, 40.0)   # 누적 2·5·10·20·40·80초
    for i, w in enumerate(_waits, 1):
        time.sleep(w)
        with state_lock:
            if state.get("floor_confirmed"):
                return
        _floor_ask_dashboard(f"엘베앱 기동 {i}/{len(_waits)}")
        with state_lock:
            if state.get("floor_confirmed"):
                return
    node = _node_ref[0]
    if node:
        node._dlog(f"[PRIOR] 층 확정을 못 받았다 (보조 폴링 {len(_waits)}회, 80초) — "
                   "대시보드에서 '이 층 확인'을 누르면 그때 push 로 들어온다. "
                   "그때까지 승강장 높이표·버튼 제한은 쓰지 않는다")


def _lift_prior_exact(place=None):
    """**측정으로 확정된** 높이만 돌려준다(승강장 층별 표 / 차내 행 모델). 모르면 None.

    `_lift_prior_for` 는 모를 때도 기본값(0.94)을 주므로 "확정인가"를 구분할 수 없다.
    확정일 때만 써야 하는 곳이 있어서 따로 둔다 — 지금은 탐색 스윕의 기준점이다.
    사유 문자열을 파싱해 구분하지 않는다(문구가 바뀌면 조용히 깨진다). 표/모델
    조회 함수를 직접 불러서, 그 함수들이 None 을 주는 것이 곧 "모른다"가 되게 한다.

    🔴 층은 **확정된 것만** 쓴다 — 미확정 층으로 고른 높이는 확정 높이가 아니다
    (`_lift_hall_for` 독스트링: 틀린 층으로 틀린 높이에 가는 것이 더 나쁘다).
    """
    with state_lock:
        pl  = place or state.get("place")
        tok = state.get("target_text")
        fl  = state.get("floor")
        cf  = bool(state.get("floor_confirmed"))
    if pl == "hall":
        return _lift_hall_for(fl if cf else None, tok)
    if pl == "cab":
        return _lift_for_row(_row_of_label(tok) if tok else None, len(_layout_rows))
    return None


def _lift_pin(place=None):
    """**표를 아는 동안의 고정 높이**와 허용폭 → (높이, 폭). 모르면 (None, None).

    사용자 결정(2026-09-29): "OCR-RCNN이 lift를 조정하는 것은 빼. 우리는 지금
    완벽한 표를 얻었잖아." 버튼을 고르면 높이는 표가 정하고, 그 뒤 ey(세로 잔차)로
    높이를 고치지 않는다.

    🔴 `_lift_prior_exact` 가 None 이면 여기도 None 을 준다 = **고정 모드 아님**.
       그때는 기존 동작이 하나도 바뀌지 않는다. 표를 모르는데 고정하면 로봇이
       아무것도 못 한다 — 이것이 이 변경 전체에서 제일 중요한 조건이다.
    허용폭은 새 상수를 만들지 않고 이미 쓰던 데드밴드(각 3mm)를 그대로 쓴다:
      · 승강장 LIFT_HALL_DEADBAND_M · 차내 LIFT_ROW_DEADBAND_M
    🔴 지켜야 할 것은 **판정 폭 ≥ 명령 데드밴드** 라는 순서 하나다. 반대가 되면
       "움직이기엔 작고 인정하기엔 먼" 죽은 구간이 생겨 영구 교착이 된다. 같은 값은
       그 구간이 비어 있는 가장 빡빡한 안전점이다.
    폭을 넓히지 않는 이유(2026-09-29, 한 번 8mm 로 갈랐다가 되돌림): 근거 실측이
    **표값 ±6mm 92% / 19mm 이상 38%** 다. 판정 폭을 8~12mm 로 넓히면 그 사이 구간,
    즉 **닿을 확률이 낮은 자세를 초록불로 승인**하게 된다 — 62%→90% 와 반대 방향이다.
    (채터링 우려는 근거가 없었다: 지글·스윕은 `if not usable:` 블록 안이고 그 블록은
     무조건 return 이라 타겟이 보이는 동안 한 번도 돌지 않는다. 실제 순서는
     못 읽음→지글→읽힘→표값 복귀→도착→CENTERED 이고 대가는 지연 몇 초다.)
    ⚠ 남는 위험은 하나 — 리프트가 표값 3mm 안에 못 앉으면 CENTERED 가 영영 안 걸린다.
      파일 내 증거는 1.2~1.9mm 급이라 여유가 얇다. 그 경우 `[LIFT] 표값 복귀` 가 2초마다
      같은 숫자로 찍히므로 조용한 교착은 아니다 — 그게 보이면 판정 폭만 6mm 로 가른다.
    """
    with state_lock:
        pl = place or state.get("place")
    h = _lift_prior_exact(pl)
    if h is None:
        return None, None
    return h, (LIFT_HALL_DEADBAND_M if pl == "hall" else LIFT_ROW_DEADBAND_M)


def _ey_mm(ey_px, dist):
    """세로 잔차(px) → 실거리(mm). 1cm = 4.2/d px 의 역 (mm = px * d / 0.42).
    거리를 모르면 _aim_offsets·_dead_zone_px 와 같은 기본값을 쓴다."""
    d = dist if (dist and 0.10 < dist < 1.0) else AIM_DIST_DEFAULT
    return ey_px * d / 0.42


def _lift_row_prior(node, place, tok):
    """차내 층버튼: 목표 버튼의 행 높이로 lift 를 맞춘다. 홀(▲▼)은 건드리지 않는다.

    USE_HEIGHT_PRIOR 와 무관하게 동작한다 — 그 플래그는 "탐색 높이로 크게 점프"를
    켜고 끄는 것이고, 이쪽은 이미 조작반 높이대에 있는 팔을 행에 맞춰 수 cm 다듬는
    것이라 성질이 다르다. 대역(LIFT_PANEL_BAND) 밖이면 아무것도 하지 않으므로
    연습 환경에서 큰 점프가 생길 여지도 없다.
    행을 못 찾거나 대역 밖이면 기존 높이를 그대로 두고 사유를 로그로 남긴다 —
    지금보다 나빠지지 않는 것이 이 함수의 하한이다.
    """
    if place == "hall":
        # 승강장은 행 모델이 아니라 층별·방향별 표를 쓴다. 층이나 방향을 모르면
        # 아무것도 하지 않는다(기존 0.94 그대로) — 추측해서 움직이지 않는다.
        with state_lock:
            fl, cur = state.get("floor"), state["lift"]
            cf = bool(state.get("floor_confirmed"))
        # 위 _lift_prior_for 와 같은 기준 — 확정된 층에서만 표를 쓴다.
        h = _lift_hall_for(fl if cf else None, tok)
        if h is None:
            # '못 받았다'와 '받았지만 사람이 고른 값이 아니다'를 갈라서 남긴다.
            # 2026-09-10 에 "층=미수신" 한 줄만 있어서 원인 추적이 늦었다.
            _st = "미수신" if not fl else ("미확정" if not cf else f"{fl}층(표에 없음)")
            node._dlog(f"[PRIOR] 승강장 '{tok}' 높이를 모름 "
                       f"(층={_st}) — 규정 높이({LIFT_PRIOR_CALL:.2f}) 그대로")
            return
        if cur is None:
            node._dlog(f"[PRIOR] lift 현재값 미수신 — 승강장 높이 보정 생략 "
                       f"(목표였던 값 {h:.3f})")
            return
        if abs(cur - h) <= LIFT_HALL_DEADBAND_M:   # 차내(행)와 같은 3mm — 위 주석
            node._dlog(f"[PRIOR] 승강장 {fl}층 '{tok}' 목표 lift {h:.3f} — "
                       f"이미 그 높이 ({cur:.3f}, 차이 {(h - cur) * 1000:+.0f}mm)")
            return
        node._dlog(f"[PRIOR] 승강장 {fl}층 '{tok}' → lift {cur:.3f}→{h:.3f} "
                   f"({(h - cur) * 100:+.1f}cm · 3D 실측 기준)")
        if not node._send_lift_pinned(h, f"승강장 {fl}층 '{tok}'"):
            node._dlog("[PRIOR] ⛔ lift 명령이 안 나갔다 — 승강장 높이 미적용")
        return
    if place != "cab":
        return
    ri  = _row_of_label(tok)
    tgt = _lift_for_row(ri, len(_layout_rows))
    with state_lock:
        cur = state["lift"]
    if tgt is None:
        node._dlog(f"[PRIOR] '{tok}' 의 행을 배치에서 못 찾음 — 행 보정 생략, "
                   f"규정 높이({LIFT_PRIOR_PANEL:.2f}) 그대로")
        return
    if cur is None:
        node._dlog(f"[PRIOR] lift 현재값 미수신 — 행 보정 생략 "
                   f"('{tok}' = {ri}행, 목표였던 값 {tgt:.3f})")
        return
    if not (LIFT_PANEL_BAND[0] <= cur <= LIFT_PANEL_BAND[1]):
        node._dlog(f"[PRIOR] lift {cur:.3f} 가 조작반 높이대 "
                   f"{LIFT_PANEL_BAND[0]:.2f}~{LIFT_PANEL_BAND[1]:.2f} 밖 — 행 보정 생략 "
                   "(여기서 큰 점프는 하지 않는다)")
        return
    if abs(cur - tgt) <= LIFT_ROW_DEADBAND_M:
        node._dlog(f"[PRIOR] '{tok}' = {ri}행, 목표 lift {tgt:.3f} — 이미 그 높이 "
                   f"({cur:.3f}, 차이 {(tgt - cur) * 100:+.1f}cm)")
        return
    node._dlog(f"[PRIOR] '{tok}' = {ri}행 → lift {cur:.3f}→{tgt:.3f} "
               f"({(tgt - cur) * 100:+.1f}cm · 행 간격 실측 기준)")
    if not node._send_lift_pinned(tgt, f"차내 '{tok}' {ri}행"):
        node._dlog("[PRIOR] ⛔ lift 명령이 안 나갔다 — 행 높이 미적용")



# ── press 전후 프레임 저장 (누름 검증용) ─────────────────────────────────────
# 왜: press 경로는 디스크에 이미지를 한 장도 안 남긴다. 저장 경로는 POST /snapshot
# 하나뿐이고 사람이 눌러야 하며, /fail.jpg 는 메모리 전용이다. 그래서 "버튼 불이
# 켜졌나"로 press 를 검증할 수 있는지조차 판정이 안 된다. 프레임은 이미 메모리에
# 있으므로(_raw_full) 저장만 하면 된다 — 새 구독·카메라 설정 변경 없음.
#
# 시점 4장: A=누르기 직전 / B=팔 최대 전진(가림 기록용) / C=복귀 완료 직후(주 판정)
#           D=C+2초(점등이 늦는 패널 대비)
#
# ※ CPU 제약이 설계를 지배한다. 2026-09-07 정지상태 실측으로 엘베앱을 켜면 부하가
#   4.5 → 17.3(16코어 포화), /scan 최악지연 0.136 → 0.259s, 지터 3배다. 그래서:
#     · '촬영'은 프레임 **참조 하나를 집는 것**뿐이다(복사도 인코딩도 안 한다).
#       _on_image 가 매 프레임 새 배열을 만들어 _raw_full 에 대입하므로, 참조를
#       붙들어 두면 그 프레임은 덮어쓰이지 않는다.
#     · '저장'은 press 가 **완전히 끝난 뒤** 한꺼번에 한다(아래 워커가 pressing 을 본다).
#     · 워커는 프로세스 전체에 **하나**다. press 마다 스레드를 만들지 않는다.
#     · 큐가 밀리면 오래된 것을 **버린다**. 절대 블로킹하지 않는다.
PRESS_FRAME_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                "..", "snapshots", "press"))
# 사람이 찍은 스냅샷(snapshots/<ts>_<label>)과 섞이지 않게 하위 폴더를 쓴다.
PRESS_FRAME_KEEP = 40     # press 회차 폴더 보관 개수 (1회 4장)
PRESS_Q_MAX      = 16     # 대기 큐 상한 — 넘으면 오래된 것부터 버린다
# JPEG 품질 — 점등 측정은 ROI 안 **R>200 화소비율**이라 고품질이 필요 없다.
# (2026-11-18: 종전 주석은 "평균 밝기·색"이라고 적었는데 그 지표로는 안 갈렸다.
#  지금 쓰는 지표는 _lit_ratio 다. A 와 D 가 **둘 다 q75** 라 비교 조건이 같다 —
#  한쪽만 품질을 바꾸면 포화 화소 수가 달라져 비교가 깨진다. 같이 움직일 것.)
# C(주 판정)만 높다. 나중에 색·대비까지 봐야 하는 장면이 그것뿐이다.
# B 는 가림 정도만 보는 기록이라 가장 낮다.
PRESS_JPEG_Q = {"A_before": 75, "B_push": 55, "C_after": 92, "D_after2s": 75}
PRESS_SAVE_B = True       # B 가 필요 없으면 False — A·C 만으로 판정은 성립한다

# ── 점등 측정 (2026-11-18) ────────────────────────────────────────────
# 버튼이 켜지면 램프가 **포화**한다 — R 만 오르는 게 아니라 R·G·B 가 다 오른다.
# 그래서 '붉기'(R-(B+G)/2)로는 안 갈린다: 과거 32건에서 켜진 사진도 안 켜진 사진도
# 전부 +2~+8%p 였다(처음 그 지표로 재서 "분리 안 됨" 이라고 잘못 읽었다).
# 갈리는 건 **밝기**다 — ROI 안에서 R 채널이 LIT_R_MIN 을 넘는 화소의 비율.
#   과거 스냅샷 전수(roi_raw 가 있는 32건) 실측:
#     꺼짐 0.0~9.8% (n=21)  /  켜짐 13.0~48.8% (n=21)   ← 겹치는 구간이 0
#   타겟 특이성도 확인 — 차내 '3' 누른 회차: '3' +21.5%p vs '2' +0.4 '5' +0.2 문열림 +0.2
#
# 🔴 **측정만 한다. 성공/실패로 부르지 않는다.**
#   32건 중 9건이 "변화 없음"인데, 그 중 하나(11/18 승강장 's')는 여정이 성공했다 —
#   엘리베이터가 왔다. 즉 변화 없음 ≠ 누르기 실패다. 사람이 먼저 눌렀거나(11/18 '^'
#   스냅샷에는 사람 손가락이 찍혀 있다) 그 각도에서 램프가 안 보였을 수도 있다.
#   그 9건의 정체를 가르기 전에 사용자에게 "불이 안 켜졌습니다"라고 말하면
#   시각장애인이 확인할 수 없는 오보가 된다(뿌리 B). 그래서 지금은 로그·화면까지만.
LIT_R_MIN     = 200    # R 채널이 이 값을 넘는 화소를 '밝다'로 센다
LIT_ON_RATIO  = 11.0   # % — 켜짐/꺼짐 경계. 실측 두 분포(9.8 / 13.0) 사이
LIT_DELTA_MIN = 10.0   # %p — 이만큼 올랐으면 '눌러서 켜졌다'
LIT_POSE_TOL_M = 0.004 # m — A/D 자세가 이 안이면 '같은 자세'. 엔코더가 5~7째
                       #     자리에서 흔들려 == 비교는 항상 거짓이 된다

_press_q        = collections.deque()
_press_q_lock   = threading.Lock()
_press_q_ev     = threading.Event()
_press_worker   = None
_press_dropped  = 0


def _press_run_dir(scene, tgt):
    """이번 press 회차의 저장 폴더 경로. 만들지는 않는다(워커가 만든다)."""
    safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in str(tgt or "none"))
    return os.path.join(PRESS_FRAME_DIR,
                        f"{time.strftime('%Y%m%dT%H%M%S')}_scene{scene}_{safe}")


def _press_frames_prune():
    """오래된 press 회차 폴더 정리 — 디스크를 채우지 않는다."""
    try:
        ds = sorted(d for d in os.listdir(PRESS_FRAME_DIR)
                    if os.path.isdir(os.path.join(PRESS_FRAME_DIR, d)))
        for d in ds[:-PRESS_FRAME_KEEP]:
            shutil.rmtree(os.path.join(PRESS_FRAME_DIR, d), ignore_errors=True)
    except Exception:
        pass


def _press_capture(node, run_dir, tag, extra=None, delay=0.0):
    """프레임 '촬영' — 참조 하나를 집어 큐에 넣는 것뿐이다. 모션 경로에서 불려도 안전.

    자세 메타(lift/arm_ext)도 **이 순간** 값을 함께 넣는다. 저장이 나중이라 쓰는
    시점에 읽으면 이미 팔이 움직인 뒤의 값이 들어가 A/C 비교가 무의미해진다.
    delay>0 이면 그만큼 뒤에 집는다(D 시점) — 자는 스레드 하나이고 CPU 는 안 먹는다.
    """
    def _grab():
        try:
            fr = getattr(node, "_raw_full", None)
            if fr is None:
                fr = getattr(node, "_last_grip_raw", None)
            with state_lock:
                snap = {"lift": state["lift"], "arm_ext": state["arm_ext"],
                        "scene": state.get("scene"), "target": state.get("target_text"),
                        "press_status": state.get("press_status"),
                        "rot_grip": state["rot_grip"]}
            item = (run_dir, tag, fr, dict(extra or {}), snap,
                    getattr(node, "_letterbox", None), time.time())
            global _press_dropped
            with _press_q_lock:
                while len(_press_q) >= PRESS_Q_MAX:
                    _press_q.popleft()
                    _press_dropped += 1
                _press_q.append(item)
                dropped = _press_dropped
            _press_q_ev.set()
            _press_worker_start(node)
            if dropped:
                node._dlog(f"[PFRAME] ⚠ 큐가 밀려 오래된 프레임 {dropped}장 버림 "
                           f"(상한 {PRESS_Q_MAX})")
                with _press_q_lock:
                    _press_dropped = 0
        except Exception as e:
            try:
                node._dlog(f"[PFRAME] ⛔ {tag} 촬영 실패 — {e} (press 는 계속한다)")
            except Exception:
                pass
    try:
        if delay > 0.0:
            def _later():
                time.sleep(delay)
                _grab()
            threading.Thread(target=_later, daemon=True).start()
        else:
            _grab()
    except Exception:
        pass


def _press_worker_start(node):
    """저장 워커를 한 번만 띄운다. 프로세스 전체에 하나다."""
    global _press_worker
    if _press_worker is not None and _press_worker.is_alive():
        return
    _press_worker = threading.Thread(target=_press_worker_loop, args=(node,), daemon=True)
    _press_worker.start()


def _press_worker_loop(node):
    """큐를 비우는 유일한 스레드. press 가 끝난 뒤에만 쓴다."""
    try:
        os.nice(10)          # 우선순위 낮춤 — 실패해도 무시한다
    except Exception:
        pass
    while True:
        _press_q_ev.wait()
        # press 진행 중에는 인코딩을 시작하지 않는다 — 모션과 CPU 를 다투지 않게.
        while True:
            with state_lock:
                busy = bool(state.get("pressing"))
            if not busy:
                break
            time.sleep(0.2)
        while True:
            with _press_q_lock:
                if not _press_q:
                    _press_q_ev.clear()
                    break
                item = _press_q.popleft()
            _press_frame_write(node, *item)


def _lit_ratio(frame, roi):
    """ROI 안에서 R>LIT_R_MIN 인 화소의 비율(%). 못 재면 None.

    roi 는 **raw_full 좌표계**(= frame 과 같은 축)여야 한다 — meta["roi_raw"] 다.
    표시좌표(roi_ocr)를 그대로 넣으면 레터박스만큼 밀린 엉뚱한 패치를 잰다.
    """
    if frame is None or not roi:
        return None
    try:
        h, w = frame.shape[:2]
        x1 = max(0, int(roi["x1"])); y1 = max(0, int(roi["y1"]))
        x2 = min(w, int(roi["x2"])); y2 = min(h, int(roi["y2"]))
        if x2 - x1 < 4 or y2 - y1 < 4:
            return None            # 박스가 프레임을 벗어났거나 너무 작다
        p = frame[y1:y2, x1:x2]
        r = p[:, :, 2] if p.ndim == 3 else p       # BGR — R 은 2번 채널
        return round(float((r > LIT_R_MIN).mean()) * 100.0, 2)
    except Exception:
        return None


def _press_lit_compare(node, run_dir, meta_d):
    """A(누르기 직전) 와 D(복귀+2초) 의 점등값을 대조한다. 한 경우만 **판정**이다.

    🔴 2026-11-30 — `변화 없음` **이고 A 가 꺼짐 분포일 때만** press_fail_ts 를 올린다.
       나머지(켜짐·전부터 켜짐·꺼짐 전환·측정 불가)는 종전대로 기록만 한다.

    왜 이제 판정으로 올리나 — 11/30 실기가 ⓐ/ⓑ 를 갈라 줬다. 종전에 승격을 보류한
    이유는 과거 32건 중 "변화 없음" 9건이 ⓐ 못 눌렀다 / ⓑ 사람이 먼저 눌렀다 중
    어느 쪽인지 가를 수 없어서였다(LIT_* 상수 위 주석). 가르는 법도 거기 적어 뒀다:
    **A 값이 이미 높으면 ⓑ다.** 11/30 10:56:44 ① 호출: `0.0% → 0.1%` — A 가 0.0 이니
    ⓑ 가 원리상 불가능하고, 사용자도 "하행 버튼이 켜졌는지 보기 어려웠다"고 했다.
    실제로 그 여정은 ▼ 를 누르지 못한 채 `✅ 누르기 완료` 로 ② 로 넘어갔다 —
    뿌리 B(실패가 사용자에게 전달되지 않는다) 그 자체다.

    분리 근거(과거 42건 전수, R>200 화소비율): 꺼짐 0.0~9.8% / 켜짐 13.0~48.8% — 겹침 0.

    ⚠ 한계 둘, 알고 쓴다.
      · ROI 가 타겟 잠금 폴백(최대 20초 전 관측)이면 밝기가 버튼 아닌 곳을 재고 있을
        수 있다. 그 경우 A·D 가 둘 다 0% 로 나와 여기서 "못 눌렀다"로 읽힌다. 다만
        ROI 가 틀렸다면 조준도 틀렸을 가능성이 높으므로 사람에게 묻는 것이 맞다.
      · 틀린 실패의 대가는 **버튼 한 번 더 누르기**다(사람 확인 게이트로 가는 것이
        전부 — 모션은 바뀌지 않는다). 2026-10-07 에 접촉 판정이 그 대가를 세 번
        치르게 했던 것과 달리, 이 지표는 겹침 0 이라 거짓음성률이 훨씬 낮다.
    """
    try:
        b = meta_d.get("lit_ratio")
        a, same_pose, ma = None, None, {}
        try:
            with open(os.path.join(run_dir, "A_before.json"), encoding="utf-8") as f:
                ma = json.load(f)
            a = ma.get("lit_ratio")
            # 같은 자세에서 찍힌 두 장이어야 밝기 차이를 '점등'으로 읽을 수 있다.
            # 🔴 == 로 비교하면 **항상 다르다고 나온다** — 엔코더값이 5~7째 자리에서
            #   흔들린다(실측: lift 3e-6, arm_ext 5e-5 차이). 과거 39건 전부에
            #   "자세 다름" 경고가 붙었다. 눈에 보이는 차이가 나는 폭으로 재야 한다.
            same_pose = all(
                x is not None and y is not None and abs(x - y) <= LIT_POSE_TOL_M
                for x, y in ((ma.get("lift"), meta_d.get("lift")),
                             (ma.get("arm_ext"), meta_d.get("arm_ext"))))
        except Exception:
            pass
        # D 의 target 은 비어 있는 게 보통이다 — +2초 기다리는 사이에 그리퍼 열기가
        # 끝나 target_text 가 해제되는 경우가 있다(과거 39건 전부 None). A 를 쓴다.
        tgt = ma.get("target") or meta_d.get("target") or "?"
        if a is None or b is None:
            node._dlog(f"[LIT] '{tgt}' 점등 측정 불가 — A={a} D={b} "
                       "(ROI 없음·프레임 없음·A 메타 없음 중 하나)")
            with state_lock:
                # 판정 못 했다는 것도 '끝났다'다 — 대시보드가 창을 다 기다리지 않게.
                state["lit_verdict_ts"] = time.time()
            return
        d = b - a
        if d >= LIT_DELTA_MIN or (a < LIT_ON_RATIO <= b):
            # 경계를 넘어선 것 자체가 신호다. 실측 4.7%→13.0% 은 상승폭이 8.2%p 로
            # LIT_DELTA_MIN 에 못 미치지만, 꺼짐 분포를 벗어나 켜짐 분포로 들어갔다.
            v = "눌러서 켜짐"
        elif a >= LIT_ON_RATIO and b >= LIT_ON_RATIO:
            v = "누르기 전부터 켜져 있었음"
        elif a >= LIT_ON_RATIO > b:
            v = "켜져 있다가 꺼짐(엘베 도착?)"
        else:
            v = "변화 없음"
        line = f"'{tgt}' 점등 {a:.1f}% → {b:.1f}% ({d:+.1f}%p) = {v}"
        if same_pose is False:
            line += " ⚠A/D 자세 다름 — 밝기 비교 신뢰 낮음"
        # 🔴 유일한 판정 분기 — 근거는 이 함수 독스트링에 있다.
        #   "변화 없음" + A 가 꺼짐 분포 + A/D 자세 비교 가능 → 못 눌렀다.
        _judge_off = (v == "변화 없음" and a < LIT_ON_RATIO and same_pose is not False)
        node._dlog(f"[LIT] {line}"
                   + ("  🚨 못 눌렀다로 판정 — 사람 확인으로 넘긴다"
                      if _judge_off else "  (기록만 — 판정·분기에 쓰지 않는다)"))
        with state_lock:
            state["lit_note"] = line
            state["lit_verdict_ts"] = time.time()
            if _judge_off:
                # 기존 배선을 그대로 쓴다: press_fail_ts → /status scene_press_failed
                # → 대시보드 _elev_wait_press_done 이 "press_failed" 를 돌려주고
                # → _press_done_or_confirm 이 사람에게 "불이 켜졌으면 '다음'" 을 묻는다.
                # press_ok_ts 는 **지우지 않는다** — 누르기 시퀀스는 실제로 끝났고,
                # 판정 비교는 `_pf > _pk` 로 시각 순서가 가린다(이게 그 뒤에 온다).
                state["press_fail_ts"] = time.time()
    except Exception:
        pass


def _press_frame_write(node, run_dir, tag, frame, extra, snap, lb, ts):
    """실제 인코딩·디스크 쓰기. 워커 스레드에서만 불린다.

    프레임이 없어도 메타는 남긴다 — "그때 프레임이 없었다"도 자료다.
    어떤 실패도 삼킨다: 이 함수가 press 를 깨뜨리면 안 된다.
    """
    try:
        os.makedirs(run_dir, exist_ok=True)
        meta = {
            "tag": tag, "ts": ts,
            "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ts)),
            "scene": snap.get("scene"), "target": snap.get("target"),
            "press_status": snap.get("press_status"),
            # A 와 C 가 같은 자세였는지 확인할 근거 — 둘의 lift/arm_ext 가 같아야
            # 밝기 차이를 '점등'으로 읽을 수 있다. 촬영 순간의 값이다.
            "lift": snap.get("lift"), "arm_ext": snap.get("arm_ext"),
            # 프레임은 회전 적용 후(_raw_full)다. ROI 좌표계와 같은 축이라 역변환이
            # 그대로 맞는다. 회전 단계도 남겨 센서 원본과의 관계를 복원할 수 있게 한다.
            "frame_source": "raw_full(rotated)", "rot_grip": snap.get("rot_grip"),
            "letterbox": ({"scale": lb[0], "off_x": lb[1], "off_y": lb[2]}
                          if lb else None),
            "roi_ocr": extra.pop("roi_ocr", None),
            "jpeg_quality": PRESS_JPEG_Q.get(tag, 75),
            "missing": [],
        }
        # ROI 역변환: 원본(raw_full) 좌표 = (표시좌표 - off) / scale
        r = meta["roi_ocr"]
        if r and lb:
            sc, ox, oy = lb
            meta["roi_raw"] = {"x1": (r["x1"] - ox) / sc, "y1": (r["y1"] - oy) / sc,
                               "x2": (r["x2"] - ox) / sc, "y2": (r["y2"] - oy) / sc}
        else:
            meta["roi_raw"] = None
            if r and not lb:
                meta["missing"].append("letterbox")
        meta.update(extra)
        if frame is None:
            meta["image"] = None
            meta["missing"].append("frame")
        else:
            fn = f"{tag}.jpg"
            cv2.imwrite(os.path.join(run_dir, fn), frame,
                        [cv2.IMWRITE_JPEG_QUALITY, meta["jpeg_quality"]])
            meta["image"] = fn
            meta["frame_hw"] = [int(frame.shape[0]), int(frame.shape[1])]
            # 자동노출(AE)이 살아 있다(런치가 D405 노출 파라미터를 주지 않는다).
            # 팔이 들어왔다 빠지면 AE 가 전체 밝기를 바꿔 점등과 구분이 안 되므로,
            # 나중에 정규화할 수 있도록 전체 프레임 평균 밝기를 남긴다.
            # (AE 고정 파라미터는 넣지 않는다 — 그건 카메라 구성 변경이라 별건이다)
            meta["frame_mean"] = round(float(frame.mean()), 3)
            # 점등 측정 — ROI(버튼 박스) 안에서 R>200 인 화소 비율(%).
            # roi_raw 가 없으면(레터박스 미수신·박스 없음) None 이고 그대로 남는다.
            meta["lit_ratio"] = _lit_ratio(frame, meta["roi_raw"])
        with open(os.path.join(run_dir, f"{tag}.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=1)
        if tag == "A_before":
            _press_frames_prune()
        if tag == "D_after2s":
            # A 는 이 시점에 이미 디스크에 있다(큐가 순서를 지키고 D 는 +2초 뒤 촬영).
            _press_lit_compare(node, run_dir, meta)
    except Exception as e:
        try:
            node._dlog(f"[PFRAME] ⛔ {tag} 저장 실패 — {e} (press 는 계속한다)")
        except Exception:
            pass


PRESS_DEPTH        = 0.015  # m — 버튼 표면을 지나 밀어넣는 깊이 (버튼 스트로크)
PRESS_DIST_MAX     = 0.60   # m — 이보다 멀면 누르기 거부
ARM_EXT_MIN, ARM_EXT_MAX = 0.00, 0.50  # wrist_extension 안전 범위

# ── 베이스 전후 X정렬 (라이다 가드) ────────────────────────────────────
# 버튼의 좌우 오차를 로봇 전/후진으로 잡는다 (벽과 평행하게 선 상태 전제).
# 안전 3중: 이동 방향 ±30° 라이다 섹터 여유 확인 / 1회·누적 이동 상한 / 토글 ON일 때만.
LASER_YAW_OFFSET = 3.141592653589793  # 실측 TF: laser가 base 기준 180° 회전 장착
BASE_STEP_MAX    = 0.04   # m — 1회 이동 상한
BASE_TRAVEL_MAX  = 0.15   # m — 누적 이동 상한 (넘으면 정지, 주차가 틀렸다는 뜻)
# 🔴 회전이 일어나면 위 누적을 **0 으로 돌린다** (2026-11-05 실기 근거).
#   예산의 뜻은 "주차 위치가 틀렸다"를 잡는 것이다. 그런데 제자리 회전은 '횡' 의
#   기준축 자체를 돌려버리므로, 회전 전에 쌓인 횡이동 누적은 회전 뒤의 횡오차와
#   **같은 축의 양이 아니다.** 그걸 계속 더하면 예산이 자기 회전 때문에 소모된다.
#   325호 ⑤ 실측 — 회전과 횡이동이 번갈아 들어가며 서로를 되돌렸다:
#       ROTATE +12.8° → +4.0 → -4.0 → ROTATE -4.4° → -3.3 → +2.4 → +0.9 → -0.8
#       누적 15.4cm 로 예산 소진. 그런데 ex 는 -120 → +79 → -46 → **-18px** 로
#       수렴하고 있었다(허용 ±8px). **10px 모자라서** 실패했다.
#   마지막 ROTATE(-4.4°) 에서 리셋했다면 누적은 7.4cm 였고 예산이 절반 남았다.
# ⚠ 리셋만 두면 "회전 → 리셋 → 15cm → 회전 → 리셋 → 15cm" 로 무한히 흐를 수 있다.
#   그래서 **리셋되지 않는 절대 상한**을 따로 둔다. 회전은 ROT_TRY_MAX(4)회라 리셋만
#   있으면 최대 4×15=60cm 까지 흐르는데 캐빈 폭이 152cm 다. 30cm 로 묶는다.
BASE_TRAVEL_HARD_MAX = 0.30   # m — 회전 리셋을 포함한 **절대** 누적 상한
# 🔴 2026-11-12 — **수렴 중이면 기본 예산을 조금 더 준다** (사용자 지시: "끊긴 정렬이
#   실패가 아니면 조금 더 수렴하게 하면 되는 거잖아").
#   근거는 바로 위 325호 실측이다 — ex 가 -120 → +79 → -46 → **-18px** 로 줄고 있었고
#   허용은 ±8px 였다. 1틱 이동량은 ex 18px·d 0.30m 에서 ~9mm 이므로 **2~4cm** 만 더
#   있으면 닿았다. 그런데 거리 예산은 "오차가 줄고 있는지"를 모른다 — 그래서 끊겼다.
#   ⚠ 두 가지를 깨지 않는다:
#     ① 연장 상한 < 절대 상한(30cm). 캐빈 폭 152cm 에서 밖으로 밀려나지 않는 보장이
#        이 부등식 하나에서 나온다. 절대 상한 검사가 **먼저** 돈다(_maybe_base_nudge).
#     ② 연장분도 base_travel_total 을 그대로 먹는다 — 총 이동량은 안 늘고, 시도2 의
#        몫에서 빌려 쓰는 것이다. 수렴 중이던 시도1 을 살리는 쪽이 이득이라는 판단.
#   "수렴 중"의 정의는 아래 _maybe_base_nudge 의 _conv 식에 있다 (최초 대비 절반 이하
#   + 지금도 최소치 근처). 처음부터 오차가 작았는데 15cm 를 썼다면 연장 안 한다 —
#   그건 수렴이 아니라 다른 고장이다.
BASE_TRAVEL_CONV_MAX = 0.22   # m — 수렴 중일 때만 허용하는 연장 예산
# ── 평행이 먼저다 ────────────────────────────────────────────────────────────
# 🔴 2026-11-05 사용자 관찰: "각도가 너무 틀어지면 왔다갔다 했다 — 평행하지 못해서
#   그런 것 같다." 그날 ⑤ 층선택 로그가 그대로 뒷받침한다:
#     15:32:32~48  [ALIGN] 이동 +4cm ×4  → 누적 16cm (횡정렬 예산 **전부**)
#     15:32:51     누적 16cm 초과 — X정렬 자동 OFF
#     15:32:56     [ROTATE] 벽 수직 정렬 1/4: +12.4°   ← 24초 늦게, 예산이 끝난 뒤
#   벽이 12.4° 기울어 있는 것을 **알면서** 횡정렬이 예산을 먼저 다 썼다.
#   왜 그게 낭비인가: 기울어진 채로 보는 ex 는 **회전 오차가 섞인 값**이라 평행이동
#   으로는 0 으로 만들 수 없다. 실제로 회전 뒤 ex 가 -61 → +37px 로 중앙을 **지나쳤다**
#   (= 그 전 횡이동이 과보정이었다는 증거). 그때는 되돌릴 예산이 0 이었다.
#   늦게 돈 이유는 회전 게이트의 `not self._nudging` 이다 — 횡정렬이 돌고 있으면 회전이
#   비집고 들어갈 틈이 없고, 틈은 예산이 소진된 뒤에야 생겼다. 순서가 거꾸로였다.
# ⇒ 기울기가 크면 횡정렬을 **보류**하고 회전을 먼저 보낸다(_maybe_base_nudge 참고).
# ⚠ 이 값은 회전 게이트와 **같은 상수**를 써야 한다. 두 숫자가 벌어지면 "회전도 안 하고
#   횡정렬도 안 하는" 구간이 생긴다 — 교착이다.
ALIGN_TILT_FIRST_DEG     = 4.0    # ° — 이보다 기울면 수직 정렬을 먼저
ALIGN_TILT_DEFER_MAX_SEC = 12.0   # s — 그 보류의 상한. 넘으면 기울어진 채로라도 진행
#   (상한이 필요한 이유: 회전이 다른 조건으로 막힐 수 있다. 상한이 없으면 회전도 못 하고
#    횡정렬도 안 하는 교착이 되고, 증상은 "로봇이 캐빈 안에서 15분 서 있는다" 다.)
# 🔴 2026-11-12 — 회전 예산 둘. 운용과 근거는 `_rot_budget_ok` 독스트링에 적었다.
#   ROT_PROGRESS_RATIO 0.85 를 고른 이유 — 2026-10-12 실측 시퀀스를 그대로 재생해서
#   골랐다(elevator_20261012_125225_pid95205.log, 12:56:07~12:57:26):
#       +12.0 → +6.8 → +6.7 → +4.1 → +4.4 → +3.6
#     0.80 이면 마지막 3.6 이 4.4×0.80=3.52 를 못 넘어 "정체"로 세어 4/4 소진.
#     0.85 면 3.6 < 4.4×0.85=3.74 → 수렴으로 보고 예산을 남긴다(실제 3/4 소비).
#     그러면서도 6.8→6.7(0.99배)·4.1→4.4(악화)는 **정체로 제대로 센다.**
#   즉 "거의 그대로"와 "줄었다"를 가르는 자리다. 더 높이면(0.95) 정체를 수렴으로
#   오인해 ROT_ABS_MAX 까지 흐르고, 더 낮추면 실제 수렴을 끊는다.
ROT_TRY_MAX        = 4     # 회 — "줄지 않은" 회전만 세는 예산 (/select 로 리셋)
ROT_ABS_MAX        = 8     # 회 — 씬 전환까지의 **절대** 회전 횟수 (/select 로 안 리셋)
ROT_PROGRESS_RATIO = 0.85  # 직전 기울기의 이 배수 미만이면 "줄었다" → 예산 보존
# 🔴 2026-10-06 — 옛 주석("0.02는 정지 마찰을 못 이겨 바퀴가 헛돈다")은 **n=31 실측에서
# 재현되지 않았다.** 세 세션 독립분석(로그 전수) 결과:
#   🔴 **2026-10-12 갱신 — 아래 0.83/0.52 는 폐기한다. 그리고 그 줄의 "odom" 은 오기였다.**
#      그 값은 **화면 ex 역산**이었지 odom 실측이 아니다. 2026-10-07 에 `_do_nudge` 에 odom 기록을
#      넣은 뒤 **직접 측정**이 쌓였고(현재 **n=46**), 역산값을 뒤집었다:
#        │ 명령 ≥1.5cm   n=21 → 전달률 **0.59** · 손실δ **12.0mm** · 안 움직인 건 **0**
#        │ 명령  <1.5cm  n=25 → 전달률 **0.00** ·                      안 움직인 건 **21**
#        │ 명령 ≥3.0cm   n=13 → 전달률 **0.68** · 손실δ **12.0mm**
#        └ **실제로 움직인 최소 명령 1.2cm / 안 움직인 명령 최대 1.4cm**
#      → **46건 중 21건(46%)이 바퀴를 전혀 안 움직였다.** 손실δ 는 3mm 가 아니라 **12mm** 다.
#      🔴 **δ≈3mm 로 세운 아래 논증들은 형태만 맞고 크기가 틀렸다**(고정손실인 건 맞다).
#      간접 추정이 직접 측정에 졌다 — 전달률을 인용할 땐 **무엇으로 쟀는지(odom/ex)** 를 밝혀라.
#   [폐기] 전달률(ex 역산) = 0.83(명령≥1.5cm, n=22) / 0.52(명령<1.5cm, n=9) — 전체 0.81.
#   큰 걸음은 83~100% 그대로 나간다("헛돈다"는 틀렸다) — 손실은 **수렴 끝단의 작은 걸음에만**
#   몰린다(고정손실 ≈3mm/펄스, 걸음이 작을수록 그 비중이 커 보일 뿐).
#   ✅ **고정손실 모델의 진짜 근거는 δ 가 두 그룹에서 같다는 것이다** — 걸음별 손실량 δ 중앙값이
#   큰 걸음 3.3mm / 작은 걸음 2.9mm 로 거의 같은데 전달률은 0.83 vs 0.52 로 갈린다. 비례손실
#   이었다면 **정반대**(전달률이 같고 δ 가 갈림)여야 한다. 그래서 고정손실이다.
#   보조로, `_base_move` 주석의 독립 실측 "5mm 명령 → 2mm 실주행"(전달률 0.40)과도 어긋나지
#   않는다(δ=2.9~3.3mm → 5mm 명령에서 1.7~2.1mm). ⚠ 단 **"정확히 일치"는 과한 말이다**(한 번
#   그렇게 적었다): 걸음별 δ 추정의 사분위가 0.1~6.2mm 로 넓고 주석의 5/2mm 자체도 반올림값이라,
#   이건 **정합(consistent with)이지 확증이 아니다.** δ·전달률 모두 ex 역산값이고 odom 직접
#   대조가 아니다 — 다음 주행의 odom 숫자가 δ 를 직접 주면 이 문단을 다시 검산해야 한다.
#   그래도 방향은 분명하다: **"정지마찰" 관찰 자체는 참이었고, 틀린 건 그걸 2cm 걸음까지 확대
#   적용한 것**이다. 🔴 `_base_move` 의 그 주석은 **유효하다 — 같이 폐기하지 마라**(그 함수는
#   작은 걸음을 다루는 odom 폐루프라 거기선 맞는 얘기다).
#   ⚠ 두 분석이 처음엔 갈렸다 — 다른 세션은 전달률 **1.04**(누적 25걸음)로 "손실 없음"을 봤다.
#   모순이 아니다: 그 표본은 5개 구간이 다 **평균 걸음 1.9~2.0cm, 상한 근처의 큰 걸음만** 들어
#   있었다(작은 걸음 표본 0건). 크기별로 가르면 둘은 같은 얘기다 — 큰 걸음은 그대로 나가고,
#   손실은 수렴 끝단에 몰린다. 전달률을 인용할 땐 **걸음 크기 분포를 같이 밝혀라**; 안 밝히면
#   다음 사람이 또 "1.04 vs 0.52" 를 모순으로 읽는다(2026-10-06 실제로 그랬다).
# **0.04 로 올리는 진짜 근거는 정지마찰이 아니라 펄스당 고정 오버헤드다.** `_do_nudge` 한 걸음의
# 실제 모터 구동 시간은 move_m/BASE_SPEED(0.02m 이면 0.5초)뿐인데, 그 뒤 "이동 후 프레임" 인식
# 대기가 평균 2.18초 붙는다(주기 2.68초의 81%) — 즉 **시간을 잡아먹는 건 바퀴가 아니라 그 뒤의
# 대기**다. 상한이 작을수록 같은 거리를 더 많은 걸음으로 나눠 걷고, 걸음마다 이 고정 대기를 다시
# 문다 — 그래서 상한을 올리면 걸음 수가 줄어 총 시간이 준다(정지마찰 여부와 무관하게 성립).
# 🔴 **`BASE_SPEED`를 올리는 건 반대 방향이다** — 같은 move_m 에서 펄스가 더 짧아져 고정손실
# (~3mm/펄스)이 차지하는 비율이 커진다. 작은 걸음의 전달률 0.52 가 그 메커니즘을 그대로 보여준다.
# `BASE_STEP_MAX`는 **이 파일에서 딱 한 곳**(`_do_nudge` 의 클램프, 작성 시점 4654행)만 쓴다.
# 누르기 근접재정렬은 이 상수를 안 타고 **독립 리터럴 0.02 / 0.025** 를 각자 쓴다(작성 시점
# 6784·6927행). 줄번호는 편집마다 밀리니 믿지 말고 `grep -n BASE_STEP_MAX` / `grep -n "min(0.025,"`
# 로 찾아라 — 이 주석 자신이 19줄을 밀어내서 한 번 틀렸다. 요점은 같은 개념(1회 이동 상한)이
# **세 자리에 서로 다른 값으로** 박혀 있다는 것, 그래서 이 상수를 올려도 **팔이 뻗은 채 패널 코앞인
# 누르기 경로의 걸음 크기는 전혀 안 바뀐다**는 것이다(그 두 리터럴은 이번에 손대지 않았다).
# `⚠ 보정은 나가는데 오차가 안 줄어든다` 경고도 재확인했다: 10/6 11:08:44 발동 시점은 ex 가
# −64→−27→−14 로 이미 78% 줄어든 **조기 경보**였다 — ex 는 2.7초 뒤(11:08:47.055, −3) 허용폭에
# 들었다. 단 **CENTERED(두 축)는 15.4초 뒤**(11:08:59.683, ey −8)이고, 남은 13초를 잡은 건
# 베이스 걸음이 아니다 — ey 가 줄어드는 데 걸린 시간이고, 그 구간은 전진 접근 구간이었다
# (ext 0.00→0.34 / dist 0.60→0.28). **lift 는 0.93 에서 한 번도 안 움직였다**(층별 표 고정
# 설계가 그대로 동작했다는 문증이기도 하다).
# 🔴 **ey 가 왜 줄었는지는 이 로그로 못 가른다 — 추측을 적지 마라.** "가까워지니 같은 물리
# 오차가 픽셀로 작게 보인 것"은 **틀렸다**(한 번 그렇게 적었다): 이 파일의 환산은 `1cm = 4.2/d px`
# (_aim_offsets 주석)이라 d 가 줄면 px/cm 가 7.00→15.00 으로 **커진다.** 2.86cm 가 고정이었다면
# d=0.28 에서 −43px 로 보여야 하는데 실제는 −8px 이었다 → **물리 오차 자체가 2.86→0.53cm 로
# 줄었다.** 조준점 이동도 설명이 못 된다: `_aim_offsets` 의 oy 는 d 0.60→0.28 에서 −27→−10
# (트림 0)으로 **커지므로** box_y 가 그대로면 ey 는 더 음수가 됐어야 한다. 역산하면 `box_y − CY`
# 가 −47→−18px, 즉 **버튼의 화면상 실제 위치가 29px 내려왔다.** lift 고정 + 팔은 수평 신장
# (카메라 높이 불변)인데 광축 대비 버튼이 내려온 것 — 손목 피치 / 신장 궤적의 비수평 성분 /
# 박스·깊이 추정 변화 중 무엇인지 **미확정**이다. 가르려면 그 구간의 `joint_wrist_pitch` 와
# 박스 원좌표가 필요하다. (확실한 것만: ex 는 2.7초에 끝났고 남은 13초는 **좌우 걸음이 아니다.**)
# 그래서 이 상수를 올려 얻는 몫은 상한적이다(전체 335.7초 중 ~5초, 1.5~1.8%).
# 반대로 진짜 수렴 실패
# 사례(11:18, 필요 보정 ~31cm인데 예산 15cm)는 **정지마찰이 아니라 주차 위치 오차**였다 — 상한을
# 올리면 그런 경우 예산이 더 빨리 바닥나 실패가 더 빨리 드러난다(나쁘지 않다).
BASE_SPEED       = 0.04   # m/s — press 정렬 미세이동용 (그대로 유지)
MANUAL_SPEED     = 0.10   # m/s — 조종 패드·자동 안무 전용 (2026-07-15 사용자 요청 증속)
BOARD_SPEED      = 0.20   # m/s — 긴 직진(≥30cm, 탑승·하차 안무) 전용 증속.
                          # 0.10이면 187.5cm에 ~19s가 걸려 닫히는 문에 걸림
                          # (2026-07-21 사용자 요청). 최대 0.3의 2/3 — 비상정지
                          # 제동거리 여유 유지. 이동 중 26cm 감시는 그대로 연속 작동.
MANUAL_ROT_SPEED = 0.30   # rad/s — 수동/자동 회전 속도
# 라이다는 로봇 "중심" 기준이고 몸통 끝은 중심에서 ~17cm.
# 라이다는 2D 단면이라 책상 상판처럼 위에서 튀어나온 건 못 봄 — 여유를 너무 줄이지 말 것.
CLEAR_DIST       = 0.30   # m — 이동 방향 최소 여유 (이보다 가까우면 이동 거부)
CLEAR_MARGIN     = 0.15   # m — 이동량 비례 가드: 여유 ≥ 이동량 + 이 값이면 허용.
                          #     엘리베이터 차내처럼 좁은 곳(뒤 벽 26cm)에서 2cm 미세
                          #     정렬까지 30cm 기준으로 막혀 정렬 불가하던 문제 해결
                          #     (2026-07-13, 사용자 승인 — 라이다 기반 안전은 유지)
# 로봇 자기 부속물(허브에 꽂힌 케이블 등)이 몸통 밖 ~24cm까지 잡히는 것 실측
# → 0.25 미만은 자기 몸/부속물로 간주해 무시. 차단 유효 띠 = 0.25~0.30m.
# [트레이드오프] 25cm 안으로 갑자기 들어온 진짜 장애물도 무시됨 — 개발용 절충.
#   최종판에선 "정렬 시작 시 스캔 스냅샷 대비 가까워진 것만 차단" 방식으로 교체 예정.
SELF_HIT_MIN     = 0.25   # m — 이보다 가까운 레이는 로봇 자기 몸/부속물로 간주(무시)
GUARD_HALF_ANG   = 0.5236 # rad(30°) — 이동 방향 ± 이 각도 섹터를 검사
# /scan 이 이보다 오래됐으면 _clearance 는 **모름(None)** 을 돌려준다.
#   🔴 왜 필요한가 (2026-11-30): _on_scan 은 받은 메시지만 덮어쓰고 **받은 시각을
#   적지 않았다.** 그래서 라이다가 멈추면 마지막 스캔이 영원히 남고, 몇 분 전
#   "앞이 뚫렸다"로 이동을 허가한다. 특히 ④ 캐빈 안 전진 준비 구간은
#   guard_off=True 라 26cm 비상정지가 없고 이 앞여유 검사가 **유일한 가드**다 —
#   늙은 스캔은 가드가 아니라 가드처럼 보이는 것일 뿐이다.
#   (같은 범주의 사고: monotonic vs epoch 를 섞어 비교해 항상 참이던 죽은 가드.)
#   1.0초 근거: 런치의 rplidar 는 115200 보드 기본 모드(≈5.5Hz · 주기 0.18초)다.
#   연속 3~4개를 놓쳐도 0.7초 안이라 정상 운전에서는 걸리지 않는다. 그래도 걸리면
#   조용히 넘기지 않고 로그를 남긴다 — 실측으로 이 값을 다시 고를 수 있게.
SCAN_STALE_MAX_S = 1.0
NARROW_HALF_ANG  = 0.175  # rad(10°) — 계측 전용 좁은섹터. 판정에는 쓰지 않는다.
                          # ±30°는 0.95m에서 좌우 55cm씩 퍼져 옆 벽을 잡지만 ±10°는
                          # ±17cm라 거의 1D 거리다. 문 열림 감지도 같은 각을 쓴다.
# [실측 확정 2026-07-08] 그리퍼가 로봇 오른쪽을 향함 → 화면 오른쪽(+ex) = 로봇 뒤쪽 → 후진(-1)
# (동쪽을 보고 서면 화면의 오른쪽 = 남쪽 = 몸의 뒤와 같은 기하)
BASE_X_SIGN      = -1

# 그리퍼: 열고 인식(시야 확보) → 닫고 누르기(손끝 모아 포인터로)
GRIPPER_JOINT   = "gripper_aperture"  # 벌림 폭(m) 단위의 가상 관절 (stretch_driver 지원)
# 이 로봇 실측: range_t 0~8700 (robotis 약 -51~+100) → 최대 벌림 ≈ 0.128m
# (gripper_conversion 주석: "aperture is 12.5cm wide when open")
GRIPPER_OPEN_M  = 0.125  # m — 완전 활짝 (인식 모드, 손가락이 시야 밖으로)
GRIPPER_CLOSE_M = 0.00   # m — 누르기 모드 (손끝 모음)

# 카메라 회전은 코드에 고정하지 않고 웹 UI "↻ 회전" 버튼으로 런타임 조절한다.
# (토픽/장착 상태에 따라 방향이 달라지는 문제를 클릭으로 해결)
# state["rot_grip"] / state["rot_body"] = 시계방향 90° 단위 회전 횟수 (0~3)
# 인식 라벨별 색 구분 (같은 글자 = 같은 색, 목표는 항상 빨강)
_LABEL_PALETTE = [
    (0, 210, 80),    # 초록
    (255, 160, 0),   # 주황
    (0, 180, 255),   # 하늘
    (200, 80, 255),  # 보라
    (80, 220, 220),  # 청록
    (255, 220, 0),   # 노랑
    (255, 105, 180), # 분홍
]
def _label_color(text: str):
    if not text:
        return _LABEL_PALETTE[0]
    return _LABEL_PALETTE[sum(map(ord, text)) % len(_LABEL_PALETTE)]


def _txt(img, text, org, scale, color, thick=2):
    """검은 외곽선 + 밝은 본문 — 어떤 배경에서도 읽히는 오버레이 텍스트."""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick)


def _rotate_steps(img, steps: int):
    """이미지를 시계방향 90° × steps 만큼 회전."""
    steps = steps % 4
    if steps == 1:
        return cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    if steps == 2:
        return cv2.rotate(img, cv2.ROTATE_180)
    if steps == 3:
        return cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    return img

# ── 공유 상태 ─────────────────────────────────────────────────────────
state = {
    "phase":        "SELECT",
    "ocr_gated":    False,  # 추론을 지금 건너뛰고 있나 + 그 사유. 화면(배지)과 로그가
    "ocr_gate_why": "",     # 같은 사실을 보게 하려고 state 에 둔다 — 조용한 비활성 금지.
    "target_text":  None,
    "detections":   [],
    "centered":     False,
    "lift":         None,
    "yaw":          None,
    "jpeg_frame":       None,  # gripper 주석 프레임 (버튼 박스/거리)
    "jpeg_frame_body":  None,  # body 원본 프레임 (모니터링)
    "jpeg_frame_depth": None,  # gripper depth 컬러맵 (디버깅)
    "jpeg_frame_ocr":   None,  # OCR에 실제로 들어가는 이미지 (줌/샤프닝 보정 후)
    "target_dist":  None,   # 목표 버튼까지 거리 (m, D405 depth)
    "rot_grip":     0,      # gripper 회전 (CW 90° 단위, 웹 버튼으로 조절)
    "rot_body":     1,      # body 회전 — D435i가 몸체에 90° 돌아가 장착돼 있어
                            # 기본 1(CW 90°)로 시작해야 사무실 전경이 바로 보임
    "place":        "hall", # 장소 모드: hall(홀, ▲▼만) / cab(차내, 숫자만) — 팔레트·prior 분기
    "scene":        None,   # 여정 단계 (0~5, SCENES 인덱스) — 조종 패드 티칭 구간 표시
    "scene_acc":    {"fwd_cm": 0.0, "rot_deg": 0.0},  # 현재 단계 누적 이동량 (티칭 기록)
    "floor":        None,   # 대시보드가 알려주는 현재 층("1"~"5"). 승강장 버튼 높이와
                            # 버튼 가용성(그 층에 있는 버튼)에 쓴다. 없으면 None → 0.94.
    "floor_confirmed": False,  # 위 층이 **사람이 고른 값**인가. 대시보드의
                            # _current_floor 는 부팅 초기값이 "5" 하드코딩이므로,
                            # 층 숫자만 받으면 "우연히 맞은 5"와 "확정된 5"를 못 가른다.
                            # False 면 층별 높이표도 버튼 제한도 쓰지 않는다
                            # — _lift_hall_for 의 원칙(모르면 추측하지 않는다)대로.
    "scene_result": None,   # 마지막 자동 안무의 실행 상태·결과 (_scene_run_begin/_end 참고)
                            # — /scene 응답의 ok는 "명령 접수"라서 정렬 성공을 못 알린다.
                            #   대시보드가 /status로 이걸 읽어 성공/실패를 판단한다.
    "scene_ts":     0.0,    # 현재 단계 시작 시각 — press 완료가 이 이후여야 다음 단계 해제
    "press_ok_ts":  0.0,    # 마지막 press ✅ 완료 시각
    "press_fail_ts": 0.0,   # 마지막 press ❌ 실패 시각(접촉 판정 허공·판정 불가).
                            # 있어야 대시보드가 타임아웃(30s)까지 기다리지 않고 즉시 끊는다.
    "door_base":    None,   # ③ 문대기 진입 시점 전방 여유 (닫힌 문 기준선)
    "door_open":    False,  # ③에서 여유 점프(+0.5m, 2연속) 감지 → ④ 엘리베이터 안 해제
    "door_streak":  0,      # 문 열림 판정 연속 관측 수 (노이즈 방지)
    "arm_ext":      None,   # 현재 팔 뻗기 위치 (wrist_extension, m)
    "wall_tilt":    None,   # 벽 기울기 각도(°) — +면 오른쪽이 멂 (평행 정렬용)
    "wall_flat":    None,   # 앞면이 평면인가 (False면 기울기 측정 거부)
    "base_align":   False,  # 베이스 전후 X정렬 ON/OFF (기본 OFF — 명시적으로 켜야 움직임)
    "guard_off":    False,  # 라이다 가드 해제 (개발용 — 재시작 시 항상 가드 ON 복귀)
    "jpeg_fail":    None,   # 타겟 인식 실패 순간의 OCR 입력 스냅샷 (디버그: /fail.jpg)
    "base_travel":  0.0,    # 누적 이동량 (m) — 회전하면 0 으로 리셋(위 상수 주석)
    "base_travel_total": 0.0,  # 리셋되지 않는 절대 누적 (BASE_TRAVEL_HARD_MAX 용)
    "press_ready":  False,  # 정조준+근접 래치 (진입 0.25/유지 0.28 히스테리시스)
    "align_note":   None,   # X정렬 상태 메시지
    # 🔴 2026-10-12 — "무엇이 막고 있나"를 대시보드가 읽을 수 있게 올린다.
    #   종전에는 `[ALIGN] ⚠ … 막힌 것 → ex: 베이스 예산 소진(15cm/15cm)` 이 **로그에만**
    #   남았다. 그래서 대시보드는 /press 거부 문자열("CENTERED 상태가 아님")만 보고
    #   **"베이스는 움직이지 말고 조준트림·lift 로 맞춰라"** 를 띄웠는데, 진짜 막은 것은
    #   **베이스 예산 소진(= 주차를 옮겨야 함)** 이었다 — 지시가 정반대였다.
    #   (2026-10-07 17:37 122호: 그 지시를 받은 사람이 6.6초 뒤 다시 눌렀고 여정이 끝났다.)
    "align_block":  None,   # 정조준을 막고 있는 사유 목록(list[str]) — 없으면 None
    # 🔴 런스톱(물리 버튼) — 누르면 **모터 전원이 끊겨 팔이 중력으로 떨어진다.**
    #   2026-10-12 12:56:28 실측: 런스톱 ON → lift 0.873 → 0.59 (**28cm 자유낙하**).
    #   12:57:05 해제했지만 **자동으로 안 올라온다** — 드라이버는 마지막 목표를 기억하지
    #   않는다. 누군가 새 목표를 보내야 올라온다(실제로 17초 뒤 사람이 보냈다).
    #   그래서 (a) 떨어지기 **직전** 자세를 기억해 두고 (b) 해제되면 복구할 수 있게 한다.
    "runstopped":      False,  # /is_runstopped 최신값
    "runstop_ts":      0.0,    # 마지막 전이 시각
    "runstop_drop":    None,   # {"lift":..., "arm_ext":..., "at":...} 떨어지기 직전 자세
    "runstop_fell_mm": None,   # 실제로 몇 mm 떨어졌나(해제 시 계산) — None = 아직 모름
    "align_block_ts": 0.0,  # 그 사유를 마지막으로 갱신한 시각(낡은 값 구분용)
    "pressing":     False,  # 누르기 시퀀스 진행 중
    "press_status": None,   # 누르기 진행 메시지
    "lit_note":     None,   # 직전 회차의 점등 측정 한 줄 (표시·기록 겸 판정 근거)
    "lit_verdict_ts": 0.0,  # 점등 대조가 끝난 시각 — 대시보드가 이걸 기다린다.
                            #   D 프레임이 복귀+2초에 **스레드로** 찍히므로
                            #   press_ok_ts 보다 늦게 온다. 그 간격을 메우는 신호다.
    "press_roi_fresh": None,  # 이번 회차의 점등 ROI 가 **방금 관측한 det** 에서 왔나.
                            #   False = 타겟 잠금(최대 20초 전 관측) 박스로 대체했다.
                            #   그 회차의 0% 는 "불이 안 켜졌다"가 아니라 "버튼 아닌
                            #   곳을 재고 있었다"일 수 있다. 이 건물 버튼은 켜진 것을
                            #   다시 누르면 취소되므로(사용자 확정), 대시보드는 이 값이
                            #   True 일 때만 재시도한다. None = 아직 누르기 전.
    "authority":    False,   # 이동 제어권 — 대시보드(8080)가 부여/회수하는 주도권.
                            # False면 모든 이동(서보·스캔·패드·안무·press) 거부,
                            # 카메라·OCR·UI 관찰은 유지. fail-closed: 기본 False,
                            # /authority로 명시적으로 줄 때만 True(main()의
                            # --standalone 플래그로 켠 단독 모드는 예외).
    "lease_deadline": 0.0,  # 리스 만료 시각(monotonic) — 대시보드 하트비트(2s)가 갱신,
                            # 워치독이 이 시각을 넘기면(LEASE_TTL=6s 무갱신) 자체 회수
    "lease_expired":  False,  # 마지막 회수가 워치독(리스 만료)이었는지 — /status로 노출,
                              # 대시보드가 "제어권 재부여 필요" 표시에 사용
}
# RLock(재진입 허용): _dlog가 내부에서 이 락을 잡으므로, 락 보유 중 _dlog 호출이
# 일반 Lock이면 자기 자신과 교착 → 앱 전체 동결 (2026-07-15 ③ 문대기 동결 사건)
state_lock = threading.RLock()

def _authority_ok() -> bool:
    """이동 제어권 확인 — 모든 이동 진입점의 공통 관문."""
    with state_lock:
        return bool(state.get("authority", False))

# 판단/행동 로그 버퍼 (웹 패널 표시 + 복사용). HTTP 접근 로그는 침묵시킴.
_DECISIONS = collections.deque(maxlen=400)
logging.getLogger("werkzeug").setLevel(logging.ERROR)

# ── HTML ─────────────────────────────────────────────────────────────
HTML = """
<!DOCTYPE html>
<html lang="ko">
<head>
  <meta charset="UTF-8">
  <title>Elevator Button Tracker</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { background: #111; color: #eee; font-family: sans-serif;
           height: 100vh; overflow: hidden;   /* 앱 레이아웃 — 페이지 스크롤 없음 */
           display: flex; flex-direction: column; align-items: stretch;
           padding: 0; gap: 0; }
    h2   { font-size: 1.2rem; color: #aef; }
    #banner { font-size: 0.95rem; padding: 7px 14px; border-radius: 6px;
              background: #222; color: #fff; min-width: 0; text-align: center; }
    #banner.tracking { background: #1a2a7a; }
    #banner.centered { background: #1a5a1a; }
    #cam-row { display: flex; gap: 10px; align-items: center; font-size: 0.9rem; color: #aaa; }
    #cam-row select { background: #333; color: #eee; border: 1px solid #555;
                      padding: 5px 10px; border-radius: 6px; font-size: 0.9rem; cursor: pointer; }
    #stream { width: 640px; height: 480px; display: block; background: #000; }
    #buttons { display: flex; flex-wrap: wrap; gap: 10px; justify-content: center;
               max-width: 660px; }
    .btn { padding: 10px 20px; border: none; border-radius: 8px; font-size: 1.1rem;
           cursor: pointer; background: #2a5; color: #fff; transition: transform .1s; }
    .btn:hover { transform: scale(1.08); background: #3b6; }
    .btn.target { background: #d33; outline: 3px solid #f88; }
    #reset { background: #555; padding: 8px 18px; border: none; border-radius: 6px;
             color: #eee; cursor: pointer; font-size: 0.9rem; }
    #reset:hover { background: #777; }
    #pose-btn { background: #336; padding: 8px 18px; border: none; border-radius: 6px;
                color: #ccf; cursor: pointer; font-size: 0.9rem; }
    #pose-btn:hover { background: #558; }
    #pitch-row { display:flex; gap:8px; align-items:center; font-size:0.9rem; color:#aaa; }
    #pitch-row input[type=range] { width:220px; accent-color:#88f; }
    #pitch-row input[type=number] { width:70px; background:#333; color:#eee;
                                    border:1px solid #555; border-radius:4px;
                                    padding:4px 6px; font-size:0.9rem; }
    #pitch-apply { background:#446; color:#ccf; border:none; border-radius:4px;
                   padding:5px 12px; cursor:pointer; font-size:0.9rem; }
    #pitch-apply:hover { background:#668; }
    #info { font-size: 0.8rem; color: #666; }
    /* 슬라이드 토글: 상태가 한눈에 보이는 진짜 스위치 */
    .tgl { display:flex; align-items:center; gap:8px; cursor:pointer; user-select:none; }
    .tgl-name  { color:#bbb; font-size:0.82rem; white-space:nowrap; }
    .tgl-state { font-size:0.8rem; color:#777; min-width:32px; font-weight:700; }
    .tgl-track { width:46px; height:24px; border-radius:12px; background:#3a3a44;
                 position:relative; transition:background .15s; flex-shrink:0; }
    .tgl-knob  { width:18px; height:18px; border-radius:50%; background:#ddd;
                 position:absolute; top:3px; left:3px; transition:left .15s; }
    .tgl.on .tgl-track { background:#2a8f2a; }
    .tgl.amber.on .tgl-track { background:#b8651a; }
    .tgl.on .tgl-knob { left:25px; }
    .tgl.warn .tgl-track { background:#b22; }
    /* 좁은 창: 2열 그리드 → 1열 + 페이지 스크롤 허용 (로그·컨트롤 접근 보장) */
    @media (max-width: 1100px) {
      body { overflow: auto !important; height: auto !important; }
      #main-grid { grid-template-columns: 1fr !important; }
      #dlog { min-height: 30vh !important; }
    }
    /* 로그 전체화면 오버레이 (⛶ 확대 버튼 토글) */
    #dlog.expanded {
      position: fixed; left: 2vw; top: 5vh; width: 96vw; height: 90vh;
      z-index: 999; font-size: 0.9rem; box-shadow: 0 0 40px #000;
      border-color: #46a;
    }
  </style>
</head>
<body>
  <!-- 헤더: 제목+배너+누르기 — 100vh 레이아웃이라 항상 보임 -->
  <div style="display:flex;gap:10px;align-items:center;padding:6px 10px;flex-shrink:0;
              background:#101018;border-bottom:1px solid #26263a;">
    <span style="font-size:1rem;font-weight:700;color:#aef;white-space:nowrap;">🛗 Elevator</span>
    <div id="banner" style="flex:1;margin:0;">Waiting for camera...</div>
    <button id="press-btn2" onclick="doPress()" disabled
            style="background:#a22;color:#fff;border:none;border-radius:8px;
                   padding:8px 22px;cursor:pointer;font-weight:800;white-space:nowrap;">
      🔴 누르기 <span style="font-size:0.75rem;opacity:0.7;">Space</span></button>
  </div>
  <!-- 본문 그리드: 좌 = 영상+로그 / 우 = 컨트롤 전체 표시 (양쪽 다 스크롤 없음) -->
  <div id="main-grid" style="display:grid;grid-template-columns:1fr 390px;flex:1;min-height:0;gap:10px;padding:8px;">
    <div style="display:flex;flex-direction:column;min-width:0;min-height:0;gap:4px;">
  <!-- 영상: gripper 크게(조준 확인) + 우측 썸네일 3개 세로 -->
  <div style="display:flex;gap:6px;min-height:0;flex-shrink:0;">
    <figure style="margin:0;text-align:center;flex:2.6;min-width:0;">
      <img id="stream" src="/video?cam=gripper" alt="gripper stream"
           style="width:100%;max-height:46vh;object-fit:contain;background:#000;">
      <figcaption style="color:#8ad;font-size:0.75rem;">
        🤏 gripper <span id="tilt-info" style="margin-left:6px;font-weight:700;"></span>
        <button onclick="rotateCam('gripper')"
                style="margin-left:6px;background:#334;color:#cdf;border:none;border-radius:5px;padding:1px 8px;cursor:pointer;font-size:0.72rem;">↻</button>
      </figcaption>
    </figure>
    <div style="flex:1;display:flex;flex-direction:column;gap:4px;min-width:0;">
      <img id="stream-depth" src="/video?cam=depth" alt="depth" title="depth"
           style="width:100%;background:#000;">
      <img id="stream-ocr" src="/video?cam=ocr" alt="ocr" title="OCR 입력"
           style="width:100%;background:#000;">
      <div style="position:relative;">
        <img id="stream-body" src="/video?cam=body" alt="body" title="body 전방"
             style="width:100%;background:#000;display:block;">
        <button onclick="rotateCam('body')" title="body 회전"
                style="position:absolute;bottom:3px;right:3px;background:#334a;color:#cdf;border:none;border-radius:4px;padding:1px 7px;cursor:pointer;font-size:0.7rem;">↻</button>
      </div>
    </div>
  </div>
  <!-- 판단 로그: 좌컬럼의 남는 높이를 전부 사용 (내용만 내부 스크롤) -->
  <div style="flex:1;min-height:50px;display:flex;flex-direction:column;">
    <div style="display:flex;justify-content:space-between;align-items:center;">
      <span style="color:#89a;font-size:0.78rem;font-weight:700;">🧠 판단 로그</span>
      <div style="display:flex;gap:10px;align-items:center;">
        <button id="log-zoom-btn" onclick="toggleLogZoom()" title="로그를 전체화면으로 확대/복귀"
                style="background:#234;color:#9fc;border:none;border-radius:5px;
                       padding:2px 10px;cursor:pointer;font-size:0.72rem;">⛶ 확대</button>
        <a href="/decisions" target="_blank" style="color:#68c;font-size:0.72rem;">전체 열기</a>
      </div>
    </div>
    <pre id="dlog" style="background:#0d1117;color:#9fb;border:1px solid #234;
         border-radius:8px;padding:6px 10px;flex:1;min-height:0;overflow-y:auto;
         font-size:0.74rem;line-height:1.45;margin:2px 0 0;white-space:pre-wrap;"></pre>
  </div>
  </div><!-- 좌컬럼 끝 -->
  <div style="display:flex;flex-direction:column;gap:7px;min-height:0;">  <!-- 우컬럼: 컨트롤 전체 표시 -->

  <!-- 고정 타겟 팔레트: 인식 여부와 무관하게 항상 선택 가능 -->
  <div id="buttons" style="display:flex;gap:10px;"></div>
  <!-- 배치 편집기: 엑셀형 격자 — 마우스 전용이라 접이식 (평소 숨김) -->
  <details style="border:1px solid #26263a;border-radius:8px;padding:3px 8px;">
    <summary style="cursor:pointer;color:#89a;font-size:0.78rem;">🗺 배치 편집기 (펼치기)</summary>
  <div style="display:flex;gap:12px;align-items:flex-start;background:#14141b;border-radius:10px;padding:8px 6px;">
    <span style="color:#567;font-size:0.8rem;padding-top:8px;white-space:nowrap;">🗺 배치</span>
    <div>
      <div id="layout-grid" style="display:flex;flex-direction:column;gap:4px;"></div>
      <div style="display:flex;gap:6px;margin-top:8px;align-items:center;">
        <button onclick="gridResize(1,0)"  style="background:#2a2a3a;color:#9ab;border:none;border-radius:5px;padding:4px 10px;cursor:pointer;font-size:0.78rem;">행+</button>
        <button onclick="gridResize(-1,0)" style="background:#2a2a3a;color:#9ab;border:none;border-radius:5px;padding:4px 10px;cursor:pointer;font-size:0.78rem;">행−</button>
        <button onclick="gridResize(0,1)"  style="background:#2a2a3a;color:#9ab;border:none;border-radius:5px;padding:4px 10px;cursor:pointer;font-size:0.78rem;">열+</button>
        <button onclick="gridResize(0,-1)" style="background:#2a2a3a;color:#9ab;border:none;border-radius:5px;padding:4px 10px;cursor:pointer;font-size:0.78rem;">열−</button>
        <button onclick="saveLayout()" style="background:#265;color:#cfd;border:none;border-radius:6px;padding:5px 16px;cursor:pointer;font-weight:700;">저장</button>
        <span style="color:#678;font-size:0.72rem;">실물 그대로 (위→아래) · 빈 칸은 비워두기</span>
      </div>
    </div>
  </div>
  </details>
  <script>
    // 팔레트 = 홀(▲▼) + 차내(실물 배치 격자, /layout 서버 저장 — UI에서 편집)
    // 배치가 곧 "버튼 맵" 사전지식: 앵커 한 글자만 읽혀도 나머지 버튼 위치 확정에 쓰임
    let TARGETS = [];             // [표시라벨, 토큰] — poll()이 상태 갱신에 사용
    // {토큰: 막는 이유} — **서버(/status)가 준 판정 그대로**. UI 는 규칙을 복제하지
    // 않는다(복제하면 서버와 화면이 갈린다). 층이 미확정이면 서버가 빈 dict 를 준다.
    let BLOCKED = {};
    let currentTarget = null;     // poll()에서 서버 상태로 갱신
    const KEY_HINT = {'1':'1','2':'2','3':'3','4':'4','5':'5','^':'6','s':'7'};
    function buildPalette(rows) {
      TARGETS = [['▲','^'],['▼','s']];
      rows.forEach(r => r.forEach(tok => { if (tok && tok.trim()) TARGETS.push([tok, tok]); }));
      const box = document.getElementById('buttons');
      box.innerHTML = '';
      let idx = 0;
      const mk = (label, tok) => {
        const b = document.createElement('button');
        b.className = 'btn'; b.id = 'tgt-' + (idx++);
        b.dataset.tok = tok;
        const key = KEY_HINT[tok];
        b.innerHTML = label + (key ?
          `<div style="font-size:0.6rem;color:#79a;font-weight:400;line-height:1;">${key}</div>` : '');
        b.style.minWidth = '52px';
        b.style.fontSize = label.length > 1 ? '0.85rem' : '1.2rem';
        b.onclick = () => { currentTarget === tok ? resetTarget() : selectButton(tok); };
        return b;
      };
      const hall = document.createElement('div');
      // 실물 호출부처럼 세로 배치: ▲ 위 / ▼ 아래
      hall.style.cssText = 'display:flex;flex-direction:column;gap:6px;align-items:flex-start;';
      TARGETS.slice(0, 2).forEach(([l, t]) => hall.appendChild(mk(l, t)));
      const sep = document.createElement('div');
      sep.style.cssText = 'width:1px;background:#334;align-self:stretch;margin:0 6px;';
      const cab = document.createElement('div');
      cab.style.cssText = 'display:flex;flex-direction:column;gap:6px;';
      rows.forEach(r => {
        const rd = document.createElement('div');
        rd.style.cssText = 'display:flex;gap:6px;';
        r.forEach(tok => {
          if (tok && tok.trim()) rd.appendChild(mk(tok, tok));
          else {   // 빈 칸: 자리를 유지해서 팔레트가 실물 모양 그대로 보이게
            const sp = document.createElement('div');
            sp.style.cssText = 'min-width:52px;';
            rd.appendChild(sp);
          }
        });
        cab.appendChild(rd);
      });
      box.appendChild(hall); box.appendChild(sep); box.appendChild(cab);
    }
    // ── 배치 편집기 (엑셀형 격자) ──
    let gridRows = 3, gridCols = 3, gridVals = [];
    function renderGrid() {
      const g = document.getElementById('layout-grid');
      g.innerHTML = '';
      for (let r = 0; r < gridRows; r++) {
        const rd = document.createElement('div');
        rd.style.cssText = 'display:flex;gap:4px;';
        for (let c = 0; c < gridCols; c++) {
          const inp = document.createElement('input');
          inp.id = `lg-${r}-${c}`;
          inp.value = (gridVals[r] && gridVals[r][c]) || '';
          inp.placeholder = '·';
          inp.maxLength = 4;
          inp.style.cssText = 'width:58px;height:36px;text-align:center;' +
            'background:#181820;color:#cde;border:1px solid #345;border-radius:7px;font-size:0.9rem;';
          rd.appendChild(inp);
        }
        g.appendChild(rd);
      }
    }
    function syncGridVals() {
      for (let r = 0; r < gridRows; r++) {
        gridVals[r] = gridVals[r] || [];
        for (let c = 0; c < gridCols; c++) {
          const el = document.getElementById(`lg-${r}-${c}`);
          if (el) gridVals[r][c] = el.value.trim();
        }
      }
    }
    function gridResize(dr, dc) {
      syncGridVals();
      gridRows = Math.max(1, Math.min(6, gridRows + dr));
      gridCols = Math.max(1, Math.min(6, gridCols + dc));
      renderGrid();
    }
    function saveLayout() {
      syncGridVals();
      const rows = [];
      for (let r = 0; r < gridRows; r++) {
        const row = [];
        for (let c = 0; c < gridCols; c++) row.push((gridVals[r] && gridVals[r][c]) || '');
        rows.push(row);
      }
      fetch('/layout', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({rows})})
        .then(r => r.json())
        .then(d => { if (d.ok) buildPalette(d.rows); else flashMotionErr(d.error); })
        .catch(() => flashMotionErr('앱 응답 없음'));
    }
    function loadLayout() {
      fetch('/layout').then(r => r.json()).then(d => {
        const rows = d.rows;
        gridRows = Math.max(3, rows.length);
        gridCols = Math.max(3, ...rows.map(r => r.length));
        gridVals = rows.map(r => r.slice());
        renderGrid();
        buildPalette(rows);
      });
    }
    loadLayout();
  </script>
  <!-- 동작 행: 컴팩트 — 글자 줄바꿈 금지, 버튼 단위로만 감김 -->
  <div style="display:flex;gap:6px;align-items:center;flex-wrap:wrap;">
    <button id="press-btn" onclick="doPress()" disabled
            style="background:#a22;color:#fff;border:none;border-radius:8px;white-space:nowrap;
                   padding:8px 16px;cursor:pointer;font-size:0.95rem;font-weight:800;">
      🔴 누르기 <span style="font-size:0.72rem;opacity:0.7;">Space</span></button>
    <button onclick="setGripper(true)"
            style="background:#264;color:#cfc;border:none;border-radius:6px;padding:7px 10px;cursor:pointer;white-space:nowrap;font-size:0.85rem;">✋ 열기 <span style="font-size:0.7rem;opacity:0.7;">O</span></button>
    <button onclick="setGripper(false)"
            style="background:#642;color:#fcc;border:none;border-radius:6px;padding:7px 10px;cursor:pointer;white-space:nowrap;font-size:0.85rem;">✊ 닫기 <span style="font-size:0.7rem;opacity:0.7;">C</span></button>
    <button id="reset" onclick="resetTarget()"
            style="background:#445;color:#dde;border:none;border-radius:6px;padding:7px 10px;cursor:pointer;white-space:nowrap;font-size:0.85rem;">↺ 재선택 <span style="font-size:0.7rem;opacity:0.7;">Esc</span></button>
  </div>
  <!-- 모드 행: 토글류 (컴팩트) -->
  <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap;">
    <button id="place-btn" onclick="togglePlace()"
            style="background:#246;color:#ade;border:none;border-radius:6px;padding:6px 10px;cursor:pointer;font-weight:700;white-space:nowrap;font-size:0.85rem;">🏢 홀 (호출 ▲▼)</button>
    <!-- 층 배지: 무엇을 근거로 버튼을 막는지 사람이 볼 수 있어야 한다(조용한 비활성 금지) -->
    <span id="floor-badge"
          style="background:#4a3a1a;color:#fd8;border-radius:6px;padding:6px 10px;font-weight:700;white-space:nowrap;font-size:0.85rem;">층 미확인</span>
    <!-- OCR 게이트 배지: 추론이 멈춰 있으면 **왜** 멈췄는지 화면에도 쓴다.
         로그만 남기면 화면 앞 사람은 "고장났나"로 읽는다(조용한 비활성 금지) -->
    <span id="ocr-badge" style="display:none;background:#3a2a1a;color:#fc9;border-radius:6px;padding:6px 10px;font-weight:700;white-space:nowrap;font-size:0.8rem;"></span>
    <!-- 선택이 거부됐을 때 그 사유. 서버(/select)가 돌려준 말을 그대로 띄운다 -->
    <span id="sel-note"
          style="color:#fb7;font-size:0.8rem;white-space:nowrap;"></span>
    <div class="tgl amber" id="align-tgl" onclick="toggleBaseAlign()"
         title="바퀴 이동 허용 (전후진 정렬·회전) — OFF면 바퀴 절대 안 움직임">
      <span class="tgl-name">🚗 몸체이동 <span style="font-size:0.7rem;opacity:0.7;">⇧1</span></span>
      <div class="tgl-track"><div class="tgl-knob"></div></div>
      <span class="tgl-state" id="align-state">OFF</span>
    </div>
    <div class="tgl" id="guard-tgl" onclick="toggleGuard()"
         title="라이다 장애물 가드 — 끄면 개발용 위험 모드 (재시작 시 자동 복귀)">
      <span class="tgl-name">🛡 가드 <span style="font-size:0.7rem;opacity:0.7;">⇧2</span></span>
      <div class="tgl-track"><div class="tgl-knob"></div></div>
      <span class="tgl-state" id="guard-state">ON</span>
    </div>
    <button id="pose-btn" onclick="setWristForward()" title="홈 포즈: 손목 전방 + 팔 완전 수납"
            style="background:#334;color:#cdf;border:none;border-radius:6px;padding:6px 10px;cursor:pointer;white-space:nowrap;font-size:0.85rem;">🏠 홈 <span style="font-size:0.7rem;opacity:0.7;">H</span></button>
  </div>
  <!-- 여정 단계 탭: 클릭=단계 전환(누적 매듭+리셋), ①⑤는 홀/차내 모드 자동 -->
  <div style="display:flex;gap:4px;flex-wrap:wrap;align-items:center;">
    <span style="color:#567;font-size:0.8rem;">🧭 여정</span>
    <button id="scn-0" onclick="setScene(0)" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">① 호출</button>
    <button id="scn-1" onclick="setScene(1)" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">② 문앞</button>
    <button id="scn-2" onclick="setScene(2)" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">③ 문대기</button>
    <button id="scn-3" onclick="setScene(3)" title="④ 엘리베이터 안 — 캐빈 안 버튼 패널 앞. location.yaml 의 '엘리베이터 탑승지점'(복도 쪽)과 다른 장소다" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">④ 엘베 안</button>
    <button id="scn-4" onclick="setScene(4)" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">⑤ 층</button>
    <button id="scn-5" onclick="setScene(5)" style="background:#2a2a3e;color:#89a;border:none;border-radius:5px;padding:4px 7px;cursor:pointer;font-size:0.75rem;white-space:nowrap;">⑥ 하차</button>
    <button id="next-btn" onclick="nextScene()"
            title="다음 단계로 진행 — 조건 미충족이면 경고만 남기고 진행"
            style="background:#2a2a3e;color:#9ab;border:none;border-radius:6px;
                   padding:4px 14px;cursor:pointer;font-size:0.8rem;font-weight:800;
                   white-space:nowrap;transition:background .2s, box-shadow .2s;">
      ▶ 다음 <span style="font-size:0.68rem;opacity:0.7;">N</span></button>
    <span id="scn-hint" style="font-size:0.74rem;color:#9ab;white-space:nowrap;"></span>
  </div>
  <!-- 조종 패드: 클릭 1번 = 스텝 1번 (⇧1 무관, 낮춘 가드 — 이동 중 26cm 비상정지) -->
  <div id="pad-row" style="display:flex;gap:5px;align-items:center;flex-wrap:wrap;border-radius:6px;padding:2px;">
    <span style="color:#567;font-size:0.8rem;">🕹</span>
    <button onclick="stepRot(1)"   style="background:#334;color:#cdf;border:none;border-radius:5px;padding:5px 8px;cursor:pointer;font-size:0.8rem;white-space:nowrap;">↺ 좌 <span style="font-size:0.68rem;opacity:0.7;">A</span></button>
    <button onclick="stepMove(1)"  style="background:#264;color:#cfc;border:none;border-radius:5px;padding:5px 8px;cursor:pointer;font-size:0.8rem;white-space:nowrap;">▲ 전진 <span style="font-size:0.68rem;opacity:0.7;">W</span></button>
    <button onclick="stepMove(-1)" style="background:#442;color:#ffc;border:none;border-radius:5px;padding:5px 8px;cursor:pointer;font-size:0.8rem;white-space:nowrap;">▼ 후진 <span style="font-size:0.68rem;opacity:0.7;">S</span></button>
    <button onclick="stepRot(-1)"  style="background:#334;color:#cdf;border:none;border-radius:5px;padding:5px 8px;cursor:pointer;font-size:0.8rem;white-space:nowrap;">↻ 우 <span style="font-size:0.68rem;opacity:0.7;">D</span></button>
    <select id="step-cm" title="전·후진 스텝 크기" onchange="this.blur()" style="background:#223;color:#cde;border:1px solid #345;border-radius:4px;padding:4px;">
      <option value="1">1cm</option><option value="5" selected>5cm</option>
      <option value="10">10cm</option><option value="30">30cm</option>
    </select>
    <select id="step-deg" title="회전 스텝 크기" onchange="this.blur()" style="background:#223;color:#cde;border:1px solid #345;border-radius:4px;padding:4px;">
      <option value="5">5°</option><option value="10" selected>10°</option>
      <option value="45">45°</option><option value="90">90°</option>
    </select>
    <span id="clr-info" style="font-size:0.76rem;color:#8ac;white-space:nowrap;"></span>
    <span id="acc-info" style="font-size:0.76rem;color:#a9c;white-space:nowrap;"></span>
    <span id="lit-info" style="font-size:0.76rem;color:#dc8;white-space:nowrap;"></span>
  </div>
  <!-- 영점 조절: press가 빗나간 "방향"을 입력 → 십자가 그쪽으로 이동 (파일 영속) -->
  <div style="display:flex;gap:8px;align-items:center;">
    <span style="color:#567;font-size:0.8rem;">🎯 영점</span>
    <span style="color:#89a;font-size:0.75rem;white-space:nowrap;" title="실제 눌린 지점이 버튼 기준 어느 쪽이었는지 (⇧+방향키)">빗나간 방향:</span>
    <button onclick="aimTrim(0,-1)" style="background:#345;color:#dee;border:none;border-radius:5px;padding:5px 11px;cursor:pointer;">↑</button>
    <button onclick="aimTrim(0,1)"  style="background:#345;color:#dee;border:none;border-radius:5px;padding:5px 11px;cursor:pointer;">↓</button>
    <button onclick="aimTrim(-1,0)" style="background:#345;color:#dee;border:none;border-radius:5px;padding:5px 11px;cursor:pointer;">←</button>
    <button onclick="aimTrim(1,0)"  style="background:#345;color:#dee;border:none;border-radius:5px;padding:5px 11px;cursor:pointer;">→</button>
    <select id="trim-step" onchange="this.blur()" style="background:#223;color:#cde;border:1px solid #345;border-radius:4px;padding:4px;">
      <option value="0.5" selected>0.5cm</option>
      <option value="1.0">1.0cm</option>
    </select>
    <span id="trim-now" style="color:#8ac;font-size:0.78rem;min-width:130px;"></span>
    <button onclick="aimTrim(0,0,true)" style="background:#434;color:#daa;border:none;border-radius:5px;padding:4px 9px;cursor:pointer;font-size:0.75rem;">리셋</button>
  </div>
  <div id="align-note" style="color:#fc4;font-size:0.9rem;min-height:1.2em;"></div>

  <script>
    function toggleLogZoom() {
      const el = document.getElementById('dlog');
      const on = el.classList.toggle('expanded');
      document.getElementById('log-zoom-btn').textContent = on ? '✕ 닫기' : '⛶ 확대';
      if (on) el.scrollTop = el.scrollHeight;   // 확대 직후 최신 로그로
    }
    // 확대 상태에서 로그 바깥(오버레이 밖) 클릭 시 자동 복귀
    document.addEventListener('click', e => {
      const el = document.getElementById('dlog');
      if (el && el.classList.contains('expanded')
          && !el.contains(e.target)
          && e.target.id !== 'log-zoom-btn') toggleLogZoom();
    });
    setInterval(() => {
      fetch('/decisions').then(r => r.text()).then(t => {
        const el = document.getElementById('dlog');
        const atBottom = el.scrollHeight - el.scrollTop - el.clientHeight < 40;
        el.textContent = t;
        if (atBottom) el.scrollTop = el.scrollHeight;   // 보고 있으면 자동 따라가기
      }).catch(()=>{});
    }, 1000);
  </script>

  <details style="border:1px solid #26263a;border-radius:8px;padding:3px 8px;">
    <summary style="cursor:pointer;color:#89a;font-size:0.78rem;">🎚 손목·리프트 슬라이더 (lift: +/− 키)</summary>
  <div id="pitch-row">
    wrist_pitch:
    <input type="range" id="pitch-slider" min="-1.57" max="0.5" step="0.01" value="-0.02"
           oninput="document.getElementById('pitch-val').value=parseFloat(this.value).toFixed(2)">
    <input type="number" id="pitch-val" value="-0.02" step="0.01" min="-1.57" max="0.5"
           oninput="document.getElementById('pitch-slider').value=this.value">
    <button id="pitch-apply" onclick="applyPitch()">적용</button>
  </div>
  <div id="pitch-row">
    wrist_yaw &nbsp;:
    <input type="range" id="yaw-slider" min="-2.88" max="1.67" step="0.01" value="0.03"
           oninput="document.getElementById('yaw-val').value=parseFloat(this.value).toFixed(2)">
    <input type="number" id="yaw-val" value="0.03" step="0.01" min="-2.88" max="1.67"
           oninput="document.getElementById('yaw-slider').value=this.value">
    <button id="pitch-apply" onclick="applyYaw()">적용</button>
  </div>
  <div id="pitch-row">
    lift (높이) <span style="font-size:0.72rem;opacity:0.7;">+/−</span>:
    <input type="range" id="lift-slider" min="0.15" max="1.10" step="0.01" value="0.60"
           oninput="document.getElementById('lift-val').value=parseFloat(this.value).toFixed(2)">
    <input type="number" id="lift-val" value="0.60" step="0.01" min="0.15" max="1.10"
           oninput="document.getElementById('lift-slider').value=this.value">
    <button id="pitch-apply" onclick="applyLift()">적용</button>
  </div>
  <div id="info" style="font-size:0.75rem;color:#789;">감지된 버튼을 클릭하면 추적을 시작합니다.</div>
  </details>
  </div><!-- 우컬럼 끝 -->
  </div><!-- 본문 그리드 끝 -->

  <script>
    // 파이썬 _label_color와 동일한 규칙 (BGR→RGB 변환된 동일 팔레트)
    const LABEL_COLORS = ['rgb(80,210,0)','rgb(0,160,255)','rgb(255,180,0)',
                          'rgb(255,80,200)','rgb(220,220,80)','rgb(0,220,255)','rgb(180,105,255)'];
    function labelColor(t) {
      if (!t) return LABEL_COLORS[0];
      let s = 0; for (const c of t) s += c.charCodeAt(0);
      return LABEL_COLORS[s % LABEL_COLORS.length];
    }
    // 모션 명령 실패를 짧게 알리는 비침습 토스트 (슬라이더는 자주 쏘므로 alert 대신)
    // ★불변식: 이 페이지에 블로킹 모달(alert/confirm)을 두지 않는다. 모달은 JS를
    // 멈춰서 그 동안 Esc(=/step_stop, keydown 핸들러)가 안 먹는다 — 팔이 패널 앞에서
    // 움직이는 중에 뜨면 중단키를 뺏긴다. 실패 통지는 전부 이 토스트로.
    let _motionErrTimer = null;
    // ms: 표시 시간(기본 2.5초). 토스트는 엘리먼트·타이머를 하나만 쓰므로
    // 뒤에 온 것이 앞의 것을 덮는다 — 단발·고중요도 통지는 더 길게 준다.
    function flashMotionErr(msg, ms) {
      let el = document.getElementById('motion-err-toast');
      if (!el) {
        el = document.createElement('div');
        el.id = 'motion-err-toast';
        el.style.cssText = 'position:fixed;top:12px;left:50%;transform:translateX(-50%);'
          + 'background:#c0392b;color:#fff;padding:8px 16px;border-radius:6px;'
          + 'font-weight:bold;font-size:15px;z-index:9999;box-shadow:0 2px 8px rgba(0,0,0,.4);'
          + 'max-width:80%;text-align:center;';
        document.body.appendChild(el);
      }
      el.textContent = '⚠ ' + msg;
      el.style.display = 'block';
      if (_motionErrTimer) clearTimeout(_motionErrTimer);
      _motionErrTimer = setTimeout(() => { el.style.display = 'none'; }, ms || 2500);
    }
    let _selNoteTimer = null;
    function showSelNote(msg, icon) {
      const n = document.getElementById('sel-note');
      if (!n) return;
      n.textContent = msg ? (icon || '⛔') + ' ' + msg : '';
      if (_selNoteTimer) clearTimeout(_selNoteTimer);
      if (msg) _selNoteTimer = setTimeout(() => { n.textContent = ''; }, 5000);
    }
    function selectButton(text) {
      // 거부 사유를 화면에 띄운다 — 눌렀는데 아무 일도 안 일어나는 것이 제일 나쁘다.
      // 판정은 서버가 한다(UI 만 막으면 옛 탭·직접 POST 가 통과한다).
      fetch('/select', {method:'POST',
        headers:{'Content-Type':'application/json'},
        body: JSON.stringify({text})})
        .then(r => r.json())
        .then(j => { if (j && j.ok === false) showSelNote(j.error || '선택 거부'); })
        .catch(() => {});
    }
    function resetTarget() {
      // 화면에도 남긴다 — 같은 버튼을 다시 누른 것이 '해제'였다는 걸 모르면
      // "왜 갑자기 안 찾아?"가 된다(2026-09-10 15:08: 이미 찾은 잠금을 잃었다).
      showSelNote('타겟 해제 — 다시 고르세요', '⏹');
      fetch('/reset', {method:'POST'});
    }
    function rotateCam(cam) {
      fetch('/rotate', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({cam})});
    }
    function setTgl(id, on, warnOff, stateId) {
      const t = document.getElementById(id);
      if (!t) return;
      t.classList.toggle('on', on);
      t.classList.toggle('warn', warnOff && !on);
      const st = document.getElementById(stateId);
      if (st) {
        st.textContent = on ? 'ON' : 'OFF';
        st.style.color = on ? '#6d6' : (warnOff ? '#f66' : '#777');
      }
    }
    function toggleGuard() {
      fetch('/guard', {method:'POST'}).then(r => r.json())
        .then(d => setTgl('guard-tgl', !d.guard_off, true, 'guard-state'));
    }
    function toggleBaseAlign() {
      fetch('/base_align', {method:'POST'}).then(r => r.json())
        .then(d => setTgl('align-tgl', d.enabled, false, 'align-state'));
    }
    function togglePlace() {
      // 라벨/팔레트는 poll()이 서버 상태로 동기화. 다만 lift 선이동은 poll에
      // 안 나오므로(모드만 바뀌고 팔은 그대로) 실패를 여기서 직접 알린다.
      fetch('/place', {method:'POST'})
        .then(r => r.json())
        .then(d => { if (d.lift_ok === false) flashMotionErr('규정 높이 이동 실패'); })
        .catch(() => flashMotionErr('앱 응답 없음'));
    }
    function setGripper(open) {
      fetch('/gripper', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({open})})
        .then(r=>r.json()).then(d=>{ if(!d.ok) flashMotionErr(d.error||'모션 명령 실패'); })
        .catch(()=>flashMotionErr('앱 응답 없음'));
    }
    function doPress() {
      fetch('/press', {method:'POST'}).then(r => r.json()).then(d => {
        // 누르기 거부는 단발이고 놓치면 안 되는 통지 — 슬라이더 토스트에
        // 곧바로 덮이지 않게 문구를 구분하고 더 오래 띄운다.
        if (!d.ok) flashMotionErr('누르기 거부 — ' + d.error, 6000);
      })
      .catch(() => flashMotionErr('앱 응답 없음'));
    }
    function setWristForward() {
      const pitch = -0.02, yaw = 0.03;   // WRIST_PITCH/YAW_DEFAULT와 일치
      document.getElementById('pitch-slider').value = pitch;
      document.getElementById('pitch-val').value = pitch.toFixed(2);
      document.getElementById('yaw-slider').value = yaw;
      document.getElementById('yaw-val').value = yaw.toFixed(2);
      // 손목 각도 + 팔 완전 수납까지 한 번에 (홈 포즈)
      fetch('/wrist_forward', {method:'POST'})
        .then(r=>r.json()).then(d=>{ if(!d.ok) flashMotionErr(d.error||'모션 명령 실패'); })
        .catch(()=>flashMotionErr('앱 응답 없음'));
    }
    function aimTrim(sx, sy, reset=false) {
      const st = parseFloat(document.getElementById('trim-step').value);
      fetch('/aim_trim', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify(reset ? {reset:true} : {dx_cm: sx*st, dy_cm: sy*st})})
        .then(r=>r.json()).then(d=>{ showTrim(d.x_cm, d.y_cm); });
    }
    function showTrim(x, y) {
      document.getElementById('trim-now').textContent =
        (x===0 && y===0) ? '누적 없음'
        : `누적 x${x>=0?'+':''}${x} y${y>=0?'+':''}${y}cm`;
    }
    // ── 키보드 단축키 (e.code 기반: 한/영 전환 상태와 무관) ──
    // 1~5=층, 6=▲, 7=▼, Space=누르기, Esc=재선택+스텝정지, O/C=그리퍼, H=홈, M=모드,
    // W/S/A/D=조종 패드 스텝, +/-=lift 미세조정, ⇧1=몸체이동, ⇧2=가드, ⇧방향키=영점 트림
    // 영점 리셋·가드류는 실수 비용이 커서 ⇧ 조합 또는 마우스 전용
    const KEY_TOK = {Digit1:'1',Digit2:'2',Digit3:'3',Digit4:'4',Digit5:'5',
                     Numpad1:'1',Numpad2:'2',Numpad3:'3',Numpad4:'4',Numpad5:'5',
                     Digit6:'^',Digit7:'s',Numpad6:'^',Numpad7:'s'};
    function liftNudge(d) {
      const sl = document.getElementById('lift-slider');
      const v = Math.max(0.15, Math.min(1.10, parseFloat(sl.value) + d));
      sl.value = v.toFixed(2);
      document.getElementById('lift-val').value = v.toFixed(2);
      applyLift();
    }
    function setScene(n) {
      fetch('/scene', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({n})});
    }
    let curScene = null;   // poll()이 서버 상태로 갱신 — "▶ 다음" 버튼용
    function nextScene() {
      // 여정 시작 전이면 ①부터, 아니면 다음 단계로. 조건 미충족이어도 진행
      // (서버가 경고 로그만 남김 — "금지 대신 경고" 원칙)
      const n = curScene == null ? 0 : Math.min(5, curScene + 1);
      setScene(n);
    }
    function stepMove(sign) {
      const cm = parseFloat(document.getElementById('step-cm').value);
      fetch('/step_move', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({cm: sign * cm})});
    }
    function stepRot(sign) {
      const dg = parseFloat(document.getElementById('step-deg').value);
      fetch('/step_move', {method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify({deg: sign * dg})});
    }
    document.addEventListener('keydown', e => {
      const t = e.target.tagName;
      if (t === 'INPUT' || t === 'SELECT' || t === 'TEXTAREA') return; // 입력창 보호
      if (e.shiftKey) {
        if (e.code === 'Digit1') { toggleBaseAlign(); e.preventDefault(); return; }
        if (e.code === 'Digit2') { toggleGuard();     e.preventDefault(); return; }
        const TR = {ArrowUp:[0,-1], ArrowDown:[0,1], ArrowLeft:[-1,0], ArrowRight:[1,0]};
        if (TR[e.code]) { aimTrim(...TR[e.code]); e.preventDefault(); }
        return;
      }
      if (e.code === 'Space')  { doPress();          e.preventDefault(); return; }
      if (e.code === 'Escape') { fetch('/step_stop', {method:'POST'}); resetTarget(); return; }
      if (e.code === 'KeyO')   { setGripper(true);   return; }
      if (e.code === 'KeyC')   { setGripper(false);  return; }
      if (e.code === 'KeyH')   { setWristForward();  return; }
      if (e.code === 'KeyM')   { togglePlace();      return; }
      if (e.code === 'KeyN')   { nextScene();        return; }
      if (e.code === 'Equal' || e.code === 'NumpadAdd')      { liftNudge(+0.01); return; }
      if (e.code === 'Minus' || e.code === 'NumpadSubtract') { liftNudge(-0.01); return; }
      // 조종 패드 스텝: W/S=전/후진, A/D=좌/우회전 (스텝 크기는 셀렉트 박스)
      if (e.code === 'KeyW') { stepMove(1);  return; }
      if (e.code === 'KeyS') { stepMove(-1); return; }
      if (e.code === 'KeyA') { stepRot(1);   return; }
      if (e.code === 'KeyD') { stepRot(-1);  return; }
      const tok = KEY_TOK[e.code];
      // 🔴 화면만 막고 키가 살아 있으면 최악이다 — 같은 판정(BLOCKED)으로 같이 막고,
      //    왜 막혔는지 띄운다. (서버도 /select 에서 다시 막으므로 이건 1차 차단이다)
      if (tok && BLOCKED[tok] && currentTarget !== tok) {
        showSelNote(BLOCKED[tok]); e.preventDefault(); return;
      }
      if (tok) { currentTarget === tok ? resetTarget() : selectButton(tok); }
    });
    function applyPitch() {
      const v = parseFloat(document.getElementById('pitch-val').value);
      fetch('/wrist_pitch', {method:'POST',
        headers:{'Content-Type':'application/json'},
        body: JSON.stringify({pitch: v})})
        .then(r=>r.json()).then(d=>{ if(!d.ok) flashMotionErr(d.error||'모션 명령 실패'); })
        .catch(()=>flashMotionErr('앱 응답 없음'));
    }
    function applyYaw() {
      const v = parseFloat(document.getElementById('yaw-val').value);
      fetch('/wrist_yaw', {method:'POST',
        headers:{'Content-Type':'application/json'},
        body: JSON.stringify({yaw: v})})
        .then(r=>r.json()).then(d=>{ if(!d.ok) flashMotionErr(d.error||'모션 명령 실패'); })
        .catch(()=>flashMotionErr('앱 응답 없음'));
    }
    let liftSynced = false;
    function applyLift() {
      const v = parseFloat(document.getElementById('lift-val').value);
      fetch('/lift', {method:'POST',
        headers:{'Content-Type':'application/json'},
        body: JSON.stringify({lift: v})})
        .then(r=>r.json()).then(d=>{ if(!d.ok) flashMotionErr(d.error||'모션 명령 실패'); })
        .catch(()=>flashMotionErr('앱 응답 없음'));
    }
    function poll() {
      fetch('/status').then(r => r.json()).then(s => {
        const banner = document.getElementById('banner');
        banner.style.background = '';   // 제어권 배너의 배경 오버라이드 초기화
        // X정렬 상태 메시지
        const an = document.getElementById('align-note');
        if (an) an.textContent = s.align_note || '';
        // 토글을 서버 상태와 동기화 (자동 OFF 등 서버측 변경 반영)
        setTgl('align-tgl', !!s.base_align, false, 'align-state');
        setTgl('guard-tgl', !s.guard_off, true, 'guard-state');
        // 벽 평행도 표시 (±3° 안 = 평행 OK)
        const ti = document.getElementById('tilt-info');
        if (ti) {
          if (s.wall_flat === false) {
            ti.style.color = '#f66';
            ti.textContent = '⚠ 평면 아님 — 기울기 측정 불가';
          }
          else if (s.wall_tilt == null) { ti.textContent = ''; }
          else {
            const a = Math.abs(s.wall_tilt);
            ti.style.color = a < 3 ? '#4e8' : (a < 7 ? '#fc4' : '#f66');
            ti.textContent = `벽 기울기 ${s.wall_tilt > 0 ? '+' : ''}${s.wall_tilt}°` +
                             (a < 3 ? ' ✓ 평행' : (s.wall_tilt > 0 ? ' (오른쪽이 멂)' : ' (왼쪽이 멂)'));
          }
        }
        // 최초 1회: 현재 팔 높이를 슬라이더에 반영
        if (!liftSynced && s.lift != null) {
          document.getElementById('lift-slider').value = s.lift.toFixed(2);
          document.getElementById('lift-val').value = s.lift.toFixed(2);
          liftSynced = true;
        }
        ['press-btn', 'press-btn2'].forEach(pid => {   // 본문 + 상단 고정바 동기
          const pbtn = document.getElementById(pid);
          if (pbtn) {
            pbtn.disabled = s.pressing || !s.ready;   // 서버 READY 래치와 정확히 동기
            pbtn.style.opacity = pbtn.disabled ? 0.4 : 1.0;
          }
        });
        if (s.authority === false) {
          banner.textContent = '⛔ 제어권 없음 — 대시보드(8080)에서 엘리베이터 제어권을 켜세요 (관찰만 가능)';
          banner.className = '';
          banner.style.background = '#5a1a1a';
        } else if (s.pressing) {
          banner.textContent = `🤖 ${s.press_status || '누르기 진행 중...'}`;
          banner.className = 'tracking';
        } else if (s.centered && s.ex != null &&
                   (Math.abs(s.ex) > s.dz || Math.abs(s.ey) > s.dz)) {
          banner.textContent = `🟡 정렬 유지 중 — 경계 (x:${s.ex} y:${s.ey}, 허용±${s.dz}px)`;
          banner.className = 'tracking';
        } else if (s.ready) {
          const done = (s.press_status && s.press_status.startsWith('✅')) ? '  |  ' + s.press_status : '';
          banner.textContent = `✅ 준비 완료 — 로봇 정지, '${s.target}' 지금 누르세요  |  거리 ${s.dist}m`
            + (s.lock_shape ? '  · ⚠모양 추론(글자 미확인)' : '') + done;
          banner.className = 'centered';
        } else if (s.centered) {
          banner.textContent = `🎯 정조준 — 자동 접근 중 (${s.dist!=null ? s.dist+'m' : '?'} → 25cm 도달 시 정지+누르기 활성)`;
          banner.className = 'tracking';
        } else if (s.target && s.ex == null) {
          banner.textContent = `🔍 '${s.target}' 찾는 중 — 패널(숫자 군집) 추적`;
          banner.className = 'tracking';
        } else if (s.target) {
          banner.textContent = `🎯 TRACKING '${s.target}'  |  x:${s.ex??'?'}  y:${s.ey??'?'}  |  거리 ${s.dist!=null ? s.dist+'m' : '?'}`;
          banner.className = 'tracking';
        } else {
          banner.textContent = '아래에서 목표 버튼을 클릭하세요';
          banner.className = '';
        }

        if (s.trim_x != null) showTrim(s.trim_x, s.trim_y);   // 영점 누적 표시 동기화
        currentTarget = s.target;   // 토글 판단용 서버 상태 동기화
        // 조종 패드: 전·후방 여유 (초록>50cm / 노랑>30cm / 빨강) + 단계 누적
        const clrCol = v => v == null ? '#888' : (v > 0.5 ? '#4e8' : (v > 0.3 ? '#fc4' : '#f66'));
        const ci = document.getElementById('clr-info');
        if (ci) ci.innerHTML =
          `앞 <b style="color:${clrCol(s.clear_f)}">${s.clear_f == null ? '?' : s.clear_f.toFixed(2)}m</b>` +
          ` 뒤 <b style="color:${clrCol(s.clear_b)}">${s.clear_b == null ? '?' : s.clear_b.toFixed(2)}m</b>`;
        const li = document.getElementById('lit-info');
        if (li) li.textContent = s.lit_note ? ('\uD83D\uDCA1 ' + s.lit_note) : '';
        const ai = document.getElementById('acc-info');
        if (ai && s.scene_acc) ai.textContent =
          `누적 ${s.scene_acc.fwd_cm >= 0 ? '+' : ''}${s.scene_acc.fwd_cm.toFixed(1)}cm / ` +
          `${s.scene_acc.rot_deg >= 0 ? '+' : ''}${Math.round(s.scene_acc.rot_deg)}°`;
        // 여정 단계: 현재=초록, 조건 충족된 다음 단계=파랑 테두리.
        // 잠금은 안 함 (연습 환경 배려) — 조건 없이 건너뛰면 서버가 ⚠ 로그만 남김
        const cur = s.scene;
        for (let i = 0; i < 6; i++) {
          const b = document.getElementById('scn-' + i);
          if (!b) continue;
          const on = (cur === i);
          b.style.background = on ? '#265' : '#2a2a3e';
          b.style.color      = on ? '#cfc' : '#89a';
          b.style.outline    = on ? '1px solid #4e8'
                             : (cur != null && i === cur + 1 && s.scene_next_ok
                                ? '1px solid #46a' : 'none');
        }
        // "▶ 다음" 버튼: 조건 충족 = 초록 발광 (지금 눌러도 됨), 평소 = 회색
        curScene = cur;
        const nb = document.getElementById('next-btn');
        if (nb) {
          nb.disabled = (cur === 5);
          nb.style.opacity = nb.disabled ? 0.35 : 1.0;
          if (cur != null && cur < 5 && s.scene_next_ok) {
            nb.style.background = '#2a8f2a'; nb.style.color = '#fff';
            nb.style.boxShadow  = '0 0 12px #2a8f2a';
          } else {
            nb.style.background = '#2a2a3e'; nb.style.color = '#9ab';
            nb.style.boxShadow  = 'none';
          }
        }
        // 단계별 안내 + 이동 단계에서 조종 패드 강조
        const HINTS = ['▼/▲ 선택 → Space', '🤖 자동: 문앞 좌표로 전진(기준 70cm)→우회전 90° · Esc=중단',
                       '🚪 문 열림 대기 중…', '🤖 자동: 전진 187.5cm · Esc=중단',
                       '층 선택 → Space', '🤖 자동: 후진 187.5cm · Esc=중단'];
        const sh = document.getElementById('scn-hint');
        if (sh) {
          if (cur == null) sh.textContent = '';
          else if (cur === 2 && s.door_open) { sh.textContent = '🚪 문 열림! → ④ 엘베 안'; sh.style.color = '#4e8'; }
          else if (cur === 2) {
            sh.textContent = `🚪 닫힘 — 앞 ${s.clear_f == null ? '?' : s.clear_f.toFixed(2)}m` +
                             ` (기준 ${s.door_base == null ? '?' : s.door_base.toFixed(2)}m, +0.5 점프=열림)`;
            sh.style.color = '#fc4';
          }
          else if ((cur === 0 || cur === 4) && s.scene_next_ok) { sh.textContent = '✅ press 완료 → 다음 단계'; sh.style.color = '#4e8'; }
          else { sh.textContent = HINTS[cur]; sh.style.color = '#9ab'; }
        }
        const pr = document.getElementById('pad-row');
        if (pr) pr.style.outline =
          (cur != null && cur !== 0 && cur !== 4) ? '1px solid #46a' : 'none';
        // 장소 모드: 버튼 라벨 동기화 + 팔레트 활성 범위 (홀=▲▼만 / 차내=숫자만)
        const isHall = s.place !== 'cab';
        const plb = document.getElementById('place-btn');
        if (plb) {
          plb.textContent = (isHall ? '🏢 홀 (호출 ▲▼)' : '🛗 차내 (층 숫자)') + '  M';
          plb.style.background = isHall ? '#246' : '#453';
          plb.style.color = isHall ? '#ade' : '#fd8';
        }
        // OCR 게이트 배지 — 멈춘 이유를 그대로 보여준다. 버튼을 고르면 즉시 재개된다.
        const ob = document.getElementById('ocr-badge');
        if (ob) {
          if (s.ocr_gated) {
            ob.style.display = '';
            ob.textContent = '⏸ 인식 멈춤';
            ob.title = (s.ocr_gate_why || '') +
              ' — 영상은 그대로 나갑니다. 버튼을 고르면 바로 재개됩니다(모델은 상주해 로딩 없음)';
          } else {
            ob.style.display = 'none';
          }
        }
        // 층 배지 — 확정/잠정/미확인을 구분해서 보여준다. 잠정이면 제한도 안 걸린다.
        BLOCKED = s.blocked || {};
        const fb = document.getElementById('floor-badge');
        if (fb) {
          const warm = !s.floor || !s.floor_confirmed;
          fb.textContent = !s.floor ? '층 미확인'
                         : (!s.floor_confirmed ? `층 ${s.floor}? (잠정)` : `${s.floor}층`);
          fb.style.background = warm ? '#4a3a1a' : '#243';
          fb.style.color      = warm ? '#fd8'    : '#9e9';
          fb.title = warm
            ? '대시보드에서 현재 층을 선택하면 확정된다. 미확정이면 버튼을 제한하지 않는다'
            : `${s.floor}층 확정 — 그 층에 없는 버튼은 비활성된다`;
        }
        // 고정 팔레트 상태 갱신: 인식됨=밝은색, 미인식=어둡게, 선택=빨강 테두리
        const detSet = new Set(s.detections.map(d => d.text));
        TARGETS.forEach(([label, tok], i) => {
          const b = document.getElementById('tgt-' + i);
          if (!b) return;
          const isArrow = (tok === '^' || tok === 's');
          const blk = BLOCKED[tok];        // 층에서 파생된 제한 (서버 판정)
          const allowed = (isHall ? isArrow : !isArrow) && !blk;
          // 비활성은 '숨김'이 아니라 '흐리게 + 클릭 무시'다 — 버튼이 사라지면 배치가
          // 흔들려 사람이 위치로 기억하던 것이 깨진다.
          b.disabled = !allowed;
          if (!allowed) {
            b.style.background = '#1a1a20'; b.style.color = '#444';
            b.style.outline = 'none';
            b.title = blk || '현재 장소 모드에서 비활성';
            return;
          }
          const det = detSet.has(tok);
          const sel = (tok === s.target);
          b.style.background = sel ? '#d33' : (det ? labelColor(tok) : '#2a2a33');
          b.style.color      = sel ? '#fff' : (det ? '#000' : '#667');
          b.style.outline    = sel ? '3px solid #f88' : 'none';
          b.title = det ? '인식됨' : '미인식 — 선택하면 패널을 추적하며 찾음';
        });

      }).catch(()=>{});
    }
    setInterval(poll, 600);
    poll();
  </script>
</body>
</html>
"""

# ── Flask ─────────────────────────────────────────────────────────────
app = Flask(__name__)

@app.route("/ping")
def ping():
    return "ok", 200

@app.route("/")
def index():
    return render_template_string(HTML)

@app.route("/video")
def video():
    # ?cam=gripper (기본) 또는 ?cam=body — 두 스트림을 동시에 제공
    cam = request.args.get("cam", "gripper")
    key = {"body": "jpeg_frame_body", "depth": "jpeg_frame_depth",
           "ocr": "jpeg_frame_ocr"}.get(cam, "jpeg_frame")
    label = {"body": "body (D435i)", "depth": "gripper depth",
             "ocr": "OCR input"}.get(cam, "gripper (D405)")
    def gen():
        while True:
            with state_lock:
                frame = state[key]
            if frame is None:
                blank = np.zeros((IMAGE_H, IMAGE_W, 3), dtype=np.uint8)
                cv2.putText(blank, f"Waiting for {label}...", (110, 230),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (180, 180, 180), 2)
                cv2.putText(blank, "Check ROS2 camera topic", (150, 270),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (100, 100, 100), 1)
                _, enc = cv2.imencode(".jpg", blank)
                frame = enc.tobytes()
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
            time.sleep(0.1)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

def _obs_age(node):
    """고립 관측 캐시를 잰 지 몇 초 됐는지. Flask 스레드(=executor와 독립)에서
    계산해 '초 단위 나이'로만 내보낸다 — monotonic 값 자체를 보내면 받는 쪽의
    시계와 원점이 달라 비교가 불가능하다(프로세스가 다르면 기준이 다르다).
    None = 아직 한 번도 안 쟀음(받는 쪽에서 '모름'으로 다뤄야 하고, 정상으로
    읽으면 안 된다). 스핀이 굶어 타이머가 멈추면 이 값이 계속 커진다."""
    if node is None:
        return None
    last = getattr(node, "_obs_mono", None)
    if last is None:
        return None
    return round(time.monotonic() - last, 1)

@app.route("/status")
def status():
    with state_lock:
        s = state.copy()
    # 전·후방 라이다 여유 (조종 패드 실시간 표시용 — 문 열림도 이 값의 점프로 보임)
    _n = _node_ref[0]
    clear_f = clear_b = None
    if _n is not None:
        try:
            _cf = _n._clearance(1.0); _cb = _n._clearance(-1.0)
            clear_f = round(_cf, 2) if _cf is not None else None
            clear_b = round(_cb, 2) if _cb is not None else None
        except Exception:
            pass
    # ③ 문대기: 전방 여유 점프 감시 → 문 열림 판정.
    # 실측(2026-07-15): 이 홀 대기 위치에서 닫힘 0.97m / 열림 1.66m —
    # 절대 기준 1.5m + 점프 +0.5m + 2연속 관측 (0.85m/1회는 닫힌 문을 오판했음)
    if s.get("scene") == 2 and _n is not None and clear_f is not None:
        # 문 감지는 좁은 원뿔(±10°)로 재측정 — ±30° min은 문 옆 벽·문틀에 잡혀
        # 문이 열려도 값이 안 뜀 (2026-07-21 현장 실측: 열림에도 0.95→0.97m).
        # 0.95m 거리에서 ±10° = 좌우 ±17cm → 문 폭(~90cm) 한가운데만 본다.
        # UI 표시(clear_f)도 이 값으로 통일 — 기준선과 같은 자로 재야 혼란 없음.
        try:
            _df = _n._clearance(1.0, half_ang=0.175)
            if _df is not None:
                clear_f = round(_df, 2)
        except Exception:
            pass
        base_set_now = False
        with state_lock:
            base = state.get("door_base")
            if base is None:
                state["door_base"] = clear_f
                state["door_streak"] = 0
                # 진입 시점부터 아주 멀면(≥1.5m) 문이 열려 있던 것으로 판단
                if clear_f >= 1.5:
                    state["door_open"] = True
                base = clear_f
                opened_now = state["door_open"]
                base_set_now = not opened_now   # 로그는 락 밖에서 (교착 방지)
            elif not state["door_open"] and (
                    clear_f - base > 0.5
                    # 절대 규칙(1.5m)은 기준선이 진짜 닫힌 문 거리(<1.0m)일 때만 —
                    # 기준선이 원래 큰 장소에서 +11cm에 열림 오판하는 것 방지
                    or (base < 1.0 and clear_f >= 1.5)):
                streak = state.get("door_streak", 0) + 1
                state["door_streak"] = streak
                opened_now = streak >= 2          # 노이즈 방지: 2연속 관측
                if opened_now:
                    state["door_open"] = True
            else:
                state["door_streak"] = 0
                opened_now = False
        if base_set_now:
            _n._dlog(f"[SCENE] 문 닫힘 기준선 {base:.2f}m 설정 — "
                     "+0.5m 점프(2연속) 또는 1.5m 이상이면 열림 판정")
        if opened_now:
            _n._dlog(("[SCENE] 🚪 진입 시 이미 열림으로 판단 "
                      f"(전방 여유 {clear_f:.2f}m ≥ 0.85m)"
                      if base == clear_f else
                      f"[SCENE] 🚪 문 열림 감지 (전방 여유 {base:.2f}→{clear_f:.2f}m)")
                     + " — ④ 엘리베이터 안 활성화")
        with state_lock:
            s["door_open"] = state["door_open"]
    # 다음 단계 해제 조건: ①⑤=press 완료 / ③=문 열림 / ②④=사용자 판단(항상 가능)
    sc = s.get("scene")
    next_ok = False
    if sc in (1, 3):
        next_ok = True
    elif sc in (0, 4):
        next_ok = (s.get("press_ok_ts") or 0) > (s.get("scene_ts") or 0)
    elif sc == 2:
        next_ok = bool(s.get("door_open"))
    # 누르기 실패(접촉 판정 허공·판정 불가) — next_ok 와 같은 모양으로 내보낸다.
    # 이번 단계의 실패여야 하고(> scene_ts), 재시도가 성공했으면 실패가 아니다(> press_ok_ts).
    _pf, _pk = (s.get("press_fail_ts") or 0), (s.get("press_ok_ts") or 0)
    press_failed = bool(sc in (0, 4) and _pf > (s.get("scene_ts") or 0) and _pf > _pk)
    # 점등 대조가 이번 단계에 대해 끝났나. 대시보드는 press_ok_ts 를 본 뒤 이걸
    # 짧게 기다린다 — D 프레임이 복귀+2초에 스레드로 찍혀 판정이 늦게 오기 때문이다.
    # 이것이 True 인데 press_failed 가 False 면 "점등까지 확인됐다"는 뜻이다.
    lit_verdict = bool(sc in (0, 4)
                       and (s.get("lit_verdict_ts") or 0) > (s.get("scene_ts") or 0))
    # ▶ 다음 준비 알림: 게이트 있는 단계(①⑤ press·③ 문열림)에서 조건이
    # 충족되는 순간 1회만 로그 — ②④⑥은 항상 진행 가능이라 알림 생략
    if _n is not None and sc in (0, 2, 4):
        if next_ok and getattr(_n, "_next_ok_prev", None) != (sc, True):
            _n._dlog(f"[SCENE] ▶ 다음 단계 준비 완료 — {SCENES[sc + 1]} 진행 가능 "
                     "(▶ 다음 버튼 또는 N키)")
        _n._next_ok_prev = (sc, next_ok)
    target = s["target_text"]
    ex = ey = None
    if target:
        det = next((d for d in s["detections"] if d["text"] == target), None)
        if det:
            b = det["box"]
            _ox, _oy = _aim_offsets(s.get("target_dist"))
            ex = round((b["x1"]+b["x2"])/2 - (CX + _ox))
            ey = round((b["y1"]+b["y2"])/2 - (CY + _oy))
    return jsonify(phase=s["phase"], target=target, detections=s["detections"],
                   centered=s["centered"], ex=ex, ey=ey,
                   dist=s.get("target_dist"),
                   pressing=s.get("pressing"), press_status=s.get("press_status"),
                   lit_note=s.get("lit_note"),
                   scene_lit_verdict=lit_verdict,
                   lit_verdict_ts=s.get("lit_verdict_ts"),
                   press_roi_fresh=s.get("press_roi_fresh"),
                   lift=s.get("lift"), wall_tilt=s.get("wall_tilt"),
                   wall_flat=s.get("wall_flat"),
                   base_align=s.get("base_align"), align_note=s.get("align_note"),
                   align_block=s.get("align_block"),
                   runstopped=s.get("runstopped"),
                   runstop_fell_mm=s.get("runstop_fell_mm"),
                   runstop_drop=s.get("runstop_drop"),
                   align_block_age=(None if not s.get("align_block_ts") else
                                    round(time.time() - s["align_block_ts"], 1)),
                   guard_off=s.get("guard_off"), place=s.get("place"),
                   trim_x=_aim_trim["x_cm"], trim_y=_aim_trim["y_cm"],
                   ready=bool(s.get("centered") and s.get("press_ready")),
                   lock_shape=bool(s.get("lock_shape")),
                   dz=_dead_zone_px(s.get("target_dist")),
                   scene=s.get("scene"), scene_acc=s.get("scene_acc"),
                   scene_result=s.get("scene_result"),  # 마지막 자동 안무 실행 상태·결과
                   authority=bool(s.get("authority", False)),
                   lease_expired=bool(s.get("lease_expired")),
                   camera_missing=(_n._camera_missing_check() if _n is not None else None),
                   no_ocr=_no_ocr,   # 사진모드 — 대시보드가 여정 시작을 막는 근거
                   infer_ms=s.get("infer_ms"),        # 마지막 추론 IPC 구간 소요(ms)
                                                      # — crop·imwrite는 미포함
                   infer_boxes=s.get("infer_boxes"),  # 그때 검출된 박스 수
                   arm_ext=s.get("arm_ext"),   # 팔 뻗기 현재값 — UI 슬라이더 동기화용
                   obs=(_n._obs if _n is not None else None),   # 고립 관측(A5) 캐시 — 판정은 _obs_tick이 함
                   obs_age=_obs_age(_n),   # 위 캐시를 잰 지 몇 초 됐나(이 프로세스 안에서 계산)
                   # 직전 _clearance 호출의 섹터 구성(계측 전용, 판정과 무관).
                   # s는 이 라우트 첫머리에서 복사하므로 한 폴링 뒤처진 값이다.
                   clearance_stat=s.get("clearance_stat"),
                   clear_f=clear_f, clear_b=clear_b,
                   door_open=bool(s.get("door_open")), scene_next_ok=next_ok,
                   scene_press_failed=press_failed, press_fail_ts=s.get("press_fail_ts"),
                   # 층과 그 층에서 못 누르는 버튼. **판정은 서버에만 있다** —
                   # UI 는 이 dict 를 보고 흐리게 + 클릭/키 무시만 한다(규칙 복제 금지).
                   ocr_gated=bool(s.get("ocr_gated")),
                   ocr_gate_why=s.get("ocr_gate_why") or "",
                   floor=s.get("floor"),
                   floor_confirmed=bool(s.get("floor_confirmed")),
                   blocked=_floor_block_map(s.get("floor"),
                                            s.get("floor_confirmed")),
                   door_base=s.get("door_base"))

@app.route("/floor", methods=["POST"])
def set_floor():
    """대시보드가 층을 **밀어 넣는** 주 경로. POST /switch_map 성공 직후에 온다.

    폴링이 아니라 push 인 이유는 _floor_ask_dashboard 독스트링에 적었다.
    confirmed=False 로 오면 '잠정'이다 — 높이표도 버튼 제한도 쓰지 않는다.
    """
    b  = request.json or {}
    fl = b.get("floor")
    cf = bool(b.get("confirmed", False))
    if fl in (None, ""):
        return jsonify(ok=False, error="floor 없음"), 400
    with state_lock:
        prev, prev_cf = state.get("floor"), state.get("floor_confirmed")
        state["floor"] = str(fl)
        state["floor_confirmed"] = cf
    node = _node_ref[0]
    if node and (prev != str(fl) or prev_cf != cf):
        # 전이 때만 찍는다 — 여정이 같은 층을 여러 번 밀어 넣을 수 있다.
        _blk = _floor_block_map(str(fl), cf)
        node._dlog(f"[PRIOR] 층 수신 → {fl}층 {'(확정)' if cf else '(잠정)'} "
                   f"— 승강장 높이 {_lift_hall_for(str(fl), 's') or '표에 없음'}/"
                   f"{_lift_hall_for(str(fl), '^') or '표에 없음'} (▼/▲) · "
                   + (f"비활성 버튼 {sorted(_blk)}" if _blk else "버튼 제한 없음"))
    return jsonify(ok=True, floor=str(fl), confirmed=cf)


@app.route("/layout", methods=["GET", "POST"])
def layout_route():
    """차내 버튼 배치 조회/수정. rows = [["종","1","4"],["2","5"],["문열림","3"]] 형식."""
    global _layout_rows
    if request.method == "POST":
        rows = (request.json or {}).get("rows")
        if not (isinstance(rows, list) and rows
                and all(isinstance(r, list) and r
                        and all(isinstance(t, str) for t in r)
                        for r in rows)
                and any(t.strip() for r in rows for t in r)):
            return jsonify(ok=False, error="형식 오류 — 버튼이 하나 이상 있어야 합니다"), 400
        _layout_rows = [[t.strip() for t in r] for r in rows]
        try:
            with open(LAYOUT_FILE, "w") as f:
                json.dump({"rows": _layout_rows}, f, ensure_ascii=False)
        except Exception:
            pass
        node = _node_ref[0]
        if node:
            node._map_streak = 0   # 배치가 바뀌면 정합을 처음부터 다시
            node._dlog("[MAP] 배치 수정: " + " / ".join(" ".join(r) for r in _layout_rows))
    return jsonify(ok=True, rows=_layout_rows)

@app.route("/aim_trim", methods=["POST"])
def aim_trim():
    """영점 트림: {dx_cm, dy_cm} 누적 or {reset: true}. 모든 조작은 판단 로그에 기록."""
    data = request.json or {}
    if data.get("reset"):
        _aim_trim["x_cm"] = _aim_trim["y_cm"] = 0.0
    else:
        _aim_trim["x_cm"] = round(_aim_trim["x_cm"] + float(data.get("dx_cm", 0)), 2)
        _aim_trim["y_cm"] = round(_aim_trim["y_cm"] + float(data.get("dy_cm", 0)), 2)
    _save_aim_trim()
    node = _node_ref[0]
    if node:
        node._dlog(f"[TRIM] 영점 {'리셋' if data.get('reset') else '보정'} → "
                   f"누적 x{_aim_trim['x_cm']:+.1f}cm y{_aim_trim['y_cm']:+.1f}cm "
                   "(+x=오른쪽 +y=아래로 십자 이동)")
    return jsonify(ok=True, x_cm=_aim_trim["x_cm"], y_cm=_aim_trim["y_cm"])

@app.route("/select", methods=["POST"])
def select():
    text = request.json.get("text", "")
    with state_lock:
        _pl0 = state["place"]
        _fl0 = state.get("floor")
        _cf0 = state.get("floor_confirmed")
    # UI 만 막으면 POST /target 직접 호출이나 **열어 둔 옛 탭**이 통과한다.
    # 그래서 판정은 여기가 최종이다. 거부 사유는 반드시 로그로 — 조용한 거부 금지.
    _why = _target_block_reason(_pl0, _fl0, _cf0, text)
    if _why:
        _nd = _node_ref[0]
        if _nd:
            _nd._dlog(f"[TARGET] ⛔ '{text}' 선택 거부 — {_why} "
                      f"(장소={_pl0} 층={_fl0 or '미수신'}"
                      f"{'' if _cf0 else '·미확정'})")
        return jsonify(ok=False, error=_why)
    with state_lock:
        state["target_text"] = text
        state["phase"]       = "TRACK"
        state["centered"]    = False
        state["centered_ts"] = 0.0   # 이전 타겟의 CENTERED 관용 창 무효화
        state["press_ready"]  = False
        # X정렬 예산 = "타겟 시도당 16cm" — 이전 시도(특히 SEEK)가 먹은 예산 복구.
        # 예산 소진으로 자동 OFF됐던 경우엔 자동 재활성 (사용자가 끈 것은 존중)
        state["base_travel"] = 0.0
        if state.get("align_auto_off"):
            state["base_align"]     = True
            state["align_auto_off"] = False
            state["align_note"]     = "새 타겟 — X정렬 예산 리셋·자동 재활성"
    node = _node_ref[0]
    if node:
        node._roi_miss  = 0   # 새 타겟 → ROI 집중 추적 즉시 재개 가능
        node._croi_miss = 0   # 군집 추적도 리셋
        node._target_lock = None   # 위치 잠금도 새로 시작
        node._rot_count   = 0      # 수직 정렬 시도 횟수 리셋 (절대 상한 _rot_total 은 유지)
        node._rot_tilt_prev = None # 비교 기준도 버린다 — 새 타겟의 첫 회전은 '정체'로
        node._dlog(f"[TARGET] '{text}' 선택 — 탐색·정렬·접근 시작")
        # 인터락: 팔 고정(armleft)과의 트래젝토리 goal 선점 전쟁 방지 —
        # 타겟 작업 시작 시 대시보드에 자동 해제 요청 (꺼져 있으면 조용히 무시)
        def _stop_armleft():
            try:
                import urllib.request
                urllib.request.urlopen(urllib.request.Request(
                    "http://localhost:8080/armleft",
                    data=b'{"running": false}',
                    headers={"Content-Type": "application/json"},
                    method="POST"), timeout=1)
            except Exception:
                pass
        threading.Thread(target=_stop_armleft, daemon=True).start()
        if USE_HEIGHT_PRIOR:
            prior, _, _ = _lift_prior_for(_pl0)
            with state_lock:
                cur_lift = state["lift"]
            if cur_lift is not None and abs(cur_lift - prior) > 0.12:
                node._dlog(f"[PRIOR] 규정 높이 선이동: lift {cur_lift:.2f}→{prior:.2f}")
                node._send_goal(["joint_lift"], [prior])
        # 타겟이 정해지는 유일한 지점이다 — 여기서만 '어느 버튼인지'를 안다.
        # (_set_place 와 /scene 은 바로 앞에서 target_text 를 None 으로 비우므로
        #  그 두 곳에서는 행을 알 수 없고, 탐색 높이 LIFT_PRIOR_PANEL 이 맞다.)
        _lift_row_prior(node, _pl0, text)
    return jsonify(ok=True)

@app.route("/decisions")
def decisions():
    """판단 로그 전체를 일반 텍스트로 — 복사해서 공유하기 좋게."""
    with state_lock:
        txt = "\n".join(_DECISIONS)
    return Response(txt or "(로그 없음)", mimetype="text/plain; charset=utf-8")

@app.route("/fail.jpg")
def fail_snapshot():
    """가장 최근 '타겟 인식 실패' 순간의 OCR 입력 이미지 (디버그용)."""
    with state_lock:
        j = state.get("jpeg_fail")
    if j is None:
        blank = np.zeros((IMAGE_H, IMAGE_W, 3), dtype=np.uint8)
        cv2.putText(blank, "no failure captured yet", (150, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (150, 150, 150), 2)
        _, e = cv2.imencode(".jpg", blank)
        j = e.tobytes()
    return Response(j, mimetype="image/jpeg")

@app.route("/guard", methods=["POST"])
def guard_toggle():
    """라이다 가드 해제/복귀 (개발용). 재시작하면 항상 가드 ON으로 복귀."""
    with state_lock:
        state["guard_off"] = not state["guard_off"]
        off = state["guard_off"]
        state["align_note"] = ("⚠⚠ 라이다 가드 해제됨 — 장애물 확인 없이 이동함 (개발용)!"
                               if off else "라이다 가드 복귀")
    return jsonify(ok=True, guard_off=off)

@app.route("/base_align", methods=["POST"])
def base_align_toggle():
    """베이스 전후 X정렬 ON/OFF. 켤 때 누적 이동량 리셋."""
    with state_lock:
        state["base_align"] = not state["base_align"]
        on = state["base_align"]
        if on:
            state["base_travel"] = 0.0
            node = _node_ref[0]
            if node:
                node._rot_warned = False
            state["align_note"]  = "몸체 이동 허용 — 전후진·회전 모두 라이다 가드 하에 동작"
        else:
            state["align_note"]  = None
    return jsonify(ok=True, enabled=on)

def _set_place(pl, send_lift=True):
    """장소 모드 설정 (hall/cab). 바뀔 때만 타겟 해제 + lift 규정 높이 선이동.
    /place 토글과 여정 단계(①⑤ 자동 모드)가 공유하는 단일 경로.
    send_lift=False면 lift goal 생략 — 호출측이 자세 goal에 lift를 합쳐 보낼 때
    (goal을 따로 쏘면 단일-goal 서버가 앞의 것을 선점·유실시키므로).

    반환: lift 선이동 결과. None=시도 안 함(모드 그대로/생략/이미 그 높이),
    True=goal 전송됨, False=못 보냄. 지금까지 이 결과는 버려져서, lift가 안
    움직여도 화면엔 아무 표시가 없었다(모드만 바뀌고 팔은 그대로)."""
    with state_lock:
        if state["place"] == pl:
            return None
        state["place"] = pl
        state["target_text"] = None
        state["phase"]       = "SELECT"
        state["centered"]    = False
        state["press_ready"]  = False
    node = _node_ref[0]
    if node:
        node._dlog(f"[MODE] 장소: {'🛗 차내 (층 숫자)' if pl == 'cab' else '🏢 홀 (호출 ▲▼)'}")
        # 모드 전환 = 새 패널 앞에 섰다는 뜻 → lift를 실측 규정 높이로 선이동
        # (탐색 스캔이 0.5m 아래에서 헤매는 시간 절약; 타겟은 방금 해제돼 서보와 충돌 없음)
        prior, _pri_row, _pri_why = _lift_prior_for(pl)
        with state_lock:
            cur_lift = state["lift"]
        if send_lift and (cur_lift is None or abs(cur_lift - prior) > 0.03):
            node._dlog(f"[MODE] 규정 높이 선이동: lift "
                       f"{('%.2f' % cur_lift) if cur_lift is not None else '?'}→{prior:.3f}"
                       + (f" — {_pri_why}" if _pri_why else ""))
            sent = node._send_goal(["joint_lift"], [prior])
            if not sent:
                node._dlog("[MODE] ⛔ 규정 높이 선이동 실패 — lift 명령이 안 나갔다")
            return sent
        return None      # 생략(send_lift=False) 또는 이미 그 높이 — 시도 안 함
    # ROS 노드가 없으면 모드만 바뀌고 lift는 못 간다 — 시도했어야 하는데 못 간
    # 것이므로 False(=실패)다. None(=시도 안 함)으로 뭉뚱그리지 않는다.
    return False if send_lift else None

@app.route("/place", methods=["POST"])
def place_toggle():
    """장소 모드 토글: 홀(밖, 호출 ▲▼) ↔ 차내(안, 층 숫자). 전환 시 타겟 해제."""
    with state_lock:
        pl = "cab" if state["place"] == "hall" else "hall"
    lift_ok = _set_place(pl)
    # ok는 장소 토글의 성공 여부다 — 토글 자체는 진짜 성공했으니 뒤집지 않는다.
    # lift가 갔는지는 별개 사실이라 별개 필드로 알린다(전송성공≠동작완료:
    # lift_ok=True도 "goal을 보냈다"까지이고 "그 높이에 도달했다"는 아니다).
    return jsonify(ok=True, place=pl, lift_ok=lift_ok)

# ── 여정 단계 + 조종 패드 (리허설 티칭용) ──────────────────────
# 🔴 ④ 의 이름이 "탑승"이었는데, location.yaml 의 `엘리베이터 탑승지점` 과 같은 단어를
#    쓰면서 **완전히 다른 장소**를 가리켰다:
#      엘리베이터 탑승지점  = 복도 쪽 호출 지점 (yaw 168.4°)
#      ④ (이 씬)           = 엘베 **캐빈 안** 버튼 패널 앞 (scene_targets "3", yaw 75.19°)
#    사용자 3분류(탑승지점 / 문 앞 / 엘리베이터 안)에 맞춰 ④ 를 "엘리베이터 안" 으로
#    고쳤다. 표시·로그용 배열이고 어디서도 문자열로 비교하지 않는다(전수 확인) —
#    좌표·키·판정은 한 글자도 안 바꿨다.
SCENES = ["① 호출 press", "② 문앞 정렬", "③ 문 열림 대기",
          "④ 엘리베이터 안", "⑤ 층 press", "⑥ 하차"]
# 단계별 자동 안무 (2026-07-15 16:35 리허설 티칭값) — 단계 클릭 시 자동 재생.
# Esc로 중단 → 패드 보정 → 같은 단계 재클릭 시 잔여만 이어서 실행 (scene_acc 기준).
# ※ press 정렬이 매번 다른 위치에서 끝나므로(이번엔 X정렬 11.5cm) 몇 cm 보정은 정상.
SCENE_MOVES = {
    # 2026-09-04 갱신: 56.5 → 80.8. 56.5는 7/15 리허설 당시 자세 기준이라, 같은 날
    # location.yaml의 '엘리베이터 탑승지점'을 (-47.668,4.9445)→(-47.454,4.993)으로
    # 옮긴 뒤로는 낡은 값이 됐다. 새 호출지점에서 씬1 목표(-48.228,5.224)까지의
    # 실측 직선거리가 80.8cm다. 갱신 전에는 좌표 주행 클램프(±40cm)의 중심이
    # 24.3cm 치우쳐 있어서 위쪽 여유가 15.7cm뿐이었고, Nav2가 20cm만 못 미쳐 서면
    # 씬1이 통째로 거부됐다(로봇이 안 움직인다). 넓힌 게 아니라 중심을 맞춘 것이다.
    # ※ 나중에 호출지점을 또 옮기면 이 값도 같이 옮겨야 한다.
    # 🔴 2026-10-12 — **실측으로 교체.** 종전 값(80.8 / 185.0 / -186.0)은 좌표 두 점의
    #   **도상 직선거리**이거나 2026-07-15 리허설 티칭값이었다. 그런데 이 값들이 실제로 쓰이는
    #   자리는 **좌표 폐루프의 클램프 중심**이다 — 로봇이 좌표로 계산한 필요 이동량이 이 값에서
    #   ±40cm 를 벗어나면 **아무것도 안 움직인다**(측위가 틀렸을 때의 폭주 방지).
    #   그러니 중심이 실제 분포의 한가운데 있어야 예산이 양쪽으로 균등하다.
    #
    #   근거 — 로그가 매 주행 첫 스텝에 `잔여 전진 Ncm … 기준 Mcm` 을 남긴다. 그 N 의 전수
    #   (2026-09-04 티칭 교체 이후, 각 주행 1건씩):
    #       씬1 ② 문앞   n=9   중앙값  **70.0cm**  (66.0~75.7)   종전 80.8 → **-10.8cm 치우침**
    #       씬3 ④ 엘베 안 n=16  중앙값 **187.5cm** (176.3~225.6)  종전 185.0 → +2.5
    #       씬5 ⑥ 하차   n=4   중앙값 **-188.0cm**(-199.6~-185.5) 종전 -186.0 → -2.0
    #
    #   🔴 씬1 의 10.8cm 가 제일 크다. 좌표상 승차지점→문앞 직선거리는 80.8cm 가 맞지만,
    #   **Nav2 가 승차지점에 평균 10cm 못 미쳐 선다.** 그래서 실제로 남는 거리는 70cm 다.
    #   중심을 80.8 에 두면 위쪽 여유가 29cm 뿐이고 아래로는 50cm 가 남는 비대칭이 된다.
    #   🔴 ④ 와 ⑥ 은 **같은 두 점 사이인데** 185.0 / -186.0 으로 1cm 달랐다. 같은 값이어야
    #   한다 — 좌표상 187.8cm 이고 실측 중앙값도 187.5 / -188.0 으로 같은 자리다.
    #
    #   ⚠ 폭이 넓은 것(④ 176~226)은 **④ 가 미달로 끝나면 다음 주행 시작점이 달라지기** 때문이다.
    #     중앙값을 쓰는 이유가 그것이다. 평균은 그 꼬리에 끌린다.
    #   ⚠ 좌표 목표(`scene_targets.yaml`)를 옮기면 **이 값도 같이 옮겨야 한다.**
    1: [("fwd", 70.0), ("rot", -90.0)],   # ② 문앞: 실측 중앙값 70.0cm (n=9) → 우회전 90°
    3: [("fwd", 187.5)],                  # ④ 엘리베이터 안: 실측 중앙값 187.5cm (n=16)
    5: [("fwd", -187.5)],                 # ⑥ 하차: ④ 와 같은 두 점 사이 — 같은 크기로 맞춘다
}
# ※ SCENE_MOVES는 지우지 않는다. 좌표 목표를 쓸 때도 (a) 목표가 없을 때의 동작이고
#    (b) 좌표에서 계산한 잔여가 이 값에서 얼마나 벗어났는지 재는 클램프 기준이다.

# ── 씬별 좌표 목표 (map 프레임) ───────────────────────────────
# 하드코딩 거리 대신 '그 자리'로 가게 하는 폐루프용. 파일이 없거나 비면 기존 동작.
SCENE_TARGETS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                  "scene_targets.yaml")
# 🔴 안전 클램프 — 좌표 잔여가 티칭값에서 이만큼 넘게 벗어나면 '움직이지 않는다'.
# AMCL이 이 구간에서 27cm 틀린 실측이 있다. 틀린 측위로 폐루프를 걸면 로봇이
# 능동적으로 잘못된 방향으로 간다. 이 클램프가 그 폭주를 막는 유일한 장치다.
SCENE_CLAMP_FWD_CM  = 40.0
# ⚠ 회전 클램프는 3단 방식에서 기준이 바뀌었다. 예전에는 '티칭 회전값 대비 ±20°'
# 였는데, 3단 방식의 ①정렬은 목표점 방위로 도는 것이라 티칭값(-90°)과 비교할 대상이
# 아니다(씬1 실측 ①=-5°, 티칭 대비 85° 차이 → 옛 기준이면 항상 거부된다).
# 그래서 '한 번의 회전이 ±90°를 넘으면 거부'로 바꿨다. 전진안·후진안 중 작은 쪽을
# 고르므로 ①은 원리상 90°를 넘을 수 없고, 넘으면 계산 오류 신호다.
# 절대각으로는 완화지만(±20°→±90°), 3단 방식에서는 옛 기준이 성립하지 않는다.
SCENE_CLAMP_TURN_DEG = 90.0     # ①정렬에만 적용 (③는 클램프 없음 — 아래 사유)
# ③정렬(주행방향 → 목표자세)은 원리적 상한이 없다. 씬1이 이미 -80.1°라 ±90°면
# 출발점이 20cm만 어긋나도 거부된다. 그런데 거부 시점엔 ①②가 끝나 위치는 맞고
# 자세만 틀린 채로 서게 되고, 다음 씬의 방위 계산이 통째로 틀어진다.
# 안전장치가 아니라 고장 유발기라 ③에서는 검사를 아예 하지 않는다.
# 대신 이 각도를 넘으면 로그로만 알린다(실행은 계속).
SCENE_TURN_WARN_DEG = 100.0

# 씬별 ①정렬 회전 한계 (여기 없으면 위 SCENE_CLAMP_TURN_DEG). 지금은 씬5만 다르다.
# ⑥ 하차는 사람을 태운 채 187.8cm를 '후진'하는 유일한 구간이다 — 로봇도 사람도
# 뒤를 안 본다. 그런데 위 ±90°는 측위 가드가 아니라 부호·정규화 버그 탐지기다
# (전진안·후진안 중 작은 쪽을 고르므로 ①은 원리상 90°를 못 넘는다). 그래서 AMCL yaw
# 오차가 그대로 통과하고, 후진 거리만큼 증폭돼 횡오차가 된다:
#     yaw 오차 5° → 횡 16.4cm / 10° → 32.6cm / 20° → 64.2cm  (187.8cm 후진 기준)
# 주행 클램프(±40cm)는 거리만 보므로 이걸 못 잡는다.
# ⑥의 탈출 방향은 캐빈 벽에 물리적으로 구속돼 정상값이 ±10° 안쪽이다
# (2026-09-04 ④ 실제 종료 자세 기준 +2.8°, ④목표 기준 +7.5°).
# ±22° = 그 정상 범위의 두 배 남짓. 넘으면 횡오차가 70cm대로 가는 영역이다.
SCENE_CLAMP_TURN_DEG_BY_SCENE = {5: 22.0}

# ── ④ 캐빈 진입 전용: 물러나서 조준각을 눕힌다 (2026-11-02, 사용자 승인) ──────
#   문제: 조준각 = atan(횡 / 남은거리) 라 **가까워질수록 폭발한다.**
#         실측(2026-09-08) 전진 6.9cm · 횡 9.1cm → ①정렬 52.8°, ③까지 왕복 105.7°.
#   왜 위험한가: 뒤로 0.9m 뻗은 꼬리가 제자리 회전에서 호를 그린다. 지도 실측으로
#         캐빈은 좌 82.5cm · 우 70.0cm · 앞 72.5cm 다(all_with_cabin.pgm 레이캐스팅).
#             꼬리 횡이동 = 0.9·sin(θ) → θ > 51.1° 에서 **우측 벽선을 넘는다.**
#         즉 위 52.8° 는 벽을 긁는 각이었다. 회전으로는 애초에 풀리지 않는 문제다.
#   해법: 먼저 **현재 헤딩 그대로 뒤로** 물러난다(회전 0). 거리가 늘면 각이 눕는다.
#             15cm 물러남 → 52.8° → 22.6°, 꼬리 횡 71.7 → 34.5cm
#   왜 후진이 허용되는가: ⑥ 하차가 이미 같은 경로로 187.5cm 후진한다. 문이 열려 있는
#         동안 뒤는 비어 있다(지도상 4m+ 자유). 15cm 는 그보다 훨씬 작은 움직임이다.
#   🔴 안전장치 셋 — 하나라도 빼지 마라. 틀린 측위가 "뒤로 가라"고 시킬 수 있고,
#      그 뒤에는 **손잡이를 잡은 사람이 서 있다**(현재 음성 안내 없음):
#        · 누적 상한 RETREAT_MAX_TOTAL_CM — 씬 전체에서 이만큼까지만
#        · 횟수 상한 RETREAT_MAX_COUNT
#        · 씬 화이트리스트 — ④ 캐빈 진입에서만. ⑥은 이미 후진이고 ①③은 밖이다.
#   WARN 참가자 실험 전에는 **음성 안내를 반드시 붙일 것**(사용자와 합의: 지금은 보류).
SCENE_RETREAT_SCENES  = (3,)     # (4) 엘리베이터 안 진입만
RETREAT_WHEN_DIST_M   = 0.25     # 목표가 이보다 가까울 때만
RETREAT_WHEN_TURN_DEG = 30.0     # 그리고 조준각이 이보다 클 때만
RETREAT_CM            = 15.0     # 한 번에 물러나는 양
RETREAT_MAX_TOTAL_CM  = 30.0     # 씬 전체 누적 상한
RETREAT_MAX_COUNT     = 2        # 횟수 상한
# 🔴 2026-11-30 — **방향을 뒤에서 앞으로 뒤집었다** (사용자 결정).
#   사용자 사유: "후진을 하는 도중에 뒤에 선 사람이 문에 낄 수도 있을 거 같았어.
#   어차피 뒤를 보는 센서가 없으니까, 차라리 앞을 보고 맞추자."
#   ■ 왜 공짜인가 — 이 동작의 목적은 `조준각 = atan(횡/거리)` 를 눕히는 것이고,
#     거리를 늘리기만 하면 된다. **앞으로 15cm 가는 것과 뒤로 15cm 가는 것의
#     거리 증가량이 같다.** 조준각 효과가 동일하다.
#   ■ 무엇이 좋아지나 — 로봇이 문에 가장 가까워지는 지점이 달라진다.
#     종전(후진 준비): 목표 −30cm (두 번 물러나면). 실측 누적 —
#         11/05 18:05  178.8 → 163.3cm   11/13 13:14  177.3 → 161.8cm
#         11/30 10:57  196.3 → 181.2cm   (목표는 187.5cm)
#     이후(전진 준비): **목표 그 자체.** 목표를 문 쪽으로 지나치지 않는다.
#   ■ 뒤를 못 본다는 것이 근거의 핵심이다. 후방 여유 실측 129건 중 **62건이 정확히
#     0.27m** 이고 SELF_HIT_MIN=0.25 라 차단 유효 띠가 0.25~0.30m 다 — 벽인지 문인지
#     사람인지 가리지 못한다. 게다가 ④⑥ 은 리스 부여와 함께 guard_off=True 라
#     라이다 가드 자체가 꺼져 있다(그건 팔이 패널에 닿게 하려는 의도 설계다).
#     즉 후진 구간에는 사람 보호 장치가 0 이었다.
#   ■ 앞은 공간이 있다 — ④ 목표에서 앞 여유가 지도 레이캐스팅 72.5cm,
#     11/30 실측 `전방 여유 0.87m`. 30cm 를 써도 40cm 이상 남는다.
#   ⚠ 보정 레그는 여전히 후진이 된다(목표가 뒤에 있으므로 후진안이 뽑힌다). 다만
#     그 후진은 **목표에서 멈춘다** — 지나쳤다 되돌아오지 않는다. 그게 이 수정의 전부다.
#   ⚠ 로그 문구가 `물러남` → `나아감` 으로 바뀐다. 과거 로그를 grep 할 때 주의.
#   되돌리려면: 아래 _prep_residual 의 부호를 `-RETREAT_CM` 으로, 이름을 `물러남` 으로.
RETREAT_FWD_MARGIN_CM = 20.0     # 전진 준비 전에 요구하는 추가 앞 여유(cm).
                                 #   15+20 = 35cm 를 못 보면 하지 않는다. 후진에는
                                 #   이런 검사가 아예 없었다 — 앞은 재고 갈 수 있다.

# 좌표 경로가 '클램프 거부'로 멈췄을 때 하드코딩(SCENE_MOVES)으로 물러설 씬.
# ⑥ 하차뿐이다 — 여기서 안 움직이면 사람을 태운 채 엘리베이터 안에 서 있게 되고,
# 문이 닫혀 엘리베이터가 다시 움직이는 것이 좌표를 조금 벗어나는 것보다 나쁘다.
# ※ 폴백은 '클램프 거부'에만 한다. Esc·가드 정지·장애물·자세 조회 실패에는 폴백하지
#   않는다 — 그것들은 "가면 안 되는 이유"이지 "좌표를 못 믿을 이유"가 아니다.
#   장애물 앞에서 눈감고 187.5cm를 후진하는 것이야말로 최악이다.
# ※ 폴백해도 ok 는 False 다. 탈출은 했어도 목표 자세는 아니다.
SCENE_COORD_FALLBACK = {5}

# 3단 go-to-pose 반복 상한 — 수렴하면 그 전에 끝난다.
SCENE_MAX_ITERS = 4
# 반복이 '의미 있게' 줄이지 못하면 상한을 기다리지 않고 끊는다.
# 2026-09-09 씬3: 반복2·3·4 의 dist 가 0.097 → 0.104 → 0.071 이었다 — 3은 오히려
# 나빠졌고 4가 겨우 되돌렸는데 그 둘에 약 25초를 썼다.
# 기준을 '직전 대비 20% 이상 감소'로 잡은 이유: 한 반복은 ①정렬·②주행·③정렬을 다
# 돌아 10초 이상 걸린다. 그 값을 쓸 만한 개선이라면 남은 오차의 1/5 정도는 지워야
# 한다. 측위 잡음(수 cm)만으로도 ±10% 는 흔들리므로 그보다 위에 둬야 잡음을 개선으로
# 오인하지 않는다. 반복1→2 는 늘 허용한다(2회는 돌려 본다) — 반복1 은 조준 없이
# 시작하는 경우가 있어 한 번의 보정 기회는 줘야 한다.
SCENE_ITER_GAIN = 0.8

# 각 구간의 허용오차 — _scene_leg 가 이 값으로 수렴을 판정한다.
# 2026-09-08: 1.0 → 2.0. 1cm는 이 로봇이 한 스텝으로 도달할 수 없는 값이다 —
# 오늘 실기의 스텝별 '명령 vs odom이동' 실측 초과가 0.3~1.5cm였다. 1.0으로 두면
# 목표를 넘은 만큼 되돌리는 스텝이 계속 나가 SCENE_LEG_MAX_STEPS(30)를 갈아먹는다.
# 2.0 = 관측 최대 초과(1.5cm) + 여유. 종료 조건 POSE_DONE_M(5cm)의 2.5분의 1이라
# 횡오차 몫을 남겨 둔다(전진 2cm·횡 2cm면 dist 2.8cm < 5cm).
SCENE_TOL_FWD_CM  = 2.0
# ③정렬(최종 자세) 전용. 2026-09-04: 3.0 → 5.0. AMCL yaw 잡음이 실측 1.6°이고 회전
# 슬립까지 겹치면 3°는 빠듯하다. 문 감지는 전방 ±10°라 5°면 충분하다.
# ※ ①정렬은 이 값을 쓰지 않는다 — 아래 _aim_tol_deg 참고.
SCENE_TOL_ROT_DEG = 5.0

# ── ①정렬(목표점 방위) 전용 허용오차 — 거리에 따라 달라진다 ──────────────
# ①과 ③은 같은 '회전'이지만 잡음 특성과 실패 대가가 다르다.
#   ③ = 로봇 자기 yaw 를 맞추는 것. 남는 오차는 그냥 자세 오차다.
#   ① = 목표점 '방위'를 맞추는 것. 남는 오차 θ 는 이어지는 주행 d 에서
#        d·sin(θ) 만큼의 '횡오차'로 증폭된다. 그래서 먼 거리일수록 빡빡해야 한다.
# 고정 5.0°가 실제로 만든 일 (2026-09-08 확인):
#   ⑥ 시뮬 d=2.07m — 조준 오차 2.77°가 문턱보다 작아 ①이 한 스텝도 안 돌았고,
#                    그 2.77°가 그대로 10.0cm 횡오차가 됐다.
#   실기 씬④      — ①정렬 turn=+1.1°로 사실상 안 돌았고 잔여 횡 9.1cm.
# 그래서 '허용 횡오차'를 고정하고 각도로 환산한다: tol = atan(AIM_TOL_LAT_M / d).
# 다만 바닥이 필요하다 — ①정렬 잔여에는 목표 방위 잡음뿐 아니라 **로봇 자기 yaw
# 추정 잡음(실측 1.6°)이 거리와 무관하게 그대로 들어간다.** 그 아래로 조이면
# 잡음을 쫓아 제자리 왕복만 한다. 그래서 2.0°(1.6° + 여유)를 바닥으로 둔다.
# 가까울수록 느슨해지는 것은 의도한 것이다 — d 가 작으면 같은 각도가 만드는
# 횡오차도 작고, 반대로 방위 자체가 잡음에 지배당하기 때문이다.
AIM_TOL_LAT_M     = 0.03   # ①정렬이 허용하는 '이어지는 주행에서의 횡오차'
AIM_TOL_FLOOR_DEG = 2.0    # 바닥 — AMCL yaw 잡음 실측 1.6° + 여유


def _aim_tol_deg(dist_m):
    """①정렬 허용오차(°). 먼 거리일수록 빡빡, 가까울수록 느슨. 바닥 2.0°.

    d=2.07m → 2.0°(바닥) / d=0.86m → 2.0°(교차점) / d=0.15m → 11.3° / d=0.06m → 26.6°
    """
    if not dist_m or dist_m <= 0.0:
        return AIM_TOL_FLOOR_DEG
    return max(AIM_TOL_FLOOR_DEG, math.degrees(math.atan2(AIM_TOL_LAT_M, dist_m)))

# ───────── 종료 조건 (반드시 구간 허용오차보다 느슨해야 한다) ─────────
# 불변식: SCENE_TOL_* ≤ POSE_DONE_*.
# _scene_leg 가 SCENE_TOL_* 에서 "다 맞췄다"며 멈추므로, 종료 조건이 그보다 엄하면
# 완료가 원리적으로 불가능하다 — 정렬은 성공인데 로그만 '⚠ 미달'로 찍힌다.
# (2026-09-04에 회전 쪽이 실제로 뒤집혔다: 스텝 문턱만 3.0→5.0으로 올리고 종료
#  조건은 3.0으로 남겨 3~5°로 끝나면 미달로 보고됐다.)
# 그래서 값을 따로 적지 않고 구간 허용오차에서 파생시킨다 — 앞으로 어느 한쪽만
# 바뀌어도 이 관계가 깨지지 않는다. 앞의 상수(0.05m / 3.0°)가 원래 목표 정밀도이고,
# 구간 허용오차가 그보다 느슨해지면 느슨한 쪽을 따라간다.
# 지금 값: 거리 max(0.05, 0.01) = 0.05m — 오늘 기준 변화 없음(거리 쌍은 원래 정상)
#          자세 max(3.0, 5.0)    = 5.0°  — 3.0에서 완화(오늘 고친 것)
# 거리 0.05m 근거: 1cm는 AMCL로 도달 불가능해 불필요한 반복만 유발한다.
#                  Nav2의 xy_goal_tolerance도 0.05다.
POSE_DONE_M   = max(0.05, SCENE_TOL_FWD_CM / 100.0)
POSE_DONE_DEG = max(3.0,  SCENE_TOL_ROT_DEG)

# 남은 거리가 이 이하면 ①②를 건너뛰고 ③정렬만 한다.
# 2026-09-08: 0.20 → POSE_DONE_M 파생(= 0.05). 0.20은 사각지대를 만들었다 —
# 0.05 < dist < 0.20 구간에서 위치를 줄일 수단이 아예 없어 ③정렬만 반복하다
# '⚠ 미달'로 끝났다(오늘 실기: 씬② dist 0.150m·전진 -10.8cm·횡 +10.4cm,
#  씬④ dist 0.115m·전진 +6.9cm·횡 +9.1cm — 반복2~4가 6~8밀리초 만에 종료).
# 0.20의 원래 근거("가까우면 방위가 잡음에 지배당한다")는 유효하지만, 그 처방은
# ①②를 통째로 끄는 것이 아니라 ①정렬 문턱을 거리에 맞추는 것이다(_aim_tol_deg).
#
# 불변식: POSE_SKIP_M ≤ POSE_DONE_M. 그래서 값을 따로 적지 않고 파생시킨다.
# 깨지면 무슨 일이 나는지가 위 사각지대 그 자체다 — SKIP 이 DONE 보다 크면
# 그 사이 구간은 "종료도 못 하고 고치지도 못하는" 상태가 된다.
# 반대로 이보다 더 내려서도 안 된다: 최상단 종료가
# `dist <= POSE_DONE_M and |rot| <= POSE_DONE_DEG` 인 AND 라서, dist 3cm 여도 yaw 가
# 틀어져 있으면 종료하지 않고 이 검사로 내려온다. SKIP 이 0.02 면 그 3cm 오프셋에
# 대한 방위(잡음 지배)로 ①정렬이 크게 돈다 — 2026-09-04에 겪은 그 실패다.
# 같게 두면 그 구간이 ③정렬만 도는 정상 경로가 된다.
POSE_SKIP_M   = POSE_DONE_M

# ── ④ 캐빈 진입 전용: 합격을 **축별로** 본다 ─────────────────────────────────
# 🔴 2026-11-05 실기가 근거다. 종전 조건은 `dist = hypot(전진, 횡) ≤ 5cm` 인데
#   `조준각 = atan(횡 / 남은거리)` 라서 **전진 잔여가 0 에 가까우면 조준각이 폭발한다.**
#   그러면 물러남(RETREAT_WHEN_TURN_DEG=30°)이 발동해 거의 다 온 자세를 버린다.
#     504호 반복1: 전진 -0.2cm · 횡 +7.7cm · yaw -3.1°  →  조준각 88.9°
#       → 물러남 15cm → 반복3 ①정렬 +27.1° 과회전 → 과주행 227cm
#       → `⛔ 좌표 목표가 티칭값과 너무 다름 (계산 +3cm vs 기준 -39cm)` 실행 거부
#       → 로봇이 엉뚱한 자리 → 그리퍼 카메라가 패널을 못 봄
#       → ⑤ 에서 `'5'` 검출 **35프레임 0건** → 층 선택 실패
#   즉 ④ 에서 횡을 억지로 맞추려 한 것이 ⑤ 를 통째로 망쳤다.
# 🔴 핵심: **두 축의 비용이 다르다.**
#     전진 오차 — ⑤ 가 고칠 수 없다(앞뒤로 못 움직인다). 작아야 한다.
#     횡   오차 — ⑤ 의 X정렬이 고친다(예산 15cm). 8cm 는 충분히 메워진다.
#   같은 날 실측이 그걸 보여준다:
#     325호 ④ 횡 +3.7cm → ⑤ 가 `'3'` 을 찾았다(정렬은 예산 문제로 실패, 검출은 성공)
#     120호 ④ 횡 -1.5cm → ⑤ **정렬 완료 ✅ → 1층 눌렀다**
#     504호 ④ 횡 7.7cm 에서 억지 보정 → 위 연쇄 → 검출 0건
# ⚠ ④(씬 3)에만 적용한다. ②문앞·⑥하차는 뒤에 X정렬이 없어서 횡을 봐 줄 사람이 없다.
# 🔴 2026-11-06 정정 — **어제 이 두 상수의 축을 거꾸로 배정했다.**
#   어제 적은 근거: "전진은 ⑤ 가 못 고친다 / 횡은 ⑤ X정렬이 고친다". **둘 다 반대다.**
#   이 파일이 이미 못 박아 둔 기하:
#     · `BASE_X_SIGN = -1` 주석(위) — "[실측 확정 2026-07-08] 그리퍼가 로봇 오른쪽을
#       향함 → 화면 오른쪽(+ex) = 로봇 뒤쪽" ⇒ **패널은 로봇의 옆(오른쪽)에 있다.**
#     · `_do_nudge` 가 쏘는 것은 `msg.linear.x` — **X정렬은 전/후진이다.**
#     · `_scene_residual`: `fwd = 로봇 전후축` · `lat = 로봇 좌우축`
#   ⇒ **fwd = 벽을 따라가는 축 = ⑤ X정렬이 15cm 예산으로 고치는 바로 그 축**
#     **lat = 패널까지의 거리 축 = 베이스로 못 고치고 팔 신장만 흡수한다**
#        (티칭 자리 기준 패널까지 0.696m / 도달 상한 0.887m ⇒ 여유 19cm — scene_targets.yaml)
#
# 🔴 그리고 어제 값은 **교착을 만들었다**. 이 파일의 불변식 주석(위 POSE_DONE_* 참조):
#     "레그가 SCENE_TOL_* 에서 '다 맞췄다'며 멈추므로, 종료 조건이 그보다 엄하면
#      완료가 원리적으로 불가능하다" — 2026-09-04 에 회전 쪽에서 실제로 난 사고다.
#   어제 `CABIN_TOL_FWD_CM = 2.0` 은 `SCENE_TOL_FWD_CM = 2.0` 과 **같아 여유가 0** 이다.
#   더 나쁜 것: `dist <= POSE_SKIP_M(5cm)` 이면 루프가 ①정렬·②주행을 건너뛴다 —
#   **fwd 를 줄일 수 있는 유일한 레그다.** 즉 `2cm < |fwd| <= 5cm` 은 줄일 수단이
#   없는 영구 미달이고, 상위에서 `_rescue_hold` + 시각장애인에게 "엘리베이터에 다
#   타지 못했습니다" 로 끝난다. 어제 판정으로는 **예전에 합격이던 자세가 구조 모드**다.
CABIN_TOL_FWD_CM = 8.0    # ④ 전진(벽 따라) 허용 — ⑤ X정렬이 고친다(예산 15cm).
                          #   레그 문턱 SCENE_TOL_FWD_CM(2.0)의 4배 — 불변식 여유 확보.
CABIN_TOL_LAT_CM = 8.0    # ④ 횡(패널까지 거리) 허용 — 베이스로 못 고치고 팔이 흡수한다.
                          #   팔 여유 19cm 의 절반 아래로 묶는다. 종전 dist≤5cm 보다
                          #   느슨하지만, 그 5cm 는 두 축을 합친 값이었고 lat 단독
                          #   한계로 설계된 적이 없다. 19cm 예산이 실제 제약이다.


# ── ② 문앞 전용 종료 문턱 (2026-11-30, 실기 근거) ───────────────────────────
# 🔴 왜 ② 만 느슨한가 — 11/30 실기. 반복1 이 **전진 -1.2cm · 횡 -9.6cm · 회전 -0.2°**
#   (dist 9.67cm) 로 끝났다. 2026-09-09 3단 기준선(dist 10.0cm / yaw +2.4°)을 두 축
#   모두 이긴 자세다. 그런데 POSE_DONE_M(5cm) 에 걸려 반복2 가 열렸고, 남은 9.6cm 가
#   거의 전부 횡이라 조준각이 atan(9.6/1.2) ≈ 83° 로 폭발했다. 로봇은 84° 돌고 24°
#   되돌리고 12.8cm 후진한 끝에 10.8cm 로 **더 나빠져** 무진전 중단으로 끝났다.
# 🔴 5cm 가 애초에 도달 불가였다 — 그 시점 AMCL 1σ 는 σx 22.0cm · σy 13.1cm 다
#   (journey jsonl cov, 10:57:06). 11/18 Nav2 실패(3cm 목표 vs 1σ 17.8cm)와 **같은
#   범주의 오류**다. 3cm → 5cm 완화는 전혀 모자랐다.
# 왜 10cm 인가: 9/9 기준선이 10.0cm 이고, 그것을 이기는 것이 ② 의 합격선이다
#   (`_auto_front_nav2` 독스트링 "합격선"). 잣대보다 가는 목표를 다시 세우지 않는다.
# ⚠ ④⑥ 는 건드리지 않는다 — ④ 는 축별 판정(CABIN_TOL_*)이 따로 있고, ⑥ 은 뒤에
#   목적지 주행이 측위를 그대로 이어받아 기준이 다르다.
FRONT_DONE_M = 0.10

# ── 조준각 폭발 가드 (2026-11-30) ───────────────────────────────────────────
# `조준각 = atan(횡 / 남은거리)` 는 전진 잔여가 작아지면 폭발한다. 이 파일은 그것을
# 이미 알고 ④ 에만 처방(물러남 + 축별 판정)을 뒀고, ⑥ 은 ±22° 클램프로 **거부**한다
# (SCENE_CLAMP_TURN_DEG_BY_SCENE — 좌표경로 12회 중 10회가 그 거부였다).
# ② 에는 둘 다 없어서 **83° 가 그냥 실행됐다.** 거부(=폴백)가 아니라 **중단**으로
# 막는다 — ② 는 폴백이 없고(SCENE_COORD_FALLBACK={5}), 직전 반복이 이미 ③정렬을
# 마쳤으므로 그 자리에 서는 것이 "거의 다 온 자세"를 지키는 유일한 길이다.
SCENE_AIM_STOP_SCENES = (1,)    # ② 문앞만. ⑥ 은 기존 클램프가 담당한다
AIM_STOP_DIST_M       = 0.25    # 목표가 이보다 가까울 때만 — 먼 거리의 큰 회전은 정상이다
AIM_STOP_TURN_DEG     = 70.0    # 이보다 큰 ①정렬을 요구하면 그 반복을 열지 않는다
# 🔴 70° 는 **전수 실측으로 고른 값이다** (로그 51개, 씬1 ①정렬 17건).
#   처음 45° 로 뒀다가 회귀를 발견해 올렸다 — 48~62° 회전은 실제로 일을 한다:
#       +48.8° → dist 0.144 → 0.100    +50.5° → 0.124 → 0.114
#       +54.2° → 0.159 → 0.099         +62.1° → 0.130 → **0.024 완료**
#   반면 70° 를 넘으면 두 건 모두 자세를 버린다:
#       +80.5° → 0.165 → 0.120 이지만 **yaw -97.3°** (2026-09-04)
#       +82.9° → 0.097 → **0.108 악화** → 무진전 중단 (2026-11-30)
#   45° 로 뒀으면 위 +62.1° 성공을 막았을 것이다. 그래서 "큰 회전은 다 나쁘다"가
#   아니라 **"조준각이 폭발한 회전만 나쁘다"** 가 맞는 진술이다.
# 참고: FRONT_DONE_M(10cm)과 맞물려 동작한다 — 10cm 안쪽 건은 반복2 가 아예 열리지
#   않으므로, 이 가드가 실제로 쓰이는 구간은 dist 10~25cm 다.


def _pose_ok(n, dist, fwd_cm, lat_cm, rot_deg):
    """안무 합격 판정. 씬 3(④ 캐빈 진입)만 축별로 보고 나머지는 종전 dist 기준.

    yaw 는 두 경우 모두 본다 — 방향이 틀어지면 ⑤ 의 카메라가 패널을 비스듬히 본다.
    씬 3 의 두 축이 서로 다른 것을 뜻한다는 점은 위 CABIN_TOL_* 주석 참조 —
    fwd=벽 따라(⑤ 가 고침) / lat=패널까지 거리(팔이 흡수)."""
    if abs(rot_deg) > POSE_DONE_DEG:
        return False
    if n == 3:
        return abs(fwd_cm) <= CABIN_TOL_FWD_CM and abs(lat_cm) <= CABIN_TOL_LAT_CM
    if n == 1:
        return dist <= FRONT_DONE_M      # 근거: FRONT_DONE_M 주석
    return dist <= POSE_DONE_M
# 한 구간(_scene_leg 1회)에서 허용하는 최대 스텝. 진동 감지가 '개선 없을 때만'
# 세도록 바뀌어서, 아주 느리게 개선되는 경우 무한히 돌 여지가 생겼다 — 그 상한.
# 한 스텝이 최대 50cm/90°이므로 30회면 어떤 정상 구간보다 넉넉하다.
SCENE_LEG_MAX_STEPS = 30


def _load_scene_targets():
    """scene_targets.yaml → {"1": {x, y, yaw_deg}, ...}. 어떤 실패든 빈 dict.

    빈 dict = 좌표 목표 없음 = 기존 하드코딩 경로 그대로다. pyyaml이 없어도,
    파일이 없어도, 값이 깨져 있어도 앱이 죽지 않고 기존 동작으로 돌아간다.
    (button_layout.json 로드와 같은 방침 — 사전지식 파일은 있으면 쓰고 없으면 만다.)
    """
    try:
        import yaml
        with open(SCENE_TARGETS_FILE, encoding="utf-8") as f:
            doc = yaml.safe_load(f) or {}
        raw = doc.get("targets") or {}
        out = {}
        for k, v in raw.items():
            if not isinstance(v, dict):
                continue
            try:   # 한 항목이 깨져도 나머지는 살린다
                out[str(k)] = {"x": float(v["x"]), "y": float(v["y"]),
                               "yaw_deg": float(v["yaw_deg"])}
            except (KeyError, TypeError, ValueError):
                continue
        return out
    except Exception:
        return {}


_scene_targets = _load_scene_targets()


def _save_scene_targets(tgts) -> bool:
    """주석 헤더를 유지한 채 원자적으로 저장. 실패하면 False (조용히 성공하지 않는다)."""
    head = ("# 씬별 목표 자세 (map 프레임). 비어 있으면 기존 하드코딩(SCENE_MOVES) 동작.\n"
            "# 현장에서 POST /scene_teach {\"n\": 씬번호} 로 현재 자세를 저장한다.\n"
            "#\n"
            "# yaw_deg 규약: map 프레임 기준 도(°), -180~180. 쿼터니언이 아니다.\n"
            "#   yaw = atan2(2(wz+xy), 1-2(yy+zz)) 를 도로 바꾼 값.\n"
            "# 여기 값은 '목표 자세'일 뿐이고, 실제 이동량은 SCENE_MOVES 티칭값\n"
            "# ±40cm/±20° 클램프를 통과해야만 실행된다. 벗어나면 로봇은 움직이지 않는다.\n"
            "targets:\n")
    body = ""
    for k in sorted(tgts, key=lambda z: (len(z), z)):
        v = tgts[k]
        body += (f'  "{k}":\n'
                 f"    x: {v['x']:.3f}\n"
                 f"    y: {v['y']:.3f}\n"
                 f"    yaw_deg: {v['yaw_deg']:.1f}\n")
    if not body:
        body = "  {}\n"
    try:
        d = os.path.dirname(SCENE_TARGETS_FILE)
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".scene_targets_", suffix=".yaml")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(head + body)
        os.replace(tmp, SCENE_TARGETS_FILE)   # 원자적 교체 — 중간에 죽어도 반쪽 파일 없음
        return True
    except Exception:
        try:
            os.unlink(tmp)
        except Exception:
            pass
        return False


@app.route("/scene_teach", methods=["POST"])
def scene_teach():
    """현재 map 자세를 씬 n의 목표로 저장 (현장 티칭).

    TF를 못 뜨면 저장하지 않고 실패를 그대로 돌려준다 — 조용히 성공하지 않는다.
    """
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="node 없음"), 503
    if not _authority_ok():
        node._dlog("[TEACH] ⛔ 제어권 없음 — 목표 저장 거부")
        return jsonify(ok=False, error="제어권 없음 (대시보드에서 부여 필요)"), 409
    try:
        n = int((request.json or {}).get("n", -1))
    except (TypeError, ValueError):
        return jsonify(ok=False, error="씬 번호가 올바르지 않다"), 400
    if not (0 <= n < len(SCENES)):
        return jsonify(ok=False, error=f"씬 번호 범위 밖: {n}"), 400
    pose = node._map_pose()
    if pose is None:
        node._dlog(f"[TEACH] ⛔ 씬{n} — map→base_link TF 실패, 저장하지 않음 "
                   "(측위가 켜져 있는지 확인하라)")
        return jsonify(ok=False, error="map→base_link TF 실패 — 측위 확인 필요"), 409
    x, y, yaw_deg = pose
    tgt = {"x": x, "y": y, "yaw_deg": yaw_deg}
    merged = dict(_scene_targets)
    merged[str(n)] = tgt
    if not _save_scene_targets(merged):
        node._dlog(f"[TEACH] ⛔ 씬{n} — 파일 저장 실패, 목표 반영하지 않음")
        return jsonify(ok=False, error="scene_targets.yaml 저장 실패"), 500
    _scene_targets[str(n)] = tgt          # 파일이 실제로 써진 뒤에만 메모리 반영
    node._dlog(f"[TEACH] 씬{n} 목표 저장 (x={x:.3f}, y={y:.3f}, yaw={yaw_deg:.1f}°) "
               f"— {SCENES[n]}")
    return jsonify(ok=True, n=n, target=tgt)


# ───────── 자동 안무 실행 기록 (state["scene_result"]) ─────────
# /scene은 안무 스레드를 start한 뒤 즉시 ok를 돌려준다 — 그 ok는 "명령 접수"지
# "정렬 성공"이 아니다. 2026-09-04 실기에서 씬②가 yaw -97.3°로 끝났는데도 그
# 사실이 대시보드까지 못 올라갔다. 그래서 안무의 시작·종료·잔여를 여기에 남긴다.
_scene_run_seq = 0


def _scene_run_begin(n):
    """안무 시작 기록 — 실행중 표시 + 실행번호(seq) 발급.

    seq를 /scene 응답에 실어 보내면, 대시보드가 '내가 방금 시킨 그 회차'의 결과만
    읽는다. 없으면 직전 회차의 낡은 결과를 자기 것으로 오독한다.
    """
    global _scene_run_seq
    with state_lock:
        _scene_run_seq += 1
        seq = _scene_run_seq
        state["scene_result"] = {
            "seq": seq, "n": n, "running": True,
            "started": time.time(), "finished": None,
            "ok": None, "reason": None,
            "dist_m": None, "yaw_deg": None, "lat_cm": None, "fwd_cm": None,
            # 폴백 경로를 탔는지 / 그 폴백이 완주했는지. 대시보드가 ⑥ 하차에서
            # "구조 절차를 돌릴 상황인가"를 가르는 데 쓴다 — 폴백은 목표 자세가
            # 아니어도 엘리베이터에서는 나왔으므로 구조가 아니라 경고가 맞다.
            "fallback": False, "fallback_ok": None,
        }
    return seq


def _scene_run_end(seq, ok, reason, dist_m=None, yaw_deg=None,
                   lat_cm=None, fwd_cm=None, fallback=False, fallback_ok=None):
    """안무 종료 기록. 잔여값은 좌표 목표가 있는 경로에서만 채워진다(없으면 None).

    seq가 현재 회차와 다르면 무시한다 — 이전 회차 스레드가 늦게 끝나며 새 회차의
    기록을 덮어쓰는 것을 막는다(_run_scene_moves 는 이전 스레드를 최대 3초만 기다린다).
    dict를 통째로 바꿔 담는다 — /status 가 state를 얕은 복사로 읽어가므로,
    제자리 수정하면 절반만 갱신된 상태가 응답에 실릴 수 있다.
    """
    if seq is None:
        return
    with state_lock:
        r = state.get("scene_result")
        if not r or r.get("seq") != seq:
            return
        state["scene_result"] = dict(
            r, running=False, finished=time.time(), ok=bool(ok), reason=reason,
            dist_m=dist_m, yaw_deg=yaw_deg, lat_cm=lat_cm, fwd_cm=fwd_cm,
            fallback=bool(fallback), fallback_ok=fallback_ok)


@app.route("/scene", methods=["POST"])
def scene_set():
    """여정 단계 전환 — 이전 단계의 누적 이동량을 로그로 매듭짓고 카운터 리셋.
    성공 리허설의 [SCENE] 매듭 로그가 곧 시나리오 고정 거리의 티칭값이 된다."""
    _body = request.json or {}
    n = int(_body.get("n", 0))
    n = max(0, min(len(SCENES) - 1, n))
    # 대시보드가 알려주는 현재 층 — 승강장 버튼 높이를 층별로 고르는 데만 쓴다.
    # 엘베앱은 층을 스스로 알 길이 없어서 받아 둔다. 안 오면 기존 동작(0.94).
    _fl = _body.get("floor")
    if _fl is not None:
        with state_lock:
            state["floor"] = str(_fl)
            # 층 숫자만 믿지 않는다 — 확정 여부가 같이 와야 높이표를 쓸 수 있다.
            # 구버전 대시보드(키 없음)는 '잠정'으로 떨어진다: 모르면 추측 안 한다.
            state["floor_confirmed"] = bool(_body.get("floor_confirmed", False))
    # move=False → 단계만 전환하고 자동 안무는 띄우지 않는다. 다른 주체(Nav2)가
    # 이미 그 자리로 데려다 놨을 때 쓴다. 자세 전환(이동 자세·팔 수납)·누적 리셋·
    # 매듭 로그는 그대로 한다 — 단계 기록이 비면 나중에 로그를 읽을 수 없다.
    _do_move = bool(_body.get("move", True))
    node = _node_ref[0]
    with state_lock:
        prev = state.get("scene")
        acc  = dict(state.get("scene_acc") or {})
        _pok   = state.get("press_ok_ts") or 0   # 경고 판정용 — 덮어쓰기 전에 캡처
        _sts   = state.get("scene_ts") or 0
        _dopen = bool(state.get("door_open"))
        state["scene"] = n
        if prev != n:      # 같은 단계 재클릭 = 이어하기 → 누적 유지 (잔여만 재실행)
            state["scene_acc"] = {"fwd_cm": 0.0, "rot_deg": 0.0}
            state["scene_ts"]  = time.time()
            # 🔴 절대 누적도 **여기서** 0 으로 돌린다 (2026-11-06).
            #   BASE_TRAVEL_HARD_MAX(30cm)를 넣을 때 "리셋되지 않는다" 를 안전장치로
            #   여겼는데, 리셋 경로가 **한 줄도 없어서** 프로세스 생애 예산이 됐다.
            #   결과 셋 — 전부 어제 넣은 수정을 스스로 무력화한다:
            #     ① ① 호출(복도)에서 쓴 예산이 ⑤ 층선택(캐빈)의 예산을 먹는다.
            #        두 곳은 **다른 장소**인데 같은 30cm 를 나눠 쓴다.
            #     ② 두 번째 여정은 X정렬이 꺼진 채 시작한다 — /select 가 되살려도
            #        다음 틱에 하드맥스가 즉시 다시 끈다. 화면엔 "주차 위치를 옮겨야
            #        한다" 만 뜨는데 **옮겨도 안 풀린다**(앱 재시작만이 답).
            #     ③ _elev_align_with_retry 의 3회가 실질 2회가 된다 — 시도1·2 가
            #        15cm 씩 쓰면 시도3 은 첫 틱에 꺼진 채 45초를 서 있는 무동작이다.
            #   씬 전환은 **로봇이 다른 자리로 옮겨간 순간**이고, 그때가 "주차 위치
            #   기준"이 새로 서는 유일한 지점이다. 같은 씬 재클릭(이어하기)은 같은
            #   자리이므로 누적을 유지한다 — scene_acc 와 같은 규칙이다.
            state["base_travel_total"] = 0.0
            state["base_travel"]       = 0.0
            if node is not None:
                # 절대 회전 상한(ROT_ABS_MAX)도 **여기서만** 리셋한다 — 위 블록과 같은
                # 근거다. 씬 전환 = 로봇이 다른 자리로 옮겨간 순간 = 기울기 기준이 새로
                # 서는 유일한 지점. /select(타겟 변경)는 같은 자리이므로 리셋 안 한다.
                node._rot_total     = 0
                node._rot_tilt_prev = None
            if n == 2:                   # ③ 문대기: 닫힌 문 기준선 새로 측정
                state["door_base"]   = None
                state["door_open"]   = False
                state["door_streak"] = 0
    # 자동 안무 진행 중(_auto_busy)에 "같은 버튼"을 다시 누름 = 정지 토글.
    # → 안무만 중단하고 자세변경·재실행은 생략 (Esc와 별개로 버튼으로도 멈춤).
    #   이후 같은 버튼을 또 누르면 아래 일반 경로로 잔여부터 재개(기존 이어하기 유지).
    if node and prev == n and getattr(node, "_auto_busy", False):
        node._step_abort = True
        node._dlog(f"[SCENE] {SCENES[n]} — 같은 버튼 재클릭 → 자동 동작 정지 (다시 누르면 재개)")
        return jsonify(ok=True, scene=n, stopped=True)
    if node:
        if prev is not None and prev != n and (abs(acc.get("fwd_cm", 0)) > 0.5
                                               or abs(acc.get("rot_deg", 0)) > 1):
            node._dlog(f"[SCENE] {SCENES[prev]} 매듭 — 누적: "
                       f"전진 {acc['fwd_cm']:+.1f}cm · 회전 {acc['rot_deg']:+.0f}°")
        node._dlog(f"[SCENE] {SCENES[n]} " + ("재개" if prev == n else "시작"))
        # 조건 미충족 전진은 차단하지 않고 경고만 (금지 대신 경고 원칙 — 연습 환경 배려)
        if prev is not None and n > prev:
            if prev in (0, 4) and not (_pok > _sts):
                node._dlog(f"[SCENE] ⚠ {SCENES[prev]} press 미완료 상태로 진행")
            elif prev == 2 and n == 3 and not _dopen:
                node._dlog("[SCENE] ⚠ 문 열림 미감지 상태로 엘리베이터 안 진입 시작")
    # 단계별 자세 — 반드시 한 goal로 묶어 전송 (단일-goal 서버의 선점·유실 방지)
    _auth = _authority_ok()
    if node and not _auth:
        node._dlog("[SCENE] ⛔ 제어권 없음 — 자세 변경·자동 안무 생략 (단계 표시만 전환)")
    if n in (0, 4):
        # press 단계: 홀/차내 모드 + 그리퍼 전방(인식 자세) + 열기 + lift 규정 높이
        _set_place("hall" if n == 0 else "cab", send_lift=False)
        if node and _auth:
            # 이 goal 에 lift 가 함께 실려 나간다. 목표 버튼이 이미 정해져 있으면
            # 그 행 높이를 실어야 한다 — 일반 탐색 높이를 실으면 방금 나간 행별 PRIOR 를
            # 덮어써 버린다(2026-09-09 1층 1차 실패. _lift_prior_for 주석에 타임라인).
            prior, _pri_row, _pri_why = _lift_prior_for("hall" if n == 0 else "cab")
            # 어떤 근거로 그 높이를 골랐는지 항상 남긴다 — 층 추적값이 낡을 수 있어서
            # "왜 그 높이로 갔지"를 나중에 추적할 수 있어야 한다.
            node._dlog(f"[SCENE] 인식 자세 lift = {prior:.3f}"
                       + (f" — {_pri_why}" if _pri_why else ""))
            node._dlog("[SCENE] 인식 자세 — 그리퍼 닫고→손목 전방→그리퍼 열기 (충돌·과부하 방지)")
            # #1 과부하 방지: 손목 회전은 반드시 그리퍼 닫힌 채로. 몸통 근처에서 그리퍼가
            # 열린 채 회전하면 손가락이 몸통에 닿아 과부하 → 닫기→회전→열기로 순서 분리.
            if not node._move_joint_wait(GRIPPER_JOINT, GRIPPER_CLOSE_M, 1, 4.0):  # 1) 닫기 보장
                node._dlog("[SCENE] ⚠ 그리퍼 닫기 실패 — 이후 손목 회전 과부하 위험")
            if not node._move_joint_wait("joint_wrist_yaw", WRIST_YAW_DEFAULT, 2, 8.0):  # 2) 손목 전방(닫힌 채)
                node._dlog("[SCENE] ⚠ 손목 전방 회전 실패 — 인식 자세 미완성")
            # 🔴 높이를 **보내는 순간에 다시 계산한다.** 위 두 단계가 블로킹이라 최대
            #    12초(4+8)가 흐르고, 그 사이에 사용자가 타겟을 고를 수 있다.
            #    2026-09-10 실기 1층 실패:
            #        14:54:10.892 [SCENE] 인식 자세 — 그리퍼 닫고→손목 전방→...  (시작)
            #        14:54:13.508 [TARGET] '1' 선택
            #        14:54:13.515 [PRIOR] '1' = 2행 → lift 0.930→0.873
            #        14:54:13.524 -> joint_lift=0.873                    ← 행 높이
            #        14:54:13.804 -> ..., joint_lift=0.940               ← 이 goal 이 덮었다
            #    같은 로그의 두 번째 시도('4')는 자세 시퀀스가 없어 0.873 이 살았다(대조군).
            #    기존 규칙("lift 를 쏘는 모든 곳이 같은 함수로 높이를 구한다")은 맞았지만
            #    **답을 미리 캐싱하면** 그 규칙이 깨진다. 원인은 순서가 아니라 캐싱이었다.
            #    타겟이 아직 없으면 같은 값(탐색 높이)이 다시 나오므로 거동이 안 바뀐다.
            _p2, _pr2, _pw2 = _lift_prior_for("hall" if n == 0 else "cab")
            if abs(_p2 - prior) > 1e-9:
                node._dlog(f"[SCENE] 🔁 인식 자세 lift 재계산 {prior:.3f}→{_p2:.3f} "
                           f"— 자세 전환 중에 목표가 정해졌다 ({_pw2}). 시작 시점 값을 "
                           "그대로 실으면 방금 나간 행 높이를 덮어쓴다")
                prior = _p2
            if not node._send_goal(                                                # 3) 그리퍼 열기 + lift
                    ["joint_wrist_pitch", "joint_wrist_roll", GRIPPER_JOINT, "joint_lift"],
                    [WRIST_PITCH_DEFAULT, 0.0, GRIPPER_OPEN_M, prior]):
                node._dlog("[SCENE] ⚠ 그리퍼 열기·lift 전송 실패 — 인식 자세 미완성")
    else:
        # 이동 단계(②③④⑥): 타겟 강제 해제 — press 실패 경로는 타겟을 유지하므로,
        # 그 상태로 주행에 들어가면 서보/자동접근(phase TRACK 잔존)이 주행 중
        # 팔을 도로 뻗을 수 있음 (문틀 충돌 위험). 이동 단계 = 추적 종료가 원칙.
        with state_lock:
            if state["target_text"] is not None:
                state["target_text"] = None
                state["phase"]       = "SELECT"
                state["centered"]    = False
                state["press_ready"] = False
                if node:
                    _DECISIONS.append(f"{time.strftime('%H:%M:%S')} "
                                      f"[SCENE] 이동 단계 진입 — 타겟 자동 해제 (추적 종료)")
        # 이동 단계(②③④⑥): 팔 수납 + 그리퍼 안쪽 + 닫기 — 문틀·벽 충돌 방지
        if node and _auth:
            node._dlog("[SCENE] 이동 자세 — 그리퍼 먼저 닫고→팔 수납·손목 안쪽 (충돌·과부하 방지)")
            # #1 과부하 방지: 손목을 안쪽(WRIST_YAW_IN)으로 돌리기 전에 그리퍼를 먼저 닫는다.
            # 열린 채 안쪽으로 돌면 손가락이 몸통에 닿아 wrist_yaw 서보 과부하.
            if not node._move_joint_wait(GRIPPER_JOINT, GRIPPER_CLOSE_M, 1, 4.0):
                node._dlog("[SCENE] ⚠ 그리퍼 닫기 실패 — 이후 손목 안쪽 회전 과부하 위험")
            if not node._send_goal(
                    ["joint_wrist_pitch", "joint_wrist_yaw", "joint_wrist_roll", ARM_JOINT],
                    [WRIST_PITCH_DEFAULT, WRIST_YAW_IN, 0.0, ARM_EXT_MIN]):
                node._dlog("[SCENE] ⚠ 이동 자세(팔 수납·손목 안쪽) 전송 실패 — 충돌 위험")
    # 단계 전환 = 진행 중이던 자동 안무·수동 스텝 즉시 취소 (새 의도가 우선)
    if node:
        node._step_abort = True
    # 자동 안무 재생 (②④⑥): 티칭값 − 누적 = 잔여를 자동 실행
    # run_seq = 이번 안무의 실행번호. 안무를 실제로 띄웠을 때만 발급하므로,
    # 받는 쪽은 None이면 "기다릴 안무 없음(자세 전환만 한 씬)"으로 읽으면 된다.
    run_seq = None
    if node and n in SCENE_MOVES and not _do_move:
        node._dlog(f"[SCENE] {SCENES[n]} — 자동 안무 생략 (move=false: "
                   "다른 주체가 이미 이동시켰다). 단계 표시·누적 리셋만 한다")
    if node and n in SCENE_MOVES and _do_move:
        run_seq = _scene_run_begin(n)
        threading.Thread(target=node._run_scene_moves, args=(n, run_seq),
                         daemon=True).start()
    return jsonify(ok=True, scene=n, run_seq=run_seq)

@app.route("/step_move", methods=["POST"])
def step_move():
    """조종 패드 단발 스텝: {cm: ±n} 전/후진 또는 {deg: ±n} 좌(+)/우(−) 회전.
    ⇧1(몸체이동) 토글과 무관한 수동 전용 통로 — 사용자가 지켜보며 1스텝씩 명령.
    가드는 낮춰 적용(시작 여유 ≥ 이동량+5cm, 이동 중 26cm 비상정지), ⇧2로 해제 가능."""
    d = request.json or {}
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="node 없음"), 503
    cm  = float(d.get("cm", 0.0))
    deg = float(d.get("deg", 0.0))
    threading.Thread(target=node._manual_step, args=(cm, deg), daemon=True).start()
    return jsonify(ok=True)

@app.route("/step_stop", methods=["POST"])
def step_stop():
    """진행 중인 스텝·안무 중단 (Esc). `_step_abort` 를 세우는 것이 전부다.

    🔴 2026-11-18 — **누르기 시퀀스는 이 깃발을 읽지 않는다.** 그런데 종전에는
      무조건 `ok=True` 만 돌려줘서, 부르는 쪽이 "멈췄다"로 읽었다. 못 멈추는데
      성공으로 답하는 것은 이 저장소의 뿌리 B(실패가 전달되지 않는다) 그 자체다
      (2026-09-23 보류목록 1-A, 두 달째 그대로였다).
      · `_step_abort` 를 보는 곳: 안무 루프(`_run_scene_moves_inner`)·수동 스텝
      · 안 보는 곳: **누르기 시퀀스 1/6~6/6 전체** — 팔이 버튼으로 나가는 구간이다.
        거기서 실제로 듣는 것은 **런스톱뿐**이다.
      그래서 `pressing` 중이면 `stopped_press=False` 와 사유를 **같이** 돌려주고
      로그에도 남긴다. HTTP 는 200·ok=True 를 유지한다 — 깃발을 세우는 일 자체는
      성공했고, 여기를 409 로 바꾸면 `_elev_post` 가 None 을 돌려받아 대시보드의
      구조 경로가 "전송 실패"로 오독한다(그쪽이 더 나쁜 거짓말이다).
    """
    node = _node_ref[0]
    if node:
        node._step_abort = True
    with state_lock:
        _pressing = bool(state.get("pressing"))
        _pstat    = state.get("press_status")
    if _pressing and node:
        node._dlog("[STOP] ⚠ 누르기 진행 중 — /step_stop 은 이 구간을 멈추지 못한다 "
                   f"(현재: {_pstat}). 팔은 시퀀스가 끝나야 선다. "
                   "지금 즉시 세우려면 런스톱이다")
    return jsonify(ok=True, step_abort=True,
                   pressing=_pressing,
                   stopped_press=(not _pressing),
                   press_status=_pstat,
                   error=(None if not _pressing else
                          "누르기 시퀀스는 중단되지 않는다 — 런스톱만 듣는다"))

@app.route("/gripper", methods=["POST"])
def gripper_ctrl():
    """그리퍼 수동 열기/닫기 (테스트·튜닝용)."""
    do_open = bool((request.json or {}).get("open", True))
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, open=do_open, error="node 없음"), 503
    ok = node.set_gripper(GRIPPER_OPEN_M if do_open else GRIPPER_CLOSE_M)
    if not ok:
        return jsonify(ok=False, open=do_open, error="모션 명령 실패(액션서버 없음/고립 가능)")
    return jsonify(ok=True, open=do_open)

@app.route("/lift", methods=["POST"])
def lift_ctrl():
    """팔 높이(joint_lift) 수동 조정. /arm_ext와 같은 순서로 검사한다 —
    관문 먼저, 값 파싱은 그 뒤. 파싱이 앞에 있으면 제어권도 없는 요청의
    잘못된 값이 500을 내고, 프록시는 그걸 502로 덮어 원인이 사라진다."""
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="node 없음"), 503
    # 다른 이동 진입점과 같은 관문 — 여기만 빠져 있어서 제어권 없이도 팔이
    # 올라갔다. 리스를 안 쥔 쪽이 관절을 움직이면 소유자가 둘이 된다.
    if not _authority_ok():
        return jsonify(ok=False,
                       error="제어권 없음 — 대시보드(8080)에서 엘리베이터 제어권을 부여하세요"), 403
    try:
        pos = float((request.json or {}).get("lift"))
    except (TypeError, ValueError):
        # 본문이 없거나 lift가 없으면 float(None)이 TypeError를 낸다 — 예전엔
        # 이게 500으로 나가 프록시의 502에 가려졌다. 400으로 정직하게 말한다.
        return jsonify(ok=False, error="lift 값이 숫자가 아님"), 400
    if not math.isfinite(pos):
        # nan은 아래 클램프를 그대로 통과해 최대 높이가 된다. /arm_ext와 달리
        # 리프트에는 1회 이동 상한이 없어서 그대로 전 구간을 올라간다.
        return jsonify(ok=False, error="lift 값이 유한한 숫자가 아님(nan/inf)"), 400
    pos = max(0.15, min(1.10, pos))
    ok = node.set_lift(pos)
    if ok:
        # /arm_ext와 같은 표식 — 리프트도 3초짜리 궤적으로 팔뭉치를 옮긴다.
        # 여기만 열어두면 팔과 바퀴 동시 이동 구멍이 그대로 남는다.
        node._arm_cmd_ts = time.time()
    if not ok:
        return jsonify(ok=False, lift=pos, error="모션 명령 실패(액션서버 없음/고립 가능)")
    return jsonify(ok=True, lift=pos)

ARM_EXT_STEP_MAX = 0.05   # 한 번의 수동 명령으로 허용하는 최대 이동(m)
ARM_CMD_BLOCK_SEC = 2.5   # 팔 명령 후 베이스를 막는 시간(초) — 궤적 2초 + 여유
ARM_EXT_FRESH_SEC = 1.0   # 팔 현재값이 이보다 오래되면 상한을 못 믿는다

@app.route("/arm_ext", methods=["POST"])
def arm_ext_ctrl():
    """팔 뻗기(wrist_extension) 수동 조정 — 매핑용 근접 촬영.

    팔이 사람·패널 코앞에서 움직이므로 관문을 전부 지난 뒤에만 움직인다.
    한 번에 갈 수 있는 거리는 서버가 자른다 — 브라우저가 보낸 목표값을 그대로
    믿으면 슬라이더가 튀거나 오조작 한 번에 팔이 끝까지 나간다. 현재값을 아는
    쪽은 서버이므로 상한도 서버가 강제한다."""
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="node 없음"), 503
    if not _authority_ok():
        return jsonify(ok=False,
                       error="제어권 없음 — 대시보드(8080)에서 엘리베이터 제어권을 부여하세요"), 403
    with state_lock:
        pressing = state["pressing"]
        cur = state.get("arm_ext")
    if pressing:
        return jsonify(ok=False, error="누르기 진행 중 — 팔 수동조작 불가"), 409
    # 베이스와 상호배타: 자동 안무·정렬이 도는 중에 팔을 움직이면 두 명령이
    # 겹쳐 궤적이 선점되고, 무엇보다 사람이 예측할 수 없는 합성 동작이 된다.
    if getattr(node, "_step_busy", False) or getattr(node, "_nudging", False):
        return jsonify(ok=False, error="베이스 이동/정렬 진행 중 — 팔 수동조작 불가"), 409
    if cur is None:
        # 현재값을 모르면 한 걸음 상한을 강제할 수 없다 — 모르면 안 움직인다.
        return jsonify(ok=False, error="팔 위치 미수신(joint_states) — 상한을 강제할 수 없어 거부"), 409
    last = getattr(node, "_arm_ext_mono", None)
    if last is None or (time.monotonic() - last) > ARM_EXT_FRESH_SEC:
        # 값이 있어도 언제 잰 건지 모르면 없는 것과 같다. joint_states가 끊긴
        # 동안 얼어붙은 현재값으로 ±5cm를 재면 상한이 그대로 무력화된다.
        return jsonify(ok=False,
                       error="팔 위치가 오래됨(joint_states 끊김) — 상한을 강제할 수 없어 거부"), 409
    try:
        target = float((request.json or {}).get("arm_ext"))
    except (TypeError, ValueError):
        return jsonify(ok=False, error="arm_ext 값이 숫자가 아님"), 400
    if not math.isfinite(target):
        # nan/inf는 float()를 통과하고 min/max도 통과해 상한까지 그대로 간다.
        # 브라우저를 안 믿는다는 설계라면 여기서 걸러야 한다.
        return jsonify(ok=False, error="arm_ext 값이 유한한 숫자가 아님(nan/inf)"), 400
    target = max(ARM_EXT_MIN, min(ARM_EXT_MAX, target))     # 절대 안전범위
    capped = target
    if abs(target - cur) > ARM_EXT_STEP_MAX:                # 1회 이동 상한
        capped = cur + (ARM_EXT_STEP_MAX if target > cur else -ARM_EXT_STEP_MAX)
        capped = max(ARM_EXT_MIN, min(ARM_EXT_MAX, capped))
    node._dlog(f"[ARM] 수동 뻗기: {cur:.3f}→{capped:.3f}m"
               + (f" (요청 {target:.3f} — 1회 {ARM_EXT_STEP_MAX*100:.0f}cm 상한으로 자름)"
                  if capped != target else ""))
    # 비블로킹 전송(_move_joint_wait는 완료까지 최대 8초 붙잡아 UI가 굳는다).
    # 덤으로 _send_single_joint가 _last_motion_ts를 갱신하므로, 팔이 막 움직인
    # 직후의 스냅샷은 기존 정착 게이트에 그대로 걸린다(선명한 사진 + 낡은 좌표
    # 짝짓기 방지) — 따로 배선하지 않는다.
    ok = node._send_single_joint(ARM_JOINT, capped, duration_sec=2)
    if ok:
        # 베이스 배타용 전용 표식 — 전송은 즉시 돌아오지만 궤적은 몇 초 더 간다.
        # _last_motion_ts를 재사용하면 베이스가 자기 이동으로 자기를 막는다.
        node._arm_cmd_ts = time.time()
    if not ok:
        return jsonify(ok=False, arm_ext=capped, requested=target,
                       error="모션 명령 실패(액션서버 없음/고립 가능)")
    # ok는 "goal을 보냈다"까지지 "그 위치에 도달했다"가 아니다 — 실제 위치는
    # joint_states로 확인한다(전송성공≠완료).
    return jsonify(ok=True, arm_ext=capped, requested=target,
                   capped=(capped != target))

@app.route("/press", methods=["POST"])
def press():
    """누르기 시퀀스 — 사용자가 명시적으로 클릭할 때만 실행."""
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="노드 준비 안 됨")
    err = node.start_press()
    return jsonify(ok=(err is None), error=err)

@app.route("/rotate", methods=["POST"])
def rotate():
    """해당 카메라 화면을 시계방향 90° 회전 (누를 때마다 +90°)."""
    cam = (request.json or {}).get("cam", "gripper")
    key = "rot_body" if cam == "body" else "rot_grip"
    with state_lock:
        state[key] = (state[key] + 1) % 4
        val = state[key]
    return jsonify(ok=True, cam=cam, rot=val * 90)

@app.route("/reset", methods=["POST"])
def reset():
    """타겟 해제 — UI 의 같은 버튼 재클릭(토글) · Esc · ❌ 버튼이 모두 여기로 온다.

    🔴 **로그가 없었다.** 그래서 2026-09-10 15:08 에 "이미 찾아 둔 타겟과 잠금이
    어디서 사라졌는지"를 로그로 추적할 수 없었다 — 15:08:03 에 `[LOCK] 's' 잠금
    생성`까지 갔는데 15:08:10 의 씬 재개에서는 `목표=미정` 이었고, 그 사이를 설명하는
    줄이 한 줄도 없었다(타겟을 지우는 다른 경로 `_set_place`(장소 전환)·
    `_revoke_authority`·press 종료는 전부 로그를 남기거나 조건이 아니었다 ⇒ 남는 것은
    여기뿐이다). 상태를 버리는 곳은 반드시 그 사실을 남긴다.
    잠금(_target_lock)까지 같이 적는다 — 버린 것이 "고르기 전"인지 "이미 찾은 것"인지
    가 사후 분석에서 전혀 다른 이야기다.
    """
    node = _node_ref[0]
    with state_lock:
        _prev = state.get("target_text")
        _cent = bool(state.get("centered"))
        _rdy  = bool(state.get("press_ready"))
        state["target_text"] = None
        state["phase"]       = "SELECT"
        state["centered"]    = False
        state["press_ready"]  = False
    if node and _prev is not None:
        _lk = getattr(node, "_target_lock", None)
        node._dlog(f"[TARGET] ⏹ '{_prev}' 해제 (UI 재클릭·Esc·❌) — "
                   + ("잠금도 버린다" if _lk else "잠금 없었음")
                   + (" · 정조준 상태였다" if _cent else "")
                   + (" · 누르기 활성이었다" if _rdy else ""))
    return jsonify(ok=True)

LEASE_TTL = 6.0   # 리스 만료 임계값(초) — 대시보드 하트비트 주기(2s)의 3배 여유

def _revoke_authority(reason: str, expired: bool = False):
    """제어권 강제 회수(공통 경로) — 즉시 전면 정지 + 안전 복구(가드 ON).
    /authority 핸들러(대시보드 요청)와 워치독(리스 만료)이 이 함수 하나를 공유한다
    (중복 금지 — 회수 로직이 두 곳에 있으면 한쪽만 고치는 실수가 난다).
    state_lock은 RLock이지만 _dlog가 내부에서 다시 이 락을 잡으므로(L321-323 부근
    동결사건 주석) — publish/dlog는 반드시 락을 놓은 뒤 실행한다."""
    node = _node_ref[0]
    with state_lock:
        prev = bool(state.get("authority", False))
        state["authority"]     = False
        state["target_text"]   = None
        state["phase"]         = "SELECT"
        state["centered"]      = False
        state["press_ready"]   = False
        state["guard_off"]     = False   # 엘베 밖 = 충돌 보호 가드 다시 ON
        state["lease_expired"] = expired
    if node and prev:
        # 회수 쪽도 찍는다 — 한쪽만 있으면 '가려진 구간'의 길이를 못 잰다.
        node._dlog(f"[GUARD] guard_off=False (리스 회수: {reason}) — 라이다 가드 복원")
        node._step_abort = True                # 수동 스텝·자동 안무 즉시 탈출
        try:
            node._cmd_pub.publish(Twist())     # 바퀴 정지 (안전 최우선)
        except Exception:
            pass
        node._dlog(f"[AUTH] ⛔ 제어권 회수됨 ({reason}) — 모든 이동 중단·차단, 관찰만 가능")

def _lease_watchdog():
    """리스 deadman — 대시보드 하트비트(2s)가 끊기면 LEASE_TTL(6s) 후 엘베가 스스로
    권한을 내리고 가드를 복원한다. 순수 데몬 스레드(ROS 타이머 아님) — 감시자가
    ROS 스핀 스레드와 운명을 같이하면 정작 감시해야 할 상황(스핀 죽음)에서 같이
    죽는다. 만료 판정만 락 안에서, 회수 실행(_revoke_authority)은 락 밖에서."""
    while True:
        time.sleep(0.5)
        with state_lock:
            if not state.get("authority"):
                continue
            if time.monotonic() < state.get("lease_deadline", 0):
                continue
        _revoke_authority("리스 만료 — 대시보드 접촉 끊김", expired=True)

@app.route("/authority", methods=["GET", "POST"])
def authority_route():
    """이동 제어권 부여/회수 — 대시보드(8080)가 호출하는 주도권 관리 API.
    회수 시: 진행 중인 모든 이동 즉시 중단 + 바퀴 정지 + 타겟 해제."""
    if request.method == "GET":
        with state_lock:
            return jsonify(granted=bool(state.get("authority", False)))
    _abody  = request.json or {}
    granted = bool(_abody.get("granted", False))
    _why    = str(_abody.get("reason") or "")     # 대시보드가 실어 보내는 사유
    if not granted:
        _revoke_authority("대시보드" + (f": {_why}" if _why else ""))
        return jsonify(ok=True, granted=False)
    node = _node_ref[0]
    with state_lock:
        prev = bool(state.get("authority", False))
        # 엘베 모드 진입: 좁은 엘베에서 베이스 전후 이동이 필요하고, 라이다 가드가
        # 켜져있으면 벽/문을 장애물로 보고 이동을 막음 → 몸체이동 ON + 가드 OFF 자동.
        state["authority"]      = True
        state["base_align"]     = True
        state["guard_off"]      = True
        state["lease_deadline"] = time.monotonic() + LEASE_TTL  # 하트비트(재POST)마다 갱신
        state["lease_expired"]  = False
    if node and not prev:
        node._dlog("[AUTH] ✅ 제어권 부여됨 — 이동 가능 (몸체이동 ON + 가드 OFF 자동)")
        # guard_off 는 여기서 조용히 켜져 왔고, 그래서 사고 조사 때 "언제부터
        # 가려졌나"를 잴 수 없었다. 가리는 검사가 하나가 아니다 — _manual_trans
        # 사전검사·비상정지, _manual_rot·_nudge_rot 의 전방향 최소거리, _base_move·
        # _do_nudge 다섯 곳이다. 전이 때만 찍는다(하트비트마다 재POST 되므로).
        with state_lock:
            _sc = state.get("scene")
        node._dlog(f"[GUARD] guard_off=True 재설정 (리스 부여, 씬 {_sc}) — "
                   "라이다 가드 5곳이 가려진다"
                   + (f" · 사유: {_why}" if _why else ""))
    return jsonify(ok=True, granted=True)

@app.route("/wrist_forward", methods=["POST"])
def wrist_forward():
    """홈 포즈: 손목 전방 + 팔 완전 수납 — 반드시 '한 번의 목표'로 묶어 전송.
    (따로 보내면 컨트롤러가 이전 목표를 선점·취소해 마지막 것만 실행됨)"""
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="node 없음"), 503
    ok = node._send_goal(
        ["joint_wrist_pitch", "joint_wrist_yaw", "joint_wrist_roll", ARM_JOINT],
        [WRIST_PITCH_DEFAULT, WRIST_YAW_DEFAULT, 0.0, ARM_EXT_MIN])
    if not ok:
        return jsonify(ok=False, error="모션 명령 실패(액션서버 없음/고립 가능)")
    return jsonify(ok=True)

@app.route("/wrist_pitch", methods=["POST"])
def wrist_pitch():
    pitch = float(request.json.get("pitch", 0.0))
    pitch = max(-1.57, min(0.5, pitch))
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, pitch=pitch, error="node 없음"), 503
    ok = node.set_wrist_pitch(pitch)
    if not ok:
        return jsonify(ok=False, pitch=pitch, error="모션 명령 실패(액션서버 없음/고립 가능)")
    return jsonify(ok=True, pitch=pitch)

@app.route("/wrist_yaw", methods=["POST"])
def wrist_yaw():
    yaw = float(request.json.get("yaw", 0.0))
    yaw = max(-2.88, min(1.67, yaw))
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, yaw=yaw, error="node 없음"), 503
    ok = node.set_wrist_yaw(yaw)
    if not ok:
        return jsonify(ok=False, yaw=yaw, error="모션 명령 실패(액션서버 없음/고립 가능)")
    return jsonify(ok=True, yaw=yaw)

def _camera_info_dict(msg):
    if msg is None:
        return None
    return {"K": list(msg.k), "D": list(msg.d), "w": msg.width, "h": msg.height,
            "distortion_model": msg.distortion_model}

def _stamp_to_sec(stamp):
    return None if stamp is None else stamp.sec + stamp.nanosec * 1e-9

def _save_snapshot(node, out_dir, dash_payload):
    """VLM 매핑용 원본 프레임 저장 — daemon 스레드에서 실행(PNG16 인코딩 GIL이
    OCR 스레드를 막지 않게). 모르는 값은 0/단위행렬 대체 없이 null + missing[]."""
    missing = []
    try:
        os.makedirs(out_dir, exist_ok=True)

        grip_raw, grip_stamp = node._last_grip_raw, node._last_grip_stamp
        body_raw, body_stamp = node._last_body_raw, node._last_body_stamp
        with state_lock:
            rot_grip, rot_body = state["rot_grip"], state["rot_body"]
        with node._depth_lock:
            # 회전 전 센서 네이티브(#P6) — grip_raw·camera_info K와 같은 축이어야 픽셀→3D가 맞음
            depth_frame = node._last_grip_depth_native
            depth_stamp = node._depth_stamp
        grip_info, body_info = node._grip_color_info, node._body_color_info
        joint_msg = node._last_joint_state

        cameras = {"gripper": {}, "body": {}}

        if grip_raw is not None:
            cv2.imwrite(os.path.join(out_dir, "grip_color.jpg"), grip_raw, [cv2.IMWRITE_JPEG_QUALITY, 95])
            cameras["gripper"]["color"] = "grip_color.jpg"
        else:
            missing.append("grip_color")
            cameras["gripper"]["color"] = None
        cameras["gripper"]["color_stamp"] = _stamp_to_sec(grip_stamp)

        if depth_frame is not None:
            cv2.imwrite(os.path.join(out_dir, "grip_depth.png"), depth_frame)   # PNG16 — JPEG 금지
            cameras["gripper"]["depth"] = "grip_depth.png"
        else:
            missing.append("grip_depth")
            cameras["gripper"]["depth"] = None
        cameras["gripper"]["depth_stamp"] = _stamp_to_sec(depth_stamp)
        cameras["gripper"]["aligned"] = True   # 후보 토픽이 aligned_depth_to_color 고정
        cameras["gripper"]["color_info"] = _camera_info_dict(grip_info)
        if grip_info is None:
            missing.append("grip_color_info")
        cameras["gripper"]["frame_color"] = SNAPSHOT_FRAMES["grip_color"]
        cameras["gripper"]["orientation"] = "sensor_native"   # 회전 미적용 — camera_info K와 축 일치(#P6)

        if body_raw is not None:
            cv2.imwrite(os.path.join(out_dir, "body_color.jpg"), body_raw, [cv2.IMWRITE_JPEG_QUALITY, 95])
            cameras["body"]["color"] = "body_color.jpg"
        else:
            missing.append("body_color")
            cameras["body"]["color"] = None
        cameras["body"]["color_stamp"] = _stamp_to_sec(body_stamp)
        cameras["body"]["depth"] = None   # 몸체는 depth 미구독(#21 부하 방지) — 항상 없음
        missing.append("body_depth")
        cameras["body"]["color_info"] = _camera_info_dict(body_info)
        if body_info is None:
            missing.append("body_color_info")
        cameras["body"]["frame_color"] = SNAPSHOT_FRAMES["body_color"]
        cameras["body"]["orientation"] = "sensor_native"   # 회전 미적용 — camera_info K와 축 일치(#P6)

        joint_states = dict(zip(joint_msg.name, joint_msg.position)) if joint_msg is not None else None
        if joint_states is None:
            missing.append("joint_states")

        # ── on-demand TF: 이 요청만을 위해 생성 → 캐시 채울 시간 대기 → lookup → 파괴 ──
        import tf2_ros
        from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
        from rclpy.duration import Duration
        from rclpy.time import Time as RclpyTime

        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer, node)
        time.sleep(1.0)   # 0.5~1.0초 — TF 캐시가 찰 시간

        tf_out, tf_errors = {}, {}

        def _lu(target, source, key, attempts=3, retry_wait=0.3):
            # 실측: 리스너 생성 직후 static TF 캐시가 아직 안 찼으면 첫 lookup이
            # "frame does not exist"로 실패할 수 있음 — 짧게 재시도(그래도 안 되면
            # null+errors, 크래시나 전체 실패로 만들지 않음).
            last_err = None
            for i in range(attempts):
                try:
                    t = buffer.lookup_transform(target, source, RclpyTime(), timeout=Duration(seconds=1.0))
                    tr, rot = t.transform.translation, t.transform.rotation
                    tf_out[key] = {
                        "translation": {"x": tr.x, "y": tr.y, "z": tr.z},
                        "rotation": {"x": rot.x, "y": rot.y, "z": rot.z, "w": rot.w},
                    }
                    return
                except (LookupException, ConnectivityException, ExtrapolationException) as e:
                    last_err = e
                    if i < attempts - 1:
                        time.sleep(retry_wait)
            tf_out[key] = None
            tf_errors[key] = repr(last_err)
            missing.append(f"tf:{key}")

        _lu(SNAPSHOT_FRAMES["base"], SNAPSHOT_FRAMES["grip_color"], "base_link__grip_color")
        _lu(SNAPSHOT_FRAMES["base"], SNAPSHOT_FRAMES["body_color"], "base_link__body_color")
        _lu(SNAPSHOT_FRAMES["odom"], SNAPSHOT_FRAMES["base"], "odom__base_link")
        _lu(SNAPSHOT_FRAMES["map"], SNAPSHOT_FRAMES["base"], "map__base_link")   # 안 되면 null(실패 아님, 미측위일 뿐)
        tf_out["errors"] = tf_errors
        try:
            listener.unregister()
        except Exception:
            pass

        meta = {
            "label": dash_payload.get("label"),
            "primary_frame": SNAPSHOT_FRAMES["base"],
            "wall_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "dash_time": dash_payload.get("dash_time"),
            "floor": dash_payload.get("floor"),
            "battery": dash_payload.get("battery"),
            "amcl_pose": dash_payload.get("amcl_pose"),
            "localization_available": tf_out.get("map__base_link") is not None,
            "rot_grip": rot_grip, "rot_body": rot_body,   # 정보용 — 이미지는 sensor_native(회전 미적용)
            "joint_states": joint_states,
            "cameras": cameras,
            "tf": tf_out,
            "missing": sorted(set(missing)),
        }
        with open(os.path.join(out_dir, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)
        node._dlog(f"[SNAPSHOT] 저장 완료: {out_dir} missing={meta['missing']}")
    except Exception as e:
        node.get_logger().error(f"스냅샷 저장 실패: {e!r}")
        try:
            node._dlog(f"[SNAPSHOT] 저장 실패: {e!r}")
        except Exception:
            pass
    finally:
        node._snapshot_in_progress = False

@app.route("/snapshot", methods=["POST"])
def snapshot_route():
    """VLM 매핑용 원본 프레임 스냅샷 — 표시용 jpeg가 아니라 raw + camera_info + TF.
    게이트: 자동안무/베이스정렬/누르기 중이거나 이미 저장 중이면 거부(모션블러·시점불일치 방지)."""
    node = _node_ref[0]
    if node is None:
        return jsonify(ok=False, error="ROS 노드 미초기화"), 503
    if getattr(node, "_auto_busy", False) or getattr(node, "_nudging", False):
        return jsonify(ok=False, error="자동 안무/베이스 정렬 진행 중 — 스냅샷 불가"), 409
    with state_lock:
        pressing = state["pressing"]
    if pressing:
        return jsonify(ok=False, error="누르기 진행 중 — 스냅샷 불가"), 409
    if node._snapshot_in_progress:
        return jsonify(ok=False, error="이미 스냅샷 저장 중"), 409

    try:
        free = shutil.disk_usage(os.path.expanduser("~")).free
    except Exception as e:
        return jsonify(ok=False, error=f"디스크 확인 실패: {e!r}"), 500
    if free < 1 * 1024 ** 3:
        return jsonify(ok=False, error=f"디스크 여유 부족({free / 1e9:.2f}GB < 1GB) — 저장 거부"), 507

    data = request.json or {}
    label = "".join(c for c in str(data.get("label") or "snap") if c.isalnum() or c in "-_") or "snap"
    ts = time.strftime("%Y%m%dT%H%M%S")
    out_dir = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "snapshots", f"{ts}_{label}"))

    node._snapshot_in_progress = True
    threading.Thread(target=_save_snapshot, args=(node, out_dir, data), daemon=True).start()
    return jsonify(ok=True, dir=out_dir)

_node_ref = [None]

# ── ROS2 노드 ─────────────────────────────────────────────────────────
class ElevatorTracker(Node):
    def __init__(self):
        super().__init__("elevator_tracker")
        self.bridge         = CvBridge()
        self._processing    = False
        self._goal_done     = True
        self._goal_ok       = True   # 마지막 goal이 '수락'됐는지 — 거부/예외를 완료와 구분
        self._det_mem       = {}     # 탐지 기억 (라벨 → 마지막 박스/시각)

        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        # wrist_extension(팔 뻗기 합산값)은 /stretch/joint_states 에만 있음 (실측 확인)
        self.create_subscription(JointState, "/stretch/joint_states", self._on_joints, 10)

        # ── D405 depth (color 정렬) — 버튼까지 거리 측정용 (press 준비 0단계) ──
        # 로봇을 움직이지 않음. 화면에 거리 숫자만 표시.
        self._depth_frame = None   # 회전 보정된 uint16 배열 (mm)
        self._last_grip_depth_native = None   # 스냅샷용 — 회전 전(센서 네이티브, #P6)
        self._depth_lock  = threading.Lock()
        self._letterbox   = None   # (scale, off_x, off_y) — 표시↔원본 좌표 변환
        for t in GRIPPER_DEPTH_TOPICS:
            self.create_subscription(Image, t, self._on_depth, qos_profile_sensor_data)

        # 베이스 X정렬용: 라이다 + 바퀴 명령 (토글 ON일 때만 사용)
        self._scan    = None
        self._scan_ts = 0.0       # 마지막 /scan 수신 시각(monotonic) — 나이 판정용
        self._nudging = False
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self._cmd_pub = self.create_publisher(Twist, "/stretch/cmd_vel", 10)
        # 오도메트리 — _base_move 실이동 피드백용 (구독 누락으로 침묵 사망하던 버그 수정)
        self._odom_xy = None
        self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, "/is_runstopped", self._on_runstop, 10)

        self.action_client = ActionClient(
            self, FollowJointTrajectory,
            "/stretch_controller/follow_joint_trajectory"
        )
        # (비활성화) 시작 시 손목 자동 전방 회전 안 함 — 실행 즉시 아무것도 안 움직이게.
        # armleft가 손목 잡고 있을 때 main 켜면 손목이 확 도는 문제 방지. 손목 자세는
        # 사용자가 수동으로(손목 전방 버튼 / /wrist_forward) 지정.
        # self.create_timer(3.0, self._init_wrist_once)   # ← 되살리려면 주석 해제
        self._wrist_initialized = False

        # 두 카메라 동시 구독 (전환 없음)
        # gripper는 토픽 이름이 부팅마다 달라서 후보 전부 구독 (발행되는 쪽만 프레임 옴)
        for t in GRIPPER_TOPICS:
            self.create_subscription(Image, t, self._on_image, 10)
            self._dlog(f"gripper: {t}")
        self.create_subscription(Image, BODY_TOPIC, self._on_image_body,
                                 qos_profile_sensor_data)
        self._dlog(f"body   : {BODY_TOPIC}")

        # ── 스냅샷용 원본 프레임(리사이즈·레터박스 전) + camera_info ────────────
        # 표시용 jpeg(state["jpeg_frame*"])는 리사이즈·회전·레터박스가 들어가 VLM
        # 3D 매핑에 못 씀 — 여기 raw는 참조만 들고 있음(복사 아님).
        self._last_grip_raw = None
        self._last_grip_stamp = None
        self._last_body_raw = None
        self._last_body_stamp = None
        self._depth_stamp = None
        self._last_joint_state = None
        self._snapshot_in_progress = False
        self._grip_color_info = None
        self._body_color_info = None

        # ── 카메라 미수신 안전망 — "대기"로 표시돼 정상처럼 보이다 헛걸음시킨 사고 방지 ──
        self._boot_mono = time.monotonic()
        self._last_grip_frame_mono = None
        self._camera_missing_logged = False

        # ── 고립 관측(A5) — 드라이버 도달성 + body/depth 프레임 신선도 주기 샘플 ──
        # 판정은 전부 _obs_tick 안에서만 하고 /status는 이 캐시를 읽기만 한다.
        # 관측·표시 전용 — 여기서 재시작/리스/누르기 같은 행동은 하지 않는다.
        self._last_body_frame_mono = None
        self._last_depth_frame_mono = None
        self._obs_ticks = 0
        self._obs_nodes = None
        self._obs = {"driver": "unknown", "body": "unknown",
                     "depth": "unknown", "detail": "관측 시작 전"}
        self._obs_mono = None    # _obs를 마지막으로 갱신한 시각(신선도 판단용)
        self._arm_ext_mono = None   # state["arm_ext"]를 마지막으로 받은 시각
        self._arm_cmd_ts = 0.0      # 마지막 팔 수동 명령 전송 시각(베이스 배타용)
        # 관측 전용 신규 타이머 — 위(L1907)의 비활성 손목 초기화 타이머와 무관하며
        # 어떤 관절도 움직이지 않는다(server_is_ready·monotonic 차·캐시 기록뿐).
        self.create_timer(OBS_PERIOD, self._obs_tick)

        for t in GRIPPER_INFO_TOPICS:
            self.create_subscription(CameraInfo, t, self._on_grip_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, BODY_INFO_TOPIC, self._on_body_info,
                                 qos_profile_sensor_data)

        self._dlog("Ready — open http://localhost:5000")

    def _on_grip_info(self, msg):
        self._grip_color_info = msg

    def _on_body_info(self, msg):
        self._body_color_info = msg

    def _obs_tick(self):
        """고립 관측 샘플(A5) — 드라이버 액션서버 도달성 + body/depth 프레임 신선도.

        왜 주기 샘플인가: 지금까지 도달성 확인은 명령을 쏘는 순간에만 일어났다.
        그래서 아무 조작도 안 하는 동안 드라이버가 사라져도 화면은 멀쩡했고,
        누르기를 시켜본 뒤에야 알았다(8/31 무증상 실패).

        판정은 이 콜백 '한 곳'에서만 하고 /status는 결과 캐시를 읽기만 한다 —
        라우트 안에서 판정을 돌리면 폴링 빈도에 따라 판정 시점이 흔들린다.
        관측·표시 전용: 재시작·리스·누르기 등 어떤 행동도 하지 않는다.
        스핀 스레드에서 돌므로 값싼 호출만 쓴다(wait_for_server 같은 대기 금지)."""
        now = time.monotonic()
        booting = (now - self._boot_mono) <= OBS_BOOT_GRACE

        def fresh(last):
            # 미관측(기동 유예 중 아직 한 장도 못 받음)은 unknown — ok로 새면 안 된다.
            if last is None:
                return "unknown" if booting else "stale"
            return "ok" if (now - last) <= OBS_STALE_SEC else "stale"

        body  = fresh(self._last_body_frame_mono)
        depth = fresh(self._last_depth_frame_mono)

        # server_is_ready()는 이미 발견된 그래프를 즉시 조회만 한다(대기 없음).
        # _send_goal이 쓰는 바로 그 핸들이라, 여기 ok면 명령이 갈 상대가 있다는 뜻.
        # 단 "명령이 도달한다"까지이고 "관절이 실제로 움직였다"는 아니다.
        try:
            ready = self.action_client.server_is_ready()
        except Exception:
            ready = None
        if ready is None:
            driver = "unknown"
        elif ready:
            driver = "ok"
        else:
            driver = "unknown" if booting else "stale"   # 기동 직후는 DDS 발견 전일 뿐

        # 노드 수는 detail 문자열 재료로만 쓴다 — 판정·트리거로 승격하지 않는다
        # (대시보드 쪽이 자기고립되면 전부 0으로 보여 오탐이 되는 구조라 폐기한 방식).
        self._obs_ticks += 1
        if self._obs_ticks % OBS_NODES_EVERY == 1:
            try:
                self._obs_nodes = len(self.get_node_names())
            except Exception:
                self._obs_nodes = None

        def age(last):
            return "—" if last is None else f"{now - last:.1f}s"
        detail = (f"노드 {self._obs_nodes if self._obs_nodes is not None else '?'}개 · "
                  f"body {age(self._last_body_frame_mono)} · "
                  f"depth {age(self._last_depth_frame_mono)} · 한계 {OBS_STALE_SEC:.0f}s")

        prev = self._obs
        # 통째 교체(부분 수정 아님) — 읽는 쪽은 참조 하나만 잡으면 일관된 스냅샷이 된다.
        self._obs = {"driver": driver, "body": body, "depth": depth, "detail": detail}
        # 이 타이머는 executor에서 돈다 — 스핀이 굶으면 위 캐시가 얼어붙는데
        # /status는 캐시만 읽으므로 얼어붙은 ok가 정상처럼 나간다. 갱신 시각을
        # 남겨 읽는 쪽이 "언제 잰 값인지"로 걸러낼 수 있게 한다(판정은 안 한다).
        self._obs_mono = now

        # 전이할 때만 1회 로그(_camera_missing_check의 🚨 패턴) — 매 초 찍으면 로그가
        # 묻혀 정작 사고 때 안 보인다. state_lock은 잡지 않는다(_dlog는 디스크 I/O).
        for key, label in (("driver", "드라이버 액션서버"),
                           ("body", "body 카메라"), ("depth", "depth 프레임")):
            was, is_ = prev.get(key), self._obs[key]
            if was == is_:
                continue
            if is_ == "stale":
                self._dlog(f"🚨 {label} 관측 끊김 — {OBS_STALE_SEC:.0f}초 이상 "
                           f"무응답/무수신 (관측만 함, 자동복구 없음)")
            elif was == "stale" and is_ == "ok":
                self._dlog(f"✅ {label} 관측 복구")

    def _camera_missing_check(self) -> bool:
        """그리퍼 카메라 미수신 감지 — 기동 10초 유예 후, 프레임을 한 번도
        못 받았거나 5초 넘게 끊겼으면 True. "대기"로 속아 헛걸음시킨 사고(구독
        실패해도 정상처럼 보임) 재발 방지. 상태 전이(정상→미수신) 때만 1회 🚨
        로그(복구되면 리셋 — 재발 시 다시 경고, 스팸은 안 남)."""
        now = time.monotonic()
        if now - self._boot_mono <= 10.0:
            return False
        last = self._last_grip_frame_mono
        missing = (last is None) or (now - last > 5.0)
        if missing and not self._camera_missing_logged:
            self._camera_missing_logged = True
            self._dlog("🚨 카메라 미수신 — 엘베앱 재시작 필요 (그리퍼 0프레임)")
        elif not missing:
            self._camera_missing_logged = False
        return missing

    def _init_wrist_once(self):
        if self._wrist_initialized:
            return
        # 앱 재시작 직후엔 DDS가 드라이버 액션 서버를 아직 발견 못 했을 수 있음 —
        # 이번 틱은 건너뛰고 3초 타이머가 다시 부를 때 재시도 (발견 후에만 초기화)
        if not self.action_client.wait_for_server(timeout_sec=0.5):
            self._dlog("드라이버 액션 서버 대기 중… (3초 후 재시도)")
            return
        self._wrist_initialized = True
        # 손목만 전방으로. 그리퍼는 여기서 안 건드림 — armleft가 닫아둔 상태를 유지하고,
        # 시작 시 자동으로 열면 손목 회전과 겹쳐 충돌·과부하 위험. 그리퍼는 사용자가 수동으로.
        self._send_goal(
            ["joint_wrist_pitch", "joint_wrist_yaw", "joint_wrist_roll"],
            [WRIST_PITCH_DEFAULT, WRIST_YAW_DEFAULT, 0.0])
        self._dlog(
            f"Wrist initialized: pitch={WRIST_PITCH_DEFAULT}, yaw={WRIST_YAW_DEFAULT}, "
            "roll=0 (그리퍼는 수동)"
        )

    def _on_image_body(self, msg):
        """body(D435i) 프레임 — 모니터링용 표시만 (OCR/제어 없음)."""
        try:
            raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            # 스냅샷용 — 회전 적용 "전" 센서 네이티브(참조, 복사 아님). camera_info의 K는
            # 센서 원본 기준이라, 이미지도 원본이어야 픽셀↔K가 일치해 VLM 3D가 안 틀어짐
            # (회전 후 프레임을 저장하면 몸체는 rot_body 기본값 자체가 0이 아니라 상시 불일치).
            self._last_body_raw = raw
            self._last_body_stamp = msg.header.stamp
            # 프레임 "도착" 시각 — 신선도 판정에 header.stamp를 쓰면 발행측 시계·
            # 정지한 스탬프에 속는다. 도착 기준 monotonic만 쓴다(고립 관측용).
            self._last_body_frame_mono = time.monotonic()
            with state_lock:
                rot = state["rot_body"]
            raw = _rotate_steps(raw, rot)
            # 회전 후 비율 유지, 높이 480에 맞춤
            h, w = raw.shape[:2]
            frame = cv2.resize(raw, (max(1, int(w * IMAGE_H / h)), IMAGE_H))
            _, jpeg = cv2.imencode(".jpg", frame)
            with state_lock:
                state["jpeg_frame_body"] = jpeg.tobytes()
        except Exception as e:
            self.get_logger().warn(f"body 프레임 오류: {e}")

    # ── 베이스 전후 X정렬 (라이다 가드) ──────────────────────────────
    def _on_scan(self, msg):
        self._scan = msg
        # 🔴 순서 주의 — 메시지부터, 시각은 그 다음. 둘 사이에 끼어든 독자는
        #   "새 스캔 + 옛 시각" 을 보고 **늙었다**고 판정한다(= 이동 거부).
        #   반대 순서면 "옛 스캔 + 새 시각" 이 되어 늙은 값을 신선하다고 읽는다.
        self._scan_ts = time.monotonic()

    def _on_odom(self, msg):
        p_ = msg.pose.pose.position
        self._odom_xy = (p_.x, p_.y)
        q_ = msg.pose.pose.orientation
        # 쿼터니언 → yaw — 회전 스텝의 실회전량 피드백용 (시간 개루프 언더슛 해결)
        self._odom_yaw = float(np.arctan2(2.0 * (q_.w * q_.z + q_.x * q_.y),
                                          1.0 - 2.0 * (q_.y * q_.y + q_.z * q_.z)))

    def _clearance(self, direction: float, half_ang: float = GUARD_HALF_ANG):
        """이동 방향(+1 전진 / -1 후진) ±half_ang 섹터의 최소 장애물 거리(m).
        로봇 자기 몸(SELF_HIT_MIN 미만)은 무시. **모르면 None** — 세 가지다:
        스캔이 아직 없을 때, 스캔이 SCAN_STALE_MAX_S 보다 늙었을 때(라이다 멈춤),
        그리고 섹터의 유효 레이가 하나도 없을 때(전부 자기몸/무효).
        호출처는 전부 `None → 이동 거부` 다(4028·4039·5018·5054).
        기본 ±30°는 이동 가드용. 문 열림 감지는 ±10°로 좁혀 호출할 것 —
        30°는 0.95m에서 좌우 55cm씩 퍼져 문 옆 벽을 계속 잡는다."""
        s = self._scan
        # 늙은 스캔은 **없는 것으로 취급한다** — 근거는 SCAN_STALE_MAX_S 주석.
        if s is not None:
            _age = time.monotonic() - (self._scan_ts or 0.0)
            if _age > SCAN_STALE_MAX_S:
                if time.monotonic() - getattr(self, "_scan_stale_log_ts", 0.0) > 2.0:
                    self._scan_stale_log_ts = time.monotonic()
                    self._dlog(f"[SCAN] ⛔ /scan 이 {_age:.1f}초 전 값 "
                               f"(상한 {SCAN_STALE_MAX_S:.1f}초) — 앞·뒤 여유를 "
                               "'모름'으로 돌린다(이동 거부). 라이다가 "
                               "멈췄는지 확인하라")
                s = None
        if s is None:
            try:
                self._scan_note(direction, half_ang)   # 스캔 없음도 표본이다
            except Exception:
                pass
            return None
        r = np.asarray(s.ranges, dtype=float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        base_ang = (ang + LASER_YAW_OFFSET + np.pi) % (2 * np.pi) - np.pi
        target = 0.0 if direction > 0 else np.pi
        diff = np.abs((base_ang - target + np.pi) % (2 * np.pi) - np.pi)
        sector = diff < half_ang
        m = sector & np.isfinite(r) & (r > SELF_HIT_MIN)
        # 🔴 2026-11-12 — 유효 레이가 0개일 때 99.0(=3m 이상 뚫림)을 돌려주던 것을
        #   None(=모름)으로 바꿨다. **방향이 거꾸로였다**: m 이 비었다는 건 "그 방향
        #   전부가 25cm 안에 있다"는 뜻이고, 그건 가장 위험한 판독인데 모든 가드를
        #   통과시켰다(99.0 > 어떤 임계보다 큼). 사람 옆에서 움직이는 로봇이라
        #   모를 때의 기본값이 '전진'이면 안 된다.
        #   위험 0으로 바꿀 수 있던 근거: 로그 전수 6,750개 집계창에서 99.0 반환이
        #   **0회**였고(None 은 24개 창에서 1~4회), None 가드는 네 호출처에 이미
        #   다 있었다. 작동 중인 경로를 건드린 게 아니라 안 터진 지뢰를 뽑은 것이다.
        val = float(r[m].min()) if m.any() else None
        # 계측은 판정 뒤에, 그리고 판정에 절대 영향을 주지 않는다 — 여기서 예외가
        # 나도 반환값은 위에서 이미 정해졌고 아래 try가 삼킨다.
        try:
            self._scan_note(direction, half_ang, r, sector, val)
        except Exception:
            pass
        return val

    def _scan_note(self, direction, half_ang, r=None, sector=None, ret=None):
        """_clearance 한 번이 본 섹터의 구성을 세어 둔다. 판정에는 일절 영향 없음.

        왜 필요한가: 원시 ranges가 지금 어디에도 안 찍혀서 "레이가 왜 폐기되는지"를
        아무도 모른다. LaserScan 규격은 range_min 미만을 무효로 두는데, 드라이버에
        따라 그것을 inf가 아니라 0.0으로 싣는 구현이 있다 — 이 라이다가 실제로 뭘
        싣는지 모르는 채로는 "열린 공간(inf)"과 "센서가 못 봄(0.0/NaN)"을 구분할 수
        없고, 그 구분 없이 임계를 만지면 다음 판단이 전부 추측이 된다. 재고 나서 고친다.

        [새 결합 주의] 이 함수가 state_lock을 잡으므로, _clearance를 부르는
        비상정지 감시 경로에 락 획득이 새로 들어갔다. 지금은 아무도 이 락을 오래
        쥐지 않아 무해하다(디스크 I/O·publish는 전부 락 밖이라는 규율이 지켜져
        있다). 하지만 앞으로 누가 락 안에서 느린 일을 하면 그 지연이 이동 중
        감시 주기로 그대로 전파된다.

        _clearance는 이동 중 15Hz로 불리므로 매 호출 로그는 금지다 — 10초 창 집계만.
        문 감지(±10°)는 같은 함수를 쓰지만 다른 자다. 두 자를 섞으면 숫자가 무의미해져
        버킷을 나눈다."""
        key = ("전" if direction > 0 else "후") + ("(문)" if half_ang < GUARD_HALF_ANG else "")
        if r is None:
            # 스캔이 없던 호출은 '섹터 0개'가 아니라 '표본이 아님'이다. 합계에
            # 0을 더하면서 표본 수만 올리면 평균이 희석돼 "섹터가 절반으로
            # 줄었다" 같은 잘못된 결론이 나온다 — 따로 세고 나눗셈에서 뺀다.
            st = {"total": 0, "finite": 0, "valid": 0, "inf": 0, "nan": 0,
                  "zero": 0, "below_self": 0, "ret": None, "noscan": 1}
        else:
            rs  = r[sector]
            fin = np.isfinite(rs)
            # 버킷은 서로 배타로 센다 — valid + below_self + zero + inf + nan이
            # total과 맞아떨어져야 읽는 사람이 대조할 수 있다. (finite는 zero와
            # below_self를 포함하므로 로그에는 쓰지 않고 참고용으로만 남긴다.)
            st = {"total":      int(rs.size),
                  "finite":     int(np.count_nonzero(fin)),   # 포함관계 있음 — 로그엔 안 씀
                  "valid":      int(np.count_nonzero(fin & (rs > SELF_HIT_MIN))),
                  "inf":        int(np.count_nonzero(np.isinf(rs))),
                  "nan":        int(np.count_nonzero(np.isnan(rs))),
                  "zero":       int(np.count_nonzero(rs == 0.0)),
                  # 0.0(무효 표기 가능성)과 "가깝지만 진짜 반환"을 갈라 센다
                  "below_self": int(np.count_nonzero(fin & (rs > 0.0)
                                                     & (rs <= SELF_HIT_MIN))),
                  "ret":        ret,
                  "noscan":     0}
        st["dir"] = key
        st["half_ang"] = round(float(half_ang), 4)
        with state_lock:
            state["clearance_stat"] = st

        w = getattr(self, "_scan_win", None)
        if w is None:
            w = self._scan_win = {"t0": time.monotonic(), "b": {}}
        b = w["b"].setdefault(key, {"n": 0, "noscan": 0, "total": 0, "finite": 0,
                                    "valid": 0, "inf": 0, "nan": 0, "zero": 0,
                                    "below_self": 0, "r99": 0, "rnone": 0,
                                    "rself": 0})
        b["n"] += 1
        for k in ("noscan", "total", "finite", "valid", "inf", "nan", "zero", "below_self"):
            b[k] += st[k]
        if st["ret"] is None:
            b["rnone"] += 1
            # 🔴 None 의 뜻이 여럿이니(위 _clearance 주석) 로그에서 갈라 센다.
            #   늙은 스캔(SCAN_STALE_MAX_S 초과)은 noscan 칸으로 들어간다 —
            #   "라이다가 값을 안 준다"는 점에서 끊김과 대처가 같다.
            #   스캔 자체가 없는 것(라이다 끊김)과 섹터가 전부 자기몸인 것(로봇이 뭔가에
            #   바짝 붙음)은 **대처가 완전히 다르다**. 한 칸에 섞으면 다음 진단이 추측이 된다.
            if not st["noscan"]:
                b["rself"] += 1
        elif st["ret"] >= 99.0:
            b["r99"] += 1      # 더 이상 나오지 않아야 한다 — 나오면 누가 되돌린 것이다
        now = time.monotonic()
        if now - w["t0"] >= SCAN_LOG_PERIOD:
            # 새 창으로 먼저 교체하고, 순회는 스냅샷(list)으로 한다. 교체만으로는
            # 부족하다 — 이미 옛 dict 참조를 들고 setdefault 직전에 서 있던
            # 스레드는 못 막는다. list(...)는 GIL 안 단일 연산이라 그 경합에서
            # RuntimeError가 사라진다(카운트 lost update는 남지만 계측이라 허용).
            self._scan_win = {"t0": now, "b": {}}
            for k, v in list(w["b"].items()):
                d = v["n"] - v["noscan"]      # 무스캔은 평균의 분모에서 뺀다
                tail = (f" — 반환 99.0 {v['r99']}회 / None {v['rnone']}회"
                        f"(그중 섹터전부자기몸 {v['rself']}회)")
                if d <= 0:
                    self._dlog(f"[SCAN] {k} {v['n']}회 — 전부 무스캔(스캔 없음)" + tail)
                    continue
                self._dlog(f"[SCAN] {k} {v['n']}회(무스캔 {v['noscan']}) — "
                           f"섹터 {v['total'] / d:.0f}개: "
                           f"유효>{SELF_HIT_MIN}m {v['valid'] / d:.1f} · "
                           f"자기몸≤{SELF_HIT_MIN}m {v['below_self'] / d:.1f} · "
                           f"0.0 {v['zero'] / d:.1f} · inf {v['inf'] / d:.1f} · "
                           f"NaN {v['nan'] / d:.1f}" + tail)

    def _set_align_note(self, msg):
        with state_lock:
            state["align_note"] = msg
        self._dlog(f"[ALIGN] {msg}")

    def _base_move(self, move_m: float) -> bool:
        """가드 확인 후 베이스를 move_m(m)만큼 이동 (블로킹, 이동 중 감시).
        press 근접 재정렬 등 통제된 문맥에서 직접 호출용. 성공 여부 반환."""
        self._last_motion_ts = time.time()   # [A안] 이동 발생 기록
        direction = 1.0 if move_m > 0 else -1.0
        with state_lock:
            guard_off = state["guard_off"]
            if not state["base_align"] or not state.get("authority", False):
                return False   # 몸체이동 OFF 또는 제어권 없음 — 바퀴 절대 금지
        if not guard_off:
            c = self._clearance(direction)
            # 이동량 비례 가드: 이동 후에도 CLEAR_MARGIN 이격이 남으면 허용
            if c is None or c < abs(move_m) + CLEAR_MARGIN:
                # 🔴 2026-11-12 — 종전에는 **말 없이** False 만 돌려줬다. 호출처 둘 중
                #   7388 은 보고하지만 7245 는 반환값을 버려서, 거부가 아무 흔적도 남기지
                #   않고 시퀀스가 '이동했다'는 듯이 이어졌다(뿌리 A·B). 제어 흐름은
                #   건드리지 않고 **거부 사실만 보이게** 한다 — 로그와 UI 에 남으면
                #   다음 실패를 로그로 설명할 수 있다.
                self._set_align_note(
                    f"{'전방' if direction > 0 else '후방'} 여유 "
                    f"{'확인 불가' if c is None else f'{c:.2f}m'} — "
                    f"이동 {abs(move_m)*100:.1f}cm 거부 "
                    f"(필요 {(abs(move_m)+CLEAR_MARGIN)*100:.0f}cm)")
                return False
        # 오도메트리 피드백: 실제 이동 거리를 재면서 목표 도달 시 정지
        # (시간 제어는 정지마찰 때문에 5mm 명령→2mm 실주행 같은 언더슈트 발생 — 실측)
        start_xy = self._odom_xy
        msg = Twist(); msg.linear.x = direction * BASE_SPEED
        t0 = time.time()
        timeout = abs(move_m) / BASE_SPEED * 3.0 + 1.0
        while time.time() - t0 < timeout:
            if not guard_off:
                c = self._clearance(direction)
                if c is not None and c < CLEAR_MARGIN:   # 이동 중 최소 이격 침범 → 즉시 정지
                    self._cmd_pub.publish(Twist())
                    return False
            if start_xy is not None and self._odom_xy is not None:
                dx_ = self._odom_xy[0] - start_xy[0]
                dy_ = self._odom_xy[1] - start_xy[1]
                if (dx_ * dx_ + dy_ * dy_) ** 0.5 >= abs(move_m):
                    break   # 실거리 도달 → 정지
            elif time.time() - t0 > abs(move_m) / BASE_SPEED:
                break       # 오도메트리 없으면 시간 기준 폴백
            self._cmd_pub.publish(msg)
            time.sleep(1 / 15)
        self._cmd_pub.publish(Twist())
        return True

    def _rotate_seq(self, ang_rad: float):
        """[원자적] 팔 후퇴 → 회전. 실행 중 _nudging으로 접근/이동 차단 —
        후퇴와 회전 사이에 접근이 팔을 도로 뻗던 무한 루프 방지."""
        self._nudging = True
        try:
            with state_lock:
                _ext = state["arm_ext"]
            if _ext is not None and _ext > 0.02:
                self._dlog("[ROTATE] 회전 전 팔 후퇴")
                self._move_joint_wait(ARM_JOINT, ARM_EXT_MIN, 2, 8.0)
            if self._rotate_base(ang_rad):
                # 🔴 회전 성공 → 횡정렬 예산 리셋 (위 BASE_TRAVEL_HARD_MAX 주석).
                #   회전이 '횡' 의 기준축을 돌렸으므로 회전 전 누적은 같은 축의 양이
                #   아니다. 절대 누적(base_travel_total)은 **그대로 둔다.**
                with state_lock:
                    _was = state["base_travel"]
                    state["base_travel"] = 0.0
                    _tot = state["base_travel_total"]
                if _was > 0.001:
                    self._dlog(f"[ALIGN] 회전으로 X정렬 예산 리셋 "
                               f"{_was*100:.1f}cm → 0 (절대 누적 {_tot*100:.1f}cm / "
                               f"상한 {BASE_TRAVEL_HARD_MAX*100:.0f}cm)")
        finally:
            self._nudging = False

    def _rotate_base(self, ang_rad: float) -> bool:
        """제자리 회전으로 벽과 수직 맞추기. ang>0 = 반시계. 1회 최대 ±15°.
        가드: 주변 30cm 내 장애물이 있으면 회전 거부 (회전 반경 안전)."""
        ang_rad = max(-0.26, min(0.26, ang_rad))
        self._last_motion_ts = time.time()   # [A안] 이동 발생 기록
        with state_lock:
            guard_off = state["guard_off"]
            if not state["base_align"] or not state.get("authority", False):
                return False   # 몸체이동 OFF 또는 제어권 없음 — 회전도 금지
        if not guard_off:
            s = self._scan
            if s is not None:
                r = np.asarray(s.ranges, dtype=float)
                m = np.isfinite(r) & (r > SELF_HIT_MIN)
                if m.any() and float(r[m].min()) < 0.30:
                    self._set_align_note("⚠ 주변 30cm 내 장애물 — 회전 보류")
                    return False
        self._nudging = True   # 회전 중 전후진 겹침 방지
        try:
            wz  = 0.25 if ang_rad > 0 else -0.25
            dur = abs(ang_rad) / 0.25
            msg = Twist(); msg.angular.z = wz
            t0 = time.time()
            while time.time() - t0 < dur:
                self._cmd_pub.publish(msg)
                time.sleep(1 / 15)
            self._cmd_pub.publish(Twist())
            return True
        finally:
            self._nudging = False

    # ── 조종 패드 수동 스텝 (여정 티칭용) ──────────────────────
    def _manual_step(self, cm, deg):
        """단발 스텝 (별도 스레드). base_align(⇧1)과 무관한 수동 전용 통로 —
        클릭 1번 = 정해진 양 1번이라 마스터 스위치를 요구할 이유가 없음.
        가드는 낮춰 적용: 시작 여유 ≥ 이동량+5cm, 이동 중 26cm 침범 시 비상정지.
        (라이다가 25cm 미만 레이는 자기 몸으로 보고 버리므로 26cm이 측정 바닥.)
        guard_off(⇧2)면 생략. 결과는 [MOVE] 로그 + scene_acc 누적 = 티칭 기록."""
        if not _authority_ok():
            self._dlog("[MOVE] ⛔ 제어권 없음 — 대시보드에서 엘리베이터 제어권을 부여하세요")
            return
        if getattr(self, "_step_busy", False):
            self._dlog("[MOVE] 이미 이동 중 — 무시 (멈추려면 Esc)")
            return
        with state_lock:
            pressing_now = state.get("pressing")
            guard_off = state["guard_off"]
        if pressing_now:
            self._dlog("[MOVE] press 진행 중 — 스텝 거부")
            return
        # 팔 수동 명령은 비블로킹이라 응답이 돌아온 뒤에도 궤적이 몇 초 더 간다.
        # 그 창에 바퀴가 움직이면 이 기능이 막으려던 합성 동작(팔+베이스 동시)이
        # 그대로 난다. duration_sec=2 궤적을 덮도록 2.5초 잡는다.
        if time.time() - getattr(self, "_arm_cmd_ts", 0.0) < ARM_CMD_BLOCK_SEC:
            self._dlog("[MOVE] 팔 수동 이동 중 — 스텝 거부 (팔과 바퀴 동시 이동 금지)")
            return
        self._step_busy  = True
        self._step_abort = False
        self._nudging    = True     # 자동 서보·접근과 바퀴 명령 겹침 방지
        try:
            if abs(deg) >= 1.0:
                self._manual_rot(deg, guard_off)
            elif abs(cm) >= 0.5:
                self._manual_trans(cm, guard_off)
        finally:
            self._nudging   = False
            self._step_busy = False

    def _manual_trans(self, cm, guard_off):
        move_m = max(-0.5, min(0.5, cm / 100.0))
        direction = 1.0 if move_m > 0 else -1.0
        lbl  = "전진" if direction > 0 else "후진"
        side = "전방" if direction > 0 else "후방"
        # 긴 직진(≥30cm, 탑승·하차 안무)은 증속 — 문에 걸리는 것 방지
        spd = BOARD_SPEED if abs(move_m) >= 0.30 else MANUAL_SPEED
        c0 = self._clearance(direction)
        if not guard_off and (c0 is None or c0 < abs(move_m) + 0.05):
            self._dlog(f"[MOVE] {lbl} {abs(move_m)*100:.0f}cm 거부 — {side} 여유 "
                       f"{'측정불가' if c0 is None else '%.2fm' % c0} < 이동+5cm")
            return
        # 계측 전용: 좁은섹터(±10°) 여유. 위 c0(±30°)는 가드용이라 그대로 두고 나란히 잰다.
        # ±30°는 0.95m에서 좌우 55cm씩 퍼져 옆 벽을 잡으므로 이동량 계기로 못 쓴다
        # (그걸로 오판한 적이 있다). ±10°는 거의 1D 거리라 odom·map과 독립인 지상진실이
        # 되고, 이동 전후 차이가 곧 '실제로 얼마나 갔나'다. 특히 ④엘리베이터 안은 정면에 캐빈
        # 뒷벽이 있어 최적 조건이다.
        # 위치: 주행 루프 '밖'이다 — 루프 안에 넣으면 15Hz 감시 주기에 영향을 준다.
        n0 = self._clearance(direction, half_ang=NARROW_HALF_ANG)
        self._last_motion_ts = time.time()
        start_xy = self._odom_xy
        msg = Twist(); msg.linear.x = direction * spd
        t0 = time.time()
        timeout = abs(move_m) / spd * 3.0 + 1.0
        stopped = None
        while time.time() - t0 < timeout:
            if getattr(self, "_step_abort", False):
                stopped = "사용자 정지"; break
            if not guard_off:
                c = self._clearance(direction)
                if c is not None and c < 0.26:
                    stopped = f"비상정지 {c:.2f}m"; break
            if start_xy is not None and self._odom_xy is not None:
                dx_ = self._odom_xy[0] - start_xy[0]
                dy_ = self._odom_xy[1] - start_xy[1]
                if (dx_*dx_ + dy_*dy_) ** 0.5 >= abs(move_m):
                    break
            elif time.time() - t0 > abs(move_m) / spd:
                break
            self._cmd_pub.publish(msg)
            time.sleep(1 / 15)
        self._cmd_pub.publish(Twist())
        moved = abs(move_m)   # 오도메트리 없으면 명령값으로 기록
        if start_xy is not None and self._odom_xy is not None:
            dx_ = self._odom_xy[0] - start_xy[0]
            dy_ = self._odom_xy[1] - start_xy[1]
            moved = (dx_*dx_ + dy_*dy_) ** 0.5
        with state_lock:
            acc = state.get("scene_acc") or {"fwd_cm": 0.0, "rot_deg": 0.0}
            acc["fwd_cm"] = acc.get("fwd_cm", 0.0) + direction * moved * 100.0
            state["scene_acc"] = acc
            acc_now = acc["fwd_cm"]
        c1 = self._clearance(direction)
        n1 = self._clearance(direction, half_ang=NARROW_HALF_ANG)   # 계측 전용
        if n0 is not None and n1 is not None:
            # Δ여유 ÷ Δodom 이 1에 가까우면 odom이 맞고, 크게 벗어나면 odom이 튄 것이다.
            narrow = (f" · 좁은섹터 {n0:.2f}→{n1:.2f}m (Δ{n1 - n0:+.2f}m"
                      + (f", Δ여유/Δodom {abs(n1 - n0) / moved:.2f}" if moved > 0.005 else "")
                      + ")")
        else:
            narrow = f" · 좁은섹터 {'?' if n0 is None else '%.2fm' % n0}→" \
                     f"{'?' if n1 is None else '%.2fm' % n1}"
        self._dlog(f"[MOVE] {lbl} {direction*moved*100:+.1f}cm"
                   + (f" ({stopped})" if stopped else "")
                   + f" — 단계 누적 {acc_now:+.1f}cm · {side} 여유 "
                   + ("?" if c1 is None else f"{c1:.2f}m")
                   + narrow)

    def _manual_rot(self, deg, guard_off):
        ang = max(-1.6, min(1.6, deg * 3.14159265 / 180.0))   # 1회 최대 ~90°
        lbl = "좌회전" if ang > 0 else "우회전"
        # 팔 뻗은 채 회전 금지 (기존 안전 규칙) — 자동으로 먼저 수납
        with state_lock:
            _ext = state["arm_ext"]
        if _ext is not None and _ext > 0.02:
            self._dlog("[MOVE] 회전 전 팔 수납 (안전)")
            self._move_joint_wait(ARM_JOINT, ARM_EXT_MIN, 2, 8.0)
        if not guard_off:
            s = self._scan
            if s is not None:
                r = np.asarray(s.ranges, dtype=float)
                m = np.isfinite(r) & (r > SELF_HIT_MIN)
                if m.any() and float(r[m].min()) < 0.26:
                    self._dlog(f"[MOVE] {lbl} 거부 — 주변 {float(r[m].min()):.2f}m "
                               "장애물 (26cm 미만)")
                    return
        self._last_motion_ts = time.time()
        # 소각도(<15°)는 저속 회전 — 관성 오버슛을 줄여 미세 보정이 수렴하게
        wz_mag = MANUAL_ROT_SPEED if abs(ang) >= 0.26 else 0.15
        wz  = wz_mag if ang > 0 else -wz_mag
        dur = abs(ang) / wz_mag
        msg = Twist(); msg.angular.z = wz
        t0 = time.time()
        stopped = None
        # 오도메트리 yaw 피드백: 시간 개루프는 가감속 램프 때문에 항상 언더슛
        # (2026-07-21 현장 실측: -90° 안무 후 -10° 수동 보정 필요했음).
        # 전진(_manual_trans)이 odom 거리 피드백으로 정확했던 것과 같은 방식.
        # odom 미수신이면 기존 시간 방식으로 폴백.
        yaw_prev = getattr(self, "_odom_yaw", None)
        use_odom = yaw_prev is not None
        turned = 0.0
        # 관성 리드: 정지 명령 후에도 ~0.2s분 더 돎 → 그만큼 일찍 명령을 끊고
        # 관성이 나머지를 채우게 한다. 없으면 +5° 오버슛 ↔ 반대 보정의 무한
        # 진동 (2026-07-21 ② 안무 -85°↔-95° 왕복 실측)
        stop_lead = 0.23 * wz_mag
        while time.time() - t0 < (dur * 3.0 + 1.0 if use_odom else dur):
            if getattr(self, "_step_abort", False):
                stopped = "사용자 정지"; break
            if use_odom:
                cur = getattr(self, "_odom_yaw", None)
                if cur is not None:
                    turned += (cur - yaw_prev + np.pi) % (2 * np.pi) - np.pi
                    yaw_prev = cur
                    if abs(turned) >= abs(ang) - stop_lead:
                        break   # 목표 직전 정지 → 관성이 잔여분을 채움
            self._cmd_pub.publish(msg)
            time.sleep(1 / 15)
        self._cmd_pub.publish(Twist())
        if use_odom:
            time.sleep(0.3)   # 관성 잔여 회전까지 실측에 포함
            cur = getattr(self, "_odom_yaw", None)
            if cur is not None:
                turned += (cur - yaw_prev + np.pi) % (2 * np.pi) - np.pi
            done_deg = float(np.degrees(turned))
        else:
            done_deg = deg * (min(1.0, (time.time() - t0) / dur) if dur > 0 else 0.0)
        with state_lock:
            acc = state.get("scene_acc") or {"fwd_cm": 0.0, "rot_deg": 0.0}
            acc["rot_deg"] = acc.get("rot_deg", 0.0) + done_deg
            state["scene_acc"] = acc
            acc_now = acc["rot_deg"]
        self._dlog(f"[MOVE] {lbl} {done_deg:+.0f}°"
                   + (f" ({stopped})" if stopped else "")
                   + f" — 단계 누적 회전 {acc_now:+.0f}°")

    def _map_pose(self, timeout_s=1.0):
        """map→base_link TF에서 현재 자세 (x_m, y_m, yaw_deg). 실패하면 None.

        timeout_s: TF 대기 상한(초). 기본 1.0은 판정에 쓰는 조회용이다. **계측 전용
        조회는 반드시 0.0을 넘겨라** — 계측이 TF를 기다리며 1초 멈추면 그 사이 로봇이
        정지 상태로 정착해 AMCL이 따라잡는다. 즉 계측이 관측 대상(오버슛)을 지워버린다.
        0.0이면 기다리지 않고 지금 있는 값을 쓰거나 즉시 실패한다.

        yaw_deg는 map 프레임 기준 도(°). scene_targets.yaml의 yaw_deg와 같은 규약이다.

        리스너는 '처음 필요할 때 한 번만' 만들고 계속 재사용한다. 스텝마다 만들면
        캐시 대기 1초가 이동 사이마다 끼고 /tf 구독이 반복 생성된다. 좌표 목표를
        전혀 안 쓰면 이 함수가 호출되지 않으므로 리스너도 만들어지지 않는다
        (= 목표가 비었을 때 /tf 구독이 늘지 않는다).
        """
        try:
            import tf2_ros
            from rclpy.duration import Duration
            from rclpy.time import Time as RclpyTime
            if getattr(self, "_scene_tf_buf", None) is None:
                buf = tf2_ros.Buffer()
                lis = tf2_ros.TransformListener(buf, self)
                time.sleep(1.0)      # 스냅샷 경로와 같은 캐시 대기 — 첫 lookup 실패 방지
                self._scene_tf_buf, self._scene_tf_lis = buf, lis
            t = self._scene_tf_buf.lookup_transform(
                SNAPSHOT_FRAMES["map"], SNAPSHOT_FRAMES["base"],
                RclpyTime(), timeout=Duration(seconds=timeout_s))
            tr, q = t.transform.translation, t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (float(tr.x), float(tr.y), float(math.degrees(yaw)))
        except Exception:
            # 미측위·TF 미수신 등 — 실패는 실패로 돌려준다. 추정값으로 때우지 않는다.
            return None

    def _scene_residual(self, tgt, timeout_s=1.0):
        """목표까지의 잔여 → (전진cm, 횡cm, 회전deg, (x, y, yaw_deg)). 자세 실패 시 None.

        timeout_s 는 _map_pose 로 그대로 넘어간다 — 계측 전용 호출은 0.0을 쓴다.

        부호 규약 (틀리면 로봇이 반대로 간다):
          로컬 좌표 = R(-yaw) · (목표 - 현재).  +x = 로봇이 바라보는 쪽(전진), +y = 왼쪽.
            fwd = dx·cos(yaw) + dy·sin(yaw)     → 양수면 앞으로 가야 함
            lat = -dx·sin(yaw) + dy·cos(yaw)    → 양수면 목표가 왼쪽에 있음
          _manual_step(cm, 0)은 양수 cm가 전진이므로 fwd 부호를 그대로 넘기면 된다.
          회전은 목표yaw − 현재yaw 를 ±180으로 정규화. _manual_step(0, deg)와 부호 일치.
        횡(lat)은 이번 범위가 아니다 — 계산해서 로그로만 남긴다(각도 정렬 실측치).
        """
        cur = self._map_pose(timeout_s)
        if cur is None:
            return None
        x, y, yaw_deg = cur
        yaw = math.radians(yaw_deg)
        dx, dy = tgt["x"] - x, tgt["y"] - y
        fwd_cm = (dx * math.cos(yaw) + dy * math.sin(yaw)) * 100.0
        lat_cm = (-dx * math.sin(yaw) + dy * math.cos(yaw)) * 100.0
        rot_deg = (tgt["yaw_deg"] - yaw_deg + 180.0) % 360.0 - 180.0
        return fwd_cm, lat_cm, rot_deg, cur

    def _scene_step_log(self, n, kind, res, remain, ref_remain):
        """계측 한 줄 — map과 odom을 같은 줄에 찍는 게 핵심.

        "AMCL이 27cm 틀린 것 같다"를 이번 주행으로 판정할 자료다. 둘을 따로 찍으면
        시각이 어긋나 대조가 안 된다.
        """
        fwd_cm, lat_cm, rot_deg, (mx, my, myaw) = res
        oxy = getattr(self, "_odom_xy", None)
        oyaw = getattr(self, "_odom_yaw", None)
        odom = (f"odom({oxy[0]:+.3f},{oxy[1]:+.3f},{math.degrees(oyaw):+.1f}°)"
                if oxy is not None and oyaw is not None else "odom(없음)")
        u = "cm" if kind == "fwd" else "°"
        self._dlog(f"[AUTO] 씬{n} 스텝 — map({mx:+.3f},{my:+.3f},{myaw:+.1f}°) / {odom}"
                   f" / 잔여 전진 {fwd_cm:+.1f}cm 횡 {lat_cm:+.1f}cm 회전 {rot_deg:+.1f}°"
                   f" / 기준 {ref_remain:+.1f}{u}")

    def _scene_leg_log(self, n, it, label, step_i, cmd, moved, remain_a, u,
                       t_a, o_a, remain_b):
        """스텝 단위 계측 한 줄 — '명령 / 실제 이동 / 잔여'를 나란히 놓는다.

        _scene_step_log 는 반복 1회당 한 번만 불려서 스텝 단위 자료가 아예 없었다.
        그래서 2026-09-07 오버슛(1런 +14.6cm / 2런 +12.1cm)의 원인이 전부 타이밍
        역산으로만 좁혀졌다. 이 값들을 스텝마다 나란히 놓으면 다음 실기에서
        역산 없이 바로 보인다:
          명령과 실제(odom)가 맞는데 잔여만 안 줄면 → map(AMCL)이 늦거나 편향된 것.
          명령과 실제가 어긋나면 → 슬립·가드 쪽이다.
        계측 전용이다 — 판정에 쓰지 않는다.

        잔여를 두 번 찍는 이유 (반증용):
          A = 이동 직후 읽은 값,  B = 다음 이동 명령 직전에 다시 읽은 값.
          그 사이 바퀴가 멈춰 있었다면 map 잔여도 안 변해야 한다. 변했다면 map 쪽이
          뒤늦게 따라온 것이고, 안 변했다면 시간지연이 아니라 AMCL 보정 자체의
          편향이다(1런 레그 odom 63.6cm vs map 57.8cm = 9%).

          ※ "그 사이 바퀴는 멈춰 있다"를 전제하면 안 된다 — 성립하지 않는다.
            _manual_rot 은 정지 명령 뒤 0.3초를 기다렸다 최종 odom 을 읽지만
            _manual_trans 는 정지 명령 직후 바로 읽는다. 그래서 병진에서는 A 가
            감속 중에 찍히고 A~B 사이에 바퀴가 더 굴러갈 수 있다.
            그래서 A 시점 odom 도 같이 찍는다. 판별은 이렇게 해야 성립한다:
              odom(A) == odom(B) 이고 map잔여 A ≠ B  → map 이 늦게 따라옴
              odom(A) != odom(B)                    → 바퀴가 아직 굴러감. 이 표본은 버린다
          ※ Δt 도 같이 보라 — A와 B 사이는 루프 오버헤드뿐이라 짧다. Δt 가 AMCL 갱신
            주기보다 짧으면 A=B 는 "지연 없음"이 아니라 "창이 짧아 갱신이 안 들어옴"이다.

        cmd/moved 는 클램프까지 적용해 실제로 _manual_step 에 넘긴 값과 scene_acc
        (odom 누적)의 증분이다. map 자세는 B 시점 값이고, 계측이 주행을 멈춰 세우지
        않도록 TF 대기 없이(timeout 0) 읽는다 — 못 읽으면 그냥 '없음'이다.
        """
        def _otxt(xy, yaw):
            return (f"({xy[0]:+.3f},{xy[1]:+.3f},{math.degrees(yaw):+.1f}°)"
                    if xy is not None and yaw is not None else "(없음)")

        cur = self._map_pose(0.0)
        mp = (f"map({cur[0]:+.3f},{cur[1]:+.3f},{cur[2]:+.1f}°)"
              if cur is not None else "map(없음)")
        axy, ayaw = o_a
        bxy = getattr(self, "_odom_xy", None)
        byaw = getattr(self, "_odom_yaw", None)
        # A→B 사이 실제 바퀴 이동량. 0이 아니면 위 A/B 비교는 무효인 표본이다.
        if axy is not None and ayaw is not None and bxy is not None and byaw is not None:
            d_m = math.hypot(bxy[0] - axy[0], bxy[1] - axy[1])
            d_deg = math.degrees((byaw - ayaw + math.pi) % (2 * math.pi) - math.pi)
            dtxt = f"Δodom {d_m * 100:.1f}cm {d_deg:+.1f}°"
        else:
            dtxt = "Δodom 없음"
        b_txt = f"{remain_b:+.1f}{u}" if remain_b is not None else "없음"
        self._dlog(f"[LEG] 씬{n} 반복{it} {label} 스텝{step_i} — "
                   f"명령 {cmd:+.1f}{u} / odom이동 {moved:+.1f}{u}"
                   f" / map잔여(직후) {remain_a:+.1f}{u}"
                   f" / map잔여(직전) {b_txt}"
                   f" / Δt {time.time() - t_a:.2f}s / {dtxt}"
                   f" / {mp} / odomA{_otxt(axy, ayaw)} odomB{_otxt(bxy, byaw)}")

    def _run_scene_moves(self, n, run_seq=None):
        """여정 단계 자동 안무 재생 (별도 스레드) — 티칭값에서 단계 누적을 뺀
        잔여만 실행. Esc(_step_abort)로 중단 → 패드 보정 → 같은 단계 재클릭 시
        잔여부터 이어감. 가드 거부/비상정지로 진행이 멈추면 남은 양을 로그로 알림.

        run_seq 가 있으면 어떤 경로로 끝나든 state["scene_result"] 에 결과를 남긴다
        (_scene_run_end). 여기가 유일한 종료 지점이라 예외로 죽어도 '실행중'이
        영원히 켜진 채 남지 않는다 — 그러면 기다리는 쪽이 상한까지 헛돈다."""
        moves = SCENE_MOVES.get(n)
        if not moves:
            _scene_run_end(run_seq, False, "안무 없음")
            return
        if not _authority_ok():
            self._dlog("[AUTO] ⛔ 제어권 없음 — 자동 안무 생략 (대시보드에서 부여 필요)")
            _scene_run_end(run_seq, False, "제어권 없음")
            return
        # 이전 자동 안무 스레드가 있으면 종료를 기다림 (중복 주행 방지)
        t0 = time.time()
        while getattr(self, "_auto_busy", False) and time.time() - t0 < 3.0:
            time.sleep(0.05)
        self._auto_busy = True
        res = None
        try:
            # 이동 자세 goal(그리퍼 스윙)이 끝날 때까지 잠깐 대기 후 주행
            t0 = time.time()
            while not self._goal_done and time.time() - t0 < 5.0:
                time.sleep(0.1)
            self._step_abort = False
            res = self._run_scene_moves_inner(n, moves)
        except Exception as e:
            self._dlog(f"[AUTO] ⛔ 씬{n} 안무 예외 — {e}")
            res = {"ok": False, "reason": f"예외: {e}"}
        finally:
            self._auto_busy = False
            r = res or {"ok": False, "reason": "결과 없음"}
            _scene_run_end(run_seq, r.get("ok"), r.get("reason"),
                           r.get("dist_m"), r.get("yaw_deg"),
                           r.get("lat_cm"), r.get("fwd_cm"),
                           r.get("fallback", False), r.get("fallback_ok"))

    def _run_scene_moves_inner(self, n, moves):
        """좌표 목표가 있으면 3단 go-to-pose, 없으면 기존 경로.

        반환: {"ok", "reason", ...} — _run_scene_moves 가 그대로 실행 기록에 옮긴다.

        여기는 '어느 경로로 갈지'만 고른다. 기존 경로 본문은 _run_scene_moves_legacy,
        좌표 로직은 _run_scene_gotopose 로 각각 분리돼 두 경로가 섞이지 않는다.

        SCENE_COORD_FALLBACK 에 든 씬(지금은 ⑥ 하차뿐)은 좌표 경로가 '클램프 거부'로
        멈췄을 때 기존 경로로 물러선다. 거기서 안 움직이면 사람을 태운 채 엘리베이터
        안에 남기 때문이다. 폴백은 클램프 거부에만 하고(Esc·가드·장애물·조회 실패는
        폴백하지 않는다), 로그로 크게 알리며, 결과의 ok 는 False 로 남는다.
        """
        tgt = _scene_targets.get(str(n))
        if tgt is None:
            self._dlog(f"[AUTO] 씬{n} 좌표 목표 없음 — 기존 누적 이동량(scene_acc) 방식")
        elif self._scene_residual(tgt) is None:
            self._dlog(f"[AUTO] 씬{n} 좌표 목표는 있으나 map→base_link TF 실패 — "
                       "기존 누적 이동량(scene_acc) 방식으로 진행")
        elif not any(k == "fwd" for k, _ in moves):
            # 주행 클램프의 기준(티칭 전진값)이 없으면 좌표 주행을 허용하지 않는다
            self._dlog(f"[AUTO] 씬{n} 티칭 전진값이 없어 클램프 기준을 못 만듦 — 기존 방식")
        else:
            res = self._run_scene_gotopose(n, moves, tgt)
            if not (res or {}).get("clamp_rejected") or n not in SCENE_COORD_FALLBACK:
                return res
            # 클램프 거부 = 좌표를 못 믿는다는 뜻이다. 그런데 ⑥은 여기서 안 움직이면
            # 사람을 태운 채 엘리베이터 안에 남는다. 하드코딩으로 물러서되 조용히
            # 넘어가지 않는다 — 이 프로젝트는 조용한 폴백으로 이미 여러 번 데었다.
            _fwd = next((v for k, v in moves if k == "fwd"), None)
            self._dlog(f"[AUTO] ⚠⚠ 씬{n} 좌표 경로 거부 → 하드코딩 폴백으로 전환. "
                       f"사유: {res.get('reason')}")
            self._dlog(f"[AUTO] ⚠⚠ 폴백은 티칭값 {_fwd:+.0f}cm 를 그대로 실행한다 — "
                       "목표 자세로 가지 않는다. 끝난 뒤 위치를 반드시 확인하라")
            fb = self._run_scene_moves_legacy(n, moves) or {}
            # 폴백 자신의 성패를 반드시 올려보낸다. 이 값이 없으면 대시보드가
            # "폴백이 완주했나(= 엘리베이터에서 나왔나)"와 "폴백도 20cm 에서
            # 멈췄나"를 구분할 수 없고, ⑥에서 그 구분이 '구조 절차를 부르나'를
            # 가른다. 예전에는 fb 를 reason 문자열에만 넣고 버렸다.
            _fb_ok = bool(fb.get("ok"))
            self._dlog(f"[AUTO] ⚠⚠ 씬{n} 폴백 종료 — "
                       + ("완주(탈출은 했다. 목표 자세는 아니다)" if _fb_ok
                          else f"미완주 ⛔ [{fb.get('reason')}]"))
            # 탈출은 했어도 목표 자세는 아니다 → ok 는 항상 False.
            return dict(res, ok=False, fallback=True, fallback_ok=_fb_ok,
                        reason=f"좌표 거부 → 하드코딩 폴백 [{res.get('reason')}] "
                               f"/ 폴백 결과: {fb.get('reason')}")
        # 위 세 갈래(목표 없음 / TF 실패 / 티칭 전진값 없음)는 전부 여기로 내려온다.
        return self._run_scene_moves_legacy(n, moves)

    def _scene_leg(self, n, it, label, kind, residual_fn, clamp_fn, tol=None):
        """한 구간(회전 또는 주행)을 잔여가 허용오차에 들 때까지 실행.

        tol 을 주면 그 값으로 수렴을 판정한다(없으면 kind 별 기본값). ①정렬만
        거리 의존 문턱(_aim_tol_deg)을 쓰기 때문에 열어 둔 구멍이다 — ②주행과
        ③정렬은 기존 상수 그대로다.

        Esc·진행불가·진동 감지·매 스텝 클램프 재검사를 여기 한 곳에 모았다 —
        ①정렬 / ②주행 / ③정렬 세 구간이 같은 안전장치를 공유해야 하기 때문이다.
        주행은 부호를 그대로 _manual_step 에 넘기므로 음수면 후진한다(씬5의 -187.5cm와
        같은 경로다).

        반환: "done"(도달) / "stop"(진동 — 이 정도로 마침) / "abort"(중단·거부·불가)
        """
        if tol is None:
            tol = SCENE_TOL_FWD_CM if kind == "fwd" else SCENE_TOL_ROT_DEG
        key = "fwd_cm" if kind == "fwd" else "rot_deg"
        lim = 50.0 if kind == "fwd" else 90.0     # 한 스텝 최대치 (기존과 동일)
        u = "cm" if kind == "fwd" else "°"
        remain = residual_fn()
        if remain is None:
            self._dlog(f"[AUTO] 씬{n} 반복{it} {label} — 자세 조회 실패, 중단")
            return "abort"
        if abs(remain) < tol:
            return "done"
        if not clamp_fn(remain):
            return "abort"
        with state_lock:
            done = (state.get("scene_acc") or {}).get(key, 0.0)
        flips, last_sign = 0, (1 if remain > 0 else -1)
        best = abs(remain)      # 지금까지 도달한 최소 잔여 — '개선 중인가' 판정용
        steps = 0               # 스텝 상한 (개선이 계속되면 flips가 안 쌓이므로 별도 상한)
        # 계측 전용. 한 스텝의 로그는 '다음 이동 명령 직전'에 잔여를 한 번 더 읽어야
        # 완성되므로(그 사이 odom 운동 0), 여기 담아 뒀다가 다음 바퀴에서 찍는다.
        # 판정에는 일절 쓰지 않는다 — 아래 while 조건·진동 감지는 전부 remain(A)만 본다.
        pend = None

        def _probe():
            """계측용 잔여 재조회 — TF 대기 없이(0.0), 실패하면 None.
            여기서 기다리면 로봇이 정지 상태로 정착해 관측 대상이 지워진다."""
            try:
                return residual_fn(fast=True)
            except Exception:
                return None

        try:
            while abs(remain) >= tol:
                if pend is not None:            # B = 다음 이동 명령 직전 (odom 운동 0)
                    self._scene_leg_log(*pend, _probe())
                    pend = None
                steps += 1
                if steps > SCENE_LEG_MAX_STEPS:
                    self._dlog(f"[AUTO] 잔여 {remain:+.0f}{u} — 스텝 상한"
                               f"({SCENE_LEG_MAX_STEPS}회) 도달, 이 정도로 마침")
                    return "stop"
                if getattr(self, "_step_abort", False):
                    self._dlog(f"[AUTO] 중단됨 — 패드 보정 후 같은 단계를 다시 누르면 "
                               f"잔여({abs(remain):.0f}{u})부터 이어감")
                    return "abort"
                step = max(-lim, min(lim, remain))
                if kind == "fwd":
                    self._manual_step(step, 0.0)      # 음수 = 후진 (사용자 명시 허용)
                else:
                    self._manual_step(0.0, step)
                with state_lock:
                    new_done = (state.get("scene_acc") or {}).get(key, 0.0)
                if abs(new_done - done) < 0.3:        # 스텝이 거부되거나 전혀 못 움직임
                    self._dlog(f"[AUTO] 진행 불가 (가드/장애물) — 잔여 "
                               f"{abs(remain):.0f}{u}. 패드로 상황 정리 후 단계 재클릭")
                    return "abort"
                moved = new_done - done               # odom 누적의 증분 = 실제 이동량
                done = new_done
                remain = residual_fn()
                # A(이동 직후) 시각과 그때의 odom 스냅샷. 콜백이 매번 새 튜플을 대입하므로
                # 참조만 잡아 둬도 그 순간의 값이 그대로 남는다(제자리 수정이 아니다).
                t_a = time.time()
                o_a = (getattr(self, "_odom_xy", None), getattr(self, "_odom_yaw", None))
                if remain is None:
                    self._dlog(f"[AUTO] 씬{n} 반복{it} {label} — 자세 조회 실패, 중단")
                    return "abort"
                # 계측 전용 — 클램프 검사보다 앞에 담는다. 클램프에 걸려 중단되는 스텝이야말로
                # 자료가 필요한 스텝인데, 아래 finally 가 어느 종료 경로에서든 찍어 준다.
                pend = (n, it, label, steps, step, moved, remain, u, t_a, o_a)
                if not clamp_fn(remain):              # 이동 중 측위가 튄 경우
                    return "abort"
                # 진동 감지 — 부호가 뒤집혀도 '잔여가 계속 줄고 있으면' 정상 수렴이다.
                # 바퀴 슬립 때문에 회전은 한 번에 안 맞고 넘었다 되돌아오며 좁혀지는 게
                # 정상 거동인데, 부호 뒤집힘만 세면 그걸 고장으로 오판한다.
                # (2026-09-04 실기: -63°→-35°→-13°로 수렴 중이었는데 flips>=2로 중단,
                #  yaw -12.5° 미달로 끝났다.) 그래서 '개선이 없을 때만' 카운트한다.
                s_ = 1 if remain > 0 else -1
                if abs(remain) >= tol and s_ != last_sign:
                    if abs(remain) < best * 0.8:      # 최소 잔여 대비 20% 이상 줄었다
                        flips = 0                     # 진전이 있으면 카운터를 되돌린다
                    else:
                        flips += 1
                        if flips >= 2:
                            self._dlog(f"[AUTO] 잔여 {remain:+.0f}{u} — 진동 감지(개선 없음), "
                                       "이 정도로 마침 (필요하면 패드로 미세 보정)")
                            return "stop"
                best = min(best, abs(remain))
                last_sign = s_
        finally:
            # 레그가 어떻게 끝나든(done/stop/abort/예외) 마지막 스텝 한 줄은 남긴다.
            if pend is not None:
                self._scene_leg_log(*pend, _probe())
        return "done"

    def _run_scene_moves_legacy(self, n, moves):
        """좌표 목표를 쓰지 않는 기존 경로 — 티칭값 − 누적 = 잔여를 그대로 실행.

        본문은 2026-09-04 수정 전(HEAD) 그대로다(종료 지점 3곳의 return 에 결과 dict를
        실은 것 제외 — 반환값은 원래 아무도 안 읽었으므로 동작은 같다). 2026-09-08에
        _run_scene_moves_inner 안에서 여기로 옮겼는데 들여쓰기가 같아 본문은 무변경이다.

        쓰이는 곳 둘: (a) 좌표 목표가 없는 씬, (b) 씬5에서 좌표 클램프가 거부했을 때의
        폴백. 좌표 목표가 없으니 잔여(dist/yaw)를 낼 수 없다 — ok와 사유만 담긴다.
        """
        for kind, target in moves:
            key = "fwd_cm" if kind == "fwd" else "rot_deg"
            with state_lock:
                done = (state.get("scene_acc") or {}).get(key, 0.0)
            remain = target - done
            tol = 1.0 if kind == "fwd" else 3.0
            if abs(remain) < tol:
                continue
            self._dlog(f"[AUTO] {SCENES[n]} — "
                       + (f"{'전진' if remain > 0 else '후진'} {abs(remain):.0f}cm"
                          if kind == "fwd" else f"회전 {remain:+.0f}°")
                       + " 자동 실행 (Esc=중단)")
            flips, last_sign = 0, (1 if remain > 0 else -1)
            while abs(remain) >= tol:
                if getattr(self, "_step_abort", False):
                    self._dlog("[AUTO] 중단됨 — 패드 보정 후 같은 단계를 다시 누르면 "
                               f"잔여({abs(remain):.0f}{'cm' if kind == 'fwd' else '°'})부터 이어감")
                    return {"ok": False, "reason": "중단(Esc·단계전환)"}
                if kind == "fwd":
                    # 50cm 단위(클램프 최대) — 25cm 쪼개기는 정지·재출발 오버헤드만
                    # 만들었음. 이동 중 26cm 비상정지 감시는 스텝 크기와 무관하게 연속.
                    step = max(-50.0, min(50.0, remain))
                    self._manual_step(step, 0.0)
                else:
                    step = max(-90.0, min(90.0, remain))
                    self._manual_step(0.0, step)
                with state_lock:
                    new_done = (state.get("scene_acc") or {}).get(key, 0.0)
                if abs(new_done - done) < 0.3:   # 스텝이 거부되거나 전혀 못 움직임
                    self._dlog(f"[AUTO] 진행 불가 (가드/장애물) — 잔여 "
                               f"{abs(target - new_done):.0f}{'cm' if kind == 'fwd' else '°'}. "
                               "패드로 상황 정리 후 단계 재클릭")
                    return {"ok": False, "reason": "진행 불가(가드·장애물)"}
                done = new_done
                remain = target - done
                # 진동 감지: 잔여 부호가 2번 뒤집히면 (오버슛↔보정 왕복) 그만 —
                # 무한 왕복으로 시간·배터리를 태우는 것보다 ±수° 오차가 낫다
                # (2026-07-21 ② 안무 -85°↔-95° 16회 왕복 실측)
                s_ = 1 if remain > 0 else -1
                if abs(remain) >= tol and s_ != last_sign:
                    flips += 1
                    if flips >= 2:
                        self._dlog(f"[AUTO] 잔여 {remain:+.0f}"
                                   f"{'cm' if kind == 'fwd' else '°'} — 진동 감지, "
                                   "이 정도로 마침 (필요하면 패드로 미세 보정)")
                        break
                last_sign = s_
        self._dlog(f"[AUTO] {SCENES[n]} 안무 완료 ✓")
        # ※ 이 경로는 진동 감지로 break 한 경우도 여기로 내려와 ✓를 찍는다(기존 동작).
        #   좌표 목표가 없어 '얼마나 남았나'를 잴 수단이 없으므로 판정을 바꾸지 않고
        #   로그와 같은 값을 그대로 실어 보낸다.
        return {"ok": True, "reason": "완료(기존 경로)"}

    def _run_scene_gotopose(self, n, moves, tgt):
        """좌표 목표로 가는 3단 방식 — ①목표점을 향해 정렬 ②직선 주행 ③목표 자세로 정렬.

        전진·회전만 번갈아 하는 기존 방식은 횡방향 오차를 원리적으로 못 없앤다
        (2026-09-04 실측 횡 -5~-21cm). 목표점 '방위'로 먼저 돌고 나서 직선으로 가면
        횡오차가 남지 않는다. 전진안과 후진안 중 회전량이 작은 쪽을 고르므로 후진이
        선택될 수 있다 — 사용자가 명시적으로 허용했다.

        부호 규약 (틀리면 로봇이 반대로 간다):
          bearing = atan2(dy, dx)  — map 기준 목표점 방위
          turn_fwd = wrap(bearing - pyaw)        앞으로 가려고 돌 각
          turn_rev = wrap(bearing + 180 - pyaw)  뒤로 가려고 돌 각
          정렬 후 _scene_residual()[0](헤딩 방향 성분)이 곧 주행량이라, 후진안을
          고르면 그 값이 음수로 나와 _manual_step 이 알아서 후진한다. 부호를 따로
          붙이지 않는다 — 붙이면 이중 반전이 된다.
        """
        base_fwd = next(v for k, v in moves if k == "fwd")   # 클램프 기준(티칭 전진값)

        def _wrap(d):
            return (d + 180.0) % 360.0 - 180.0

        # 클램프가 거부하면 사유가 여기 담긴다. 폴백 여부를 가르는 유일한 근거다 —
        # Esc·가드·장애물로 인한 abort 와 섞이면 안 되기 때문에 따로 표시한다.
        rejected = []
        turn_lim = SCENE_CLAMP_TURN_DEG_BY_SCENE.get(n, SCENE_CLAMP_TURN_DEG)

        def _drive_clamp(remain_cm):
            """누적 주행이 티칭값에서 ±40cm 넘게 벗어나면 거부.

            |remain - (기준 - 누적)| = |(누적 + remain) - 기준| 이므로, 이 검사는
            '이번 주행까지 끝냈을 때의 누적 주행량이 티칭값에서 얼마나 벗어나는가'와
            같다. 반복 회차가 늘어도 누적으로 재기 때문에 기준이 흐트러지지 않는다.
            """
            with state_lock:
                acc = (state.get("scene_acc") or {}).get("fwd_cm", 0.0)
            ref = base_fwd - acc
            if abs(remain_cm - ref) <= SCENE_CLAMP_FWD_CM:
                return True
            self._dlog(f"[AUTO] ⛔ 좌표 목표가 티칭값과 너무 다름 "
                       f"(계산 {remain_cm:+.0f}cm vs 기준 {ref:+.0f}cm) — 실행 거부. "
                       f"측위를 확인하라 [허용 ±{SCENE_CLAMP_FWD_CM:.0f}cm · "
                       f"티칭 원값 {base_fwd:+.0f}cm · 누적 {acc:+.0f}cm]")
            rejected.append(f"주행 클램프(계산 {remain_cm:+.0f}cm vs 기준 {ref:+.0f}cm, "
                            f"허용 ±{SCENE_CLAMP_FWD_CM:.0f}cm)")
            return False

        def _turn_clamp(deg):
            """①정렬 전용 — 한 번의 회전이 한계를 넘으면 거부.

            기본 ±90°는 부호·정규화 버그 탐지기다: 전진안·후진안 중 작은 쪽을
            고르므로 ①은 원리상 90°를 넘을 수 없고, 넘었다면 계산이 틀렸다는 신호다.
            씬5(⑥ 하차)만 ±22°로 좁다 — 거기서는 이 검사가 버그 탐지기가 아니라
            AMCL yaw 오차 가드로 쓰인다(상수 정의부 주석에 근거).
            ※ ③정렬에는 쓰지 않는다. ③는 원리적 상한이 없어서 이 검사가
              안전장치가 아니라 고장 유발기가 된다(상수 정의부 주석 참조).
            """
            if abs(deg) <= turn_lim:
                return True
            self._dlog(f"[AUTO] ⛔ 씬{n} ①정렬 회전량 {deg:+.0f}°가 한계 "
                       f"±{turn_lim:.0f}°를 넘음 — 실행 거부. "
                       + ("후진 방향이 크게 어긋났다. 측위(AMCL yaw)를 확인하라"
                          if n in SCENE_CLAMP_TURN_DEG_BY_SCENE
                          else "부호·정규화 계산을 확인하라"))
            rejected.append(f"①정렬 각도 클램프({deg:+.0f}° > ±{turn_lim:.0f}°)")
            return False

        def _result(ok, reason, res=None):
            """실행 기록(state["scene_result"])에 실을 결과.

            어느 지점에서 끝났든 '지금 어디에 서 있나'를 같이 담는다 — 실패 통보에서
            정작 알아야 할 것이 그것이라서다(2026-09-04: yaw -97.3°가 로그에만 남고
            아무한테도 전달되지 않았다). 잔여를 못 재면 ok·사유만 담는다.
            """
            d = {"ok": bool(ok), "reason": reason}
            if rejected:
                # 클램프 거부는 폴백 판단에 쓰이므로 표시와 사유를 같이 싣는다.
                d["clamp_rejected"] = True
                d["reason"] = f"{reason} — {rejected[-1]}"
            if res is None:
                res = self._scene_residual(tgt)
            if res is None:
                return d
            f_cm, l_cm, r_deg, (cx, cy, _c) = res
            d.update(dist_m=round(math.hypot(tgt["x"] - cx, tgt["y"] - cy), 3),
                     yaw_deg=round(r_deg, 1),
                     lat_cm=round(l_cm, 1), fwd_cm=round(f_cm, 1))
            return d

        prev_dist = None      # 직전 반복 시작 시점의 dist — 무진전 판정용
        stop_why = None       # 조기 중단 사유 (최종 결과에 실린다)
        retreat_n, retreat_cm = 0, 0.0   # 물러남 누적(위 상수 주석)
        # 🔴 물러남은 **보정 예산을 먹지 않는다** (2026-11-30, 실기 근거).
        #   11/30 ④ 실측: 반복1 진입주행 → 반복2·3 물러남 → 반복4 도그렉으로 잔여를
        #   33.7cm → 10.1cm 까지 줄였다. 그런데 그 반복4 의 ③정렬(제자리 회전 -49.9°)이
        #   **로봇을 19.3cm 이동시켰다** — odom 도 같이 19.3cm 라 AMCL 점프가 아니라
        #   실제 이동이다(map -47.881,+6.977 → -48.000,+7.129). 그 19.3cm 가 최종 잔여
        #   19.5cm 의 전부이고, 반복4 가 마지막 차례라 **자기가 만든 오차를 고칠 반복이
        #   없었다.** 결과: ⑤ 에서 `팔 상한 초과 … 부족 41mm` 로 2층 버튼을 못 눌렀다.
        #   물러남은 조준각을 눕히는 **준비 동작**이고 잔여를 줄이는 보정이 아니다.
        #   그러니 보정 횟수(SCENE_MAX_ITERS)와 같은 지갑에서 빼면 안 된다.
        #   상한은 여전히 유한하다 — 물러남 자체가 RETREAT_MAX_COUNT·누적 cm 로 막혀 있다.
        for it in range(1, SCENE_MAX_ITERS + RETREAT_MAX_COUNT + 1):
            res = self._scene_residual(tgt)
            if res is None:
                self._dlog(f"[AUTO] 씬{n} 반복{it} — 자세 조회 실패, 중단")
                return {"ok": False, "reason": "자세 조회 실패"}
            fwd_cm, lat_cm, rot_deg, (px, py, pyaw) = res
            self._scene_step_log(n, "fwd", res, fwd_cm, base_fwd)
            dx, dy = tgt["x"] - px, tgt["y"] - py
            dist = math.hypot(dx, dy)
            # 무진전 중단: 직전 반복이 dist 를 20% 이상 못 줄였으면 더 돌지 않는다.
            # 조용히 끝내지 않는다 — 사유를 로그와 결과에 남긴다.
            if it >= 3 and prev_dist is not None and dist > prev_dist * SCENE_ITER_GAIN:
                stop_why = (f"무진전 중단 (반복{it-1} dist {prev_dist:.3f}m → "
                            f"{dist:.3f}m, {(1-dist/prev_dist)*100:+.0f}% — "
                            f"{(1-SCENE_ITER_GAIN)*100:.0f}% 이상 줄어야 계속)")
                self._dlog(f"[AUTO] 씬{n} 반복{it} 진입 전 {stop_why}. "
                           f"남은 반복({SCENE_MAX_ITERS - it + 1}회)을 건너뛴다")
                break
            prev_dist = dist
            if _pose_ok(n, dist, fwd_cm, lat_cm, rot_deg):
                self._dlog(f"[AUTO] {SCENES[n]} 안무 완료 ✓ ({it}회) — "
                           f"잔여 dist={dist:.3f}m yaw={rot_deg:+.1f}° "
                           f"횡={lat_cm:+.1f}cm 전진={fwd_cm:+.1f}cm"
                           + (f" [축별: 전진≤{CABIN_TOL_FWD_CM:.0f} 횡≤{CABIN_TOL_LAT_CM:.0f}cm]"
                              if n == 3 else ""))
                return _result(True, "완료", res)

            bearing = math.degrees(math.atan2(dy, dx))
            turn_fwd = _wrap(bearing - pyaw)
            turn_rev = _wrap(bearing + 180.0 - pyaw)
            fwd_plan = abs(turn_fwd) <= abs(turn_rev)
            turn = turn_fwd if fwd_plan else turn_rev
            why = "전진안 선택" if fwd_plan else "후진안 선택"

            # 🔴 조준각 폭발 중단 — 근거는 AIM_STOP_* 상수 주석에 있다.
            #   직전 반복이 ③정렬까지 마쳤으므로 **지금 서 있는 자세가 최선**이다.
            #   큰 회전을 커밋하면 그 자세를 버리고, 되돌리는 회전까지 두 번 돈다
            #   (11/30 ②: 84° → -24° → 후진 12.8cm → 9.7cm 가 10.8cm 로 악화).
            #   `무진전 중단`(아래 반복 머리)은 **피해가 난 뒤**에야 판정하므로 이걸
            #   못 막는다. 그래서 회전을 내보내기 전에 본다.
            if (n in SCENE_AIM_STOP_SCENES and dist <= AIM_STOP_DIST_M
                    and abs(turn) >= AIM_STOP_TURN_DEG):
                stop_why = (f"조준각 폭발 중단 (dist {dist:.3f}m · 전진 {fwd_cm:+.1f}cm "
                            f"횡 {lat_cm:+.1f}cm 에서 ①정렬 {turn:+.0f}° 요구 — "
                            f"한계 ±{AIM_STOP_TURN_DEG:.0f}°. 거의 다 온 자세를 "
                            f"큰 회전으로 버리지 않는다)")
                self._dlog(f"[AUTO] 씬{n} 반복{it} {stop_why}. "
                           f"남은 반복({SCENE_MAX_ITERS - it + 1}회)을 건너뛴다")
                break

            # 나아감 — 근거는 SCENE_RETREAT_SCENES 와 RETREAT_FWD_MARGIN_CM 주석이다.
            #   회전을 **하기 전에** 목표와의 거리를 벌어 조준각을 눕힌다.
            #   2026-11-30 부터 그 거리를 **앞으로** 번다(종전에는 뒤로 물러났다).
            if (n in SCENE_RETREAT_SCENES and dist <= RETREAT_WHEN_DIST_M
                    and abs(turn) >= RETREAT_WHEN_TURN_DEG
                    and retreat_n < RETREAT_MAX_COUNT
                    and retreat_cm + RETREAT_CM <= RETREAT_MAX_TOTAL_CM):
                _after = math.degrees(math.atan2(abs(lat_cm) / 100.0,
                                                 dist + RETREAT_CM / 100.0))
                # 🔴 앞은 **재고 간다** — 후진에는 이 검사가 없었다. 캐빈 앞벽이
                #   확실히 있으므로 모르면(None) 하지 않는다. guard_off=True 라
                #   이동 중 26cm 비상정지가 없어서, 이 사전 검사가 유일한 가드다.
                _need_m = (RETREAT_CM + RETREAT_FWD_MARGIN_CM) / 100.0
                _cf = self._clearance(+1.0)
                # 🔴 주행 클램프 밴드 안에 머물러야 한다 (2026-11-30).
                #   뒤로 물러날 때는 누적이 줄어 밴드 가운데로 갔지만, 앞으로 가면
                #   누적이 늘어 **밴드를 벗어날 수 있다.** 벗어난 자리에서 AMCL 잔여가
                #   ±40cm 넘게 어긋나면 되돌아가는 보정이 `_drive_clamp` 에 거부되고,
                #   로봇은 **캐빈 깊은 곳에 그대로 멈춘다**(⑤ 는 거기서 못 누른다).
                #   11/30 ④ 실측으로 재현: 누적 211.5 → 두 번 나아가면 241.5cm 로
                #   밴드 상한 227.5cm(=187.5+40)를 14cm 넘는다.
                #   그래서 나아간 뒤의 누적이 밴드 안에 남는 만큼만 허용한다.
                with state_lock:
                    _acc_now = (state.get("scene_acc") or {}).get("fwd_cm", 0.0)
                _band_max = base_fwd + SCENE_CLAMP_FWD_CM
                if _acc_now + RETREAT_CM > _band_max:
                    self._dlog(f"[AUTO] 씬{n} 반복{it} 나아감 생략 — 누적 "
                               f"{_acc_now:+.0f}cm + {RETREAT_CM:.0f}cm 가 주행 클램프 "
                               f"상한 {_band_max:+.0f}cm(티칭 {base_fwd:+.0f} ± "
                               f"{SCENE_CLAMP_FWD_CM:.0f})를 넘는다. 조준각 "
                               f"{abs(turn):.1f}도 그대로 ①정렬로 간다 — "
                               "뒤로 물러나지는 않는다(사람이 뒤에 있다)")
                    rejected.append(f"나아감 생략(누적 {_acc_now:+.0f}cm 밴드 초과)")
                elif _cf is None or _cf < _need_m:
                    self._dlog(f"[AUTO] 씬{n} 반복{it} 나아감 생략 — 앞 여유 "
                               + ("모름(스캔 없음·전부 자기몸)" if _cf is None
                                  else f"{_cf:.2f}m")
                               + f" < 필요 {_need_m:.2f}m "
                               f"({RETREAT_CM:.0f}cm 이동 + 여유 "
                               f"{RETREAT_FWD_MARGIN_CM:.0f}cm). 조준각 "
                               f"{abs(turn):.1f}도 그대로 ①정렬로 간다 — "
                               "뒤로 물러나지는 않는다(사람이 뒤에 있다)")
                    rejected.append(f"나아감 생략(앞 여유 "
                                    + ("모름" if _cf is None else f"{_cf:.2f}m")
                                    + ")")
                    # continue 하지 않는다 → 아래 ①②③ 정상 경로로 떨어진다.
                else:
                    self._dlog(f"[AUTO] 씬{n} 반복{it} 나아감 {RETREAT_CM:.0f}cm — "
                               f"조준각 {abs(turn):.1f}도 → {_after:.1f}도 예상 "
                               f"(dist {dist:.3f}m 횡 {lat_cm:+.1f}cm · 꼬리 횡 "
                               f"{90 * math.sin(math.radians(abs(turn))):.0f} → "
                               f"{90 * math.sin(math.radians(_after)):.0f}cm · 앞 여유 "
                               f"{_cf:.2f}m · 누적 "
                               f"{retreat_cm:.0f}/{RETREAT_MAX_TOTAL_CM:.0f}cm)")
                    with state_lock:
                        _a0 = (state.get("scene_acc") or {}).get("fwd_cm", 0.0)

                    def _prep_residual(fast=False, _a0=_a0):
                        # 남은 전진량(cm, 양수). odom 누적으로 재므로 AMCL 잡음과 무관하다.
                        with state_lock:
                            _a = (state.get("scene_acc") or {}).get("fwd_cm", 0.0)
                        return RETREAT_CM - (_a - _a0)

                    def _prep_clamp(_remain, _a0=_a0):
                        # 이 한 번의 전진이 RETREAT_CM 을 넘지 못하게. 누적은 위 조건이 본다.
                        with state_lock:
                            _a = (state.get("scene_acc") or {}).get("fwd_cm", 0.0)
                        if abs(_a - _a0) <= RETREAT_CM + 5.0:
                            return True
                        self._dlog(f"[AUTO] 나아감이 {RETREAT_CM:.0f}cm 를 넘었다 "
                                   f"({_a - _a0:+.0f}cm) — 중단")
                        rejected.append(f"나아감 초과({_a - _a0:+.0f}cm)")
                        return False

                    st = self._scene_leg(n, it, "나아감", "fwd",
                                         _prep_residual, _prep_clamp)
                    retreat_n += 1
                    retreat_cm += RETREAT_CM
                    if st == "abort":
                        return _result(False, "나아감 중단")
                    # 나아갔으니 dist 가 **일부러** 늘었다. 무진전 판정 기준을 비우지
                    # 않으면 다음 반복이 이걸 후퇴로 보고 break 한다.
                    prev_dist = None
                    continue

            # 진동으로 ①②가 중단돼도 ③정렬(제자리 회전)은 반드시 거친다. ③는 위치를
            # 안 건드리므로 건너뛸 이유가 없고, 건너뛰면 자세가 틀어진 채로 "완료"가
            # 찍힌다(2026-09-04 실기: 진동 break → ③ 삭제 → yaw -97.3°로 종료).
            oscillated = False
            if dist > POSE_SKIP_M:
                # ① 목표점 방위로 정렬 — 목표 방위는 제자리 회전 중에도 거의 안 변하지만
                #    매 스텝 다시 계산해 회전 오차를 닫는다.
                self._dlog(f"[AUTO] 씬{n} 반복{it} ①정렬 turn={turn:+.1f}° ({why}) "
                           f"/ dist={dist:.3f}m")

                def _aim_residual(fast=False):
                    # fast=True 는 계측 전용 재조회 — TF를 기다리지 않는다(0.0).
                    r = self._scene_residual(tgt, 0.0 if fast else 1.0)
                    if r is None:
                        return None
                    _f, _l, _r, (cx, cy, cyaw) = r
                    b = math.degrees(math.atan2(tgt["y"] - cy, tgt["x"] - cx))
                    return _wrap((b if fwd_plan else b + 180.0) - cyaw)

                # ①의 abort(조준 자체 실패)는 즉시 반환한다 — 조준이 안 되면 ②③도
                # 의미가 없다. stop(진동)만 흐름을 바꿔 ③로 넘긴다.
                # ①정렬만 거리 의존 문턱 — 남는 조준 오차가 이어지는 주행에서
                # 횡오차로 증폭되므로 먼 거리일수록 빡빡해야 한다(_aim_tol_deg).
                _aim_tol = _aim_tol_deg(dist)
                self._dlog(f"[AUTO] 씬{n} 반복{it} ①정렬 허용오차 {_aim_tol:.1f}° "
                           f"(dist {dist:.3f}m — 남으면 횡 "
                           f"{dist * math.sin(math.radians(_aim_tol)) * 100:.1f}cm)")
                st = self._scene_leg(n, it, "①정렬", "rot", _aim_residual, _turn_clamp,
                                     tol=_aim_tol)
                if st == "abort":
                    return _result(False, "①정렬 중단")
                if st == "stop":
                    oscillated = True

                if not oscillated:
                    # ② 직선 주행 — 정렬을 마쳤으므로 헤딩 방향 성분이 곧 주행량이다.
                    #    후진안이면 이 값이 음수로 나와 그대로 후진한다.
                    d0 = self._scene_residual(tgt)
                    drive_cm = d0[0] if d0 else 0.0
                    self._dlog(f"[AUTO] 씬{n} 반복{it} ②주행 {drive_cm/100.0:+.3f}m "
                               + ("(후진)" if drive_cm < 0 else "(전진)"))
                    st = self._scene_leg(
                        n, it, "②주행", "fwd",
                        lambda fast=False: (self._scene_residual(
                            tgt, 0.0 if fast else 1.0) or [None])[0],
                        _drive_clamp)
                    if st == "abort":
                        return _result(False, "②주행 중단")
                    if st == "stop":
                        oscillated = True

            # ③ 목표 자세로 정렬
            r3 = self._scene_residual(tgt)
            if r3 is None:
                self._dlog(f"[AUTO] 씬{n} 반복{it} ③정렬 — 자세 조회 실패, 중단")
                return {"ok": False, "reason": "자세 조회 실패(③정렬 전)"}
            self._dlog(f"[AUTO] 씬{n} 반복{it} ③정렬 turn={r3[2]:+.1f}° / "
                       f"잔여 dist={math.hypot(tgt['x']-r3[3][0], tgt['y']-r3[3][1]):.3f}m "
                       f"yaw={r3[2]:+.1f}°")
            if abs(r3[2]) > SCENE_TURN_WARN_DEG:
                # 거부하지 않는다 — 알리기만 한다. 여기서 멈추면 위치는 맞고 자세만
                # 틀린 채로 서서 다음 씬의 방위 계산이 틀어진다.
                self._dlog(f"[AUTO] ⚠ ③정렬 회전이 큼 ({r3[2]:+.0f}°) — "
                           "출발 자세가 많이 어긋났을 수 있다")
            st = self._scene_leg(
                n, it, "③정렬", "rot",
                lambda fast=False: (self._scene_residual(
                    tgt, 0.0 if fast else 1.0) or [None, None, None])[2],
                lambda _d: True)   # ③는 회전 클램프 없음
            if st == "abort":
                return _result(False, "③정렬 중단")
            if st == "stop" or oscillated:
                break

        res = self._scene_residual(tgt)
        if res is None:
            self._dlog(f"[AUTO] {SCENES[n]} 안무 종료 — 최종 자세 확인 실패")
            return {"ok": False, "reason": "최종 자세 확인 실패"}
        fwd_cm, lat_cm, rot_deg, (px, py, _y) = res
        dist = math.hypot(tgt["x"] - px, tgt["y"] - py)
        # 반복 상한까지 갔는데 종료조건 미달이면 ✓를 찍지 않는다 — 전송성공≠동작완료.
        ok = _pose_ok(n, dist, fwd_cm, lat_cm, rot_deg)
        self._dlog(f"[AUTO] {SCENES[n]} 안무 " + ("완료 ✓" if ok else "⚠ 미달")
                   + f" — 잔여 dist={dist:.3f}m yaw={rot_deg:+.1f}° "
                     f"횡={lat_cm:+.1f}cm 전진={fwd_cm:+.1f}cm"
                   + (f" [{stop_why}]" if stop_why else ""))
        _rsn = "완료" if ok else "미달"
        if stop_why:
            _rsn = f"{_rsn} — {stop_why}"
        return _result(ok, _rsn, res)

    def _maybe_base_nudge(self, ex: float, dist):
        """좌우 픽셀 오차 → 안전 확인 후 베이스 소폭 전/후진 (별도 스레드)."""
        with state_lock:
            enabled  = state["base_align"] and state.get("authority", False)
            pressing = state["pressing"]
            travel   = state["base_travel"]
        if not enabled or pressing or self._nudging:
            return
        # 🔴 평행 먼저 — 위 ALIGN_TILT_FIRST_DEG 주석이 근거다(2026-11-05 실측).
        #   교착 방지 세 겹. 하나라도 빼면 "아무것도 안 움직이는" 상태가 된다:
        #     ① 회전 예산(_rot_budget_ok)이 남아 있을 때만 보류한다
        #     ② 팔이 접혀 있을 때만 — 회전 게이트는 뻗은 팔로는 회전을 거부한다
        #        (회전이 팔을 접으므로 접근을 통째로 버리게 되기 때문)
        #     ③ 보류 자체에 시간 상한 — 넘으면 기울어진 채로라도 횡정렬을 진행한다
        with state_lock:
            _tilt_n = state["wall_tilt"]
            _flat_n = state["wall_flat"]
            _ext_n  = state["arm_ext"]
        if (_flat_n and _tilt_n is not None
                and abs(_tilt_n) > ALIGN_TILT_FIRST_DEG
                and self._rot_budget_ok()
                and (_ext_n is None or _ext_n < 0.05)):
            _t0 = getattr(self, "_align_defer_ts", 0.0) or time.time()
            self._align_defer_ts = _t0
            if time.time() - _t0 < ALIGN_TILT_DEFER_MAX_SEC:
                if not getattr(self, "_align_defer_logged", False):
                    self._align_defer_logged = True   # 틱마다 찍지 않는다(_set_align_note 가 로그도 남긴다)
                    self._set_align_note(
                        f"벽 기울기 {_tilt_n:+.1f}° — 수직 정렬을 먼저 한다 (X정렬 보류)")
                return
            if not getattr(self, "_align_defer_gaveup", False):
                self._align_defer_gaveup = True
                self._set_align_note(
                    f"수직 정렬을 {ALIGN_TILT_DEFER_MAX_SEC:.0f}초 기다렸으나 기울기 "
                    f"{_tilt_n:+.1f}° 가 안 줄었다 — 기울어진 채로 X정렬 진행")
        else:
            self._align_defer_ts = 0.0
            self._align_defer_logged = False
            self._align_defer_gaveup = False
        # ── 수렴 추적 (2026-11-12) ──────────────────────────────────────────
        # 아래 예산 게이트가 "줄고 있는 중인데 끊긴" 것인지 가리기 위한 재료.
        # 예산 리셋(travel 이 줄어든 순간 = /select·토글·씬전환)을 새 시도의 시작으로
        # 본다 — 리셋 지점이 네 군데라 거기마다 손대지 않고 여기서 감지한다. 그래야
        # 리셋 경로가 하나 더 생겨도 이 추적이 조용히 틀리지 않는다.
        _tv_prev = getattr(self, "_conv_tv_prev", None)
        if _tv_prev is None or travel < _tv_prev - 1e-9:
            self._conv_ex_first = abs(ex)
            self._conv_ex_best  = abs(ex)
            self._conv_logged   = False
        self._conv_tv_prev = travel
        self._conv_ex_best = min(getattr(self, "_conv_ex_best", abs(ex)), abs(ex))
        # 🔴 절대 상한을 먼저 본다 — 이쪽은 회전으로 리셋되지 않는다.
        #   순서가 중요하다: 연장 예산(BASE_TRAVEL_CONV_MAX)이 이 검사를 넘어설 수
        #   없다는 보장이 "먼저 본다" 에서 나온다.
        with state_lock:
            _tot = state.get("base_travel_total", 0.0)
        if _tot >= BASE_TRAVEL_HARD_MAX:
            with state_lock:
                state["base_align"] = False
                state["align_auto_off"] = True
            self._set_align_note(
                f"절대 누적 {_tot*100:.0f}cm 초과 — X정렬 OFF. 회전 리셋을 포함한 "
                f"상한({BASE_TRAVEL_HARD_MAX*100:.0f}cm)이다. 주차 위치를 옮겨야 한다.")
            return
        if travel >= BASE_TRAVEL_MAX:
            # 🔴 2026-11-12 — 수렴 중이면 BASE_TRAVEL_CONV_MAX 까지 연장한다.
            #   근거·안전 부등식은 그 상수 주석에 있다. 조건 셋을 **모두** 만족해야 한다:
            _first = getattr(self, "_conv_ex_first", 0.0)
            _best  = getattr(self, "_conv_ex_best", 0.0)
            _conv  = (travel < BASE_TRAVEL_CONV_MAX          # ① 연장 상한 안
                      and _first >= 2.0 * max(_best, 1.0)    # ② 최초 대비 절반 이하로 줄었다
                      and abs(ex) <= _best + 4.0)            # ③ 지금도 최소치 근처(발산 아님)
            #   ②가 없으면 "처음부터 오차가 작았는데 15cm 를 쓴" 경우까지 연장된다 —
            #     그건 수렴이 아니라 다른 고장(기울기·px환산·바퀴 미끄럼)이고 더 가면 악화다.
            #   ③이 없으면 한 번 좋았다가 발산한 경우에 연장이 붙는다. 허용 ±8px 보다
            #     살짝 넉넉한 4px 를 둔 것은 진동 1틱으로 연장이 끊기지 않게 하려는 것.
            if _conv:
                if not getattr(self, "_conv_logged", False):
                    self._conv_logged = True   # 틱마다 찍지 않는다(_set_align_note 가 로그도 남긴다)
                    self._set_align_note(
                        f"누적 {travel*100:.0f}cm — 기본 예산 {BASE_TRAVEL_MAX*100:.0f}cm 를 "
                        f"넘었지만 오차가 {_first:.0f}→{abs(ex):.0f}px (최소 {_best:.0f}px)로 "
                        f"수렴 중 — {BASE_TRAVEL_CONV_MAX*100:.0f}cm 까지 연장한다")
            else:
                # 상한 도달 → X정렬 자동 OFF (메시지 반복 방지). 재활성화하면 누적 리셋됨.
                with state_lock:
                    state["base_align"] = False
                    state["align_auto_off"] = True   # 예산 소진 OFF — 사용자 OFF와 구분,
                                                     # 새 타겟 선택 시 자동 재활성 대상
                # 숫자를 싣는다 — "왜 실패했나"가 예산 부족인지 발산인지 로그만으로 갈리게.
                self._set_align_note(
                    f"누적 이동 {travel*100:.0f}cm 초과 — X정렬 자동 OFF "
                    f"(오차 {_first:.0f}→{abs(ex):.0f}px, 최소 {_best:.0f}px). "
                    "로봇 주차 위치를 옮긴 뒤 다시 켜세요. (새 타겟 선택 시 자동 복구)")
                return
        d = dist if (dist and 0.1 < dist < 1.0) else 0.30
        # 이득 0.7: 오차 전부가 아니라 70%만 이동 (과보정→반대편 튐→진동 방지)
        move_m = BASE_X_SIGN * ex * d / 420.0 * 0.7
        move_m = max(-BASE_STEP_MAX, min(BASE_STEP_MAX, move_m))
        if abs(move_m) < 0.004:                         # 4mm 미만은 무시
            return
        self._nudging = True
        threading.Thread(target=self._do_nudge, args=(move_m,), daemon=True).start()

    def _do_nudge(self, move_m: float):
        try:
            direction = 1.0 if move_m > 0 else -1.0
            side = "전방" if direction > 0 else "후방"
            # 기록 전용 — 정지 판단·제어 로직에는 안 쓴다(이동 제어는 이번에 무변경).
            # _base_move(odom 폐루프)와 같은 방식으로 odom 을 찍어 "명령 vs 실이동"을
            # 로그에 나란히 남긴다. 2026-10-06: 지금까지 이 로그(`[ALIGN] 이동 +2.0cm`)는
            # moved(추정치)도 아니고 move_m(명령값) 그대로였다 — 실이동을 한 번도 안 쟀다.
            start_xy = self._odom_xy
            with state_lock:
                guard_off = state["guard_off"]
            if not guard_off:
                clear = self._clearance(direction)
                if clear is None:
                    # 문구에 세 경우를 같이 적는다 — None 은 "스캔 없음", "스캔이
                    # 늙음(라이다 멈춤)", "섹터의 유효 레이 0개(전부 자기몸/무효)"
                    # 셋이다(_clearance 주석). 하나만 적으면 나머지일 때 운영자가
                    # 엉뚱한 곳을 의심한다. 늙은 경우는 [SCAN] 로그에 나이가 찍힌다.
                    self._set_align_note(
                        "이동 방향 여유를 확인할 수 없음 "
                        "(라이다 미수신·스캔 늙음 또는 섹터 전부 근접) "
                        "— 이동 불가"); return
                # 이동량 비례 가드: 이동 후에도 CLEAR_MARGIN 이격이 남으면 허용
                if clear < abs(move_m) + CLEAR_MARGIN:
                    self._set_align_note(
                        f"⚠ {side} {clear:.2f}m — 막힘, 이동 보류 "
                        f"(필요 {abs(move_m)+CLEAR_MARGIN:.2f}m)"); return

            # 🔴 odom 폐루프로 바꾼다 (2026-11-05). 종전 개루프(시간 제어)는 **작은 걸음을
            #   바퀴에 전달하지 못했다.** 그날 ① 호출 실측:
            #       명령 3.8cm → odom 2.6cm (68%)   |  명령 1.0cm → odom 0.1cm (10%)
            #       명령 4.0cm → odom 2.8cm (70%)   |  명령 0.7cm → odom 0.0cm ( 0%)
            #       명령 2.1cm → odom 0.9cm (43%)   |  명령 0.5cm → odom 0.0cm ( 0%)
            #     걸음 ≥2cm 평균 64% / 걸음 <2cm 평균 **5%**. 정조준 오차가 -20px → -12px
            #     에서 멈췄고(허용 ±8px) 4px 를 못 메워 `⚠ 자동정렬 실패` 로 끝났다.
            #   🔴 기전은 정지마찰보다 **가속 램프**가 더 잘 설명한다(베이스 가속 0.12 m/s² 고정).
            #     명령 시간을 `거리/BASE_SPEED` 로 잡으면 짧은 걸음은 **등속에 도달하기 전에
            #     끝난다** — 0.04 m/s 까지 올라가는 데만 0.33초가 걸리는데 0.5cm 명령의
            #     지속시간은 0.125초다. 램프 구간 거리는 ½·a·t² 이라:
            #         명령 1.0cm(0.25s) → 램프 거리 ≈ 3.8mm   (실측 odom 1mm)
            #         명령 4.0cm(1.00s) → 램프+등속 ≈ 33mm    (실측 odom 28mm)
            #     짧을수록 비율이 급격히 나빠지는 관측과 부호·크기가 맞는다.
            #   🔴 새로 만드는 것이 아니다 — `_base_move` 가 **이미** 같은 이유로 폐루프다:
            #     "시간 제어는 정지마찰 때문에 5mm 명령→2mm 실주행 같은 언더슈트 발생 —
            #      실측". ALIGN(_do_nudge)만 그 수정을 못 받고 있었다.
            #   odom 이 없으면 종전과 똑같은 시간 기준으로 떨어진다(_base_move 와 같은 폴백).
            #   이동 중 여유 감시(CLEAR_MARGIN)는 그대로 둔다 — 그건 _base_move 보다 낫다.
            msg = Twist(); msg.linear.x = direction * BASE_SPEED
            t0 = time.time()
            aborted = False
            reached = False
            # 정지마찰을 뚫을 시간을 준다. 도달하면 즉시 멈추므로 평소엔 다 안 쓴다.
            timeout = abs(move_m) / BASE_SPEED * 3.0 + 1.0
            while time.time() - t0 < timeout:
                if not guard_off:
                    c = self._clearance(direction)       # 이동 중에도 계속 감시
                    # 🔴 못 재는 것도 정지 사유다 (2026-11-30). 종전
                    #   `c is not None and c < CLEAR_MARGIN` 은 **못 재면 계속
                    #   갔다.** 출발 전에는 None 이면 거부하는데(위 `clear is None`)
                    #   이동 중에는 통과시키는 비대칭이었고, 라이다가 도중에 멈추면
                    #   감시가 조용히 꺼졌다. 멈추는 비용은 걸음 하나를 다시 재는
                    #   것이고, 못 재면서 가는 비용은 사람이다.
                    #   (이 블록은 guard_off=False 일 때만 돈다 — 자동 여정은 리스를
                    #    쥐는 동안 guard_off=True 라 여기 안 들어온다. 수동 운전과
                    #    리스 반납 후 경로가 대상이다.)
                    if c is None or c < CLEAR_MARGIN:    # 최소 이격 침범/모름 → 즉시 정지
                        self._set_align_note(
                            f"⚠ 이동 중 {side} 막힘 — 즉시 정지"
                            if c is not None else
                            f"⚠ 이동 중 {side} 여유를 확인할 수 없음 — 즉시 정지 "
                            "(라이다 미수신·스캔 늙음 또는 섹터 전부 근접)")
                        aborted = True
                        break
                if start_xy is not None and self._odom_xy is not None:
                    _dx = self._odom_xy[0] - start_xy[0]
                    _dy = self._odom_xy[1] - start_xy[1]
                    if (_dx * _dx + _dy * _dy) ** 0.5 >= abs(move_m):
                        reached = True
                        break                            # 실거리 도달 → 정지
                elif time.time() - t0 > abs(move_m) / BASE_SPEED:
                    break                                # odom 없음 → 시간 기준 폴백
                self._cmd_pub.publish(msg)
                time.sleep(1 / 15)
            self._cmd_pub.publish(Twist())               # 정지
            # odom 실이동 — 이제 **기록만이 아니다** (아래 누적에 쓴다).
            _od = None
            odom_txt = ""
            if start_xy is not None and self._odom_xy is not None:
                _dx = self._odom_xy[0] - start_xy[0]
                _dy = self._odom_xy[1] - start_xy[1]
                _od = (_dx * _dx + _dy * _dy) ** 0.5
                odom_txt = f" / odom {_od * 100:.1f}cm"
            # 🔴 누적(=16cm 예산)을 **실이동**으로 센다. 종전에는 `속도 × 경과시간` 추정치였고
            #   그래서 **안 움직인 이동으로 예산이 깎였다** — 그날 ① 에서 12.1cm 가 깎였는데
            #   odom 실이동은 3.5cm 였다. 그리고 이 둘은 묶여 있다: 폐루프는 정지마찰과
            #   싸우느라 경과시간이 최대 3배가 되므로, 그 추정치를 그대로 쓰면 예산이 3배
            #   빨리 탄다. 폐루프와 이 회계는 **같이** 바꿔야 한다.
            if reached:
                moved = abs(move_m)                      # 목표 도달 — 명령량만큼 움직였다
            elif _od is not None:
                moved = min(_od, abs(move_m))            # 중단/시간초과 — 실측값(상한 명령량)
            else:
                moved = min(abs(move_m), BASE_SPEED * (time.time() - t0))   # odom 없음(종전)
            with state_lock:
                state["base_travel"] += moved
                state["base_travel_total"] += moved          # 리셋 안 되는 쪽
                tv = state["base_travel"]
            if not aborted:
                self._set_align_note(
                    f"이동 {move_m*100:+.1f}cm{odom_txt} (누적 {tv*100:.1f}cm)")
            # "이동 후" 프레임의 인식이 나올 때까지 대기 — 낡은 오차로 또 이동(진동) 방지
            end_t = time.time()
            while (getattr(self, "_last_infer", 0) < end_t + 1.0
                   and time.time() - end_t < 4.0):
                time.sleep(0.1)
        finally:
            self._nudging = False

    def _dlog(self, msg: str):
        """판단/행동 로그: ROS 터미널 + 웹 로그 패널 + 진단 파일에 동시 기록."""
        self.get_logger().info(msg)
        with state_lock:
            _DECISIONS.append(f"{time.strftime('%H:%M:%S')} {msg}")
        # 진단 파일(robot_diag)에도 보존 — 인식/판단 이벤트를 사후 수치분석용으로
        # 파일에 남긴다. 디스크 I/O는 반드시 state_lock '밖'에서(디스크 정체 시
        # 앱 전체가 락에 묶여 동결되던 지점 — 반복 사고). _diaglog는 모듈 전역.
        if _diaglog:
            # echo=False: _dlog가 이미 get_logger().info로 터미널에 찍는다.
            # echo 기본 True면 print까지 나가 같은 줄이 대시보드에 2번 뜬다.
            try: _diaglog.log("DEC", msg, echo=False)
            except Exception: pass

    def _may_explore(self) -> bool:
        """탐색성 이동(스캔·시크·군집접근·회전)의 공통 관문 — 난투극 방지.
        조건: 직전 동작 완료 + 마지막 이동 후 2.5초 경과 + 정지 상태 인식 1회 확보.
        (여러 서브시스템이 각자 쿨다운으로 겹쳐 움직이던 것을 전역 1개로 통합)"""
        now = time.time()
        if not self._goal_done:
            return False
        if now - getattr(self, "_last_motion_ts", 0) < 2.5:
            return False
        if getattr(self, "_last_infer", 0) < getattr(self, "_last_motion_ts", 0) + 0.8:
            return False
        return True

    def _on_joints(self, msg):
        self._last_joint_state = msg   # 스냅샷용 — 전체 name/position (오프라인 FK 보험)
        for name, pos in zip(msg.name, msg.position):
            if name == "joint_lift":
                with state_lock: state["lift"] = pos
            elif name == "joint_wrist_yaw":
                with state_lock: state["yaw"] = pos
            elif name == ARM_JOINT:
                with state_lock: state["arm_ext"] = pos
                # 이 값이 언제 잰 것인지. joint_states가 끊기면 state["arm_ext"]는
                # 옛값 그대로 남는데, 그 값을 기준으로 ±5cm를 재면 상한이 무의미해진다
                # (실제 0.05m인데 0.45m로 알고 있으면 '5cm'가 40cm 이동이 된다).
                self._arm_ext_mono = time.monotonic()

    def _on_depth(self, msg):
        """aligned depth 프레임 저장. color와 동일하게 회전 보정해 좌표계를 맞춤."""
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                (msg.height, msg.width))
            # 스냅샷용 — 회전 적용 "전" 센서 네이티브(#P6, grip color·camera_info와 축 일치).
            # 거리 샘플링용 self._depth_frame(회전 적용본, 아래)과는 별개 경로.
            depth_native = arr.copy()
            # 도착 시각(고립 관측용) — _depth_lock '밖' 단순 대입. float 대입은
            # GIL 원자라 락이 필요 없고, 락 범위를 넓히면 depth 경로가 더 잘 막힌다.
            self._last_depth_frame_mono = time.monotonic()
            # color와 동일한 회전 적용 → 거리 샘플링 좌표계 일치
            with state_lock:
                rot = state["rot_grip"]
            arr = _rotate_steps(arr, rot)
            with self._depth_lock:
                self._depth_frame = arr
                self._depth_stamp = msg.header.stamp
                self._last_grip_depth_native = depth_native

            # 벽 평행도 측정: 중앙 가로 띠의 10개 지점 depth를 직선에 fit.
            # 모든 점이 직선 ±2cm 안이면 "평면(벽)"으로 인정하고 기울기 계산,
            # 잔차가 크면(사람/물건이 튀어나옴 등) "평면 아님"으로 표시 거부.
            h, w = arr.shape
            band = arr[h//2 - 25:h//2 + 25, :]
            xs, ds = [], []
            for x0 in np.linspace(w * 0.25, w * 0.75, 10).astype(int):
                p = band[:, max(0, x0 - 8):x0 + 8]
                v = p[(p > 100) & (p < 1200)]          # 0.1~1.2m 만 신뢰
                if len(v) > 30:
                    xs.append(float(x0))
                    ds.append(float(np.median(v)) / 1000.0)
            tilt, flat = None, None
            if len(xs) >= 7:
                a, b = np.polyfit(xs, ds, 1)           # d ≈ a·x + b
                resid = np.abs(np.polyval((a, b), xs) - np.array(ds))
                flat = bool(resid.max() < 0.02)
                if flat:
                    d_mean = float(np.mean(ds))
                    fx = w * 0.527                     # HFOV≈87° 근사 초점거리(px)
                    tilt = float(np.degrees(np.arctan(a * fx / d_mean)))
            with state_lock:
                state["wall_tilt"] = round(tilt, 1) if tilt is not None else None
                state["wall_flat"] = flat
            if flat and tilt is not None:
                if not hasattr(self, "_tilt_hist"):
                    self._tilt_hist = collections.deque(maxlen=6)
                self._tilt_hist.append((time.time(), tilt))

            # depth 컬러맵 표시 (3프레임마다 = ~5Hz, 부하 최소화)
            # 가까움=파랑 → 멂=빨강 (0~1.5m 정규화), 측정불가=검정
            self._depth_viz_i = getattr(self, "_depth_viz_i", 0) + 1
            if self._depth_viz_i % 3 == 0:
                d8  = np.clip(arr.astype(np.float32) / 1500.0 * 255, 0, 255).astype(np.uint8)
                vis = cv2.applyColorMap(d8, cv2.COLORMAP_JET)
                vis[arr == 0] = (0, 0, 0)
                _, jpeg = cv2.imencode(".jpg", vis)
                with state_lock:
                    state["jpeg_frame_depth"] = jpeg.tobytes()
        except Exception as e:
            self.get_logger().warn(f"depth 오류: {e}")

    def _depth_at(self, x_disp: int, y_disp: int) -> float | None:
        """
        표시 프레임(640x480) 좌표 → depth 배열 좌표로 변환 후
        11x11 패치 중앙값 거리(m) 반환. 측정 불가 시 None.
        """
        with self._depth_lock:
            d = self._depth_frame
        if d is None:
            return None
        h, w = d.shape
        lb = self._letterbox
        if lb is not None:
            # 레터박스 역변환: 표시 좌표 → 원본(=depth) 좌표
            scale, off_x, off_y = lb
            u = int((x_disp - off_x) / scale)
            v = int((y_disp - off_y) / scale)
        else:
            u = int(x_disp * w / IMAGE_W)
            v = int(y_disp * h / IMAGE_H)
        u = max(0, min(u, w - 1))
        v = max(0, min(v, h - 1))
        patch = d[max(0, v - 5):v + 6, max(0, u - 5):u + 6]
        valid = patch[patch > 0]
        if len(valid) < 5:
            return None
        D = float(np.median(valid)) / 1000.0
        # D405 근거리 특화: 5cm~1.5m 범위만 신뢰
        # (주의: 1.5m 밖도 None → "depth 유효"는 곧 "1.5m 이내 실측"을 의미)
        return D if 0.05 < D < 1.5 else None

    def _is_press_ready(self) -> bool:
        """정조준 + 누르기 가능 거리 = '클릭 대기' 상태 (히스테리시스 래치).
        이때는 모든 자동 이동을 동결한다 — 사용자가 누를 표적이 움직이면
        클릭 타이밍을 잡을 수 없음. 클릭하면 press 시퀀스가 이어받는다."""
        with state_lock:
            return bool(state["centered"] and state.get("press_ready"))

    # ── 표 고정 모드의 세로 행 게이트 (2026-11-16) ───────────────────────────
    # 표에 고정하면 조준선은 **타겟 행 위**에 온다. 2026-11-13 실측이 그걸 보여준다:
    # 타겟 '3'(행0, lift 0.98~1.00 = 표값 0.991)일 때 같은 행의 '문열림'이 ey=-6px
    # 로 조준선에 얹혀 있었다. 그런데 잠금은 ey=+60px(+44mm, 한 행 아래) 박스에
    # 걸려 45초 타임아웃까지 거기 앉아 있었다 — 그 박스는 OCR 이 '2'로도 읽은,
    # 물리적으로 '2'인 버튼이다 (13:35:35 한 프레임에 '2'@(336,312)와
    # '3'@(334,314)가 2px 차이로 공존. 그 창에 모양추론(S) 표식은 0건 =
    # 격자 밀림이 아니라 진짜 OCR 오독이었다).
    #
    # 원인은 잠금 생성 조건이 `belief >= 0.45` **하나**였고 위치 검사가 전혀
    # 없었던 것이다. 그래서 "조준선에서 반 행 간격 이상 벗어난 라벨은 다른 행의
    # 버튼에 붙은 것"이라는 검사를 후보 단계에 넣는다. 높이는 이미 표가 정하므로
    # 이 게이트는 높이를 바꾸지 않는다 — 잠금이 엉뚱한 행에 앉는 것만 막는다.
    #
    # 실측 판별 (2026-11-13 차내 전 프레임 중 lift 가 표값 ±8mm 인 93프레임):
    #   기각 22건 = **전부 실패 사례**
    #     '1' 13:15:21~27  ex=+133  +43mm  (딴 버튼, 7초 허비 후 스스로 이동)
    #     '3' 13:33:20~24  ex=-178  -56mm  (딴 버튼, 그 여정 (5) 정렬 3/3 실패)
    #     '3' 13:35:30~56  ex=  +0  +44mm  (한 행 아래 '2', 45초 타임아웃)
    #   통과 71건에 **성공 누르기 프레임이 전부** 포함
    #     '5' 14:13:55~14:14:00  22/22 통과 (최대 4.8mm) — 그 여정은 끝까지 성공
    #     '1' 13:15:43~49  최종 잠금 전부 통과 (<=6.0mm)
    # 문턱은 PRESS_EY_MAX_MM(19mm)이 아니라 **반 행 간격**이다. 19mm 로 조이면
    # 접근 중의 정상 드리프트(13:15:38~41 에서 -23mm)까지 기각한다.
    # 남는 위험 하나: 표의 행 높이 자체가 틀리면 올바른 후보가 영구 기각된다.
    # 조용히 막히지는 않는다 — `[ROW] ... 후보 기각` 이 5초마다 찍히고, 그 뒤는
    # 기존 45초 타임아웃 -> 사용자 확인 경로가 그대로 받는다.
    def _row_gate_ok(self, det, tgt):
        """후보 박스가 타겟 **행** 위에 있는지 세로로만 검사. 고정 모드 아니면 True."""
        if _lift_pin()[0] is None:
            return True          # 표를 모른다 = 고정 모드 아님 -> 기존 동작 그대로
        ri = _row_of_label(tgt)
        if ri is None or _lift_for_row(ri, len(_layout_rows)) is None:
            return True          # 행 모델 밖(승강장 ^/s, 배치 변경) -> 검사 안 함
        b = det.get("box") or {}
        cy = (b.get("y1", 0) + b.get("y2", 0)) / 2
        d = self._depth_at(int((b.get("x1", 0) + b.get("x2", 0)) / 2), int(cy))
        _, oy = _aim_offsets(d)          # d=None 이면 _aim_offsets 가 기본값 처리
        mm = _ey_mm(cy - (CY + oy), d)
        half_mm = min(LIFT_ROW_PITCH_M) * 1000.0 / 2.0      # 28.4mm
        if abs(mm) <= half_mm:
            return True
        if time.time() - getattr(self, "_row_gate_ts", 0.0) > 5.0:
            self._row_gate_ts = time.time()
            self._dlog(f"[ROW] '{tgt}' 후보 기각 — 조준선에서 {mm:+.0f}mm "
                       f"(반 행 간격 {half_mm:.0f}mm 초과) = 다른 행의 버튼. "
                       f"표 고정 중이므로 타겟 행은 조준선이다")
        return False

    def _apply_button_map(self, detections, raw_dets, place0):
        """버튼 맵 정합: 탐지 박스들을 실물 배치(_layout_rows)에 사상해서
        글자가 안 읽힌 버튼의 정체를 위치로 확정한 합성 탐지를 추가.

        오독 앵커 방어 3중:
        ① 모양 모순 — 앵커 가설로 사상했을 때 격자 밖으로 나가는 박스는 감점
        ② belief 가중 투표 — 여러 앵커가 충돌하면 (읽힌 글자들의 일치 합)이 큰 가설 승
        ③ 2프레임 연속 같은 정합일 때만 발동 — 지나가는 오독 1방 무시
        """
        rows = _layout_rows
        if place0 != "cab" or not rows:
            return detections
        boxes = [d for d in raw_dets if d.get("score", 0) >= 0.4]
        # ③ depth 유효 박스가 3개+면 depth 미측정 박스는 격자에서 제외 —
        # 원거리 오탐(멀리 있는 '6', depth None으로 1.5m 필터 통과)이 격자·피치를
        # 오염시키던 것 방지. 유효 박스가 적으면(depth 전반 실패) 기존 동작 유지
        _bv = [d for d in boxes
               if self._depth_at(int((d["box"]["x1"] + d["box"]["x2"]) / 2),
                                 int((d["box"]["y1"] + d["box"]["y2"]) / 2))
               is not None]
        if len(_bv) >= 3:
            boxes = _bv
        if len(boxes) < 3:
            return detections
        # 1) 버튼 피치(간격) 추정 — 픽셀 기하 정합의 자(尺).
        # 순번(몇 번째 박스) 기반이 아니라 픽셀 거리 기반이라, 그리퍼가 일부
        # 버튼을 가려도 나머지 박스의 셀 판정이 밀리지 않는다 (가림 면역).
        bs = sorted(boxes, key=lambda d: (d["box"]["y1"] + d["box"]["y2"]) / 2)
        med_w = float(np.median([d["box"]["x2"] - d["box"]["x1"] for d in boxes]))
        med_h = float(np.median([d["box"]["y2"] - d["box"]["y1"] for d in boxes]))
        tol = max(10.0, med_h * 0.7)
        obs_rows: list = []
        for d in bs:
            cy = (d["box"]["y1"] + d["box"]["y2"]) / 2
            if obs_rows and abs(cy - obs_rows[-1]["cy"]) <= tol:
                obs_rows[-1]["items"].append(d)
                n = len(obs_rows[-1]["items"])
                obs_rows[-1]["cy"] += (cy - obs_rows[-1]["cy"]) / n
            else:
                obs_rows.append({"cy": cy, "items": [d]})
        xg, yg = [], []
        for r in obs_rows:
            cs = sorted((d["box"]["x1"] + d["box"]["x2"]) / 2 for d in r["items"])
            xg += [b - a for a, b in zip(cs, cs[1:])]
        rcys = [r["cy"] for r in obs_rows]
        yg = [b - a for a, b in zip(rcys, rcys[1:])]
        pitch_x = float(np.median(xg)) if xg else med_w * 1.6
        pitch_y = float(np.median(yg)) if yg else med_h * 1.6
        if pitch_x < med_w * 0.8:   # 겹침 등 비정상 측정 방어
            pitch_x = med_w * 1.6
        if pitch_y < med_h * 0.8:
            pitch_y = med_h * 1.6

        def _ctr(d):
            return ((d["box"]["x1"] + d["box"]["x2"]) / 2,
                    (d["box"]["y1"] + d["box"]["y2"]) / 2)

        # 2) 앵커: 읽힌 글자가 배치에 존재하는 탐지 (belief 0.45+)
        cell_of = {tok: (ri, ci) for ri, row in enumerate(rows)
                   for ci, tok in enumerate(row) if tok.strip()}
        anchors = [(d, d.get("text", "").strip()) for d in detections
                   if d.get("text", "").strip() in cell_of
                   and d.get("belief", 0) >= 0.45]
        if not anchors:
            # ── 앵커 우선 규칙: 최근(15초)에 앵커 기반 정합이 커밋됐다면 모양
            # 전용 정합은 개입 금지. 앵커는 급이 다른 증거인데, 앵커 판독 주기
            # (5~7초 실측) 사이사이에 모양 셔플이 맵을 덮어써 타겟 예상 위치가
            # 반 칸씩 점프 → 서보 무한 왕복을 만들던 것 차단
            # (2026-07-24 실측: 아랫줄 '4' 1분51초 수렴 실패, lift 0.87↔0.92 왕복)
            if time.time() - getattr(self, "_map_anchored_ts", 0.0) < 15.0:
                self._map_streak = 0
                return detections
            # ── 모양 전용 정합 (판독 가뭄 폴백) ──────────────────────────────
            # 글자가 하나도 안 읽혀도 박스 패턴이 배치와 "유일하게" 끼워 맞으면
            # 라벨 추론. 실측 동기: 차내에서 박스 5개가 배치 패턴 그대로 잡혔는데
            # 앵커 부재로 몇 분간 침묵 (2026-07-15 11:21). 채택 조건이 앵커
            # 정합보다 훨씬 엄격: 하드 모순 0 + 유일해 + 박스 5개+ + 2프레임.
            # 라벨은 belief 0.5 + shape 표식 (화면 '?' 접두, 잠금 시 배너 표시).
            if len(boxes) < 5:
                self._map_streak = 0
                return detections
            fits = []
            b0 = boxes[0]
            b0x, b0y = _ctr(b0)
            for tok0, (r0, c0) in cell_of.items():
                # 가설: "박스0 = 셀 (r0,c0)" — 전 박스가 무모순으로 들어맞아야 생존
                assign: dict = {}
                ok = True
                for bd in boxes:
                    bx, by = _ctr(bd)
                    fc = c0 + (bx - b0x) / pitch_x
                    fr = r0 + (by - b0y) / pitch_y
                    c2, r2 = round(fc), round(fr)
                    if (abs(fc - c2) > 0.35 or abs(fr - r2) > 0.35
                            or not (0 <= r2 < len(rows) and 0 <= c2 < len(rows[r2]))
                            or not rows[r2][c2].strip()
                            or (r2, c2) in assign):
                        ok = False
                        break
                    assign[(r2, c2)] = bd
                if ok and len(assign) >= 5:
                    key = tuple(sorted(rc for rc in assign))
                    if key not in [k for k, _ in fits]:
                        fits.append((key, assign))
            if len(fits) != 1:
                if time.time() - getattr(self, "_shape_log_ts", 0) > 8.0:
                    self._shape_log_ts = time.time()
                    self._dlog("[MAP] 모양 정합 보류 — "
                               + (f"배치 일치 {len(fits)}가지 (모호)" if fits
                                  else "무모순 일치 없음")
                               + f" (박스 {len(boxes)}개, 앵커 0개)")
                self._map_streak = 0
                return detections
            _assign_s = fits[0][1]
            matched_s = [(bd, rows[r][c].strip())
                         for (r, c), bd in _assign_s.items()]
            sig = ("SHAPE",) + tuple(sorted(tok for _, tok in matched_s))
            if getattr(self, "_map_sig", None) == sig:
                self._map_streak = getattr(self, "_map_streak", 0) + 1
            else:
                self._map_sig, self._map_streak = sig, 1
            if self._map_streak < 2:
                return detections
            # 유도용 셀 좌표 (점프 가드는 앵커 정합과 동일 적용)
            (r_a, c_a), bd_a = next(iter(_assign_s.items()))
            _bax, _bay = _ctr(bd_a)
            _nc = {tok.strip(): (_bax + (ci - c_a) * pitch_x,
                                 _bay + (ri - r_a) * pitch_y)
                   for ri, row in enumerate(rows)
                   for ci, tok in enumerate(row) if tok.strip()}
            _oldc = getattr(self, "_map_cells", None)
            _acc = True
            if _oldc and time.time() - getattr(self, "_map_cells_ts", 0) < 12.0:
                _sh = set(_nc) & set(_oldc)
                if _sh and max(abs(_nc[t][0] - _oldc[t][0])
                               + abs(_nc[t][1] - _oldc[t][1]) for t in _sh) > 100.0:
                    _pd = getattr(self, "_cells_pending", None)
                    _acc = bool(_pd and all(
                        t in _nc and abs(_nc[t][0] - _pd[t][0])
                        + abs(_nc[t][1] - _pd[t][1]) < 60.0 for t in _pd))
                    if not _acc:
                        self._cells_pending = _nc
            if _acc:
                self._map_cells, self._map_cells_ts = _nc, time.time()
                self._cells_pending = None
            out = list(detections)
            _added_s = []
            for bd, tok in matched_s:
                synth = dict(bd)
                synth["text"] = tok
                synth["belief"] = 0.5
                synth["shape"] = True   # 모양 추론 표식 — 화면 '?' 접두, 잠금 배너 표시
                out.append(synth)
                _added_s.append(tok)
            if time.time() - getattr(self, "_map_log_ts", 0) > 5.0:
                self._map_log_ts = time.time()
                self._dlog(f"[MAP] 모양 전용 정합 (앵커 0, 박스 {len(boxes)}개 유일 일치, "
                           f"streak {self._map_streak}) → {', '.join(_added_s)} 위치 추론")
            return out
        # 3) 가설 채점: 앵커 셀 기준으로 각 박스의 (행,열)을 "픽셀 거리/피치"로
        # 직접 계산 → 격자점에서 벗어남/빈 칸 위/한 칸 중복 = 모순 감점,
        # 읽힌 글자와 배치 일치 = belief 가중 투표
        scored = []
        for ad, at in anchors:
            ar, ac = cell_of[at]
            ax, ay = _ctr(ad)
            assign: dict = {}
            conflicts, votes = 0.0, 0.0
            _gr_h, _gr_w = len(rows), max(len(r) for r in rows)
            for bd in boxes:
                bx, by = _ctr(bd)
                fc = ac + (bx - ax) / pitch_x
                fr = ar + (by - ay) / pitch_y
                c2, r2 = round(fc), round(fr)
                res = abs(fc - c2) + abs(fr - r2)
                # 패널 영역에서 멀리 떨어진 박스는 "무관" (감점 0) — 실물 환경의
                # 원거리 요소가 올바른 정합까지 깎아내리던 것 방지. 격자 근처
                # (앵커 기준 한 격자 폭 이내)의 이탈만 모양 모순으로 취급
                _near = (abs(fr - ar) < _gr_h + 0.6 and abs(fc - ac) < _gr_w + 0.6)
                if abs(fc - c2) > 0.35 or abs(fr - r2) > 0.35:
                    if _near:
                        conflicts += 1.0      # 격자점에서 벗어난 근처 박스 = 불일치
                    continue
                if not (0 <= r2 < len(rows) and 0 <= c2 < len(rows[r2])) \
                        or not rows[r2][c2].strip():
                    if _near:
                        conflicts += 1.0      # 격자 밖/빈 칸 위 (근처) = 모양 모순
                    continue
                if (r2, c2) in assign:
                    conflicts += 1.0          # 한 칸에 박스 둘 = 모순 (가까운 쪽 유지)
                    if assign[(r2, c2)][1] <= res:
                        continue
                assign[(r2, c2)] = (bd, res)
            matched = [(bd, rows[r][c].strip())
                       for (r, c), (bd, _) in assign.items()]
            for bd, tok in matched:
                bt = bd.get("text", "").strip()
                if bt in cell_of:
                    if bt == tok:
                        votes += bd.get("belief", 0.3)
                    else:
                        # 글자 불일치 감점은 belief 비례 — 저신뢰 오독(실물 금속에서
                        # 프레임마다 다발)이 올바른 정합 점수를 인플레이션 감점하던 것
                        # 방지. 고신뢰 판독과의 모순만 크게 친다
                        conflicts += min(1.0, bd.get("belief", 0.3))
            score = len(matched) + votes * 2.0 - conflicts * 2.0
            scored.append((score, matched, ad, at))
        # ── 모순 판독 강등 ("1이 맨 윗줄에 잡히면 안 된다" — 사용자 설계) ──
        # 자기 가설 점수가 명백히 음수 = 그 판독이 맞다면 박스들이 배치와
        # 기하적으로 모순 → 오독 확정. 삭제하지 않고 강등만: 잠금·앵커 후보
        # 제외 + 화면 회색(x접두) 표시. 오판 시에도 정보 손실 없음.
        # 안전장치: 박스 5개+(구조 증거 충분) / belief 0.8+ 판독은 불가침
        if len(boxes) >= 5:
            for score, _m, ad, at in scored:
                if score < -2.0 and ad.get("belief", 0) < 0.8 \
                        and not ad.get("suspect"):   # 문턱 -2: 경계선 아군 오사 방지
                    ad["suspect"] = True
                    if time.time() - getattr(self, "_suspect_log_ts", 0) > 5.0:
                        self._suspect_log_ts = time.time()
                        self._dlog(f"[MAP] '{at}' 판독 강등 — 위치가 배치와 모순 "
                                   "(잠금 후보 제외)")
        alive = [t for t in scored if not t[2].get("suspect")]
        if not alive:
            self._map_streak = 0
            return detections
        score, matched, ad_best, at = max(alive, key=lambda x: x[0])
        if score < 4.0 or len(matched) < 3:
            self._map_streak = 0
            return detections
        sig = tuple(sorted(tok for _, tok in matched))
        if getattr(self, "_map_sig", None) == sig:
            self._map_streak = getattr(self, "_map_streak", 0) + 1
        else:
            self._map_sig, self._map_streak = sig, 1
        if self._map_streak < 2:
            return detections
        # 앵커 기반 정합 커밋 — 이후 15초간 모양 전용 정합의 맵 개입을 차단하는 기준
        self._map_anchored_ts = time.time()
        # 맵 유도 탐색용: 모든 셀(가려진 버튼 포함)의 예상 화면 좌표 저장 —
        # 타겟이 안 보일 때 SEEK가 군집 중심 대신 이 좌표로 시야를 유도
        _axp, _ayp = _ctr(ad_best)
        _arb, _acb = cell_of[at]
        _nc = {
            tok.strip(): (_axp + (ci - _acb) * pitch_x,
                          _ayp + (ri - _arb) * pitch_y)
            for ri, row in enumerate(rows)
            for ci, tok in enumerate(row) if tok.strip()}
        # ② 점프 가드: 약한/오독 앵커가 이긴 프레임에 유도 좌표가 100px+ 점프해
        # 로봇을 엉뚱한 곳으로 끌던 것(y-119px 점프 실측, 16:40:35) 방지 —
        # 큰 점프는 연속 2회 같은 곳을 가리킬 때만 수용, 아니면 이전 좌표 유지
        _oldc = getattr(self, "_map_cells", None)
        _accept = True
        if _oldc and time.time() - getattr(self, "_map_cells_ts", 0) < 12.0:
            _shared = set(_nc) & set(_oldc)
            if _shared and max(
                    abs(_nc[t][0] - _oldc[t][0]) + abs(_nc[t][1] - _oldc[t][1])
                    for t in _shared) > 100.0:
                _pd = getattr(self, "_cells_pending", None)
                _accept = bool(_pd and all(
                    t in _nc and abs(_nc[t][0] - _pd[t][0])
                    + abs(_nc[t][1] - _pd[t][1]) < 60.0 for t in _pd))
                if not _accept:
                    self._cells_pending = _nc
        if _accept:
            self._map_cells = _nc
            self._map_cells_ts = time.time()
            self._cells_pending = None
        # 4) 아직 정체 없는 셀에 합성 탐지 부여 (진짜 관측은 건드리지 않음)
        # 강등(suspect)된 판독은 이름 선점권 없음 — 진짜 자리에 맵 라벨이 붙게
        have = {d.get("text", "").strip() for d in detections
                if not d.get("suspect")}
        out = list(detections)
        added = []
        for bd, tok in matched:
            if tok in have or bd.get("text", "").strip() == tok:
                continue
            synth = dict(bd)
            synth["text"] = tok
            synth["belief"] = max(0.5, min(0.75, bd.get("belief", 0.3)))
            out.append(synth)
            have.add(tok)
            added.append(tok)
        if added and time.time() - getattr(self, "_map_log_ts", 0) > 5.0:
            self._map_log_ts = time.time()
            self._dlog(f"[MAP] 배치 정합 (앵커 '{at}') → {', '.join(added)} 위치 확정")
        return out

    def _on_image(self, msg):
        try:
            raw   = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            # 스냅샷용 — 회전 적용 "전" 센서 네이티브(참조, 복사 아님). camera_info의 K는
            # 센서 원본 기준이라 이미지도 원본이어야 픽셀↔K가 일치(#P6). 표시/OCR/서보용
            # 회전 프레임(_raw_full, 아래)과는 별개 경로 — 그쪽은 그대로 유지.
            self._last_grip_raw = raw
            self._last_grip_stamp = msg.header.stamp
            self._last_grip_frame_mono = time.monotonic()   # 카메라 미수신 감지용
            # 회전을 리사이즈 전에 적용 → 화면/OCR/서보/depth가 모두 같은 방향 사용
            with state_lock:
                rot = state["rot_grip"]
            raw   = _rotate_steps(raw, rot)
            # 원본 고해상도 프레임 보존 — ROI/줌이 여기서 직접 잘라 진짜 디테일 확보
            self._raw_full = raw
            # [OCR 인식률] 비율 유지 리사이즈 + 레터박스 — 글자가 늘어나 찌그러지는 것 방지
            h, w  = raw.shape[:2]
            scale = min(IMAGE_W / w, IMAGE_H / h)
            nw, nh = int(w * scale), int(h * scale)
            resized = cv2.resize(raw, (nw, nh))
            frame = np.zeros((IMAGE_H, IMAGE_W, 3), dtype=np.uint8)
            off_x = (IMAGE_W - nw) // 2
            off_y = (IMAGE_H - nh) // 2
            frame[off_y:off_y + nh, off_x:off_x + nw] = resized
            # 표시 좌표 → 원본 좌표 역변환용 (depth 샘플링에 사용)
            self._letterbox = (scale, off_x, off_y)
        except Exception as e:
            self.get_logger().error(str(e))
            return

        # 매 프레임 즉시 화면 업데이트 (직전 추론 결과 바운딩박스 재사용)
        with state_lock:
            detections = state["detections"]
        annotated = self._annotate(frame, detections)
        _, jpeg = cv2.imencode(".jpg", annotated)
        with state_lock:
            state["jpeg_frame"] = jpeg.tobytes()

        # ── OCR 게이팅: 추론이 필요한 구간에서만 프레임을 보낸다 ────────────────
        _need, _gwhy = self._ocr_needed()
        if not _need:
            if getattr(self, "_ocr_gate_on", True):
                self._ocr_gate_on = False
                self._ocr_gate_ts = time.time()
                # 직전 박스를 '인식됨'으로 칠한 채 멈춰 두면 화면이 거짓말을 한다.
                # 영상은 계속 나가고 dets 만 비운다.
                with state_lock:
                    state["detections"]   = []
                    state["ocr_gated"]    = True
                    state["ocr_gate_why"] = _gwhy
                self._dlog(f"[OCR] ⏸ 추론 중지 — {_gwhy}. 영상은 그대로 나간다")
            elif time.time() - getattr(self, "_ocr_gate_ts", 0) > 30.0:
                # 30초마다 한 번은 "아직 멈춰 있다"를 남긴다 — 로그가 통째로 비면
                # 나중에 "죽은 건가 멈춘 건가"를 못 가른다.
                self._ocr_gate_ts = time.time()
                with state_lock:
                    state["ocr_gate_why"] = _gwhy
                self._dlog(f"[OCR] ⏸ 추론 중지 유지 — {_gwhy}")
            return
        if not getattr(self, "_ocr_gate_on", True):
            self._ocr_gate_on = True
            with state_lock:
                state["ocr_gated"]    = False
                state["ocr_gate_why"] = ""
            self._dlog(f"[OCR] ▶ 추론 재개 — {_gwhy}")
        # OCR 추론은 백그라운드 스레드에서 (이전 추론 중이면 건너뜀)
        # 사진모드면 추론 서버 자체가 없다 — 부르면 _infer_proc이 None이라 터진다.
        if not _no_ocr and not self._processing:
            self._processing = True
            threading.Thread(
                target=self._run_inference, args=(frame.copy(),), daemon=True
            ).start()

    def _ocr_needed(self):
        """추론(프레임 송신)을 해야 하는가 → (필요, 사유).

        게이트는 **프레임을 안 보내는 것**뿐이다. 모델은 _infer_proc(별도 프로세스)에
        상주하므로 껐다 켜는 재로딩이 없다 — 재개 첫 장이 조금 느릴 수 있어도 실측
        변동폭(2026-09-10 창 평균 429~943ms) 안에 묻힌다.

        켜는 조건 셋. 하나라도 참이면 돌린다:
          (a) press 씬 — scene 0(① 호출) / 4(⑤ 층선택). **타겟을 고르기 전에도**
              필요하다(팔레트 '인식됨' 표시와 패널 군집 추적이 그걸로 돈다).
          (b) phase == "TRACK" — 타겟 추적·정렬 중.
          (c) pressing — 누르기 시퀀스.

        🔴 (b)(c) 가 정렬 구간을 실제로 덮는가 — 2026-09-10 전수 확인:
          · `state["phase"]` 를 "SELECT" 로 되돌리는 곳은 **다섯 곳뿐**이다 —
            `_set_place`(장소 전환) · 이동 씬 ②③④⑥ 진입 · `/reset` ·
            `_revoke_authority`(제어권 회수) · press 6/6 종료.
            ①⑤ 정렬 중에는 그 다섯 중 아무것도 안 걸린다 ⇒ `_nudging`·`_base_move`·
            `_rotate_seq` 가 도는 동안에도 phase 는 TRACK 으로 유지된다.
          · press 종료에서 phase 가 먼저 SELECT 로 가고 `pressing` 은 `finally` 에서
            내려간다. 그 사이를 (c)가 덮으므로 누르기 도중에 게이트가 닫히지 않는다.
          · press 가 쓰는 `state["detections"]` 소비 지점 세 곳(start_press 검증,
            ROI, 재검증)은 전부 `pressing=True` 구간이다 ⇒ (c) 안이다.

        ⚠ scene 이 None(앱만 켜 둔 상태)이고 타겟도 없으면 게이트가 닫힌다.
          화면 영상은 그대로 나가지만 박스가 사라진다. 버튼을 하나 고르면(phase
          TRACK) 즉시 재개되고, 배지·로그가 왜 멈췄는지 말한다. 이 구간을 켜 둘지는
          운영 판단이다 — 지금은 명세대로 닫는다.
        """
        with state_lock:
            sc = state.get("scene")
            ph = state.get("phase")
            pr = bool(state.get("pressing"))
        if pr:
            return True, "누르기 진행 중"
        if ph == "TRACK":
            return True, "타겟 추적·정렬 중"
        if sc in (0, 4):
            return True, f"press 씬({SCENES[sc]})"
        _sn = "없음" if sc is None else SCENES[sc]
        return False, f"press 씬도 추적도 아님 (단계={_sn})"

    def _infer_note(self, ms, boxes):
        """추론 1회 소요를 /status에 싣고, 약 10초마다 창 집계를 한 줄 남긴다.

        추론 소요 T는 지금까지 코드 어디에도 안 찍혔다 — _last_infer는 시각만
        갱신하고 로그도 /status도 없었다. T를 모르는 채로 T에 영향 주는 손잡이
        (사진모드·스레드 상한·격리)를 돌리면 이후 판단이 전부 추측이 된다.
        박스 수를 같이 싣는 이유: predict()는 검출 1회 + 박스마다 OCR 1회라
        T가 박스 수에 비례한다. 빈 화면 T와 캐빈 T는 다른 수치다.

        재는 구간은 infer_image() 호출, 즉 '추론 IPC 구간'뿐이다 — 디지털 줌
        crop·resize·cv2.imwrite·unlink는 안 들어간다. 한 사이클이 3.0초 벽을
        얼마나 먹는지는 이 값보다 크다. 숫자를 사이클 전체로 읽지 말 것.

        사진모드(--no-ocr)에서는 이 함수가 아예 안 불려 계측이 쌓이지 않는다
        (추론을 안 하므로). /status.infer_ms가 계속 비어 있는 것은 고장이 아니다 —
        T를 재려면 정상 모드로 켤 것."""
        with state_lock:
            state["infer_ms"]    = int(round(ms))
            state["infer_boxes"] = boxes
        w = getattr(self, "_infer_win", None)
        if w is None:
            w = self._infer_win = {"t0": time.monotonic(), "n": 0,
                                   "sum": 0.0, "max": 0.0, "box": 0}
        w["n"]   += 1
        w["sum"] += ms
        w["box"] += boxes
        w["max"]  = max(w["max"], ms)
        now = time.monotonic()
        if now - w["t0"] >= INFER_LOG_PERIOD:
            self._dlog(f"[INFER] 추론 IPC 구간 {w['n']}회 — "
                       f"평균 {w['sum'] / w['n']:.0f}ms · "
                       f"최대 {w['max']:.0f}ms · 평균 박스 {w['box'] / w['n']:.1f}개")
            self._infer_win = {"t0": now, "n": 0, "sum": 0.0, "max": 0.0, "box": 0}

    def _run_inference(self, frame):
        try:
            # 디지털 줌: 중앙 crop → 2배 확대 → OCR → 좌표를 원본 기준으로 역변환
            # (작은 글자의 픽셀 수를 늘려 인식 거리를 ~2배로 확장)
            with state_lock:
                tgt0   = state["target_text"]
                phase0 = state["phase"]
                place0 = state["place"]

            def _enhance(img):
                """고품질 보간(cubic) + 언샤프 마스킹 — 확대 시 글자 경계 보존"""
                up = cv2.resize(img, (IMAGE_W, IMAGE_H),
                                interpolation=cv2.INTER_CUBIC)
                blur = cv2.GaussianBlur(up, (0, 0), 1.5)
                return cv2.addWeighted(up, 1.5, blur, -0.5, 0)

            def _crop_hi(cx0, cy0, cw0, ch0):
                """표시 좌표 사각형을 '원본 고해상도 프레임'에서 잘라 확대.
                카메라가 640x480보다 높으면 보간이 아닌 실제 디테일이 들어감."""
                rawf = getattr(self, "_raw_full", None)
                lb   = getattr(self, "_letterbox", None)
                if rawf is not None and lb is not None:
                    s, lox, loy = lb
                    rx0 = int(max(0, (cx0 - lox) / s))
                    ry0 = int(max(0, (cy0 - loy) / s))
                    rw0 = max(1, int(cw0 / s))
                    rh0 = max(1, int(ch0 / s))
                    Hf, Wf = rawf.shape[:2]
                    rx0 = min(rx0, max(0, Wf - rw0))
                    ry0 = min(ry0, max(0, Hf - rh0))
                    crop = rawf[ry0:ry0 + rh0, rx0:rx0 + rw0]
                    if crop.size:
                        return _enhance(crop)
                return _enhance(frame[cy0:cy0 + ch0, cx0:cx0 + cw0])

            # ── 타겟 집중 추적(ROI): 선택한 버튼 주변만 잘라 고배율 재인식 ──
            # (XMem식 '집중 추적'의 경량판 — 같은 OCR을 타겟 주변 crop에 재사용.
            #  숫자가 입력을 꽉 채워 인식 안정성과 박스 정밀도가 크게 오름)
            roi = None
            self._roi_round = getattr(self, "_roi_round", 0) + 1
            if (phase0 == "TRACK" and tgt0
                    and getattr(self, "_roi_miss", 0) < 2       # 2연속 놓치면 전체화면 복귀
                    and self._roi_round % 5 != 0):              # 5라운드마다 전체화면 (목록 갱신)
                e = self._det_mem.get(tgt0)
                if e and (time.time() - e["ts"]) < 3.0:
                    bb  = e["det"]["box"]
                    bcx = (bb["x1"] + bb["x2"]) / 2
                    bcy = (bb["y1"] + bb["y2"]) / 2
                    hw  = max((bb["x2"] - bb["x1"]) * 2.5, 90)  # 박스의 2.5배 반경
                    hw  = min(hw, IMAGE_W / 2)
                    hh  = hw * IMAGE_H / IMAGE_W                # 4:3 유지
                    x0  = int(max(0, min(IMAGE_W - 2 * hw, bcx - hw)))
                    y0  = int(max(0, min(IMAGE_H - 2 * hh, bcy - hh)))
                    w0, h0 = int(2 * hw), int(2 * hh)
                    if w0 >= 80 and h0 >= 60:
                        roi = (x0, y0, w0, h0)
            roi_kind = "target" if roi is not None else None

            # 타겟이 안 보이면: 숫자 군집(=패널 후보)을 자동 확대해 그 안에서 타겟 탐색
            # ("숫자들이 모여 있으면 패널이고, 내가 고른 숫자가 거기 있겠거니" — 집요 추적)
            if (roi is None and phase0 == "TRACK" and tgt0
                    and getattr(self, "_croi_miss", 0) < 2
                    and self._roi_round % 4 != 0):
                # 패널 단서(비숫자 포함 "버튼같은 것") 기반 — 원거리에서도 유효
                boxes = list(getattr(self, "_panel_boxes", []))
                if time.time() - getattr(self, "_panel_ts", 0) > 2.5:
                    boxes = []
                if len(boxes) >= 2:
                    x1s = min(b["x1"] for b in boxes); x2s = max(b["x2"] for b in boxes)
                    y1s = min(b["y1"] for b in boxes); y2s = max(b["y2"] for b in boxes)
                    ccx, ccy = (x1s + x2s) / 2, (y1s + y2s) / 2
                    hw = max((x2s - x1s) * 0.75, 110); hw = min(hw, IMAGE_W / 2)
                    hh = hw * IMAGE_H / IMAGE_W
                    x0 = int(max(0, min(IMAGE_W - 2 * hw, ccx - hw)))
                    y0 = int(max(0, min(IMAGE_H - 2 * hh, ccy - hh)))
                    w0, h0 = int(2 * hw), int(2 * hh)
                    if w0 >= 80 and h0 >= 60:
                        roi = (x0, y0, w0, h0)
                        roi_kind = "cluster"
            self._roi_last = roi   # 메인 화면 표시용

            if roi is not None:
                x0, y0, w0, h0 = roi
                ocr_input = _crop_hi(x0, y0, w0, h0)          # 원본 해상도에서 잘라 확대
            else:
                ocr_input = frame

            # (OCR 미리보기는 인식 결과 박스까지 그리기 위해 추론 후에 생성 — 아래)
            with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as f:
                tmp = f.name
            cv2.imwrite(tmp, ocr_input)
            _t_infer   = time.monotonic()
            detections = infer_image(tmp)
            _infer_ms  = (time.monotonic() - _t_infer) * 1000.0
            _infer_n   = len(detections)   # 필터 전 원본 개수 — T의 실제 비용 단위
            os.unlink(tmp)
            self._infer_note(_infer_ms, _infer_n)

            # ── 2층 분리 ──
            # raw_dets: 전체 탐지(비숫자 "?" 포함) = "버튼처럼 생긴 것" — 패널 단서용.
            #   글자를 못 읽는 원거리에서도 1단계 탐지기는 버튼 모양을 잡으므로,
            #   이 군집이 "저기가 엘리베이터 패널이다"의 근거가 된다.
            # detections: 숫자만 = 신원 확정 — UI 팔레트·타겟 서보·press용.
            raw_dets   = [d for d in detections if d.get("score", 0) >= 0.4]
            # 유효 라벨 = 층수 숫자(1~2자리) + 호출/문 기호 (^=▲, s=▼ 추정, <>=문)
            SYMBOL_ALLOW = {"^", "s", "<", ">"}
            def _valid_label(t):
                t = t.strip()
                return (t.isdigit() and len(t) <= 2) or t in SYMBOL_ALLOW
            detections = [d for d in raw_dets if _valid_label(d.get("text", ""))]
            # 진단: 처음 보는 라벨은 로그에 (화살표가 실제 무슨 토큰인지 확정용)
            if not hasattr(self, "_seen_labels"):
                self._seen_labels = set()
            for d in raw_dets:
                _t = d.get("text", "").strip()
                if _t and _t not in self._seen_labels:
                    self._seen_labels.add(_t)
                    self._dlog(f"[OCR] 새 라벨 관측: '{_t}' "
                               f"(belief {d.get('belief', 0):.2f})")

            # 타겟이 이번 라운드에 안 잡혔으면 그 순간의 OCR 입력을 스냅샷 저장
            # → 브라우저에서 /fail.jpg 로 열어 "모델이 뭘 보고 놓쳤는지" 직접 확인
            if tgt0 and not any(d["text"] == tgt0 for d in detections):
                _, _fj = cv2.imencode(".jpg", ocr_input)
                with state_lock:
                    state["jpeg_fail"] = _fj.tobytes()

            # ── OCR 미리보기: 인식 박스 + 조준 눈금을 그려서 노출 ──
            # (박스는 아직 OCR 입력 좌표계 — 확대 화면 위에 그대로 그리면 됨)
            preview = ocr_input.copy()
            # 후보지(버튼같은 것, 비숫자 포함)도 회색으로 표시 — 확대 화면에서
            # 모델이 어디서 버튼 모양을 잡는지 보이게
            for d in raw_dets:
                bb = d["box"]
                cv2.rectangle(preview, (int(bb["x1"]), int(bb["y1"])),
                              (int(bb["x2"]), int(bb["y2"])), (140, 140, 140), 1)
            for d in detections:
                bb = d["box"]
                px1, py1 = int(bb["x1"]), int(bb["y1"])
                px2, py2 = int(bb["x2"]), int(bb["y2"])
                pc = (0, 0, 255) if d["text"] == tgt0 else _label_color(d["text"])
                cv2.rectangle(preview, (px1, py1), (px2, py2), pc, 2)
                cv2.putText(preview, d["text"], (px1, max(16, py1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, pc, 2)
            with state_lock:
                _td2 = state["target_dist"]
            _ox2, _oy2 = _aim_offsets(_td2)
            _dz2 = _dead_zone_px(_td2)
            if roi is not None:
                _sx = roi[2] / IMAGE_W
                zx = int((CX + _ox2 - roi[0]) / _sx)
                zy = int((CY + _oy2 - roi[1]) / (roi[3] / IMAGE_H))
                _dz2 = int(_dz2 / _sx)
                cv2.putText(preview, f"ROI x{1/_sx:.1f}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            else:
                zx, zy = CX + _ox2, CY + _oy2
            if 0 <= zx < IMAGE_W and 0 <= zy < IMAGE_H:
                cv2.line(preview, (zx - 35, zy), (zx + 35, zy), (0, 255, 255), 2)
                cv2.line(preview, (zx, zy - 35), (zx, zy + 35), (0, 255, 255), 2)
                cv2.circle(preview, (zx, zy), _dz2, (0, 255, 255), 2)
            _, _oj = cv2.imencode(".jpg", preview)
            with state_lock:
                state["jpeg_frame_ocr"] = _oj.tobytes()

            if roi is not None:
                # ── 원형 피팅: 확대 이미지에서 버튼 원 테두리를 찾아
                #    박스 중심을 진짜 버튼 중심에 스냅 + 크기도 원에 맞춤 ──
                for d in detections:
                    if d["text"] != tgt0:
                        continue
                    ref = self._refine_circle(ocr_input, d["box"])
                    if ref:
                        rcx, rcy, rr = ref
                        d["box"] = {"x1": rcx - rr, "y1": rcy - rr,
                                    "x2": rcx + rr, "y2": rcy + rr}

                # ROI 좌표 → 표시 좌표 역변환 (숫자+비숫자 전체 = raw_dets 기준;
                # detections는 같은 dict를 공유하므로 함께 변환됨)
                x0, y0, w0, h0 = roi
                sx, sy = w0 / IMAGE_W, h0 / IMAGE_H
                for d in raw_dets:
                    bb = d["box"]
                    bb["x1"] = bb["x1"] * sx + x0; bb["x2"] = bb["x2"] * sx + x0
                    bb["y1"] = bb["y1"] * sy + y0; bb["y2"] = bb["y2"] * sy + y0
                # ROI 라운드 실패 카운트 (2연속이면 전체화면 재탐색으로 복귀)
                if roi_kind == "target":
                    if any(d["text"] == tgt0 for d in detections):
                        self._roi_miss = 0
                    else:
                        self._roi_miss = getattr(self, "_roi_miss", 0) + 1
                else:  # cluster: 버튼같은 게 하나라도 잡히면 군집 추적 유지
                    if raw_dets:
                        self._croi_miss = 0
                    else:
                        self._croi_miss = getattr(self, "_croi_miss", 0) + 1

            # ── depth 거리 필터: 팔이 닿을 수 없는 원거리 오탐 제거 ──
            # 버튼처럼 잡혀도 depth가 DET_MAX_DEPTH 밖이면 버튼이 아님.
            # depth 구멍(None)은 판정 불가 → 통과시킴 (반사 심한 패널에서 진짜
            # 버튼의 depth가 안 잡히는 경우 억울한 제거 방지)
            def _too_far(dd):
                bb = dd["box"]
                zd = self._depth_at(int((bb["x1"] + bb["x2"]) / 2),
                                    int((bb["y1"] + bb["y2"]) / 2))
                return zd is not None and zd > DET_MAX_DEPTH
            _n_before  = len(raw_dets)
            raw_dets   = [d for d in raw_dets   if not _too_far(d)]
            detections = [d for d in detections if not _too_far(d)]
            _n_cut = _n_before - len(raw_dets)
            if _n_cut and time.time() - getattr(self, "_far_log_ts", 0) > 5.0:
                self._far_log_ts = time.time()
                self._dlog(f"[FILTER] 원거리(>{DET_MAX_DEPTH}m) 오탐 {_n_cut}개 제거")

            # 패널 단서 저장: "버튼처럼 생긴 것"들의 박스 (표시 좌표계, 원거리 추적용)
            # ③ depth 유효 박스 3개+면 미측정 박스 제외 — 원거리 오탐이 군집 중심을
            # 끌어당기던 것 방지 (전반 실패 시엔 전부 유지)
            _pb_ok, _pb_no = [], []
            for d in raw_dets:
                _b = d["box"]
                _z = self._depth_at(int((_b["x1"] + _b["x2"]) / 2),
                                    int((_b["y1"] + _b["y2"]) / 2))
                (_pb_ok if _z is not None else _pb_no).append(_b)
            self._panel_boxes = _pb_ok if len(_pb_ok) >= 3 else (_pb_ok + _pb_no)
            self._panel_ts    = time.time()

            # ── 화살표(호출 버튼) 위치 휴리스틱 ──
            # 실측: 이 모델은 화살표를 '?','*','%' 등으로 오독 (글자 판독 불가).
            # → 위치로 결정: 버튼형 탐지 중 ▼(s)=가장 아래, ▲(^)=가장 위.
            #   버튼이 하나뿐이면 그것이 곧 호출 버튼. 글자 불필요 = 반사에도 면역.
            if (place0 == "hall" and tgt0 in ("^", "s")
                    and not any(d["text"] == tgt0 for d in detections)):
                # 합성은 "위치"라는 약한 증거만으로 타겟을 만드므로 depth 실측을 요구:
                # 측정 불가(구멍)나 원거리는 후보 제외 — 검은 바퀴(IR 흡수, depth ?)가
                # "가장 아래 버튼같은 것"으로 ▼ 합성되던 실측 사례(2026-07-10) 차단
                def _synth_ok(dd):
                    bb = dd["box"]
                    zs = self._depth_at(int((bb["x1"] + bb["x2"]) / 2),
                                        int((bb["y1"] + bb["y2"]) / 2))
                    return zs is not None and zs <= DET_MAX_DEPTH
                # 숫자가 여럿 읽히면 지금 보는 건 차내 조작반일 가능성 — 진짜 호출부
                # (화살표만 있는 패널)가 아니므로 합성 생략. 없는 ▲▼를 잡동사니
                # ('*','$' 등 비숫자 탐지)로 지어내던 실측 사례(2026-07-10) 차단.
                _digits_now = sum(1 for dd in detections
                                  if dd.get("text", "").strip().isdigit())
                if _digits_now >= 3:
                    cands_a = []
                    if time.time() - getattr(self, "_synth_skip_ts", 0) > 5.0:
                        self._synth_skip_ts = time.time()
                        self._dlog(f"[SYNTH] 숫자 {_digits_now}개 보임 — 조작반으로 판단, "
                                   "▲▼ 합성 생략 (장소 모드 확인 필요)")
                else:
                    cands_a = [d for d in raw_dets
                               if not d.get("text", "").strip().isdigit()
                               and d.get("score", 0) >= 0.5
                               and _synth_ok(d)]
                if cands_a:
                    pick = (max if tgt0 == "s" else min)(
                        cands_a,
                        key=lambda dd: (dd["box"]["y1"] + dd["box"]["y2"]) / 2)
                    synth = dict(pick)
                    synth["text"]   = tgt0
                    synth["belief"] = max(0.5, pick.get("belief", 0))
                    detections = detections + [synth]
            # ── 문 심볼 별칭: ◄► 를 OCR이 '<>','><' 등으로 잘 읽음 (실측 belief 0.90).
            # 차내 배치에 문열림이 있으면 최고 belief 심볼 판독을 문열림 후보로 승격 —
            # 합성 의존을 벗어나 직접 잠금·앵커 가능. 위치가 배치와 모순이면
            # 아래 맵의 강등 검증이 걸러줌 (안전장치 동일 적용)
            if place0 == "cab" and any("문열림" in r for r in _layout_rows) \
                    and not any(d.get("text") == "문열림" for d in detections):
                _door = [d for d in raw_dets
                         if d.get("text", "").strip() in ("<", ">", "<>", "><")
                         and d.get("score", 0) >= 0.4]
                if _door:
                    _alias = dict(max(_door, key=lambda d: d.get("belief", 0)))
                    _alias["text"] = "문열림"
                    detections = detections + [_alias]

            # ── 버튼 맵: 차내에서 배치 사전지식으로 안 읽힌 버튼의 정체 확정 ──
            detections = self._apply_button_map(detections, raw_dets, place0)

            # ── 타겟 원형 스냅 (출처 무관): 모양 정합·합성 박스는 1단계 탐지기의
            # raw 박스라 점자·라벨까지 포함해 중심이 위로 치우침 — 실판독 타겟만
            # ROI 경로에서 스냅되던 것을 최종 타겟에 항상 적용.
            # (2026-07-21 실측: 모양 추론 '4' press가 버튼 살짝 위 빈 곳을 누름.
            #  같은 세션 실판독 '5'는 정확 — 스냅 유무가 유일한 차이였음)
            if tgt0:
                for d in detections:
                    if d.get("text") != tgt0 or d.get("suspect"):
                        continue
                    ref3 = self._refine_circle(frame, d["box"])
                    if ref3:
                        rcx3, rcy3, rr3 = ref3
                        _oldcy = (d["box"]["y1"] + d["box"]["y2"]) / 2
                        d["box"] = {"x1": rcx3 - rr3, "y1": rcy3 - rr3,
                                    "x2": rcx3 + rr3, "y2": rcy3 + rr3}
                        if d.get("shape") and abs(rcy3 - _oldcy) > 4 and \
                                time.time() - getattr(self, "_snap_log_ts", 0) > 8.0:
                            self._snap_log_ts = time.time()
                            self._dlog(f"[SNAP] '{tgt0}' 합성 박스를 버튼 원 중심으로 "
                                       f"교정 (y{rcy3 - _oldcy:+.0f}px)")

            if roi is None and tgt0 and any(d["text"] == tgt0 for d in detections):
                self._roi_miss = 0   # 전체화면에서 재발견 → ROI 재개

            # ── 탐지 기억(persistence): 프레임 단위 깜빡임 흡수 ──
            # 이번 프레임에 잡힌 라벨은 갱신, 못 잡힌 라벨도 DET_PERSIST_SEC 동안
            # 마지막 박스로 유지(fresh=False). 서보/press는 fresh만 사용.
            now = time.time()

            # ── 위치 잠금: 같은 글자를 주장하는 물리적 다른 버튼(오독) 구분 ──
            # 한 번 잡은 타겟은 위치를 잠그고, 이후 같은 글자는 그 근처에서 온 것만 인정.
            # 멀리서 갑자기 나타난 동명이인(예: '2'가 '3'으로 오독)은 참칭으로 무시.
            if tgt0:
                cands = [d for d in detections
                         if d["text"] == tgt0 and not d.get("suspect")
                         and self._row_gate_ok(d, tgt0)]
                lk = getattr(self, "_target_lock", None)
                chosen = None
                if cands:
                    # belief(글자 확신도) 최고 후보 — 오독('4'를 '1'로)은 대개 belief가 낮음
                    best = max(cands, key=lambda dd: dd.get("belief", 0))
                    if lk and now - lk["ts"] < 4.0:
                        def _lock_dist(dd):
                            cx0 = (dd["box"]["x1"] + dd["box"]["x2"]) / 2
                            cy0 = (dd["box"]["y1"] + dd["box"]["y2"]) / 2
                            return ((cx0 - lk["cx"])**2 + (cy0 - lk["cy"])**2) ** 0.5
                        near = min(cands, key=_lock_dist)
                        bw = max(20, near["box"]["x2"] - near["box"]["x1"])
                        if _lock_dist(near) <= max(80, bw * 2.0):
                            chosen = near
                        # 잠금 탈취: 다른 위치의 후보가 잠금의 확신보다 뚜렷이 높게
                        # 2라운드 연속 나타나면 → 그쪽이 진짜 (오독에 잠긴 상태 교정)
                        # 단, 잠금 생성 후 4초(탐색 초반)까지만 허용 — 정렬 중 잠금이
                        # 다른 위치로 점프하면 서보가 새 목표를 쫓아 진동·정렬 폭주
                        # (2026-07-08 실측: 탈취 3회 → lift 100초 진동 + X정렬 16cm 소진)
                        if best is not chosen and \
                                now - lk.get("born", 0.0) < 4.0 and \
                                best.get("belief", 0) >= lk.get("bel", 0.5) + 0.15:
                            self._usurp_streak = getattr(self, "_usurp_streak", 0) + 1
                            if self._usurp_streak >= 2:
                                chosen = best
                                self._usurp_streak = 0
                                _zb = self._depth_at(
                                    int((best["box"]["x1"] + best["box"]["x2"]) / 2),
                                    int((best["box"]["y1"] + best["box"]["y2"]) / 2))
                                self._dlog(
                                    f"[LOCK] 더 확신 높은 '{tgt0}' 발견 → 잠금 이동 "
                                    f"(belief {best.get('belief', 0):.2f}, "
                                    f"depth {f'{_zb:.2f}m' if _zb else '?'})")
                        else:
                            self._usurp_streak = 0
                    else:
                        # 신규/만료 잠금: 확신 충분한 후보만 잠금 (오독 참칭 방지)
                        if best.get("belief", 0) >= 0.45:
                            chosen = best
                if chosen is not None:
                    prev = (lk or {}).get("bel")
                    new_b = chosen.get("belief", 0.5)
                    # born = 잠금 "최초 생성" 시각 (갱신에도 유지) — 탈취 허용 창 판정 기준.
                    # 잠금이 4초 이상 끊겼다 재생성되면 새 탐색으로 보고 창을 다시 연다.
                    lk_live = lk is not None and now - lk["ts"] < 4.0
                    _new_lock = not (lk_live and "born" in lk)
                    self._target_lock = {
                        "cx": (chosen["box"]["x1"] + chosen["box"]["x2"]) / 2,
                        "cy": (chosen["box"]["y1"] + chosen["box"]["y2"]) / 2,
                        # 🔴 박스 자체도 싣는다 (2026-11-18) — 점등 측정용.
                        #   `start_press` 가 det 없이 '단일 관측(잠금) 기반'으로 진행하면
                        #   `_press_roi` 가 None 이 되고, 네 장 전부 ROI 없이 저장돼
                        #   **점등을 아예 못 잰다.** 11/18 실측 3건 중 1건(차내 '3')이 그랬고
                        #   과거 전수에서도 40건 중 7건이 같은 이유로 측정 불가였다.
                        #   cx/cy 만으로는 박스 크기를 복원할 수 없어 값을 통째로 둔다.
                        #   ⚠ 조준·누르기에는 안 쓴다 — 증거 메타(roi_ocr) 전용이다.
                        "box": dict(chosen["box"]),
                        "ts": now,
                        "born": now if _new_lock else lk["born"],
                        "bel": (0.7 * prev + 0.3 * new_b) if prev is not None else new_b}
                    with state_lock:
                        state["lock_shape"] = bool(chosen.get("shape"))
                    if _new_lock:
                        # 잠금 대상까지의 depth를 남김 — 원거리 오탐(복도 건너편 물체)에
                        # 잠긴 것인지 로그만으로 판별 가능하게. 모양 추론 근거면 명시
                        _zl = self._depth_at(int(self._target_lock["cx"]),
                                             int(self._target_lock["cy"]))
                        self._dlog(f"[LOCK] '{tgt0}' 잠금 생성 (belief {new_b:.2f}, "
                                   f"depth {f'{_zl:.2f}m' if _zl else '?'}"
                                   f"{', 모양 추론' if chosen.get('shape') else ''})")
                # 참칭 후보(선택 안 된 동명이인)는 기억·화면에서 제외
                detections = [d for d in detections
                              if d["text"] != tgt0 or d is chosen]

            for d in detections:
                d["fresh"] = True
                self._det_mem[d["text"]] = {"det": d, "ts": now}
            merged = []
            for txt, e in list(self._det_mem.items()):
                # [A안] 타겟은 8초까지 기억 (로봇이 안 움직였으면 그 위치가 유효하므로)
                _keep = 8.0 if txt == tgt0 else DET_PERSIST_SEC
                if now - e["ts"] > _keep:
                    del self._det_mem[txt]
                    continue
                d = dict(e["det"])
                # fresh = "가장 최근 인식 라운드에서 봤다" (OCR이 ~1Hz라 시간 기준은 부적합)
                d["fresh"] = (e["ts"] == now)
                d["age"]   = now - e["ts"]   # 마지막으로 본 지 몇 초 (press 검증용)
                merged.append(d)
            detections = merged
            self._last_infer = now

            with state_lock:
                state["detections"] = detections
                phase    = state["phase"]
                lift     = state["lift"]
                pressing = state["pressing"]

            # centered 상태에서도 계속 호출 — 오차가 다시 벌어지면 CENTERED 해제(재정렬)
            # [중요] press 중엔 서보 잠금: 팔이 뻗는 동안 카메라도 같이 움직여
            # 오차가 요동치는데, 이때 서보가 lift 명령을 쏘면 팔 뻗기가 선점·취소됨
            if phase == "TRACK" and not pressing and self._goal_done and lift is not None:
                self._servo_step(detections, lift)

            # ── [OCR] 인식 라운드 구조적 로그 (1Hz 스로틀) — 사후 수치분석용 블랙박스 ──
            # "그때 후보가 뭐였고 belief가 얼마였나"를 파일에 남긴다(_dlog→_diaglog).
            # 2↔3 오인 순간 두 후보의 belief 차이·잠금이 옆 버튼으로 점프했는지가
            # 한 줄로 보이게. 파일 쓰기는 _dlog가 state_lock 밖에서 수행(인식 스레드=백그라운드).
            if time.time() - getattr(self, "_ocrlog_ts", 0) > 1.0:
                self._ocrlog_ts = time.time()
                try:
                    with state_lock:                     # 값 읽기만(디스크 I/O 없음)
                        _tgt   = state["target_text"]
                        _tdL   = state["target_dist"]
                        _liftL = state["lift"]
                        _extL  = state["arm_ext"]
                        _lshp  = state.get("lock_shape")
                    # 후보 전부(선택 안 된 동명이인/타 후보 포함): text:belief@(cx,cy)
                    #   ~=coast(비신선) S=모양추론 X=배치모순 강등(suspect)
                    _parts = []
                    for _d in detections:
                        _b = _d.get("box", {})
                        _cx = int((_b.get("x1", 0) + _b.get("x2", 0)) / 2)
                        _cy = int((_b.get("y1", 0) + _b.get("y2", 0)) / 2)
                        _fl = ""
                        if not _d.get("fresh", True): _fl += "~"
                        if _d.get("shape"):           _fl += "S"
                        if _d.get("suspect"):         _fl += "X"
                        _fl = f"[{_fl}]" if _fl else ""
                        _parts.append(f"{_d.get('text','?')}:{_d.get('belief',0):.2f}"
                                      f"@({_cx},{_cy}){_fl}")
                    # 위치 잠금: 잠금이 옆 버튼으로 점프했는지 추적
                    _lk = getattr(self, "_target_lock", None)
                    if _lk:
                        _lks = (f"({int(_lk['cx'])},{int(_lk['cy'])},"
                                f"b{_lk.get('bel', 0):.2f})" + ("S" if _lshp else ""))
                    else:
                        _lks = "none"
                    # 타겟 서보오차 ex/ey (상태창 1214행과 동일 계산식) + dead-zone
                    _exy = ""
                    _oxL, _oyL = _aim_offsets(_tdL)
                    _dzL = _dead_zone_px(_tdL)
                    if _tgt:
                        _dt = next((d for d in detections
                                    if d.get("text") == _tgt and not d.get("suspect")),
                                   None)
                        if _dt:
                            _bt = _dt["box"]
                            _ex = int((_bt["x1"] + _bt["x2"]) / 2 - (CX + _oxL))
                            _ey = int((_bt["y1"] + _bt["y2"]) / 2 - (CY + _oyL))
                            _exy = f" ex={_ex:+d} ey={_ey:+d} dz={_dzL}"
                    _distS = f"{_tdL:.2f}" if _tdL is not None else "?"
                    _liftS = f"{_liftL:.2f}" if _liftL is not None else "?"
                    _extS  = f"{_extL:.2f}" if _extL is not None else "?"
                    self._dlog(f"[OCR] tgt='{_tgt}' dets=[{', '.join(_parts)}] "
                               f"lock={_lks} dist={_distS} lift={_liftS} "
                               f"ext={_extS}{_exy}")
                except Exception:
                    pass

        except Exception as e:
            self.get_logger().error(str(e))
        finally:
            self._processing = False

    @staticmethod
    def _refine_circle(img, bb):
        """버튼 원 테두리를 Hough로 찾아 박스를 원 중심·크기에 스냅.
        img는 640x480 (표시 프레임 또는 확대 OCR 입력 — 둘 다 동일 크기)."""
        x1i, y1i = int(bb["x1"]), int(bb["y1"])
        x2i, y2i = int(bb["x2"]), int(bb["y2"])
        m = int(max(x2i - x1i, y2i - y1i) * 0.4) + 4
        xa, ya = max(0, x1i - m), max(0, y1i - m)
        crop = img[ya:min(IMAGE_H, y2i + m), xa:min(IMAGE_W, x2i + m)]
        if crop.size == 0:
            return None
        g = cv2.medianBlur(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), 5)
        rmin = max(6, int((x2i - x1i) * 0.35))
        rmax = max(rmin + 4, int(max(x2i - x1i, y2i - y1i)))
        cir = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, dp=1.2,
                               minDist=1000, param1=120, param2=30,
                               minRadius=rmin, maxRadius=rmax)
        if cir is None:
            return None
        cx, cy, r = cir[0][0]
        return (xa + float(cx), ya + float(cy), float(r))

    def _annotate(self, frame, detections):
        vis = frame.copy()
        # 패널 단서(버튼같은 것) 회색 박스로 표시 — 원거리에서 뭘 단서로 삼는지 보이게
        if time.time() - getattr(self, "_panel_ts", 0) < 2.5:
            for pb in list(getattr(self, "_panel_boxes", [])):
                cv2.rectangle(vis, (int(pb["x1"]), int(pb["y1"])),
                              (int(pb["x2"]), int(pb["y2"])), (130, 130, 130), 1)
        _roi_now = getattr(self, "_roi_last", None)
        if _roi_now is not None:
            rx, ry, rw, rh = _roi_now
            cv2.rectangle(vis, (rx, ry), (rx+rw, ry+rh), (0, 255, 255), 1)
            cv2.putText(vis, "ROI", (rx + 4, ry + 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        with state_lock:
            _td   = state["target_dist"]
            _tilt = state["wall_tilt"]
        _ox, _oy = _aim_offsets(_td)
        ax, ay = CX + _ox, CY + _oy   # 조준점 (거리별 손끝 투영 위치)
        # 벽 기울기 표시 (|3°| 미만 초록 = 평행 OK / 7° 미만 노랑 / 그 이상 빨강)
        if _tilt is not None:
            _tc = (0,255,80) if abs(_tilt) < 3 else ((0,220,255) if abs(_tilt) < 7 else (0,0,255))
            _txt(vis, f"TILT {_tilt:+.1f} deg", (10, 32), 0.8, _tc)
        cv2.line(vis, (ax-30, ay), (ax+30, ay), (255,255,0), 2)
        cv2.line(vis, (ax, ay-30), (ax, ay+30), (255,255,0), 2)
        cv2.circle(vis, (ax, ay), _dead_zone_px(_td), (255,255,0), 2)  # 거리 기반 허용원

        with state_lock:
            target = state["target_text"]; phase = state["phase"]
            centered = state["centered"]

        for d in detections:
            b = d["box"]
            x1,y1,x2,y2 = int(b["x1"]),int(b["y1"]),int(b["x2"]),int(b["y2"])
            bcx,bcy = (x1+x2)//2,(y1+y2)//2
            is_target = (phase == "TRACK" and d["text"] == target)
            fresh = d.get("fresh", True)
            color = (0,0,255) if is_target else _label_color(d["text"])
            if d.get("suspect"):
                color = (128, 128, 128)   # 강등 판독은 회색 (잠금 후보 아님)
            # 유지(coast) 중인 박스는 얇게 + 라벨에 ~ 접두사
            cv2.rectangle(vis, (x1,y1), (x2,y2), color,
                          (3 if is_target else 2) if fresh else 1)
            # 모든 인식 박스에 거리 표시 (depth 패치 중앙값 — 비용 무시 가능 수준)
            # → 선택(서보 발동) 없이도 depth 검증 가능
            dist = self._depth_at(bcx, bcy)
            dist_txt = f"{dist:.2f}m" if dist else "?m"
            # 라벨 정리: 목표만 상세(점수/거리), 나머지는 숫자만 작게 — 화면 가림 방지
            # 한글 별칭: cv2는 한글 폰트를 못 그려 '?'로 깨짐 → 오버레이만 영문 표기
            _disp = _OVERLAY_ALIAS.get(d["text"], d["text"])
            if d.get("suspect"):
                _disp = "x" + _disp   # 배치 모순으로 강등된 판독 표시
            elif d.get("shape"):
                _disp = "?" + _disp   # 모양 추론 라벨 (글자 미확인 — 배치 패턴 근거)
            if is_target:
                label, fs, bh = f"{'~' if not fresh else ''}{_disp} {d['score']:.2f} {dist_txt}", 0.5, 20
            else:
                label, fs, bh = f"{'~' if not fresh else ''}{_disp}", 0.45, 15
            bw = int(len(label) * 18 * fs)
            cv2.rectangle(vis, (x1, y1-bh), (x1+bw, y1), color, -1)
            cv2.putText(vis, label, (x1+2, y1-4),
                        cv2.FONT_HERSHEY_SIMPLEX, fs, (0,0,0), 1)
            if is_target:
                cv2.arrowedLine(vis, (ax,ay), (bcx,bcy), (0,80,255), 2, tipLength=0.2)
                with state_lock:
                    state["target_dist"] = round(dist, 3) if dist else None
                _txt(vis, dist_txt, (x2+6, bcy+8), 0.9, (0,255,255))
                _txt(vis, f"x:{bcx-ax:+d} y:{bcy-ay:+d} d:{dist_txt}", (10, IMAGE_H-14),
                     0.75, (60,160,255))
        if centered:
            # 준비 완료(정지·클릭 대기)와 "정렬만 됨, 아직 접근 중"을 화면에서 구분
            if self._is_press_ready():
                cv2.putText(vis, "READY - PRESS", (CX-110, CY-50),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0,255,80), 3)
            else:
                cv2.putText(vis, "ALIGNED (approaching)", (CX-130, CY-50),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,220,255), 2)
        return vis

    def _scan_step(self, lift, amp_l=0.05, amp_b=0.03, amp_e=0.04):
        """소폭 탐색 이동 한 스텝: lift 위아래 / 팔(그리퍼) 앞뒤 / 베이스 앞뒤.
        모두 기준점 복귀 포함, 3초에 한 동작.
        - 팔 앞뒤 = 카메라-벽 거리 변화 = 글자 크기 스윕 (인식 스윗스팟 탐색)
        - 팔 전진은 depth로 벽 여유 확인 후에만 (손끝 충돌 방지)
        - 베이스는 가드 로직 그대로 통과 (막힌 방향 자동 생략)"""
        # [읽을 틈 보장] 전역 탐색 관문 + 스캔 자체 쿨다운 4초
        if time.time() - getattr(self, "_scan_move_ts", 0) < 4.0:
            return
        if not self._may_explore():
            return
        if getattr(self, "_scan_home_lift", None) is None:
            # 🔴 기준점은 "그때의 현재 lift" 가 아니라 **확정 높이**여야 한다.
            #    현재 lift 로 재고정하면 래칫이 된다 — 서보가 내린다 → 타겟을 잠깐
            #    놓친다 → 내려간 그 높이에서 다시 +amp 로 튄다 → 반복.
            #    2026-09-10 15:08 실측: 3D 실측으로 정한 0.933 에서 출발했는데 스윕이
            #    6cm 위(0.994)로 끌고 가 거기서 헤맸다. 사용자가 본 "왜 높이가
            #    왔다갔다해"가 이것이다.
            #    우리가 3D 로 잰 값이 "방금 어쩌다 와 있는 높이"보다 낫다.
            _sx = _lift_prior_exact()
            if _sx is not None:
                self._scan_home_lift = float(_sx)
                # 진폭도 줄인다. 표·행 모델의 실측 오차는 mm 단위다(3D 계산 vs 행
                # 모델 최대 2.7mm, 3D vs 실제 눌린 lift 1.2mm — LIFT_ROW_SERVO_MAX_M
                # 주석의 검증). ±5cm 스윕은 불확실성의 16배를 쓸고 다니는 것이고,
                # 무엇보다 **서보에게 허용된 범위(±15mm) 밖으로 팔을 옮긴다** —
                # 탐색이 서보가 갈 수 없는 곳에 데려다 놓으면 서보가 되돌릴 수도 없다.
                # 그래서 확정 높이에서는 스윕을 그 클램프 안으로 묶는다.
                if amp_l > LIFT_ROW_SERVO_MAX_M:
                    # 기준점은 타겟을 놓칠 때마다 다시 놓이므로 로그는 스로틀한다
                    # (같은 줄이 분당 여러 번 찍히면 로그가 읽히지 않는다).
                    if time.time() - getattr(self, "_scan_home_log_ts", 0) > 10.0:
                        self._scan_home_log_ts = time.time()
                        self._dlog(f"[SCAN] 기준점 = 확정 높이 {_sx:.3f}(표·행 실측) · "
                                   f"lift 스윕 ±{amp_l*100:.0f}cm → "
                                   f"±{LIFT_ROW_SERVO_MAX_M*100:.1f}cm 로 축소 "
                                   "(서보 허용 범위를 넘지 않게). 다만 표를 아는 "
                                   "동안은 아래에서 리프트 스텝 자체를 생략하므로 "
                                   "이 진폭은 표를 모를 때만 쓰인다")
                    amp_l = LIFT_ROW_SERVO_MAX_M
            else:
                self._scan_home_lift = float(lift)   # 확정 높이가 없을 때만 현재값
        if getattr(self, "_scan_home_ext", None) is None:
            with state_lock:
                _e = state["arm_ext"]
            self._scan_home_ext = float(_e) if _e is not None else None
        home = self._scan_home_lift
        eh   = self._scan_home_ext
        pattern = [
            ("lift", home + amp_l), ("lift", home - amp_l), ("lift", home),
            ("arm",  +amp_e), ("arm", 0.0),       # 팔 앞으로 갔다 복귀 (글자 확대)
            ("base", +amp_b), ("base", -amp_b),   # 베이스 앞으로 갔다 복귀
            ("arm",  -amp_e), ("arm", 0.0),       # 팔 뒤로 갔다 복귀 (글자 축소)
            ("base", -amp_b), ("base", +amp_b),   # 베이스 뒤로 갔다 복귀
        ]
        self._scan_seq = getattr(self, "_scan_seq", 0)
        with state_lock:
            _base_ok = state["base_align"]
        for _ in range(len(pattern)):
            kind, val = pattern[self._scan_seq % len(pattern)]
            self._scan_seq += 1
            if kind == "base" and not _base_ok:
                continue   # 몸체이동 OFF — 베이스 스텝은 거부될 것이므로 슬롯 낭비 방지
            # 🔴 2026-11-16: 표를 아는 동안에는 **리프트 스텝 자체를 생략한다.**
            #   왜: 표가 맞으면 버튼은 이미 화면의 그 높이에 있다. 거기서 리프트를
            #   위아래로 쓸면 판독을 돕는 게 아니라 **타겟을 프레임에서 밀어낸다** —
            #   11-13 지글(±1.2cm)이 정확히 그래서 '3'(y≈225)을 시야에서 놓쳤다.
            #   판독에 실제로 듣는 건 거리를 바꾸는 쪽(팔 ±4cm · 베이스 ±3cm)이다.
            #   글자 크기가 바뀌니까. 리프트는 세로 프레이밍만 바꾼다.
            #   이로써 lift 명령을 내는 자리가 **전부** 표값이거나 고정 모드를
            #   존중하는 것이 된다(이 자리가 마지막 예외였다).
            #   표를 모를 때는 그대로 쓴다 — 그때는 리프트로 패널을 찾는 것이
            #   유일한 수단이고, 고정하면 로봇이 아무것도 못 한다.
            #   사용자 결정(2026-11-16): "그렇게 하는데 표를 모르지 않으니까".
            #   같은 증상의 두 번째 범인이었다 — 9/10 은 스윕 기준점, 11/13 은 지글.
            if kind == "lift" and self._lift_pin_skip("탐색 스윕 높이"):
                continue
            break
        self._scan_move_ts = time.time()
        self._dlog(f"[SCAN] 탐색 {self._scan_seq}: {kind} {val:+.2f}")
        if kind == "lift":
            # 탐색 스윕도 같은 클램프를 지난다 — "모든 lift 명령은 확정 기준값
            # ±LIFT_ROW_SERVO_MAX_M 안"이 전역 불변식이어야 한다. 여기만 생값으로
            # 나가면 서보가 갈 수 없는 높이로 탐색이 팔을 옮겨 놓는다(2026-09-10).
            self._send_goal(["joint_lift"],
                            [_lift_row_clamp(self, max(0.15, min(1.10, val)),
                                             "탐색 스윕")])
        elif kind == "arm":
            if eh is None:
                return
            if val > 0:   # 벽 쪽 전진은 여유 확인 (열린 손끝 ~17cm + 마진)
                wall_d = self._depth_at(CX, CY)
                if wall_d is not None and wall_d - val < 0.24:
                    self._dlog("[SCAN] 팔 전진 생략 — 벽 여유 부족")
                    return
            self._send_goal([ARM_JOINT],
                            [max(ARM_EXT_MIN, min(ARM_EXT_MAX, eh + val))])
        else:
            threading.Thread(target=self._base_move, args=(val,),
                             daemon=True).start()

    def _seek_pin_back(self, where, lift):
        """지글을 없앤 자리에서, 표값을 벗어나 있으면 **표값으로 되돌린다.**

        2026-11-13 에 인식 부스트 지글을 제거하면서 생긴 자리다. 지글이 사라졌으니
        여기서 lift 가 떠내려갈 일 자체가 없지만, 다른 경로(탐색 스윕 등)가 남긴
        편차를 이 자리에서 거둔다.

        🔴 덮어쓰기 사고가 되지 않는 이유: 명령값이 `_servo_step` 의 '표값 복귀'와
           **같은 `_lift_pin()` 값**이다. 단일-goal 서버에서 문제가 되는 것은 뒤에
           온 goal 이 앞 goal 을 선점하는 것이 아니라 **다른 값**으로 선점하는
           것이다. 같은 값이면 겹쳐도 결과가 같다.
        표를 모르면(고정 모드 아님) 아무것도 하지 않는다 — 기존 동작 그대로.
        """
        h, band = _lift_pin()
        if h is None or lift is None:
            return
        dev = float(lift) - h
        if abs(dev) <= (band or LIFT_ROW_DEADBAND_M):
            return
        if time.time() - getattr(self, "_seek_pin_ts", 0.0) < 2.0:
            return          # 2초 스로틀 — 명령이 목표에 닿을 시간을 준다
        self._seek_pin_ts = time.time()
        self._dlog(f"[LIFT] 표값 복귀 {float(lift):.3f}→{h:.3f} "
                   f"({dev * 1000:+.0f}mm 벗어남 · {where})")
        self._send_goal(["joint_lift"], [max(0.15, min(1.10, h))])

    def _lift_pin_skip(self, where, ey=None):
        """고정 모드면 True — **이 자리에서는 joint_lift 명령을 내지 않는다.**

        표를 모르면 False = 기존 보정 그대로. 조용히 생략하지 않는다(5초 스로틀로
        어디를 왜 건너뛰는지 남긴다) — 2026-09-10 의 '조용한 교착'이 그렇게 생겼다.
        """
        h, _b = _lift_pin()
        if h is None:
            return False
        _t = getattr(self, "_pin_skip_ts", None)
        if _t is None:
            _t = self._pin_skip_ts = {}
        if time.time() - _t.get(where, 0) > 5.0:
            _t[where] = time.time()
            with state_lock:
                _cur = state["lift"]
            self._dlog(f"[LIFT] 고정 — {where} 생략 (표값 {h:.3f}"
                       + (f" · 현재 {float(_cur):.3f}" if _cur is not None else "")
                       + (f" · y{ey:+.0f}px" if ey is not None else "")
                       + ") — 높이는 표가 정한다")
        return True

    def _rot_budget_ok(self) -> bool:
        """수직 정렬 회전 예산이 남았나 — 회전 게이트와 X정렬 보류가 **같이** 쓴다.

        🔴 두 곳이 반드시 같은 술어여야 한다. 숫자가 벌어지면 "회전도 안 하고 횡정렬도
        안 하는" 교착이 생긴다(ALIGN_TILT_FIRST_DEG 주석의 경고). 그래서 함수로 묶었다.

        예산이 둘인 이유:
          · `_rot_count < ROT_TRY_MAX` — **줄지 않은** 회전만 세는 쪽.
            2026-10-12 실측(elevator_20261012_125225_pid95205.log):
                12:56:07 +12.0° / 12:56:44 +6.8° / 12:56:50 +6.7°
                12:57:00 +4.1°  / 12:57:06 +4.4° ← 4/4 소진, 임계는 4.0°
            12° → 4° 로 **줄고 있었는데** 한 걸음 나빠진 것까지 예산으로 세서 끊겼고,
            그 뒤 코드는 "기울어진 채로 X정렬 진행" 으로 넘어갔다. 끊긴 수렴은 실패가
            아니다 — 줄어든 걸음은 예산에서 깎지 않는다.
          · `_rot_total < ROT_ABS_MAX` — 그걸 악용 못 하게 하는 절대 상한.
            기울기 측정 잡음으로 '줄었다'가 번갈아 뜨면 `_rot_count` 가 영원히 안 오를
            수 있다. 그때 회전도 X정렬도 못 하는 교착을 끝내는 backstop 이 이쪽이다.
            회전 1회는 팔 접기+회전+재측정으로 ~10초다 — 8회면 최악 ~80초, 2026-10-12
            에 실제로 6회/79초를 쓴 적이 있으니 그 구간을 덮는 값이다.
            `/select` 로는 리셋되지 않는다(BASE_TRAVEL_HARD_MAX 와 같은 규칙).
            리셋 지점은 씬 전환 한 곳뿐이다 — 로봇이 다른 자리로 옮겨간 순간.
        """
        return (getattr(self, "_rot_count", 0) < ROT_TRY_MAX
                and getattr(self, "_rot_total", 0) < ROT_ABS_MAX)

    def _servo_step(self, detections, lift):
        if not _authority_ok():
            return   # 제어권 없음 — 서보·스캔·자동접근 전부 침묵 (관찰만)
        with state_lock:
            target = state["target_text"]
            tdist  = state["target_dist"]
            _tilt  = state["wall_tilt"]
            _flat  = state["wall_flat"]

        # ── 자동 수직 정렬: 벽 기울기(평면 검증 통과)가 4° 넘으면 그만큼 제자리 회전 ──
        # tilt<0(왼쪽이 멂) → 시계방향("오른쪽으로") / tilt>0 → 반시계. 재측정 반복 수렴.
        _rot_ok = False
        with state_lock:
            _ext_rot = state["arm_ext"]
        if (_flat and _tilt is not None and abs(_tilt) > ALIGN_TILT_FIRST_DEG
                and not self._nudging
                and not self._is_press_ready()   # 클릭 대기 중엔 회전 금지 (동결)
                # 접근 시작 후(팔 뻗음)에도 회전 금지 — 회전은 팔을 접으므로 접근을
                # 통째로 버리게 됨. READY 직후 CENTERED 한 프레임 깜빡임을 회전이
                # 비집고 들어와 동결을 뚫던 실측 사례(10:26:45) 차단
                and (_ext_rot is None or _ext_rot < 0.05)
                and self._rot_budget_ok()
                and self._may_explore()
                and time.time() - getattr(self, "_rot_ts", 0) > 3.0):
            # [진동 방지] 정지 상태에서 잰 기울기 2회가 부호 일치 + 3° 이내로 일관해야 회전
            _lm = getattr(self, "_last_motion_ts", 0)
            _h = [t for ts_, t in list(getattr(self, "_tilt_hist", []))
                  if ts_ > _lm + 0.8]
            if len(_h) >= 2 and _h[-1] * _h[-2] > 0 and abs(_h[-1] - _h[-2]) < 3.0:
                _tilt = (_h[-1] + _h[-2]) / 2   # 평균으로 회전량 결정
                _rot_ok = True
        if _rot_ok:
            # 몸체이동 스위치 OFF면 회전 불가 — 후퇴부터 하고 회전 못 하는
            # "접기↔뻗기 무한 루프" 방지를 위해 여기서 먼저 확인
            with state_lock:
                _can_move = state["base_align"]
            if not _can_move:
                if not getattr(self, "_rot_warned", False):
                    self._rot_warned = True
                    self._dlog(f"[ROTATE] 벽 기울기 {_tilt:+.1f}° 감지했으나 "
                               "몸체이동 OFF — 회전 생략 (켜면 자동 정렬)")
            else:
                self._rot_ts = time.time()
                self._rot_total = getattr(self, "_rot_total", 0) + 1
                # 🔴 2026-11-12 — **줄어든 회전은 예산에서 깎지 않는다** (_rot_budget_ok 참고).
                #   첫 회전은 비교 대상이 없으니(_prev None) 정체로 세어 1 을 소비한다 —
                #   "한 번 돌려 봤는데 아무 변화가 없는" 경우를 놓치지 않기 위해서다.
                _prev = getattr(self, "_rot_tilt_prev", None)
                _progress = (_prev is not None
                             and abs(_tilt) < abs(_prev) * ROT_PROGRESS_RATIO)
                self._rot_tilt_prev = float(_tilt)
                if _progress:
                    # 줄고 있다 → X정렬 보류 시계(ALIGN_TILT_DEFER_MAX_SEC)도 되돌린다.
                    #   그 12초는 "회전이 막혀 아무 일도 안 일어난다"를 끝내려고 둔 상한이다.
                    #   회전이 실제로 기울기를 줄이고 있는 동안에는 그 전제가 거짓이고,
                    #   거기서 X정렬을 시작하면 _last_motion_ts 가 밀려 기울기 재측정이
                    #   늦어지고 `not self._nudging` 게이트가 다음 회전을 막는다 —
                    #   2026-11-05 에 "순서가 거꾸로였다"고 적어 둔 그 경쟁 그대로다.
                    self._align_defer_ts     = 0.0
                    self._align_defer_logged = False
                    self._align_defer_gaveup = False
                else:
                    self._rot_count = getattr(self, "_rot_count", 0) + 1
                self._dlog(
                    f"[ROTATE] 벽 수직 정렬 {self._rot_count}/{ROT_TRY_MAX}"
                    f" (총 {self._rot_total}/{ROT_ABS_MAX}): {_tilt:+.1f}°"
                    + (f" ↓수렴({_prev:+.1f}→{_tilt:+.1f}) — 예산 보존" if _progress else "")
                    + " (팔 접고 회전 — 원자적 실행)")
                threading.Thread(target=self._rotate_seq,
                                 args=(float(np.radians(_tilt)),),
                                 daemon=True).start()
                return
        if _flat and _tilt is not None and abs(_tilt) <= 3.0:
            self._rot_count = 0   # 수직 유지 중이면 카운터 회복
            self._rot_tilt_prev = None   # 다음 계열의 첫 회전은 다시 '정체'로 센다
        det = next((d for d in detections
                    if d["text"] == target and not d.get("suspect")), None)
        # ── [최소 박스 추적] 라벨이 이 프레임에 없을 때만, 잠금 위치에서 가장
        # 가까운 버튼 박스를 그 버튼으로 간주해 조준 공백을 메움 — 라벨 깜빡임
        # (모양 추론 프레임 변동)이 READY를 풀고 재정렬시키던 것 완화.
        # 안전 제약: ①잠금 수명(ts)은 안 건드림 — 신원 유효기간 연장은 라벨만 가능
        # ②반경 = 버튼 폭 이내 (버튼 간격의 절반 미만 → 옆 버튼으로 못 뜀)
        # ③패널 박스가 신선(2.5s)할 때만. 실패 시 기존 동작 그대로.
        if det is None:
            _lk_tr = getattr(self, "_target_lock", None)
            _pbs_tr = getattr(self, "_panel_boxes", [])
            if (_lk_tr and time.time() - _lk_tr["ts"] < 20.0
                    and _pbs_tr
                    and time.time() - getattr(self, "_panel_ts", 0) < 2.5):
                _bw_tr = float(np.median([b["x2"] - b["x1"] for b in _pbs_tr]))
                _nb, _nd = None, 1e9
                for _b in _pbs_tr:
                    _d0 = (abs((_b["x1"] + _b["x2"]) / 2 - _lk_tr["cx"])
                           + abs((_b["y1"] + _b["y2"]) / 2 - _lk_tr["cy"]))
                    if _d0 < _nd:
                        _nb, _nd = _b, _d0
                if _nb is not None and _nd <= max(50.0, _bw_tr):
                    det = {"box": dict(_nb), "text": target,
                           "belief": _lk_tr.get("bel", 0.5),
                           "fresh": True, "track": True}
                    _lk_tr["cx"] = (_nb["x1"] + _nb["x2"]) / 2
                    _lk_tr["cy"] = (_nb["y1"] + _nb["y2"]) / 2
                    if time.time() - getattr(self, "_track_log_ts", 0) > 8.0:
                        self._track_log_ts = time.time()
                        self._dlog(f"[TRACK] '{target}' 라벨 공백 — "
                                   "잠금 박스 연속 추적으로 조준 유지")
        # [A안] 관측 신뢰 규칙: fresh거나, "그 관측 이후 로봇이 안 움직였다면" 8초까지 유효.
        # (버튼은 정지해 있고 자기 이동은 전부 기록됨 — 시각은 간헐적 교정자면 충분)
        # 단 "같은 관측으로는 1회만" 행동 — 낡은 박스 기반 반복 이동(폭주) 방지.
        e_mem = self._det_mem.get(target)
        lm = getattr(self, "_last_motion_ts", 0)
        usable = False
        if det is not None:
            if det.get("fresh", False):
                usable = True
            elif det.get("age", 9.9) <= 8.0 and e_mem and e_mem["ts"] > lm + 0.3:
                usable = e_mem["ts"] != getattr(self, "_servo_acted_ts", None)
        if not usable:
            # 클릭 대기(누르기 활성) 중엔 인식이 끊겨도 SEEK/스캔으로 움직이지 않음 — 동결 유지
            if self._is_press_ready():
                lk_fr = getattr(self, "_target_lock", None)
                if lk_fr is not None:
                    lk_fr["ts"] = time.time()   # 동결 중 잠금 수명 연장 —
                    # 로봇 정지 = 버튼 위치 불변. 잠금이 만료되면 다음 모양 정합
                    # 프레임이 엉뚱한 버튼에 새 잠금을 만들어 조준이 점프한다
                    # (2026-07-21 ⑤ 실측: 잠금 재생성 반복 → READY 동결 반복 해제)
                return
            # ── 판독 없는 접근 지속: CENTERED 래치 + 잠금 20초 이내면 남은 접근은
            # depth만으로 진행. 문 심볼처럼 판독이 드문(1분/회 실측) 타겟이
            # "한 스텝 가고 정지"하던 것 해결 — 판독 1회로 READY까지 완주 가능
            with state_lock:
                _cent_hold = state["centered"]
            _lk_c = getattr(self, "_target_lock", None)
            if (_cent_hold and _lk_c and time.time() - _lk_c["ts"] < 20.0
                    and self._goal_done and not self._nudging
                    and time.time() - getattr(self, "_approach_sent", 0) > 1.5):
                _oxc, _oyc = _aim_offsets(tdist)
                _dlc = self._depth_at(CX + _oxc, CY + _oyc)
                # ① 접근 완료 시 READY 래치 — 판독 없는 마지막 구간에서도 개찰구가
                # 열리게 (0.24m 도달하고도 READY 미발동으로 완주 실패하던 것, 16:40 실측).
                # 동결 덕에 조준은 CENTERED 시점 그대로고, 클릭 시 재검증은 유지됨.
                if _dlc and _dlc <= PRESS_READY_DIST:
                    with state_lock:
                        _was_r2 = state.get("press_ready", False)
                        state["press_ready"] = True
                    if not _was_r2:
                        self._dlog(f"[READY] 누르기 활성 ({_dlc:.2f}m, 잠금 유지 접근 완료) — "
                                   "자동 이동 전체 동결, 클릭 대기")
                    return
                if _dlc and _dlc > PRESS_CLOSE_DIST + 0.03:
                    with state_lock:
                        _extc = state["arm_ext"]
                    if _extc is not None and float(_extc) < ARM_EXT_MAX - 0.005:
                        _stepc = max(0.02, min(0.06,
                                     0.35 * (_dlc - PRESS_CLOSE_DIST)))
                        _stepc = min(_stepc, _dlc - PRESS_CLOSE_DIST)
                        self._approach_sent = time.time()
                        self._dlog(f"[APPROACH] 자동 접근(depth, 잠금 유지) "
                                   f"+{_stepc*100:.0f}cm (버튼 {_dlc:.2f}m)")
                        self._send_goal([ARM_JOINT],
                            [max(ARM_EXT_MIN, min(ARM_EXT_MAX,
                                                  float(_extc) + _stepc))])
                        return
            # [진동 방지] 방금(4초 내)까지 그 자리에서 타겟을 봤으면 — 움직이지 말고
            # 재인식을 기다린다. (정렬 위치에서 일시적으로 안 읽힐 때, 군집 추적이
            # 시야를 끌고 내려가 "내려가면 읽히고 올라가면 놓치는" 무한 왕복 방지)
            lk_hold = getattr(self, "_target_lock", None)
            if lk_hold and time.time() - lk_hold["ts"] < 4.0:
                return

            # ── 맵 유도 탐색: 타겟이 배치에 있고 맵 정합이 신선하면, 군집 중심이
            # 아니라 "맵이 예측한 타겟 위치"로 시야를 유도. 가장자리 버튼(문열림 등)
            # 에서 군집 추적과 타겟 서보가 반대로 끌던 줄다리기(예산 2회 소진 실측,
            # 15:55~15:57) 제거 — 두 컨트롤러가 같은 지점을 향하게 함.
            _mc = getattr(self, "_map_cells", None)
            if (_mc and target in _mc
                    # 신선도 12초: 앵커 판독 주기(5~10초 실측)보다 길게 — 3초였을 땐
                    # 판독 사이 공백에 군집 SEEK가 하이재킹해서 문열림을 놓침 (16:29 실측).
                    # 12초 넘게 정합이 끊기면(진짜 실종) 군집 SEEK가 재획득 담당.
                    # 그 사이 이동은 정렬 스텝(±35px)뿐이라 ±45px 관용 내.
                    # (지글 ±22px 은 2026-11-13 제거 — 관용은 그대로 두어 더 넉넉해졌다)
                    and time.time() - getattr(self, "_map_cells_ts", 0) < 12.0):
                gx, gy = _mc[target]
                sex_m, sey_m = gx - CX, gy - CY
                if abs(sey_m) < 45 and abs(sex_m) < 45:
                    # 예상 위치 도달 — 고칠 것이 없으니 **대기**한다.
                    #
                    # 🔴 2026-11-13: 여기 있던 "인식 부스트 지글"(lift ±1.2cm 교대)을
                    #    제거했다. 목적은 "정반사를 깨서 글자 판독을 유도"였는데,
                    #    그 판독 자체를 못 믿는다는 것이 실측으로 확정됐다.
                    #      · 11-13 13:33~13:35 차내 패널(배치 [[문열림,3,-],[-,2,5],
                    #        [종,1,4]])에서 없는 글자가 읽혔다 — '^'×8 '9'×14 '7'×6 '11'×2.
                    #      · 13:35:30 부터 **'2' 자리(y≈313, '2' 40건의 중앙값과 동일)가
                    #        '3' 으로 읽혔고** 누르기가 그 박스를 잠갔다(lock=(336,312)).
                    #      · 지글이 돈 55초 동안 진짜 '3'(y≈225)은 3번만 읽혔고
                    #        13:34:04 이후로는 0번이다.
                    #    대가는 확실했다. 기준점이 표값이 아니라 **측정값**이라
                    #    (float(lift) + _js) 매 사이클 정착 오차가 중심에 쌓이는
                    #    랜덤워크였다 — 밴드 중심이 0.985 → 1.000 으로 올라갔다
                    #    (표값 0.991 대비 +9mm). 그래서 타겟을 시야에서 놓쳤다.
                    #    (같은 지글이 만든 교착은 전에도 있었다 — 아래 '3분 지글 교착' 주석)
                    #    사용자 결정(2026-11-13): "이제는 높이가 정해졌으니 흔드는 기능은
                    #    없어도 되지 않을까" / "빼고 바로 그 리프트로 표로 갈 수 있게 하자".
                    if time.time() - getattr(self, "_mapwait_log_ts", 0) > 5.0:
                        self._mapwait_log_ts = time.time()
                        self._dlog(f"[SEEK] '{target}' 예상 위치 도달 — 재인식 대기 중")
                    self._seek_pin_back("맵 예상 위치 대기", lift)
                    return
                if not self._may_explore():
                    return
                # 🔴 고정 모드에서 세로를 생략할 때 **여기서 멈추면 안 된다.** 이 블록은
                #    끝이 무조건 return 이라, 높이를 안 움직이는 순간 아래 좌우 보정이
                #    평가조차 안 된다. sey 는 lift 로만 줄어드는 값이라 스스로 회복하지
                #    않으므로 '무동작 + return' 은 탈출구 없는 정지다. 좌우로 흘려보낸다.
                if abs(sey_m) >= 45 and not self._lift_pin_skip(
                        "맵 예상 위치 높이 이동", sey_m):
                    self._dlog(f"[SEEK] 맵 예상 위치로 높이 이동 ('{target}', y{sey_m:+.0f}px)")
                    self._send_goal(["joint_lift"],
                                    [max(0.15, min(1.10, float(lift) - KP_LIFT * sey_m))])
                else:
                    with state_lock:
                        _ba_m = state["base_align"]
                    if _ba_m:
                        # 넛지가 거부돼도(이동 중 등) 로그만 반복되던 스팸 방지
                        if time.time() - getattr(self, "_seekx_log_ts", 0) > 4.0:
                            self._seekx_log_ts = time.time()
                            self._dlog(f"[SEEK] 맵 예상 위치로 전후 이동 "
                                       f"('{target}', x{sex_m:+.0f}px)")
                        self._maybe_base_nudge(sex_m, None)
                return

            # 타겟 미인식 → "버튼처럼 생긴 것들"(비숫자 포함) 군집 = 패널 후보 중심으로
            # 시야를 옮김 (집요 추적). 글자를 못 읽는 원거리에서도 작동.
            boxes = list(getattr(self, "_panel_boxes", []))
            if time.time() - getattr(self, "_panel_ts", 0) > 2.5:
                boxes = []

            # ── 패널 시야 가드: 배치 타겟 + 박스 3개 이상 보이면 군집의 "옆으로
            # 끌기"(높이/전후 중심 맞추기) 금지. 판독 가뭄이 아무리 길어도 예상
            # 위치를 지키며 ①멀면 전진(판독 거리 확보) ②가까우면 대기한다.
            #   (②는 2026-11-13 까지 '지글' 이었다 — 위 제거 주석 참고)
            # 군집 추적은 패널을 정말 잃었을 때(박스<3)만 재획득용으로 발동.
            # (줄다리기로 예산 16cm 소진 반복 실측 — 시간 창 연장으로도 못 막던 것)
            _lay_toks = {tok for r in _layout_rows for tok in r if tok.strip()}
            if target in _lay_toks and len(boxes) >= 3:
                # 탈출구: 정합이 30초+ 죽어 있으면 (판독 가뭄 — 지글도 무성과)
                # "잘못된 자리를 성실히 지키는" 교착이므로, 군집 재센터링을 1회
                # 허용해 앵커가 읽히는 시야로 복귀시킨다 (30초에 1회 스로틀 —
                # 줄다리기 회귀 방지). '5' 선택 후 3분 지글 교착 실측(18:05~08).
                if (time.time() - getattr(self, "_map_cells_ts", 0) > 30.0
                        and time.time() - getattr(self, "_guard_esc_ts", 0) > 30.0):
                    self._guard_esc_ts = time.time()
                    self._dlog("[SEEK] 자리 지킴 무성과 30초 — 군집 재센터링 1회 허용")
                    # return 없이 아래 군집 블록으로 통과 → 재센터링 1회
                else:
                    if time.time() - getattr(self, "_panelwait_log_ts", 0) > 5.0:
                        self._panelwait_log_ts = time.time()
                        self._dlog(f"[SEEK] 패널 시야 내 — '{target}' 자리 지킴 (전진만)")
                    if self._may_explore():
                        _wd = self._depth_at(CX, CY)
                        with state_lock:
                            _ext_g = state["arm_ext"]
                        if (_wd and _wd > 0.35 and not self._nudging
                                and _ext_g is not None
                                and float(_ext_g) < ARM_EXT_MAX - 0.005):
                            _st_g = min(0.04, _wd - 0.30)
                            self._approach_sent = time.time()
                            self._dlog(f"[APPROACH] 판독 거리 확보 전진 +{_st_g*100:.0f}cm "
                                       f"(벽 {_wd:.2f}m)")
                            self._send_goal([ARM_JOINT],
                                [max(ARM_EXT_MIN, min(ARM_EXT_MAX,
                                                      float(_ext_g) + _st_g))])
                        else:
                            # 🔴 2026-11-13: 지글 제거 — 위 '맵 예상 위치 도달' 과 같은
                            #    이유. 바로 위 '판독 거리 확보 전진'(팔)이 더 나은
                            #    수단이고, 그 조건이 안 되면 대기한다. 이 블록에는 이미
                            #    "자리 지킴 무성과 30초 → 군집 재센터링 1회" 탈출구가 있다.
                            self._seek_pin_back("패널 시야 내 자리 지킴", lift)
                    return

            if len(boxes) >= 2:
                mx = sum((b["x1"] + b["x2"]) / 2 for b in boxes) / len(boxes)
                my = sum((b["y1"] + b["y2"]) / 2 for b in boxes) / len(boxes)
                sex, sey = mx - CX, my - CY
                # 군집 depth 게이트: 박스별 depth 중 가장 가까운 값으로 판정.
                # ① 최근접이 1.5m 밖 → 패널일 수 없음 (팔 0.5m)
                # ② 전부 측정 불가 → 검은 바퀴 등 IR 흡수 오탐 의심 (실측 사례)
                # 어느 쪽이든 쫓아가지 않고 제자리 대기 (진짜 패널이면 글자 판독이 곧 잡음)
                _zs = [self._depth_at(int((b["x1"] + b["x2"]) / 2),
                                      int((b["y1"] + b["y2"]) / 2)) for b in boxes]
                _zv = [z for z in _zs if z is not None]
                if (not _zv) or min(_zv) > DET_MAX_DEPTH:
                    if time.time() - getattr(self, "_seek_far_ts", 0) > 5.0:
                        self._seek_far_ts = time.time()
                        self._dlog("[SEEK] 군집 depth 전부 측정불가 — 오탐 의심, 접근 안 함"
                                   if not _zv else
                                   f"[SEEK] 군집이 {min(_zv):.2f}m 밖 — 오탐 의심, 접근 안 함")
                    return
                COARSE = 45          # 군집은 대략 중앙이면 충분 (정밀 정렬은 타겟 발견 후)
                if not self._may_explore():
                    return
                # 🔴 위 맵 유도와 같은 이유로 '무동작 + return' 이 되면 안 된다.
                #    승강장 ▼ 의 군집 중심은 기하학적으로 sey ≈ -49~-55px (▲▼ 간격 62mm
                #    + 조준 오프셋)라 **거리 전 구간에서 COARSE(45) 를 넘는다** — 이 분기에
                #    닿기만 하면 ▼ 는 반드시 정지 쪽이 된다(▲ 는 -5~+31 이라 안 걸린다).
                #    좌우 보정과 판독 거리 확보 전진은 여전히 유효한 액추에이터다.
                if abs(sey) >= COARSE and not self._lift_pin_skip(
                        "군집 중심 높이 이동", sey):
                    self._dlog(f"[SEEK] 군집 중심으로 높이 이동 (y{sey:+.0f}px)")
                    self._send_goal(["joint_lift"],
                                    [max(0.15, min(1.10, float(lift) - KP_LIFT * sey))])
                elif abs(sex) >= COARSE:
                    # 몸체이동 OFF/X정렬 소진이면 어차피 못 움직임 — 헛로그 스팸 방지
                    with state_lock:
                        _ba_seek = state["base_align"]
                    if not _ba_seek:
                        if time.time() - getattr(self, "_seek_off_ts", 0) > 10.0:
                            self._seek_off_ts = time.time()
                            self._dlog("[SEEK] 전후 이동 필요하나 몸체이동 OFF — 생략")
                        return
                    # (SEEK 회수 상한은 제거 — 사용자 결정 2026-07-13. 가드에 거부된
                    # 시도까지 세서 3번 만에 로봇이 굳던 부작용. 과도 이동 방지는
                    # 16cm 마스터 예산 + 타겟당 리셋이 담당)
                    self._dlog(f"[SEEK] 군집 중심으로 전후 이동 (x{sex:+.0f}px)")
                    self._maybe_base_nudge(sex, None)
                else:
                    # 군집은 중앙인데 타겟 글자가 안 읽힘 → 우선 "다가가서" 읽기 시도
                    # (가까울수록 글자가 커져 읽힘. depth로 벽 여유 26cm+ 유지)
                    wall_d = self._depth_at(CX, CY)
                    if (wall_d and wall_d > 0.30 and not self._nudging
                            and self._may_explore()):
                        with state_lock:
                            ext_now = state["arm_ext"]
                        if ext_now is not None:
                            step = min(0.04, wall_d - 0.26)
                            self._approach_sent = time.time()
                            self._dlog(
                                f"[APPROACH] 군집 접근 +{step*100:.0f}cm (벽 {wall_d:.2f}m)")
                            self._send_goal([ARM_JOINT],
                                [max(ARM_EXT_MIN, min(ARM_EXT_MAX,
                                                      float(ext_now) + step))])
                            return
                    # 더 못 다가가는데도 8초+ 안 읽힘 → 시점 흔들기
                    e_t = self._det_mem.get(target)
                    last_seen = e_t["ts"] if e_t else 0
                    if time.time() - last_seen > 8.0:
                        self._scan_step(lift, amp_l=0.03, amp_b=0.02)
                return

            # 아무 단서도 없음 → 더 넓게 두리번 (lift ±5cm, 베이스 ±3cm)
            self._scan_step(lift, amp_l=0.05, amp_b=0.03)
            return
        # 타겟 확보 → 탐색 기준점은 놓는다(다음 탐색에서 다시 정한다).
        # 🔴 다만 **패턴 진행도(_scan_seq)는 유지한다.** 재잠금마다 0 으로 되돌리면
        #    패턴이 1번(lift +amp)에서 한 발도 못 나아간다 — 2026-09-10 실측에서
        #    "튐" 두 번이 **둘 다 `[SCAN] 탐색 1`** 이었다. lift−, home 복귀, 팔 앞뒤,
        #    베이스 앞뒤를 한 번도 못 써 보고 위로만 튀는 것이 래칫의 절반이었다.
        #    타겟이 바뀌면 그때 처음부터 돈다(새 버튼이면 스윕도 새로 시작해야 한다).
        self._scan_home_lift = None
        self._scan_home_ext  = None
        if getattr(self, "_scan_tgt", None) != target:
            self._scan_tgt = target
            self._scan_seq = 0
        b  = det["box"]
        # 조준점(카메라 중앙 + 거리별 손끝 오프셋) 기준 2축 오차
        ox, oy = _aim_offsets(tdist)
        ex = (b["x1"]+b["x2"])/2 - (CX + ox)
        ey = (b["y1"]+b["y2"])/2 - (CY + oy)
        dz = _dead_zone_px(tdist)          # 거리 기반 허용오차 (±0.6cm 상당)
        # ── 정조준(strict) 과 정렬 유지(hold) 를 가른다 ──────────────────────
        # 링 [dz, dz+CENTER_HOLD_PAD] 는 **유지**다. 접근과 polish 는 계속 돌리고,
        # 아래쪽 큰 추적 보정(KP_LIFT*ey 통째)만 건너뛴다 — 그 건너뛰기가 원래
        # 의도(경계 덜덜거림 방지)였고, `return` 은 그 의도를 넘어 로봇을 통째로
        # 세우는 부작용이었다. CENTER_HOLD_PAD 주석에 실측이 있다.
        # ── 고정 모드의 세로 판정 ────────────────────────────────────────
        # 표를 아는 동안에는 lift 를 안 움직인다(아래 여섯 자리). 그 상태에서 ey 로
        # CENTERED 를 요구하면 **영원히 안 켜지고 누르기 버튼이 안 열린다** —
        # 2026-09-10 13:52:49~13:53:21 '링 덫' 33.4초와 같은 모양이고, 표값 ±15mm
        # 클램프가 2026-09-10 15:29 에 실패한 것도 이것이다(CENTERED·APPROACH·READY
        # 0회). 이번에 다른 점은 **세로 판정 자리를 전부 같이 바꾼다**는 것뿐이다.
        # → 세로는 "lift 가 표값 근처인가"로 본다. ey 는 판정에서 빼되 계속 기록한다.
        # 🔴 표를 모르면(_pin_h is None) 아래 세 판정 모두 기존 ey·dz 기준 그대로다.
        _pin_h, _pin_band = _lift_pin()
        _pin_dev = None if _pin_h is None else float(lift) - _pin_h
        _vert_ok = True if _pin_h is None else abs(_pin_dev) <= _pin_band
        if _pin_h is None:
            _vy_in   = abs(ey) < dz
            _vy_hold = abs(ey) <= dz + CENTER_HOLD_PAD
            _vy_out  = abs(ey) > dz + 4
        else:
            # 진입·유지·해제가 모두 같은 기준이다 — lift 는 멈춰 있으므로 경계에서
            # 떨릴 여지가 없다(히스테리시스가 필요했던 이유가 사라진다).
            _vy_in = _vy_hold = _vert_ok
            _vy_out = not _vert_ok
            if time.time() - getattr(self, "_pin_stat_ts", 0) > 5.0:
                self._pin_stat_ts = time.time()
                self._dlog(f"[LIFT] 고정 — lift {float(lift):.3f} / 표값 {_pin_h:.3f} "
                           f"({_pin_dev*1000:+.0f}mm · 허용 ±{_pin_band*1000:.0f}mm) · "
                           f"세로 잔차 y{ey:+.0f}px({_ey_mm(ey, tdist):+.0f}mm, "
                           "판정에서 제외 — 기록만)")
        _strict = abs(ex) < dz and _vy_in
        _hold   = False
        if not _strict:
            with state_lock:
                _latch = state["centered"]
                _rdy   = state.get("press_ready", False)
            # 🔴 READY(초록불 동결) 중이면 _hold 로 들어오지 않는다. 아래 기존 경로로
            #    내려가 **동결을 그대로 유지**한다. "초록불이면 무조건 멈춰서 누를 수
            #    있게"가 사용자 결정이고, 경계에서 동결을 풀면 팔이 다시 나간다
            #    (2026-07-21 ⑤ 실측: READY↔재정렬 5회 반복, lift 꿈틀).
            #    링 덫이 실제로 문제가 되는 구간은 READY **이전의 접근 단계**다.
            _hold = (_latch and not _rdy
                     and abs(ex) <= dz + CENTER_HOLD_PAD
                     and _vy_hold)
        if _strict or _hold:
            if _strict:
                with state_lock:
                    first = not state["centered"]
                    state["centered"] = True
                    state["centered_ts"] = time.time()   # press 클릭 관용 창 판정용
                if first:
                    self._dlog("CENTERED!")
            elif time.time() - getattr(self, "_ring_log_ts", 0) > 5.0:
                # 조용한 교착 금지 — 링에 있다는 사실과 그래서 무엇을 계속하는지
                # 남긴다. centered_ts(press 클릭 관용 창)는 **갱신하지 않는다** —
                # 링은 정조준이 아니므로 관용 창을 연장해 주면 안 된다.
                self._ring_log_ts = time.time()
                self._dlog(f"[HOLD] 정렬 유지 링 (x{ex:+.0f} y{ey:+.0f}px, "
                           f"±{dz}~±{dz + CENTER_HOLD_PAD}px) — 접근·polish 계속, "
                           "누르기는 비활성")
            # ── 누르기 활성(정조준 + 60cm 이내) 순간부터 로봇 완전 정지 ──
            # 자동 접근·polish 서보·베이스 정렬 전부 동결 (사용자 요청: "초록불이면
            # 무조건 멈춰서 누를 수 있게"). 클릭하면 press 시퀀스가 접근~누르기 담당.
            # 오차가 히스테리시스(+4px)를 넘어 CENTERED가 풀리면 동결도 풀려 재정렬.
            with state_lock:
                _was_ready = state.get("press_ready", False)
            # 히스테리시스: 진입 0.25 / 유지 0.28 — depth 지터로 동결이 풀렸다
            # 잠기며 READY 후에도 접근이 한 번 더 나가던 것(11:24:10 실측) 방지
            # 🔴 `_strict and` 가 이 변경의 안전 근거다. 링(유지)에서는 누르기를
            #    절대 활성화하지 않는다 — 링은 0.55m 에서 1.05~1.57cm 오차이고
            #    버튼 지름대가 2cm 다. **접근 게이트는 풀고 누르기 게이트는 그대로**.
            if _strict and tdist is not None and \
                    tdist <= PRESS_READY_DIST + (0.03 if _was_ready else 0.0):
                with state_lock:
                    state["press_ready"] = True
                if not _was_ready:
                    self._dlog(f"[READY] 누르기 활성 ({tdist:.2f}m) — "
                               "자동 이동 전체 동결, 클릭 대기")
                return
            if _was_ready:
                with state_lock:
                    state["press_ready"] = False
            # ── 자동 접근: 정렬됐으면 누르기 직전 거리(20cm)까지 팔을 스스로 전진 ──
            # 살아있는 관측(fresh)일 때만 한 걸음(≤4cm)씩. 정렬이 흐트러지면
            # 아래 재정렬 로직이 잡은 뒤 다시 전진. 접촉 없음(손끝 3cm 앞 정지).
            # 실제 누르기(닫고 꾹)는 여전히 사용자의 명시적 클릭으로만.
            # ── 자동 접근: OCR 없이 "실시간 depth"로 전진 ("한 프레임 문제" 해결) ──
            # 글자는 한 번만 읽혀도 됨 — 정렬(잠금)만 살아 있으면, 남은 전진은
            # 조준점의 depth(매 프레임 갱신, 인식과 무관)가 거리를 대준다.
            lk_ap = getattr(self, "_target_lock", None)
            if (lk_ap and time.time() - lk_ap["ts"] < 20.0
                    and self._goal_done and not self._nudging
                    and time.time() - getattr(self, "_approach_sent", 0) > 1.5):
                d_live = self._depth_at(CX + ox, CY + oy)   # 조준점 실시간 거리
                # 침묵 정체 방지: depth 구멍이면 접근이 조용히 멈추던 것 — 이유를 로그로
                # (문열림 CENTERED 후 20초 무로그 정체 실측, 2026-07-13 16:07)
                if d_live is None and \
                        time.time() - getattr(self, "_dhole_log_ts", 0) > 5.0:
                    self._dhole_log_ts = time.time()
                    self._dlog("[APPROACH] 조준점 depth 측정불가 — 접근 대기 (구멍/반사 의심)")
                if d_live and d_live > PRESS_CLOSE_DIST + 0.03:
                    with state_lock:
                        ext_now = state["arm_ext"]
                    if ext_now is not None:
                        # 팔 한계에 닿았는데 아직 멀면 → 사용자에게 알림 (조용한 교착 방지)
                        if float(ext_now) >= ARM_EXT_MAX - 0.005:
                            if time.time() - getattr(self, "_arm_max_ts", 0) > 8.0:
                                self._arm_max_ts = time.time()
                                self._dlog(f"[APPROACH] 팔 한계(0.5m) 도달 — 버튼 {d_live:.2f}m 남음. "
                                           "로봇을 더 가까이 대야 누르기가 활성화됩니다")
                            return
                        step = max(0.02, min(0.06,
                                   0.35 * (d_live - PRESS_CLOSE_DIST)))
                        step = min(step, d_live - PRESS_CLOSE_DIST)
                        self._approach_sent = time.time()
                        self._dlog(
                            f"[APPROACH] 자동 접근(depth) +{step*100:.0f}cm "
                            f"(버튼 {d_live:.2f}m)")
                        self._send_goal([ARM_JOINT],
                            [max(ARM_EXT_MIN, min(ARM_EXT_MAX,
                                                  float(ext_now) + step))])
                        return   # 팔 이동 중엔 다른 보정 안 함 (같은 컨트롤러 선점 방지)

            # ── 정밀 다듬기(polish): 허용 안이라도 "절반 기준"까지 계속 0으로 수렴 ──
            # 확대 화면에서도 버튼이 십자에 붙도록. fresh 관측 + 관측 1회당 1보정.
            act = max(4, int(dz * 0.5))
            if det.get("fresh") and (abs(ex) >= act or abs(ey) >= act):
                e_pol = self._det_mem.get(target)
                if e_pol and e_pol["ts"] != getattr(self, "_polish_ts", None):
                    self._polish_ts = e_pol["ts"]
                    # 모양 전용 정합(앵커 0)으로 추론된 위치를 향해 높이를 움직이지
                    # 않는다 — 2026-09-09 실패판이 그것이었다(글자를 하나도 못 읽은
                    # 추론 위치로 +28mm 까지 흘러 두 행 사이 평면을 눌렀다).
                    if (abs(ey) >= act and not det.get("shape")
                            and not self._lift_pin_skip("polish 높이 보정", ey)):
                        # 🔴 여기에 절대 클램프를 걸지 않는다 — _lift_row_clamp
                        #    독스트링의 "눈 감고 헤매는 것만 묶는다" 참고.
                        self._send_goal(["joint_lift"],
                            [max(0.15, min(1.10,
                                           float(lift) - KP_LIFT * ey * 0.7))])
                    if abs(ex) >= act:
                        self._maybe_base_nudge(ex, tdist)
            return
        # READY 동결 중의 "큰" 오차 점프(3×dz 또는 40px+)는 정렬 이탈이 아니라
        # 오인식 — 로봇이 정지해 있는데 버튼이 그만큼 움직일 수 없다 (라벨이
        # 옆 버튼으로 점프한 것). 이 프레임은 무시하고 동결 유지.
        # (2026-07-21 ⑤ 실측: 모양 정합 재배정 → READY↔재정렬 5회 반복, lift 꿈틀)
        # 진짜 어긋난 경우엔 클릭 시 라이브 재검증이 press를 거부하므로 안전.
        if self._is_press_ready() and \
                (abs(ex) > max(3 * dz, 40) or abs(ey) > max(3 * dz, 40)):
            if time.time() - getattr(self, "_jump_log_ts", 0) > 5.0:
                self._jump_log_ts = time.time()
                # 고정 모드에서 **세로만** 크게 벌어진 것은 라벨 점프가 아니라 대개
                # 표/층 불일치다 — 높이는 표가 정했고 ey 로는 줄일 수단이 없다.
                # 🔴 판정(동결 유지)은 그대로 두고 **사유만** 가른다. _strict 에 19mm 을
                #    넣으면 lift 로 못 줄이는 잔차가 다시 교착을 만든다(15:29 재현).
                if (_pin_h is not None and abs(ey) > max(3 * dz, 40)
                        and abs(ex) <= max(3 * dz, 40)):
                    self._dlog(f"[READY] 표와 세로가 {_ey_mm(ey, tdist):+.0f}mm 다르다 "
                               f"(y{ey:+.0f}px · lift {float(lift):.3f} = 표값 "
                               f"{_pin_h:.3f}) — 층을 잘못 알았거나 라벨이 옆 행이다. "
                               "동결 유지 — 층 확인 필요")
                else:
                    self._dlog(f"[READY] 라벨 점프 무시 (x{ex:+.0f} y{ey:+.0f}px) — "
                               "동결 유지 (오인식으로 판단)")
            return
        # CENTERED는 래치가 아님 — 히스테리시스(+4px) 넘게 벗어나면 해제 후 재정렬
        with state_lock:
            was_centered = state["centered"]
            if was_centered and (abs(ex) > dz + 4 or _vy_out):
                state["centered"] = False
                state["press_ready"] = False   # 정조준이 깨지면 READY 래치도 해제
                was_centered = False
        if was_centered:
            return   # 경계 근처 미세 진동은 무시 (모터 덜덜거림 방지)
        # 이 관측(ts)으로 보정했음을 기록 — 낡은 관측 재사용 방지용
        e_mem = self._det_mem.get(target)
        if e_mem:
            self._servo_acted_ts = e_mem["ts"]
        # ── 조용한 교착 경보 ────────────────────────────────────────────────
        # 오차가 허용 밖에 오래 머무는데 줄일 수단이 막혀 있으면 그 사실을 말한다.
        # 2026-09-10 에 두 번 겪었다 — 클램프가 서보를 자른 건(15:29)과 모양 추론이라
        # 높이 보정이 꺼진 건(14:54). 둘 다 **사용자가 눈으로 먼저 봤다.**
        # 🔴 2026-11-12 — 고정 모드(표가 높이를 정함)에서는 **세로를 이 경보에서 뺀다.**
        #   왜: 고정 모드면 ey 로 높이를 고치지 않고(_lift_pin_skip: "높이는 표가 정한다"),
        #   누르기 판정에서도 세로가 빠진다(start_press 쪽 주석). 즉 ey 가 허용 밖인 것은
        #   고장이 아니라 **설계**다. 그런데 이 경보는 그걸 "ey: 모양 추론 … 글자가 읽혀야
        #   재개" 로 보고했고, 그 문구가 state["align_block"] 을 타고 대시보드의 사람 지시
        #   (_press_block_help)까지 올라갔다 — **틀린 원인을 지목하는 지시**다.
        #   실측도 같은 방향이다: 차내 표본에서 ey>28mm 3건 중 2건이 **성공**했고
        #   ey≤28mm 6건 중 5건이 실패했다. 큰 ey 는 고장 신호가 아니다.
        #   그리고 로그 집계가 오해를 키웠다 — "모양 추론" 경보 84건의 43%가 표 도입 전
        #   한 세션(09/23, 고정모드 0건)이었다. 버전이 섞인 집계였다.
        #   고정 모드의 큰 세로 차이에는 이미 **전용 진단**이 따로 있다: 위
        #   `[READY] 표와 세로가 Nmm 다르다 … 층을 잘못 알았거나 라벨이 옆 행이다`.
        #   그쪽이 사유를 정확히 말하므로 여기서 중복으로, 그것도 틀리게 말하지 않는다.
        _ey_blocks = abs(ey) > dz and _pin_h is None
        if abs(ex) > dz or _ey_blocks:
            if getattr(self, "_offdz_since", None) is None:
                self._offdz_since = time.time()
            _held = time.time() - self._offdz_since
            if _held > 8.0 and time.time() - getattr(self, "_offdz_log_ts", 0) > 8.0:
                self._offdz_log_ts = time.time()
                _blk = []
                if _ey_blocks and det.get("shape"):
                    _blk.append("ey: 모양 추론(앵커 0)이라 높이 보정 생략 — 글자가 읽혀야 재개")
                if abs(ex) > dz:
                    with state_lock:
                        _ba, _bt = state["base_align"], state["base_travel"]
                    if not _ba:
                        _blk.append("ex: 몸체이동 OFF — 좌우를 줄일 수단이 없다")
                    elif _bt >= BASE_TRAVEL_MAX:
                        _blk.append(f"ex: 베이스 예산 소진({_bt*100:.0f}cm/"
                                    f"{BASE_TRAVEL_MAX*100:.0f}cm)")
                # 로그와 **같은 내용**을 상태에도 올린다 — 대시보드가 사람에게 줄 지시를
                # 이걸로 만든다. 비면 None(모름)이지 "막힌 것 없음"이 아니다.
                with state_lock:
                    state["align_block"]    = list(_blk) if _blk else None
                    state["align_block_ts"] = time.time()
                self._dlog(f"[ALIGN] ⚠ {_held:.0f}초째 정조준 밖 "
                           f"(x{ex:+.0f} y{ey:+.0f}px · 허용 ±{dz}px) — "
                           + ("막힌 것 → " + " / ".join(_blk) if _blk else
                              "보정은 나가는데 오차가 안 줄어든다 "
                              "(주차 자세·조준 트림·라벨 오인 의심)"))
        else:
            self._offdz_since = None
        # 상하(ey) → lift 서보. yaw는 고정(카메라만 돌 뿐 손끝 경로를 못 옮김).
        # 앵커 조건: 모양 전용 정합(글자 미판독)으로 추론된 위치에는 높이를 안 맞춘다.
        if _pin_h is not None:
            # 고정 모드: ey 로 높이를 고치지 않는다. 다만 **표값에서 벗어나 있으면
            # 표값으로 되돌린다** — 여기서 나가는 유일한 값은 표값이고 ey 는 안 쓴다.
            # 왜 필요한가: 타겟을 못 읽는 동안 도는 인식 지글(±1.2cm)·탐색 스윕
            # (±1.5cm)이 lift 를 표에서 밀어낸다. 밀린 채로 타겟이 다시 잡히면
            # 세로 판정(_vert_ok)이 영원히 안 켜져 CENTERED 가 막힌다 — 되돌릴
            # 수단이 이 자리밖에 없다("고정"은 얼리는 것이 아니라 표에 붙이는 것).
            # 2초 스로틀: 명령이 목표에 닿을 시간을 준다(매 프레임 재전송 금지).
            if not _vert_ok and time.time() - getattr(self, "_pin_back_ts", 0) > 2.0:
                self._pin_back_ts = time.time()
                self._dlog(f"[LIFT] 표값 복귀 {float(lift):.3f}→{_pin_h:.3f} "
                           f"({_pin_dev*1000:+.0f}mm 벗어남 · 허용 "
                           f"±{_pin_band*1000:.0f}mm) — ey 는 쓰지 않는다 "
                           f"(참고 y{ey:+.0f}px)")
                self._send_goal(["joint_lift"], [max(0.15, min(1.10, _pin_h))])
        elif abs(ey) >= dz and det.get("shape"):
            if time.time() - getattr(self, "_shape_lift_log_ts", 0) > 5.0:
                self._shape_lift_log_ts = time.time()
                self._dlog(f"[LIFT] 모양 추론(앵커 0) 위치라 높이 보정 생략 "
                           f"(y{ey:+.0f}px) — 글자가 읽히면 재개한다")
        elif abs(ey) >= dz:
            # 🔴 폐루프 보정이다. 표·행 기준값으로 묶으면 **수렴이 불가능해진다** —
            #    2026-09-10 15:29 실측: 서보가 0.952~0.953 을 계속 요구했는데 클램프가
            #    0.948 로 잘라 ey 가 -9~-10 에 고정, CENTERED·APPROACH 0회.
            #    물리 한계(0.15~1.10)만 남긴다.
            self._send_goal(["joint_lift"],
                            [max(0.15, min(1.10, float(lift) - KP_LIFT * ey))])
        # 좌우(ex) → 라이다-가드 베이스 전/후진 (토글 ON일 때만, 안전 확인 후)
        if abs(ex) >= dz:
            self._maybe_base_nudge(ex, tdist)

    # ── 누르기(press) 시퀀스 ──────────────────────────────────────────
    def _on_runstop(self, msg):
        """물리 런스톱 전이 감시 — 눌리면 자세를 기억하고, 풀리면 **되돌린다.**

        🔴 왜 (2026-10-12 12:56 실측):
            12:56:28 ON  → lift 0.873 → **0.59** (28cm 자유낙하)
            12:57:05 OFF → **17초 동안 그대로** — 드라이버는 마지막 목표를 기억하지 않는다
            12:57:22 사람이 수동으로 목표를 보내고서야 올라옴
        런스톱은 모터 전원을 끊고, Stretch 의 lift 는 중력 보상을 모터가 하므로 떨어진다.
        해제해도 스스로 안 올라온다. 그래서 여기서 되돌린다.

        복구 조건을 좁게 둔다 — 넓히면 엉뚱할 때 팔이 움직인다:
          · 실제로 **10mm 이상 떨어졌을 때만** (측정 잡음으로 움직이지 않게)
          · 목표가 **조작반 대역(LIFT_PANEL_BAND) 안일 때만**
          · 복구는 **lift 하나만** — 팔 신장(arm_ext)은 안 건드린다(뻗는 방향이라 더 위험)
        """
        try:
            now = bool(msg.data)
        except Exception:
            return
        with state_lock:
            if now == bool(state.get("runstopped")):
                return
            state["runstopped"] = now
            state["runstop_ts"] = time.time()
            if now:
                state["runstop_drop"] = {"lift": state.get("lift"),
                                         "arm_ext": state.get("arm_ext"),
                                         "at": time.time()}
                state["runstop_fell_mm"] = None
                _want = None
            else:
                _d = state.get("runstop_drop") or {}
                _b, _n = _d.get("lift"), state.get("lift")
                _fell = (None if (_b is None or _n is None) else (_b - _n) * 1000.0)
                state["runstop_fell_mm"] = None if _fell is None else round(_fell, 0)
                _want = (_b if (_fell is not None and _fell >= 10.0
                                and LIFT_PANEL_BAND[0] <= _b <= LIFT_PANEL_BAND[1])
                         else None)
                _fell_s = "모름" if _fell is None else f"{_fell:+.0f}mm"
        if now:
            self._dlog("[RUNSTOP] 🔴 눌림 — 모터 전원 끊김, 팔이 떨어진다. 직전 자세 기억")
            return
        if _want is None:
            self._dlog(f"[RUNSTOP] 해제됨 — 떨어진 양 {_fell_s}. 복구 안 함"
                       "(10mm 미만이거나 목표가 조작반 대역 밖)")
            return
        self._dlog(f"[RUNSTOP] 해제됨 — {_fell_s} 떨어졌다. lift 를 {_want:.3f} 로 되돌린다")
        threading.Thread(target=self._move_joint_wait,
                         args=("joint_lift", _want, 3, 12.0), daemon=True).start()

    def _move_joint_wait(self, joint: str, pos: float, sec: int, timeout: float) -> bool:
        """관절 하나를 목표 위치로 움직이고 완료까지 블로킹 대기. 성공 여부 반환.
        (press 전용 — 별도 스레드에서 호출됨)"""
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            # ★_last_motion_ts는 '실제로 보낸' 경우에만 갱신 — 실패해도 갱신하면
            # _may_explore가 '안 움직였는데 움직인 걸로' 보고 쿨다운을 먹는다.
            self._dlog(f"[MOVE] ⛔ 액션서버 없음(2.0s) — 관절이동 유실: {joint}")
            return False
        self._last_motion_ts = time.time()   # [A안] 이동 발생 기록 — 전송 성공 경로에서만
        done = threading.Event()
        ok = {"v": False}
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [joint]
        pt = JointTrajectoryPoint()
        pt.positions = [float(pos)]
        pt.time_from_start.sec = int(sec)
        goal.trajectory.points = [pt]

        def on_result(_):
            ok["v"] = True
            done.set()

        def on_resp(fut):
            # fut.result() 무가드였음 — 예외가 나면 rclpy.spin()이 KeyboardInterrupt만
            # 잡으므로 프로세스가 통째로 죽는다(스핀사망 계열). 반드시 감싼다.
            # 예외 시 ok["v"]는 False 그대로 두고 done만 세워 대기루프를 푼다(=실패 반환).
            try:
                h = fut.result()
            except Exception as e:
                self._dlog(f"[MOVE] ⛔ 응답 예외 — 관절이동 실패 처리: {e!r}")
                done.set()
                return
            if h.accepted:
                h.get_result_async().add_done_callback(on_result)
            else:
                self._dlog(f"[MOVE] ⛔ 거부됨 — 관절이 움직이지 않음: {joint}")
                done.set()

        if joint == "joint_lift":
            self._lift_cmd_note(pos, 1)
        self.action_client.send_goal_async(goal).add_done_callback(on_resp)
        done.wait(timeout)
        return ok["v"]

    def start_press(self) -> str | None:
        """누르기 시퀀스 시작. 문제 있으면 사유 문자열, 정상 시작이면 None."""
        if not _authority_ok():
            return "제어권 없음 — 대시보드(8080)에서 엘리베이터 제어권을 부여하세요"
        with state_lock:
            if state["pressing"]:
                return "이미 누르기 진행 중"
            # 깜빡임 관용: 방금(2초 내)까지 CENTERED였으면 클릭 접수 —
            # 진짜 정렬 여부는 아래 라이브 오차 재검증이 판정 (어긋났으면 사유 반환)
            if not state["centered"] and \
                    time.time() - state.get("centered_ts", 0.0) > 2.0:
                return "CENTERED 상태가 아님 (버튼 선택 후 정렬 완료까지 대기)"
            d    = state["target_dist"]
            ext  = state["arm_ext"]
            tgt  = state["target_text"]
            dets = list(state["detections"])
        # ── 누르는 순간의 실제 오차 재검증 (CENTERED 래치를 신뢰하지 않음) ──
        if time.time() - getattr(self, "_last_infer", 0) > 3.0:
            return "인식이 멈춰 있음 (3초+) — OCR 상태 확인"
        # 로봇이 정지 상태이므로 2초 내에 잡힌 박스면 위치 검증에 충분
        # (인식이 깜빡여도 press가 부당하게 거부되지 않도록)
        # [A안] press 검증도 같은 규칙: 2초 내 관측 OR (8초 내 + 그 후 로봇 정지)
        e_pm = self._det_mem.get(tgt)
        lm_p = getattr(self, "_last_motion_ts", 0)
        def _obs_ok(x):
            if x.get("text") != tgt or x.get("suspect"):
                return False
            if x.get("age", 9.9) < 2.0:
                return True
            return (x.get("age", 9.9) < 8.0 and e_pm is not None
                    and e_pm["ts"] > lm_p + 0.3)
        det = next((x for x in dets if _obs_ok(x)), None)
        # 모양 추론 근거 press는 분석용으로 명시 기록 (차단은 안 함 — 사용자 결정).
        # 특히 '종'(비상벨)은 오배치 시 대가가 커서 반드시 로그에 남긴다
        if det is not None and det.get("shape"):
            self._dlog(f"[PRESS] {'⚠ ' if tgt == '종' else ''}'{tgt}' press 근거가 "
                       "모양 추론 (글자/심볼 미확인) — 화면 십자 위치 확인 권장")
        if det is None:
            # [한 프레임 대응] 최근 관측은 없지만 위치 잠금이 20초 내면 진행 허용.
            # press 내부의 depth 재측정·근접 재정렬·접촉 판정이 최종 검증을 담당.
            lk_pv = getattr(self, "_target_lock", None)
            if not (lk_pv and time.time() - lk_pv["ts"] < 20.0):
                return "버튼 관측이 오래됨 (이동 후 재확인 안 됨) — 재인식 대기"
            self._dlog("[PRESS] 단일 관측(잠금) 기반 진행 — depth가 검증")
        else:
            _ox, _oy = _aim_offsets(d)
            _bx = (det["box"]["x1"] + det["box"]["x2"]) / 2 - (CX + _ox)
            _by = (det["box"]["y1"] + det["box"]["y2"]) / 2 - (CY + _oy)
            _dz = _dead_zone_px(d) + 2   # 경계선 재측정 잡음으로 인한 억울한 거부 방지
            _pin_s, _ = _lift_pin()
            if _pin_s is not None:
                # 고정 모드: 세로를 dz 로 요구하면 초록불은 켜지는데 클릭은 거부되고,
                # 재정렬을 시켜도 lift 는 못 움직인다 = 무한 루프. 세로는 **표대로
                # 왔는가**(19mm)만 본다. 좌우는 폐루프가 살아 있으므로 그대로.
                if abs(_bx) >= _dz:
                    # CENTERED 해제 → 서보가 즉시 재정렬 (히스테리시스 교착 방지)
                    with state_lock:
                        state["centered"] = False
                    return (f"좌우 정렬 어긋남 (x{_bx:+.0f}px, 허용±{_dz}) — "
                            "자동 재정렬 시작, 몇 초 뒤 다시 누르세요")
                # 🔴 세로는 **기록만 한다 — 거부하지 않는다** (사용자 결정 2026-09-30:
                #    "좌표는 보정이 될 거 아니야 … 정녕 좌표가 달랐다 해도 그 좌표를
                #    신뢰할 수 있어?? 아니잖아 / 높이는 틀리면 내가 알아서 수정할게").
                #    근거: 2026-09-30 15:31 에 이 게이트가 -49mm 로 막았는데, 같은
                #    순간 깨끗한 프레임의 진짜 잔차는 -6mm 였다. 캐빈에서 로봇이
                #    움직이고 패널이 흔들리는 값으로 누르기를 막는 것이 설계 오류다.
                #    높이의 권위는 표에 있다(사진 86점 ≤3.4mm · 중간층 재추출 ≤0.6mm
                #    · 점등 확인 1건 · 승강장 22회 성공). 좌우 항은 그대로 거부한다 —
                #    그쪽은 베이스 폐루프가 살아 있어 의미 있는 판정이다.
                _mm_s = _ey_mm(_by, d)
                if abs(_mm_s) > PRESS_EY_MAX_MM:
                    self._dlog(f"[PRESS] 세로 잔차 {_mm_s:+.0f}mm "
                               f"(표값 {_pin_s:.3f} · 허용 참고 "
                               f"{PRESS_EY_MAX_MM:.0f}mm · y{_by:+.0f}px @ {d:.2f}m) "
                               "— 기록만, 누르기 진행")
            elif abs(_bx) >= _dz or abs(_by) >= _dz:
                # CENTERED 해제 → 서보가 즉시 재정렬 (히스테리시스 교착 방지)
                with state_lock:
                    state["centered"] = False
                return (f"정렬 어긋남 (x{_bx:+.0f} y{_by:+.0f}px, 허용±{_dz}) — "
                        "자동 재정렬 시작, 몇 초 뒤 다시 누르세요")
        if d is None:
            return "거리 측정 안 됨 (depth ?m)"
        if d > PRESS_DIST_MAX:
            return f"너무 멂 ({d:.2f}m > {PRESS_DIST_MAX}m) — 로봇을 더 가까이"
        with state_lock:
            _ready_latched = state.get("press_ready", False)
        if not _ready_latched and d > PRESS_READY_DIST:
            return (f"아직 접근 완료 전 ({d:.2f}m) — 자동 접근이 "
                    f"{PRESS_READY_DIST*100:.0f}cm 안쪽까지 간 뒤 누르기가 활성화됩니다")
        if ext is None:
            return "팔 위치 미수신 (joint_states 확인)"
        # press 시작 시점의 ROI(OCR 입력 좌표계 박스)를 프레임 메타에 실으려고 집어 둔다.
        # 여기가 det 을 손에 들고 있는 유일한 지점이다. 없으면 None 이고 그대로 기록된다.
        self._press_roi = dict((det or {}).get("box") or {}) or None
        if self._press_roi is None:
            # det 이 없는 경로('단일 관측(잠금) 기반 진행')에서는 잠금이 들고 있는
            # 박스를 쓴다. 안 그러면 이 회차는 점등 측정이 통째로 비어 버린다.
            # 신선도는 위 20초 창이 이미 확인했다(여기 오면 잠금이 유효하다).
            _lkb = (getattr(self, "_target_lock", None) or {}).get("box")
            if _lkb:
                self._press_roi = dict(_lkb)
                self._dlog("[PFRAME] ROI 를 타겟 잠금 박스로 대체 — 이번 회차는 "
                           "관측 det 없이 진행한다(점등 측정을 비우지 않기 위함)")
        # 🔴 새 회차의 표식을 **스레드를 띄우기 전에, 동기적으로** 세운다.
        #   _press_sequence 안에서 하면 대시보드의 첫 /status 조회와 경합한다 —
        #   그 틈에 조회하면 지난 회차의 완료·실패를 이번 것으로 읽는다.
        #   · press_ok_ts/press_fail_ts 를 0 으로: 안 지우면 재시도를 걸자마자
        #     대시보드가 **첫 회차의** press_ok_ts 를 보고 4초 뒤 "ok" 를 돌려준다.
        #     재시도 누르기는 10초 넘게 걸리므로 그 판정을 끝내 못 본다.
        #     (fail-closed: 재시도가 조용히 끝나면 완료 신호가 없어 시간초과로 끊긴다.)
        #   · press_roi_fresh: 이번 회차의 점등 ROI 가 방금 관측한 det 에서 왔나.
        #     대시보드가 점등 '변화 없음' 뒤 재시도를 할지 거를지 이것으로 가른다.
        with state_lock:
            state["press_ok_ts"]   = 0.0
            state["press_fail_ts"] = 0.0
            state["press_roi_fresh"] = bool((det or {}).get("box"))
        threading.Thread(target=self._press_sequence, args=(d, ext, tgt),
                         daemon=True).start()
        return None

    def _press_sequence(self, d: float, start_ext: float, tgt: str = None):
        """[열린 채] 근접 → 재측정·근접 재정렬 → [닫고] 누르기 → 복귀 → 열기."""
        def st(msg):
            with state_lock:
                state["press_status"] = msg
            self._dlog(f"[PRESS] {msg}")

        with state_lock:
            state["pressing"] = True
            state["lit_note"] = None     # 지난 회차 값이 남아 화면에 섞이지 않게
            state["lit_verdict_ts"] = 0.0  # 지난 회차 판정을 이번 것으로 읽지 않게
            _scene0 = state.get("scene")
        # 고정 모드(표를 아는 상태)인가 — 이 시퀀스 내내 같은 답을 쓴다.
        _pin_p, _ = _lift_pin()
        # 누름 검증용 프레임 — 이 회차의 폴더를 정하고 A(누르기 직전)를 남긴다.
        # 요청만 하고 바로 지나간다(인코딩·쓰기는 별도 스레드) — 모션을 늦추지 않는다.
        _pdir = _press_run_dir(_scene0, tgt)
        _proi = getattr(self, "_press_roi", None)
        _press_capture(self, _pdir, "A_before",
                       {"roi_ocr": _proi, "target_dist_m": d, "start_ext": start_ext,
                        "note": "누르기 직전 — 조준 끝, 팔 아직 안 나감"})
        try:
            # READY 동결 상태(≤PRESS_READY_DIST, 정조준 완료)에서 클릭된 경우:
            # 조준은 이미 끝났고 남은 건 몇 cm 전진뿐 → 접근 중 보정·근접 재정렬을
            # 전부 생략하고 "뻗기→닫기→꾹"만 실행 (사용자 요청: 클릭 후 미세조정 금지)
            direct = d <= PRESS_READY_DIST + 0.05   # READY 유지 문턱(0.28)까지 포함
            # A. 그리퍼 연 채 "정렬을 유지하며" 단계 접근:
            #    5cm 전진 → 이동 후 인식 대기 → 박스↔십자 보정 → 반복
            #    (박스 중앙 = 십자 중앙을 움크리기 직전까지 유지)
            d_now = d
            if direct:
                remain0 = d_now - PRESS_CLOSE_DIST
                if remain0 > 0.01:
                    with state_lock:
                        ext_now0 = state["arm_ext"]
                    if ext_now0 is None:
                        ext_now0 = start_ext
                    st(f"1/6 직행 접근: +{remain0*100:.0f}cm (조정 없음)")
                    if not self._move_joint_wait(
                            ARM_JOINT,
                            max(ARM_EXT_MIN, min(ARM_EXT_MAX,
                                                 float(ext_now0) + remain0)),
                            2, 8.0):
                        st("❌ 접근 실패 — 중단"); return
                    d_now = PRESS_CLOSE_DIST
            for _s in range(0 if direct else 8):
                remain = d_now - PRESS_CLOSE_DIST
                if remain <= 0.01:
                    break
                step = min(0.05, remain)
                with state_lock:
                    ext_now = state["arm_ext"]
                if ext_now is None:
                    ext_now = start_ext
                tgt_ext = max(ARM_EXT_MIN, min(ARM_EXT_MAX, float(ext_now) + step))
                st(f"1/6 정렬 유지 접근 {_s+1}: +{step*100:.0f}cm (버튼까지 ~{d_now*100:.0f}cm)")
                if not self._move_joint_wait(ARM_JOINT, tgt_ext, 2, 8.0):
                    st("❌ 접근 실패 — 중단"); return
                # 이동 "후" 프레임의 인식 대기
                end_t = time.time()
                while (getattr(self, "_last_infer", 0) < end_t + 1.0
                       and time.time() - end_t < 4.0):
                    time.sleep(0.1)
                # 거리 갱신 + 중간 보정 (상하 lift / 좌우 베이스)
                with state_lock:
                    d_read = state["target_dist"]
                    dets_m = list(state["detections"])
                d_now = d_read if (d_read and 0.08 < d_read < 1.0) \
                        else max(PRESS_CLOSE_DIST, d_now - step)
                det_m = next((x for x in dets_m
                              if x.get("text") == tgt and x.get("age", 9.9) < 2.5), None)
                if det_m:
                    oxm, oym = _aim_offsets(d_now)
                    bxm = (det_m["box"]["x1"] + det_m["box"]["x2"]) / 2 - (CX + oxm)
                    bym = (det_m["box"]["y1"] + det_m["box"]["y2"]) / 2 - (CY + oym)
                    dzm = _dead_zone_px(d_now)
                    if abs(bym) > dzm and not self._lift_pin_skip(
                            "접근 중 높이 보정", bym):
                        with state_lock:
                            lift_now = state["lift"]
                        if lift_now is not None:
                            # 🔴 클램프 제거(2026-09-10). 이것도 **폐루프**다 — det_m 은
                            #    방금 들어온 관측이다. `2cc05d9` 가 서보에서 없앤 것과
                            #    같은 동역학이 여기 남아 있었다: 표값 ±15mm 밖으로
                            #    수렴해야 맞는 자리(15:29 실측 필요치 +19.7mm)인데
                            #    클램프가 접촉 직전에 끌어내린다. 물리 한계만 남긴다.
                            #    "이웃 행을 누르지 않는다"는 목적은 묶기가 아니라
                            #    **결과 게이트**(아래 D 단계 잔차 판정)가 맡는다.
                            self._move_joint_wait("joint_lift",
                                max(0.15, min(1.10,
                                              float(lift_now) - KP_LIFT * bym)),
                                1, 6.0)
                    if abs(bxm) > dzm:
                        mvm = max(-0.02, min(0.02,
                                  BASE_X_SIGN * bxm * d_now / 420.0 * 0.7))
                        if abs(mvm) >= 0.004:
                            self._base_move(mvm)
            with state_lock:
                near_ext = state["arm_ext"] or start_ext

            # B. 가까워진 위치에서 거리 재측정 (depth 갱신 한 사이클 대기)
            st("2/6 거리 재측정 중…")
            time.sleep(1.3)
            with state_lock:
                d2 = state["target_dist"]
            if not (d2 and 0.08 < d2 < 0.35):
                d2 = max(0.05, d_now)        # 재측정 실패 시 접근 루프의 추정값 사용
                st(f"재측정 실패 → 계산값 사용 ({d2:.3f}m)")
            else:
                st(f"재측정: 버튼까지 {d2:.3f}m")

            # 깊이 위생 검사 — 손끝보다 가까운 '버튼'은 존재할 수 없다(TIP_AHEAD_OF_CAM_M 주석).
            # 한 번은 더 물어본다(깊이 한 프레임이 튄 것일 수 있다). 그래도 같으면 누르지 않는다:
            # 이 값으로 ext 명령을 만들면 팔이 짧게 나가 허공을 찍고, 예전에는 그게 '✅ 완료'였다.
            if d2 < TIP_AHEAD_OF_CAM_M:
                st(f"깊이 이상({d2:.3f}m < {TIP_AHEAD_OF_CAM_M:.4f}m) — 0.3초 뒤 재측정")
                time.sleep(0.3)
                with state_lock:
                    _d3 = state["target_dist"]
                if _d3 and TIP_AHEAD_OF_CAM_M <= _d3 < 0.35:
                    d2 = _d3
                    st(f"재측정 회복: 버튼까지 {d2:.3f}m")
                else:
                    st(f"❌ 깊이 이상 (재측정 {d2:.3f}m < 손끝 오프셋 {TIP_AHEAD_OF_CAM_M:.4f}m — "
                       "물리적으로 불가) — 누르기 실패")
                    self._dlog(f"[PRESS] ⛔ 깊이 위생 검사 실패 — d2={d2:.3f} 재측정={_d3}")
                    self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                    with state_lock:
                        state["press_fail_ts"] = time.time()
                    return

            # ── 세로 게이트 (검사만, 보정 없음) ──────────────────────────────
            # 고정 모드에서 남은 세로 잔차는 "조준이 덜 됐다"가 아니라 **"표와 실제가
            # 다르다"** 는 신호다(높이는 표가 정했고 아무도 못 움직인다). 표가 맞으면
            # 이 값은 mm 대로 떨어진다 — ±6mm 안 92% 닿음 / 19mm 이상 38%.
            # 🔴 여기서 lift 를 고치지 않는다. 검사만 하고, 어긋나면 누르지 않는다.
            # direct(READY 동결 직행) 경로는 아래 B-2 를 통째로 건너뛰므로 세로를
            # 보는 자리가 여기밖에 없다.
            _gate_px = _gate_mm = None
            if _pin_p is not None:
                with state_lock:
                    _dets_g = list(state["detections"])
                # 차단을 하는 게이트다 — 관측 필터가 셋 중 가장 느슨하면 오탐 관측
                # 하나로 정상 누르기를 막는다. start_press 의 `_obs_ok` 와 같은 기준을
                # 쓴다: suspect 배제 + "2초 내 OR (8초 내 + 그 뒤 로봇 정지)".
                _e_pg = self._det_mem.get(tgt)
                _lm_g = getattr(self, "_last_motion_ts", 0)

                def _obs_ok_g(x):
                    if x.get("text") != tgt or x.get("suspect"):
                        return False
                    if x.get("age", 9.9) < 2.0:
                        return True
                    return (x.get("age", 9.9) < 8.0 and _e_pg is not None
                            and _e_pg["ts"] > _lm_g + 0.3)

                _det_g = next((x for x in _dets_g if _obs_ok_g(x)), None)
                if _det_g is not None:
                    _oxg, _oyg = _aim_offsets(d2)
                    _gate_px = ((_det_g["box"]["y1"] + _det_g["box"]["y2"]) / 2
                                - (CY + _oyg))
                    _gate_mm = _ey_mm(_gate_px, d2)
                    # 🔴 기록만 한다 — 거부하지 않는다(사용자 결정 2026-09-30,
                    #    start_press 쪽 주석에 근거를 적었다).
                    if abs(_gate_mm) > PRESS_EY_MAX_MM:
                        self._dlog(f"[PRESS] 세로 잔차 {_gate_mm:+.0f}mm "
                                   f"(표값 {_pin_p:.3f} · 허용 참고 "
                                   f"{PRESS_EY_MAX_MM:.0f}mm · y{_gate_px:+.0f}px "
                                   f"@ {d2:.3f}m) — 기록만, 누르기 진행")

            # B-2. 근접 재정렬: 접근 중 처짐/벽 기울기로 생긴 오차를 "가까운 거리"에서
            #      다시 잡는다. 여기서의 1px는 실거리로 훨씬 작아 정밀함.
            #      (press 중 자동 서보는 잠겨 있으므로 여기서 통제된 lift 보정만 수행)
            if tgt and not direct:
                # 근접 재정렬: 상하(lift) + 좌우(베이스, 가드 확인 포함) 모두 이 거리에서 보정
                # — 접근 중 생긴 드리프트를 복귀 없이 그 자리에서 해결
                # (direct 모드에서는 생략 — READY 동결 시점의 조준을 그대로 신뢰)
                dz2 = _dead_zone_px(d2)
                last_err = None
                aligned  = False
                for _i in range(5):
                    det2 = None
                    t_w = time.time()
                    while time.time() - t_w < 3.0:      # 신선한 타겟 재인식 대기
                        with state_lock:
                            dets2 = list(state["detections"])
                        det2 = next((x for x in dets2
                                     if x.get("text") == tgt and x.get("fresh")), None)
                        if det2: break
                        time.sleep(0.2)
                    if det2 is None:
                        st("근접 재정렬: 재인식 실패 — 기존 조준 유지"); break
                    ox2, oy2 = _aim_offsets(d2)
                    bx2 = (det2["box"]["x1"] + det2["box"]["x2"]) / 2 - (CX + ox2)
                    by2 = (det2["box"]["y1"] + det2["box"]["y2"]) / 2 - (CY + oy2)
                    last_err = (bx2, by2)
                    tx2 = max(6, int(dz2 * 0.75))   # 좌우는 더 엄격 (경계 통과 → 좌우 어긋남 실측)
                    # 세로는 고정 모드에서 표 기준(19mm)이다 — dz2 를 요구하면 lift 로
                    # 줄일 수 없는 잔차 때문에 5회를 헛돌고 아래 결과 게이트로 떨어진다.
                    _vy2 = (abs(_ey_mm(by2, d2)) <= PRESS_EY_MAX_MM
                            if _pin_p is not None else abs(by2) <= dz2)
                    if abs(bx2) <= tx2 and _vy2:
                        st(f"근접 재정렬 OK (x{bx2:+.0f} y{by2:+.0f}px"
                           + (f", 세로 {_ey_mm(by2, d2):+.0f}mm"
                              if _pin_p is not None else "") + ")")
                        aligned = True
                        break
                    moved = False
                    if abs(by2) > dz2 and not self._lift_pin_skip(
                            "근접 재정렬 높이 보정", by2):   # 상하 → lift
                        with state_lock:
                            lift_now = state["lift"]
                        if lift_now is not None:
                            # 🔴 클램프 제거 — det2 는 `fresh` 관측이다(폐루프).
                            #    위 '접근 중 높이' 주석과 같은 이유.
                            _want = max(0.15, min(1.10,
                                                  float(lift_now) - KP_LIFT * by2))
                            # 🔴 moved 는 "쐈다"가 아니라 **"실제로 움직였나"** 여야 한다.
                            #    전에는 명령을 보낸 사실만으로 True 였다 — 명령이 no-op
                            #    이거나(클램프·물리 한계로 현재값과 같음) 액션이 거부돼도
                            #    True 였다. 그러면 `if not moved: break` 가 영원히 안
                            #    걸려 **5회를 변화 없이 전부 소진**한다(최대 ~50초).
                            #    오늘 세 번 만난 '조용한 교착'의 또 다른 얼굴이다.
                            if abs(_want - float(lift_now)) < 0.0005:
                                st(f"근접 재정렬 {_i+1}/5: 높이 보정이 0 — "
                                   f"더 줄일 수단 없음 (y{by2:+.0f}px, lift "
                                   f"{float(lift_now):.3f} 한계)")
                            else:
                                st(f"근접 재정렬 {_i+1}/5: 높이 보정 (y{by2:+.0f}px)")
                                if self._move_joint_wait("joint_lift", _want, 1, 6.0):
                                    moved = True
                                else:
                                    st(f"근접 재정렬 {_i+1}/5: ⛔ 높이 명령이 안 나갔다 "
                                       "— 보정 실패로 센다")
                    if abs(bx2) > max(6, int(dz2 * 0.75)):   # 좌우 → 베이스 (가드 존중)
                        mv = BASE_X_SIGN * bx2 * d2 / 420.0 * 0.7
                        mv = max(-0.025, min(0.025, mv))
                        if abs(mv) >= 0.004:   # 오도메트리 피드백이라 4mm도 정확
                            st(f"근접 재정렬 {_i+1}/5: 좌우 보정 {mv*100:+.1f}cm (x{bx2:+.0f}px)")
                            if not self._base_move(mv):
                                st("❌ 좌우 보정 불가 (막힘) — 복귀")
                                self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                                return
                            moved = True
                    if not moved:
                        break
                    # 이동 "후" 프레임 인식이 나올 때까지 대기 (낡은 오차로 과보정 방지)
                    end_t = time.time()
                    while (getattr(self, "_last_infer", 0) < end_t + 1.0
                           and time.time() - end_t < 4.0):
                        time.sleep(0.1)
                # 🔴 **결과 게이트** — 묶는 대신 말한다. 클램프를 뺀 자리를 여기가 맡는다.
                #    기준을 `dz2*2` → `dz2*PRESS_RESID_MAX_MULT` 로 좁혔다. 근거:
                #      · dz 는 "어느 거리에서든 ±TOL_CM(0.6cm)" 이라는 정의다
                #        (_dead_zone_px). d2≈0.20m 에서 dz2=13px=0.62cm.
                #      · 예전 기준 2·dz2 = 26px = **1.24cm** 다. 버튼 지름이 2cm 대이므로
                #        중심에서 1.24cm 는 **버튼 면을 벗어난다** — 두 버튼 사이 평면을
                #        누르게 된다(2026-09-09 +27.9mm 사고가 그 모양이었다).
                #      · 1.5·dz2 = 0.93cm 는 버튼 반경(~1cm) 안이다. 그래서 1.5 다.
                #    표값에서 몇 mm 떨어졌는지로 게이트를 걸지 **않는다** — 그 값은
                #    "표가 틀렸는가"와 "조준이 틀렸는가"를 섞는다. 주차 자세가 바꾸는
                #    몫(15:29 +19.7mm)은 폐루프가 메워야 하는 것이고, 버튼에 맞았는지는
                #    카메라가 재는 잔차(by2)가 직접 말한다. 표값 이탈은 **진단으로만** 남긴다.
                if last_err:
                    _gate_px, _gate_mm = last_err[1], _ey_mm(last_err[1], d2)
                _ex = _lift_prior_exact()
                if _ex is not None and last_err:
                    with state_lock:
                        _lf_now = state["lift"]
                    if _lf_now is not None:
                        self._dlog(f"[PRESS] 누르기 직전 lift {float(_lf_now):.3f} — "
                                   f"확정 기준값 {_ex:.3f} 에서 "
                                   f"{(float(_lf_now) - _ex) * 1000:+.0f}mm "
                                   f"(행 간격 절반 28mm · 승강장 ▲▼ 간격 절반 31mm). "
                                   f"잔차 y{last_err[1]:+.0f}px")
                # 세로 항만 고정 모드에서 19mm 로 **교체**한다(좌우는 그대로).
                # 1.5*dz2 는 d≈0.20m 에서 9.3mm 라, 19mm 를 얹기만 하면 기존 기준이
                # 먼저 걸려 새 게이트가 아무 일도 안 한다. 표를 모르면 기존 기준 그대로.
                # 🔴 고정 모드에서는 세로가 **판정에서 빠진다** — 기록만 한다
                #    (사용자 결정 2026-09-30, start_press 쪽 주석에 근거).
                #    좌우 항(last_err[0])은 그대로다. 표를 모르면 예전 기준 그대로.
                if _pin_p is not None and last_err:
                    _mm_r = _ey_mm(last_err[1], d2)
                    if abs(_mm_r) > PRESS_EY_MAX_MM:
                        self._dlog(f"[PRESS] 세로 잔차 {_mm_r:+.0f}mm "
                                   f"(표값 {_pin_p:.3f} · 허용 참고 "
                                   f"{PRESS_EY_MAX_MM:.0f}mm · y{last_err[1]:+.0f}px "
                                   f"@ {d2:.3f}m) — 기록만, 누르기 진행")
                _vfail = bool(last_err) and _pin_p is None and (
                    abs(last_err[1]) > dz2 * PRESS_RESID_MAX_MULT)
                if not aligned and last_err and (
                        abs(last_err[0]) > dz2 * PRESS_RESID_MAX_MULT or _vfail):
                    # 고정 모드가 아니면 문구도 예전 그대로 둔다(기존 동작 보존).
                    st(f"❌ 근접 재정렬 실패 (x{last_err[0]:+.0f} y{last_err[1]:+.0f}px, "
                       + (f"좌우 허용 ±{dz2 * PRESS_RESID_MAX_MULT:.0f}px ≈ 버튼 반경"
                          f" · 세로 {_ey_mm(last_err[1], d2):+.0f}mm "
                          f"(허용 ±{PRESS_EY_MAX_MM:.0f}mm)"
                          f"{' — 표와 높이가 다르다' if _vfail else ''}"
                          if _pin_p is not None else
                          f"허용 ±{dz2 * PRESS_RESID_MAX_MULT:.0f}px ≈ 버튼 반경")
                       + ") — 복귀")
                    self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                    # 대시보드(scene_press_failed)가 먹는 신호. 위 세로 게이트와 **같은
                    # 사유**로 끝나는 길이라 한쪽만 찍으면 대시보드가 절반만 본다.
                    with state_lock:
                        state["press_fail_ts"] = time.time()
                    return

            # ── 누르기 직전 한 줄: 실제 lift / 표값 / 차이mm / ey 환산mm ──
            # 사후에 "닿았나"를 높이와 대조할 수 있는 기록이다(direct 경로 포함).
            if _pin_p is not None:
                with state_lock:
                    _lf_pr = state["lift"]
                self._dlog(
                    "[PRESS] 고정 높이 — 실제 lift "
                    + (f"{float(_lf_pr):.3f}" if _lf_pr is not None else "미수신")
                    + f" / 표값 {_pin_p:.3f} / 차이 "
                    + (f"{(float(_lf_pr) - _pin_p) * 1000:+.0f}mm"
                       if _lf_pr is not None else "—")
                    + " / ey "
                    + (f"{_gate_mm:+.0f}mm (y{_gate_px:+.0f}px @ {d2:.3f}m)"
                       if _gate_mm is not None else "— (세로 관측 없음)"))

            # C. 이제서야 그리퍼 닫기 (누르기 직전)
            st("3/6 그리퍼 닫기 (누르기 준비)")
            if not self._move_joint_wait(GRIPPER_JOINT, GRIPPER_CLOSE_M, 2, 8.0):
                st("❌ 그리퍼 닫기 실패 — 복귀")
                self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                return

            # D. 누르기: (남은 거리 - 손끝 스탠드오프) + 버튼 스트로크
            need = near_ext + (d2 - FINGER_STANDOFF) + PRESS_DEPTH
            push = max(ARM_EXT_MIN, min(ARM_EXT_MAX, need))
            # 🔴 2026-11-12 — 상한에 깎였으면 **누르지 않는다.**
            #   종전에는 min(ARM_EXT_MAX, ...) 이 부족분을 조용히 삼켰다. 팔이 물리적으로
            #   버튼에 닿을 수 없는 상태인데 누르기를 그대로 진행하고, 뒤의 측정은
            #   "명령 vs 실제 차이 0" 으로 나와 **일반 허공과 구별되지 않았다** — 로그만
            #   보면 조준 문제로 보인다. 실제 원인은 "로봇이 너무 멀다"다.
            #   로그 전수 29건 중 2건이 이것이었다(둘 다 100% 실패가 보장된 상태였다):
            #     09/04  near 0.480 + 0.072 = 0.552 → 0.500 으로 깎임 (부족 52mm)
            #     10/07  near 0.455 + 0.071 = 0.526 → 0.500 으로 깎임 (부족 26mm)
            #   문턱은 발명하지 않고 상수에서 끌어낸다: 부족분이 PRESS_DEPTH 이하면
            #   손끝이 버튼 표면에는 닿는다(스트로크만 줄어든다). 그걸 넘으면 표면에도
            #   못 닿는다 = 확실한 허공이다. 관측된 두 건은 26·52mm 로 둘 다 넘는다.
            if need - push > PRESS_DEPTH:
                _short_mm = (need - push) * 1000
                st(f"❌ 팔 상한 초과 — 베이스를 버튼에 더 붙여야 합니다 "
                   f"(필요 {need:.3f}m, 상한 {ARM_EXT_MAX:.2f}m, {_short_mm:.0f}mm 부족) "
                   "— 복귀")
                self._dlog(f"[PRESS] ⛔ 팔 상한 초과 — 누르지 않는다. 필요 {need:.3f}m "
                           f"= 현재뻗음 {near_ext:.3f} + (거리 {d2:.3f} - 손끝 "
                           f"{FINGER_STANDOFF:.3f}) + 스트로크 {PRESS_DEPTH:.3f} · "
                           f"상한 {ARM_EXT_MAX:.2f}m · 부족 {_short_mm:.0f}mm "
                           f"(> 스트로크 {PRESS_DEPTH*1000:.0f}mm 라 버튼 표면에도 못 닿는다)")
                # 대시보드(scene_press_failed)가 먹는 신호 — 다른 누르기 실패 출구와 같게
                # 찍는다. 안 찍으면 여정이 이 실패를 못 보고 조용히 넘어간다.
                with state_lock:
                    state["press_fail_ts"] = time.time()
                self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                return
            st(f"4/6 누르는 중… →{push:.3f}m")
            if not self._move_joint_wait(ARM_JOINT, push, 2, 8.0):
                # return이 없으면 아래 접촉감지로 그대로 진입 — 팔이 안 움직였으니
                # actual=누르기 전 위치 → shortfall이 커서 "막힘=닿음"으로 오판하고
                # "✅ 누르기 완료"를 잘못 선언한다(뿌리B). 다른 실패분기와 동일하게 복귀+중단.
                st("❌ 누르기 실패 — 복귀")
                self._dlog("[PRESS] ⛔ 누르기 실패 — 이동 안 됨(사용자 미도달)")
                self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
                return
            time.sleep(0.4)
            # B: 팔 최대 전진 순간. 판정에는 쓰지 않는다 — 가림 정도 기록용이다.
            # 판정에 꼭 필요한 건 A 와 C 뿐이라 B 는 끌 수 있게 해 뒀다.
            if PRESS_SAVE_B:
                _press_capture(self, _pdir, "B_push",
                               {"roi_ocr": _proi, "push_cmd_m": push,
                                "note": "팔 최대 전진 — 가림 정도 기록용, 판정 안 씀"})

            # 접촉 감지 (위치 오차): 명령보다 5mm 이상 못 갔으면 막힌 것 = 닿은 것
            # 🔴 2026-10-12 — **접촉 '판정'을 없앴다. 측정만 남긴다.**
            #   종전: shortfall > 5mm → "닿음", 아니면 "허공" → 누르기 실패 선언.
            #   그 판정은 **틀린 쪽으로 틀렸다.** 팔이 명령대로 끝까지 나가도(shortfall≈0)
            #   버튼이 그 깊이에 있으면 눌린다 — 2026-10-02 차내 1층이 "✗ 허공" 으로 찍혔는데
            #   **버튼 점등이 사진으로 확인**됐다. 전수 29건 중 11건이 "허공"인데, 그 중 몇이
            #   진짜 미접촉인지 **shortfall 로는 가를 수 없다.**
            #   🔴 2026-11-18 정정 — 위 괄호에 있던 "점등도 현 지표로 미분리" 는 **틀렸다.**
            #     그때 쓴 지표가 '붉기'(R-(B+G)/2)였고, 램프는 켜지면 포화해서 R·G·B 가 다
            #     오르기 때문에 붉기로는 안 갈렸던 것뿐이다. **밝기로 재면 갈린다** —
            #     ROI 안 R>200 화소비율로 과거 스냅샷 32건 전수를 재니
            #       꺼짐 0.0~9.8% (n=21) / 켜짐 13.0~48.8% (n=21) — **겹침 0**.
            #     지금은 _press_lit_compare 가 매 회차 [LIT] 로 기록한다(b43cdbd).
            #     ⚠ 그래도 **여기 판정은 그대로 둔다** — 32건 중 9건이 "변화 없음" 인데 그 중
            #       하나(11/18 승강장 's')는 여정이 성공했다. 변화 없음 ≠ 누르기 실패다.
            #       그 9건이 ⓐ 못 눌렀다 / ⓑ 사람이 먼저 눌렀다 중 어느 쪽인지 가른 뒤에
            #       판정으로 승격할 것. 가르는 법: A(누르기 직전) 값이 이미 높으면 ⓑ.
            #   그리고 판정이 맞았다 해도 **코드가 할 수 있는 일이 없다** — 재시도 로직이 없고,
            #   결국 사람에게 "불이 켜졌으면 다음" 을 묻는다. 사람은 어차피 눈으로 본다.
            #   그 사이 사용자는 틀린 "실패" 때문에 '다음'을 여러 번 더 눌러야 했다(10/7 ⑤ 3회).
            #   → **shortfall 은 계속 기록한다**(진짜 데이터다). 다만 성공/실패로 부르지 않고,
            #     누르기 실패 신호(press_fail_ts)도 여기서는 안 올린다.
            shortfall_mm = None
            with state_lock:
                actual = state["arm_ext"]
            if actual is not None:
                shortfall_mm = (push - actual) * 1000.0
                st(f"팔 진행 측정: 명령 {push:.3f} vs 실제 {actual:.3f} "
                   f"(차이 {shortfall_mm:+.0f}mm) — 기록만, 접촉 여부는 사람이 본다")
                time.sleep(0.8)

            st(f"5/6 복귀 중… →{start_ext:.3f}m")
            self._move_joint_wait(ARM_JOINT, start_ext, 4, 12.0)
            # C: 주 판정 프레임. 팔이 빠져 패널이 다시 보이는 첫 순간이다.
            #    A 와 같은 자세여야 비교가 성립하므로 두 메타의 lift/arm_ext 를 대조할 것.
            # D: C+2초 — 점등이 늦는 패널 대비. 둘 다 스레드에서 쓰므로 여기서 안 기다린다.
            _press_capture(self, _pdir, "C_after",
                           {"roi_ocr": _proi, "shortfall_mm": shortfall_mm,
                            "note": "복귀 완료 직후 — 증거 프레임(판정 아님)"})
            _press_capture(self, _pdir, "D_after2s",
                           {"roi_ocr": _proi, "note": "C+2초 — 점등 지연 대비"},
                           delay=2.0)

            st("6/6 그리퍼 여는 중… (인식 모드 복귀)")
            self._move_joint_wait(GRIPPER_JOINT, GRIPPER_OPEN_M, 2, 8.0)

            # ── 접촉 판정을 **쓴다** (2026-09-23) ────────────────────────────────
            # 이 판정은 위에서 계산해 화면과 프레임 메타(C_after)에 싣기까지 하면서도
            # **아무도 보지 않았다.** 실측(누르기 전수 14건): 허공(shortfall 0mm) 4건이
            # 전부 '✅ 누르기 완료'로 찍혔고, 그게 press_ok_ts 를 세워 여정이 다음 단계로
            # 갔다. 홀에서 나면 오지 않는 엘리베이터 앞에서 ②③ 으로 가고, 사용자는
            # "호출했습니다"만 듣는다 — 뿌리 B(실패가 사용자에게 전달되지 않는다) 그 자체다.
            # 바로 위 D(누르기 이동 실패) 분기가 이미 같은 이유로 "복귀+중단"을 한다.
            # 같은 방침을 여기 적용한다. 임계(>5mm)는 건드리지 않는다 — 판정 결과를 쓸 뿐이다.
            #
            # 왜 여기(6/6 뒤)인가: 판정 직후에 끊으면 그리퍼가 닫힌 채 남고 C/D 프레임도
            # 안 남는다. 복귀·그리퍼 열기·증거 프레임은 성공이든 실패든 똑같이 필요하다
            # (실패일수록 더 필요하다). 그래서 **선언만** 갈라진다 — 중복 복귀도 없다.
            #
            # contact is None(팔 위치 arm_ext 를 못 읽음)도 성공이 아니다: 모르면 fail-closed.
            # 🔴 종전에 여기서 `if contact is not True:` 로 **누르기 실패를 선언**하고
            #   `press_fail_ts` 를 올려 대시보드가 사람에게 되묻게 했다. 위 주석의 이유로 뺐다 —
            #   틀린 실패가 사용자의 확인 절차만 늘렸다. 복귀·그리퍼 열기·증거 프레임은 원래
            #   양쪽 경로가 똑같이 했으므로, 분기를 지워도 **동작은 그대로**이고 선언만 사라진다.
            #   (정렬 실패·세로 게이트 쪽 press_fail_ts 는 **건드리지 않았다** — 그쪽은 누르기
            #    전에 멈추는 것이라 성격이 다르다.)
            st("✅ 누르기 완료")
            # 수행 완료 → 타겟 자동 해제 (안 하면 추적·자동접근이 같은 버튼에 재시작됨)
            with state_lock:
                state["press_ok_ts"] = time.time()   # 여정 단계 순차 해제 근거
                state["target_text"] = None
                state["phase"]       = "SELECT"
                state["centered"]    = False
        finally:
            with state_lock:
                state["pressing"] = False

    def _send_single_joint(self, joint_name: str, position: float, duration_sec: int = 2) -> bool:
        """단일 관절 목표 전송. 전송 성공 True / 액션서버 없어 유실되면 False.
        (_send_goal과 같은 정직화 계약 — 조용한 실패를 호출부가 알 수 있게 bool 반환)"""
        self._last_motion_ts = time.time()   # [A안] 수동 조작도 이동 — 관측 기억 무효화
        if not self.action_client.wait_for_server(timeout_sec=1.0):
            self._dlog(f"[GOAL] ⛔ 액션서버 없음(1.0s) — 명령 유실: {joint_name}")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [joint_name]
        pt = JointTrajectoryPoint()
        pt.positions = [position]
        pt.time_from_start.sec = duration_sec
        goal.trajectory.points = [pt]
        self.action_client.send_goal_async(goal)
        self._dlog(f"{joint_name} -> {position:.2f} rad")
        return True

    def set_wrist_pitch(self, pitch: float) -> bool:
        return self._send_single_joint("joint_wrist_pitch", pitch)

    def set_lift(self, lift: float) -> bool:
        return self._send_single_joint("joint_lift", lift, duration_sec=3)

    def set_gripper(self, aperture_m: float) -> bool:
        return self._send_single_joint(GRIPPER_JOINT, aperture_m, duration_sec=2)

    def set_wrist_yaw(self, yaw: float) -> bool:
        return self._send_single_joint("joint_wrist_yaw", yaw)

    def _lift_cmd_note(self, val, n_joints):
        """lift 명령을 기록하고, 직전 명령을 **덮어쓰는** 모양이면 한 줄 남긴다.

        액션서버가 단일-goal 이라 나중에 도착한 goal 이 앞선 goal 을 선점·취소한다.
        그 덮어쓰기가 조용히 일어나면 원인을 못 찾는다 — 2026-09-09(행 높이 0.873 을
        인식 자세의 0.940 이 덮음)·2026-09-10(같은 사고 재발, 이번엔 자세 시퀀스가
        값을 캐싱해서) 두 번 겪었고, 두 번 다 로그에 남은 것은 `-> joint_lift=` 두 줄이
        나란히 찍힌 것뿐이었다. **덮어썼다는 사실 자체**가 찍혀야 한다.

        어디서 쐈는지는 호출자 함수명으로 남긴다 — "행 높이"와 "인식 자세"를 가르는
        것이 진단의 핵심이고, 호출부마다 인자를 추가하는 것보다 이쪽이 싸다.
        """
        try:
            where = _sys._getframe(2).f_code.co_name
        except Exception:
            where = "?"
        where += f"({n_joints}관절)" if n_joints > 1 else ""
        prev, pts, pwhere = getattr(self, "_lift_cmd", (None, 0.0, ""))
        dt = time.time() - pts
        if prev is not None and abs(float(val) - prev) > 0.003 and dt < 2.0:
            self._dlog(f"[LIFT] ⚠ 덮어쓰기 — {dt * 1000:.0f}ms 전 {prev:.3f}"
                       f"({pwhere}) → 지금 {float(val):.3f}({where}). "
                       "단일-goal 서버라 나중 것이 이긴다")
        self._lift_cmd = (float(val), time.time(), where)

    def _send_lift_pinned(self, h, where, tries=_LIFT_SEND_TRIES) -> bool:
        """표값 lift 를 **반드시 앉히는** 전송 — 거부되면 직전 goal 을 기다려 재시도.

        2026-11-18 실기에서 `_lift_row_prior` 의 lift 명령이 **4/4 전부 거부**됐다:
            13:39:24  5F 's'  0.900→0.933    9ms 전 4관절 goal → ⛔ 거부됨
            13:41:02  차내 '3' 0.933→0.991    6ms 전           → ⛔ 거부됨
            13:46:54  3F '^'  0.900→0.837   22ms 전           → ⛔ 거부됨
            13:48:45  차내 '5' 0.837→0.930   75ms 전           → ⛔ 거부됨
        원인은 선점이 아니라 **반려**다. 그래서 `[LIFT] ⚠ 덮어쓰기 … 나중 것이
        이긴다` 주석의 전제가 틀렸다 — 나중 것이 버려진다.

        왜 아무도 재시도하지 않았나: `_send_goal` 은 "보냈다"에 True 를 주고, 거부는
        44~100ms 뒤 `_on_goal_response` 로 **비동기로** 와서 로그만 찍고 버려진다.
        그래서 `_lift_row_prior` 의 `if not node._send_goal(...)` 가드가 한 번도
        안 걸렸다(실기 0건 — `[PRIOR] ⛔ lift 명령이 안 나갔다` 가 없다).

        결과: 세 번은 `_servo_step` 의 '표값 복귀'가 몇 초 안에 구했지만 그건 **타겟
        잠금이 있어야** 도는 경로다. 잠금이 없던 ⑤(13:41:02~47)에서는 리프트가
        0.940 에 **45초** 앉아 있다가 타겟이 재선택되고서야 올라갔다 — 사용자가
        "리프트가 멈춰 있다가 늦게 올라갔다"고 본 것이 이것이다.

        하는 일은 셋뿐이다:
          1) 직전 goal 이 돌고 있으면 끝나길 기다린다 (_LIFT_SEND_WAIT_SEC)
          2) 보낸 뒤 거부 응답을 짧게 확인한다 (_LIFT_ACK_WAIT_SEC)
          3) 거부면 재시도 (tries 번까지)
        🔴 `/select`(Flask 스레드)에서만 부른다 — 스핀 스레드에서 부르면 안 된다
           (`_send_goal` 자체가 wait_for_server 로 블로킹한다).
        """
        want = max(0.15, min(1.10, float(h)))
        for i in range(1, tries + 1):
            t0 = time.time()
            while (not getattr(self, "_goal_done", True)
                   and time.time() - t0 < _LIFT_SEND_WAIT_SEC):
                time.sleep(0.05)
            if not self._send_goal(["joint_lift"], [want]):
                return False      # 액션서버 없음 — _send_goal 이 이미 로그를 남겼다
            rejected, t0 = False, time.time()
            while time.time() - t0 < _LIFT_ACK_WAIT_SEC:
                if (getattr(self, "_goal_done", False)
                        and not getattr(self, "_goal_ok", True)):
                    rejected = True
                    break
                time.sleep(0.02)
            if not rejected:
                return True
            if i < tries:
                self._dlog(f"[LIFT] 거부됨 — {want:.3f} 재전송 "
                           f"{i}/{tries - 1} ({where})")
        self._dlog(f"[LIFT] 🚨 {want:.3f} 전송 {tries}회 모두 거부 ({where}) "
                   "— 표 높이가 적용되지 않았다")
        return False

    def _send_goal(self, joint_names, positions) -> bool:
        """관절 목표 전송. 전송 성공 True / 액션서버 없어 유실되면 False.
        ★_last_motion_ts는 '실제로 보낸' 경우에만 갱신 — 실패해도 갱신하면
        _may_explore가 '안 움직였는데 움직인 걸로' 보고 쿨다운을 먹는다."""
        if not self.action_client.wait_for_server(timeout_sec=1.0):
            self._dlog("[GOAL] ⛔ 액션서버 없음(1.0s) — 명령 유실: "
                       + ", ".join(str(n) for n in joint_names))
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start.sec = 1
        goal.trajectory.points = [pt]
        self._goal_done = False
        self._goal_ok   = True   # 응답 콜백이 거부/예외면 False로 내림
        self._last_motion_ts = time.time()   # [A안] 이동 발생 기록 — 전송 성공 경로에서만
        self.action_client.send_goal_async(goal).add_done_callback(self._on_goal_response)
        self._dlog("-> " + ", ".join(
            f"{n}={p:.3f}" for n, p in zip(joint_names, positions)))
        for _jn, _jp in zip(joint_names, positions):
            if _jn == "joint_lift":
                self._lift_cmd_note(_jp, len(joint_names))
        return True

    def _on_goal_response(self, fut):
        # fut.result() 무가드였음 — 예외가 나면 rclpy.spin()이 KeyboardInterrupt만
        # 잡으므로 프로세스가 통째로 죽는다(스핀사망 계열). 반드시 감싼다.
        try:
            h = fut.result()
        except Exception as e:
            self._goal_ok   = False
            self._goal_done = True   # 대기 루프가 영원히 안 풀리는 것 방지
            self._dlog(f"[GOAL] ⛔ 응답 예외 — 명령 실패 처리: {e!r}")
            return
        if h.accepted:
            h.get_result_async().add_done_callback(lambda _: setattr(self,"_goal_done",True))
        else:
            self._goal_ok   = False
            self._goal_done = True
            self._dlog("[GOAL] ⛔ 거부됨 — 로봇이 움직이지 않음")


def main():
    global _no_ocr
    _no_ocr = "--no-ocr" in _sys.argv      # --standalone과 같은 방식(플래그 하나)
    if _no_ocr:
        print("사진모드: OCR 서버를 띄우지 않습니다 (--no-ocr) — 카메라 확인 전용.",
              flush=True)
    elif not start_infer_server():
        print("추론 서버 시작 실패. 종료합니다.")
        return

    # 진단 로거 시작 + 부팅 스냅샷 (제어권 판정 이전 상태를 먼저 남긴다)
    global _diaglog
    if _diag is not None:
        try:
            _diaglog = _diag.DiagLogger("elevator")
            _diaglog.boot_snapshot({"cwd": os.getcwd()})
        except Exception as _le:
            _diaglog = None      # 로거 없어도 본체는 정상 동작해야 함
            print(f"[경고] robot_diag 로거 생성 실패 — 파일 로그 비활성: {_le}", flush=True)

    # 코드 정체 한 줄 — 이 프로세스가 **로드한** 파일(md5·mtime 은 import 시점)과 HEAD·src_dirty.
    # 대시보드 블랙박스 run_start 의 procs.elev(md5_now·stale)와 대조한다. 둘이 다르면 이 앱은
    # 디스크의 지금 파일이 아닌 코드로 돈다. git 은 느릴 수 있어 스레드로(기동을 막지 않는다).
    if _jlog is not None:
        try:
            _jlog.log_code_identity_async(
                "엘베앱", _SRC_ID,
                lambda s: (_diaglog.log("BOOT", s) if _diaglog else print(s, flush=True)))
        except Exception:
            pass

    # 제어권 초기값: fail-closed — 기본은 False(부여 대기), 대시보드가 /authority로
    # 명시적으로 줄 때만 True가 된다. "대시보드 응답 없음 → 나 혼자 권한 보유" 같은
    # 자동판정은 하지 않는다(권한 없이 열리는 경로를 원천 차단). 사람이 명시적으로
    # 켜는 단독 개발 모드만 --standalone 플래그로 보존.
    _standalone = "--standalone" in _sys.argv
    with state_lock:
        state["authority"] = _standalone
        if _standalone:
            # 단독모드 = 대시보드 없음 = 하트비트 없음 → 워치독(리스 deadman) 면제.
            # inf는 /status에 노출 안 되는 내부값이라 JSON 직렬화에 안전.
            state["lease_deadline"] = float("inf")
    if _diaglog:
        _diaglog.log("AUTH", f"제어권 초기화: standalone={_standalone} → authority={_standalone}")
    print(("제어권: 단독 모드 (--standalone, 보유)" if _standalone
           else "제어권: 부여 대기 (8080에서 주세요)"), flush=True)

    threading.Thread(
        target=lambda: app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False),
        daemon=True,
    ).start()

    # 브라우저 자동 오픈 — standalone일 때만. 대시보드가 spawn한 경우엔 이미
    # iframe 탭 안에서 보이므로 별도 창을 띄우면 사용자가 원하는 "한 화면"이 깨짐.
    if _standalone:
        threading.Timer(1.5, lambda: webbrowser.open("http://localhost:5000")).start()
    print("대시보드: http://localhost:5000", flush=True)

    rclpy.init()
    node = ElevatorTracker()
    _node_ref[0] = node

    # 층 보조 폴링 1회 — push(POST /floor)를 놓친 구간(엘베앱이 나중에 켜진 경우)만
    # 메운다. 스레드로 돌려 기동을 막지 않는다(대시보드가 아직 안 떴을 수도 있다).
    threading.Thread(target=_floor_poll_boot, daemon=True).start()

    # 진단 계측 부착 (기존 노드에 진단용 구독/타이머만 덧붙임 — 로직 변경 없음)
    if _diag is not None and _diaglog is not None:
        _diag.attach(
            node, _diaglog,
            cameras={
                "grip_rect":  "/camera/gripper_camera/color/image_rect_raw",
                "grip_raw":   "/camera/gripper_camera/color/image_raw",
                "grip_old1":  "/gripper_camera/color/image_raw",
                "grip_old2":  "/gripper_camera/color/image_rect_raw",
                "grip_depth": "/camera/gripper_camera/aligned_depth_to_color/image_raw",
                "body":       "/camera/camera/color/image_raw",
            },
            cmd_vel_topic="/stretch/cmd_vel",
            authority_getter=lambda: state.get("authority"),
            phase_getter=lambda: state.get("phase"),
            own_node_name="elevator_tracker",
        )
        # SIGTERM(VSCode 정지 등)으로 죽여도 finally 정리가 돌게 흘려보냄 →
        # 잔재 감소 + "어떻게 죽었나" 기록
        _diag.install_signal_logging(_diaglog, reraise=True)

    # 리스 deadman — 순수 데몬 스레드(ROS 스핀과 운명 분리, 스핀 죽어도 감시 유지)
    threading.Thread(target=_lease_watchdog, daemon=True).start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if _diaglog:
            _diaglog.log("EXIT", "spin 종료 → destroy_node 호출")
        node.destroy_node()
        try: rclpy.shutdown()
        except: pass
        if _diaglog:
            _diaglog.log("EXIT", "destroy_node/shutdown 완료 — 정상 정리")


if __name__ == "__main__":
    main()
