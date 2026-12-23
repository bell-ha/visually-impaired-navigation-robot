#!/usr/bin/env python3
"""
메인 라우터 + 웹 대시보드
- 시리얼 파싱 → interface.py(버튼1/압력) / vision_assistant.py(버튼2)
- 브라우저에서 실시간 로그 확인 + 수동 조작 가능
- 실행: python3 main.py  →  http://localhost:8080 자동 오픈
"""
import atexit
import collections
import json
import os
import signal
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
from pathlib import Path

try:
    import serial
    _SERIAL_OK = True
except ImportError:
    _SERIAL_OK = False
    print("[경고] pyserial 없음 – 시리얼(버튼/압력) 비활성화")
from flask import Flask, Response, jsonify, request, send_from_directory

# ── 경로 설정 ─────────────────────────────────────────────────────────────────
THIS_DIR = Path(__file__).resolve().parent
WEB_DIR  = THIS_DIR / "web"      # 대시보드 정적 페이지 (index.html)

# ── 진단 로거 (간헐 버그 블랙박스) — 같은 폴더의 robot_diag.py 사용 ──
sys.path.insert(0, str(THIS_DIR))
try:
    import robot_diag as _diag
except Exception as _e:          # 로거 없어도 본체는 정상 동작해야 함
    _diag = None
    print(f"[경고] robot_diag 로드 실패: {_e}")
_diaglog = None
# ── 여정 블랙박스 — 같은 폴더의 journey_log.py (없어도 본체는 정상 동작) ──
try:
    import journey_log as _jlog
except Exception as _e:
    _jlog = None
    print(f"[경고] journey_log 로드 실패: {_e}")
ENV_FILE = next(
    (p for p in [
        THIS_DIR / "../../.env",
        THIS_DIR / "../../../.env",
        Path.home() / "GitHub/visually-impaired-navigation-robot/src/.env",
    ] if p.exists()),
    THIS_DIR / "../../.env",
)

# ── 시리얼 설정 ───────────────────────────────────────────────────────────────
SERIAL_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0"
BAUD = 115200

# ── 스피커 설정 ───────────────────────────────────────────────────────────────
# interface.py 스피커: index 0 (HDA Intel PCH)
# vision_assistant.py 스피커: index 0 (같은 장치 사용 — index 1 없음)
VISION_SPEAKER_INDEX = 0

# ── Pull 감지 상수 ────────────────────────────────────────────────────────────
_GRIP_ARM   = 3731
_PULL_TRIG  = 4095
_QUICK_SEC  = 0.80
_GRIP_RESET = 3158
_DEBOUNCE   = 0.25
_SERIAL_BACKOFF_MAX = 60.0    # 재시도 간격 상한(초) — 로그 홍수 방지용 백오프
_SERIAL_SUM_SEC     = 600.0   # 같은 실패가 계속될 때 요약 1줄을 남기는 주기(초)

# ── ROS2 cmd_vel ──────────────────────────────────────────────────────────────
# FastDDS 공유메모리 비활성화(UDP 강제) — 어느 터미널에서 시작해도 적용되도록
# 코드에서 직접 주입 (rclpy import 전이어야 함). 자식(launch·interface·vision)도 상속.
# SHM 반복 고장(유령 참가자·데이터 채널 잠김) 방지 — 2026-07-24
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE",
                      os.path.expanduser("~/.ros/fastdds_no_shm.xml"))
try:
    import rclpy
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String as ROSString
    from control_msgs.action import FollowJointTrajectory   # 팔 수납(트래젝토리) 트리거용
    from trajectory_msgs.msg import JointTrajectoryPoint
    from rclpy.action import ActionClient
    from std_srvs.srv import Trigger
    _ROS_OK = True
    try:
        from nav2_msgs.srv import LoadMap   # 지도(층) 전환용 — 없어도 나머지는 동작
    except ImportError:
        LoadMap = None
    try:
        # map_server 의 yaml_filename 조회용. 종전에는 `ros2 param get` **서브프로세스**를
        # 띄웠는데 그 한 줄이 지도 전환 소요의 90% 였다(2026-11-11 실측: 1,266ms·느릴 때
        # 3s+ / 같은 값을 rclpy 서비스로 읽으면 0.2~1.1ms).
        from rcl_interfaces.srv import GetParameters
    except ImportError:
        GetParameters = None
except ImportError:
    _ROS_OK = False
    LoadMap = None
    GetParameters = None

# ── 로그 버퍼 ─────────────────────────────────────────────────────────────────
_LOG_BUF: collections.deque = collections.deque(maxlen=800)
_log_lock = threading.Lock()
_LOG_SEQ = 0   # 단조증가 id — SSE가 "보낸 개수"(len, 포화 시 고정) 대신 이걸로 커서 삼음

def _log(src: str, msg: str):
    global _LOG_SEQ
    ts = time.strftime("%H:%M:%S")
    text = msg.rstrip()
    with _log_lock:
        _LOG_SEQ += 1
        entry = {"id": _LOG_SEQ, "t": ts, "src": src, "msg": text}
        _LOG_BUF.append(entry)
    # 파일 영속(#15) — 락 밖에서 호출. 이걸로 SSE/UI 소비자는 분리되지만,
    # 자식 stdout 백프레셔는 락과 무관하게 남아 있다(디스크 정체 시).
    if _diaglog:
        try:
            _diaglog.log(src, entry["msg"], echo=False)   # 터미널 에코는 차단(파이어호스)
        except Exception:
            pass


# ── 여정 블랙박스(journey_log.py) 관문 — 2026-09-11 ───────────────────────────────
# 자동 여정 한 번을 ~/.ros/journey/<run>.jsonl 로 남긴다. 목적·제약은 journey_log.py 머리말.
# 훅 규칙 세 가지:
#   · 훅은 `_jr(...)` 로만 부른다 — 레코더가 없거나 무엇이 터져도 여기서 삼킨다
#     (훅 예외 = 여정 사망).
#   · 훅의 **인자 식**은 `_jr` 의 try 밖에서 평가된다. 인자에는 그 지점에서 반드시 정의된
#     이름과 예외를 못 내는 식만 둔다. dict 에서 꺼내야 하면 `_jr_pick` 을 쓴다.
#   · 느린 것(파일·/proc·pgrep·yaml)은 레코더 deferred 로 writer 스레드에 넘긴다.
_DASH_SRC = None
_JR = None
if _jlog is not None:
    try:
        _DASH_SRC = _jlog.src_fingerprint(__file__)   # import 시점 = 이 프로세스가 로드한 코드
        _JR = _jlog.JourneyRecorder(log_fn=lambda m: _log("JOURNEY", m),
                                    src_id=_DASH_SRC, repo_path=str(THIS_DIR))
    except Exception as _e:
        _JR = None
        print(f"[경고] 여정 블랙박스 생성 실패: {_e}")


def _jr(method, *args, **kwargs):
    """블랙박스 훅 단일 관문. 레코더 메서드의 반환(없거나 실패하면 None)."""
    try:
        if _JR is not None:
            return getattr(_JR, method)(*args, **kwargs)
    except Exception:
        pass
    return None


def _jr_traced(name, post=None, ev="call", cap=None):
    """호출 기록 데코레이터 — 인자·반환·지연만 적고 그대로 통과시킨다. 레코더가 없으면 원 함수.
    cap: 반환값을 JSON 으로 이 글자 수까지만 남긴다(응답 본문처럼 클 수 있는 것)."""
    if _JR is None:
        return lambda fn: fn
    try:
        return _JR.traced(name, post=post, ev=ev, cap=cap)
    except Exception:
        return lambda fn: fn


def _jr_caller(depth=2):
    """부른 함수 이름(분석용 태그). 실패하면 None."""
    try:
        return sys._getframe(depth).f_code.co_name
    except Exception:
        return None


def _jr_pick(d, keys):
    try:
        return {k: d.get(k) for k in keys} if isinstance(d, dict) else None
    except Exception:
        return None


def _jr_cancel_post(_ret):
    """대기 함수의 False 가 '취소'인지 '시간초과'인지 — 반환 직후의 cancel 플래그."""
    return {"cancel_flag": bool(_AUTO.get("cancel"))}


def _jr_map_post(_ret):
    """_map_loaded_floor 의 입력 R(우리 기록). P 원문은 바로 앞 map_server_yaml 게이트에 있다."""
    return {"R_path": _loaded_map_path}

# ── Pull 감지기 ───────────────────────────────────────────────────────────────
def _make_pull_detector():
    s = {"armed": False, "t": 0.0, "fired": False}
    def update(val):
        now = time.monotonic()
        if val < _GRIP_RESET:
            s["armed"] = s["fired"] = False
            return False
        if not s["armed"] and val >= _GRIP_ARM:
            s.update(armed=True, t=now, fired=False)
            return False
        if s["armed"] and not s["fired"]:
            if val >= _PULL_TRIG and (now - s["t"]) <= _QUICK_SEC:
                s["fired"] = True
                return True
        return False
    return update

# ── 서브프로세스 관리 ─────────────────────────────────────────────────────────
_procs: dict = {}


def _shutdown_children(why="종료"):
    """대시보드가 끝날 때 **자기가 띄운 자식을 같이 끝낸다.**

    🔴 2026-10-12 — 이게 없어서 고아가 쌓였다. 대시보드를 세 번 재시작했더니
       `interface.py` **4개**, `robot_diag_nav.py` **3개** 가 동시에 돌고 있었다
       (고아는 전부 ppid=1 로 재부모화돼 있었다).
       `interface.py` 는 **Nav2 에 목표를 쏘는 주체**다. 여러 개가 살아 있으면 서로 다른
       목표를 쏠 수 있고 `/cmd_vel` 퍼블리셔도 그만큼 늘어난다 — 바퀴 주인이 둘이 되는,
       이 저장소의 고전적 사고 유형이다. `atexit` 도 시그널 핸들러도 **0개**였다
       (CLAUDE.md 뿌리 C: 프로세스 생명주기).

    SIGTERM → 최대 3초 대기 → SIGKILL.
    ⚠ 엘베앱(`_procs["elevator"]`)은 **여기서 안 건드린다** — 그쪽은
      `/elevator_app{running:false}` 가 **제어권 회수 → 정지 → SIGTERM** 순서로 정리한다.
      여기서 막 죽이면 그 순서가 깨져 팔·바퀴가 중간 상태로 남는다.
    """
    _rec_stop("대시보드 종료")   # 녹화 ffmpeg 도 같이 — 고아로 남으면 화면을 계속 인코딩한다
    for name, pr in list(_procs.items()):
        if name == "elevator" or pr is None:
            continue
        try:
            if pr.poll() is not None:
                continue
            print(f"[SHUTDOWN] {why} — 자식 정리 {name} pid={pr.pid} SIGTERM", flush=True)
            pr.terminate()
        except Exception:
            pass
    _t0 = time.time()
    for name, pr in list(_procs.items()):
        if name == "elevator" or pr is None:
            continue
        try:
            pr.wait(timeout=max(0.2, 3.0 - (time.time() - _t0)))
        except Exception:
            try:
                print(f"[SHUTDOWN] {name} 응답 없음 — SIGKILL", flush=True)
                pr.kill()
            except Exception:
                pass


_prev_sig_handlers: dict = {}


def _install_shutdown():
    """정상 종료(atexit)와 SIGTERM·SIGINT 모두에서 자식을 정리한다.

    ⚠ 기존 `install_signal_logging(reraise=False)` 은 **로깅만** 하고 종료 동작을
      바꾸지 않는다. 우리 핸들러가 뒤에 걸리므로 **이전 핸들러를 보관했다가 같이 부른다**
      — 그래야 그 로깅이 그대로 남는다.
    """
    atexit.register(_shutdown_children, "atexit")

    def _h(signum, frame):
        _shutdown_children(f"signal {signum}")
        prev = _prev_sig_handlers.get(signum)
        if callable(prev):
            try:
                prev(signum, frame)
            except Exception:
                pass
        raise SystemExit(0)

    for _s in (signal.SIGTERM, signal.SIGINT):
        try:
            _prev_sig_handlers[_s] = signal.getsignal(_s)
            signal.signal(_s, _h)
        except Exception:
            pass

_NOISE_PREFIXES = ("ALSA lib", "Cannot open device", "Unknown PCM", "Invalid field", "Invalid card", "Found no matching", "Expression '")

# ── 사회적 회피 탭이 보는 '지금 경로가 어떻게 나갔나' (2026-10-14) ───────────────
#   navigation_client 가 찍는 줄을 _capture 에서 집어 둔다. 🔴 대시보드가 **다시
#   판정하지 않는다** — 판정한 쪽(navigation_client)의 말을 그대로 옮기기만 한다.
#   오늘(10/14) 회피가 됐는지를 로그를 뒤져서야 알았다. 화면에 있어야 할 값이다.
_nav_route: dict = {"kind": None, "n": 0, "ts": 0.0, "note": None, "note_ts": 0.0}


# 선두 제어문자 집합 — \t \n \r 은 **남긴다**(들여쓴 줄의 선두 공백도 뜻이 있다).
_CTRL_LEAD = "".join(chr(c) for c in range(0x20) if chr(c) not in "\t\n\r") + "\x7f"


def _capture(proc: subprocess.Popen, name: str):
    global _nav_fail_seen
    for line in proc.stdout:
        # 🔴 선두 제어문자를 벗긴다. `Beeper.beep()` 이 BEL 을 **개행 없이** 흘린다
        #   (interface.py:479 `print("\a", end="", flush=True)`). stdout 이 파이프라서
        #   그 바이트가 **다음 줄 앞에 붙는다**. 2026-11-05 실측(system_20261105_131141):
        #   `[MIC]` 2줄 **전부**와 `[ROBOT]` 12줄 중 **5줄**이 `\x07\x07[MIC] 118호` 꼴.
        #   피해가 셋이다:
        #     ① 로그 패널·파일에 `^G^G` 가 그대로 보인다.
        #     ② 바로 아래 `_NOISE_PREFIXES` 판정이 **안 듣는다** — `str.strip()` 은 공백만
        #        떼고 `\x07` 은 공백이 아니다. BEL 붙은 ALSA 에러가 그대로 올라왔다.
        #     ③ 접두사로 거르는 소비자(대시보드 자막)가 발화를 **조용히** 놓친다.
        #   삑소리 자체는 BEL 이 아니라 wav 재생이다(`_make_wav`) — 이 바이트는 터미널
        #   벨용이고 파이프에서는 쓸 데가 없으므로 버려도 잃는 것이 없다.
        line = line.lstrip(_CTRL_LEAD)
        if any(line.strip().startswith(p) for p in _NOISE_PREFIXES):
            continue
        # Nav2 목표 실패를 **여기서** 잡는다 — navigation_client 의 `_nav_failed` 가 찍는 줄이
        # interface stdout 으로 올라온다(그 노드는 interface 프로세스 안에서 돈다).
        # 도착 게이트가 `"0"` 의 성공/실패를 가르는 데 쓴다(위 _nav_fail_seen 주석).
        if "[NAV] 목표 실패" in line:
            _nav_fail_seen = time.monotonic()
        # 경로 종류 — '직행'인지 '경유지 N개'인지. 문자열은 navigation_client 가 주인이다.
        if "[NAV] 직행 경로 전송" in line:
            _nav_route.update(kind="direct", n=0, ts=time.time())
        elif "개 포함 경로 전송" in line:
            try:
                _wn = int(line.split("경유지")[1].split("개")[0].strip())
            except Exception:
                _wn = 1
            _nav_route.update(kind="waypoints", n=_wn, ts=time.time())
        elif "[Modifier]" in line:
            _nav_route.update(note=line.strip()[-140:], note_ts=time.time())
        _log(name, line)

@_jr_traced("write")   # /goto·/cancel·/say — "Nav2 목표를 끊었나"(A1)를 기록으로 증명하려고
def _write(name: str, cmd: str) -> bool:
    """자식 프로세스 stdin에 한 줄 보낸다.

    반환은 "썼다"까지지 "상대가 처리했다"가 아니다. False = 프로세스가 없거나
    죽었거나 쓰다 실패 — 지금까지 이걸 조용히 삼켜서, 인터페이스가 죽어 있어도
    호출부는 보낸 줄 알았다. 기존 호출부는 반환을 안 쓰므로 동작은 그대로다."""
    p = _procs.get(name)
    if not (p and p.poll() is None):
        return False
    # 줄 단위 프로토콜이라 개행이 섞이면 뒷부분이 별개 줄로 들어간다 —
    # 통보문이 두 동강 나면서 뒤쪽이 "사용자 발화"로 오인될 수 있다.
    cmd = cmd.replace("\n", " ").replace("\r", " ")
    try:
        p.stdin.write(cmd + "\n")
        p.stdin.flush()
        return True
    except Exception:
        return False

def start_subprocesses():
    iface = subprocess.Popen(
        [sys.executable, "-u", str(THIS_DIR / "interface.py"),
         "--no-hw", "--env-file", str(ENV_FILE)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    )
    vision = subprocess.Popen(
        [sys.executable, "-u", str(THIS_DIR / "vision_assistant.py"),
         "--out-index", str(VISION_SPEAKER_INDEX)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    )
    # nav2 블랙박스 — 독립 프로세스로 spawn (대시보드 spin이 섬 현상으로 마비돼도
    # 얘는 자체 participant/spin이라 계속 기록 → 주행 멈춤/드롭을 확실히 파일로 남김).
    # 자동 실행이라 사용자는 따로 켤 필요 없음(interface·vision과 동일).
    diagnav = subprocess.Popen(
        [sys.executable, "-u", str(THIS_DIR / "robot_diag_nav.py")],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    )
    _procs["iface"] = iface
    _procs["vision"] = vision
    _procs["diagnav"] = diagnav
    threading.Thread(target=_capture, args=(iface, "IFACE"), daemon=True).start()
    threading.Thread(target=_capture, args=(vision, "VISION"), daemon=True).start()
    threading.Thread(target=_capture, args=(diagnav, "NAV2"), daemon=True).start()
    _log("MAIN", f"interface.py PID={iface.pid}, vision_assistant.py PID={vision.pid}, "
                 f"nav-blackbox PID={diagnav.pid}")

# ── ROS2 cmd_vel 퍼블리셔 ─────────────────────────────────────────────────────
_cmd_node = None
_cmd_pub  = None
_arm_client = None   # 팔 수납 트래젝토리 액션 클라이언트 (init_ros에서 생성)
_nav_mode_client = None  # /switch_to_navigation_mode (init_ros에서 생성)
_lc_loc_client = None    # lifecycle_manager_localization is_active 클라이언트 (init_ros에서 생성)
_lc_nav_client = None    # lifecycle_manager_navigation is_active 클라이언트 (init_ros에서 생성)
_manual_mode = False
_manual_lock = threading.Lock()

_backup_warn_until = 0.0   # 후진 안내 디바운스

# ── 배터리 상태 ────────────────────────────────────────────────────────────────
_battery = {"pct": None, "voltage": None, "current": None, "charging": None}

# ── 준비상태 신호 갱신시각 (2a-1: 뼈대) ────────────────────────────────────────
# monotonic 갱신시각만 저장 — age는 /readiness에서 요청 시점에 계산(값 저장 금지).
# 초기값 0.0 → age가 거대해져 자동으로 unknown/stale 판정됨(낙관 초기값 금지).
_ready = {"amcl": 0.0, "battery": 0.0, "handle": 0.0, "nav2": 0.0, "elev_app": 0.0, "gripper_camera": 0.0}
# 2a-2: 폴링 신호는 "답의 내용"이 age와 독립 → 값을 따로 저장(2a-1의 '값 저장 금지'는 콜백형에만 적용).
#   _ready[key]=monotonic() = "마지막으로 물어본 시각"(폴러 건강),  _ready_val[key] = 판정결과(대상 건강).
_ready_val = {"nav2": None, "elev_app": None, "gripper_camera": None}

# ── 엘베 고립 관측(A5 B2) — 표시 전용 ─────────────────────────────────────────
# 8/31의 signature: 엘베앱 프로세스는 살아서 /ping에 200을 주는데 ROS 쪽은
# 그래프에서 사라져 있었다(앱은 "켜져 있음", 실제로는 아무 명령도 안 통함).
# 함정: 정상 기동 때도 Flask(/ping)가 rclpy.init()보다 먼저 떠서 같은 창이
# 매번 생긴다 — 유예 없이 판정하면 매 기동 100% 오발(늑대소년)이 된다.
# 그래서 (1) 앱 기동 후 유예 (2) 연속 관측 두 조건을 모두 요구한다.
_elev_started_mono = None    # 엘베앱을 spawn한 시각(=/ping 최초 성공이 아니라 기동 시각)
_ELEV_ISO_GRACE    = 20.0    # 기동 유예(초) — _wait_elev_app_up(timeout=20.0)와 같은 값
_ELEV_ISO_HITS     = 3       # 연속 관측 횟수 — 폴러 3초 주기라 약 9초
_elev_iso_hits     = 0       # 연속 카운터(폴러 스레드 전용)
_diag_st = None              # robot_diag.attach()가 돌려주는 상태 캐시(HB가 채움)
# 엘베앱이 어느 모드로 떠 있나(True=사진모드/False=정상/None=모름). UI가 모드를
# 표시하려면 이 값이 필요한데, /status를 화면이 직접 부를 수는 없다(5000은 별
# 오리진). 새 폴링은 만들지 않고 _readiness_poll_loop이 이미 받아오는 st에서
# 주워 담는다 — 추가 HTTP 0건.
_elev_no_ocr = None
# 엘베앱 obs 캐시가 얼마나 오래됐으면 "모름"으로 볼지 — 엘베앱 OBS_STALE_SEC의
# 미러(별도 프로세스라 상수를 직접 못 읽는다). 엘베앱 OBS_PERIOD=1s라 그보다
# 훨씬 커야 GIL 경합에 깜빡이지 않는다. 저쪽 값을 바꾸면 여기도 같이 바꿀 것.
_OBS_AGE_MAX = 5.0

# 측위 정지게이트: amcl은 update_min_d/a라 정지 중엔 /amcl_pose가 안 나온다 —
# 이동명령 여부로 "미갱신=고장"과 "미갱신=정상(정지)"을 구분한다.
_last_move_cmd = 0.0
_STILL_GRACE = 3.0

# ── 장애물 상태 ────────────────────────────────────────────────────────────────
_obstacle_state = {"detected": False, "dist": None, "decision": None}
_obstacle_last_log_t = 0.0

def _obstacle_objects_cb(msg):
    global _obstacle_last_log_t
    try:
        objects = json.loads(msg.data).get("objects", [])
        now = time.monotonic()
        if objects:
            dist = objects[0].get("distance", 0)
            _obstacle_state.update(detected=True, dist=round(dist, 1))
            if now - _obstacle_last_log_t > 4.0:
                _log("OBSTACLE", f"의자 감지: {dist:.1f}m 앞")
                _obstacle_last_log_t = now
        else:
            if _obstacle_state["detected"]:
                _log("OBSTACLE", "의자 사라짐")
            _obstacle_state.update(detected=False, dist=None)
    except Exception:
        pass

def _obstacle_decision_cb(msg):
    try:
        data   = json.loads(msg.data)
        action = data.get("action", "")
        reason = data.get("reason", "")
        if action == "push":
            _obstacle_state["decision"] = "push"
            _log("OBSTACLE", f"밀고 통과 — {reason}")
        elif action == "detour":
            _obstacle_state["decision"] = "detour"
            _log("OBSTACLE", f"우회 — {reason}")
        elif action == "probe_start":
            _obstacle_state["decision"] = "probing"
            _log("OBSTACLE", "probe 시작 (의자 접촉 테스트)")
    except Exception:
        pass

# ── 지도(층) 전환 ─────────────────────────────────────────────────────────────
# 🔴 2026-11-11 — 층별 지도로 갈라졌다. floor5 = 옛 all(5층에서 찍은 지도),
#    floor1~4 = 각 층을 따로 찍은 지도(LIMO로 맵핑). 예전에는 floor1~4.yaml 이 전부
#    all.pgm 을 가리켜 5개 층이 같은 지도·같은 좌표였다.
#    floor1~4 는 그림을 돌리고 옮겨 **floor5 좌표계에 맞췄다** — 엘리베이터(문앞·캐빈·하차)
#    가 다섯 층 지도에서 같은 좌표다(캐빈은 floor5 것을 붙였다, tools/map_align). 그래서
#    scene_targets 단일 세트와 '하차 후 AMCL 재초기화 생략'은 엘리베이터 근처에서는 성립한다.
#    복도·호실은 층마다 모양이 달라 좌표가 다르다 — location.yaml 호실 111곳을 층별 지도에서
#    새로 찍었다(2026-11-11, 지도 위 클릭 + 로봇 모양 벽 여유 검사). ⚠ 로봇 실주행 확인 전.
#
# [동기화 경고] 런치(stretch_robot_process.launch.xml)의 map 인자와 아래
# _FLOOR_MAPS["5"]는 반드시 같은 지도를 가리켜야 한다. 어긋나면 증상이 "지도가 안
# 바뀐다"가 아니라 "UI는 5층이라는데 그 지도에 캐빈이 없다"로 나와 원인을 찾기
# 어렵다. 지금은 양쪽 다 floor5.yaml 을 본다.
_FLOOR_MAPS = {
    "5": str((THIS_DIR / "../maps/floor5.yaml").resolve()),
    "4": str((THIS_DIR / "../maps/floor4.yaml").resolve()),
    "3": str((THIS_DIR / "../maps/floor3.yaml").resolve()),
    "2": str((THIS_DIR / "../maps/floor2.yaml").resolve()),
    "1": str((THIS_DIR / "../maps/floor1.yaml").resolve()),
}
_current_floor = "5"   # 런치 기본 지도 = floor5.yaml(5층)
# 🔴 위 값이 "사람이 고른 층"인지 "부팅 하드코딩"인지 구분하는 플래그.
# 둘을 같은 변수로 두면 5층이 **우연히 맞은 것**과 진짜로 확정된 것을 못 가른다.
# POST /switch_map 이 성공할 때만 True 가 된다(사람이 층을 고르는 유일한 경로).
# 미확정이면: 엘베 여정을 거부하고(▲▼ 를 거꾸로 누르게 된다), 엘베앱에는
# confirmed=False 로 알려 층별 높이표·버튼 제한을 **쓰지 않게** 한다.
_floor_confirmed = False
# 우리가 **성공시킨** 마지막 load_map 의 지도 경로. None = 이 프로세스에서 아직
# 한 번도 안 바꿨다(= 런치가 올린 것이 그대로 떠 있다).
# _current_floor 와 다른 물건이다 — 그쪽은 "사람이 고른 층"이고 이쪽은 "실제로
# 로드된 지도"다. 같은 층 확정에서 load_map 을 건너뛸지 판단할 때 이 구분이 필요하다
# (_current_floor 로 판단하면 미확정 초기값을 근거로 쓰는 순환이 된다).
_loaded_map_path = None
_map_client = None     # /map_server/load_map 서비스 클라이언트
_map_param_client = None   # /map_server/get_parameters 서비스 클라이언트
_init_pub   = None     # /initialpose 퍼블리셔 (AMCL 재정위치용)

def _load_exit_point():
    """location.yaml의 '엘리베이터 하차지점' — 층 전환 직후 AMCL 초기 위치로 사용."""
    try:
        import yaml as _yaml
        locs = _yaml.safe_load(open(THIS_DIR / "../config/location.yaml"))["locations"]
        return locs.get("엘리베이터 하차지점")
    except Exception:
        return None

# ── 현재 위치 (AMCL) ──────────────────────────────────────────────────────────
_robot_pose = {"x": None, "y": None, "z": None, "w": None, "yaw_deg": None}
# AMCL 공분산 — 블랙박스 기록 전용(판정에 안 쓴다). _robot_pose 에 섞지 않는다:
# /robot_pose 가 그 dict 를 그대로 응답으로 내보낸다(API 불변).
_amcl_cov = {"xx": None, "yy": None, "yawyaw": None, "t": 0.0}

def _amcl_pose_cb(msg):
    try:
        import math
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        _robot_pose.update(x=round(p.x, 3), y=round(p.y, 3),
                           z=round(q.z, 4), w=round(q.w, 4),
                           yaw_deg=round(math.degrees(yaw), 1))
        _ready["amcl"] = time.monotonic()
        _c = msg.pose.covariance
        _amcl_cov.update(xx=round(float(_c[0]), 5), yy=round(float(_c[7]), 5),
                         yawyaw=round(float(_c[35]), 6), t=_ready["amcl"])
    except Exception:
        pass   # 콜백 예외가 절대 rclpy.spin 스레드를 죽이지 않게

def _battery_callback(msg):
    # ⚠️ Stretch 드라이버는 percentage를 NaN으로 발행(전압만 유효). 과거엔 round(NaN)이
    # ValueError를 내고, 이 콜백에 try/except가 없어 rclpy.spin 스레드를 통째로 죽였다
    # → 대시보드 ROS 절반(pose·battery·load_map)이 부팅 몇 초 뒤 먹통 (2026-08-10 규명).
    try:
        import math
        p = msg.percentage
        if p is None or math.isnan(p) or math.isinf(p):
            _battery["pct"] = None                          # 알 수 없음 → 전압만 사용
        else:
            _battery["pct"] = round(p * 100) if p <= 1.0 else round(p)
        v = msg.voltage
        _battery["voltage"]  = round(v, 1) if (v is not None and not math.isnan(v)) else None
        # 🔴 전류도 남긴다 (2026-11-05 전원 차단 조사). 전압만으로는 "부하가 얼마일 때
        #   그 전압이었나"를 못 가린다 — 무부하 11.84V/4.05A 와 주행 중 8.5~10A 가
        #   전혀 다른 사건이다. NaN 가드는 percentage 와 같은 이유로 전류에도 적용한다.
        c = msg.current
        _battery["current"]  = round(c, 2) if (c is not None and not math.isnan(c)) else None
        _battery["charging"] = msg.power_supply_status == 1  # CHARGING=1
        _ready["battery"] = time.monotonic()
    except Exception:
        pass

def _cmdvel_callback(msg):
    global _backup_warn_until, _last_move_cmd
    try:
        if (abs(msg.linear.x) > 1e-4 or abs(msg.linear.y) > 1e-4
                or abs(msg.angular.z) > 1e-4):
            _last_move_cmd = time.monotonic()
        if _manual_mode:
            return   # 수동 모드에서는 안내 생략
        if msg.linear.x < -0.01:
            now = time.monotonic()
            if now > _backup_warn_until:
                _backup_warn_until = now + 10.0
                _write("iface", "/backup")
                _log("MAIN", "후진 감지 → TTS 안내")
    except Exception:
        pass

# ── 2a-2: 준비상태 능동폴링 (nav2 lifecycle + 엘베앱 HTTP) ──────────────────────
def _query_lc(client):
    """lifecycle_manager의 is_active를 논블로킹으로 질의. spin_until_future_complete
    금지(공유 스핀 스레드 데드락) — add_done_callback + Event만 사용."""
    # 🔴 `why` 는 **기계가 읽는 사유**다. detail 은 사람이 읽는 문구라 손대기 쉬운데,
    #   거기에 문자열 비교를 걸면 문구를 다듬는 순간 판정이 조용히 죽는다.
    #   특히 "서비스 자체가 없다(no_service)"와 "있는데 안 답한다(no_reply)"는
    #   같은 status(unknown)로 뭉뚱그려지지만 **뜻이 전혀 다르다** — 앞은 프로세스
    #   부재(재기동 신호)고 뒤는 과부하다(이 로봇은 nav+엘베 동시에 상습적으로 느려진다).
    if client is None or not client.service_is_ready():
        return {"status": "unknown", "detail": "기동중",
                "why": "no_service"}   # 서비스 자체 없음 = 부팅 정상창 / 프로세스 부재
    fut = client.call_async(Trigger.Request())
    ev = threading.Event()
    fut.add_done_callback(lambda f: ev.set())   # 콜백 본문은 set()만 — 로깅·락·HTTP 금지(공유 스핀 스레드)
    if not ev.wait(timeout=0.5):
        client.remove_pending_request(fut)      # 필수 — 안 하면 pending 요청이 무한 누적
        return {"status": "unknown", "detail": "응답없음(매니저 멈춤 의심)",
                "why": "no_reply"}
    try:
        res = fut.result()
    except Exception:
        return {"status": "unknown", "detail": "응답오류", "why": "error"}
    if res is not None and res.success:
        # "정상"은 아님 — is_active는 내부 멈춤을 못 잡음
        return {"status": "ok", "detail": "활성", "why": "active"}
    return {"status": "bad", "detail": "비활성", "why": "inactive"}

def _diag_fresh() -> bool:
    """HB 캐시(_diag_st)가 방금 잰 값인지. HB가 멈췄거나 그래프 질의가 계속
    예외면 캐시가 상하는데, 상한 값으로 판정하면 탐지가 조용히 꺼지거나(옛
    blind=True) 엉뚱한 걸 범인으로 만든다. blind·miss가 같은 캐시에서 오므로
    둘 다 이 게이트 뒤에서만 읽는다 — 하나만 게이트하면 나머지가 샌다.
    (miss_ts는 robot_diag가 time.time()으로 찍으니 같은 시계로 잰다.)"""
    if not isinstance(_diag_st, dict):
        return False
    ts = _diag_st.get("miss_ts")
    hb = _diag_st.get("hb_period") or 2.0
    return ts is not None and (time.time() - ts) <= 3 * hb


def _elev_isolated(ping_ok: bool) -> bool:
    """엘베 고립 signature 판정 — "앱은 응답하는데 ROS 그래프엔 없다".

    재료는 둘 다 대시보드가 이미 갖고 있는 것이다: /ping 결과(이 폴러)와
    HB가 채워둔 없는노드 캐시(스핀 스레드). 여기선 캐시를 읽기만 한다 —
    HB 콜백에 HTTP를 넣거나 이 스레드에서 그래프를 다시 질의하지 않는다.

    ⚠ 정상 기동 때도 엘베앱은 Flask(/ping)를 먼저 띄우고 rclpy.init()을 나중에
    한다 → "200인데 elevator_tracker 없음"이 매 기동 반드시 생긴다. 유예 없이
    판정하면 100% 오발이라, 기동 후 20초 + 연속 3회를 모두 넘어야 고립이라 부른다.
    반대로 오래 돌던 앱에서 사라진 것은 진짜 런타임 고립(8/31)이라 그대로 잡힌다."""
    global _elev_iso_hits
    # ★불변식: blind와 miss를 따로 읽는다(개별 read). 연속 _ELEV_ISO_HITS회를
    # 요구하고 폴러 주기(3s)가 HB 주기(2s)보다 길어서 한 틱 섞인 조합이 판정을
    # 바꾸지 못하기 때문이다. _ELEV_ISO_HITS를 1로 줄이거나 폴러를 HB보다 짧게
    # 하면 그 전제가 깨지므로, 그때는 둘을 한 덩어리로(dict 통째 교체) 읽어야 한다.
    if not _diag_fresh():   # 캐시 없음(_diag_st None)도 여기서 걸린다
        _elev_iso_hits = 0
        return False
    if _diag_st.get("blind"):
        # 대시보드 자신조차 그래프에 안 보이면 elevator_tracker가 없는 것도
        # 당연하다 — 이걸 고립으로 부르면 멀쩡한 엘베앱을 범인으로 지목해
        # 운영자가 엉뚱한 재시작을 하게 된다. 이 경우는 판정 자체를 보류한다.
        _elev_iso_hits = 0
        return False
    miss = _diag_st.get("miss")
    started = _elev_started_mono
    if (not ping_ok) or started is None or miss is None:
        _elev_iso_hits = 0          # 재료가 없으면 판정 보류 (무소식을 정상으로 읽지 않음)
        return False
    if time.monotonic() - started < _ELEV_ISO_GRACE:
        _elev_iso_hits = 0          # 기동 창 — 발견 중일 뿐이라 판정하지 않는다
        return False
    if "elevator_tracker" in miss:
        _elev_iso_hits += 1
    else:
        _elev_iso_hits = 0
    return _elev_iso_hits >= _ELEV_ISO_HITS


def _obs_brief(obs) -> str:
    """엘베앱 /status의 고립 관측(A5 B1)을 한 줄로 옮겨 적는다 — 표시 전용.
    판정은 엘베앱이 이미 했고 여기선 문자열로 바꾸기만 한다(대시보드 재판정 금지)."""
    if not isinstance(obs, dict):
        # 신선도 게이트에 걸렸거나 아예 안 온 경우 — "정상"이 아니라 "모름"이다.
        return "관측 없음/오래됨 — 판정 불가"
    mark = {"ok": "정상", "stale": "끊김", "unknown": "미관측"}
    # 🔴 **정상인 것은 적지 않는다.** 셋을 항상 나열하면 문자열이 495px 가 되는데
    #    320px 에서 알약 한 줄은 248px 뿐이라 절반이 … 로 잘리고, 정작 **어느 센서가
    #    문제인지가 사라진다**(2026-10-12 iframe 실측). 문제 있는 것만 적으면
    #    평소엔 "관측 정상" 5자로 끝나고, 사고 때만 길어진다.
    # 몸체캠은 표시만 하고 바를 빨갛게 만들지 않으므로, 초록 바에 "끊김"이
    # 떠 있어도 모순이 아니라는 걸 꼬리표로 알린다.
    bad = [f"{lbl} {mark.get(obs.get(k), '미관측')}"
           for k, lbl in (("driver", "팔"), ("body", "몸체캠(표시)"), ("depth", "depth"))
           if obs.get(k) != "ok"]
    return " · ".join(bad) if bad else "관측 정상"


# ── 측위 스택 재기동 → 층 확정 해제 ────────────────────────────────────────────
# 🔴 2026-11-12 — `_floor_confirmed` 가 거짓으로 살아남는 구멍을 닫는다.
#   사고 경로(실측 재현): 런치만 재시작하면 map_server 가 런치 기본 지도로 돌아가는데
#   대시보드는 살아 있어서 옛 층 확정을 그대로 들고 있다. 그 상태에서 목적층을 고르면
#   `up = int(dest) > int(_current_floor)` 가 **엉뚱한 기준층**으로 계산돼 ▲▼ 를 거꾸로
#   누른다(지도는 5층인데 3층 확정 → 4층 요청 → 4>3 로 ▲, 실제로는 5→4 니까 ▼가 맞다).
#   `_floor_confirm_revalidate` 는 이걸 못 잡는다 — load_map 이 yaml_filename 을 갱신하지
#   않아서 _map_loaded_floor() 가 '모름(None)'을 돌려주고, 모를 때는 풀지 않는 설계다.
#
#   왜 이 신호인가: `/map` 발행자 GID 로 재기동을 잡으려다 **실패했다**(같은 날). GID 는
#   맞는 신호인데 오래 산 참가자에서 토픽 디스커버리가 죽은 발행자를 계속 돌려줬다
#   — 이 로봇의 상습 고장인 유령 참가자다. 반면 **서비스는 멀쩡했다**(재기동된
#   map_server 에 load_map 이 111ms 로 성공). 그래서 이미 서비스로 도는 준비상태
#   폴러를 쓴다. 새 인프라 0, 디스커버리 묵음과 무관.
#
#   설계 근거:
#   · `loc`(lifecycle_manager_localization = map_server+amcl)만 본다. `nav`(플래너)가
#     재시작해도 지도는 안 바뀌므로 그쪽까지 보면 오탐만 늘어난다.
#   · 연속 _LOC_RESTART_STREAK 회를 요구한다. 폴링이 3초이고 `_query_lc` 의 응답 대기는
#     0.5초라, 한 번짜리 히컵은 1회로 끝난다. 런치 재기동은 10~30초라 확실히 넘는다.
#   · 오탐의 대가는 "층 버튼을 한 번 더 누른다"다 — 거짓확정으로 반대 버튼을 누르는
#     것보다 압도적으로 싸다. 안전한 쪽으로 틀린다.
_LOC_RESTART_STREAK = 3      # 연속 비정상 폴링 횟수(×3초). 이 이상 뒤 ok 복귀 = 재기동
_loc_down_streak = 0
# 🔴 끊긴 동안 **확실히 서비스 불가**였던 순간을 봤는가.
#   이게 없으면 "죽었다 살아났다"와 "바빠서 0.5초 안에 못 답했다"가 구별되지 않는다.
#   후자는 이 로봇의 상습 상태다 — nav + 엘베앱 + OCR 이 겹치면 최악 지연이 2배가 되고
#   `_query_lc` 의 응답 대기는 0.5초뿐이다. 그걸 재기동으로 오인하면 **여정 도중에**
#   층 확정이 풀려 엘베 단계가 거부된다(지도는 멀쩡한데도).
#   무엇을 '확실히'로 셀지:
#     no_service — 서비스가 안 보인다. 느린 것으로 설명되지 않는다(프로세스 부재).
#     inactive   — 매니저가 **답을 하면서** 비활성이라고 말했다. 느림이 아니라 상태다.
#                  노드가 내려갔다 올라오면 map_server 가 런치 파라미터로 다시 읽힐 수 있다.
#   제외: no_reply·error — 과부하·일시 장애로 설명된다. 이걸 넣으면 (b)의 의미가 사라진다.
_LOC_HARD_DOWN = ("no_service", "inactive")
_loc_saw_hard_down = False


def _floor_confirm_on_loc_cycle(loc: dict) -> bool:
    """폴러가 매 사이클 부른다. 층 확정을 풀었으면 True.

    상태 전이만 본다 — 지금 ok 인지가 아니라 **직전에 어떻게 끊겼었는지**가 근거다.
    해제 조건은 두 개를 **모두** 요구한다:
      ① 연속 _LOC_RESTART_STREAK 회 이상 비정상이었다  (짧은 히컵 배제)
      ② 그 동안 **확실히 서비스 불가**였던 적이 있다   (과부하 지연 배제, _LOC_HARD_DOWN)
    """
    global _loc_down_streak, _loc_saw_hard_down, _floor_confirmed
    if loc.get("status") != "ok":
        _loc_down_streak += 1
        if loc.get("why") in _LOC_HARD_DOWN:
            _loc_saw_hard_down = True
        return False
    streak, _loc_down_streak = _loc_down_streak, 0
    saw_hard, _loc_saw_hard_down = _loc_saw_hard_down, False
    if streak < _LOC_RESTART_STREAK:
        return False
    if not saw_hard:
        # 끊긴 내내 "있는데 안 답함"이었다 = 과부하다. 지도는 그대로이므로 확정을 둔다.
        # 로그는 남긴다 — 나중에 "왜 안 풀렸나"와 "왜 풀렸나"를 둘 다 설명할 수 있어야 한다.
        _log("MAP", f"측위 응답이 {streak * 3}초 느렸다 복구됐다(서비스는 계속 보이고 "
                    f"활성이었다) — 과부하로 보고 {_current_floor}층 확정을 유지한다")
        return False
    if not _floor_confirmed:
        # 이미 미확정 — 부팅 직후가 늘 이 경우다(런치가 뜨는 동안 계속 비정상이었다).
        # 조용히 지난다. 여기서 로그를 남기면 매 부팅마다 가짜 사고로 보인다.
        return False
    _floor_confirmed = False
    _log("MAP", f"🚨 측위 스택이 {streak * 3}초 끊겼다 복구됐다(그 동안 서비스 부재 "
                f"또는 비활성이었다) — 지도가 런치 기본으로 돌아갔을 수 있어 "
                f"{_current_floor}층 확정을 푼다. 대시보드에서 현재 층을 다시 고르세요")
    _jr("gate", "floor_confirm_revoked", recorded=_current_floor, loaded=None,
        loaded_why=f"측위 스택 재기동(연속 {streak}회 비정상 + 확실한 서비스 불가 관측)",
        why="loc_restart")
    try:
        _elev_post("/floor", {"floor": _current_floor, "confirmed": False}, timeout=2)
    except Exception:
        pass
    return True


def _readiness_poll_loop():
    global _elev_started_mono, _elev_no_ocr
    order = {"bad": 0, "unknown": 1, "ok": 2}
    while True:
        try:
            loc = _query_lc(_lc_loc_client)
            nav = _query_lc(_lc_nav_client)
            worst = min([loc, nav], key=lambda d: order[d["status"]])
            # 둘이 같은 말이면 합친다 — "측위 X / 주행 X" 는 44자(333px)가 되어 320px 에서
            # 뒤쪽이 잘리고, 그러면 **측위만 죽은 건지 둘 다인지 구분이 안 된다**(2026-10-12).
            _ready_val["nav2"] = {
                "status": worst["status"],
                "detail": (f"측위·주행 {loc['detail']}" if loc["detail"] == nav["detail"]
                           else f"측위 {loc['detail']} / 주행 {nav['detail']}")}
            # 🔴 측위 스택이 죽었다 살아났으면 층 확정을 푼다(위 함수 주석에 근거).
            #   worst 가 아니라 loc 를 넘긴다 — 플래너 재시작은 지도를 바꾸지 않는다.
            _floor_confirm_on_loc_cycle(loc)

            try:
                import requests   # 로컬 import — urllib과 달리 프록시 우회(proxies=)가 명시적
                r = requests.get("http://127.0.0.1:5000/ping", timeout=(0.3, 0.5),
                                 proxies={"http": None, "https": None})
                if r.status_code == 200:
                    # 리스 만료(deadman) 표면화 — 엘베가 스스로 권한을 내린 채
                    # 대기 중이면 "정상 응답"이 아니라 재부여가 필요한 상태
                    st = _elev_status(timeout=1.0)
                    _elev_no_ocr = bool(st.get("no_ocr")) if st else None
                    if _elev_started_mono is None:
                        # 대시보드만 재시작했거나 앱을 밖에서 띄운 경우 — Popen을
                        # 우리가 안 해서 기동시각이 없다. 그대로 두면 고립 탐지가
                        # 영영 꺼진 채로 남으므로 지금을 기준으로 삼는다. 유예가
                        # 처음부터 다시 도는 fail-late일 뿐, 틀린 경보는 안 낸다.
                        _elev_started_mono = time.monotonic()
                        _log("MAIN", "엘베앱 기동시각 미상(외부 기동/대시보드 재시작) "
                                     "→ 지금부터 고립 유예 재시작")
                    # 세 신호는 서로 다른 것을 본다: 고립=ROS 그래프 단절,
                    # 리스만료=제어권, obs=엘베앱이 본 자기 의존성(팔/카메라).
                    # 어느 하나라도 나쁘면 bad로 올리고(하나가 다른 하나를 가리지
                    # 않게), 앞머리 문구는 고립 > 리스만료 순으로 하나만 고른 뒤
                    # 관측 상태는 항상 뒤에 병기한다.
                    obs = st.get("obs") if st else None
                    # 엘베앱의 obs는 그쪽 ROS 타이머가 채우는 캐시다 — 스핀이
                    # 굶으면 얼어붙는데 /status는 캐시만 읽으므로 옛 "정상"이
                    # 그대로 넘어온다(무증상 실패의 재현). 잰 지 오래됐으면
                    # 내용을 믿지 않고 통째로 모름으로 둔다.
                    # ★모름은 고장이 아니다 — 여기서 bad로 올리지 말 것.
                    # 부하 스파이크마다 빨간 바가 뜨면 아무도 바를 안 믿는다.
                    obs_age = st.get("obs_age") if st else None
                    if obs_age is None or obs_age > _OBS_AGE_MAX:
                        obs = None
                    iso  = _elev_isolated(True)
                    leas = bool(st and st.get("lease_expired"))
                    # obs에 stale이 있으면 픽토그램 승격 — 문자열로만 적어두면
                    # 팔이 "끊김"인데 바는 초록이라 아무도 안 본다.
                    # 단 승격은 driver·depth만 본다: body(D435i)가 끊겨도 누르기·
                    # 정렬·주행은 그대로 되므로 여정을 막지 않는다. body 상태는
                    # _obs_brief 문자열에 그대로 남으니 운영자는 여전히 본다
                    # (승격에서 빼는 것이지 숨기는 게 아니다).
                    obs_stale = isinstance(obs, dict) and any(
                        obs.get(k) == "stale" for k in ("driver", "depth"))
                    if iso:
                        head = "고립 — 앱은 응답하나 elevator_tracker 없음(ROS 단절)"
                    elif leas:
                        head = "엘베 리스 만료 — 제어권 재부여 필요"
                    else:
                        # 응답 = HTTP가 살아있다는 뜻까지다. 자기고립이면 고립 여부를
                        # "정상"이라 말할 수 없으니 모른다고 적는다.
                        head = ("응답(고립 판정 불가 — 대시보드도 그래프 미검출)"
                                if _diag_fresh() and _diag_st.get("blind")
                                else "응답")
                    _ready_val["elev_app"] = {
                        "status": "bad" if (iso or leas or obs_stale) else "ok",
                        "detail": head + " · " + _obs_brief(obs)}
                    # 그리퍼 카메라 — "대기"로 속아 헛걸음시킨 사고 방지(엘베앱 /status의
                    # camera_missing 재사용, 엘베앱이 이미 기동 10초 유예까지 다 처리함)
                    cam_missing = st.get("camera_missing") if st else None
                    if cam_missing is None:
                        _ready_val["gripper_camera"] = {"status": "unknown", "detail": "판정 불가"}
                    elif cam_missing:
                        _ready_val["gripper_camera"] = {"status": "bad",
                                                        "detail": "미수신 — 엘베앱 재시작 필요"}
                    else:
                        _ready_val["gripper_camera"] = {"status": "ok", "detail": "정상"}
                else:
                    _elev_isolated(False)   # 연속 카운터 리셋 — 비200은 고립 signature가 아니다
                    _ready_val["elev_app"] = {"status": "bad", "detail": f"HTTP {r.status_code}"}
                    _ready_val["gripper_camera"] = {"status": "unknown", "detail": "엘베앱 응답 없음"}
                    _elev_no_ocr = None     # 못 물어봤으면 모드도 모른다(옛 값 금지)
            except Exception:
                _elev_isolated(False)   # 연속 카운터 리셋 — 무응답은 고립 signature가 아니다
                _ready_val["elev_app"] = {"status": "unknown", "detail": "무응답(미기동/접속거부)"}
                _ready_val["gripper_camera"] = {"status": "unknown", "detail": "미기동"}
                _elev_no_ocr = None     # 위와 같은 이유 — 바로 옆 카메라 판정과 같은 규율
        except Exception:
            time.sleep(3.0)
            continue
        finally:
            # 성공/타임아웃/예외 무관 — 폴러가 살아있다는 증거로 매 사이클 갱신
            _ready["nav2"] = time.monotonic()
            _ready["elev_app"] = time.monotonic()
            _ready["gripper_camera"] = time.monotonic()
        time.sleep(3.0)

def init_ros():
    global _cmd_node, _cmd_pub, _map_client, _map_param_client, _init_pub, _arm_client, _lc_loc_client, _lc_nav_client, _diag_st, _nav_mode_client
    if not _ROS_OK:
        return
    rclpy.init()
    _cmd_node = rclpy.create_node("main_web_cmdvel")
    _cmd_pub  = _cmd_node.create_publisher(Twist, "/stretch/cmd_vel", 10)
    _cmd_node.create_subscription(Twist,        "/stretch/cmd_vel",           _cmdvel_callback,       10)
    _cmd_node.create_subscription(BatteryState, "/battery",                   _battery_callback,      10)
    _cmd_node.create_subscription(ROSString,    "/people_tracker/people",     _people_callback,       10)
    _cmd_node.create_subscription(ROSString,    "/obstacle_pusher/objects",   _obstacle_objects_cb,   10)
    _cmd_node.create_subscription(ROSString,    "/obstacle_pusher/decision",  _obstacle_decision_cb,  10)
    # AMCL 위치 — QoS 이중 구독: 퍼블리셔가 transient_local(latched)이든
    # volatile이든 어느 쪽이어도 수신되게. (TL 구독은 VOL 퍼블리셔와 매칭 자체가
    # 안 됨 — 한쪽만 구독하면 Nav2 버전에 따라 영영 미수신이 될 수 있음)
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    _pose_qos_tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
    _cmd_node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                  _amcl_pose_cb, _pose_qos_tl)
    _cmd_node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                  _amcl_pose_cb, 10)
    # 지도(층) 전환: map_server load_map 클라이언트 + AMCL 재정위치 퍼블리셔
    if LoadMap is not None:
        _map_client = _cmd_node.create_client(LoadMap, "/map_server/load_map")
    if GetParameters is not None:
        _map_param_client = _cmd_node.create_client(
            GetParameters, "/map_server/get_parameters")
    _init_pub = _cmd_node.create_publisher(PoseWithCovarianceStamped,
                                           "/initialpose", 10)
    # 팔 수납(armleft 대체) — 트래젝토리 액션 클라이언트 (엘베와 동일 서버)
    _arm_client = ActionClient(_cmd_node, FollowJointTrajectory,
                               "/stretch_controller/follow_joint_trajectory")
    # 2a-2: 준비상태 폴링용 lifecycle is_active 클라이언트 — 여기서 1회만 생성(폴러 안에서 만들지 않음)
    # 🔴 2026-10-14 — stretch_driver 모드 되돌리기. 팔을 쓰면 드라이버가 position 모드로
    #   가는데 **되돌리는 코드가 저장소에 0건이었다.** 그러면 Nav2 가 경로를 아무리 잘
    #   계산해도 드라이버가 전부 거부한다:
    #       16:42:26 모드 변경: 자동
    #       16:42:29~16:46:17 [ERROR][stretch_driver] must be in navigation mode (281회)
    #   화면에는 '주행 중' 으로 보이는데 바퀴가 안 도는, 가장 알아채기 어려운 실패였다.
    _nav_mode_client = _cmd_node.create_client(Trigger, "/switch_to_navigation_mode")
    _lc_loc_client = _cmd_node.create_client(Trigger, "/lifecycle_manager_localization/is_active")
    _lc_nav_client = _cmd_node.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
    # 진단 계측 부착 (cmd_vel 퍼블리셔 수·엘리베이터 노드 존재 추적)
    if _diag is not None and _diaglog is not None:
        # 이름은 런치 XML의 <node name=...> 문자 그대로 (추측 금지).
        # 없는노드 목록은 로그 detail 문자열 재료로만 쓴다 — 픽토그램으로 승격하면
        # 대시보드 자신이 그래프에서 고립됐을 때 전부 "없음"으로 보여 오탐이 된다.
        _diag_st = _diag.attach(
            _cmd_node, _diaglog,
            cmd_vel_topic="/stretch/cmd_vel",
            # 🔴 getter 로 넘긴다 — 이 노드는 이미 /battery 를 구독하고 있어서
            #   (_battery_callback) robot_diag 안에서 또 구독하면 같은 토픽에
            #   콜백이 둘 붙는다. authority/phase 와 같은 기존 관용구를 쓴다.
            # 🔴 **나이를 같이 넘긴다.** 값만 넘기면 토픽이 끊겨도 HB 가 마지막 값을
            #   살아있는 것처럼 찍는다 — 2026-11-05 16:10 런치를 끈 뒤 `batt=12.3V/6.61A`
            #   가 **123줄 연속 똑같이** 찍혔고, 그걸 보고 "배터리 이상"으로 오판했다.
            #   준비바 pill 은 나이를 보므로 맞게 "신호 끊김"이라 했는데 HB 만 거짓말했다.
            #   얼어붙은 값을 현재값으로 보여주는 것은 값이 없는 것보다 나쁘다.
            battery_getter=lambda: {
                **_battery,
                "age_s": (time.monotonic() - _ready["battery"]) if _ready["battery"] > 0 else None,
            },
            own_node_name="main_web_cmdvel",
            expected_nodes=["elevator_tracker", "rplidar", "camera",
                            "gripper_camera", "safety_zone_left_back_tf",
                            "map_server", "amcl",
                            "lifecycle_manager_localization"],
        )
    def _spin_resilient():
        # 콜백 예외로 스핀이 죽어도 되살려 ROS 절반(pose·battery·load_map·initialpose)이
        # 계속 살게 한다. (과거: 보호 없던 콜백 예외 하나에 이 스레드가 영구 사망)
        while rclpy.ok():
            try:
                rclpy.spin(_cmd_node)
            except Exception as e:
                try:
                    _log("MAIN", f"ROS 스핀 예외 → 재개: {e!r}")
                except Exception:
                    pass
                time.sleep(0.3)
    threading.Thread(target=_spin_resilient, daemon=True).start()
    threading.Thread(target=_readiness_poll_loop, daemon=True).start()
    _log("MAIN", "ROS2 cmd_vel 퍼블리셔/구독자 시작")

# ── 팔 수납 (armleft 프로세스 대체 — 대시보드가 직접 one-shot 트리거) ────────────────
# 엘베 이동-씬의 수납 로직을 그대로 복제: 그리퍼 먼저 닫고(과부하 방지: 열린 채 손목
# 돌리면 손가락이 몸통에 닿음) → 손목 안쪽 + 팔 완전 수축. 엘베 앱 없이도 동작하고,
# one-shot이라 armleft처럼 계속 재전송하며 팔을 두고 다투는 일이 없다.
# 수납이 이미 돌고 있나. 🔴 2026-09-30 이전에는 /stow_arm 이 여정 중 _journey_gate 로
# 막혀 있어 연타가 구조적으로 불가능했다. 그 게이트를 여는(= 안전 조치를 되살리는) 변경과
# 짝으로 이 가드가 필요하다 — 사용자는 실제로 **4번 눌렀다**. 가드가 없으면 데몬 스레드가
# 4개 떠서 각자 그리퍼 닫기(블로킹 5s) 뒤 5관절 goal 을 쏘며 서로 선점한다. 목표가 같아
# 결말은 같지만, 같은 관절에 여러 주인이 붙는 모양 자체가 이 저장소가 반복해 다친 지점이다.
_stow_in_flight = False
_stow_lock = threading.Lock()

def _stow_arm():
    """팔 수납 one-shot. 'started' / 'busy'(이미 진행 중) / 'noros' 를 돌려준다.

    반환을 bool 로 두지 않는 이유: 호출부가 "이미 수납 중"과 "ROS 가 없어 못 한다"를
    사용자에게 다르게 말해야 한다. 둘 다 '시작 안 됨'이지만 사람이 할 일이 정반대다.
    """
    if _arm_client is None:
        _log("MAIN", "팔 수납 실패 — 액션클라 미초기화(ROS 없음)")
        return "noros"
    global _stow_in_flight
    with _stow_lock:
        if _stow_in_flight:
            _log("MAIN", "팔 수납 요청 무시 — 이미 수납 중(중복 트리거)")
            return "busy"
        _stow_in_flight = True
    def _send(joint_names, positions, sec, wait_timeout=0.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start.sec = int(sec)
        goal.trajectory.points = [pt]
        if wait_timeout > 0:                       # 완료까지 블로킹 (엘베 _move_joint_wait 복제)
            done = threading.Event()
            def _on_res(_): done.set()
            def _on_resp(fut):
                h = fut.result()
                if h and h.accepted:
                    h.get_result_async().add_done_callback(_on_res)
                else:
                    done.set()
            _arm_client.send_goal_async(goal).add_done_callback(_on_resp)
            done.wait(timeout=wait_timeout)
        else:                                      # 비블로킹 (엘베 _send_goal 복제)
            _arm_client.send_goal_async(goal)
    def _run():
        try:
            if not _arm_client.wait_for_server(timeout_sec=2.0):
                _log("MAIN", "팔 수납 실패 — 트래젝토리 서버 없음 (런치 떴나?)")
                return
            _send(["gripper_aperture"], [0.00], sec=2, wait_timeout=5.0)   # 1) 그리퍼 닫기(대기)
            # 2) 손목 안쪽 + 팔 수축 + lift 올림(0.90 = armleft와 동일한 올린 높이)
            _send(["joint_wrist_pitch", "joint_wrist_yaw", "joint_wrist_roll",
                   "wrist_extension", "joint_lift"],
                  [-0.02, 3.4, 0.0, 0.0, 0.90], sec=2)
            _log("MAIN", "팔 수납 완료 (닫기→손목 안쪽→팔 수축→lift 0.90)")
        except Exception as e:
            _log("MAIN", f"팔 수납 예외: {e!r}")
        finally:
            # 🔴 반드시 finally — 예외로 빠져도 플래그가 남으면 그 뒤로 수납이 **영영**
            #    안 된다(안전 조치가 영구히 잠긴다). 막는 쪽보다 푸는 쪽을 확실히 한다.
            global _stow_in_flight
            with _stow_lock:
                _stow_in_flight = False
    try:
        threading.Thread(target=_run, daemon=True).start()
    except Exception as e:
        # 🔴 start() 가 던지면 _run 이 안 돌고, 해제 finally 는 _run **안**에 있다 →
        #    플래그가 영구 True 로 남아 이후 모든 수납이 "이미 수납 중"으로 거부된다.
        #    확률은 낮지만 실패 모드가 조용하고 문구가 거짓이다. 여기서 직접 푼다.
        with _stow_lock:
            _stow_in_flight = False
        _log("MAIN", f"팔 수납 스레드 기동 실패: {e!r}")
        return "noros"
    return "started"

def publish_cmd(lx: float, az: float):
    if not _cmd_pub:
        return
    msg = Twist()
    msg.linear.x  = float(lx)
    msg.angular.z = float(az)
    _cmd_pub.publish(msg)

# ── 수동 조작 루프 (버튼 누르는 동안 연속 퍼블리시) ──────────────────────────
_manual_cmd = {"lx": 0.0, "az": 0.0}
_manual_active = False
_last_cmd_t = 0.0   # 마지막 /cmd 수신 시각(monotonic) — 서버측 데드맨(#27, 브라우저/와이파이 끊김 대비)

def _manual_loop():
    global _manual_active
    while True:
        with _manual_lock:
            active = _manual_active
            lx = _manual_cmd["lx"]
            az = _manual_cmd["az"]
            # 데드맨: 활성 상태인데 0.5초 넘게 새 /cmd가 안 오면(탭 닫힘·와이파이
            # 끊김 등) 마지막 명령이 영원히 재발행되는 걸 막고 서버가 스스로 정지
            stale = active and (time.monotonic() - _last_cmd_t > 0.5)
            if stale:
                _manual_active = False
                _manual_cmd["lx"] = 0.0
                _manual_cmd["az"] = 0.0
        if stale:
            publish_cmd(0.0, 0.0)
            _log("MAIN", "⚠ 수동 명령 0.5초 무수신 → 서버측 데드맨 정지")
        elif active:
            # 수동 활성 상태일 때만 퍼블리시 — 자동 모드에서는 Nav2가 직접 제어
            publish_cmd(lx, az)
        time.sleep(0.1)

# ── Flask ─────────────────────────────────────────────────────────────────────
app = Flask(__name__)
# 브라우저가 옛 자산을 붙들어 "고쳤는데 화면이 안 바뀜"이 되는 것 방지.
# localhost 관제라 캐시 이득이 없다.
app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0

@app.route("/")
def index():
    return send_from_directory(WEB_DIR, "index.html")

@app.route("/logs")
def logs_sse():
    def sse(entry):
        return f"data: {json.dumps(entry, ensure_ascii=False)}\n\n"

    def gen():
        # id(단조증가) 커서로 스캔 — "보낸 개수"(len)는 deque(maxlen=800) 포화 시
        # 항상 800으로 고정돼 entries[sent:]가 영원히 빈 리스트가 되는 버그가 있었음.
        last_id = 0
        last_beat = time.monotonic()
        while True:
            with _log_lock:
                new = []
                for e in reversed(_LOG_BUF):
                    if e["id"] <= last_id:
                        break
                    new.append(e)
                new.reverse()
                oldest_id = _LOG_BUF[0]["id"] if _LOG_BUF else 0
            # 커서보다 오래된 로그가 이미 버퍼에서 밀려났으면(포화) 유실 고지
            if new and last_id and oldest_id > last_id + 1:
                yield sse({"t": time.strftime("%H:%M:%S"), "src": "SYS",
                          "msg": f"⚠ 로그 {oldest_id - last_id - 1}줄 유실(버퍼 초과)"})
            for e in new:
                yield sse(e)
                last_id = e["id"]
                last_beat = time.monotonic()
            if not new and time.monotonic() - last_beat > 15:
                yield ": ping\n\n"   # SSE 주석 하트비트 — 유령 스레드 회수
                last_beat = time.monotonic()
            time.sleep(0.1)
    return Response(gen(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

@app.route("/cmd", methods=["POST"])
def cmd():
    global _manual_active, _last_cmd_t
    data = request.json or {}
    lx = float(data.get("lx", 0.0))
    az = float(data.get("az", 0.0))
    with _manual_lock:
        _manual_cmd["lx"] = lx
        _manual_cmd["az"] = az
        _manual_active = data.get("active", True)
        _last_cmd_t = time.monotonic()
    return jsonify(ok=True)

@app.route("/stop", methods=["POST"])
def stop():
    """■ 정지 — 헤더 '■ 정지'와 수동 섹션 '■ 비상 정지'가 같은 라우트다(STOP S2, advisor §8).

    순서가 곧 설계다:
      1) 자동 여정이 돌고 있으면 **가장 먼저** 멈춤(paused) — 여정 스레드가 다음 이동 명령을 내지
         않게(S1 게이트). 멈춤은 종료가 아니다: 앱·리스·하트비트는 그대로 둔다.
      2) interface /cancel — Nav2 목표 취소(_go_locked → nav.stop, 음성 없음). 여정 밖에서도 보낸다.
         /pull 은 쓰지 않는다(음성 흐름·마이크를 연다).
      3) 엘베앱이 떠 있으면 /step_stop·/reset(각 ≤1s) — 안무·스텝 중단, 타겟 해제.
      4) 수동 명령 0 + cmd_vel 0 을 0.1s 간격 10회.
    3)·4) 는 **데몬 스레드**에서 따로 돈다 — 엘베앱이 무응답이어도 핸들러와 0 명령이 기다리지 않는다.
    응답은 즉시(확인 창 없음). 풀기는 /auto_resume, 여정을 끝내기는 /auto_cancel(바꾸지 않았다)."""
    global _manual_active
    with _auto_lock:
        journey = bool(_AUTO.get("active"))
        if journey:
            _AUTO["paused"] = True
        step = _AUTO.get("step", "")
    iface_ok = _write("iface", "/cancel")
    with _manual_lock:
        _manual_cmd["lx"] = 0.0
        _manual_cmd["az"] = 0.0
        _manual_active = False
    publish_cmd(0.0, 0.0)

    def _stop_elev():
        try:
            if _elev_app_running():
                _elev_post("/step_stop", {}, timeout=1)
                _elev_post("/reset", {}, timeout=1)
        except Exception:
            pass

    def _stop_zero():
        for _ in range(10):
            try:
                publish_cmd(0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.1)
    threading.Thread(target=_stop_elev, name="stop-elev", daemon=True).start()
    threading.Thread(target=_stop_zero, name="stop-zero", daemon=True).start()
    _log("AUTO" if journey else "MAIN",
         "■ 정지 — " + (f"여정 멈춤 [{step}]" if journey else "여정 없음")
         + " · Nav2 취소 " + ("전송" if iface_ok else "🚨 전송 실패(interface 없음)")
         + f" ({request.remote_addr})")
    _jr("human", "stop", step=step, journey=journey, iface_cancel=iface_ok,
        remote_addr=request.remote_addr)
    return jsonify(ok=True, paused=journey)

# ── 엘리베이터 제어권 (주도권은 대시보드가 소유, 5000에 부여/회수) ─────────────
_elev_authority = False   # 우리가 아는 엘리베이터 앱의 제어권 보유 상태
_elev_lease_held = False  # 리스(=이동권+guard_off) 보유 여부 — 한 여정에 1회 부여, 층 이동 전 반납
_lease_stop = threading.Event()   # set()이면 하트비트 중단 — 리스 보유 중에만 clear() 상태로 돎
_lease_renewer_thread = None      # 하트비트 스레드 핸들 (반납 시 join용)

def _lease_renewer():
    """리스 하트비트(2초 주기) — 엘베앱은 6초(LEASE_TTL) 내 재갱신 없으면 자체 회수(deadman).
    반드시 별도 스레드에서 돈다(_auto_run은 확인 대기로 최대 15분 블록될 수 있음)."""
    while not _lease_stop.wait(2.0):
        _set_elev_authority(True, "리스 갱신", quiet=True)

def _stop_armleft_proc():
    """armleft(팔 고정)를 확실히 종료 — 대시보드가 추적 못 하는 것(재시작 desync)도
    이름으로 kill. graceful하게 SIGTERM(pkill 기본) 사용 → armleft가 깨끗이 정리."""
    p = _procs.get("armleft")
    if p and p.poll() is None:
        try:
            p.terminate()
        except Exception:
            pass
    try:
        subprocess.run(["pkill", "-f", "tools/armleft.py"], capture_output=True)
    except Exception:
        pass
    _procs.pop("armleft", None)

def _set_elev_authority(granted: bool, reason: str = "", quiet: bool = False):
    """엘리베이터 앱에 이동 제어권 부여/회수. 회수 시 엘리베이터는 즉시 전면
    정지(바퀴 정지·타겟 해제·안무 중단)하고 이후 모든 이동을 거부한다.
    구버전 엘리베이터 앱(엔드포인트 없음)이면 /reset 폴백. 꺼져 있으면 무시.
    quiet=True면 로그를 안 남김 — 리스 하트비트(2초 주기)가 다른 로그를 덮지 않게."""
    global _elev_authority
    # 대시보드 의도를 항상 반영 — 엘리베이터 앱(5000)이 안 떠서 POST가 실패해도
    # 토글이 되돌아오지 않게. (JS 폴링이 이 값으로 토글을 동기화하므로)
    _elev_authority = granted
    if granted:
        # 엘리베이터가 팔(트래젝토리 액션)을 써야 함 → armleft를 반드시 종료(팔 넘겨줌).
        # quiet(하트비트)면 생략 — 상태변화 없는 재확인일 뿐이라 이미 첫 grant(non-quiet)
        # 에서 멈췄음. 매번 pkill을 새로 스폰하면 DDS churn(#22와 같은 패턴).
        if not quiet:
            _stop_armleft_proc()
            _log("MAIN", "엘리베이터 제어권 부여 → armleft 자동 종료")
    try:
        import urllib.request
        req = urllib.request.Request(
            "http://localhost:5000/authority",
            data=json.dumps({"granted": granted, "reason": reason}).encode(),
            headers={"Content-Type": "application/json"}, method="POST")
        urllib.request.urlopen(req, timeout=1)
        if not quiet:
            _log("MAIN", f"엘리베이터 제어권 {'부여' if granted else '회수'}"
                         + (f" ({reason})" if reason else ""))
    except Exception:
        if not granted:
            try:   # 폴백: 구버전 앱이면 최소한 타겟 해제
                import urllib.request
                urllib.request.urlopen(urllib.request.Request(
                    "http://localhost:5000/reset", method="POST"), timeout=1)
                if not quiet:
                    _log("MAIN", "엘리베이터 /authority 없음 → /reset 폴백")
            except Exception:
                pass

@app.route("/elev_authority", methods=["GET", "POST"])
def elev_authority_route():
    if request.method == "POST":
        # 조회(GET)는 열어 둔다 — UI 가 상태를 계속 읽는다. 바꾸는 것만 막는다.
        _g = _journey_gate("엘베 제어권 토글")
        if _g:
            return _g
        granted = bool((request.json or {}).get("granted", False))
        # _set_elev_authority 직접호출 금지 — 하트비트 renewer가 안 켜져서 수동 grant가
        # deadman(TTL 6s)에 회수당함. _grant_elev_lease 경유해야 renewer 시작/중단됨.
        threading.Thread(target=_grant_elev_lease,
                         args=(granted, "수동 제어권 토글"), daemon=True).start()
        return jsonify(ok=True, granted=granted)
    return jsonify(granted=_elev_authority)

@app.route("/mode", methods=["POST"])
def set_mode():
    global _manual_mode, _manual_active
    data = request.json or {}
    _manual_mode = data.get("manual", False)
    # 🔴 2026-10-12 — **수동 전환은 여정 중에도 막지 않는다.**
    #   종전에는 `_journey_gate` 가 "자동 여정 진행 중 — 취소 후 다시" 로 409 를 돌려줬다.
    #   그런데 수동 전환은 "여정을 흔드는 조작"이 아니라 **사람이 주도권을 되찾는 조작**이고,
    #   막아 놓으면 **남는 탈출구가 물리 런스톱뿐**이 된다.
    #   2026-10-12 12:58:05 실측: 엘리베이터에 사람이 가득 차서 사용자가 수동으로 바꾸려 했는데
    #   거부당했고(`⛔ 여정 중 조작 거부 — 수동/자동 모드 전환 [⑤ 층선택]`), 결국 물리
    #   버튼으로 로봇을 껐다 켰다. 그 뒤 속도 변경도 9회 연속 거부됐다.
    #   (`/stow_arm` 이 같은 이유로 이미 예외다 — 그쪽 주석 참조.)
    #
    #   🔴 다만 **그냥 열면 바퀴 주인이 둘이 된다.** 여정 스레드가 계속 돌면서 /goto·안무를
    #   다시 쏘기 때문이다. 그래서 **여정을 먼저 끝내고** 수동으로 넘긴다 — 순서가 안전의 전부다:
    #     ① 여정 취소 플래그(= /auto_cancel 과 같은 경로) → 여정 스레드가 스스로 정리하고 끝난다
    #     ② interface /cancel → Nav2 목표 취소
    #     ③ 엘베 리스 회수 → 엘베앱이 바퀴를 못 쓴다
    #   ①을 ②③보다 먼저 해야 여정이 "취소됐다"를 보고 재발행을 멈춘다.
    #   자동으로 **되돌리는** 것(manual=False)은 여정과 무관하므로 그대로 둔다.
    if _manual_mode and _AUTO.get("active"):
        with _auto_lock:
            _AUTO["cancel"] = True
            _AUTO["waiting"] = False
            _step = _AUTO.get("step", "")
        _log("AUTO", f"⛔ 수동 전환 — 여정을 끝낸다 [{_step}] ({request.remote_addr})")
        _jr("human", "cancel", step=_step, remote_addr=request.remote_addr,
            why="수동 전환(사람이 주도권 회수)")
    if _manual_mode:
        # 수동 전환 시: 진행 중인 목적지 취소 + LOCKED 상태로
        _write("iface", "/cancel")
        # 주도권 단일화: 수동 = 사람이 바퀴 주인 → 엘리베이터 제어권 자동 회수
        # (두 앱이 /stretch/cmd_vel을 동시에 지휘하면 수동 조작이 먹히지 않음)
        # _set_elev_authority 직접호출 금지 — renewer(2초 하트비트)가 안 꺼져서
        # 회수 직후 authority=True를 도로 쏨(수동 중 이동권·guard_off 부활).
        threading.Thread(target=_grant_elev_lease,
                         args=(False, "수동 전환"), daemon=True).start()
    else:
        # 자동 전환 시: 수동 이동 정지 명령 한 번만 발행 후 Nav2에 제어권 넘김
        with _manual_lock:
            _manual_active = False
            _manual_cmd["lx"] = 0.0
            _manual_cmd["az"] = 0.0
        publish_cmd(0.0, 0.0)
        # 🔴 드라이버를 navigation 모드로 되돌린다. 이게 없어서 수동을 한 번 거친 뒤
        #   모든 주행이 '경로는 받는데 바퀴는 안 도는' 상태가 됐다(2026-10-14 16:42).
        threading.Thread(target=_ensure_navigation_mode, args=("자동 전환",),
                         daemon=True).start()
    _log("MAIN", f"모드 변경: {'수동' if _manual_mode else '자동'}")
    return jsonify(ok=True, manual=_manual_mode)

@app.route("/button", methods=["POST"])
def web_button():
    _write("iface", "/button")
    _log("WEB", "버튼1 (웹)")
    return jsonify(ok=True)

@app.route("/vision", methods=["POST"])
def web_vision():
    _write("vision", "/vision")
    _log("WEB", "버튼2 시각 분석 (웹)")
    return jsonify(ok=True)

def _map_server_yaml():
    """map_server 가 **런치 때 읽은** 지도 경로(문자열) 또는 None.

    _nav_param_get 과 따로 둔 이유: 그쪽은 값을 float 로 캐스팅한다(padding 전용).
    ※ 이 파라미터는 load_map 서비스로 지도를 바꿔도 갱신되지 **않는다** — 2026-11-11
      실측 확증(floor1 을 올린 뒤에도 floor5 를 가리켰다). 종전 주석의 "않을 수 있다"는
      이제 "않는다"다. 그래서 이 값만으로 "지금 로드된 지도"를 단정하지 않는다
      — _map_loaded_floor 가 GID 로 중재한다.

    🔴 2026-11-11 — `ros2 param get` 서브프로세스를 rclpy 서비스 호출로 바꿨다.
      서브프로세스는 1,266ms(느릴 때 3s+)였고 그게 지도 전환 소요의 90% 였다. 지도
      로딩 자체는 59~350ms 다(층 크기 비례). 같은 값을 같은 노드에서 0.2~1.1ms 에 읽는다.
      ros2 CLI 반복 호출이 DDS 참가자 churn 을 만드는 문제(U1 이 /robot_speed 에 적어 둔
      "주기 폴링 안 한다" 규칙)도 같이 사라진다.
      🔴 spin_until_future_complete 금지 — 스핀은 공유 백그라운드 스레드다.
         _query_lc 와 같은 add_done_callback + Event 패턴을 쓴다.
    """
    _jt0 = time.monotonic()
    c = _map_param_client
    if c is None or not c.service_is_ready():
        # map_server 가 없거나 아직 안 떴다 = 부팅 정상창. '모름'으로 돌려보낸다.
        _jr("gate", "map_server_yaml", ready=False,
            latency_ms=round((time.monotonic() - _jt0) * 1000))
        return None
    try:
        req = GetParameters.Request()
        req.names = ["yaml_filename"]
        fut = c.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda f: ev.set())   # 본문은 set() 만 (공유 스핀 스레드)
        if not ev.wait(timeout=2.0):
            c.remove_pending_request(fut)           # 필수 — pending 무한 누적 방지
            _jr("gate", "map_server_yaml", timeout=True,
                latency_ms=round((time.monotonic() - _jt0) * 1000))
            return None
        res = fut.result()
        vals = list(getattr(res, "values", None) or [])
        v = (vals[0].string_value or "").strip() if vals else ""
        _jr("gate", "map_server_yaml", value=v[:200],
            latency_ms=round((time.monotonic() - _jt0) * 1000))
        return v or None
    except Exception as _je:
        _jr("gate", "map_server_yaml", exc=repr(_je),
            latency_ms=round((time.monotonic() - _jt0) * 1000))
        return None



def _floor_of_map(path):
    """지도 경로 → 층 문자열 또는 None. 경로 표기 차이를 realpath 로 눌러서 비교한다."""
    if not path:
        return None
    try:
        tgt = os.path.realpath(path)
    except Exception:
        return None
    for fl, p in _FLOOR_MAPS.items():
        try:
            if os.path.realpath(p) == tgt:
                return fl
        except Exception:
            continue
    return None


@_jr_traced("map_loaded_floor", post=_jr_map_post, ev="gate")
def _map_loaded_floor():
    """지금 map_server 에 올라가 있는 지도의 층 → (층|None, 근거 문자열).

    근거가 둘 있고 **둘 다 혼자서는 못 믿는다**:
      R = 우리가 성공시킨 마지막 load_map 경로 (_loaded_map_path)
      P = map_server 의 yaml_filename 파라미터 (런치가 읽은 값)
    우리가 한 번도 안 바꿨으면 R 이 없고 P 가 진실이다.
    우리가 바꿨는데 P 가 그대로면, P 가 낡은 것인지(load_map 이 파라미터를 안 고친다)
    아니면 R 이 낡은 것인지(nav2 가 재시작돼 런치값으로 돌아갔다) **구분할 수 없다**.
    그래서 **둘이 어긋나면 모른다고 답한다** → 호출부가 안전하게 load_map 을 한다.

    🔴 2026-11-11 실측 — "load_map 이 파라미터를 안 고친다"가 **확증됐다**(floor1 을
      올린 뒤에도 P 는 floor5 를 가리켰다). 그래서 층을 한 번 바꾸면 이 함수는 그 뒤
      **항상** `불일치 → None` 을 돌려준다. 그 대가는 이미 이 설계가 감수하기로 한
      "중복 load_map"이고, 지금은 그 비용이 0.1~0.4s 다(옛 1.3~3.3s).
      ⚠ 그 '모름' 안에는 성질이 다른 두 상황이 섞여 있고, 이 함수는 못 가른다:
        ① 우리가 바꿔서 P 가 낡았다(정상·거의 전부)  ② nav2 재시작으로 R 이 낡았다
      ②를 못 집어내므로 `_floor_confirm_revalidate` 가 확정을 풀지 못한다 — 런치만
      재시작하면 **지도는 5층인데 대시보드는 옛 층 확정**이 남는다(실측 재현). 운영으로
      닫는다: 런치를 다시 띄웠으면 대시보드에서 층 버튼을 한 번 누른다(그게 설계다).

    🔴 `/map` 발행자 GID 로 ①②를 가르려 **시도했고 실패했다**(2026-11-11). GID 는
      프로세스마다 다르고 load_map 으로는 안 바뀌어서 이론상 맞는 신호다(새 노드로
      재시작 전후를 재니 `…c631aaeb` → `…f87d3c13` 로 바뀌었다). 그런데 **오래 산
      참가자에서는 `get_publishers_info_by_topic` 이 죽은 발행자를 계속 돌려준다**
      — 이 로봇의 상습 고장인 유령 참가자다(서비스 호출은 정상이었다: 재시작된
      map_server 에 load_map 이 111ms 로 성공했다). 그래서 가드가 늘 "같다"로 통과해
      아무것도 막지 못했다. 작동하지 않는 가드는 **없는 가드보다 나쁘다**(주석이
      믿게 만든다) — 그래서 되돌렸다. 다시 시도할 거면 "죽은 발행자가 안 사라진다"를
      먼저 해결해야 한다. `/map` 을 구독해 origin 으로 판정하는 안은 데이터 도착이
      양성 증거라 유령에 강하지만, 전송 5MB + 손으로 쓴 CDR 파싱이 비용이다.
    """
    p_floor = _floor_of_map(_map_server_yaml())
    r_floor = _floor_of_map(_loaded_map_path)
    if r_floor is None:
        return (p_floor, "map_server 파라미터") if p_floor else (None, "확인 불가")
    if p_floor is None:
        # 🔴 R 단독을 믿지 않는다. **P 가 없어지는 것은 예외가 아니라 상시다** — 종전에는
        #    `ros2 param get` 이 ros2 데몬에 매달려 있어서 더 잦았다(2026-09-10 하루에
        #    데몬 staleness 2회). 지금은 rclpy 서비스라 데몬과 무관하지만, map_server 가
        #    안 떠 있거나 응답이 없으면 여전히 None 이다.
        #    사고 경로: 3층으로 바꿈(R=3) → nav2 재시작(실제 지도=런치 기본 5층)
        #              → P 를 못 읽음 → R 을 믿어 load_map 생략 + 확정
        #              → AMCL 이 **5층 지도에서 3층이라고 믿는다**.
        #    대가는 중복 load_map 한 번이고, 그건 이 함수가 이미 감수하기로 한 비용이다.
        return None, f"기록({r_floor}층)은 있으나 파라미터를 못 읽어 확인 불가"
    if p_floor == r_floor:
        return r_floor, "우리 기록·파라미터 일치"
    return None, f"기록({r_floor}층)과 파라미터({p_floor}층) 불일치"


# ── 층 표시 전용 캐시(U7) ────────────────────────────────────────────────────────
# 🔴 표시 전용이다. **층을 판정하는 경로는 이걸 쓰지 않는다** — POST /switch_map 의
#    "이미 그 층이면 load_map 생략 + 확정" 분기는 아래 캐시를 지나치고 _map_loaded_floor()
#    를 직접 부른다. 이 프로젝트에서 층은 가장 비싼 오판이고, 30초 묵은 값으로 '확정'을
#    내리는 것은 층을 모르는 것보다 나쁘다(_map_loaded_floor 독스트링과 같은 이유).
# 왜 캐시가 필요한가: 웹의 층 버튼 폴러가 3초마다 GET /switch_map 을 부르고, 그 GET 이
#    _map_server_yaml() 안에서 `ros2 param get` **서브프로세스**를 띄운다. 2026-09-23 첫
#    실기에서 여정 260초 중 147.6초(57%)가 이 호출이었다(지연 평균 1.9s·최대 3.4s).
#    U1(92b8ff7)이 /robot_speed 에 대해 적어 둔 규칙("주기 폴링 안 한다 — ros2 CLI 반복 =
#    DDS 참가자 churn #22")을 층 폴러만 어기고 있었다. 탭이 여러 개면 그만큼 배가 된다.
# 잠금을 호출 **동안에도** 쥔다: 탭이 둘이면 둘 다 miss 하는 순간 서브프로세스가 두 개
#    뜬다. 늦게 온 쪽은 앞사람 결과를 그대로 받는다(최대 대기 = param get 타임아웃 5s).
_MAP_FLOOR_TTL = 30.0
_map_floor_cache = {"ts": 0.0, "val": None}        # val = (층|None, 근거)
_map_floor_lock = threading.Lock()


_map_floor_rec = {"last": None}     # 표시 폴링에서 마지막으로 **기록한** (층, 사유, 캐시여부)


def _jr_map_floor(val, cached, age_s, caller):
    """블랙박스: 이 층 값이 **방금 읽은 것인지 몇 초 묵은 것인지**를 남긴다.

    캐시가 생기고 나서는 "그때 화면이 본 층"과 "그때 실제로 읽은 층"이 다를 수 있다.
    이걸 안 남기면 사후에 그 차이를 복원할 수 없다(2026-09-23 advisor 제안, 오케 채택).
    여정이 없으면 레코더가 버린다(journey_log.ev) — 평소에는 아무것도 안 쓴다.

    🔵 표시 폴링(caller="get")은 **값이 바뀔 때만** 적는다. 3초 폴링이라 그대로 두면 여정당
    ~87줄인데 그중 86줄이 "3초 전과 같은 층·같은 사유"라 아무것도 말하지 않는다 — 판독할 때
    눈이 미끄러지는 게 실제 비용이다. 판정 경로(caller="switch_map_post")는 **무조건** 적는다.
    그게 이 기록의 목적이다: "그 확정이 묵은 값으로 내려간 것 아니냐"를 기록으로 배제한다."""
    v = val or (None, None)
    if caller == "get":
        key = (v[0], v[1], bool(cached))
        if _map_floor_rec["last"] == key:
            return
        _map_floor_rec["last"] = key
    # 🔴 이름이 map_loaded_floor 가 아니다 — 그 이름은 이미 _jr_traced 가 쓰고 있고
    #    (args·ret·latency_ms·R_path), 같은 이름에 다른 모양의 줄을 섞으면 판독기가 둘을
    #    가르지 못한다. 캐시 출처는 별도 이름으로 남긴다.
    _jr("gate", "map_floor_cache", cached=bool(cached), age_s=age_s,
        floor=v[0], why=v[1], caller=caller)


def _floor_confirm_revalidate(why: str = "") -> bool:
    """층 확정이 **아직 유효한가**. 유효하지 않으면 확정을 푼다.

    🔴 2026-11-02 — 종전에는 `_floor_confirmed` 가 True 로 올라간 뒤 **False 로
    내려오는 경로가 한 곳도 없었다**(설정 3곳 / 해제 0곳). 확정은 '사람이 골랐다'는
    사실인데, 그 뒤에 **실제 지도가 바뀌면 거짓이 된다**:
      · 런치를 재시작하면 map_server 가 기본 floor5.yaml(5층)로 되돌아간다
      · 밖에서 load_map 을 부르면 대시보드는 모른다
    그런데도 확정이 남아 있으면 ▲▼ 를 거꾸로 누르고, **층을 잘못 알아도 무경고
    '성공'으로 끝난다** — (당시) 이 지도는 층이 라벨뿐이고 좌표가 같아서 104호와 504호가
    같은 점이었다. 실제로 2026-10-12 로그에 `기록(1층)과 파라미터(5층) 불일치` 가 찍혔다.
    (2026-11-11부터 층별 지도라 틀린 층 지도면 AMCL 이 어긋나지만, 엘리베이터 근처는
    다섯 층이 같은 좌표라 거기서는 여전히 반박 신호가 없다 — 이 해제 규칙은 그대로 필요하다.)

    🔴 **확실한 불일치일 때만 푼다.** 판정 불가(None)는 풀지 않는다 — 모른다고 풀면
    map_server 를 못 읽는 동안 엘베 여정이 통째로 막힌다. 이 파일의 기존 원칙과 같다:
    "모르면 건너뛰지 않는다 — 틀린 층을 '확정'으로 만드는 것이 층을 모르는 것보다 나쁘다."
    """
    global _floor_confirmed
    if not _floor_confirmed:
        return False
    (lf, lwhy), _age = _map_loaded_floor_cached()
    if lf is None or lf == _current_floor:
        return True                      # 모름 또는 일치 — 확정 유지
    _floor_confirmed = False
    _log("MAP", f"🚨 층 확정 해제 — 기록 {_current_floor}층인데 실제 지도는 {lf}층"
                f" ({lwhy})" + (f" · {why}" if why else "")
                + ". 대시보드에서 층을 다시 고르세요")
    _jr("gate", "floor_confirm_revoked", recorded=_current_floor, loaded=lf,
        loaded_why=lwhy, why=why)
    try:
        _elev_post("/floor", {"floor": _current_floor, "confirmed": False}, timeout=2)
    except Exception:
        pass
    return False


def _map_loaded_floor_cached():
    """표시 전용 — (결과, 캐시나이초). 판정에는 쓰지 마라(위 주석)."""
    with _map_floor_lock:
        c = _map_floor_cache
        age = time.monotonic() - c["ts"]
        if c["val"] is not None and age < _MAP_FLOOR_TTL:
            _jr_map_floor(c["val"], True, round(age, 1), "get")
            return c["val"], round(age, 1)
        val = _map_loaded_floor()
        c["val"], c["ts"] = val, time.monotonic()
        _jr_map_floor(val, False, 0.0, "get")
        return val, 0.0


def _map_floor_cache_put(val):
    """방금 직접 읽은 값을 표시 캐시에 넣는다(POST 경로가 이미 신선한 값을 갖고 있을 때)."""
    with _map_floor_lock:
        _map_floor_cache["val"], _map_floor_cache["ts"] = val, time.monotonic()


def _map_floor_cache_clear():
    """지도가 실제로 바뀌었다 — 다음 표시는 반드시 다시 읽는다(옛 층을 보여주지 않는다)."""
    with _map_floor_lock:
        _map_floor_cache["val"], _map_floor_cache["ts"] = None, 0.0
        # 기록 쪽 '직전 값' 기억도 같이 비운다 — 안 그러면 전환 직후 첫 GET 이
        # "직전과 같다"로 묻혀서, 층이 바뀐 자리가 기록에서 사라진다.
        _map_floor_rec["last"] = None


def _amcl_init_exit():
    """AMCL 초기 위치를 '엘리베이터 하차지점'으로. switch_map 의 두 경로가 같이 쓴다."""
    p = _load_exit_point()
    if p and _init_pub is not None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = _cmd_node.get_clock().now().to_msg()
        msg.pose.pose.position.x    = float(p["x"])
        msg.pose.pose.position.y    = float(p["y"])
        msg.pose.pose.orientation.z = float(p.get("z", 0.0))
        msg.pose.pose.orientation.w = float(p.get("w", 1.0))
        msg.pose.covariance[0]  = 0.25   # RViz 2D Pose Estimate와 동일 분산
        msg.pose.covariance[7]  = 0.25
        msg.pose.covariance[35] = 0.068
        _init_pub.publish(msg)
        _log("MAP", "AMCL 초기 위치 → 엘리베이터 하차지점 (RViz 클릭 불필요)")
    else:
        _log("MAP", "⚠ 하차지점 좌표를 못 읽음 — RViz 2D Pose Estimate로 지정 필요")


@app.route("/switch_map", methods=["GET", "POST"])
def switch_map():
    """지도(층) 전환 — 재시작 없이 map_server에 load_map 서비스 호출.
    init_exit=true면 전환 직후 AMCL 초기 위치를 '엘리베이터 하차지점'으로 설정
    (두 층 지도가 동일 사본·동일 origin이라 좌표계가 같음 → 좌표 재사용 가능)."""
    global _current_floor, _floor_confirmed, _loaded_map_path
    if request.method == "GET":
        # confirmed 를 같이 준다 — 받는 쪽이 "사람이 고른 값"인지 알아야
        # 추측할지 말지를 스스로 정할 수 있다(엘베앱 보조 폴링이 이걸 본다).
        # loaded_floor 는 **실제로 올라가 있는 지도**다(웹 버튼이 "이 층 확인" /
        # "지도 전환" 중 무엇을 할지 라벨에 미리 써 주는 데 쓴다).
        # 표시 전용 캐시(30s). 값이 몇 초 된 것인지 같이 준다 — 받는 쪽이 신선도를 알 수 있게.
        _floor_confirm_revalidate("상태 조회")   # 화면이 거짓 '확정'을 보여주지 않게
        (_lf, _why), _age = _map_loaded_floor_cached()
        return jsonify(floor=_current_floor, confirmed=_floor_confirmed,
                       loaded_floor=_lf, loaded_why=_why, loaded_age_s=_age)
    data  = request.json or {}
    floor = str(data.get("floor", ""))
    path  = _FLOOR_MAPS.get(floor)
    if path is None:
        return jsonify(ok=False, error="알 수 없는 층"), 400
    # ── 이미 그 층 지도가 올라와 있으면 load_map 을 건너뛴다 ──────────────────
    # 런치 기본이 floor5.yaml(5층)이라 "5층에서 켜고 **현재 층만 확정**하고 싶다"가 가장
    # 흔하다. 그 경우 같은 지도를 6초 걸려 다시 읽는 것은 낭비이고, 그 과정에서
    # init_exit 를 켠 채 누르는 사고 위험만 생긴다.
    # 모르면(둘이 어긋나면) 건너뛰지 않는다 — 틀린 층을 '확정'으로 만드는 것이
    # 층을 모르는 것보다 나쁘다.
    # 🔴 여기는 **판정**이다 — 캐시를 타지 않는다. 이 값으로 load_map 을 생략하고 층을
    #    '확정'으로 만들기 때문이다(여정의 ⑥ 하차 뒤 지도 전환도 이 경로로 들어온다).
    _lf, _why = _map_loaded_floor()
    _map_floor_cache_put((_lf, _why))      # 방금 직접 읽었으니 표시 캐시도 이걸로 맞춘다
    # 기록: 이 판정이 **방금 읽은 값**으로 내려갔다는 증거(cached=False·age 0). 여정의 ⑥ 뒤
    # 지도 전환도 이 경로라, 블랙박스에서 "묵은 값으로 확정한 것 아니냐"를 바로 배제할 수 있다.
    _jr_map_floor((_lf, _why), False, 0.0, "switch_map_post")
    if _lf is not None and _lf == floor:
        _current_floor   = floor
        _floor_confirmed = True
        _log("MAP", f"🗺 {floor}층 지도가 이미 로드돼 있다({_why}) — load_map 생략, "
                    "현재 층만 확정")
        _elev_post("/floor", {"floor": floor, "confirmed": True}, timeout=2)
        # 체크박스를 일부러 켰다면 그 요청은 지도와 **별개로** 존중한다 — 조용히
        # 버리면 "켰는데 아무 일도 안 일어났다"가 된다.
        if data.get("init_exit"):
            _amcl_init_exit()
        return jsonify(ok=True, floor=floor, switched=False)
    if _map_client is None:
        return jsonify(ok=False, error="ROS/LoadMap 미초기화"), 503
    if not _map_client.service_is_ready():
        _log("MAP", "map_server 서비스 안 보임 — 런치가 떠 있는지 확인")
        return jsonify(ok=False, error="map_server 서비스 없음")
    req = LoadMap.Request()
    req.map_url = path
    fut = _map_client.call_async(req)     # 완료는 백그라운드 spin 스레드가 처리
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 6.0:
        time.sleep(0.1)
    res = fut.result() if fut.done() else None
    if res is None or res.result != 0:    # RESULT_SUCCESS = 0
        code = getattr(res, "result", "timeout")
        _log("MAP", f"지도 전환 실패 (result={code})")
        return jsonify(ok=False, error=f"load_map 실패 ({code})")
    _current_floor   = floor
    _floor_confirmed = True      # 사람(또는 여정)이 실제로 고른 값이 됐다
    _loaded_map_path = path      # 실제로 올라간 지도 — 다음 "같은 층 확정"의 근거
    _map_floor_cache_clear()     # 지도가 바뀌었다 — 표시 캐시의 옛 층을 즉시 버린다(U7)
    _log("MAP", f"🗺 지도 전환 완료 → {floor}층 ({os.path.basename(path)})")
    # 엘베앱에 층을 **밀어 넣는다**(폴링 아님). 사용자 모델이 "내가 4층이라 설정하면
    # 지도도 바뀌고 엘리베이터도 바뀐다" 이므로, 고르는 순간에 흘러야 한다. 다음 씬
    # 전환을 기다릴 이유가 없다. 여정의 하차 후 층 갱신(/switch_map init_exit)도
    # 같은 경로라 공짜로 따라온다.
    # 엘베앱이 꺼져 있으면 _elev_post 가 조용히 실패한다 — 그쪽은 기동 시 1회
    # 보조 폴링(GET /switch_map)으로 메우므로 여기서 재시도하지 않는다.
    _elev_post("/floor", {"floor": floor, "confirmed": True}, timeout=2)
    if data.get("init_exit"):
        _amcl_init_exit()
    return jsonify(ok=True, floor=floor, switched=True)

@app.route("/robot_pose")
def robot_pose():
    """현재 로봇 위치(AMCL) 조회 — 값은 응답 + 대시보드 로그에 동시 기록.
    location.yaml에 바로 붙여넣을 수 있는 x/y/z/w 형식 포함."""
    if _robot_pose["x"] is None:
        _log("POSE", "위치 미수신 — RViz 2D Pose Estimate로 AMCL을 먼저 초기화하세요")
        return jsonify(ok=False, error="AMCL pose 미수신")
    _log("POSE", f"📍 현재 위치 x={_robot_pose['x']} y={_robot_pose['y']} "
                 f"방향 {_robot_pose['yaw_deg']:+.1f}°  |  location.yaml용 → "
                 f"x: {_robot_pose['x']}  y: {_robot_pose['y']}  "
                 f"z: {_robot_pose['z']}  w: {_robot_pose['w']}")
    return jsonify(ok=True, **_robot_pose)

@app.route("/battery_status")
def battery_status():
    return jsonify(**_battery)

# 2a-1: 실측 3신호 임계값(관대한 잠정값, 첫 주행 실측 후 정밀화 예정)
_READY_THRESH = {"amcl": 30.0, "battery": 15.0, "handle": 5.0, "nav2": 12.0, "elev_app": 12.0,
                 "gripper_camera": 12.0}

# 🔴 "한 번도 안 왔다"를 영원히 `unknown` 으로 두면 **정상 초기 상태와 영구 고장이 같은
#    표시**가 된다. 2026-09-10 에 그 값을 치렀다 — 손잡이 시리얼이 7일 동안 한 번도
#    안 붙어 `"시리얼 연결 실패"` 가 10,307줄 쌓였는데, 화면의 손잡이 pill 은 첫날부터
#    "모름"이었고 아무도 고장으로 읽지 않았다. 당김·버튼 이벤트는 그 7일간 0건이다.
#    (실제 꽂힌 FTDI 는 AG0KRCTV/AG0KSATI = Stretch 자기 dynamixel 이고, 코드가 찾는
#     A5069RR4 는 이 로봇에 없다. 포트 고정은 별 건 — wip 의 udev 초안 참고.)
# ⇒ 기동 직후 짧은 유예 동안만 `unknown`, 그 뒤로는 `bad` 다.
_BOOT_MONO = time.monotonic()
_READY_GRACE_MULT = 2.0    # 유예 = 임계값 × 이 배수
_READY_GRACE_MIN  = 10.0   # 다만 최소 이만큼은 기다린다(기동 직후 혼잡)


def _ready_grace(key) -> float:
    return max(_READY_GRACE_MIN, _READY_THRESH[key] * _READY_GRACE_MULT)


def _readiness_signal(key, label):
    """콜백형 신호 판정. 🔴 **"연결된 적 없음"과 "연결됐다 끊김"을 갈라서 말한다** —
    사람에게 요구하는 행동이 다르다(꽂아라 vs 확인해라)."""
    updated_at = _ready[key]
    if updated_at <= 0.0:
        since = time.monotonic() - _BOOT_MONO
        grace = _ready_grace(key)
        if since <= grace:
            return {"status": "unknown", "age_sec": None,
                    "detail": f"{label} 미수신 (기동 {since:.0f}s — {grace:.0f}s 까지 대기)"}
        # ** 는 마크다운이 아니다 — readiness 는 textContent 로 들어가므로 별표가
        # 그대로 화면에 보인다(앞에 ✕ 기호가 이미 붙으므로 강조도 중복이었다).
        return {"status": "bad", "age_sec": None,
                "detail": f"{label} 한 번도 수신 안 됨 ({since / 60:.0f}분째) — 연결 확인"}
    age = time.monotonic() - updated_at
    if age > _READY_THRESH[key]:
        return {"status": "bad", "age_sec": round(age, 1),
                "detail": f"{label} 신호 끊김 — 받다가 {age:.0f}s 무소식"}
    return {"status": "ok", "age_sec": round(age, 1), "detail": f"{label} 정상"}

def _readiness_amcl():
    """amcl 전용 — update_min_d/a라 정지 중엔 /amcl_pose가 안 나온다(정상).
    이동명령 여부로 '미갱신=고장'과 '미갱신=정상(정지)'을 구분한다."""
    updated_at = _ready["amcl"]
    if updated_at <= 0.0:
        return {"status": "unknown", "age_sec": None, "detail": "측위 미수신"}
    age = time.monotonic() - updated_at
    if age <= _READY_THRESH["amcl"]:
        return {"status": "ok", "age_sec": round(age, 1), "detail": "측위 정상"}
    moving = (time.monotonic() - _last_move_cmd) <= _STILL_GRACE
    if not moving:
        return {"status": "ok", "age_sec": round(age, 1), "detail": "측위 정지 중(갱신 없음이 정상)"}
    return {"status": "bad", "age_sec": round(age, 1), "detail": "측위 신호 끊김(이동 중 미갱신)"}

def _readiness_polled(key, label):
    """폴링형 표시 — age는 폴러 자체의 건강(콜백형과 동일 age 계산), 내용은 _ready_val."""
    updated_at = _ready.get(key, 0.0)
    if updated_at <= 0.0:
        return {"status": "unknown", "age_sec": None, "detail": f"{label} 폴링 대기"}
    age = time.monotonic() - updated_at
    if age > _READY_THRESH[key]:
        return {"status": "unknown", "age_sec": round(age, 1), "detail": f"{label} 폴러 정지(stale)"}
    val = _ready_val.get(key)
    if val is None:
        return {"status": "unknown", "age_sec": round(age, 1), "detail": f"{label} 판정대기"}
    return {"status": val["status"], "age_sec": round(age, 1), "detail": val["detail"]}

def _readiness_battery():
    """배터리 pill. 🔴 종전에는 `_readiness_signal` 을 그대로 써서 **토픽이 오고
    있다**만 보고 "배터리 정상"이라고 썼다 — 전압이 얼마든 같은 문구였다.
    2026-11-05 여정 중 전원이 끊긴 뒤(승차지점 도착 직후) 숫자를 띄운다.

    ⚠ 판정(status)은 **일부러 안 건드렸다.** 여기 쓸 경고 전압을 아직 모른다 —
      pimu low_voltage_alert 는 10.5V 지만 그건 로봇 자신의 알림 기준이고,
      brownout 이 실제로 몇 V 에서 오는지는 이제 쌓이는 HB·블랙박스 기록으로
      정해야 한다. 지어낸 선으로 초록·빨강을 칠하면 그 선이 틀렸을 때
      "화면이 정상이라 했다"가 된다. 그래서 숫자만 보여주고 선은 비워 둔다.

    🔴 status 가 ok 일 때만 문구를 바꾼다 — 토픽이 끊긴 상태에서 마지막 전압을
      띄우면 **옛 값을 현재값으로 읽는다**(끊김 진단 문구가 더 급한 정보다)."""
    sig = _readiness_signal("battery", "배터리")
    v, c = _battery.get("voltage"), _battery.get("current")
    if sig.get("status") == "ok" and v is not None:
        txt = f"배터리 {v}V"
        if c is not None:
            txt += f"/{c:.1f}A"          # pill 폭이 좁다 — 소수 1자리로 줄인다
        if _battery.get("charging"):
            txt += " 충전"
        sig["detail"] = txt
    return sig


@app.route("/readiness")
def readiness():
    return jsonify(
        amcl=_readiness_amcl(),
        battery=_readiness_battery(),
        handle=_readiness_signal("handle", "손잡이"),
        nav2=_readiness_polled("nav2", "nav2"),
        gripper_camera=_readiness_polled("gripper_camera", "그리퍼캠"),
        elev_app=_readiness_polled("elev_app", "엘베앱"),
        people_tracker=_readiness_people(),
    )

@app.route("/robot_speed", methods=["GET", "POST"])
def set_robot_speed():
    if request.method == "GET":
        # 실제 값 — 컨트롤러에서 읽는다(화면에 지어낸 기본값을 보여주지 않으려고).
        # 🔴 주기 폴링 금지: ros2 CLI 를 반복 띄우면 DDS 참가자가 계속 생겼다 사라진다(#22).
        #    UI 는 페이지 로드 1회 + Launch 시작 성공 뒤 1회만 부른다. 여정 중에도 읽기는 연다.
        v, why = _nav_param_get_detail("/controller_server", "FollowPath.max_vel_x")
        if v is None:
            return jsonify(ok=False, error=why or "읽기 실패")
        return jsonify(ok=True, speed=round(v, 3))
    # 여정 중에는 잠근다 — 실행 도중 컨트롤러 속도가 바뀌면 그 실행의 기록이 해석 불가가 된다.
    # (실제 값을 기록하는 쪽은 ros2 param get 을 새로 불러야 해서 택하지 않았다)
    _g = _journey_gate('로봇 속도 변경')
    if _g:
        return _g
    speed = float(request.json.get("speed", 0.26))
    speed = max(0.10, min(0.50, speed))
    # 두 번의 set 이 **둘 다** 성공했을 때만 성공이다. 예전엔 결과를 안 보고 무조건 "변경"
    # 로그를 남겼다 — 데몬이 없거나 컨트롤러가 안 떠 있어도 화면은 바뀐 값으로 보였다.
    fails = []
    for pname in ("FollowPath.max_vel_x", "FollowPath.max_speed_xy"):
        try:
            r = subprocess.run(["ros2", "param", "set", "/controller_server", pname, str(speed)],
                               capture_output=True, timeout=5, text=True)
            out = (r.stdout or "").strip()
            if r.returncode != 0 or "Set parameter successful" not in out:
                fails.append(f"{pname}: rc={r.returncode} {((r.stderr or '').strip() or out)[:120]}")
        except Exception as e:
            fails.append(f"{pname}: {e!r}")
    if fails:
        _log("MAIN", f"속도 변경 실패 → {speed} m/s — " + " / ".join(fails))
        return jsonify(ok=False, speed=speed, error="속도 변경 실패 — " + " / ".join(fails)), 502
    _log("MAIN", f"로봇 속도 변경 → {speed} m/s")
    return jsonify(ok=True, speed=speed)

@app.route("/tts_speed", methods=["POST"])
def set_tts_speed():
    speed = float(request.json.get("speed", 1.5))
    speed = max(0.5, min(2.0, speed))
    Path("/tmp/tts_speed").write_text(str(speed))
    _log("MAIN", f"TTS 속도 변경 → {speed}x")
    return jsonify(ok=True, speed=speed)

@app.route("/pull", methods=["POST"])
def web_pull():
    _write("iface", "/pull")
    _log("WEB", "당김 트리거 (웹)")
    return jsonify(ok=True)

# 🔴 2026-10-12 — **파일에서 읽어 시작한다.** 종전에는 무조건 False 로 시작했다.
#   이 값의 **실제 효력은 `/tmp/social_nav_enabled` 파일**에 있다(interface 쪽
#   `navigation_client._social_nav_enabled()` 가 그 파일을 읽는다). 그런데 대시보드는
#   재시작할 때마다 메모리를 False 로 리셋하면서 **파일은 안 읽었다.**
#   → 켜 둔 채 대시보드를 재시작하면 **화면은 OFF, 실제는 ON** 으로 갈라진다.
#     그 상태에서 토글을 누르면 "켠다"고 생각한 조작이 실제로는 아무것도 안 바꾸거나
#     (False→True, 파일 "1"→"1") 두 번 누르면 **꺼진다.**
#   2026-10-12 실측: 대시보드를 네 번 재시작한 뒤 파일이 "0" 이 돼 있었고, 사용자는
#   켜 뒀다고 기억했다. 어느 쪽이 맞는지 **기록으로 가릴 수 없었다** — 그게 더 나쁘다.
#   논문 데이터로 쓸 값이라 "켜고 돌렸는지"가 애매하면 그 주행 전체가 애매해진다.
def _read_social_nav_flag() -> bool:
    try:
        return Path("/tmp/social_nav_enabled").read_text().strip() == "1"
    except Exception:
        return False   # 파일 없음 = OFF. interface 쪽과 **같은 fail-closed** 규약이다.


_social_nav_enabled = _read_social_nav_flag()   # 기본 비활성, 단 파일이 있으면 그걸 따른다

# ── 사회적 회피 구간 게이트 (2026-10-14, 사용자 결정) ──────────────────────────
#   "사회적 회피는 주행 단계에서만. 엘리베이터 단계부터는 없어도 된다."
#   Nav2 로 길을 가는 구간은 둘뿐이다 — board(승차지점 주행) ·
#   drive(목적지 주행). (front ② 는 2026-11-18 83c7b3d 부터 좌표 안무) ③~⑥ 은 /stretch/cmd_vel 을 직접 쏘므로 회피가 끼어들 자리가
#   애초에 없다. 🔴 front 를 **뺀** 이유: ② 는 정밀 정렬 구간이라 경유지가 끼어들면
#   목표 자세에서 밀려나고, 문 앞에 엘리베이터를 기다리는 사람이 서 있는 것이 정상이다.
#   사용자 토글(/tmp/social_nav_enabled)은 **건드리지 않는다** — 그걸 직접 뒤집으면
#   화면과 파일이 갈라지는 사고가 다시 난다(674683f). 별도 파일로 '구간만' 끈다.
#   같은 파일을 people_tracker 도 읽어 YOLO 추론을 쉰다(CPU 회수).
# 🔴 이름(2026-10-14 사용자 결정): 화면·로그에는 **"보행 흐름 주행"** 으로 쓴다.
#   코드 안의 social_nav / SOCIAL_* 식별자와 /tmp/social_nav_* 파일은 **같은 기능**이고
#   일부러 그대로 뒀다 — 그 파일은 대시보드·navigation_client(interface 안)·
#   people_tracker 세 프로세스가 공유하는 계약이라, 이름을 바꾸면 셋을 동시에
#   재시작해야 하고 하나라도 옛 이름을 보면 **무증상으로 꺼진 채** 돈다.
#   리팩터는 실험 데이터를 다 모은 뒤에.
# ── 절제 실험 조건 (2026-11-02) ───────────────────────────────────────────────
#   "뒤에 매인 사용자" 제약의 각 설계를 하나씩 끄고 비교하는 실험용. 조건은 파일
#   하나로 두고 **여정 블랙박스 run_start 에 못 박는다** — 손으로 런치 주석을 바꾸던
#   방식은 어느 조건이었는지 기록이 안 남아, 하루에 수십 번 돌리면 데이터를 못 가린다.
#   tools/ablation.py 로 설정한다. 파일 없음 = FULL(현재 설계 전부 켬).
_ABLATION_FILE = "/tmp/ablation_condition"
_ABLATION_CONDS = ("FULL", "A0", "A1", "A2", "A3", "A4")


def _ablation() -> str:
    """지금 조건. 알 수 없으면 FULL(평소 운용과 같음)."""
    try:
        v = Path(_ABLATION_FILE).read_text().strip().upper()
        return v if v in _ABLATION_CONDS else "FULL"
    except Exception:
        return "FULL"


_SOCIAL_NAV_PHASES   = ("board", "drive")
_SOCIAL_SUSPEND_FILE = "/tmp/social_nav_suspend"
_social_suspend_cur  = None     # 마지막으로 쓴 값 — 같은 값 재기록·로그 도배 방지


def _social_nav_suspend(on: bool, why: str = ""):
    """구간 중단을 켜고 끈다. 실패해도 여정을 막지 않는다(표시·최적화용)."""
    global _social_suspend_cur
    if _social_suspend_cur == on:
        return
    try:
        Path(_SOCIAL_SUSPEND_FILE).write_text("1" if on else "0")
    except Exception as e:
        _log("MAIN", f"보행 흐름 주행 구간 게이트 기록 실패: {e!r}")
        return
    _social_suspend_cur = on
    _log("MAIN", f"보행 흐름 주행 {'일시중단' if on else '재개'}" + (f" ({why})" if why else ""))


_social_nav_suspend(False, "대시보드 기동")   # 🔴 이전 실행이 켠 채 죽었을 수 있다

# 🔴 2026-10-12 — 사람 추적 상태를 대시보드도 본다.
#   종전에는 `/people_tracker/people` 을 **interface 쪽만** 구독했고, 대시보드는 그게
#   떠 있는지조차 몰랐다. 그래서 사용자가 "사회적 회피" 토글만 켜고 주행했는데
#   people_tracker 가 안 떠 있으면 **아무 일도 안 일어나고 아무 표시도 없었다.**
#   2026-10-12 실측: 12:50:39 에 토글 ON 기록이 남았는데 경유지가 끼워진 건 **0건**이고,
#   사람이 없어서인지 추적기가 안 떠서인지 **기록으로 가릴 수 없었다.**
#   → (a) readiness 에 표시하고 (b) 여정 블랙박스에 1Hz 로 남긴다.
_people_state: dict = {"n": None, "ts": 0.0, "people": [], "classes": {},
                       "robot": None}   # 평면도용 로봇 자세(추적기가 같이 보내 준다)
_people_lock = threading.Lock()


def _people_callback(msg):
    try:
        d = json.loads(msg.data or "{}")
        ppl = d.get("people") or []
    except Exception:
        return
    cls: dict = {}
    for q in ppl:
        k = str(q.get("classification") or "?")
        cls[k] = cls.get(k, 0) + 1
    with _people_lock:
        _people_state["n"]      = len(ppl)
        _people_state["ts"]     = time.time()
        _people_state["people"] = ppl[:12]     # 기록 폭주 방지 — 12명까지만
        _people_state["classes"] = cls
        _people_state["robot"] = {"x": d.get("robot_x"), "y": d.get("robot_y"),
                                  "yaw": d.get("robot_yaw")}


def _readiness_people():
    """사람 추적(people_tracker) 상태. 🔴 "사회적 회피가 켜져 있는데 추적기가 없다" 를
    **화면에 보이게** 하는 것이 목적이다 — 그 조합이면 토글은 켜져 있어도 아무 일도
    안 일어난다. 2026-10-12 에 정확히 그 상태로 주행했고 아무 표시가 없었다.
    사회적 회피가 꺼져 있으면 추적기가 없어도 문제가 아니므로 등급을 낮춘다."""
    n, age, _ = _people_snapshot()
    on = _read_social_nav_flag()
    if n is None:
        # 🔴 문구는 **짧게.** readiness 는 알약(pill) 한 줄이고 좁은 화면에서 바가 터진다
        #    (2026-10-12: 여기 60자짜리를 넣었다가 320px 에서 깨지는 걸 확인했다).
        #    자세한 사유는 같은 문자열이 title 로도 들어가므로 길게 쓸 자리가 아니다.
        return {"status": ("bad" if on else "unknown"), "age_sec": None,
                "detail": ("미기동 — 흐름주행 안 됨 (run.sh 필요)" if on
                           else "미기동 (흐름주행 OFF 라 무관)")}
    # 구간 게이트로 **일부러** 쉬는 중이면 고장이 아니다 — 빨간 ✕ 를 띄우면
    # 운영자가 엘베 구간마다 거짓 경보를 보게 된다(2026-10-14).
    if _social_suspend_cur:
        return {"status": "unknown", "age_sec": age, "detail": "엘베 구간 일시정지"}
    if age is not None and age > 10:
        return {"status": "bad", "age_sec": age,
                "detail": f"사람 추적이 {age:.0f}초째 끊겼습니다"}
    return {"status": "ok", "age_sec": age,
            "detail": f"{n}명" + ("" if on else " (흐름주행 OFF)")}


def _people_snapshot():
    """(사람 수, 나이(초), 분류별 수). 한 번도 못 받았으면 n=None."""
    with _people_lock:
        n, ts, cls = _people_state["n"], _people_state["ts"], dict(_people_state["classes"])
    return n, (None if not ts else round(time.time() - ts, 1)), cls

@app.route("/social_nav")
def social_nav_state():
    """지금 **실제로** 켜져 있나. UI 가 페이지를 열 때 이걸 읽어 토글을 맞춘다.
    메모리가 아니라 **파일**을 본다 — 효력을 가진 쪽이 파일이기 때문이다."""
    global _social_nav_enabled
    _social_nav_enabled = _read_social_nav_flag()
    return jsonify(ok=True, enabled=_social_nav_enabled)


# ── 화면 녹화 (2026-10-14 사용자 요청) ────────────────────────────────────────
#   시연·실험 기록용. 조각 mp4(+frag_keyframe+empty_moov)로 쓰므로 중간에 끊겨도
#   거기까지는 재생된다 — 종전 방식은 정상 종료해야만 파일이 열렸다.
_REC_DIR = Path.home() / "Videos" / "flow-test"
_rec: dict = {"proc": None, "path": None, "t0": 0.0, "last": None}


def _rec_env() -> dict:
    """ffmpeg 가 X 화면을 잡으려면 DISPLAY **와** XAUTHORITY 가 둘 다 필요하다.
    대시보드가 그걸 안 물려받은 채 떠 있을 수 있어 여기서 보충한다
    (2026-10-14: XAUTHORITY 없이 띄웠다가 프레임을 **0장** 잡았다)."""
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    if not env.get("XAUTHORITY"):
        for c in (f"/run/user/{os.getuid()}/gdm/Xauthority", str(Path.home() / ".Xauthority")):
            if Path(c).exists():
                env["XAUTHORITY"] = c
                break
    return env


def _rec_stop(why: str = "중지") -> bool:
    """SIGINT 로 멈춘다 — ffmpeg 는 그래야 파일을 마무리한다(SIGKILL 이면 깨진다)."""
    pr = _rec.get("proc")
    if pr is None or pr.poll() is not None:
        _rec["proc"] = None
        return False
    try:
        pr.send_signal(signal.SIGINT)
        try:
            pr.wait(timeout=6)
        except Exception:
            pr.terminate()
    except Exception:
        pass
    _rec["proc"] = None
    _rec["last"] = Path(_rec["path"]).name if _rec.get("path") else None
    _log("MAIN", f"화면 녹화 {why} — {_rec.get('path')}")
    return True


def _rec_state() -> dict:
    pr = _rec.get("proc")
    on = bool(pr and pr.poll() is None)
    size_mb = 0.0
    if on and _rec.get("path"):
        try:
            size_mb = round(Path(_rec["path"]).stat().st_size / 1e6, 1)
        except Exception:
            pass
    return {"ok": True, "recording": on,
            "elapsed_s": (round(time.time() - _rec["t0"]) if on else 0),
            "size_mb": size_mb,
            "file": (Path(_rec["path"]).name if on and _rec.get("path") else None),
            "last": _rec.get("last")}


@app.route("/record_status")
def record_status():
    return jsonify(_rec_state())


@app.route("/record", methods=["POST"])
def record_toggle():
    """누를 때마다 시작/중지. 돌고 있으면 멈추고, 아니면 시작한다."""
    if _rec_stop("사용자 중지"):
        return jsonify(_rec_state())
    if not shutil.which("ffmpeg"):
        return jsonify(ok=False, recording=False, error="ffmpeg 없음"), 500
    try:
        _REC_DIR.mkdir(parents=True, exist_ok=True)
        path = _REC_DIR / (time.strftime("%Y%m%d_%H%M%S") + "_녹화.mp4")
        # 1280 으로 줄여 인코딩한다 — 유휴 CPU 가 10%대라 풀해상도는 주행에 영향을 준다.
        pr = subprocess.Popen(
            ["ffmpeg", "-nostdin", "-loglevel", "warning", "-y",
             "-f", "x11grab", "-framerate", "10", "-i", os.environ.get("DISPLAY", ":0"),
             "-vf", "scale=1280:-2", "-c:v", "libx264", "-preset", "ultrafast",
             "-crf", "28", "-pix_fmt", "yuv420p",
             "-movflags", "+frag_keyframe+empty_moov", str(path)],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, env=_rec_env(), start_new_session=True)
        _rec.update(proc=pr, path=str(path), t0=time.time())
        _log("MAIN", f"화면 녹화 시작 — {path}")
    except Exception as e:
        _log("MAIN", f"화면 녹화 시작 실패: {e!r}")
        return jsonify(ok=False, recording=False, error=repr(e)), 500
    return jsonify(_rec_state())


@app.route("/people")
def people_view_state():
    """사회적 회피 탭 — 지금 누가 보이고, 회피가 **실제로** 켜져 있나.

    세 가지를 한 화면에 모은다: 토글(사용자 의도) · 구간 게이트(여정이 끈 것) ·
    마지막으로 나간 경로(직행/경유지). 셋이 어긋나는 것이 여태 사고의 모양이었다."""
    with _people_lock:
        ppl   = list(_people_state["people"])
        ts    = _people_state["ts"]
        robot = dict(_people_state["robot"]) if _people_state["robot"] else None
    r = dict(_nav_route)
    _now = time.time()
    return jsonify(
        ok=True,
        people=ppl, robot=robot,
        age_sec=(None if not ts else round(_now - ts, 1)),
        toggle=_read_social_nav_flag(),
        suspended=bool(_social_suspend_cur),
        phase=_AUTO.get("phase"),
        route={"kind": r["kind"], "n": r["n"],
               "age_sec": (None if not r["ts"] else round(_now - r["ts"], 1))},
        note=r["note"],
        note_age_s=(None if not r["note_ts"] else round(_now - r["note_ts"], 1)),
    )


@app.route("/toggle_social_nav", methods=["POST"])
def toggle_social_nav():
    global _social_nav_enabled
    # 🔴 메모리가 아니라 **파일 현재값**을 뒤집는다. 메모리는 재시작으로 리셋되므로
    #    그걸 기준으로 뒤집으면 실제 상태와 어긋난 채로 토글된다.
    _social_nav_enabled = not _read_social_nav_flag()
    Path("/tmp/social_nav_enabled").write_text("1" if _social_nav_enabled else "0")
    _log("WEB", f"보행 흐름 주행: {'ON' if _social_nav_enabled else 'OFF'}")
    return jsonify(ok=True, enabled=_social_nav_enabled)

@app.route("/obstacle_status")
def obstacle_status():
    return jsonify(_obstacle_state)

_obstacle_push_enabled = False   # 기능 제거 (2026-07-24 사용자 결정 — UI 토글도 삭제)

@app.route("/toggle_obstacle_push", methods=["POST"])
def toggle_obstacle_push():
    global _obstacle_push_enabled
    _obstacle_push_enabled = not _obstacle_push_enabled
    Path("/tmp/obstacle_push_enabled").write_text("1" if _obstacle_push_enabled else "0")
    _log("WEB", f"장애물 밀기: {'ON' if _obstacle_push_enabled else 'OFF'}")
    return jsonify(ok=True, enabled=_obstacle_push_enabled)

@app.route("/armleft_status")
def armleft_status():
    p = _procs.get("armleft")
    running = bool(p and p.poll() is None)
    return jsonify(running=running)

@app.route("/stow_arm", methods=["POST"])
def stow_arm():
    """팔 수납 — **여정 중에도 허용한다.** 여기만 `_journey_gate` 를 쓰지 않는다.

    🔴 2026-09-30 16:37~16:38: 팔이 뻗은 채 ② 를 달리는 동안 사용자가 이 버튼을 **4번
       눌렀고 4번 다 409 로 막혔다**(블랙박스 blocked 4건, path=/stow_arm).
       `_journey_gate` 의 취지는 "여정을 흔드는 조작 차단"인데 팔 수납은 흔드는 게 아니라
       **안전 조치**다. 사용자가 로봇 손잡이를 잡고 옆에서 걷는다 — 뻗은 팔은 사람과
       문틀에 직접 닿는다. 안전 잠금이 안전 조치를 막은 것이다.

    막는 경우는 하나뿐 — 엘베앱이 버튼을 누르는 중(pressing)이면 팔의 주인이 이미 있다.
    대시보드가 동시에 접으면 **두 주인**이 된다. 이 저장소의 고전적 사고 유형이고
    (`/cmd_vel` 퍼블리셔 경합과 같은 모양), 누르기 시퀀스는 중간에 멈추지도 않는다.

    ⚠ 다른 게이트와 **방향이 반대다 — 상태를 못 읽으면 fail-OPEN(허용)이다.** 실수가
      아니다. `pressing` 을 못 읽었다는 건 엘베앱이 불통이라는 뜻이고, 앱이 죽었으면
      **누르기 스레드도 같이 죽어 있어 선점할 대상이 없다.** 동시에 엘베UI 조종 패드도
      사라지므로 `_stow_arm()`(직접 ROS 액션)이 **유일하게 남은 수단**이다. 여기서 막으면
      "뻗은 팔 + 시각장애인 옆 + 복구 수단 0" 이 된다. 막아서 지키는 것(주인 경합)보다
      막아서 잃는 것(안전 조치)이 크다.

    이 수정은 파일 안의 자기모순도 푼다 — `_ARM_STOW_NOTE` 가 운영자에게 *"대시보드
    '팔 수납'으로 넣은 뒤 밀거나 수동주행할 것"* 이라고 **안내하는 바로 그 동작을**
    게이트가 막고 있었다.
    """
    st = _elev_status(timeout=1.0)
    if st is not None and st.get("pressing"):
        err = "누르기 진행 중 — 끝나면 가능"
        _log("AUTO", f"⛔ 팔 수납 거부 — 엘베앱이 버튼을 누르는 중 ({request.remote_addr})")
        _jr("reject", _AUTO.get("dest"), err, what="팔 수납", path=request.path,
            step=_AUTO.get("step", ""), remote_addr=request.remote_addr)
        return jsonify(ok=False, error=err), 409
    res = _stow_arm()
    if res == "noros":
        return jsonify(ok=False, error="ROS 액션 클라이언트가 없다 — 런치가 떠 있는지 확인"), 503
    if res == "busy":
        return jsonify(ok=True, busy=True, note="이미 수납 중입니다")
    _log("WEB", "팔 수납 (웹 트리거)")
    # ⚠ `_stow_arm()` 은 one-shot 이다. 엘베앱이 제어권을 들고 정렬 중이면 자동 접근이
    #    팔을 **다시 뻗는다** — 사용자 눈에는 "넣었는데 다시 나온다"로 보인다. 그래도
    #    막지는 않는다(한 번 접히는 것 자체가 안전에 쓸모가 있고, 막으면 위 fail-open
    #    논리와 어긋난다). 대신 그럴 수 있다고 **미리 말해 둔다** — 말 없이 되돌아가면
    #    사용자는 버튼이 고장난 줄 알고 연타한다(9/30 에 실제로 4번 눌렀다).
    note = None
    if st is not None and st.get("authority"):
        note = "엘베앱이 제어권을 들고 있어 정렬 중이면 팔이 다시 뻗을 수 있습니다"
    return jsonify(ok=True, note=note)

@app.route("/armleft", methods=["POST"])
def armleft():
    data = request.json or {}
    desired = data.get("running")  # True=켜기, False=끄기, None=토글
    p = _procs.get("armleft")
    currently_running = bool(p and p.poll() is None)
    # 추적 못 하는 armleft 도 감지 (대시보드 재시작 desync 대비)
    if not currently_running:
        try:
            currently_running = subprocess.run(
                ["pgrep", "-f", "tools/armleft.py"],
                capture_output=True).returncode == 0
        except Exception:
            pass

    # 끄기(또는 토글인데 켜져 있음) → 추적 여부 무관하게 이름으로 확실히 종료
    if desired is False or (desired is None and currently_running):
        _stop_armleft_proc()
        _log("MAIN", "armleft.py 종료 (pkill 확실 종료)")
        return jsonify(ok=True, running=False)

    # 이미 켜져 있으면 그대로
    if desired is True and currently_running:
        return jsonify(ok=True, running=True)

    proc = subprocess.Popen(
        [sys.executable, "-u", str(THIS_DIR / "tools/armleft.py")],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    )
    _procs["armleft"] = proc
    threading.Thread(target=_capture, args=(proc, "ARM"), daemon=True).start()
    _log("MAIN", f"armleft.py 시작 PID={proc.pid}")
    return jsonify(ok=True, running=True)

# ── 엘리베이터 앱 on-demand 실행 (nav과 동시 구동 = 과부하 → 순차 운영) ──────────────
#   근거(2026-08-10 규명): nav + 엘베앱(OCR 서버·그리퍼 카메라)을 동시에 돌리면
#   컴퓨터가 과부하 → 센서/TF 타이밍 붕괴 → costmap이 센서를 버림 → 주행이 5초/30초
#   멈춤. 엘베앱을 끄고 주행하면 완전히 깨끗함(838드롭→0). 그래서 "한 번에 하나씩":
#   승차지점까지 주행(엘베앱 OFF) → 도착 후 엘베앱 ON(제어권 자동) → 버튼 → OFF → nav 복귀.
#   [시작] 엘베앱 spawn → 5000 뜨면 제어권 자동 부여(+armleft 자동 종료)
#   [종료] 제어권 회수(엘베 즉시 정지) → SIGTERM(엘베앱 finally 정리로 서보·바퀴 깨끗이)
_ELEV_SCRIPT_REL = "elevator_button_press/main.py"


def _elev_app_pids() -> list:
    """진짜 엘베앱 프로세스의 PID 목록. 없으면 빈 리스트.

    왜 pgrep 결과를 그대로 못 쓰나: `pgrep -f` 는 명령줄 **전체 문자열**에 매치한다.
    그래서 이 경로를 인자로 가진 아무 프로세스나 잡힌다. 2026-09-08 실제로 잡힌 것:
        /bin/bash -c source ~/.claude/shell-snapshots/snapshot-bash-….sh …
        … grep -n "elevator_button_press/main.py" …
    엘베앱이 완전히 꺼져 있는데도 '떠 있다'가 나왔고 대시보드 토글이 깜빡였다.

    그래서 pgrep 은 후보를 싸게 추리는 데만 쓰고, 판정은 /proc/<pid>/cmdline 의 argv 를
    직접 갈라서 한다. cmdline 은 NUL 구분이라 공백 섞인 인자에도 안 흔들리고,
    정규식 이스케이프에 기대지 않는다.

    참으로 보는 조건:
      argv[0] 이 python 계열이고 인자 중 하나가 그 스크립트 경로로 끝난다
      (대시보드는 [sys.executable, "-u", ".../elevator_button_press/main.py"] 로 띄운다)
      또는 argv[0] 자체가 그 스크립트다(셰방으로 직접 실행하는 경우 대비).
    """
    try:
        r = subprocess.run(["pgrep", "-f", _ELEV_SCRIPT_REL],
                           capture_output=True, text=True)
    except Exception:
        return []
    pids = []
    for tok in (r.stdout or "").split():
        try:
            pid = int(tok)
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                argv = [a.decode("utf-8", "replace") for a in f.read().split(b"\0") if a]
        except Exception:
            continue          # 그새 죽었거나 못 읽음 — 후보에서 뺀다
        if not argv:
            continue
        exe = os.path.basename(argv[0])
        if (exe.startswith("python") and any(a.endswith(_ELEV_SCRIPT_REL) for a in argv[1:])) \
                or argv[0].endswith(_ELEV_SCRIPT_REL):
            pids.append(pid)
    return pids


def _elev_app_running() -> bool:
    p = _procs.get("elevator")
    if p and p.poll() is None:
        return True
    # 대시보드가 추적 못 하는 것(재시작 desync)도 감지 — 그 폴백은 그대로 살린다.
    return bool(_elev_app_pids())

@_jr_traced("wait_elev_app_up")
def _wait_elev_app_up(timeout: float = 20.0) -> bool:
    """엘베앱 5000 서버가 응답할 때까지 대기. 막 spawn한 직후엔 5000이 안 떠서
    POST가 유실되므로, 뜬 뒤에 호출해야 확실히 닿는다. 제어권은 절대 안 줌
    (엘베앱 켜기 ≠ 제어권 주기 — 리스 부여는 _grant_elev_lease 몫)."""
    import urllib.request
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            urllib.request.urlopen("http://localhost:5000/authority", timeout=0.5)
            return True      # 응답 = 5000 떴음
        except Exception:
            time.sleep(0.4)
    return False

@_jr_traced("grant_elev_lease", ev="gate")
def _grant_elev_lease(granted: bool, reason: str = "") -> bool:
    """제어권 리스 부여/회수 — 한 여정에 딱 1회, 층 이동 전 반납.
    리스 보유 중엔 guard(라이다 충돌가드)가 꺼지므로, 반납 후 guard_off가
    실제로 복원됐는지 실측 검증한다(의도가 아니라 실측 — POST 실패해도
    _set_elev_authority는 내부 플래그를 갱신하므로 실측 없인 못 잡는다).
    반환값은 호출부가 반드시 확인해야 함 — grant는 실패해도 fail-closed(안전)라
    재시도 안 함(1회), revoke는 가드 복원이 핵심이라 2회 재시도."""
    global _elev_lease_held, _lease_renewer_thread
    if not granted:
        # 반납 진입 시 하트비트부터 멈춘다 — 안 그러면 갱신 스레드가 반납 직후
        # 다시 True로 되돌릴 수 있음(revoke가 항상 하트비트보다 우선해야 함)
        _lease_stop.set()
        if _lease_renewer_thread is not None:
            _lease_renewer_thread.join(timeout=1.0)
            _lease_renewer_thread = None
    attempts = 1 if granted else 2
    for i in range(attempts):
        _set_elev_authority(granted, reason)
        time.sleep(0.4)
        st = _elev_status(timeout=1.0)
        ok = bool(st) and (st.get("authority") is granted) and \
             (granted or st.get("guard_off") is False)
        _log("ELEVLEASE", f"리스={granted} 시도{i+1}/{attempts} → 실측 "
                          f"authority={st and st.get('authority')} "
                          f"guard_off={st and st.get('guard_off')} ({reason})")
        _jr("gate", "lease_attempt", granted=granted, reason=reason, attempt=i + 1,
            attempts=attempts, ok=ok, st=_jr_pick(st, ("authority", "guard_off", "lease_expired")))
        if ok:
            _elev_lease_held = granted
            if granted:
                _lease_stop.clear()
                _lease_renewer_thread = threading.Thread(target=_lease_renewer, daemon=True)
                _lease_renewer_thread.start()
            return True
    if not granted:
        # 🔴 st is None(앱이 응답 없음 = 되돌릴 가드도 없음)과 "앱이 살아있는데 거부"는
        #   전혀 다른 사건이다. 같은 문구로 내면 앱이 꺼져 있을 때마다 🚨 가 떠서
        #   없는 가드 상태를 찾아 헤매게 된다(2026-11-02 18:23:33 실측 허위 경보).
        if st is None:
            _log("ELEVLEASE", "리스 반납 확인 불가 — 엘베앱이 응답하지 않는다"
                              "(이미 종료됐을 수 있다). 앱이 없으면 되돌릴 가드도 없다")
        else:
            _log("ELEVLEASE", "🚨 리스 반납 실패 — 가드 미복원 상태로 엘베앱이 살아있음 "
                              f"(authority={st.get('authority')} guard_off={st.get('guard_off')})")
    return False

@app.route("/elevator_app_status")
def elevator_app_status():
    _run = _elev_app_running()
    # 꺼져 있으면 모드는 '없음'이지 지난번 값이 아니다 — 화면이 옛 모드를 붙들고
    # 있으면 그게 곧 거짓말이다.
    return jsonify(running=_run, authority=_elev_authority,
                   no_ocr=(_elev_no_ocr if _run else None))

@app.route("/elevator_app", methods=["POST"])
def elevator_app():
    global _elev_lease_held, _lease_renewer_thread, _elev_started_mono, _rescue_hold, _elev_no_ocr
    _g = _journey_gate('엘베앱 켜기/끄기')
    if _g:
        return _g
    data    = request.json or {}
    desired = data.get("running")     # True=시작, False=종료, None=토글
    running = _elev_app_running()

    # 종료 (또는 토글인데 켜져 있음)
    if desired is False or (desired is None and running):
        # 0) 하트비트부터 정지 — 앱 kill 전에 걸어야 종료 창 동안 재부여가 안 튐
        #    (phantom 하트비트가 재기동된 앱에 조용히 재부여하는 갭 차단)
        _lease_stop.set()
        # 1) 제어권 먼저 회수 → 엘베가 즉시 정지·타겟 해제 (프로세스 살아있을 때 받게)
        _set_elev_authority(False, "엘리베이터 앱 종료")
        time.sleep(0.3)
        # 2) 프로세스 종료 (SIGTERM → 엘베앱 finally 정리로 서보·바퀴 깨끗이)
        p = _procs.get("elevator")
        if p and p.poll() is None:
            try:
                p.terminate()
            except Exception:
                pass
        # pkill -f 를 쓰면 안 된다 — _elev_app_pids 주석의 그 오탐이 여기서는
        # '남의 프로세스에 SIGTERM 을 보낸다'가 된다(실제로 Claude 세션의 bash 가
        # 매치됐다). 판정을 마친 PID 에만 정확히 보낸다.
        for _pid in _elev_app_pids():
            try:
                os.kill(_pid, signal.SIGTERM)
            except Exception:
                pass
        _procs.pop("elevator", None)
        _elev_started_mono = None   # 꺼진 앱에 고립 판정을 하지 않는다
        if _lease_renewer_thread is not None:
            _lease_renewer_thread.join(timeout=1.0)
            _lease_renewer_thread = None
        # 프로세스가 죽으면 리스는 물리적으로 소멸 — abort·수동종료·8단계가 전부
        # 이 라우트를 지나므로 여기 한 곳만 리셋하면 죽은 앱에 finally가 재POST해
        # 가짜 🚨를 내는 것도 자연히 없어짐(_elev_lease_held=False라 no-op)
        _elev_lease_held = False
        _rescue_hold     = False   # 구조용 리스 유지의 유일한 해제 지점
        _elev_no_ocr     = None    # 껐으니 모드도 모름 — 다음 기동이 다시 채운다
        _log("MAIN", "엘리베이터 앱 종료 + 제어권 회수 → 주행(nav) 복귀")
        return jsonify(ok=True, running=False)

    # 이미 켜져 있음 → 앱만 켜진 상태 유지, 제어권은 건드리지 않음(엘베앱 켜기 ≠ 제어권 주기)
    if desired is True and running:
        # 요청한 모드와 실행 중인 모드가 다르면 조용히 ok를 돌려주지 않는다 —
        # 아무 일도 안 일어났는데 UI는 성공으로 읽는다. 그렇다고 여기서 앱을
        # 재시작하지도 않는다: 사용자가 제어권을 쥐고 여정 중일 수 있고, 앱을
        # 죽이는 위험은 #92에서 확인했다. 정직하게 실패하고 사람이 끄고 켜게 한다.
        want_photo = bool(data.get("photo"))
        st = _elev_status(timeout=1.0)
        if st is not None and bool(st.get("no_ocr")) != want_photo:
            return jsonify(ok=False, running=True, error=(
                "엘베앱이 사진모드로 실행 중입니다 — 정상 모드로 바꾸려면 끄고 다시 켜세요"
                if st.get("no_ocr") else
                "엘베앱이 정상 모드로 실행 중입니다 — 사진모드로 바꾸려면 끄고 다시 켜세요"
            )), 409
        # 모드를 못 읽으면 불일치를 단정하지 않는다. 여기서까지 fail-closed로 막으면
        # 앱 토글 자체가 막힌다 — 아래 /auto_goto와 방향이 다른 이유는 위험의
        # 비대칭이다: 여정 시작은 사람이 갇히지만, 앱 토글의 최악은 "다시 누르기"다.
        return jsonify(ok=True, running=True)

    # 시작 (경로는 __file__ 기준이라 cwd 무관, 부모 env(ROS·FastDDS) 상속)
    # photo=True면 사진모드 — OCR 서버 없이 카메라만. 기본은 지금 그대로(플래그 없음).
    # 여정(_auto_run)이 직접 띄우는 경로는 이 라우트를 지나지 않으므로 영향 없다.
    argv = [sys.executable, "-u", str(THIS_DIR / "elevator_button_press/main.py")]
    if data.get("photo"):
        argv.append("--no-ocr")
    proc = subprocess.Popen(
        argv,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    )
    _procs["elevator"] = proc
    _elev_started_mono = time.monotonic()   # 고립 판정 유예 기준(=기동 시각)
    threading.Thread(target=_capture, args=(proc, "ELEV"), daemon=True).start()
    # 앱만 켠다 — 제어권은 안 줌(엘베앱 켜기 ≠ 제어권 주기). 수동 사용 시 UI의
    # "제어권 부여" 토글로, 자동 여정 중엔 _auto_run이 _grant_elev_lease로 부여.
    threading.Thread(target=_wait_elev_app_up, daemon=True).start()
    _log("MAIN", f"엘리베이터 앱 시작 PID={proc.pid} (제어권은 별도 부여 필요)"
                 + (" — 사진모드(--no-ocr): 버튼 인식 없음, 여정 불가"
                    if data.get("photo") else ""))
    return jsonify(ok=True, running=True)

# ── 반자동 엘리베이터 여정 오케스트레이터 ──────────────────────────────────────────
# 목적지(예: '504호(연구실)')를 받아 [승차지점 주행 → 엘베 호출/탑승/층선택/하차 →
# 지도전환 → 목적지 주행]을 자동 진행. 블로커 단계(호출 press, 탑승 등)에서는 멈춰
# 사용자 '다음 확인'을 기다린다(반자동). 도착 감지는 로봇위치 vs 목표좌표 거리로 판단.
import math as _math_auto

def _loc(name):
    """location.yaml에서 한 지점의 dict(x/y/floor 등) 반환 (없으면 None)."""
    try:
        import yaml as _yaml
        locs = _yaml.safe_load(open(THIS_DIR / "../config/location.yaml"))["locations"]
        return locs.get(name)
    except Exception:
        return None

def _dist_to(x, y):
    """현재 로봇 위치에서 (x,y)까지 거리(m). 위치 미수신/좌표없음이면 None."""
    if _robot_pose["x"] is None or x is None or y is None:
        return None
    return _math_auto.hypot(_robot_pose["x"] - float(x), _robot_pose["y"] - float(y))

_AUTO = {"active": False, "dest": "", "step": "", "msg": "",
         "waiting": False, "cancel": False,
         # 🔴 confirm_n: '다음'이 **접수된 횟수**. waiting 플래그로는 부족하다 —
         #   `/auto_cancel`(= 손잡이 당김)도 waiting 을 내리기 때문에, 취소 뒤의 대기가
         #   "두 번째 당김"을 '다음'으로 잘못 읽는다. 당김은 "멈춰"이지 "나가자"가
         #   아니다. 그래서 캐빈 안 취소 대기는 이 **번호가 바뀌는 것**만 확인으로 본다.
         "confirm_n": 0,
         # force: '강제로 넘어가기' 1회용 신호. 안무가 도는 동안 '다음'이 잠겨 있을 때
         # 사람이 그래도 진행시키려고 누르는 버튼이다. 누른 쪽(/auto_force)이 로봇을
         # '먼저' 멈추고 나서 이걸 세운다 — 순서가 바뀌면 이 버튼이 막으려던 위험이 된다.
         # 소비하는 쪽(_elev_wait_scene_done / _auto_wait_confirm)이 즉시 False 로 되돌린다.
         "force": False,
         "phase": "", "dest_floor": "", "mode": "",
         # paused: 여정은 살아 있고 **다음 이동 명령만 내지 않는 상태**(STOP S1). 앱·리스·하트비트는
         # 그대로 둔다 — 종료가 아니다. 이동 명령 직전마다 _auto_hold 가 이 값을 본다.
         "paused": False,
         # 🔴 auto_advance: "센서가 성공을 확인한" 확인 단계를 사람 클릭 없이 넘긴다.
         #   여정 **시작 시점의 토글 값으로 고정**된다 — 도는 중에 바뀌면 사람이 기대한
         #   흐름과 실제가 갈린다. 끄고 싶으면 취소하거나 '다음'을 직접 눌러 진행한다.
         #   켜도 항상 사람을 기다리는 자리: ①③⑤ 의 **실패·시간초과** 뒤, 그리고
         #   **"이동중 → ⑥ 하차"**(엘리베이터가 목적 층에 섰는지는 귀로 판단한다).
         "auto_advance": False,
         # 🔴 현재 단계가 **시작된 시각**(epoch). 2026-09-23 사고를 식별한 값이 바로
         #   "한 단계에서 몇 초 기다렸나" 다 — `① 정렬 완료로 '다음'을 기다리는 동안
         #   사용자가 엘베앱에서 직접 눌러 여정이 4분 22초를 버렸다`. 그런데 화면의
         #   `#jv-elapsed` 는 "/auto_status 에 시작시각이 없어" 영구 공백이었다.
         #   `step` 이 **바뀔 때만** 갱신한다 — _auto_set 은 같은 step 으로 msg 만
         #   바꿔 여러 번 불리므로, 매 호출 갱신하면 경과가 늘 0 이 된다.
         "step_t0": 0.0}
# UI 토글이 쓰는 기본값(여정 밖에서 보관). 여정 시작 때 _AUTO 로 복사된다.
_auto_advance_pref = False
_auto_lock = threading.Lock()

def _auto_set(step, msg, wait=False, phase=None):
    """단계 상태 갱신. phase=전체 흐름 트래커에서 하이라이트할 단계 id(없으면 유지).

    🔴 msg 에 마크다운(**굵게**)을 쓰지 마라. 대시보드는 변환기가 없고 이 문장은
    jv-msg 의 textContent·로그의 escHtml 로 들어가므로 별표가 그대로 화면에 보인다
    (2026-10-12 에 8군데를 걷어냈다). 강조가 필요하면 🚨/🔴 기호를 앞에 붙여라."""
    with _auto_lock:
        if step != _AUTO.get("step"):
            _AUTO["step_t0"] = time.time()      # 단계가 바뀐 순간만 (위 주석)
        _AUTO["step"] = step; _AUTO["msg"] = msg; _AUTO["waiting"] = wait
        if phase is not None:
            _AUTO["phase"] = phase
    # 구간 게이트 — phase 가 지나가는 **유일한 통로**라 여기서 건다(락 밖: 파일 I/O).
    if phase is not None:
        _social_nav_suspend(phase not in _SOCIAL_NAV_PHASES, f"phase={phase}")
    _jr("step", step, msg, wait, phase)
    _log("AUTO", f"[{step}] {msg}" + ("  — 확인 대기" if wait else ""))

# ── 멈춤(STOP S1) — 이동 게이트와 대기 타이머 ─────────────────────────────────────
# 멈춤은 '다음 이동 명령을 내지 않는다'이다. 지금 돌고 있는 동작을 끊는 것은 정지 라우트의 몫이고
# (S2), 여기는 끊긴 뒤에 여정 스레드가 **새 명령을 내지 않게** 막는다. 게이트 없이 정지 버튼만
# 있으면 ⑥ 이후에 정지를 눌러도 /goto 가 나간다 — 거짓 안전감이다(advisor §8).
# 🔴 멈춤이 아니면 게이트는 아무것도 하지 않는다(취소 플래그도 보지 않는다). 그래야 멈춤 없는
#    기존 흐름·취소 시퀀스가 한 줄도 바뀌지 않는다. False 는 '멈춘 채 취소'일 때뿐이다.


def _auto_pause_wait():
    """멈춤이 풀리거나 취소될 때까지 기다린다. 멈춰 있던 초를 돌려준다(대기 타이머에서 뺄 값)."""
    t = time.monotonic()
    while _AUTO.get("paused") and not _AUTO.get("cancel"):
        time.sleep(0.2)
    return time.monotonic() - t


@_jr_traced("auto_hold", ev="gate")
def _auto_hold(label):
    """이동 명령 직전 게이트. 멈춤이면 풀릴 때까지 기다린다. 계속해도 되면 True, 멈춘 채 취소면 False.
    False 를 받은 자리는 **그 자리의 기존 취소 처리와 똑같이** 끝낸다(새 분기를 만들지 않는다)."""
    if not _AUTO.get("paused"):
        return True
    _log("AUTO", f"⏸ 멈춤 — [{label}] 이동 명령을 내지 않고 기다린다")
    waited = _auto_pause_wait()
    if _AUTO.get("cancel"):
        _log("AUTO", f"⏹ 멈춘 채 취소 — [{label}] ({waited:.0f}s)")
        return False
    _log("AUTO", f"▶ 재개 — [{label}] ({waited:.0f}s 멈춤)")
    return True


# 도착 '정지' 판정의 yaw 임계 — 폴링(0.3s) 사이 yaw 변화가 이보다 작아야 멈춘 것으로 본다.
# 🔴 2026-11-18 — **아래 _ARRIVE_YAW_STILL_DEG 도 지금은 도달 불가다.** 사유는
#   _ARRIVE_YAW_TOL_DEG 위 주석과 같다(check_yaw 호출처 0개, 83c7b3d).
# 2026-09-11 A2(verifier 재현): 예전엔 xy 만 봐서 RotateToGoal 제자리 회전 중에 '도착'이 났다
# (xy 도착 1.75초 뒤 yaw 129.5° / 목표 83.3° — 46° 남은 채 제어권 이양).
# 1° 인 근거:
#   · AMCL 은 update_min_a 0.1 rad(5.73°) 를 돌아야 pose 를 낸다(nav2_params_human.yaml) —
#     회전 중에 보이는 yaw 변화는 한 번에 ≥5.7° 이고, 멈춰 있으면 pose 가 안 나와 변화는 0 이다.
#     그 사이에 걸리는 값이 없으므로 1° 는 잡음에 흔들리지 않고 회전은 놓치지 않는다.
#   · 회전 상한 max_vel_theta 0.4 rad/s = 22.9°/s → 폴링 한 번에 최대 6.9°.
# 한계: 마지막 5.7° 미만의 회전은 AMCL 이 pose 를 내지 않아 이 판정으로 안 보인다
#   (yaw_goal_tolerance 0.05 rad = 2.9°). 제어권을 넘기는 자리는 _nav_release_wheels 가 바퀴
#   명령(cmd_vel)으로 한 번 더 막는다.
_ARRIVE_YAW_STILL_DEG = 1.0

# 🔴🔴 2026-11-18 — **이 아래 판정은 지금 아무도 안 부른다(도달 불가).**
#   `check_yaw=True` 를 넘기던 유일한 호출처가 ② 문앞이었는데, 그 구간이
#   Nav2 에서 좌표 안무로 돌아갔다(83c7b3d). 지금 `_auto_wait_arrival` 호출
#   4곳 중 `check_yaw` 를 켜는 곳은 **0개**다 — `grep -n "check_yaw" main.py` 로 확인할 것.
#   **지우지 않는 이유**: ② 를 Nav2 로 되돌릴 수 있고, 아래 근거(2026-10-07 실측)는
#   그때 다시 필요하다. 다만 **살아 있는 줄 알고 튜닝하지 마라** — 값을 바꿔도
#   지금은 아무 동작도 안 바뀐다. 죽은 가드는 없는 가드보다 나쁘다.
#   되살리려면: `_auto_wait_arrival(..., check_yaw=True)` 로 부르는 호출처가 필요하다.
# 도착 '방향' 판정 — 목표 방위와의 **절대 오차** 허용폭(°). 위 _ARRIVE_YAW_STILL_DEG 와
# 🔴 **역할이 다르다**: 저건 "폴링 간 yaw 변화율"(멈췄나), 이건 "목표 대비 방위 오차"(맞게 섰나).
# 한 상수가 두 역할을 겸하면 한쪽 근거로 튜닝할 때 다른 쪽이 조용히 따라 움직인다 — 이 저장소가
# 이미 겪은 사고라 일부러 상수를 나눴다.
#
# 왜 필요한가 (2026-10-07 ② 실측): 우리 게이트의 '도착'은 **xy 10cm + 정지**뿐이고 **방향을 아예
# 안 봤다.** nav2 의 도착은 xy 3cm + yaw 2.9° 다. 문턱이 안 맞아서 nav2 가 마지막 정렬을 끝내기
# 전에 "도착"이 떴고, 그 선언이 _nav_release_wheels → _cmd_quiet_wait(1.0, 10.0) 의 10초 타이머를
# 걸어 /cancel 로 **마지막 정렬을 끊었다**(확증: latency_ms=11135.6, 13:22:32.988+10.0=43.0 ↔
# nav 로그 13:22:43.066 "Client requested to cancel". 그 순간 d=1.7cm, 남은 회전 41.1°).
# 즉 "거짓 도착"이 아니라 **방향을 안 봐서 생긴 통과**였다(4.3cm 통과는 tol 0.1 대로 설계대로다).
#
# 10° 인 근거:
#   · 임계 근거는 **② 종료 후 잔여**(= nav2 가 정렬을 끝낸 뒤의 값. 아래 "② 문앞 Nav2 도착" 로그는
#     `_nav_release_wheels` **뒤**에 찍힌다). 전 코퍼스 **n=5**:
#         −1.4 / −0.7 / +1.3 / +1.5 / **+35.3°**  → 수렴한 nav2 는 **±1.5° 에 모인다**, 이상치 1건.
#   · ⚠ **게이트 통과 시점**의 방위 오차는 이것과 **전혀 다르다**(전 코퍼스 6건:
#         +31.3 / −0.7 / −69.8 / +62.9 / +68.2 / −158.7°).
#     그 시점은 **아직 도는 중**이라 임계 근거가 **될 수 없다**. 🔴 두 수치를 섞지 마라 —
#     섞어 읽으면 "게이트는 평소 ±1.5° 에 뜬다"로 오해해 임계를 더 조이게 되는데,
#     실제 게이트는 **±70° 에서도 떴다.**
#   · 하한(이보다 빡빡하면 영구 교착): nav2 `yaw_goal_tolerance` 0.05rad=**2.9°**(nav2 가 만족해서
#     멈춘 지점) + AMCL `update_min_a` 0.1rad=**5.73°**(그만큼 안 돌면 pose 를 재발행하지 않아
#     우리가 보는 yaw 가 그만큼 묵을 수 있다) = 8.63° → **10°**.
#
# "조이면 ② 가 실패로 끝나는 것 아닌가"에 대한 실측 반증(2026-10-07, 취소 직전 5초):
#   오차 94.8 → 80.8 → 66.4 → 47.6 → 41.1 → 35.3° — **단조 수렴**이다.
#   ⚠ 단 **등속이 아니라 감속 중**이다(구간별 −14.0 / −14.4 / −18.8 / −6.5 / −5.8 °/s —
#   마지막 두 구간이 절반 이하). `RotateToGoal.slowing_factor: 10.0` 때문에 목표에 가까울수록
#   느려진다. 그래서 35.3° → 10° 소요는 평균(12.0°/s)으로 보면 2.1초, 마지막 순간값(~5.8°/s)으로
#   보면 4.4초다 — **자료가 지지하는 범위는 "2~5초"** 이고 한 숫자로 박으면 낙관이 된다.
#   어느 쪽이든 ② 예산(_FRONT_ARRIVE_SEC)이 **28초** 남아 있었다.
#   → 이 조건이 있었다면 그날은 실패가 아니라 **몇 초 뒤 정상 통과**였다.
#   (취소 직후 :45~:49 는 방위 118.6°=오차 +35.3° 에서 완전 정지 — **우리가 끊은 것**이지 로봇이 못 한 게 아니다.)
#
# 🔴 **미해결(이 수정의 범위 밖)**: 같은 주행 13:22:19 에 DWB 가 오차 최소(+29°)인 지점에서
#   **반대로 틀었다.** 원인 미확정이다 — abort 는 4초 뒤라 원인이 아니다. 가르려면
#   `FollowPath.publish_evaluation: true` + `/cmd_vel` 기록이 필요하다. **이번 수정은 그걸 안
#   고친다** — nav2 를 끝까지 돌게 두는 것까지가 이번 몫이고, 그래도 수렴 못 하면 위 ② 실패
#   경로로 **솔직하게 실패한다**(사람 확인 게이트). 원인 추측은 여기 적지 않는다.
# ⚠ 한계: pose 가 더 오래 묵으면(그날 게이트 기록 `pose_age_s` 1.7s) 이 여유를 넘는 지연 오차가
#   생길 수 있다. 신선도 검사는 이번에 **안 넣었다** — 진짜로 멈추면 AMCL 이 조용해지는 것이
#   정상이라(`_jr_pose` 독스트링) 신선도를 요구하면 반대 방향 교착이 된다. **다만 `pose_age_s` 는
#   이미 이 게이트에 기록되고 있다 — 다음에 이 문제를 다룰 레버는 그 값이다.**
_ARRIVE_YAW_TOL_DEG = 10.0

# ── Nav2 완료 신호 (`/tmp/navigation_active`) ───────────────────────────────────
# navigation_client.py 가 이미 쓰고 있는데 **대시보드가 한 번도 읽지 않았다**(grep 0건).
#   102 goto 시작 → "1" · 382 SUCCEEDED → "0" · 399 _nav_failed → "0" · 429 cleanup → "0"
#   STATUS_CANCELED → 조기 return, **안 쓴다**(재계획 취소가 완료로 안 보인다)
# 즉 Nav2 자신의 판정(xy 3cm + yaw 2.9°)이 파일로 나와 있는데, 우리는 그걸 무시하고
# **pose 를 폴링해 "멈춘 것 같으면 도착"** 이라고 추정해 왔다. 그게 "Nav2 완료보다 중앙값
# 9.3초 먼저 도착 선언" 의 뿌리다.
#
# 🔴 **이 설계의 안전성을 통째로 보증하는 한 줄:**
#    **신호는 도착을 `늦출 수만` 있고, `앞당기지 못한다`.**
#    못 쓸 상태면(파일 없음·"1" 안 뜸·읽기 실패) 조용히 레거시(near+stopped)로 돌아간다.
#    그래서 **최악이 오늘과 같다** — 신호 때문에 새로 끊기는 경로가 생기지 않는다.
#
# 추가대기 25초의 근거 (전수 22구간 = 승차 14 + ② 8, N = nav 종료 − 레거시 게이트 발화):
#   · N>0 은 15/22. 중앙값 8.1s · 90퍼센타일 13.9s · **최댓값 21.5s**
#   · 분류(두 세션 교차확인, 같은 분할·다른 이름):
#       17 자력 succeeded + 4 우리가 끊음 + 1 런스톱(succeeded 끝내 없음)
#     = 17 succeeded + 5 canceled
#   · N 을 다 쓰고 버리는 건 **1/22 = 4.5%**(그 1건은 세션 한가운데 런스톱 — 여정이 이미
#     끝난 상황이라 N 을 버려도 잃는 게 없다). 반대로 **4건(18%)은 더 기다렸으면 됐다**.
#   🔴 **아래 두 수치는 기준점이 다르다. 섞어 읽지 마라.**
#       · `goto 기준` 41.7~59.3초 — `/goto` 발행부터 우리가 끊은 시각까지. 타임아웃
#         (승차지점 ≥200s)이 한참 남아 있었다는 뜻이다.
#       · `게이트 기준` 10.1 / 17.3 / 20.5초 — **레거시 게이트가 뜬 뒤** 끊기까지. 위 N 과
#         같은 기준이고, **추가대기 25초가 비교해야 하는 양은 이쪽**이다.
#     섞으면 "25초로는 41.7초짜리를 못 건진다"로 잘못 읽는다 — 41.7 은 goto 기준이라
#     추가대기와 비교할 양이 아니다.
# 🔴 **21.5 는 상한이 아니라 하한이다** — 22건 중 5건이 `Goal canceled` 이고 그 취소는
#    **전부 우리가 한 것**이라 Nav2 가 얼마나 더 필요했는지 **측정된 적이 없다.** 새 게이트는
#    그 5건을 안 끊으므로 실제 N 은 21.5 를 넘을 수 있다. **25.0 은 잠정값이고, 실기 1~2회 뒤
#    분포를 다시 뽑아 재조정하는 것을 전제로 한다.**
_NAV_DONE_EXTRA_WAIT_S = 25.0
# `/goto` 를 쓴 뒤 "1" 이 뜨기를 기다리는 상한. `_write` 는 **stdin 에 썼다**까지만 보장하고
# interface 는 별 프로세스라 수백 ms~수 초가 뜬다. 이 안에 "1" 을 못 보면 신호를 **안 쓴다**
# — `/goto` 가 interface 에서 조용히 버려지는 알려진 경우(장소를 모름)가 있고, 그때 "1" 을
# 계속 기다리면 오늘보다 나빠지기 때문이다.
_NAV_SIGNAL_WAIT_S = 5.0
_NAV_ACTIVE_FILE = "/tmp/navigation_active"
# ── 이 변경이 약속하는 것과, 약속하지 않는 것 ──────────────────────────────────
# 약속: **Nav2 가 끝내기 전에 우리가 끊는 일이 없어진다**(최대 위 추가대기까지). 그 이상은 없다.
# ⚠ "우리가 끊었던 4건이 구해진다"고 쓰지 마라 — 그 4건은 **취소돼서 완료 시각이 없고**, 얼마나
#   더 필요했는지 모른다. 구해지는 건 "남은 시간 ≤ 추가대기" 인 건뿐이고 그게 4건 중 몇인지는
#   이 자료로 못 가른다(두 세션이 독립으로 같은 한계를 짚었다).
# ⚠ **ALIGN 의 횡보정 부족은 이 변경이 안 고친다** — odom 실측(n=18) 전달률 0.37, 명령 1.5cm
#   미만은 **0.00**(최소 유효명령 1.2cm), 실질 예산 15cm → 약 8cm. 그건 별건이다.
#
# ── 기록: 같은 함정을 네 번 밟았다(사람 아니라 사건으로 남긴다) ────────────────
# ① 2026-10-06 ② 상수 주석에 **"게이트 통과 시점 값은 임계 근거가 될 수 없다 — 두 수치를 섞지
#    마라"** 고 적어 놓고, **다음 날** 승차지점 설계에서 **같은 게이트 시점 값**을 임계 근거로 다시
#    썼다. 그대로 켰으면 멀쩡한 주행 5건을 끊었다. **경고가 쓰여 있어도 안 막혔다.**
# ② 같은 날, 이 호출처 타임아웃을 90초로 줄이자고 제안했다. 관측 **최대값이 109.3초**였고
#    **그 값을 직접 뽑아 보고까지 한 뒤였는데** 중앙값 32초만 보고 "여유 있다"고 썼다.
#    제안대로 했으면 그 주행이 끊겼다.
# → 교훈은 "조심하라"가 아니다(그건 ① 에 이미 쓰여 있었고 못 막았다). 구체적으로:
#    · **상한을 정할 땐 중앙값이 아니라 최대값을 본다.**
#    · **내 손에 있는 수치가 내가 본 수치는 아니다.**
# → 근본 원인은 개인 부주의보다 **이 코드베이스가 수치의 측정 시점을 숨기는 구조**에 가깝다:
#    같은 "방향 오차"가 **게이트 시점 · 제어권 이양 시점 · ② 종료 후** 셋인데 **이름이 하나다.**
#    그래서 섞인다. 그래서 이번 설계는 **우리가 방위를 재지 않는다** — 재는 주체를 Nav2 하나로
#    줄이는 쪽이 이름을 늘리는 것보다 낫다.

# `[NAV] 목표 실패 …` 를 마지막으로 본 시각(monotonic). `_nav_failed`(navigation_client.py:399)
# 가 찍는 줄이고, NavigationClient 는 **interface 프로세스 안**에서 돌므로 그 stdout 이
# `_capture(iface, "IFACE")` 로 이미 대시보드에 들어온다 — 신호를 새로 만들 필요가 없었다.
# 왜 필요한가: `"0"` 은 **성공·실패·cleanup 셋 다**라 그것만으로는 성공을 못 가린다.
# ABORTED 뒤 우연히 목표 10cm 안이면 yaw 보장이 사라지는데, DWB abort 는 실제로 관측됐다.
_nav_fail_seen = 0.0

# 직전 `_auto_wait_arrival` 이 **추가대기를 다 쓰고도 Nav2 완료를 못 보고 통과했는가.**
# 왜 전역인가: 호출처가 이 사실을 알아야 하는데 그 함수의 반환형(bool)을 바꾸면 호출처 4곳을
#   전부 건드려야 한다. 한 곳만 읽으므로 전역이 싸다.
# 🔴 왜 **화면에 보여주는가**: 사용자가 로봇 옆에 서서 '다음'을 직접 누른다. 블랙박스에만 남기면
#   **그 사람은 영영 모른다** — `도착 ✅` 를 보고 누르는데 실제로는 Nav2 가 못 끝낸 상태인 것,
#   그게 이 저장소가 뿌리로 적어 둔 **"B. 실패가 사용자에 전달 안 됨"** 의 바로 그 모양이다.
#   게다가 **추가대기를 다 쓰는 구간이 곧 방향이 제일 나빴던 구간**이다(실측 Δyaw −41.1° · −29.6°)
#   — ⚠ 가 뜨는 순간이 사람이 제일 눈여겨봐야 할 순간이다.
# ⚠ **매 호출 시작에서 False 로 초기화한다** — 이전 주행 값이 새면 안 된다. 바로 아래
#   `navigation_active` 의 "묵은 0" 이 같은 유형의 함정이었다.
_last_arrival_fell_back = False


# 도착 대기 상한을 거리로 만든다(2026-09-23). 예전엔 200초 고정이었고, 짧은 다리(승차지점
# 8.6m·문앞)만 돌려 봐서 안 드러났다. 하차지점(−48.232, 4.932) → 123호(0.497, −30.454)는
# 직선 **60.2m** 이고, 오늘 실측 속도(8.6m / 31.9s ≈ 0.27m/s)로도 223초다 — 복도 경로는 직선보다
# 길다. **정상 주행이 시간초과로 '도착 실패'가 된다.** 느슨하게 푸는 방향이라 물리 위험은 없다.
_ARRIVE_MIN_SEC  = 200      # 지금까지의 고정값 — 하한으로 남긴다(짧은 다리는 그대로다)
# 거리를 **못 잰 경우**의 상한. 예전에는 여기서도 200초로 떨어졌는데, 그건 거꾸로다 —
# 측위가 흔들려 거리를 못 재는 바로 그 상황에서 상한이 가장 짧아져, 60.2m 하차지점→123호가
# 460초(0.15m/s + 준비 60초)를 필요로 하는데 200초에 끊긴다. **멀쩡한 주행이 '도착 실패'가
# 되고, 이제 그 실패 경로는 Nav2 목표까지 취소한다**(아래 목적지 주행). 거짓 실패의 대가가
# 커졌으므로 거리 미상일 때는 넉넉한 쪽으로 간다.
# 600 인 근거: 알려진 가장 긴 다리 60.2m 가 위 식으로 461초다. 복도 경로는 직선보다 기니
# 그 위로 약 30% 여유를 둔 값이다. (여정은 사람이 지켜보는 중이고 '멈춤'·'취소'가 언제든
# 듣는다 — 길게 잡아서 잃는 것은 **이미 멈춘 여정의 실패 선언이 늦어지는 것**뿐이다.
# 그 대가는 받아들인다. 짧게 잡아서 잃는 것은 멀쩡한 주행이다.)
_ARRIVE_UNKNOWN_SEC = 600
_ARRIVE_SLOW_MPS = 0.15     # 실측 0.27 의 절반. 복도 우회·감속·회전 여유를 이 반값으로 흡수한다
_ARRIVE_PAD_SEC  = 60       # 출발 전 준비·마지막 정렬 몫


def _nav_active_read():
    """`/tmp/navigation_active` → (내용, mtime). 못 읽으면 (None, None).

    mtime 까지 돌려주는 이유: 내용만 보면 **이전 주행이 남긴 "0"** 을 우리 것으로 읽는다.
    🔴 단 **묵은 "0" 을 실제로 막아주는 것은 mtime 이 아니라 "1 을 먼저 본다"는 순서
    규칙**이다(실행 검증: mtime 조건만 남기고 순서 규칙을 빼면 묵은 "0" 이 통과한다).
    mtime 은 보조 가드다 — 호출부에서 **벽시계(time.time) 기준**으로 비교해야 한다.
    monotonic 과 섞으면 항상 참인 죽은 조건이 된다(2026-10-08 에 실제로 그랬다)."""
    try:
        return (Path(_NAV_ACTIVE_FILE).read_text().strip(),
                os.path.getmtime(_NAV_ACTIVE_FILE))
    except Exception:
        return (None, None)


def _auto_wait_arrival(name, tol=0.10, settle=1.0, timeout=None, check_yaw=False,
                       wait_nav_done=False):
    """name 지점 '정밀 도착'까지 대기. nav이 5cm로 서므로, 여기선 목표 tol(기본 10cm)
    이내에서 로봇이 settle초간 '멈춰있으면'(=nav 완료 = 정밀 도착) True.
    - 단순히 tol 이내를 지나가는 중인 것과 구분하려고 '정지'까지 확인 (jitter 여유로 10cm).
    - nav 정밀도(5cm)와 일관: 로봇은 ≤5cm에 서고, 오케스트레이터는 그 정지를 감지해 진행.
    cancel/timeout이면 False.

    timeout=None(호출부가 안 넘긴 경우)이면 **지금 위치에서 목표까지의 직선 거리**로 만든다.
    (2026-11-18: timeout 을 명시하던 유일한 호출부가 ② 문앞이었고 그 구간이 안무로
     돌아갔다 — 지금은 모든 호출이 거리 기반 자동 계산을 쓴다.)

    check_yaw=True 면 **목표 방위까지** 본다(_ARRIVE_YAW_TOL_DEG, 위 상수 주석에 근거).
    🔴 2026-11-18 — **지금 이 인자를 True 로 넘기는 호출처가 없다.** 유일한 사용처였던
       ② 문앞이 좌표 안무로 돌아갔다(83c7b3d). 아래 설명은 그때 근거로 남겨 둔 것이고,
       현재 모든 호출은 check_yaw=False 경로만 탄다.
    🔴 기본값이 False 인 이유 — 이 함수의 호출처는 4곳이고 성격이 갈린다:
       · 2026-10-07 **당시** 켜는 곳은 **② 문앞 한 곳뿐**이었다(사용자가 눈으로 본 그 증상 자리).
       · `엘리베이터 탑승지점` 도 좌표에 방위가 있지만 **이번엔 켜지 않는다** — 그 호출처는
         실패 시 `_nav_release_wheels` 를 타지 않고 바로 return 해서 **Nav2 목표가 살아 있다.**
         방향 검사를 켜면 그 경로를 처음으로 실패 가능하게 만든다. 그건 별건으로 올렸다.
       · 목적지(방)는 **좌표에 방위가 아예 없어서**(아래 z 존재검사) 켜도 저절로 건너뛴다.
    ※ **방위가 없는 목표는 yaw 항을 통째로 건너뛴다(통과 쪽으로).** 이 가드가 존재하는 이유는
      분모에 있다 — `config/location.yaml` **143곳 중 z·w 가 둘 다 있는 건 3곳뿐**이고
      (엘베 탑승지점 168.4° / 문앞 83.3° / 하차지점 75.3°) **나머지 140곳은 방향이 아예 없다**
      (`w: 1.0` 만 있고 z 없음).
      🔴 그래서 `p.get("z") or 0.0` 같은 **기본값 채우기는 절대 금지**다 — 140곳이 "목표 방위 0°"
      라는, 없는 값이 아니라 **틀린 값**을 갖게 된다. z 와 w **둘 다** 있는지로 가른다.
      🔴 그리고 이 건너뛰기가 없으면, 나중에 누가 `check_yaw` 를 다른 호출처에 켜는 순간
      **방 도착이 전부 타임아웃 → 그 뒤 `/cancel`** 이 된다(140/143). 켤 때 이 분모를 먼저 볼 것.

    wait_nav_done=True 면 레거시 조건(near+stopped)이 충족돼도 **Nav2 가 끝났다는 신호**
    (`/tmp/navigation_active` → "0")를 최대 `_NAV_DONE_EXTRA_WAIT_S` 만큼 더 기다린다.
    우리가 방위를 직접 재는 `check_yaw` 와 **역할이 다르다** — 이쪽은 **Nav2 의 판정을 읽기만**
    한다(Nav2 가 SUCCEEDED 면 이미 xy 3cm + yaw 2.9° 를 만족한 것이다). 둘을 같은 호출처에
    같이 켜지 마라 — 어느 쪽이 효과였는지 못 가른다.
    ⚠ **② 문앞이 이 신호가 필요 없다는 뜻은 아니다.** ② 8구간 중 **4건이 N>0**
      (5.6 / 6.6 / 9.4 / 10.1초)으로 거기도 **레거시 게이트가 Nav2 보다 먼저 뜬다.**
      이번에 승차지점만 켠 것은 **효과를 가르기 위한 것**이고, "② 는 괜찮더라"가
      아니다. 승차지점 실기 결과를 본 뒤 ② 로 넓히는 것이 다음 순서다.
    🔴 **신호는 도착을 늦출 수만 있고 앞당기지 못한다.** 신호가 못 쓸 상태면 조용히 레거시로
    돌아가고, 추가대기를 다 써도 **끊지 않고 통과시킨다**(사후에 가려지도록 기록만 남긴다).
    그래서 **최악이 오늘과 같다.**"""
    p = _loc(name)
    d_line = None
    if p is not None and timeout is None:
        _rx, _ry = _robot_pose["x"], _robot_pose["y"]
        if _rx is not None and _ry is not None:
            try:
                d_line = round(_math_auto.hypot(float(p["x"]) - float(_rx),
                                                float(p["y"]) - float(_ry)), 2)
                timeout = max(_ARRIVE_MIN_SEC,
                              int(d_line / _ARRIVE_SLOW_MPS) + _ARRIVE_PAD_SEC)
            except Exception:
                d_line = None
    if timeout is None:
        # 거리를 못 쟀다(측위를 한 번도 못 읽었거나 좌표가 이상하다). `_robot_pose` 는
        # **마지막으로 알던 값을 들고 있으므로**, 여기까지 왔다는 건 추정할 포즈 자체가
        # 없다는 뜻이다 — 더 나은 추정이 없다. 그래서 상한은 넉넉한 쪽으로 간다(위 주석).
        timeout = _ARRIVE_UNKNOWN_SEC
    if not p:
        _jr_gate_arrival(name, None, None, None, None, tol, timeout, "no_loc", False,
                         d_line=d_line)
        return False
    tx, ty = p.get("x"), p.get("y")
    # 목표 방위(°). 🔴 키 **존재**로 가른다(위 독스트링) — 없으면 None 이고 방향 검사를 건너뛴다.
    tgt_yaw = None
    if check_yaw and isinstance(p, dict) and p.get("z") is not None and p.get("w") is not None:
        try:
            tgt_yaw = _math_auto.degrees(2.0 * _math_auto.atan2(float(p["z"]), float(p["w"])))
        except (TypeError, ValueError):
            tgt_yaw = None       # 좌표가 이상하면 방향 검사를 포기한다(기존 동작 유지)
    if check_yaw and tgt_yaw is None:
        _log("AUTO", f"'{name}' 좌표에 방위(z/w)가 없다 — 도착 방향 검사 건너뜀")
    # Nav2 완료 신호 상태. `sig_t0` = 이 함수에 들어온 시각(= `/goto` 직후). "1" 을 **이 시각
    # 이후 mtime 으로** 본 뒤에야 "0" 을 기다린다 — 그래야 **이전 주행이 남긴 "0"** 을 우리 것으로
    # 읽지 않는다(mtime 만 보면 직전 주행이 우리 goto 직후 끝나며 쓴 "0" 에 즉시 속는다).
    # 🔴 "1 을 먼저 본다"는 조건은 **빼면 안 된다.** mtime 검사만으로는 묵은 "0" 을 못 막는다 —
    #    직전 주행이 우리 goto **직후**에 끝나며 쓴 "0" 은 mtime 도 우리 goto 보다 뒤라 통과한다.
    #    이건 추론이 아니라 **스텁 실행으로 확인한 것**이다(묵은 "0" 을 현재 mtime 으로 준 경우에도
    #    "1" 선행 조건이 잡아냈다). "mtime 만 보면 되잖아"로 되돌리지 마라.
    global _last_arrival_fell_back
    _last_arrival_fell_back = False     # 매 호출 초기화 — 이전 주행 값이 새면 안 된다
    sig_t0 = time.monotonic()
    # 🔴 mtime 은 **epoch**(time.time 기준)이고 sig_t0 은 **부팅 기준**(monotonic)이다.
    #    섞어 비교하면 ~70만 배 차이라 **항상 참 = 죽은 조건**이 된다(2026-10-08 실측 1.79e9 vs
    #    2.6e3). 그래서 mtime 비교용 벽시계 기준을 따로 둔다. 타임아웃·경과는 monotonic 그대로.
    sig_t0_wall = time.time()
    sig_seen_1 = None       # "1"(mtime ≥ sig_t0_wall)을 본 시각(monotonic). None = 아직 못 봄
    sig_seen_1_wall = None  # 그 "1" 의 mtime(epoch) — "0" 이 그보다 뒤인지 보는 기준
    sig_usable = bool(wait_nav_done)
    nav_fail_at_start = _nav_fail_seen
    legacy_ok_since = None  # 레거시 조건이 처음 충족된 시각(= 추가대기 시작점)
    nav_done = False
    fell_back = False
    _jr("set_goal", name, p)
    t0 = time.monotonic()
    stable_since = None
    last = None
    yaw_still = None      # 기록 전용(C4 증명). 판정에는 쓰지 않는다 — 아래 stopped 식은 그대로다.
    yaw_err = None        # 목표 방위와의 오차(°). 🔴 이쪽은 **판정에 쓴다**(aligned). 루프 전에
                          #    None 으로 둬야 첫 폴링 전 취소/재개 분기가 이름을 못 찾는 일이 없다.
    while time.monotonic() - t0 < timeout:
        if _AUTO["cancel"]:
            _jr_gate_arrival(name, tx, ty, t0, stable_since, tol, timeout, "cancel", False,
                             yaw_still=yaw_still, yaw_err=yaw_err, d_line=d_line)
            return False
        if _AUTO.get("paused"):
            # 멈춤(S1): 멈춘 시간은 시간초과에서 뺀다. 정지가 Nav2 목표를 취소했으므로 풀리면
            # 목표를 다시 낸다(interface 는 /cancel 로 LOCKED 지만 _handle_goto 는 상태를 안 본다).
            # 정지 판정(stable_since·last)은 처음부터 다시 잰다.
            t0 += _auto_pause_wait()
            stable_since, last = None, None
            yaw_still = None                      # 기준이 사라졌으니 기록값도 비운다
            yaw_err = None                        # 방위 오차도 다시 잰다
            if _AUTO["cancel"]:
                continue                  # 위 취소 분기가 기록하고 끝낸다
            if not _nav_params_restore_normal(f"재개 /goto {name}"):
                _log("AUTO", f"🚨 재개 — Nav2 파라미터를 평소값으로 되돌리지 못해 '{name}' 목표를 "
                             "다시 내지 않는다")
                _jr_gate_arrival(name, tx, ty, t0, stable_since, tol, timeout,
                                 "resume_params_fail", False, yaw_still=yaw_still,
                                 yaw_err=yaw_err, d_line=d_line)
                return False
            _write("iface", f"/goto {name}")
            _log("AUTO", f"▶ 재개 — '{name}' 주행 목표를 다시 냈다")
            # 🔴 목표를 **다시 냈으니** 신호 추적도 처음부터다. 안 그러면: 멈춤이 이전
            #    목표를 취소하며 cleanup 이 "0" 을 쓰고, 재개 goto 가 조용히 버려지면 그 **묵은
            #    "0"** 을 새 목표의 완료로 읽는다(sig_seen_1 이 이미 세워져 있어서).
            #    앞당기지는 않지만(near/stopped 는 그대로 요구) 보호장치가 조용히 사라진다.
            sig_t0 = time.monotonic()
            sig_t0_wall = time.time()
            sig_seen_1 = None
            sig_seen_1_wall = None
            nav_done = False
            continue
        rx, ry, ryaw = _robot_pose["x"], _robot_pose["y"], _robot_pose["yaw_deg"]
        d = _dist_to(tx, ty)
        # 🔵 기록 전용(U8) — 아래 stopped 가 쓰는 것과 **같은 값**을 따로 담기만 한다. 판정에는
        #    쓰지 않는다(stopped 식 자체는 f2973cb 그대로다).
        #    이게 없으면 C4(도착에 yaw 도 본다)를 블랙박스로 증명할 수 없다: 게이트에 남는 건
        #    d_last·settled_s·elapsed_s 뿐이라 "yaw 가 멎어서 통과했다"가 기록에 없었다.
        # 🔴 2026-10-07: 판정에 **`aligned` 한 항이 추가됐다**(아래). `near`·`stopped` 는 여전히
        #    f2973cb 그대로이고 한 글자도 안 바뀌었지만, **"도착 판정이 통째로 안 바뀌었다"는 더는
        #    사실이 아니다** — 예전 주석이 그렇게 적혀 있었고, 그대로 두면 다음 사람이 안 바뀐
        #    코드로 믿는다. 새 항도 같은 이유로 게이트에 기록한다(yaw_err_deg·yaw_tol_deg·aligned).
        yaw_still = (abs((ryaw - last[2] + 180.0) % 360.0 - 180.0)
                     if (last is not None and ryaw is not None and last[2] is not None) else None)
        near    = (d is not None and d <= tol)
        # 정지 = 폴링 간 xy 2cm 미만 **그리고** yaw _ARRIVE_YAW_STILL_DEG 미만(A2 — 위 상수 주석)
        stopped = (last is not None and rx is not None
                   and _math_auto.hypot(rx - last[0], ry - last[1]) < 0.02
                   and ryaw is not None and last[2] is not None
                   and abs((ryaw - last[2] + 180.0) % 360.0 - 180.0) < _ARRIVE_YAW_STILL_DEG)
        # 방향 = 목표 방위와의 절대 오차. 목표에 방위가 없으면(tgt_yaw None) 항상 True =
        # 예전과 똑같이 동작한다. ryaw 가 None 이면 위 stopped 가 이미 False 라 여기서 막을 일이
        # 없다 — 즉 이 항이 도착을 막는 유일한 길은 **방위가 실제로 어긋났을 때**뿐이다.
        yaw_err = (((ryaw - tgt_yaw + 180.0) % 360.0 - 180.0)
                   if (tgt_yaw is not None and ryaw is not None) else None)
        aligned = (yaw_err is None) or (abs(yaw_err) <= _ARRIVE_YAW_TOL_DEG)
        # ── Nav2 완료 신호 추적 (켜져 있을 때만) ──────────────────────────────
        if sig_usable:
            _txt, _mt = _nav_active_read()
            if _txt is None:
                # 🔴 2026-10-12 수정 — 종전에는 **첫 읽기에서 파일이 없으면 영구 포기**했다.
                #   그런데 `/tmp` 는 재부팅으로 비워지고, 파일은 interface 가 첫 `/goto` 를
                #   **받아서 처리한 뒤**에야 생긴다. 우리는 `_write` 직후에 읽으므로 항상
                #   그보다 빠르다 → **재부팅 후 첫 여정은 신호가 100% 죽는다.**
                #   (2026-10-12 12:50 실측: 12:43 부팅 → 12:50:21 goto → "못 읽는다" 로
                #    영구 포기 → 파일은 12:53:43 에 생겼다.)
                #   그래서 "파일 없음" 을 "1 아직 못 봄" 과 **같게** 다룬다 — 상한까지 기다린다.
                if time.monotonic() - sig_t0 >= _NAV_SIGNAL_WAIT_S:
                    sig_usable = False
                    _log("AUTO", f"{_NAV_SIGNAL_WAIT_S:.0f}초 안에 {_NAV_ACTIVE_FILE} 가 "
                                 "안 생겼다 — Nav2 완료 신호 없이 진행(기존 판정)")
            elif sig_seen_1 is None:
                if _txt == "1" and _mt is not None and _mt >= sig_t0_wall - 1.0:
                    sig_seen_1 = time.monotonic()
                    sig_seen_1_wall = _mt
                elif time.monotonic() - sig_t0 >= _NAV_SIGNAL_WAIT_S:
                    # `/goto` 가 interface 에서 조용히 버려졌을 수 있다(장소를 모름).
                    # 계속 기다리면 오늘보다 나빠지므로 신호를 포기한다.
                    sig_usable = False
                    _log("AUTO", f"{_NAV_SIGNAL_WAIT_S:.0f}초 안에 Nav2 주행 시작 신호를 못 봤다 "
                                 "— 완료 신호 없이 진행(기존 판정)")
            elif (not nav_done and _txt == "0" and _mt is not None
                  and sig_seen_1_wall is not None and _mt >= sig_seen_1_wall - 1.0):
                # `"0"` 은 성공·실패·cleanup 셋 다다. 실패는 `[NAV] 목표 실패` 로 가른다 —
                # 실패를 '완료'로 치면 ABORTED 뒤 우연히 10cm 안일 때 yaw 보장이 사라진다.
                if _nav_fail_seen > nav_fail_at_start:
                    pass          # 실패한 목표 — 완료로 인정하지 않는다(추가대기를 다 쓴다)
                else:
                    nav_done = True
        if near and stopped and aligned:
            if stable_since is None:
                stable_since = time.monotonic()
            elif time.monotonic() - stable_since >= settle:
                # 레거시 조건 충족. 신호를 쓸 수 있으면 "0" 을 최대 _NAV_DONE_EXTRA_WAIT_S 만큼
                # 더 기다린다 — **늦출 수만 있고 앞당기지 못한다.**
                if sig_usable and not nav_done:
                    if legacy_ok_since is None:
                        legacy_ok_since = time.monotonic()
                    waited = time.monotonic() - legacy_ok_since
                    if waited < _NAV_DONE_EXTRA_WAIT_S:
                        time.sleep(0.3)
                        continue          # 아직 기다린다(last 갱신도 건너뛴다 — 기준 유지)
                    # 🔴 다 썼어도 **끊지 않는다.** 끊으면 과거 5/22 에서 여정이 멈추고 사용자가
                    #    서는데, 그 순간 로봇은 제 위치에 있고 방향만 덜 맞은 상태라 물리 위험이
                    #    아니다. "늦출 수만 있고 앞당기지 못한다"는 **최악이 오늘과 같아야** 한다는
                    #    뜻이고, 끊으면 그 규칙이 깨진다.
                    #    ⚠ 다만 **이 구간이 방향이 제일 나빴던 구간**이다(실측: 추가대기를 다 쓴
                    #    구간의 Δyaw −41.1° · −29.6°). 그래서 조용히 통과시키지 않고 **사후에
                    #    가려지도록** 기록·문구를 다르게 남긴다. 이 숫자가 쌓이면 그때 실패로
                    #    올릴지 결정한다 — 지금 끊으면 **근거 없이 여정을 멈추는 것**이다.
                    fell_back = True
                    # 🔴 전역에도 세운다. 호출부가 문구를 갈라 쓰는 유일한 통로다
                    #    (반환형을 bool 로 유지하려고 전역을 쓴다). 2026-10-08: 지역변수만
                    #    세워서 **대시보드 문구가 영구히 안 뜨는** 상태였다 — 기록은 남는데
                    #    현장에서 사람 눈에는 안 보였다(= 뿌리 B. 실패가 사용자에 전달 안 됨).
                    _last_arrival_fell_back = True
                    _log("AUTO", f"⚠ '{name}' — Nav2 완료 신호를 {_NAV_DONE_EXTRA_WAIT_S:.0f}초 "
                                 "기다렸지만 안 왔다. 기존 판정으로 진행한다(방향이 덜 맞을 수 있다)")
                _jr_gate_arrival(name, tx, ty, t0, stable_since, tol, timeout, "arrived", True,
                                 yaw_still=yaw_still, yaw_err=yaw_err, d_line=d_line,
                                 nav_done=nav_done, fell_back=fell_back,
                                 extra_waited_s=(None if legacy_ok_since is None else
                                                 round(time.monotonic() - legacy_ok_since, 1)))
                return True      # 목표 이내 + settle초 정지 = 정밀 도착 확정
        else:
            stable_since = None
            legacy_ok_since = None        # 조건이 깨졌으면 추가대기도 처음부터
        if rx is not None:
            last = (rx, ry, ryaw)
        time.sleep(0.3)
    _jr_gate_arrival(name, tx, ty, t0, stable_since, tol, timeout, "timeout", False,
                     yaw_still=yaw_still, yaw_err=yaw_err, d_line=d_line)
    return False

# 자동정렬 실패 뒤 확인 대기에서 "사람이 뭘 해야 하는지 모른 채" 서 있는 시간의 상한.
# 2026-09-23 실기: ⑤ 에서 elev_wait_ready 가 45.3s 만에 실패한 뒤에도 같은 문구로 **2분 19초**
# 더 기다렸다(1회차는 2분 40초). 여정을 끊지는 않는다 — 사람이 정렬하는 중일 수 있다. 문구만 바꾼다.
_ALIGN_NUDGE_SEC = 60.0
# 🔴 2026-11-12 — ⑤ 층선택 정렬 실패 뒤의 대기(초). 다른 단계의 900초와 **다르게** 둔다.
#   여기는 시각장애인이 로봇을 잡고 **캐빈 안에 서 있는** 자리다. 15분을 기다리는 것은
#   대기가 아니라 갇힌 것이다. 2분이면 패널을 더듬어 누르기엔 충분하고, 못 누르면 그만큼
#   빨리 '나가는' 쪽(_auto_exit_cabin_unmoved)으로 넘어간다. (사용자 결정 2026-11-12)
#   같은 값을 2단계의 문열림 확인 대기에도 쓴다 — 2분 동안 층 버튼을 눌러 줄 사람이
#   없었으면 문열림을 눌러 줄 사람도 없다. 두 상한을 따로 둘 근거가 없다.
AUTO_SELF_PRESS_SEC = 120.0
# 🔴 이 문자열은 **트리거**다. 아래 _auto_wait_confirm 이 `_ALIGN_FAIL_MARK in msg` 로
#   "정렬 실패로 열린 대기인가" 를 가린다. 그래서 실패 문구와 이 마크를 **같은 상수로
#   묶는다** — 2026-11-05 에 실패 문구를 `🚨 정렬 3회 실패 …` 로 바꾸면서 종전 트리거
#   `"자동정렬 실패"` 가 더는 안 맞게 됐고, 그러면 60초 넛지가 **조용히 영구 사망**한다.
#   (죽은 가드는 없는 가드보다 나쁘다 — 주석이 있다는 이유로 믿게 되기 때문이다.)
_ALIGN_FAIL_MARK = "정렬 실패"
# 🔴 2026-11-12 — 이 문구가 ⑤ 의 "직접 눌러 주세요" 를 **덮어쓴다**(60초에 _AUTO["msg"]
#   를 갈아끼운다). 종전에는 조종 패드만 적혀 있어서, 사용자가 할 수 있는 조치가 화면에서
#   사라졌다 — 사용자 지적("왜 엘베앱 조종 패드로 맞춰야 해? 시각장애인을 위한 건데")
#   그대로다. 그래서 사람이 직접 누르는 쪽을 **먼저** 적는다.
#   ⚠ ①(복도 호출)과 ⑤(캐빈 층선택)이 **같은 문구를 공유**한다. 그래서 "2분 뒤 자동으로
#     나갑니다" 처럼 ⑤ 에만 해당하는 말은 넣지 않는다 — ① 에서는 거짓이 된다.
_ALIGN_NUDGE_MSG = ("⚠ 정렬 실패 후 60초 경과 — 사람이 버튼을 직접 누르고 '다음', "
                    "또는 엘베앱 조종 패드로 맞춘 뒤 '다음'. "
                    "안 되면 '✖ 취소' (씬 변경 금지)")


@_jr_traced("auto_wait_confirm", post=_jr_cancel_post)
def _auto_wait_confirm(timeout=900, auto_ok=False):
    """블로커 단계 — 사용자 '다음 확인' 대기. /auto_confirm이 waiting=False로 풀어줌.

    auto_ok=True 이고 **자동 넘김 토글**(_AUTO["auto_advance"])이 켜져 있으면 기다리지 않는다.
    🔴 `auto_ok` 는 **호출부가** 정한다 — 여기서 문구를 보고 추측하지 않는다.
       "센서가 성공을 확인한 뒤의 확인"만 True 다. 실패·시간초과 뒤의 확인은
       **사람이 눈으로 보라고 멈춘 것**이라 토글과 무관하게 항상 기다린다.
       (③ 문열림이 90초 안에 감지 안 됐을 때 자동으로 넘기면 **닫힌 문으로 전진한다.**)
    🔴 그리고 "이동중 → ⑥ 하차"는 **호출부에서 auto_ok 를 아예 안 준다** —
       엘리베이터가 목적 층에 섰는지는 **귀로 판단**하고, 층 감지는 지도 전환 뒤 null 이
       되어 믿을 수 없다. 거기서 잘못 넘기면 **엉뚱한 층에서 내린다.**
    """
    if auto_ok and _AUTO.get("auto_advance") and not _AUTO.get("cancel"):
        _log("AUTO", f"▶▶ 자동 넘김 — [{_AUTO.get('step','')}] (토글 ON)")
        _jr("human", "auto_advance", step=_AUTO.get("step"), auto=True)
        with _auto_lock:
            _AUTO["waiting"] = False
        return True
    t0 = time.monotonic()
    nudged = False
    while time.monotonic() - t0 < timeout:
        if _AUTO["cancel"]:
            return False
        if _AUTO.get("paused"):
            t0 += _auto_pause_wait()        # 멈춤(S1) 동안은 시간초과를 세지 않는다
            continue
        # 정렬 실패로 열린 대기(①⑤)만 60초 뒤 문구를 바꾼다. 멈춰 있던 시간은 위에서 t0 에
        # 더해지므로 세지 않는다. 여정은 계속 기다린다(기존 900초 상한 그대로).
        if not nudged and (time.monotonic() - t0) >= _ALIGN_NUDGE_SEC \
                and _ALIGN_FAIL_MARK in (_AUTO.get("msg") or ""):
            nudged = True
            with _auto_lock:
                _AUTO["msg"] = _ALIGN_NUDGE_MSG      # waiting 은 건드리지 않는다
            _log("AUTO", _ALIGN_NUDGE_MSG)
            _jr("ev", "notify", text=_ALIGN_NUDGE_MSG, voice=False, stow_hint=False)
        with _auto_lock:
            if _AUTO.get("force"):
                # 안무가 막 끝난 순간에 강제 버튼이 눌린 경우. 여기서 소비하지 않으면
                # 그 신호가 다음 씬의 대기를 건너뛴다 — 반드시 여기서 털어낸다.
                _AUTO["force"] = False
                _AUTO["waiting"] = False
                return True
            if not _AUTO["waiting"]:
                return True
        time.sleep(0.2)
    return False

@_jr_traced("elev_post", cap=2000)   # 응답 본문 — /select·/press 거부 사유 문자열이 여기 있다
def _elev_post(path, payload=None, timeout=20):
    """엘베앱(5000) POST — 응답 JSON(dict) 또는 None."""
    try:
        import urllib.request
        r = urllib.request.urlopen(urllib.request.Request(
            f"http://localhost:5000{path}",
            data=json.dumps(payload or {}).encode(),
            headers={"Content-Type": "application/json"}, method="POST"), timeout=timeout)
        return json.loads(r.read().decode() or "{}")
    except Exception as e:
        _log("AUTO", f"엘베 {path} 실패: {e}")
        return None

@app.route("/snapshot", methods=["POST"])
def snapshot_route():
    """VLM 매핑용 스냅샷 — 저장은 전부 엘베앱(5000)이 함(원본 프레임을 이미 갖고 있음).
    대시보드는 게이트(이동 중 거부) + 엘베앱이 모르는 대시보드 쪽 컨텍스트만 실어 전달."""
    if (time.monotonic() - _last_move_cmd) <= 1.0:
        return jsonify(ok=False, error="이동 중에는 스냅샷 불가"), 409
    if not _elev_app_running():
        return jsonify(ok=False, error="엘베앱 실행 필요"), 409
    data = request.json or {}
    payload = {
        "label": (data.get("label") or "").strip(),
        "floor": _current_floor,
        "battery": dict(_battery),
        "amcl_pose": dict(_robot_pose) if _robot_pose.get("x") is not None else None,
        "dash_time": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    result = _elev_post("/snapshot", payload, timeout=10)
    if result is None:
        return jsonify(ok=False, error="엘베앱 응답 없음"), 502
    return jsonify(result)

def _manual_arm_gate():
    """팔 수동조작 공통 관문. 막을 이유가 있으면 (사유, HTTP코드), 없으면 None.

    셋 다여야 실제로 움직인다: 엘베앱이 떠 있고, 제어권 리스를 쥐고 있고,
    자동 여정 중이 아니다. 하나라도 아니면 눌러도 아무 일이 안 일어나는데,
    화면이 그걸 안 알려주면 "슬라이더가 고장났다"로 읽힌다 — 조용히 안 되는
    조작기를 하나 더 만드는 셈이라 사유를 그대로 돌려준다.
    자동 여정 중인지는 대시보드만 아는 사실이라 여기서 막는다(엘베앱은 모른다)."""
    if _AUTO.get("active"):
        return "자동 여정 중 — 여정을 멈춘 뒤 조작하세요", 409
    if not _elev_app_running():
        return "엘베앱 꺼짐 — 엘리베이터 앱을 먼저 켜세요", 409
    if not _elev_lease_held:
        return "제어권 없음 — 대시보드에서 제어권을 부여하세요", 403
    return None


@app.route("/manual_lift", methods=["POST"])
def manual_lift():
    """팔 높이 수동 조정 프록시 — 실제 이동·범위 제한은 엘베앱 /lift가 한다."""
    blocked = _manual_arm_gate()
    if blocked:
        return jsonify(ok=False, error=blocked[0]), blocked[1]
    result = _elev_post("/lift", {"lift": (request.json or {}).get("lift")}, timeout=5)
    if result is None:
        return jsonify(ok=False, error="엘베앱 응답 없음"), 502
    return jsonify(result)


@app.route("/manual_arm_ext", methods=["POST"])
def manual_arm_ext():
    """팔 뻗기 수동 조정 프록시 — 1회 이동 상한·안전범위는 엘베앱 /arm_ext가
    강제한다(현재값을 아는 쪽이 거기다). 여기서 다시 자르지 않는다."""
    blocked = _manual_arm_gate()
    if blocked:
        return jsonify(ok=False, error=blocked[0]), blocked[1]
    result = _elev_post("/arm_ext", {"arm_ext": (request.json or {}).get("arm_ext")}, timeout=5)
    if result is None:
        return jsonify(ok=False, error="엘베앱 응답 없음"), 502
    return jsonify(result)


@app.route("/manual_arm_state")
def manual_arm_state():
    """팔 컨트롤 활성 여부 + 이유 + 현재 관절값 — UI가 비활성 사유를 그대로
    보여주고, 슬라이더를 실제 위치에 맞추는 데 쓴다. 값은 엘베앱이 재는 것을
    그대로 옮길 뿐이고 여기서 판정하지 않는다(못 물으면 None)."""
    blocked = _manual_arm_gate()
    lift = arm_ext = None
    if _elev_app_running():
        st = _elev_status(timeout=1.0)
        if st:
            lift, arm_ext = st.get("lift"), st.get("arm_ext")
    return jsonify(ok=True, enabled=(blocked is None),
                   reason=("" if blocked is None else blocked[0]),
                   lift=lift, arm_ext=arm_ext)


# ── Nav2 파라미터 '평소값' 복원 — 복원을 '해제 시점'이 아니라 '사용 시점'에 보장 ──
# 엘베 구간에서 Nav2 파라미터를 바꿨다가 되돌리는 설계(B안)를 넣게 되면, try/finally 는
# 1겹도 못 된다(SIGKILL·전원·예외 중 예외). 그래서 **복도 주행이 시작되는 자리**에서
# 무조건 평소값을 확인한다. 해제 경로의 성공을 전혀 가정하지 않는다.
#   1겹: nav2 yaml 을 고치지 않는다 → Nav2 재시작이 곧 자가복구다. 이 전제가 깨지면
#        1겹이 사라지므로, 엘베값을 yaml 에 넣는 변경은 하지 말 것.
#   2겹: 여기 — /goto 직전. 복도 주행은 /goto 로만 일어난다(호출처 4곳).
#   3겹: 준비상태 폴러의 주기 확인 (아직 없음 — B안 때 추가).
# ※ 지금(2026-09-09, C안 1주차)은 파라미터를 **하나도 바꾸지 않는다.** 이 함수는 그때
#   무해한 no-op 이고, 나중에 누가 엘베값을 넣었을 때 유일한 방어선이 된다.
# ※ 복원 실패의 결과는 "로봇이 사람을 치는 것"이 아니라 "로봇이 안 가는 것"이다 —
#   footprint 가 작아지면 footprint_clearing_enabled 가 동반자를 못 지워서 동반자가
#   장애물이 되고 로봇이 멈춘다. 물리 위험이 아니라 기능 고장이라 fail-open 으로 둔다.
# ※ 값은 yaml 에서 읽는다(하드코딩하지 않는다) — _EXIT_TARGET_CM 처럼 상수로 박으면
#   나중에 yaml 을 튜닝했을 때 조용히 되돌려 버린다. 같은 함정을 또 밟지 않는다.
_NAV2_PARAMS_YAML = Path("/home/hello-robot/ament_ws/src/stretch_ros2/stretch_nav2/"
                         "config/nav2_params_human.yaml")
_NAV2_PAD_NODE  = "/local_costmap/local_costmap"
_NAV2_PAD_PARAM = "footprint_padding"

# 🔴 2026-11-13: 조회가 한 번 미끄러진 것으로 여정을 끊지 않는다.
#   실기 기록 — 하차·지도전환까지 다 성공한 여정이 마지막 안전검사에서 거부됐다.
#     13:11:08  param_get rc=0  0.08  (1170ms)
#     13:14:09  param_get rc=0  0.08  (3581ms)
#     13:16:48  param_get rc=1  "Node not found"  → 주행 거부
#   그런데 그 노드는 죽은 적이 없다(직후 확인: lifecycle active, footprint_padding
#   = 0.08 평소값). 고칠 것이 없는데 못 읽어서 못 간 것이다. 바로 1초 전에 엘베앱을
#   종료해 ROS 노드 한 무더기가 그래프에서 빠지는 중이었고, 성공한 호출조차 3581ms
#   가 걸릴 만큼 탐색이 느렸다 — 즉 **판정 수단**이 미끄러진 것이다.
#   거부(fail-closed)는 그대로 둔다. 거부하기 전에 몇 번 더 묻는 것만 바꾼다.
_NAV_PARAM_TRY       = 3     # 회 — 읽기·쓰기 각각의 시도 상한
_NAV_PARAM_RETRY_SEC = 1.0   # 초 — 시도 사이 간격(그래프가 가라앉을 시간)


def _nav_normal_padding():
    """nav2 yaml 이 말하는 local costmap footprint_padding. 못 읽으면 None."""
    try:
        import yaml as _yaml
        d = _yaml.safe_load(_NAV2_PARAMS_YAML.read_text("utf-8")) or {}
        v = ((d.get("local_costmap") or {}).get("local_costmap") or {}) \
            .get("ros__parameters", {}).get(_NAV2_PAD_PARAM)
        return float(v) if v is not None else None
    except Exception as e:
        _log("NAV2", f"파라미터 yaml 읽기 실패 — 평소값 확인 생략 ({e!r})")
        return None


def _nav_param_get(node, name):
    """ros2 param get 한 번. 값(float) 또는 None(모른다). 예외를 던지지 않는다.

    ※ 2026-09-09 실측: nav2 실행 중이면 **데몬이 있어도 즉시 응답한다**(읽기 3/3,
      local 0.08 / global 0.01). 오히려 `ros2 param get --no-daemon` 쪽이
      /global_costmap/global_costmap 을 "Node not found" 로 놓쳤다(같은 노드를
      ros2 node list 는 보여준다). 그래서 여기서는 데몬 경로를 그대로 쓴다.
    """
    return _nav_param_get_detail(node, name)[0]


def _nav_param_get_detail(node, name):
    """_nav_param_get 과 같은 ros2 param get 한 번 — (값 float | None, 못 읽은 사유 | None).
    사유가 화면에 필요한 곳(주행 속도 슬라이더의 '?' 툴팁)용이다. 판정·블랙박스 기록은 같다."""
    _jt0 = time.monotonic()
    try:
        r = subprocess.run(["ros2", "param", "get", node, name],
                           capture_output=True, timeout=5, text=True)
        _jr("gate", "param_get", inputs={"node": node, "name": name}, rc=r.returncode,
            stdout_head=(r.stdout or "")[:160], stderr_head=(r.stderr or "")[:200],
            latency_ms=round((time.monotonic() - _jt0) * 1000))
        if r.returncode != 0:
            return None, ((r.stderr or r.stdout or "").strip()[:160] or f"rc={r.returncode}")
        return float((r.stdout or "").rsplit(":", 1)[-1].strip()), None
    except Exception as _je:
        _jr("gate", "param_get", inputs={"node": node, "name": name}, exc=repr(_je),
            latency_ms=round((time.monotonic() - _jt0) * 1000))
        return None, repr(_je)


def _ensure_navigation_mode(why: str = "") -> bool:
    """stretch_driver 를 navigation 모드로 되돌린다. 주행 직전과 자동 전환 때 부른다.

    🔴 이걸 안 하면 Nav2 가 멀쩡히 경로를 내는데 드라이버가 속도 명령을 **전부 거부**한다
    (`must be in navigation mode`). 화면·로그상 '주행 중' 인데 바퀴만 안 도는 실패라
    눈으로도 못 가린다. 2026-10-14 에 그 상태로 4분을 돌았다.

    이미 navigation 모드여도 호출은 안전하다(드라이버가 그대로 성공을 돌려준다).
    실패해도 주행을 막지는 않는다 — 막으면 서비스가 느릴 때 출발 자체가 죽는다.
    대신 로그에 남겨 '왜 안 움직이나' 를 즉시 가릴 수 있게 한다."""
    cl = _nav_mode_client
    if cl is None:
        return False
    try:
        if not cl.wait_for_service(timeout_sec=1.0):
            _log("MAIN", f"⚠ navigation 모드 전환 서비스 없음{(' — ' + why) if why else ''}")
            return False
        fut = cl.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        if not fut.done():
            _log("MAIN", f"⚠ navigation 모드 전환 무응답{(' — ' + why) if why else ''}")
            return False
        res = fut.result()
        ok = bool(res and res.success)
        if not ok:
            _log("MAIN", f"⚠ navigation 모드 전환 실패: {getattr(res, 'message', '?')}")
        return ok
    except Exception as e:
        _log("MAIN", f"⚠ navigation 모드 전환 예외: {e!r}")
        return False


@_jr_traced("nav_params_restore_normal", ev="gate")
def _nav_params_restore_normal(why=""):
    """/goto 직전 호출. **반환: 주행해도 되는가(bool).** False 면 호출부가 거부해야 한다.

    **읽어서 다를 때만 쓴다.** 같은 값을 매번 쓰면 살아 있는 코스트맵에 불필요한
    footprint 갱신을 넣는 셈이고, 이 함수는 사람을 태운 여정의 주행 직전에 돈다.
    정상 상태(= 아무도 안 바꿨을 때)의 라이브 쓰기는 **0 회**다.

    🔴 읽기 실패를 '같다'로 넘기지 않는다. 읽기 실패는 "모른다"이지 "정상"이 아니다.
       모르면 쓴다. 쓰기까지 실패하면 **주행을 거부한다** — 반환값을 안 보고 이동으로
       진행하는 것이 이 프로젝트의 뿌리 A(실패·취소 시 안전복귀 실패)다.
    """
    want = _nav_normal_padding()
    if want is None:
        # 목표값을 모르면 쓸 수도 없다. 다만 이 빌드는 엘베 구간에서 파라미터를
        # 하나도 바꾸지 않으므로(2026-09-09 C안) 되돌릴 것도 없다 — 경고만 하고
        # 주행은 허용한다.
        # 🔴 엘베용 파라미터 전환을 넣는 날, 이 분기는 **거부**로 바뀌어야 한다.
        #    그때 이 주석을 지우지 말고 고쳐라.
        _log("NAV2", "🚨 nav2 파라미터 yaml 을 못 읽어 평소값을 확인하지 못했다 — "
                     "이 빌드는 엘베 파라미터를 바꾸지 않으므로 주행은 계속한다"
                     + (f" [{why}]" if why else ""))
        return True
    cur, _rd_try = None, 0
    while _rd_try < _NAV_PARAM_TRY:
        _rd_try += 1
        cur = _nav_param_get(_NAV2_PAD_NODE, _NAV2_PAD_PARAM)
        if cur is not None:
            break
        if _rd_try < _NAV_PARAM_TRY:
            _log("NAV2", f"⚠ {_NAV2_PAD_NODE} {_NAV2_PAD_PARAM} 조회 실패 "
                         f"{_rd_try}/{_NAV_PARAM_TRY} — {_NAV_PARAM_RETRY_SEC:.0f}초 뒤 "
                         "다시 묻는다(그래프 탐색이 미끄러질 수 있다)"
                         + (f" [{why}]" if why else ""))
            time.sleep(_NAV_PARAM_RETRY_SEC)
    _jr("gate", "nav_padding_read", why=why, want=want, cur=cur, tries=_rd_try)
    if cur is not None and abs(cur - want) <= 1e-6:
        return True                 # 평소값이다 — 아무것도 쓰지 않는다(정상 경로)
    unknown = (cur is None)
    _log("NAV2", (f"⚠ {_NAV2_PAD_NODE} {_NAV2_PAD_PARAM} 조회 실패 — '모른다'이므로 "
                  f"평소값 {want} 을 그대로 쓴다" if unknown else
                  f"🚨 {_NAV2_PAD_PARAM} 이 평소값과 다름 {cur} → {want} 복원 시도 "
                  "— 엘베값이 복도로 새어 나온 것이다. 원인을 찾아라")
                 + (f" [{why}]" if why else ""))
    ok, err, _wr_try = False, "", 0
    while _wr_try < _NAV_PARAM_TRY:
        _wr_try += 1
        try:
            w = subprocess.run(["ros2", "param", "set", _NAV2_PAD_NODE, _NAV2_PAD_PARAM,
                                str(want)], capture_output=True, timeout=5, text=True)
            ok = (w.returncode == 0)
            err = (w.stderr or w.stdout or "").strip()[:120]
        except Exception as e:
            ok, err = False, repr(e)
        if ok:
            break
        if _wr_try < _NAV_PARAM_TRY:
            _log("NAV2", f"⚠ {_NAV2_PAD_PARAM} 재설정 실패 {_wr_try}/{_NAV_PARAM_TRY} "
                         f"({err}) — {_NAV_PARAM_RETRY_SEC:.0f}초 뒤 다시 시도한다"
                         + (f" [{why}]" if why else ""))
            time.sleep(_NAV_PARAM_RETRY_SEC)
    _jr("gate", "nav_padding_write", why=why, want=want, cur=cur, ok=ok, err=err,
        tries=_wr_try)
    if ok:
        _log("NAV2", f"{_NAV2_PAD_PARAM} = {want} 재설정 성공"
                     + (f" [{why}]" if why else ""))
        return True
    _log("NAV2", f"🚨 {_NAV2_PAD_PARAM} 재설정 {_wr_try}회 모두 실패 → 주행 거부. {err}"
                 + (f" [{why}]" if why else ""))
    return False


@_jr_traced("auto_scene_step")
def _auto_scene_step(label, n, busy_msg, noanmu_msg, phase):
    """씬 n 을 '잠금 → 실행 → 완료 대기 → 결과와 함께 개방' 순서로 돌린다.

    왜 이 순서인가: 기존에는 _auto_set(wait=True) 가 _elev_scene() **앞**에 있었다.
    그래서 로봇이 도는 동안 '다음' 버튼이 살아 있었고, 사람이 그때 누르면 회전
    중인데도 다음 씬으로 넘어갔다(②③④ 전부). 잠그고 → 돌리고 → 끝난 뒤 결과와
    함께 연다. (2026-09-08 사용자 승인 ③안: 이동 중 잠금 + 별도 강제 버튼)

    반환: (계속할까, 사유, 결과dict)
    미달이어도 시퀀스를 중단시키지 않는다 — 사람이 화면을 보고 판단한다. 여기서
    하는 일은 '사실대로 띄우고 사람이 누를 때까지 기다리는 것'까지다.
    """
    with _auto_lock:
        _AUTO["force"] = False        # 이전 단계에서 남았을 리 없지만 확실히 턴다
    _auto_set(label, busy_msg, wait=False, phase=phase)      # ← 여기서 '다음'이 잠긴다
    if not _auto_hold(label):
        return False, "cancel", None                         # 아래 cancel 분기와 같은 반환
    sent, seq = _elev_scene(n)
    if not sent:
        _auto_set(label, f"⚠ 엘베앱에 {label} 전송 실패 — 확인 후 '다음'",
                  wait=True, phase=phase)
        return _auto_wait_confirm(), "post", None
    why, res = _elev_wait_scene_done(n, seq)
    txt = _scene_res_txt(res)
    tail = f" — {txt}" if txt else ""
    # 미달일 때는 사유까지 보여야 한다 — "미달"인지 "좌표 거부 → 하드코딩 폴백"인지가
    # 사람이 다음을 누를지 말지 가르는 정보다.
    why_txt = (res or {}).get("reason") or ""
    fail_tail = " — " + " · ".join(x for x in (why_txt, txt) if x) if (why_txt or txt) else ""
    msg = {
        "done":    f"{label} 완료 ✅{tail} · '다음'",
        "fail":    f"{label} ⚠ 미달{fail_tail} · 확인 후 '다음'",
        "timeout": f"⚠ {label} 안무가 안 끝남(시간초과) — 엘베UI 확인 후 '다음'",
        "noapp":   f"⚠ 엘베앱 응답 없음({label}) — 확인 후 '다음'",
        "noanmu":  noanmu_msg,
        "forced":  f"⏭ 강제로 넘어감 — {label} 미완료 상태로 진행",
    }.get(why, f"{label} — {why}{tail} · 확인 후 '다음'")
    if why == "cancel":
        return False, why, res
    if why == "forced":
        # 강제 = 확인 절차까지 건너뛴다. 여기서 다시 wait=True 로 열면 방금 누른
        # 사람에게 한 번 더 누르라고 요구하는 셈이라 버튼의 의미가 없어진다.
        _auto_set(label, msg, wait=False, phase=phase)
        return True, why, res
    _auto_set(label, msg, wait=True, phase=phase)             # ← 여기서 '다음'이 열린다
    # 센서가 "씬 완료"를 확인한 뒤의 확인 — 토글이 켜져 있으면 자동으로 넘어간다.
    return _auto_wait_confirm(auto_ok=True), why, res


def _elev_status(timeout=3):
    """엘베앱 상태(/status) 조회 — dict 또는 None. ready=정렬완료, door_open 등 포함.

    블랙박스: 이미 받은 응답을 버리지 않고 넘길 뿐이다(새 호출 0). 여정 중이 아니면 레코더가
    캐시만 갱신하고 적지 않는다."""
    try:
        import urllib.request
        r = urllib.request.urlopen("http://localhost:5000/status", timeout=timeout)
        st = json.loads(r.read().decode() or "{}")
    except Exception as _je:
        _jr("elev_status", None, _je, _jr_caller())
        return None
    _jr("elev_status", st, None, _jr_caller())
    return st

# 이 아래면 '팔이 접혔다'로 본다. 수납 목표는 0.000m 이고(엘베 이동자세·_stow_arm 둘 다
# wrist_extension=0), 5cm 는 정지 오차·관절 잡음을 덮는 여유다. 2026-09-30 사고값은
# 0.372m 라 어떤 합리적 문턱으로도 걸린다 — 문턱을 다투는 문제가 아니었다.
_ARM_STOWED_M = 0.05

def _elev_arm_stowed():
    """팔이 접혔나를 **재서** 판정. (안전한가, 사유) 반환.

    🔴 fail-closed — 못 물었거나(None) 키가 없으면 "안전"이라고 하지 않는다. 이 함수가
       막으려는 사고가 바로 **재지 않은 값을 안전으로 읽은 것**이다(2026-09-30 ② 문앞
       Nav2 주행 23초를 팔 37cm 뻗은 채로 달렸다. arm_safe 는 True 였다).
    ⚠ 한계 — 이 값은 엘베앱이 /joint_states 에서 받아 둔 **마지막 값**이고, /status 응답에는
      그것을 언제 쟀는지가 없다. 엘베앱의 joint_states 구독이 끊기면 옛값이 그대로 온다.
      즉 '틀린 값'은 걸러도 '낡은 값'은 못 거른다. 대시보드가 /joint_states 를 직접 구독하면
      닫히는 구멍이다(이번 범위 밖 — FINDINGS 로 넘긴다).
    """
    st = _elev_status()
    if st is None:
        return False, "엘베앱 상태를 못 받았다 — 팔 위치를 확인할 수 없다"
    v = st.get("arm_ext")
    if v is None:
        return False, "엘베앱이 팔 위치(arm_ext)를 주지 않는다 — 확인할 수 없다"
    try:
        v = float(v)
    except (TypeError, ValueError):
        return False, f"팔 위치를 숫자로 읽을 수 없다 (arm_ext={v!r})"
    if v > _ARM_STOWED_M:
        return False, (f"팔이 {v*100:.1f}cm 뻗어 있다 "
                       f"(수납 기준 {_ARM_STOWED_M*100:.0f}cm)")
    return True, f"팔 수납 확인 {v*100:.1f}cm (실측)"

# 팔이 접히기를 기다리는 상한. `_elev_scene` 의 응답은 "명령을 받았다"까지이고 **관절
# 이동 완료가 아니다** — 2026-09-30 ② 가 그걸 몰라 명령 직후에 잰 값으로 거부했다:
#   17:53:05.670 [SCENE] 이동 자세 — 그리퍼 닫고→팔 수납   ← 여기서 응답이 돌아왔고
#   17:53:06.989 -> wrist_extension=0.000                  ← 명령은 그 1.3초 **뒤에** 나갔다
#   17:53:07.0xx 🚨 팔 수납 미확인 — 42.3cm. ② 주행 거부   ← 움직일 시간을 안 줬다
# 실측 소요(2026-09-04 성공 사례, 같은 "이동 자세" 경로):
#   14:12:11.995 수납 명령 → 14:12:16.271 ext 0.00 = 0.45m 를 4.3초(약 0.105 m/s).
#   그 앞에 그리퍼를 먼저 닫는 1.3초가 더 붙는다(14:12:10.697 [SCENE] → 11.995 명령).
# 합이 ≈5.6초이므로 12초는 그 2배 남짓이다. 넉넉한 쪽으로 잡는 이유: 이 상한을 넘기면
# 여정이 멈추고 사람이 개입해야 하는데, 팔이 느리게 접히는 중인 것과 안 접히는 것을
# 가르는 비용이 서로 다르다(전자를 틀리면 멀쩡한 여정을 끊는다).
_ARM_STOW_WAIT_SEC = 12.0

def _elev_wait_arm_stowed(timeout=_ARM_STOW_WAIT_SEC, on_progress=None):
    """팔이 접힐 때까지 폴링(0.3s)하고 판정. `_elev_arm_stowed` 와 같은 (안전한가, 사유).

    🔴 fail-closed 는 그대로다 — 상한까지 기다려도 안 접혔으면 "안전"이라고 하지 않는다.
       기다리는 것은 **판정을 미루는 것**이지 완화하는 것이 아니다. 못 물었거나(None)
       키가 없는 경우도 `_elev_arm_stowed` 가 하던 대로 '안전 아님'으로 남는다.
    🔴 취소를 존중한다(`_auto_sleep`) — 사람이 멈추라고 한 뒤에 계속 기다리면 안 된다.
       취소로 끝나면 **사유를 None 으로** 돌려준다. 호출부가 거부 통보(사람에게 알리고
       '오류' 단계로 가는 경로)와 취소를 가를 수 있어야 하기 때문이다. 취소는 사람이 이미
       아는 일이라 통보가 필요 없다 — `_auto_hold` 가 False 를 돌려줄 때와 같은 자리다.
    on_progress(경과초, 마지막사유) — 화면 문구 갱신용. 새 상태값을 만들지 않는다.
    """
    t0 = time.monotonic()
    last_note = None            # 직전에 띄운 문구 — 같으면 다시 쓰지 않는다
    ok, why = _elev_arm_stowed()
    while not ok:
        if _AUTO.get("paused"):
            # 멈춘 시간은 시간초과에서 뺀다 — `_elev_wait_press_done`·`_auto_wait_arrival` 과
            # 같은 모양이다. 🔴 이게 없으면 멈춤이 상한을 태우고 "팔이 42.3cm" 로 끊어서
            # **멈춘 게 원인인데 팔을 범인으로 적는다.** 그리고 뻗은 팔을 본 사용자가
            # 멈추는 순간이 정확히 이 창이다.
            t0 += _auto_pause_wait()
            continue
        el = time.monotonic() - t0
        if el >= timeout:
            # 사유에 "얼마나 기다렸는지"를 같이 싣는다 — 로그만 보고 "안 기다렸다"와
            # "기다렸는데 안 됐다"를 가를 수 있어야 한다(이번 사고가 그 구분이었다).
            # 설정값(timeout)이 아니라 **실제 기다린 시간**을 적는다. 폴링이 밀리거나
            # /status 가 느리면 둘이 벌어지는데, 사고 조사에 쓸모 있는 쪽은 실측이다.
            return False, f"{el:.1f}초 기다렸는데 여전히 {why}"
        # 🔴 문구가 **바뀔 때만** 갱신한다. `_auto_set` 은 호출마다 `_jr("step",…)` + `_log`
        #    를 둘 다 하므로, 0.3초마다 부르면 정상 수납(5.6초)에 ≈18건·타임아웃에 ≈40건이
        #    쌓인다. 9/30 런 전체가 177건이었다 — 한 지시자가 런의 10~23% 를 차지한다.
        #    같은 사고를 규명한 도구를 그 사고의 수정이 둔하게 만들면 안 된다.
        #    🔴 "문구가 바뀔 때만"으로는 **안 걸린다** — 수납 중에는 arm_ext 가 폴링마다
        #    달라서(0.423→0.41→0.39…) why 가 매번 새 문자열이다. 그래서 **초 단위로만**
        #    끊는다: 정상 수납(5.6초) ≤6건, 타임아웃(12초) ≤12건.
        if on_progress is not None:
            sec = int(el)
            if sec != last_note:
                last_note = sec
                on_progress(el, why)
        if not _auto_sleep(0.3):
            return False, None          # 취소 — 호출부의 기존 취소 처리로 넘긴다
        ok, why = _elev_arm_stowed()
    return True, why

@_jr_traced("elev_scene")
def _elev_scene(n, move=True):
    """엘베앱 씬 n 트리거(자세 전환·자동안무). **(전송성공, run_seq)** 반환.

    run_seq 는 이번 안무의 실행번호다. _elev_wait_scene_done 에 그대로 넘기면 '내가
    시킨 그 회차'의 결과만 인정하므로, 낡은 회차 결과를 자기 것으로 오독하는 일이
    없다. 자동 안무가 없는 씬(SCENE_MOVES 에 없는 ①③⑤)은 None 이다.
    ※ 반환을 bool 하나로 두면 '전송 실패'와 '안무 없음'을 못 가른다. 그래서 튜플이다.
    자세 전송이 블로킹(~10s)이라 여유 타임아웃."""
    # 현재 층을 같이 보낸다 — 엘베앱이 승강장 버튼 높이를 층별로 고르는 데 쓴다.
    # 엘베앱은 층을 스스로 알 길이 없다. 이 값의 신뢰도는 이미 여정 전체가 의존하는
    # 것과 같다(상/하행 버튼 선택 `up = int(dest_floor) > int(_current_floor)`, 지도 전환).
    # move=False → 단계 표시·누적 리셋·자세 전환만. 자동 안무는 띄우지 않는다
    # (다른 주체가 이미 그 자리로 데려다 놨을 때. 예: ② 를 Nav2 로 가는 경로).
    # floor_confirmed 를 같이 보낸다 — 층 값만 보내면 받는 쪽이 "부팅 초기값 5"와
    # "사람이 고른 5"를 구분할 수 없다.
    r = _elev_post("/scene", {"n": int(n), "floor": _current_floor,
                              "floor_confirmed": _floor_confirmed, "move": bool(move)},
                   timeout=20)
    if r is None:
        return False, None
    return True, r.get("run_seq")

@_jr_traced("elev_select")
def _elev_select(text):
    """버튼 자동 선택(POST /select). 호출=^(상)/s(하), 층=번호. 성공 시 True."""
    r = _elev_post("/select", {"text": str(text)}, timeout=5)
    return bool(r and r.get("ok", True))

@_jr_traced("elev_press")
def _elev_press():
    """누르기 실행(POST /press). (성공여부, 사유) 반환.

    사유를 버리면 "왜 거부됐는지"가 여기서 끊긴다 — 거부 대부분은 고장이 아니라
    "지금은 안 된다"라서, 사유를 봐야 기다릴 일인지 멈출 일인지 가른다.
    사유는 응답이 없을 때 None."""
    r = _elev_post("/press", {}, timeout=15)
    return bool(r and r.get("ok")), (r or {}).get("error")

# ── 정렬은 "실패" 로 끝내지 않는다 ─────────────────────────────────────────────
# 🔴 2026-11-05 사용자: "수동 정렬하라는 거 자체가 말이 안 되지. 음성 안내가 있어봤자
#   뭐해. 어떻게든 정렬을 해야지." 맞는 지적이다 — 종전 실패 문구
#   `⚠ 자동정렬 실패 — 엘베UI서 수동 정렬 후 '다음'` 은 **눈 보이는 운영자용**이고
#   이 로봇의 사용자는 화면을 못 본다. 실패를 알리는 것은 해결이 아니다.
#   (그래서 여기에 음성 안내를 붙이지 않는다 — 사용자 지시다.)
# 🔴 그리고 그날 실패는 "불가능" 이 아니라 "**예산이 먼저 떨어졌다**" 였다:
#     325호 ⑤ — ex -120 → +79 → -46 → **-18px** 로 수렴 중이었고 허용은 ±8px 였다.
#       10px 모자랐는데 누적 15.4cm 로 X정렬 예산(15cm)이 소진됐다.
#   즉 다시 시도하면 된다. 그리고 재시도 수단은 **이미 있다** — 엘베앱의
#   `POST /select`(타겟 선택)이 `base_travel` 을 0 으로 돌리고 예산 소진으로 꺼진
#   X정렬을 자동 재활성한다("X정렬 예산 = 타겟 시도당 16cm" 주석). 새로 만들지 않는다.
# ⚠ 무한 재시도는 안 된다 — 캐빈 안에서 사람이 기다리고 문이 열려 있다. 3회로 묶는다.
#   그리고 엘베앱의 **절대 누적 상한**(BASE_TRAVEL_HARD_MAX=30cm)은 /select 로
#   리셋되지 않으므로, 재시도가 로봇을 캐빈 밖으로 밀어내지는 않는다.
ALIGN_TRY_MAX = 3


def _elev_align_with_retry(tok, step, what):
    """버튼 선택 → 정렬 대기를 최대 ALIGN_TRY_MAX 회 반복. 성공하면 True.

    각 시도를 `/select` 로 시작한다 — 그게 X정렬 예산을 되돌리는 유일한 경로다.
    취소(_auto_hold False)는 즉시 False 로 빠진다."""
    for i in range(1, ALIGN_TRY_MAX + 1):
        if not _auto_hold(f"{step} 정렬 시도 {i}"):
            return False
        _elev_select(tok)
        if _elev_wait_ready(tok=tok):
            if i > 1:
                _log("AUTO", f"{step} 정렬 성공 — {i}회 시도 끝에")
            return True
        if i < ALIGN_TRY_MAX:
            _auto_set(step, f"정렬 재시도 {i + 1}/{ALIGN_TRY_MAX} — "
                            f"예산을 되돌리고 다시 맞춥니다 ({what})")
            _log("AUTO", f"{step} 정렬 실패 {i}회 — 재시도(/select 로 예산 리셋)")
    _log("AUTO", f"{step} 정렬 실패 — {ALIGN_TRY_MAX}회 전부")
    return False


@_jr_traced("elev_wait_ready", post=_jr_cancel_post)
def _elev_wait_ready(timeout=45, tok=None):
    """정렬 완료(centered && press_ready) 대기 — 취소 존중. 성공 True / 타임아웃·취소 False.
    tok: 고른 버튼. 멈춤(S1)이 풀리면 이걸로 다시 고른다 — 정지의 /reset 이 타겟을 지웠다."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        with _auto_lock:
            if _AUTO.get("cancel"):
                return False
        if _AUTO.get("paused"):
            t0 += _auto_pause_wait()        # 멈춘 시간은 시간초과에서 뺀다
            if not _AUTO.get("cancel") and tok is not None:
                _elev_select(tok)
                _log("AUTO", f"▶ 재개 — 버튼 '{tok}' 을 다시 골랐다")
            continue
        st = _elev_status()
        if st and st.get("ready"):
            return True
        time.sleep(0.3)
    return False

# 누르기 시퀀스가 끝난(press_ok_ts) 뒤 **점등 판정**을 기다리는 창(초).
# 왜 기다려야 하나 — 엘베앱의 D 프레임은 "복귀+2초"에 **스레드로** 찍히고, 점등 대조는
# 그 뒤에 돈다. 그래서 판정이 press_ok_ts 보다 늦게 온다. 2026-11-30 실측:
#   10:56:43 `✅ 누르기 완료`(press_ok_ts) → 10:56:44 `[LIT] 's' 0.0% → 0.1%`
# 이 창이 없으면 대시보드가 10:56:43 에 "ok" 를 돌려주고 1초 뒤의 판정을 **못 본다**.
# 실제로 그날 ▼ 를 누르지 못한 채 ② 로 넘어갔다.
# 4초: D 지연 2초 + 캡처·JPEG·파일쓰기 여유. 창이 지나면 **종전대로 "ok"** 다
# (fail-open) — 점등은 보조 신호이고, 못 왔다고 여정을 끊지는 않는다.
_LIT_WAIT_SEC = 4.0


@_jr_traced("elev_wait_press_done", post=_jr_cancel_post)
def _elev_wait_press_done(timeout=30):
    """누르기 완료 대기 — press 씬(0/4)의 scene_next_ok(press_ok_ts>scene_ts) True까지.
    취소 존중. **사유 문자열**을 돌려준다 — "ok" / "timeout" / "cancel" / "press_failed".

    bool 이 아니게 된 이유(2026-10-02): 실패 사유 세 가지 중 **접촉 판정 실패만 결말이
    다르다** — 끊지 않고 사람에게 묻는다. 호출부가 셋을 구분하지 못하면 그 분기를 만들 수
    없어서 반환형을 넓혔다. 해석은 `_press_done_or_confirm()` 한 곳에서만 한다.

    🔴 **이게 True 라고 이동해도 안전한 것이 아니다.** 예전 이 자리에 "버튼 눌림 + 팔
       복귀 + 그리퍼 열기까지 끝난 상태라 이동해도 안전"이라고 적혀 있었는데 **틀렸다.**
       엘베앱의 누르기 '복귀'는 0 이 아니라 `start_ext`(누르기를 시작한 시점의 팔 길이)로
       돌아간다. 접근 단계가 이미 팔을 뻗어 놨으면 복귀해도 뻗은 채다 —
       2026-09-30 15:29:26 `[PRESS] 5/6 복귀 중… →0.372m` 가 그 '복귀'다.
       그 문장을 믿고 이동한 것이 ② 문앞 23초 주행(팔 37cm)이다.
    → 이 함수가 보증하는 것은 **누르기 시퀀스가 끝났다**는 것뿐이다. 팔이 접혔는지는
      `_elev_arm_stowed()` 로 **재서** 확인한다(② 문앞이 그렇게 한다).
    ※ "ok" 가 아니어도 여정이 반드시 끊기는 것은 아니다 — "press_failed" 는 사람 확인으로
      간다(S1 은 그대로다. 아래 `_press_done_or_confirm` 주석 참조)."""
    t0 = time.time()
    _lit_t0 = [None]      # 점등 판정 대기를 시작한 시각(리스트 = 루프 안에서 쓰기 위함)
    while time.time() - t0 < timeout:
        with _auto_lock:
            if _AUTO.get("cancel"):
                return "cancel"
        if _AUTO.get("paused"):
            # 멈춘 시간은 시간초과에서 뺀다. 누르기는 **다시 내지 않는다**(사용자 확정: 켜진 버튼을
            # 다시 누르면 취소된다).
            t0 += _auto_pause_wait()
            continue
        st = _elev_status()
        # 🔴 순서를 바꿨다 (2026-11-30) — 실패를 **먼저** 본다. 점등 판정은 press_ok_ts
        #   보다 늦게 오므로, next_ok 를 먼저 보고 즉시 반환하면 판정을 영원히 못 본다.
        #   순서를 바꿔도 다른 실패 경로는 안 바뀐다: scene_press_failed 는 엘베앱에서
        #   `_pf > scene_ts and _pf > _pk` 로 이미 시각 순서를 가려 내보낸다.
        if st and st.get("scene_press_failed"):
            _log("AUTO", "🚨 엘베앱 누르기 실패 보고 — 사람 확인으로 넘긴다 "
                         + (f"({st.get('lit_note')})" if st.get("lit_note") else ""))
            return "press_failed"
        if st and st.get("scene_next_ok"):
            # 점등 판정을 _LIT_WAIT_SEC 만큼 기다린다(근거: 그 상수 주석).
            if st.get("scene_lit_verdict"):
                return "ok"
            if _lit_t0[0] is None:
                _lit_t0[0] = time.time()
            if time.time() - _lit_t0[0] < _LIT_WAIT_SEC:
                time.sleep(0.3)
                continue
            _log("AUTO", f"점등 판정이 {_LIT_WAIT_SEC:.0f}초 안에 오지 않았다 — "
                         "종전대로 진행한다(점등은 보조 신호다)")
            return "ok"
        # (위 scene_press_failed 분기가 이 자리에 있었다 — 2026-11-30 에 next_ok 보다
        #  앞으로 옮겼다. 그 주석의 역사는 그대로 남긴다:
        #  2026-09-23 P1 — 이 신호를 안 보면 타임아웃(30s)까지 서 있게 된다.
        #  2026-10-02 — 여기서 **끊지는 않는다**. 접촉 판정은 거짓음성을 낸다. 그날 차내
        #    '1' 은 실제로 눌렸고(점등 사진 확인) 깊이가 24mm 짧게 읽혀 여유 31mm→7mm,
        #    버튼 눌림 2~3mm 가 그 7mm 를 먹어 5mm 문턱을 못 넘었을 뿐이다.
        #    끊을지 물을지는 호출부가 정한다 — 이 함수는 사유만 말한다.)
        time.sleep(0.3)
    return "timeout"


# ③ 문열림 감지 대기 상한(초). 호출→도착까지 통상 1분 이내(이 건물 실측 없음 — 통념)에
# 2연속 관측 디바운스(elevator_button_press/main.py 의 door_streak≥2, 수백ms~수초) 여유를
# 더해 60s 가 아니라 90s 로 잡는다. 이보다 길면 감지가 끝내 실패했을 때 사람이 너무 오래
# 묶인다 — 이 단계는 자동 진행이 아니라 게이트일 뿐이라, 시간초과 뒤에도 '다음'은 사람이
# 직접 누른다(여기서 자동으로 누르지 않는다).
_DOOR_OPEN_TIMEOUT_S = 90.0

def _elev_wait_door_open(timeout=_DOOR_OPEN_TIMEOUT_S):
    """③ 문열림(door_open) 대기. 사유 문자열을 돌려준다.
    "ok" / "timeout" / "cancel" / "forced" / "unavailable"(감지 자체가 불가능 — fail-open).

    🔴 fail-open 은 **처음 한 번만** 확인한다(`_elev_status()` 가 None 이거나 응답에
    `door_open` 키 자체가 없을 때) — 엘베앱이 이 값을 아예 안 주는 상태에서 사람까지
    막으면 여정이 죽는다(사용자 지시). 일단 감지가 가능하다고 확인되면, 폴링 중의 **일시적**
    무응답은 `_elev_wait_press_done` 과 같은 관례로 그냥 재시도한다 — 매 무응답마다
    포기하면 게이트가 너무 쉽게 뚫린다.

    🔴 강제(force) 검사 — `_elev_wait_scene_done`·`_elev_wait_exit_done` 과 같은 자리
    (루프 맨 위, cancel 과 같은 `_auto_lock` 블록, 1회용 소비). 전에는 ③이 안무 없이
    즉시 열려 강제가 필요 없었는데, 이제 최대 90초 창이 생겨 **문이 열렸는데 감지가
    안 되는 바로 그 순간**이 사람이 강제를 눌러야 하는 상황이 됐다 — 그걸 90초 묶어
    두면 안 된다.

    `door_streak` 는 기록하지 않는다 — 엘베앱 `state` 에는 있지만(door_open 과 달리)
    `/status` 의 jsonify 목록에 안 실려 있어 `st.get("door_streak")` 가 항상 None 이다
    (엘베앱 쪽은 이번 범위 밖). 안 실리는 값을 기록하는 코드를 남겨 두면 나중에
    "기록했는데 왜 없지"로 또 샌다 — 필요해지면 엘베앱 jsonify 에 키를 추가해야 하고,
    그때는 `s = state.copy()` 가 문 감지 로직보다 먼저라는 것도 같이 봐야 한다."""
    st0 = _elev_status()
    if st0 is None or "door_open" not in st0:
        _log("AUTO", "⚠ 문 열림 감지 불가(엘베앱 무응답 또는 door_open 미제공) — 게이트 없이 진행")
        _jr("gate", "door_open_wait", fail_open=True, timed_out=False, forced=False)
        return "unavailable"
    t0 = time.time()
    while time.time() - t0 < timeout:
        with _auto_lock:
            if _AUTO.get("force"):
                _AUTO["force"] = False      # 1회용 — 다음 단계로 새어나가면 안 된다
                _jr("gate", "door_open_wait", fail_open=False, timed_out=False, forced=True)
                return "forced"
            if _AUTO.get("cancel"):
                return "cancel"
        if _AUTO.get("paused"):
            t0 += _auto_pause_wait()        # 멈춘 시간은 시간초과에서 뺀다
            continue
        st = _elev_status()
        if st and st.get("door_open"):
            _jr("gate", "door_open_wait", fail_open=False, timed_out=False, forced=False)
            return "ok"
        time.sleep(0.3)
    _jr("gate", "door_open_wait", fail_open=False, timed_out=True, forced=False)
    return "timeout"


def _press_snap_key(scene, token):
    """press 스냅샷 폴더의 접미사 `scene<N>_<안전토큰>` 를 만든다. 블랙박스 조인키다.

    ⚠ 이건 엘베앱의 폴더 명명 규칙을 **복제한 것**이다
      (`c if (c.isalnum() or c in "-_") else "_"`). `/status` 가 폴더명을 주지 않아서
      같은 규칙을 양쪽에 두는 수밖에 없다 — **엘베앱이 규칙을 바꾸면 여기도 같이 바꿔야**
      조인이 유지된다. 폴더명을 그대로 실어 주는 쪽이 전제가 하나 주는데, 지금은 그 경로가
      없다.
    🔴 치환이 필요한 이유: 상행 호출 토큰 '^' 가 폴더에서는 '_' 가 되어 그냥 넣으면
      **짝이 안 붙는다.** 디스크의 scene0 폴더가 전부 '_s' 인 것은 지금까지 실기가 모두
      하행이었기 때문이지 규칙이 안전해서가 아니다.
    """
    safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in str(token))
    return f"scene{scene}_{safe}"


def _press_done_or_confirm(res, step, scene, token):
    """`_elev_wait_press_done()` 의 사유를 '계속해도 되나'(bool)로 바꾼다. ①⑤ 공용.

    (a) "timeout" · (b) "cancel" → **기존 동작 그대로** 중단(문구도 그대로).
    (c) "press_failed" → 끊지 않고 **사람에게 묻는다.**

    ■ 왜 접촉 판정만 다른가 (2026-10-02 사용자 결정)
      그날 ①②③④⑤ 를 처음으로 전부 통과했는데 차내 '1' 이 **실제로 눌렸고 점등 사진으로
      확인됐는데도** 접촉 판정이 "허공"이라 ⑥ 직전에 끊겼다. 사용자: "판정 실패를 없애는 거
      어때? … 나중에는 시각장애인이 쓸거라서" → **없애지 않고 사람에게 묻는 단계를 끼운다.**
      판정 자체(5mm 문턱)는 건드리지 않는다 — 최종판은 점등 자동 판정(2단계)이고, 그 전에
      문턱을 흔들면 두 변경이 섞인다.

    ■ ①(승강장)과 ⑤(차내)를 **같게** 처리하는 이유
      거짓음성이라는 실패 모양이 같고 사람이 할 일(버튼에 불이 켜졌나 본다)도 같다.
      승강장은 이 신호로 22/22 성공했으니 ① 에서는 이 분기가 거의 안 뜬다 — 즉 같게 둬도
      비용이 없고, 다르게 두면 "같은 거짓음성인데 ① 에서만 여정이 끊기는" 자리가 남는다.
      ①⑤ 둘 다 이미 바로 위에 확인 게이트가 있어 사람이 그 자리에 있는 흐름이기도 하다.

    ■ S1(arm_safe) 는 깨지지 않는다
      `arm_safe` 가 뜻하는 것은 **"누르기가 끝났나"** 뿐이고 팔이 접혔나가 아니다
      (호출부 주석 참조). `scene_press_failed` 는 진행 중 상태가 아니라 엘베앱이 내린
      **종결 판정**이라 그 시점에 시퀀스는 이미 끝나 있다. 실제 수납 판정은 하류가 한다 —
      ① 뒤에는 `_auto_front_nav2()` 가 `_elev_wait_arm_stowed()` 로 막고, ⑤ 뒤에는
      `_elev_scene(5)` 의 자세 전환이 접는다. 여기서 래치를 풀지 않으면 `if not arm_safe`
      가 대신 끊어서 사람에게 물은 의미가 사라진다.
    """
    if res == "ok":
        return True
    if res != "press_failed":
        _auto_notify("누르기를 확인하지 못해 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", "누르기/팔복귀 미완료(타임아웃/취소) — 여정 중단")
        return False
    # ── 점등 '변화 없음' 이면 사람에게 묻기 전에 한 번 더 누른다 ────────────────
    # 🔴 2026-12-01 — 근거는 press 스냅샷 전수 재집계(승강장 21건, tools/press_lit_report.py)다.
    #   · 실패가 **결정론적이지 않다.** 같은 버튼('s')·같은 높이(0.9330m, 켜짐 8건과
    #     안켜짐 7건의 폭이 0.0mm)·같은 거리 대역에서 결과가 갈린다(0.61m 대역
    #     켜짐3/안켜짐3, 0.62m 켜짐2/안켜짐2). 그래서 같은 자리에서 다시 누르는 것만으로
    #     확률이 올라간다 — 승강장 62%(13/21) → 86%.
    #   · 배제된 원인 둘: 리프트(위 폭 0.0mm — 표값이 틀렸다면 15건이 다 실패했을 것),
    #     그리고 "팔이 못 갔다"(모자람이 켜짐 21~36mm·안켜짐 23~34mm 로 겹치고,
    #     가장 먼 0.643~0.648m 에서 모자람이 **가장 작다** = 거리와 역상관).
    #   · 깊이는 줄이지 않는다. PRESS_DEPTH 가 15mm 뿐이라 그만큼 빼면 스트로크가 통째로
    #     사라져 버튼 표면에도 안 닿는다. 같은 깊이·같은 자리로 다시 누른다.
    # ⚠ ROI 가 타겟 잠금 폴백이었던 회차는 **재시도하지 않는다.** 그 0% 는 버튼이 아닌
    #   곳을 잰 것일 수 있고(엘베앱 _press_lit_compare 독스트링의 한계 1),
    #   이 건물 버튼은 켜진 것을 다시 누르면 취소된다(사용자 확정 — _elev_wait_press_done
    #   의 일시정지 주석과 같은 근거). 켜진 호출을 꺼뜨리는 쪽이 더 나쁘다.
    # ⚠ 재시도도 실패하면 사람에게 묻지 않고 그대로 진행한다(사용자 지시 2026-12-01).
    #   이 로봇의 사용자는 화면을 못 보므로 확인 게이트는 여정을 세우는 것과 같다.
    #   다른 press_failed 사유(팔 상한 초과 등)는 아래 기존 확인 게이트를 그대로 쓴다 —
    #   그것들은 "덜 뻗으면 더 나빠지는" 실패라 재시도 대상이 아니다.
    _st  = _elev_status() or {}
    _lit = str(_st.get("lit_note") or "")
    if "변화 없음" in _lit:
        if _st.get("press_roi_fresh") is not True:
            _log("AUTO", f"{step} 점등 '변화 없음' 이지만 ROI 가 타겟 잠금 폴백이었다 — "
                         f"0% 를 믿을 수 없어 재시도하지 않고 진행한다 ({_lit})")
            return True
        _snap_r = _press_snap_key(scene, token)
        _log("AUTO", f"{step} 점등 '변화 없음' — 같은 자리에서 한 번 더 누른다 ({_lit})")
        _jr("human", "press_retry", step=step, scene=scene, token=str(token),
            snap_key=_snap_r, lit_note=_lit, why="lit_no_change")
        _ok2, _why2 = _elev_press()
        if not _ok2:
            _log("AUTO", f"{step} 재시도 누르기가 거부됐다 ({_why2}) — 진행한다")
            return True
        _res2 = _elev_wait_press_done()
        if _res2 == "ok":
            _log("AUTO", f"{step} 재시도 뒤 점등 확인 — 계속한다 "
                         f"({(_elev_status() or {}).get('lit_note')})")
            return True
        if _res2 != "press_failed":
            # 타임아웃·취소는 종전과 같은 결말이다(위 분기와 같은 문구).
            _auto_notify("누르기를 확인하지 못해 안내를 종료했습니다", stow_hint=True)
            _auto_set("오류", "재시도 누르기/팔복귀 미완료(타임아웃/취소) — 여정 중단")
            return False
        _log("AUTO", f"{step} 재시도도 점등 확인 실패 — 묻지 않고 진행한다 "
                     f"({(_elev_status() or {}).get('lit_note')})")
        _jr("human", "press_retry_done", step=step, scene=scene, token=str(token),
            snap_key=_snap_r, answer="still_unlit")
        return True
    # 🔴 2단계(점등 자동 판정)의 학습 자료가 되는 자리다. press 스냅샷 폴더가
    #    `<시각>_scene<N>_<토큰>` 으로 떨어지므로 조인키를 같이 남기면 사람의 답과 그때의
    #    사진을 나중에 맞붙일 수 있다(예: 20261002T132320_scene4_1 ↔ scene4_1).
    #    원본 토큰도 같이 남긴다 — 치환 뒤에는 '^'(상행)와 다른 기호를 되살릴 수 없다.
    snap = _press_snap_key(scene, token)
    _jr("human", "press_unconfirmed", step=step, scene=scene, token=str(token),
        snap_key=snap, why="scene_press_failed")
    _auto_set(step, "눌린 것을 확인하지 못했습니다 — 버튼에 불이 켜졌으면 '다음'", wait=True)
    if not _auto_wait_confirm():
        # 다른 확인 게이트의 취소와 같은 모양으로 끝낸다(통보 없음 — 사람이 이미 아는 일).
        _jr("human", "press_unconfirmed_done", step=step, scene=scene,
            token=str(token), snap_key=snap, answer="cancel")
        return False
    _jr("human", "press_unconfirmed_done", step=step, scene=scene,
        token=str(token), snap_key=snap, answer="pressed")
    _log("AUTO", f"{step} 접촉 판정 실패 — 사람이 '눌렸다'로 확인하고 계속한다 ({snap})")
    return True

# ⑥ 하차 완료 판정은 2026-09-09 부터 엘베앱의 실행 기록(scene_result)으로 한다.
# 그래서 _EXIT_TARGET_CM(-186.0) · _EXIT_TOL_CM(1.0) · _EXIT_NEAR_CM(5.0) 을 지웠다.
#   왜: 그 셋은 "scene_acc 누적이 하드코딩 -186cm 에 닿았나"를 재는 자였다. 좌표
#   경로가 들어오자 누적이 시작점에 따라 -147~-226cm 로 변해서, 하필 좌표가 잘 될
#   때만 'stall' → 구조 절차가 도는 역전이 났다(91a3bfb. 실측 -206.9cm → stall).
#   이제 도달 여부는 엘베앱이 POSE_DONE_M(5cm)/POSE_DONE_DEG(5°)로 판정해
#   scene_result.ok 에 싣는다 — 데이터가 있는 곳에서 판정하는 것이 맞고, 오버슛·
#   진동 강등도 거기서 흡수된다(그게 _EXIT_TOL_CM/_EXIT_NEAR_CM 가 하던 일이다).
# scene_acc 는 버리지 않는다 — 아래 _EXIT_STALL_SEC 의 '진행이 멎었나'(생존 판정)에
# 계속 쓴다. 완료 판정에는 쓰지 않는다. 두 역할을 분리한 것이 이번 변경의 핵심이다.
_EXIT_STALL_SEC = 10.0    # 첫 진행이 기록된 뒤, 이만큼 진행이 없으면 실패
# 첫 진행이 기록되기 전에만 쓰는 유예. scene_acc는 스텝이 '끝나야' 갱신되므로
# (엘베앱 _manual_trans 말미) 그 전까지는 정상 동작 중에도 진행이 0으로 보인다.
# 최악 합(엘베앱 main.py): 이전 안무 스레드 종료 대기 3.0s(L2525) + 이동자세
# _goal_done 대기 5.0s(L2531) + 첫 50cm 스텝 자체 타임아웃 8.5s
# (abs(0.5)/BOARD_SPEED 0.20 * 3.0 + 1.0, L2412) = 16.5s. 여기에 여유 3.5s.
# 정상값은 5~6s지만 스핀이 굶으면 5.0s 상한을 다 쓴다 — 오판이 가장 잘 나는
# 조건(nav+엘베 과부하)에서 나므로 최악 합으로 잡는다.
# 이건 이론값이 아니다. 과거 ⑥ 완주 4건 실측:
#   - _goal_done 5.0s 상한이 4건 중 2건에서 실제로 걸렸다
#     (python3_313116_1784103398500.log 5.07s, python3_12606_1784856324677.log 5.11s)
#   - 첫 진행 지연 최대 11.70s(python3_313116_1784103398500.log) — 구 임계 10s를
#     이미 넘겼다. 오판은 가정이 아니라 과거 로그에 이미 찍혀 있었다.
#   ※ 날짜 대신 로그 경로로 적는다 — 이 데이터셋에서 epoch→날짜 변환 실수가
#     두 번 났다(경로는 검산이 필요 없다). 날짜가 필요하면 파일명 뒤 숫자의 앞
#     10자리로 date -d @<epoch>를 직접 돌릴 것. 위 두 파일은 그렇게 검산해
#     각각 2026-07-15, 2026-07-24다. 완주 4건은 07-15·07-21·07-24·07-24이고,
#     ⑥ 하차 완주 로그는 python3_{313116,117654,12606,57478}_*.log 넷이다.
#   - 20.0 = 관측 최대 11.7s에 8.3s, 이론 최악 16.5s에 3.5s 여유
_EXIT_START_GRACE = 20.0
# 진행(생존) 판정 임계 — scene_acc 의 두 채널 각각.
# 근거(9/8·9/9 로그 [MOVE] 전수): scene_acc 는 스텝이 **끝날 때만** 갱신되는 계단
# 함수라 연속 잡음이 없다. 그래서 임계는 '가장 작은 실제 스텝보다 작게'만 잡으면 된다.
#   회전 1회 크기 표본 30개: 최소 3° · 5퍼센타일 5° · 중앙 23° · 최대 91° → 1.0° = 3배 여유
#   병진 보정 스텝 관측 최소 1.7cm                                      → 0.5cm = 3.4배 여유
# (0.5cm 는 2026-09-08 이전 코드가 쓰던 값 그대로다 — 바꿀 이유가 없었다.)
_EXIT_PROG_CM   = 0.5
_EXIT_PROG_DEG  = 1.0
# 절대 상한(무한대기 방지 백스톱). 2026-09-09: 60.0 → 120.0.
# 근거 강도를 정확히 적는다 —
#   · **씬5(⑥) 좌표 경로 실측은 0건이다.** 씬5 좌표 목표는 오늘 처음 들어갔다.
#   · 가장 가까운 실측은 같은 좌표를 쓰는 ② 문앞(씬1)이다: 9/8·9/9 3건 중 최악 58.6s.
#     60초는 그 최악과 1.4초 차라 정상 완주를 timeout 으로 죽인다.
#   · 유사 씬 ④ 엘리베이터 안(1.9m)이 52.7s — 거리는 비슷하지만 같은 씬이 아니다.
#   · 반대로 _SCENE_MAX_SEC(240)을 쓰면 문턱에 걸친 로봇의 구조 호출이 3분 뒤다.
#   120 = ② 최악 58.6s 의 2.0배. 정상 경로가 아니라 백스톱이다.
#   ⑥ 좌표 실측이 쌓이면 이 값을 다시 보라.
_EXIT_MAX_SEC   = 120.0
_EXIT_POLL_SEC  = 0.4
_EXIT_MISS_MAX  = 2       # /status 무응답이 이만큼 연속되면 앱이 죽은 것으로 본다

# ⑥ 하차가 끝나지 않은 채 여정이 끊긴 상태 — finally가 리스를 되돌리지 못하게 막는다.
# 해제는 /elevator_app {running:false} 한 곳에서만 (거기서 리스도 물리적으로 소멸).
_rescue_hold = False


@_jr_traced("elev_wait_exit_done")
def _elev_wait_exit_done(seq=None):
    """⑥ 하차 완료를 엘베앱 실행 기록으로 확인. (사유, 결과dict, 진행cm) 반환.

    사유: "done"=목표 자세 도달 / "fallback"=좌표 거부 후 하드코딩 폴백으로 탈출
          완주(목표 자세는 아니다) / "fail"=끝났지만 미달 / "noanmu"=안무가 안 떴다 /
          "stall"=진행이 멎음 / "timeout"=절대상한 / "cancel"=사용자 취소 /
          "forced"=사용자 강제 / "noapp"=엘베앱 상태 조회 불가 /
          "noseq"=실행번호 없이 불렸다(호출부 오류 — 방어)

    ■ 두 신호를 같이 보는 이유 — 역할이 다르다
      · 성공 판정 = scene_result. 엘베앱이 POSE_DONE_M/DEG 로 이미 판정한 값이다.
        2026-09-08 까지는 여기서 scene_acc 누적을 하드코딩 -186cm 와 비교했는데,
        좌표 경로의 누적은 시작점에 따라 -147~-226cm 로 변해서 좌표가 잘 될 때만
        실패로 뜨는 역전이 났다(91a3bfb).
      · 생존 판정 = scene_acc **두 채널 모두**(fwd_cm·rot_deg). running 만 보면 엘베앱이 스텝 중간에
        굳었을 때 10초가 아니라 절대상한(120초)까지 기다린다. 사람을 태운 채 문턱에
        걸친 상황에서 그 차이가 크다. 그래서 '진행이 멎었나'는 계속 본다.
        완료 판정에는 절대 쓰지 않는다.

    ■ 강제(forced)는 ⑥에서 'done' 이 아니다 — 규칙의 귀결이다
      강제는 "이 대기를 건너뛴다"이지 "전제조건이 충족됐다고 선언한다"가 아니다.
      ②③④는 다음 행위가 가역적(다음 씬, 여전히 엘베앱 안)이라 대기만 건너뛰어도
      된다. ⑥은 다음이 비가역·자동이다 — 리스 반납 → /switch_map(지도 전환) →
      /elevator_app{running:False}(구조용 조종 패드가 사라진다) →
      /goto(사람 태운 채 Nav2 출발). 그리고 버튼을 누른 사람에게는 "로봇이 실제로
      나왔나"를 확인할 정보가 없다. 그래서 ⑥의 강제는 _exit_failed 로 보낸다:
      제어권·앱을 유지하고 여정만 끊는다 = "그만 묻고 수동 제어를 달라".

    ※ seq 는 _elev_scene(5) 가 돌려준 실행번호다. 반드시 넘겨라 — 안 넘기면 직전
      회차의 낡은 기록을 자기 것으로 오독할 수 있다(_elev_wait_scene_done 과 같은 사유).
    """
    if seq is None:
        # 방어 — 호출부가 이미 걸러야 하지만, seq 없이 들어오면 '남의 회차'를 자기
        # 것으로 읽을 수 있다. 특히 같은 앱 세션에서 ⑥을 한 번 성공시킨 뒤 다시
        # 돌면 n=5/running=False/ok=True 기록이 남아 **후진 0cm 로 done 이 난다.**
        return "noseq", None, None
    t0 = time.monotonic()
    last_prog = t0
    cur  = None          # 마지막으로 읽은 누적 전진량 — 실패 통보에 그대로 실린다
    prev_f = prev_r = None   # 직전 폴링의 누적값 — '변했나'의 기준
    started = False      # 이 씬에서 실제 이동이 한 번이라도 기록됐나
    last_res = None      # 마지막으로 본 실행 기록(실행중이어도 담는다)
    miss = 0             # /status 연속 무응답 횟수
    while True:
        with _auto_lock:
            if _AUTO.get("force"):
                _AUTO["force"] = False      # 1회용 — 다음 씬으로 새어나가면 안 된다
                return "forced", last_res, cur
        if _AUTO["cancel"]:
            return "cancel", last_res, cur
        st = _elev_status(timeout=1.0)
        if st is None:
            # 1회 표본으로 단정하지 않는다. noapp 은 stall 과 달리 _rescue_hold 를
            # 세우지 않아 finally 가 리스를 반납하는데, 일시적 끊김에 오탐하면
            # 이 함수가 지키려던 구조용 조종 패드를 그대로 잃는다.
            miss += 1
            if miss >= _EXIT_MISS_MAX:
                return "noapp", last_res, cur
        else:
            miss = 0
            # (1) 생존 신호 — 진행이 있었나
            # 🔴 2026-09-09 수정. 이전 판정은 **정상 하차를 끊었다**(실측 3/6, 최악 29.2초):
            #   (a) fwd_cm 만 읽어서 **회전 레그가 통째로 무진행으로 보였다.** ③정렬은
            #       몇 초~수십 초 동안 회전만 한다. ⑥은 후진이라 마지막 ③정렬이 통째로
            #       무갱신 구간이고, 씬5 목표는 씬1과 **같은 좌표**다 — 29.2s·17.2s 를
            #       낸 바로 그 씬이다.
            #   (b) '지금까지의 최댓값 갱신'만 진행으로 쳐서, 목표를 넘었다 되돌아오는
            #       보정 스텝(뒤로 갔다 앞으로)이 생존 신호가 되지 못했다.
            # ⇒ 두 채널 모두 읽고 **방향 무관 |Δ|** 로 본다. 9/8·9/9 좌표 경로 씬 전수
            #   6건 재생: 최대 무진행 창 29.2s → 6.0s (문턱 10s 초과 3건 → 0건).
            #   상수를 늘리지 않았다 — 늘리면 '진짜 정지'도 그만큼 기다린다(문에 끼인 채로).
            acc = st.get("scene_acc") or {}
            _f, _r = acc.get("fwd_cm"), acc.get("rot_deg")
            moved = False
            if isinstance(_f, (int, float)):
                cur = float(_f)
                if prev_f is not None and abs(cur - prev_f) > _EXIT_PROG_CM:
                    moved = True
                prev_f = cur
            if isinstance(_r, (int, float)):
                _rv = float(_r)
                if prev_r is not None and abs(_rv - prev_r) > _EXIT_PROG_DEG:
                    moved = True
                prev_r = _rv
            if moved:
                last_prog = time.monotonic()
            # started = 이 씬이 실제로 움직인 적이 있다. 누적은 단계 진입 때 0 으로
            # 리셋되므로, 누적이 0 이 아니면 그 자체가 '움직였다'는 증거다.
            if moved or abs(prev_f or 0.0) > _EXIT_PROG_CM \
                     or abs(prev_r or 0.0) > _EXIT_PROG_DEG:
                started = True
            # (2) 완료 판정 — 실행 기록
            res = st.get("scene_result") or {}
            if res:
                last_res = res
            if seq is not None and res.get("seq") != seq:
                # 내가 시킨 회차가 아니다 = 안무가 안 떴다. /scene 라우트가 응답
                # 전에 기록을 세우므로 '아직 안 생김'은 아니다. 옛 코드는 이 경우
                # scene_acc 가 0 인 채로 유예 20초를 태운 뒤 stall 로 잡았다.
                return "noanmu", res, cur
            if res.get("n") != 5:
                return "noanmu", res, cur
            if not res.get("running", True):
                if res.get("ok"):
                    return "done", res, cur
                # 좌표 거부 → 하드코딩 폴백. 폴백이 완주했으면 목표 자세는 아니어도
                # 엘리베이터에서는 나왔다. 거기서 구조 절차를 부르는 것은 오경보다.
                # 폴백이 중간에 멈춘 경우(fallback_ok=False)는 진짜 실패다.
                if res.get("fallback") and res.get("fallback_ok"):
                    return "fallback", res, cur
                return "fail", res, cur
        now = time.monotonic()
        # 첫 폴링에서 0.0 을 읽은 것은 진행이 아니므로 그때까지는 유예를 쓴다.
        limit = _EXIT_STALL_SEC if started else _EXIT_START_GRACE
        if now - last_prog >= limit:
            # 옛 코드는 여기서 _EXIT_NEAR_CM 강등("진동 보정으로 스스로 마침")을 했다.
            # 이제 그 경우는 엘베앱이 running=False 로 닫고 ok 를 실어 주므로 위
            # 완료 분기에서 먼저 잡힌다 — 강등 창이 필요 없다.
            return "stall", last_res, cur
        if now - t0 >= _EXIT_MAX_SEC:
            return "timeout", last_res, cur
        time.sleep(_EXIT_POLL_SEC)


# ②④ 자동 안무 완료 판정용 — ⑥ 하차의 _elev_wait_exit_done 과 같은 자리의 함수다.
# 절대 상한. 좌표 안무는 최대 SCENE_MAX_ITERS(4)회 반복이고 한 회가 ①정렬·②주행·
# ③정렬 3구간이다. ④ 엘리베이터 안의 187.5cm는 50cm 스텝 4번이고 한 스텝 타임아웃이 최악
# 8.5s라(엘베앱 _manual_trans) 주행만 34s — 1회 ≈50s, 4회 ≈200s. 여기에 여유 40s.
# 정상값은 20~40s다. 이 상한에 닿는 것 자체가 고장 신호다.
_SCENE_MAX_SEC  = 240.0
_SCENE_POLL_SEC = 0.4
_SCENE_MISS_MAX = 2       # /status 무응답이 이만큼 연속되면 앱이 죽은 것으로 본다
                          # (_EXIT_MISS_MAX 와 같은 근거 — 1회 표본으로 단정하지 않는다)

@_jr_traced("elev_wait_scene_done")
def _elev_wait_scene_done(n, seq=None, timeout=None):
    """씬 n 자동 안무가 끝날 때까지 대기. (사유, 결과dict) 반환.

    사유: "done"=목표 도달 / "fail"=끝났지만 미달·중단(결과dict의 reason에 이유)
          "timeout"=절대상한 / "cancel"=사용자 취소 / "noapp"=엘베앱 상태 조회 불가
          "noanmu"=그 씬은 자동 안무가 없다(자세 전환만 — 기다릴 것이 없음)

    /scene은 안무 스레드를 start한 뒤 즉시 ok를 돌려준다 — 접수이지 완료가 아니다
    (_elev_wait_exit_done 과 같은 이유). 그래서 판정을 응답이 아니라 엘베앱이
    /status에 남기는 실행 기록(scene_result)에서 읽는다.
    2026-09-04 실기: 씬②가 잔여 yaw -97.3°로 끝났는데 그 사실이 로그에만 남고
    대시보드까지 올라오는 길이 아예 없었다.

    ※ 반드시 _elev_scene(n) 직후에 불러라. /scene 라우트가 응답을 돌려주기 전에
      실행 기록을 '실행중'으로 세워 두므로, 그 직후라면 낡은 기록을 볼 수 없다.
    seq: /scene 응답의 run_seq(실행번호). 넘기면 '내가 시킨 그 회차'만 인정하므로
      낡은 기록을 자기 것으로 오독할 여지가 원천적으로 사라진다. 안 넘기면 씬번호로만
      맞춰 보는데, 그때 오독이 가능한 경우가 둘 있다 — /scene POST 자체가 실패해
      새 기록이 안 생겼을 때, 그리고 같은 씬 버튼을 연달아 눌러 '정지 토글'이 됐을 때
      (둘 다 직전 회차 결과를 그대로 돌려준다). 배선할 때 seq를 넘기는 쪽이 맞다.
    """
    t0 = time.monotonic()
    limit = _SCENE_MAX_SEC if timeout is None else timeout
    miss = 0
    while True:
        with _auto_lock:
            if _AUTO.get("force"):
                _AUTO["force"] = False      # 1회용 — 다음 씬으로 새어나가면 안 된다
                return "forced", None
        if _AUTO["cancel"]:
            return "cancel", None
        st = _elev_status(timeout=1.0)
        if st is None:
            miss += 1
            if miss >= _SCENE_MISS_MAX:
                return "noapp", None
        else:
            miss = 0
            res = st.get("scene_result") or {}
            if seq is not None and res.get("seq") != seq:
                return "noanmu", None      # 내가 시킨 회차가 아니다 = 안 떴다
            if res.get("n") != n:
                # 이 씬은 안무를 띄우지 않았다(SCENE_MOVES에 없는 ①③⑤ 자세 전환 씬).
                # /scene 응답 시점에 이미 기록이 세워지므로 '아직 안 생김'은 아니다.
                return "noanmu", None
            if not res.get("running", True):
                return ("done" if res.get("ok") else "fail"), res
        if time.monotonic() - t0 >= limit:
            return "timeout", None
        time.sleep(_SCENE_POLL_SEC)


# 🔴 2026-11-18 — **아래 둘 다 코드에서 안 쓴다(주석에만 남아 있다).** ② 가 Nav2 /goto 를
#   더 이상 안 타므로(83c7b3d) 목적지 이름도, 도착 제한시간도 쓰일 자리가 없다.
#   남겨 두는 이유는 _ARRIVE_YAW_TOL_DEG 와 같다 — 되돌릴 때 필요하다.
#   ⚠ 이 값을 고쳐도 지금은 아무 동작이 안 바뀐다.
_FRONT_LOC        = "엘리베이터 문앞"
# (되돌릴 때의 근거) ② 는 승차지점에서 80.8cm 다. 0.26m/s 면 회전까지 넣어도 20초대다.
# 60초는 그 3배이고, 동시에 '목적지를 interface 가 모를 때' 를 빨리 드러내는 값이다 —
# 기본 200초로 두면 조용히 3분 넘게 서 있다가 실패한다.
_FRONT_ARRIVE_SEC = 60.0

# ── 바퀴 주인 넘기기 — Nav2 → 엘베앱 (2026-09-11 A1·A2, verifier 재현) ───────────────
# /cmd_vel 에 중재자가 없다(_auto_front_nav2 독스트링). Nav2 가 바퀴를 잡은 채 엘베앱에
# 제어권을 돌려주면 주인이 둘이 된다. 재현된 두 경로:
#   A1 ② 60초 미도착 → Nav2 목표가 살아 있는 채 /authority granted=true → '다음'만 누르면
#      ④ 전진 185cm 까지 Nav2 goal 이 산다.
#   A2 _auto_wait_arrival 은 xy 만 보므로 RotateToGoal 제자리 회전 중에 '도착'이 난다
#      (xy 도착 1.75초 뒤 yaw 46° 남은 채 제어권 이양). 승차지점 첫 부여도 같은 판정을 쓴다.
# '놓았다'의 근거는 pose 가 아니라 **바퀴 명령**이다. amcl_pose 는 update_min_d 0.15 /
# update_min_a 0.1 을 넘어야 갱신돼 '멈춤'과 '못 받음'을 못 가른다. 대시보드는 이미
# /stretch/cmd_vel 을 구독해 0 아닌 명령 시각을 _last_move_cmd 에 둔다(구독 추가 0).
_NAV_QUIET_SEC  = 1.0    # 0 아닌 cmd_vel 이 이만큼 없으면 '바퀴를 놓았다'
# 도착 뒤 Nav2 가 스스로 끝나기를 기다리는 상한 — 회전을 중간에 끊지 않으려고.
# max_vel_theta 0.4 rad/s(nav2_params_human.yaml)로 180° 가 7.9s 다. 넘으면 /cancel.
_NAV_SETTLE_SEC = 10.0
_NAV_CANCEL_SEC = 5.0    # /cancel 뒤 멈추기를 기다리는 상한(컨트롤러는 취소 즉시 0 을 낸다)
# cmd_vel 콜백이 살아 있다는 증거. 스핀 스레드가 굶거나 죽으면 _last_move_cmd 가 멈춰서
# '조용함'으로 **보인다**. /battery 는 드라이버 상태 타이머 30Hz(stretch_driver rate)이고
# 같은 스핀의 _battery_callback 이 받으므로, 그게 5초 넘게 조용하면 '모른다'로 본다.
_SPIN_ALIVE_SEC = 5.0


def _cmd_quiet_wait(quiet_sec, timeout):
    """0 아닌 /stretch/cmd_vel 이 quiet_sec 동안 없을 때까지 대기. (조용해졌나, 사유).
    사유: "quiet" / "moving"(상한까지 명령이 계속 나옴) / "spin_dead"(콜백 생존 증거 없음)."""
    t0 = time.monotonic()
    while True:
        now = time.monotonic()
        if now - (_ready.get("battery") or 0.0) > _SPIN_ALIVE_SEC:
            return False, "spin_dead"
        if now - _last_move_cmd >= quiet_sec:
            return True, "quiet"
        if now - t0 >= timeout:
            return False, "moving"
        time.sleep(0.1)


@_jr_traced("nav_release_wheels", ev="gate")
def _nav_release_wheels(arrived, where):
    """엘베앱에 제어권을 넘기기 **전에** Nav2 가 바퀴를 놓았는지 확인한다. 놓았으면 True.

    False 면 호출부는 제어권을 넘기지 말고 여정을 끊어야 한다 — 두 주체가 같은 바퀴를
    잡는 것보다 멈추는 편이 낫다(fail-closed).
      · 도착했으면 먼저 스스로 끝나기를 기다린다. 정상 경로는 여기서 바로 True 이고
        /cancel 을 보내지 않는다(interface 의 도착 안내·상태 전이를 건드리지 않는다).
      · 미도착이거나 도착 뒤에도 명령이 계속 나오면 interface 에 /cancel 을 보낸다.
        /auto_cancel 과 같은 경로다(_go_locked → nav.stop, 음성 없음). 그 뒤 다시 기다린다."""
    if arrived:
        quiet, why = _cmd_quiet_wait(_NAV_QUIET_SEC, _NAV_SETTLE_SEC)
        if quiet:
            return True
        if why == "spin_dead":
            _log("AUTO", f"🚨 {where}: cmd_vel 콜백 생존 증거 없음(/battery {_SPIN_ALIVE_SEC:.0f}s 넘게 "
                         "조용) — 바퀴를 놓았는지 모른다")
            return False
        _log("AUTO", f"⚠ {where}: 도착 판정 뒤 {_NAV_SETTLE_SEC:.0f}s 동안 Nav2 명령이 계속 나온다 "
                     "— /cancel 로 끊는다")
    sent = _write("iface", "/cancel")
    quiet, why = _cmd_quiet_wait(_NAV_QUIET_SEC, _NAV_CANCEL_SEC)
    _log("AUTO", f"{where}: Nav2 목표 취소 요청 "
                 + ("전송" if sent else "🚨 전송 실패(interface 없음)") + " → "
                 + ("바퀴 멈춤 확인" if quiet else f"🚨 멈춤 확인 실패({why})"))
    return quiet


@_jr_traced("auto_front_nav2")
def _auto_front_nav2():
    """② 문앞 — 팔을 수납하고, ④⑥ 과 같은 좌표 안무로 문 앞에 선다. 계속할지(bool) 반환.

    🔴 이름이 `_nav2` 인 것은 **이력일 뿐이다 — 지금 이 함수는 Nav2 를 쓰지 않는다**
       (2026-11-18 되돌림. 사유는 아래 본문 블록에 있다). 되돌리기 diff 를 작게
       유지하려고 이름만 남겼다. 호출부를 찾을 때 헷갈리지 말 것.

    ■ (이력) 왜 Nav2 로 바꿨었나 (2026-09-09 사용자)
      "좌표로 이동하는 게 너무 이상했어… 문 앞에 위치하는 것도 너무 멀리 떨어져있었고"
      9/9 실기 ② 기록: 잔여 dist 0.100m / yaw +2.4° / 회전 13회 · |회전|합 297°.
      Nav2 는 같은 구간을 xy_goal_tolerance 0.03 · yaw_goal_tolerance 0.05(2.9°)로 선다.
      ② 는 엘베 **밖**이고 문을 통과하지 않는다 — 지도 실측으로 현재 파라미터 그대로
      목표·경로·회전이 전부 통과한다(승차지점→문앞 80.8cm 스윕, 필요 회전 168.4°→83.3°).
      **그래서 1주차는 Nav2 파라미터를 하나도 바꾸지 않는다.**
      ④ 엘리베이터 안·⑥ 하차는 Nav2 로 넘기지 않는다 — 뒤 0.9m footprint 꼬리는 사용자가
      "동반자를 장애물로 안 보게" 직접 넣은 설계(footprint_clearing_enabled)라,
      캐빈 선회를 얻으려고 줄이면 **로봇을 잡고 있는 시각장애인이 장애물이 된다.**

    ■ 바퀴를 누가 잡나 — /cmd_vel 에 중재자가 없다
      실측 cmd_vel_pubs=8. Nav2 와 엘베앱이 같은 토픽에 동시에 쓸 수 있고 막는 것이
      없다. 지금까지는 순차 운영(엘베앱 토글)으로 우연히 피해 왔다. ② 를 Nav2 로
      바꾸면 여정 **중간에** Nav2 주행이 처음으로 끼어들므로 규칙을 명시한다:
          Nav2 가 바퀴를 잡는 구간 ⟺ 엘베앱 authority=False
      회수(_revoke_authority)가 _step_abort + Twist() 정지를 하므로 전환은 안전하다.
      대가: guard_off 가 ② 전후로 두 번 더 뒤집힌다. 그래서 엘베앱에 [GUARD] 전이
      로그를 넣었다 — 지금까지 조용히 켜져서 사고 조사 때 안 보였다.

    ■ 합격선 (못 넘으면 되돌린다)
      3단의 9/9 기록(dist 0.100m / yaw +2.4° / 회전 13회 297°)을 **거리와 회전 횟수
      둘 다** 이겨야 한다. 아래에서 도착 잔여를 기준선과 나란히 로그에 남긴다.
      회전 횟수는 Nav2 가 보고하지 않는다 — 영상·[MOVE] 로그로 사람이 센다.
    """
    with _auto_lock:
        _AUTO["force"] = False
    # 🔴 `_loc(_FRONT_LOC)` 사전 확인을 뺐다(2026-11-18) — 목표가 location.yaml 이
    #   아니라 scene_targets.yaml "1" 에서 오므로, 저 파일을 보고 거부하면 **엉뚱한
    #   파일을 근거로 멈추는** 가드가 된다. 두 값은 같지만(2026-09-10 확인: 0.0001°)
    #   같다는 것이 보장은 아니다. 좌표가 없을 때 멈추는 일은 안무가 한다
    #   (씬1 은 SCENE_COORD_FALLBACK 에 없어 목표가 없으면 움직이지 않는다).
    _auto_set("② 문앞정렬", "이동 준비 — 팔 수납 중...",
              wait=False, phase="front")
    # ── 🔴 팔 수납을 주행 **앞**으로 옮긴다 (2026-09-30) ──────────────────────
    # 2026-09-30 15:29 실기: ② 문앞 Nav2 주행 23초를 **팔 37cm 뻗은 채** 달렸다.
    # 사용자가 로봇 손잡이를 잡고 옆에서 함께 걷는다 — 뻗은 팔은 사람과 문틀에 직접 닿는다.
    #   15:29:26.295 [PRESS] 5/6 복귀 중… →0.372m   ← 누르기 "복귀"가 0 이 아니다
    #   15:29:27.650 [PRESS] ✅ 누르기 완료          ← 여기서 출발
    #   15:29:50.908 [SCENE] 이동 자세 … 팔 수납     ← 다 달린 **뒤에야** 접었다
    # 자세 전환이 없었던 게 아니다. 이 줄(_elev_scene(1, move=False))이 함수 **맨 끝**에
    # 있어서 순서가 뒤집혀 있었을 뿐이다. 그래서 새 수납 경로를 만들지 않고 **자리를 옮긴다**.
    # 🔴 반드시 리스 회수 **전**이어야 한다 — 회수 뒤의 엘베앱은 관찰만 가능해서 관절을
    #    못 움직인다. 지금 이 자리가 "엘베앱이 팔의 유일한 주인"인 마지막 시점이다.
    # 매듭·누적 리셋도 같이 앞으로 온다. 그 편이 오히려 맞다 — 주행 23초 동안 엘베앱 씬이
    # ① 로 남아 그 구간 로그·블랙박스가 전부 ① 로 기록되던 것이 같이 고쳐진다.
    if not _auto_hold("② 단계 전환"):
        return False
    _sent2, _ = _elev_scene(1, move=False)
    if not _sent2:
        _auto_notify("팔을 접지 못해 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", "🚨 ② 자세 전환(팔 수납) 전송 실패 — 뻗은 팔로 주행할 수 "
                          "없다. ② 중단", phase="front")
        return False
    # 전송 성공은 "보냈다"까지다. **접혔는지는 잰다.** arm_safe 가 True 인데 팔이 37cm
    # 나와 있던 것이 이번 사고이므로, 여기서만은 플래그가 아니라 측정을 믿는다.
    # 🔴 단 **한 번 재고 끝내지 않는다**(2026-09-30) — 위 _ARM_STOW_WAIT_SEC 주석 참조.
    #    0.423m → 0 은 몇 초가 걸리는데 명령 직후에 잰 값으로 거부해 여정이 여기서 멈췄다.
    #    거부 자체는 옳았다. 틀린 것은 **언제 쟀는가** 뿐이라 판정은 그대로 두고 시점만 민다.
    def _arm_progress(_el, _why):
        _auto_set("② 문앞정렬", f"팔 수납 중... ({_el:.0f}초 — {_why})",
                  wait=False, phase="front")
    _arm_ok, _arm_why = _elev_wait_arm_stowed(on_progress=_arm_progress)
    if _arm_why is None:
        return False          # 대기 중 취소 — _auto_hold 가 False 일 때와 같은 모양으로 끝낸다
    if not _arm_ok:
        _auto_notify("팔이 접혔는지 확인되지 않아 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", f"🚨 팔 수납 미확인 — {_arm_why}. ② 주행 거부", phase="front")
        return False
    _log("AUTO", f"② 주행 전 {_arm_why}")
    # ── ② 이동: Nav2 → ④⑥ 과 같은 좌표 안무로 되돌린다 (2026-11-18) ──────────
    # 🔴 왜 되돌리나 — 2026-11-18 실기. 같은 로봇이 **잣대에 따라 10배 갈렸다.**
    #   ② (Nav2, 지도/AMCL 폐루프): 3층에서 13cm·52° 를 남기고 60초 내내 못 좁혀 실패.
    #     같은 좌표가 5층에서는 9초에 됐다 — 수렴이 운에 달렸다는 뜻이다.
    #   ④⑥ (이 안무, odom 실행 + 매 걸음 지도 재측정): 같은 시간대 47스텝 **전부**
    #     명령 대비 오차 1° 안. 명령 -62.6° → odom -62.9°, 명령 +73.3° → odom +74.2°.
    #
    #   원인은 하드웨어가 아니라 잣대다. 같은 여정 600표본에서 AMCL 불확실도는
    #   위치 1σ 17.8cm / 방향 1σ 7.4° 인데 Nav2 목표는 3cm / 2.87° 다(6배·2.6배 조임).
    #   게다가 AMCL 은 update_min_d 0.15 / update_min_a 0.1(5.73°) 라 **마지막 접근
    #   구간에서는 보정을 아예 안 낸다.** 그러니 오차 부호가 잡음 폭으로 뒤집히고
    #   로봇은 충실하게 좌우로 왕복한다(실측: 135.0° → 142.7° → 136.5°).
    #   ⚠ Nav2 가 고장난 게 아니다 — 끊지 않고 계속 재는 구조가 이 잡음과 안 맞는다.
    #     안무는 **한 걸음 가고 서서 다시 재므로** 같은 잡음에도 안 떤다.
    #
    # ■ 바뀌는 것은 ② 뿐이다
    #   · Nav2 파라미터는 하나도 안 건드린다 — 탑승지점·목적지 주행은 그대로다
    #     (xy 0.03 / yaw 0.05 유지. 사용자 결정 2026-11-18: "방향 0.05가 맞다").
    #   · 덤으로 /cmd_vel 주인이 ①~⑥ 내내 엘베앱 하나가 된다. 종전에는 ② 에서만
    #     Nav2 에 넘겼다 받아왔고, 그 토픽에는 중재자가 없다(실측 퍼블리셔 8~9개).
    #     아래 _grant_elev_lease(False)/(True) 왕복과 [GUARD] 두 번 뒤집기가 사라진다.
    #
    # ■ 팔 수납 확인은 **위에 그대로 남긴다 — 빼지 마라.**
    #   엘베앱 /scene 은 수납 goal 을 _send_goal(비블로킹)로 쏘고 **기다리지 않고**
    #   _run_scene_moves 스레드를 띄운다. 그래서 _auto_scene_step 만 부르면 팔이
    #   뻗은 채로 베이스가 출발한다 — 2026-09-30 사고(팔 37cm 로 23초 주행) 그대로다.
    #   위 _elev_scene(1, move=False) + _elev_wait_arm_stowed() 가 그 사이를 막는다.
    #
    # ■ _elev_scene(1) 이 두 번 나가는 것은 의도된 것이고 안전하다
    #   엘베앱 /scene 은 prev != n 일 때만 누적을 리셋하는데, 여기서는 위 호출로
    #   이미 scene=1 이라 prev == n 이다 → **누적 리셋이 두 번 일어나지 않는다.**
    #   같은 씬 재클릭의 '정지' 분기도 _auto_busy 가 True 일 때만이라 안 걸린다
    #   (여기는 move=False 였으므로 안무가 돈 적이 없다). 수납 자세가 한 번 더
    #   나가지만 팔은 이미 그 자리라 무동작이다.
    #
    # ■ 좌표로 간다 — 고정 거리가 아니다
    #   목표는 scene_targets.yaml "1"(-48.228, 5.224, 83.3°) = location.yaml 문앞.
    #   SCENE_MOVES 의 70cm 는 이동량이 아니라 **클램프 중심**이다(좌표가 시킨 양이
    #   거기서 ±40cm 를 벗어나면 측위가 틀렸다고 보고 안 움직인다).
    #   씬1 은 SCENE_COORD_FALLBACK 에 없다 — 클램프에 걸리면 맹목 주행이 아니라
    #   **멈춘다.** 폴백이 있는 것은 ⑥ 뿐이다.
    #
    # ■ 되돌리려면: 이 블록을 지우고 2026-11-18 이전 판(Nav2 /goto + _auto_wait_arrival
    #   + _nav_release_wheels + 리스 왕복)으로 복구한다. 커밋 하나다.
    #   합격선(9/9 3단 기준선): 잔여 0.100m / yaw +2.4° / 회전 13회 297° 를 이겨야 한다.
    #   오늘 Nav2 성적은 2회 중 1회 성공(1.9cm/+1.8°) · 1회 실패(12.7cm/+53.2°, 60초)다.
    ok_f, _why_f, _res_f = _auto_scene_step(
        "② 문앞정렬", 1,
        "문 앞으로 이동 중... 로봇이 멈추면 '다음'이 열립니다",
        "② 문앞정렬 — 안무가 시작되지 않았습니다. 다 왔으면 '다음'", "front")
    return ok_f


def _scene_res_txt(res):
    """실행 기록의 **잔여값만** 사람이 읽는 한 줄로. 좌표 목표가 없는 씬은 빈 문자열.

    사유(reason)는 일부러 넣지 않는다 — 부르는 쪽이 이미 '완료 ✅' / '⚠ 미달' 같은
    말을 붙이므로 여기서도 붙이면 "완료 — 완료 — 잔여…" 처럼 겹친다. 사유가 필요한
    자리(미달·강제)는 부르는 쪽에서 직접 붙인다."""
    res = res or {}
    if res.get("dist_m") is None:
        return ""
    return (f"잔여 위치 {res['dist_m']:.3f}m 방향 {res['yaw_deg']:+.1f}° "
            f"횡 {res['lat_cm']:+.1f}cm")



_EXIT_WHY = {"stall":   "후진이 멈췄습니다",
             "timeout": "제한 시간을 넘겼습니다",
             "cancel":  "취소되었습니다",
             "noapp":   "엘리베이터 앱 응답이 없습니다",
             "fail":    "목표 자세까지 가지 못했습니다",
             "noanmu":  "하차 동작이 시작되지 않았습니다",
             "forced":  "사람이 대기를 강제로 넘겼습니다 — 하차는 확인되지 않았습니다",
             "post":    "엘리베이터 앱에 하차 명령이 전달되지 않았습니다",
             "noseq":   "하차 동작이 접수되지 않았습니다"}


def _exit_failed(reason: str, cur, res=None):
    """⑥ 하차 미완료 — 여기서 여정을 끊고, 사람이 로봇을 빼낼 수단을 남긴다.

    _auto_abort_elev()를 부르지 않는다: 그건 엘베앱을 종료시켜 조종 패드·상태·
    유일한 구조 경로를 통째로 없앤다. 하차 실패는 '정리하고 끝낼' 상황이 아니라
    '사람이 개입해 로봇을 빼내야 할' 상황이다.

    리스도 반납하지 않는다(noapp 제외). 반납하면 authority=False가 되어 엘베앱
    패드의 /step_move가 _manual_step 첫 줄에서 거부된다 — 문턱에 낀 로봇을 빼낼
    유일한 수단이 사라진다. 회수 상태에서 가드가 돌아오는 것은 안전 이득이 아니다:
    라이다 가드는 별도 브레이크가 아니라 _manual_step 안의 여유거리 검사일 뿐이라
    authority가 False면 검사할 이동 자체가 없다.

    가드는 따로 복원하지도 않는다 — 리스 유지 = 하트비트(2s) 유지인데, 엘베앱
    /authority POST가 하트비트마다 guard_off=True로 되돌린다. 하트비트를 멈추면
    deadman(LEASE_TTL 6s)이 제어권을 회수해 구조 경로가 사라진다. 가드보다
    구조 경로가 우선이다.

    noapp만 예외다: 앱이 죽었으면 리스는 이미 물리적으로 소멸했고, 여기서
    _rescue_hold를 세우면 하트비트가 살아남아 앱 재기동 시 조용히 재부여하는
    유령 갱신이 된다. 그 경우엔 finally의 정상 반납 경로로 보낸다.

    통보에는 형용사가 아니라 숫자를 싣는다 — 구조하러 오는 사람에게 필요한 건
    '완료되지 않았다'가 아니라 '어디까지 나왔나'다. 2026-09-09 부터 목표가 하드코딩
    거리가 아니라 좌표이므로 '목표까지 몇 cm 남았나'(scene_result.dist_m)를 먼저 쓰고,
    그 값이 없을 때(stall·noanmu 등 기록이 안 닫힌 경우)만 누적 진행량으로 적는다.

    TODO(무인 운전): 실전에는 화면을 보는 조작자가 없다 — 로봇을 잡고 있는 사람이
    시각장애인이다. 지금 이 함수의 종착점은 '제어권을 유지한 채 여정 중단'이고,
    그건 조작자가 패드로 빼내 주기를 전제한다. 무인이면 여기서 **음성 안내**가
    나가야 한다(현재 위치·상황·무엇을 해야 하는지). 호출 지점은 아래 _auto_notify
    자리다 — 문구와 TTS 경로는 별건으로 정한다. 이 함수를 최종형으로 보지 마라."""
    global _rescue_hold
    # 무엇보다 먼저 바퀴를 멈춘다. 구코드는 3초 뒤 리스를 반납해 엘베앱
    # _revoke_authority가 _step_abort + Twist() 정지를 대신 해줬다 — 우연히
    # 멈추고 있었던 것이다. 리스를 유지하는 이 경로에는 그 회수가 없으므로
    # 명시적으로 멈추지 않으면 안무 스레드가 남은 후진을 계속한다.
    # "로봇이 걸쳐 있으니 도움을 요청하세요"라고 통보한 뒤 로봇이 계속
    # 움직이면, 구조하러 온 사람이 움직이는 로봇을 만난다 — 사람을 태운 채로.
    # noapp도 예외를 두지 않는다: noapp은 연속 2회 무응답에서 나온 '추정'이지
    # 사망 증명이 아니다. 앱이 살아 있는데 느렸던 경우가 정확히 멈춰야 할
    # 경우이고, 정말 죽었으면 POST가 실패할 뿐 해가 없다.
    # 🔴 2026-11-18 — 응답을 버리지 않는다. `/step_stop` 은 `_step_abort` 를 세울 뿐이고
    #   **누르기 시퀀스는 그 깃발을 안 본다**(런스톱만 듣는다). 그래서 엘베앱이
    #   `stopped_press=False` 를 같이 돌려준다. 종전에는 `is not None` 만 봐서
    #   "전송됨 — 중단" 이라고 적었는데, 팔이 버튼으로 나가는 중이면 그 말이 틀렸다.
    _sr = _elev_post("/step_stop", {}, timeout=3)
    _log("AUTO", "⑥ 하차 실패 → 베이스 정지 요청 " +
                 ("전송됨(_step_abort) — 안무·현재 스텝 중단"
                  if _sr is not None else "🚨 전송 실패 — 로봇이 계속 움직일 수 있다")
                 + ("" if not (_sr or {}).get("pressing") else
                    "  🚨 단 **누르기 진행 중이라 팔은 안 선다** — "
                    f"{(_sr or {}).get('press_status')} · 즉시 세우려면 런스톱"))
    moved = f"{abs(cur):.0f}cm" if isinstance(cur, float) else "확인 불가"
    _d    = (res or {}).get("dist_m")
    # cur 도 dist_m 도 없을 수 있다 — 첫 폴링 전에 강제·취소가 들어오거나, /scene
    # 전송 자체가 실패해 실행 기록이 없는 경우다. 그때 "확인 불가 후진한 상태입니다"
    # 로 문장이 깨지지 않게 갈래를 셋으로 둔다(구조하러 오는 사람이 읽는 문장이다).
    where = (f"목표까지 {_d * 100:.0f}cm 남은 상태" if isinstance(_d, (int, float))
             else f"{moved} 후진한 상태" if isinstance(cur, float)
             else "진행량을 확인할 수 없는 상태")
    why   = _EXIT_WHY.get(reason, reason)
    if reason != "noapp":
        _rescue_hold = True
    # TODO(무인 운전): 아래 _auto_notify 가 음성으로도 나가야 한다. 위 독스트링 참고.
    _auto_notify(f"하차가 끝나지 않았습니다 — {where}입니다. "
                 f"{why}. 로봇이 엘리베이터에 걸쳐 있을 수 있으니 도움을 요청하세요")
    _log("AUTO", f"⑥ 하차 미완료({reason}) {where} (누적 진행 {moved}) — "
                 + ("제어권 유지(구조용 조종 패드 보존) — 엘베앱 종료 시 해제"
                    if reason != "noapp" else "앱 응답 없음 — 리스는 이미 소멸"))
    _auto_set("오류", f"🚨 하차 미완료({reason}) — {where} · 여정 중단"
                      + (" · 제어권 유지, 엘베앱 조종 패드로 빼낼 것"
                         if reason != "noapp" else ""))


# 🔴 2026-11-13 — **여정 시작부에 위치 검사가 한 줄도 없었다.**
#   그래서 로봇이 캐빈 안인 채로 여정을 부르면 첫 동작이 `/goto`(Nav2)다:
#     dest_floor ≠ 현재층 → `/goto 엘리베이터 탑승지점`  = 캐빈에서 복도로 몰고 나간다
#     dest_floor = 현재층 → `/goto <호실>`              = 캐빈에서 호실로 몰고 나간다
#   ④⑤⑥ 가 Nav2 를 쓰지 않는 이유가 정확히 그것이다 — footprint 뒤 0.9m 꼬리는
#   footprint_clearing 으로 **동반자를 코스트맵에서 지우는** 장치라, 캐빈에서 Nav2 로
#   나가면 로봇을 잡고 있는 시각장애인이 '없는 것'이 된다(location.yaml 문앞 주석).
#   들어오는 입구는 사고가 아니라 **정상 절차**다: ④/⑤ 구조 모드의 해제 방법이
#   "엘베앱을 끄면 해제됩니다" 라서, 운영자가 그렇게 풀면 로봇은 캐빈 안인데 여정은
#   없는 상태가 된다. 그 다음 호출이 이 경로다.
#
# 반경 90cm 의 근거 — 캐빈 자리(scene_targets "3")에서 가장 가까운 **다른** 지점:
#     ② 문앞 / ⑥ 하차목표  187.8cm   · 복도 탑승지점 209.6cm · 하차지점 216.5cm
#   90cm 는 가장 가까운 187.8cm 의 절반(93.9cm)보다 작다. AMCL↔TF 실측 어긋남 최대
#   193mm(scene_targets 헤더)를 빼도 168cm 가 남아 **문앞을 캐빈으로 오인할 수 없다.**
#   반대 방향 한계도 적는다: 캐빈 폭이 152cm 라 안에서 목표에서 90cm 넘게 떨어져 설 수
#   있고, 그러면 이 게이트가 **놓친다**. 놓치면 기존 동작(=오늘)으로 떨어진다 — 이
#   게이트는 거부만 더하지 새 동작을 강요하지 않는다. 완화이지 보장이 아니다.
_CABIN_START_RADIUS_M = 0.90


def _cabin_target():
    """scene_targets.yaml "3"(④ 캐빈 안 = 버튼 패널 앞)의 (x, y). 못 읽으면 None.

    엘베앱이 소유한 파일을 **읽기만** 한다 — 목표가 옮겨지면 이 판정도 같이 옮겨져야
    하므로 값을 복사해 두지 않는다(복사하면 조용히 갈라진다)."""
    try:
        # 🔴 `import yaml` 은 **함수 안**에서 한다 — 이 파일은 모듈 최상위에 yaml 도 math 도
        #   import 하지 않는다(_loc·_load_exit_point 가 같은 모양). 2026-11-13 하네스가
        #   `NameError: _yaml` 을 잡았고, except 가 그것을 삼켜 **게이트가 영구 '모름'**
        #   이었다 — 죽은 가드는 없는 가드보다 나쁘다.
        import yaml as _yaml
        _t = (_yaml.safe_load(open(THIS_DIR / "elevator_button_press/scene_targets.yaml",
                                   encoding="utf-8")) or {}).get("targets") or {}
        _c = _t.get("3") or {}
        return float(_c["x"]), float(_c["y"])
    except Exception as e:
        _log("AUTO", f"캐빈 좌표(scene_targets \"3\")를 읽지 못했다 — {type(e).__name__}: {e}")
        return None


def _in_cabin():
    """측위가 캐빈 안을 가리키나. (판정, 사유) — 판정은 True / False / **None(모름)**.

    🔴 None 은 "아니다"가 아니다. 호출부는 None 에서 **기존 동작**으로 간다.
    ⚠ 자세 출처는 `/amcl_pose` 다(대시보드는 TF 를 안 본다). 그 값은 update_min_d/a
      때문에 **정지 중에는 갱신되지 않는다** — 즉 낡은 값이다. 이 용도에서는 그게
      오히려 맞다: 마지막으로 *움직여서 도착한* 자리가 캐빈이면 가만히 있는 지금도
      캐빈이다. 다만 전원이 꺼졌다 켜졌거나 누가 로봇을 밀었으면 틀린다 — 그래서
      이 판정만으로 움직이지 않는다(호출부가 사람 확인을 받는다)."""
    tgt = _cabin_target()
    if tgt is None:
        return None, "캐빈 좌표를 읽을 수 없다"
    x, y = _robot_pose.get("x"), _robot_pose.get("y")
    if x is None or y is None:
        return None, "측위 좌표가 아직 없다"
    d = _math_auto.hypot(x - tgt[0], y - tgt[1])
    age = time.monotonic() - (_ready.get("amcl") or 0)
    return (d <= _CABIN_START_RADIUS_M,
            f"캐빈 목표에서 {d*100:.0f}cm (기준 {_CABIN_START_RADIUS_M*100:.0f}cm · "
            f"측위는 {age:.0f}초 전 값)")


def _elev_app_up_and_lease(reason: str) -> bool:
    """엘베앱 기동 + 제어권 리스 부여. 성공 True, 실패면 화면·음성을 남기고 False.

    🔴 **두 곳이 같은 절차를 써야 한다**(여정 시작, 그리고 캐빈에서 시작한 하차).
    종전에는 _auto_run 안에 인라인이었고, 캐빈 경로를 붙이면서 복사하면 둘이
    조용히 갈라진다 — 특히 아래 `_nav_release_wheels` 게이트가 한쪽에서만 빠지면
    2026-09-30(팔 뻗은 채 Nav2 주행)과 같은 모양이 된다. 그래서 함수로 묶었다."""
    global _elev_started_mono
    _auto_set("엘베시작", "엘리베이터 앱 시작 + 제어권 부여...", phase="app")
    if not _elev_app_running():
        proc = subprocess.Popen(
            [sys.executable, "-u", str(THIS_DIR / "elevator_button_press/main.py")],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        _procs["elevator"] = proc
        _elev_started_mono = time.monotonic()   # 고립 판정 유예 기준(=기동 시각)
        _jr("proc", "elev", proc.pid, str(THIS_DIR / "elevator_button_press/main.py"))
        threading.Thread(target=_capture, args=(proc, "ELEV"), daemon=True).start()
    if not _wait_elev_app_up(20):
        _auto_set("오류", "엘베앱 기동 실패")
        return False
    # 🔴 첫 제어권 부여도 같다 — 승차지점 '도착'은 xy 만 본 판정이라 Nav2 가 아직
    #    제자리 회전 중일 수 있다(A2). 확인 못 하면 제어권을 주지 않는다.
    if not _nav_release_wheels(True, reason):
        _auto_notify("로봇이 멈췄는지 확인하지 못해 안내를 종료했습니다. 도움을 요청하세요")
        _auto_set("오류", "🚨 Nav2 가 바퀴를 놓았는지 확인 못 함 — 엘베앱 제어권 부여 거부")
        return False
    if not _grant_elev_lease(True, reason):
        _auto_set("오류", "제어권 부여 실패 — 여정 중단")
        return False
    return True


def _auto_cabin_start_exit(dest, dest_floor, why: str) -> None:
    """여정 시작 시 로봇이 캐빈 안 — **Nav2 로 내보내지 않고** 먼저 하차한다.

    🔴 움직이기 전에 **사람 확인을 두 번** 받는다(여기 1회 + 하차의 문열림 1회).
       측위 하나로는 "엘리베이터 안"을 보장할 수 없고(위 _in_cabin 주석), 오판으로
       하차를 돌리면 복도에서 **눈 없는 187.5cm 후진**이 된다. 로봇을 잡고 서 있는
       사람은 자기가 엘리베이터 안인지 **안다** — 그 사람이 두 번째 증인이다.
       그래서 문구가 "엘리베이터 안이 맞으면" 으로 조건부다.

    🔴 **층 확정을 푼다.** 좌표가 다섯 층 공용이라(floors-share-one-map) 위치는
       "어떤 캐빈 안"만 말하고 몇 층인지는 못 말한다. 게다가 엘베앱이 죽어 있던
       사이에 **다른 사람이 엘리베이터를 탔을 수 있다** — `_auto_exit_cabin_unmoved`
       가 기대는 "엘베가 안 움직였으니 탔던 층" 전제가 여기서는 성립하지 않는다.
       그래서 하차 **전에** 미리 푼다: 하차가 중간에 실패해도 '모름'으로 남아야 한다.
       푼 뒤에는 대시보드가 '층 ?' 로 보이고 다음 엘베 여정은 스스로 거부된다 —
       사람이 층을 확정하면 복도에서 정상 시작이다. (별도 음성 안내는 넣지 않는다)

    이어하기(⑤부터 재개)는 하지 않는다: 층 버튼을 이미 눌렀는지 기록하는 곳이 한
    군데도 없고, **켜진 버튼을 다시 누르면 호출이 취소된다**(사용자 확정). 추측이
    들어가는 재개보다 한 번 더 타는 쪽이 낫다."""
    global _floor_confirmed
    _log("AUTO", f"🛗 여정 시작 보류 — 측위가 캐빈 안을 가리킨다 ({why}). "
                 f"Nav2 주행을 내지 않는다 [목적지 {dest}={dest_floor}층]")
    _jr("gate", "start_in_cabin", dest=dest, dest_floor=dest_floor, why=why,
        floor=_current_floor, pose=_jr_pose())
    _auto_set("확인", f"🛗 로봇이 엘리베이터 안으로 보입니다 ({why}) — 주행 전에 먼저 "
                      "나가야 합니다. 엘리베이터 안이 맞으면 '다음'",
              wait=True, phase="board")
    _auto_notify("로봇이 엘리베이터 안에 있는 것 같습니다. 먼저 나가겠습니다. "
                 "엘리베이터 안이 맞으면 손잡이 버튼을 눌러 주세요")
    if not _auto_wait_confirm(timeout=AUTO_SELF_PRESS_SEC):
        _auto_notify("확인이 없어 안내를 시작하지 않았습니다. 도움을 요청하세요")
        _auto_set("오류", "🛗 캐빈 안 추정 — 사용자 확인 없음. 주행·하차 둘 다 하지 않았다")
        _log("AUTO", "🛗 캐빈 시작 — 확인 없음. 아무것도 움직이지 않았다(fail-closed)")
        return
    if not _elev_app_up_and_lease("캐빈에서 시작 — 하차 먼저"):
        return
    _floor_confirmed = False
    _log("AUTO", f"🗺 층 확정 해제 — 캐빈에서 시작했고 그 사이 엘베가 움직였는지 모른다 "
                 f"(표시층 {_current_floor} 는 유지, 확정만 품)")
    try:
        _elev_post("/floor", {"floor": _current_floor, "confirmed": False}, timeout=2)
    except Exception:
        pass
    _auto_exit_cabin_unmoved(dest_floor, "여정 시작 시 로봇이 캐빈 안이었다")


def _auto_wait_next(timeout, ignore_cancel: bool = False):
    """'다음' 대기. ignore_cancel=False 면 평소 경로(_auto_wait_confirm) 그대로다.

    🔴 ignore_cancel=True 는 **이미 취소된 뒤**에 쓴다. `_auto_wait_confirm` 은 첫 줄에서
       cancel 을 보고 바로 False 를 돌려주므로, 취소된 여정이 "나갈까요?"를 물을 수 없다.
       그래서 그 경우만 cancel 을 무시하고 **confirm_n 이 바뀌는 것**을 기다린다.
       waiting 플래그를 안 보는 이유는 `/auto_cancel` 이 그것도 내리기 때문이다 —
       두 번째 당김이 '하차 승인'으로 읽히면 "멈춰"라고 당긴 사람을 움직이게 한다.
       멈춤(paused)은 그대로 존중한다 — 멈춤 중에는 /auto_confirm 이 접수되지 않으므로
       번호가 오르지 않고, 여기서도 자동으로 기다리게 된다."""
    if not ignore_cancel:
        return _auto_wait_confirm(timeout=timeout)
    with _auto_lock:
        n0 = _AUTO.get("confirm_n", 0)
        _AUTO["waiting"] = True
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        with _auto_lock:
            if _AUTO.get("confirm_n", 0) != n0:
                _AUTO["waiting"] = False
                return True
        time.sleep(0.2)
    return False


def _auto_abort_elev():
    """여정 취소 시 안전 정리: 엘베앱 종료(→제어권 회수→가드 복구)."""
    _auto_set("취소", "여정 취소됨 — 엘베앱 종료·제어권 회수")
    _http_self("/elevator_app", {"running": False})


def _auto_cancel_in_cabin(dest_floor, where: str):
    """캐빈 안에서 여정이 끊겼다 — **엘베앱을 죽이지 않는다.**

    🔴 왜. 종전에는 ⑤·이동중·⑥ 의 모든 중단이 `_auto_abort_elev()` 로 갔다 =
    엘베앱 SIGTERM. 그러면 제어권이 회수되고 **조종 패드가 사라진다** — 로봇과
    사용자는 캐빈 안에 남는다. ④(진입)와 ⑥(하차)은 2026-10-12 에 이미 이 비대칭을
    없애고 `_rescue_hold` 로 앱을 살려 뒀는데, **그 사이 단계들만 빠져 있었다.**

    🔴 그리고 이 자리의 '취소'는 대부분 **손잡이 당김**이다. 당김은 화면 ✖ 취소와
    같은 신호로 묶여 있었지만 뜻이 다르다 — `_handle_pull` 주석이 "눈 없는 유일한
    정지 수단"이라고 적어 둔 그 입력이고, 시각장애인이 놀라서 당기면 결과가
    "엘리베이터에 갇힘"이 됐다. (사용자 승인 2026-11-13)

    그래서: 바퀴를 멈추고 → 제어권을 유지하고 → **나갈 길을 음성으로 제시**한다.
    당김은 "멈춰"이지 "나가자"가 아니므로 후진을 자동으로 시작하지 않는다.
    손잡이 **버튼**('다음')을 받으면 하차한다 — 층은 확정하지 않는다
    (`_auto_exit_cabin_unmoved` 와 같은 규칙: 엘베가 안 움직였으니 탔던 층이다).

    확인이 없으면 **멈춘 채로 끝낸다** — 제어권을 유지하므로 운영자 패드가 남고,
    이것이 종전(앱 종료)보다 나쁠 수 없는 이유다."""
    global _rescue_hold
    _rescue_hold = True
    # 🔴 2026-11-18 — 응답을 버리지 않는다. `/step_stop` 은 `_step_abort` 를 세울 뿐이고
    #   **누르기 시퀀스는 그 깃발을 안 본다**(런스톱만 듣는다). 그래서 엘베앱이
    #   `stopped_press=False` 를 같이 돌려준다. 종전에는 `is not None` 만 봐서
    #   "전송됨 — 중단" 이라고 적었는데, 팔이 버튼으로 나가는 중이면 그 말이 틀렸다.
    _sr = _elev_post("/step_stop", {}, timeout=3)
    _log("AUTO", f"⏹ 캐빈 안 중단 [{where}] — 바퀴 정지 요청 "
                 + ("전송됨" if _sr is not None else "🚨 전송 실패")
                 + ("" if not (_sr or {}).get("pressing") else
                    "  🚨 누르기 진행 중 — 팔은 안 선다(런스톱만)")
                 + " · 엘베앱 유지(조종 패드 보존) · 층 확정 안 함")
    _jr("gate", "cancel_in_cabin", where=where, dest=dest_floor, floor=_current_floor)
    _auto_notify("안내를 멈췄습니다. 엘리베이터 안입니다. "
                 "나가려면 손잡이 버튼을 눌러 주세요")
    _auto_set("멈춤", f"⏹ {where} 중단 — 로봇이 엘리베이터 안에 있습니다. "
                      "'다음' = 하차(층 이동 없음) · 제어권 유지(조종 패드 보존)",
              wait=True, phase="ride")
    if not _auto_wait_next(AUTO_SELF_PRESS_SEC, ignore_cancel=True):
        _auto_notify("엘리베이터 안에 멈춰 있습니다. 도움을 요청하세요")
        _auto_set("오류", f"🚨 캐빈 안 정지 유지 [{where}] — 하차 확인 없음 · "
                          "제어권 유지(조종 패드 보존). 엘베앱을 끄면 해제됩니다")
        _log("AUTO", f"캐빈 안 중단 [{where}] — 하차 확인 없음, 후진 내지 않음. _rescue_hold=True")
        return
    _auto_exit_cabin_unmoved(dest_floor, f"{where} 중단 뒤 사용자 하차 요청",
                             ignore_cancel=True)


def _auto_exit_cabin_unmoved(dest_floor, why: str, ignore_cancel: bool = False):
    """2단계 — 층 버튼을 누르지 못한 채 **엘리베이터에서 나온다.**

    🔴 왜 생겼나. 종전 결말은 `_auto_abort_elev()` 하나였다 — 엘베앱을 종료하고
    여정을 끝낸다. 그러면 **로봇과 사용자가 캐빈 안에 남고**, 조종 패드까지 같이
    사라진다. 시각장애인이 혼자 엘리베이터에 갇히는 것이 이 소프트웨어의 최악
    결말이고, '탔던 층 복도' 는 거기보다 낫다. (사용자 승인 2026-11-12)

    🔴 **층을 확정하지 않는다.** 층 버튼을 누르지 못했으니 엘리베이터는 움직이지
    않았고 로봇은 **탔던 층** 에 그대로 있다. 그래서 정상 ⑥ 경로의 꼬리를 한 줄도
    타지 않는다 — `_current_floor = dest_floor` / `_floor_confirmed = True` /
    지도 전환 / `/goto`. 그 꼬리의 근거는 "사람이 귀로 듣고 목적층에 내렸다"(2026-09-11
    사용자 결정)인데 여기서는 그 전제가 **거짓**이다. 타면 CLAUDE.md 뿌리 B
    (틀린 층에 "도착" 선언)가 되고, 전 층 좌표가 같아서 AMCL 이 반박해 주지도 않는다
    (floors-share-one-map). 그래서 이 함수는 여정을 **성공으로 닫지 않는다** —
    사용자에게 "층 이동은 하지 못했다"고 말하고 끝낸다.

    문 — 로봇은 캐빈 문이 열렸는지 **모른다**. `door_open` 기준선(`door_base`)은
    씬 ③(복도)에 들어갈 때 재고 캐빈 안에서는 유효하지 않다. 그래서 묻는다:
    문열림을 눌러 달라고 하고 확인을 기다린다.
    로봇이 문열림을 스스로 누르지는 **않는다** — 방금 이 캐빈에서 정렬이
    ALIGN_TRY_MAX 회 실패했고 절대 예산(BASE_TRAVEL_HARD_MAX)도 썼다. 즉시 재실패하고
    몇 분을 버리는데, 그 사이 사용자는 계속 서 있다.

    실패하면 **오늘과 같은 결말**이다 — 문을 열어 줄 사람이 없으면 후진을 아예 내지
    않고, 내고도 못 나오면 `_exit_failed` 로 간다(제어권 유지 = 구조용 조종 패드 보존).
    즉 이 경로는 오늘보다 나빠질 수 없다: 성공하면 밖, 실패하면 오늘 그 자리다."""
    global _rescue_hold
    _log("AUTO", f"⑤→2단계 캐빈 탈출 시작 — {why} (층 이동 없음 · 층 확정 안 함)")
    _jr("gate", "exit_unmoved", dest=dest_floor, why=why, floor=_current_floor)
    _auto_set("⑤ 층선택",
              f"🚪 {dest_floor}층 버튼을 누르지 못했습니다 — 엘리베이터에서 나갑니다. "
              "'문열림' 을 누르고 문이 열리면 '다음'", wait=True, phase="moving")
    _auto_notify(f"{dest_floor}층 버튼을 누르지 못했습니다. 엘리베이터에서 나가겠습니다. "
                 "문열림 버튼을 누르고, 문이 열리면 손잡이 버튼을 눌러 주세요")
    if not _auto_wait_next(AUTO_SELF_PRESS_SEC, ignore_cancel):
        if _AUTO.get("cancel") and not ignore_cancel:
            # 사람이 명시적으로 취소했다 — 그 판단을 뒤집지 않는다.
            _auto_notify("안내를 종료했습니다")
            _auto_abort_elev()
            _auto_set("취소", "여정 취소 — 로봇이 엘리베이터 안에 있습니다")
            return
        # 문을 열어 줄 사람이 없다. **닫힌 문으로 후진하지 않는다** — 후진 라이다
        # 가드에 맡기지 않고 여기서 멈춘다(가드는 별도 브레이크가 아니라 여유거리
        # 검사일 뿐이고, ⑥ 은 guard_off=True 로 돈다).
        _rescue_hold = True
        _auto_notify("엘리베이터에서 나가지 못했습니다. 도움을 요청하세요")
        _auto_set("오류", "🚨 캐빈 탈출 포기 — 문열림 확인 없음 · 제어권 유지(조종 패드 보존)")
        _log("AUTO", "⑤→2단계 — 문열림 확인 없음 → 후진 내지 않음(닫힌 문 위험). 제어권 유지")
        return
    # 팔은 ⑤ 에서 뻗지 않았을 것이다(정렬만 하다 실패) — 그래도 **재서** 확인한다.
    # 이 게이트의 근거는 2026-09-30 사고다: arm_safe=True 를 믿고 팔 37cm 로 23초 달렸다.
    _ok, _why = _elev_arm_stowed()
    if not _ok:
        _http_self("/stow_arm", {})
        _ok, _why = _elev_wait_arm_stowed()
    _log("AUTO", f"⑤→2단계 하차 직전 팔 상태 — {_why}")
    if not _ok:
        _rescue_hold = True
        _auto_notify("팔이 안전한지 확인되지 않아 움직이지 않습니다. 도움을 요청하세요")
        _auto_set("오류", "🚨 팔 수납 미확인 — 캐빈 탈출 거부 · 제어권 유지")
        return
    if not _auto_hold("⑥ 하차(층 미이동)"):
        _auto_abort_elev()
        return
    if ignore_cancel:
        # 🔴 취소를 **해제한다.** 사용자가 "멈춰"(당김) 뒤에 "나가자"(버튼)를 눌렀으니
        #   스스로 취소를 뒤집은 것이다. 해제하지 않으면 `_elev_wait_exit_done` 이 첫
        #   검사에서 cancel 을 보고 즉시 "cancel" 을 돌려줘 — **후진을 시작하자마자
        #   멈춘다.** 그게 제일 나쁜 결말이다(문턱에 걸친 채 정지).
        #   여정을 되살리는 것이 아니다: 이 함수는 하차만 하고 끝나고, _auto_run 의
        #   finally 는 cancel 을 읽지 않는다(리스는 _rescue_hold 로만 판단).
        with _auto_lock:
            _AUTO["cancel"] = False
        _log("AUTO", "⑥ 하차(층 미이동) — 사용자가 하차를 요청해 취소 플래그를 해제한다 "
                     "(당김=멈춰 → 버튼=나가자)")
    _auto_set("⑥ 하차", "하차(후진) 중... — 층 이동 없음", phase="exit")
    _sent, _seq = _elev_scene(5)
    if not _sent or _seq is None:
        # 정상 ⑥ 과 같은 처리 — /step_stop 이 먼저 나가고 구조 경로를 남긴다.
        _exit_failed("post" if not _sent else "noseq", None, None)
        return
    _r, _res, _cm = _elev_wait_exit_done(_seq)
    _jr("ev", "amcl", where="exit_unmoved", exit_reason=_r, pose=_jr_pose(),
        elev=_jr("elev_brief"))
    if _r not in ("done", "fallback"):
        _exit_failed(_r, _cm, _res)
        return
    # 🔴 나왔다. 여기서 **끝낸다** — 위 독스트링의 '꼬리를 타지 않는다'가 이 줄들이다.
    #    리스는 반납한다(라이다 가드 복구). 실패해도 로봇은 이미 캐빈 밖이라 기록만 남긴다.
    if not _grant_elev_lease(False, "캐빈 탈출(층 미이동)"):
        _log("AUTO", "🚨 캐빈 탈출 뒤 리스 반납 실패 — 가드 미복원 상태로 종료")
    _auto_abort_elev()          # 순서: abort 가 "취소" 문구를 세우므로 아래에서 덮는다
    _auto_notify("엘리베이터에서 나왔습니다. 층 이동은 하지 못했습니다. 도움을 요청하세요")
    _auto_set("오류", f"🚪 캐빈 탈출 완료({_r}) — {dest_floor}층 이동 실패 · "
                      f"탔던 층({_current_floor})에 있습니다 · 여정 종료")
    _log("AUTO", f"⑤→2단계 캐빈 탈출 완료({_r}) — 층 미이동. "
                 f"_current_floor={_current_floor} 확정={_floor_confirmed} 유지(건드리지 않았다)")

# ── 여정 활성 중 서버측 잠금 (2026-09-11 advisor §6) ────────────────────────────────
# UI 비활성만으로는 막히지 않는다 — 키보드 단축키(숫자키 5 = 엘베앱 토글), 열어 둔 옛 탭,
# 직접 POST 가 그대로 통과한다. 캐빈 안에서 엘베앱이 꺼지면 조종 패드가 사라지고, ② Nav2 구간에
# 제어권을 켜면 바퀴 주인이 둘이 되고, 장소 클릭은 여정의 Nav2 목표를 가로챈다.
# 여정 스레드 **자신의** 호출(_http_self·_http_self_json → /elevator_app 등)은 막으면 안 된다
# (8단계 엘베앱 종료·취소 정리가 스스로 막힌다). 그래서 내부 호출에만 붙는 헤더 토큰으로
# 가른다. 토큰은 프로세스마다 새로 만든다 — 밖에서 맞출 수 없다.
_JOURNEY_INTERNAL_HDR   = "X-Journey-Internal"
_JOURNEY_INTERNAL_TOKEN = os.urandom(16).hex()


def _journey_gate(what):
    """자동 여정이 도는 동안 여정을 흔드는 조작이면 (응답, 409), 아니면 None.

    여정이 끝나면(_AUTO.active=False) 전부 열린다 — ⑥ 하차 미완료의 구조 경로
    (_rescue_hold: 엘베앱 패드·제어권 토글)는 여정 스레드가 끝난 뒤에 쓰는 것이라 막히지 않는다.
    멈추는 경로(/auto_cancel)는 여기에 걸지 않는다."""
    if not _AUTO.get("active"):
        return None
    if request.headers.get(_JOURNEY_INTERNAL_HDR) == _JOURNEY_INTERNAL_TOKEN:
        return None
    step = _AUTO.get("step", "")
    err = "자동 여정 진행 중 — 취소 후 다시"
    _log("AUTO", f"⛔ 여정 중 조작 거부 — {what} [{step}] ({request.remote_addr})")
    _jr("reject", _AUTO.get("dest"), err, what=what, path=request.path, step=step,
        remote_addr=request.remote_addr)
    return jsonify(ok=False, error=err), 409


@_jr_traced("http_self")
def _http_self(path, payload):
    """대시보드 자기 자신(8080)의 라우트를 호출 (지도전환 등 재사용)."""
    try:
        import urllib.request
        urllib.request.urlopen(urllib.request.Request(
            f"http://localhost:8080{path}",
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json",
                     _JOURNEY_INTERNAL_HDR: _JOURNEY_INTERNAL_TOKEN},   # 여정 자신의 호출
            method="POST"), timeout=10)
        return True
    except Exception as e:
        _log("AUTO", f"{path} 호출 실패: {e}")
        return False


# /switch_map 핸들러의 최악 소요 ≈ 10s = _map_loaded_floor 의 파라미터 조회(timeout 2s)
# + load_map 대기(6.0s) + 엘베앱 /floor 통보(timeout 2s). (2026-11-11 이전에는 파라미터
# 조회가 `ros2 param get` 서브프로세스 5s 여서 최악 13s 였다. 평소 소요는 1.3~3.3s →
# 0.1~0.4s 로 줄었다 — 지도 로딩 자체만 남았다.) _http_self 의 10s 로는 정상 전환도
# 시간초과로 끊긴다(2026-09-11 verifier A3 재현: 10.05s 'timed out' 뒤 지도 전환은 뒤늦게 성공).
# 시간초과가 '실패'가 아니라 '아직 모름'이 되지 않게 핸들러 최악의 2배 넘게 둔다.
_SWITCH_MAP_TIMEOUT = 30.0


@_jr_traced("http_self_json")
def _http_self_json(path, payload, timeout):
    """_http_self 와 같은 POST 이지만 **응답 본문**을 돌려준다. (본문 dict | None, 오류 | None).

    _http_self 는 HTTP 200 이면 True 라서 {"ok": false} 를 성공으로 넘긴다. 판정이 본문에
    실리는 라우트(/switch_map — "map_server 서비스 없음"·"load_map 실패"가 200 으로 온다)는
    이걸 써야 한다. 4xx/5xx 도 본문을 읽는다(라우트가 사유를 싣는다)."""
    try:
        import urllib.request
        import urllib.error
        try:
            r = urllib.request.urlopen(urllib.request.Request(
                f"http://localhost:8080{path}",
                data=json.dumps(payload).encode(),
                headers={"Content-Type": "application/json",
                         _JOURNEY_INTERNAL_HDR: _JOURNEY_INTERNAL_TOKEN},   # 여정 자신의 호출
                method="POST"), timeout=timeout)
            raw = r.read()
        except urllib.error.HTTPError as he:
            raw = he.read()
        body = json.loads((raw or b"").decode() or "{}")
        return (body if isinstance(body, dict) else None), (None if isinstance(body, dict)
                                                             else "본문이 dict 아님")
    except Exception as e:
        _log("AUTO", f"{path} 호출 실패: {e}")
        return None, repr(e)

# 중단 지점은 전부 팔이 뻗어 있을 수 있는 자리인데 자동 수납은 하지 않는다
# (그리퍼 선행 닫기가 패널·문틀에 걸린다). 그 상태로 밀거나 수동주행하면
# 막으려던 충돌이 사람 손으로 다시 난다 — 운영자에게만 알린다.
_ARM_STOW_NOTE = ("팔이 뻗은 상태일 수 있음 — 대시보드 '팔 수납'(/stow_arm)으로 "
                  "넣은 뒤 밀거나 수동주행할 것")


# 🔴 "멈췄습니다" 를 쓰지 마라 — 화면의 '멈춤' 은 ▶ 재개로 풀리는 **가역 상태**
#   (`_AUTO["paused"]`, /auto_resume)이고, 아래 호출처들은 전부 `_auto_set("오류", …)`
#   + `return False` 로 끝나는 **비가역 종료**다. 2026-11-05 전수 확인: 멈춤 문구를 쓰던
#   19곳이 하나도 빠짐없이 종료였다. 시각장애인은 재개를 기다리는데 안내는 죽어 있었다.
#   그리고 음성의 어휘는 **"안내"** 다 — interface.py 의 MSG 전부가 그렇고(종료·시작·중지),
#   사용자가 듣는 말에 "여정" 은 한 번도 나오지 않는다("여정" 은 화면·로그의 말이었고
#   2026-11-05 사용자 결정으로 화면도 "안내" 로 맞췄다). 비가역이면 "안내를 종료했습니다".
def _auto_notify(msg: str, voice: bool = True, stow_hint: bool = False):
    """여정 거부·중단을 알린다. 조용히 멈추면 그게 또 무증상 실패다.

    운영자 로그는 언제나 남기고, voice=True면 같은 문장을 음성으로도 보낸다 —
    화면과 음성이 갈라지면 어느 쪽을 믿을지 모르게 되므로 문장을 공유한다.

    왜 이제 음성이 되나: interface에 낭독 전용 /say 명령을 뒀다. 별도
    kind='say' 이벤트라 사용자 발화(text)로 오인되지 않고, _handle_text의
    상태 게이트(NAV·LOCKED에서 즉시 return)를 타지 않는다. 낭독은 이벤트 루프
    스레드가 아니라 데몬 스레드에서 돈다 — 루프에서 동기로 재생하면 재생이
    끝날 때까지 버튼·당김·취소가 처리되지 않는다(모달이 Esc를 막던 것과 같은
    결함). 막는 것은 AudioGate가 아니라 루프 스레드를 물고 있는 동기 재생이다.
    그 스레드 안에서는 _say를 쓴다 — AudioGate가 재생 동안 마이크를 막아
    TTS 소리를 로봇이 자기 발화로 되받는 것을 방지한다.

    voice=False는 운영자 전용 통보다 — 시각장애인이 할 수 없는 조치(팔 수납)를
    음성으로 읽어주면 도움이 안 된다. stow_hint=True면 그 수납 안내를 운영자
    로그에만 덧붙인다(중단 지점은 팔이 뻗어 있을 수 있는 자리라서).

    _write 반환으로 전달 실패는 로그에 남지만, 성공해도 "stdin에 썼다"까지지
    "들렸다"는 아니다(전송성공≠완료)."""
    if not msg.strip():
        return          # 빈 통보는 화면에도 음성에도 의미가 없다
    _jr("ev", "notify", text=msg, voice=voice, stow_hint=stow_hint)
    _log("AUTO", f"🔊 여정 통보: {msg}")
    if stow_hint:
        _log("AUTO", f"↳ 운영자 안내: {_ARM_STOW_NOTE}")
    if not voice:
        return
    if not _write("iface", f"/say {msg}"):
        _log("AUTO", f"음성 전달 실패(iface 없음/죽음): {msg}")


def _auto_say(msg: str):
    """여정의 **진행 상황**을 음성으로 알린다 (운영자 로그에도 한 줄).

    `_auto_notify` 와 나눈 이유: 그쪽은 로그에 "🔊 여정 통보" 를 못 박는다.
    정상 진행을 그 함수로 보내면 중단 통보가 로그에서 섞여 사후 분석이 망가진다
    (현재 `_auto_notify` 호출 37곳이 거의 전부 실패 알림이다).

    왜 필요한가 (2026-11-18 실기): 엘베 구간 13:39:11~13:43:44 **4분 33초 동안**
    사용자가 들은 것이 "잠시 뒤로 이동합니다" 5번뿐이었다. 층 번호는 한 번도
    말하지 않았다 — 어느 층으로 가는지, 눌렀는지, 도착했는지 전부 침묵이었다.

    ⚠ TTS 재생 중에는 손잡이 버튼이 무시된다(interface `_handle_button` 의
      `gate.is_open()` 검사). 그래서 **한 문장씩 짧게**만 보낸다 — 단락을 보내면
      그동안 확인 버튼이 죽는다. 당김은 게이트를 안 보므로 영향이 없다.
    🔴 사용자에게 들리는 문구다 — 마크다운(**) 금지. 변환기가 없어 별표가 그대로 읽힌다.
    """
    if not msg.strip():
        return
    _jr("ev", "say", text=msg)
    _log("AUTO", f"🔊 {msg}")
    if not _write("iface", f"/say {msg}"):
        _log("AUTO", f"음성 전달 실패(iface 없음/죽음): {msg}")


# /press 거부 사유별 처방. 문자열은 엘베앱 start_press()가 돌려주는 그대로이고
# 수치가 섞인 사유(정렬 어긋남·너무 멂·아직 접근 완료 전)가 있어 부분일치로 본다.
#   RETRY_WAIT : 시간이 지나면 저절로 풀리는 것 — 기다렸다가 한 번 더
#   RETRY_HELP : 사람이 조준을 고쳐야 풀리는 것 — 운영자 개입 후 한 번 더
# 여기 없는 사유는 전부 중단이다(분류를 못 하면 계속 갈 근거가 없다).
_PRESS_RETRY_WAIT = ("인식이 멈춰 있음", "버튼 관측이 오래됨", "아직 접근 완료 전")
_PRESS_RETRY_HELP = ("CENTERED 상태가 아님", "정렬 어긋남")

# 한 번에 허용할 누르기 재시도 횟수. 종전 1회였는데, 사람이 **틀린 지시**를 받고 6.6초 만에
# 다시 누른 뒤 여정이 끝난 사고가 있었다(2026-10-07 17:37 122호). 지시를 고쳐도 한 번에
# 풀린다는 보장이 없다 — 주차를 옮기는 수습은 여러 번 걸린다. 사람이 '다음'을 누르는 한
# 계속 받되, 구조적으로 안 풀리는 경우를 위해 상한을 둔다(각 회차는 _auto_wait_confirm
# 900초 안에서 사람이 취소할 수 있다).
_PRESS_RETRY_MAX = 3


def _press_block_help(st):
    """엘베앱이 보고한 '정조준을 막고 있는 사유'를 **사람이 할 행동**으로 바꾼다.

    🔴 이 함수가 있는 이유 — 2026-10-07 17:37 122호:
       엘베앱 로그: `막힌 것 → ex: 베이스 예산 소진(15cm/15cm)`  (= 주차를 옮겨야 함)
       대시보드 지시: `베이스는 움직이지 말고 조준트림·lift 로 맞춘 뒤 '다음'`
       **정반대였다.** 대시보드는 /press 거부 문자열만 보고 지시를 지어냈고, 진짜 사유는
       엘베앱 로그에만 있었다. 그래서 사유를 /status(`align_block`)로 올려 여기서 읽는다.
    사유를 모르면(None) 단정하지 않는다 — 추측한 지시가 틀린 지시보다 낫지 않다.
    """
    blk = (st or {}).get("align_block") or []
    age = (st or {}).get("align_block_age")
    if not blk:
        return ("무엇이 막고 있는지 엘베앱이 아직 보고하지 않았다 — "
                "엘베UI(:5000)의 정렬 메시지를 직접 보고 맞춘 뒤 '다음'")
    acts = []
    for b in blk:
        if "예산 소진" in b:
            acts.append("🔴 좌우 보정 예산을 다 썼다 — 로봇 주차 위치를 옮겨야 한다"
                        "(조준트림·lift 로는 안 풀린다). 옮긴 뒤 엘베UI에서 몸체이동을 다시 켜라")
        elif "몸체이동 OFF" in b:
            acts.append("몸체이동이 꺼져 있다 — 엘베UI에서 몸체이동을 켜라")
        elif "모양 추론" in b or "글자가 읽혀야" in b:
            acts.append("버튼 글자가 안 읽힌다 — 조명·각도를 바꾸거나 엘베UI 조준트림(⇧)으로 맞춰라")
        else:
            acts.append(b)
    stale = "" if (age is None or age <= 20) else f" (이 진단은 {age:.0f}초 전 것이다)"
    return " / ".join(acts) + stale
_PRESS_WAIT_SEC   = 4.0     # 재인식·접근이 한 번 더 돌 만큼만. 길게 잡으면 사용자가 방치된다


def _auto_sleep(sec: float) -> bool:
    """취소를 존중하는 대기. 취소되면 False.
    time.sleep 한 방으로 자면 그 동안 '취소'가 안 먹는다 — 사람이 멈추라고 한
    뒤에도 로봇이 다음 동작으로 넘어가는 게 제일 나쁘다."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        if _AUTO["cancel"]:
            return False
        time.sleep(0.2)
    return not _AUTO["cancel"]


@_jr_traced("press_or_pass")
def _press_or_pass() -> bool:
    """누르기 시도. 여정을 계속해도 되면 True, 중단해야 하면 False.

    /press 거부가 곧 실패는 아니다 — "이미 누르기 진행 중"처럼 거부와 동시에
    실제로는 누르기가 돌고 있는 경우가 있어서, 사유만 보고 끊으면 멀쩡히 눌리는
    중인 여정을 죽인다. 그래서 거부 뒤에는 반드시 상태를 한 번 물어보고,
    진행 중(pressing)이거나 이미 끝났으면(scene_next_ok) 그대로 완료 대기로
    넘긴다. 상태조차 못 물으면 팔이 어떤 자세인지 알 방법이 없으므로 중단한다
    — 모르면 안 움직인다.

    여기서는 아무것도 움직이지 않는다. 팔 복귀 확인(arm_safe)은 여전히
    _elev_wait_press_done() 의 결과로만 풀린다(S1 불변식). 2026-10-02 부터 그 결과를
    _press_done_or_confirm() 이 해석하고, **접촉 판정 실패에 한해** 사람이 '눌렸다'고
    확인하면 통과시킨다 — 판정을 없앤 것이 아니라 사람을 한 명 끼운 것이다."""
    if not _auto_hold("누르기"):
        _auto_notify("안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", "취소됨 — 여정 중단")
        return False
    ok, reason = _elev_press()
    if ok:
        return True
    why = reason or "사유 없음"
    st = _elev_status()
    if st is None:
        _auto_notify("누르기 명령을 보내지 못해 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", f"누르기 거부({why}) + 엘베앱 상태 조회 실패 — 여정 중단")
        return False
    if st.get("pressing") or st.get("scene_next_ok"):
        # 거부는 됐지만 실제로는 눌리는 중이거나 이미 끝났다 — 사용자에게 알릴
        # 일이 아니라 정상 진행이므로 음성 없이 통과시킨다.
        _log("AUTO", f"누르기 거부({why})지만 엘베앱 상태는 진행 중 — 통과")
        return True

    # ── 사유별 처방 — 재시도는 통틀어 한 번뿐이다(직선 코드, 반복 없음) ──
    if any(k in why for k in _PRESS_RETRY_WAIT):
        # 재인식·자동 접근이 한 번 더 돌면 풀리는 사유 — 사람 손이 필요 없다.
        _auto_notify("잠시만 기다려 주세요")
        _auto_set("재시도", f"누르기 대기 후 재시도: {why}")
        if not _auto_sleep(_PRESS_WAIT_SEC):
            _auto_notify("안내를 종료했습니다", stow_hint=True)
            _auto_set("오류", "취소됨 — 여정 중단")
            return False
    elif any(k in why for k in _PRESS_RETRY_HELP):
        # 조준이 어긋난 것 — 사람이 수습해야 풀린다. **무엇을 하라고 할지는 엘베앱이
        # 보고한 사유에서 만든다**(_press_block_help). 종전처럼 여기서 지어내지 않는다.
        for _try in range(1, _PRESS_RETRY_MAX + 1):
            _help = _press_block_help(st)
            # 🔴 2026-11-12 — 음성에서 **사용자가 할 수 없는 지시**를 뺀다.
            #   종전 "버튼 위치를 다시 맞춰 주세요" 는 눈 보이는 운영자용이다. 이 로봇의
            #   사용자는 버튼도 화면도 정렬 상태도 못 본다 — 못 하는 일을 시키는 것은
            #   안내가 아니라 떠넘기기다(2026-11-05 사용자: "음성 안내가 있어봤자 뭐해").
            #   운영자용 지시는 바로 아래 _auto_set(화면)에 그대로 남아 있다.
            _auto_notify("버튼을 누르지 못했습니다. 도움을 요청하세요")
            _auto_set("재시도",
                      f"누르기 거부({_try}/{_PRESS_RETRY_MAX}): {why} — {_help} → 맞춘 뒤 '다음'",
                      wait=True)
            if not _auto_wait_confirm():
                _auto_notify("안내를 종료했습니다", stow_hint=True)
                _auto_set("오류", "취소됨 — 여정 중단")
                return False
            if not _auto_hold("누르기 재시도"):
                _auto_notify("안내를 종료했습니다", stow_hint=True)
                _auto_set("오류", "취소됨 — 여정 중단")
                return False
            ok_r, reason_r = _elev_press()
            if ok_r:
                return True
            st = _elev_status() or st
            if st is not None and (st.get("pressing") or st.get("scene_next_ok")):
                _log("AUTO", f"재시도 거부({reason_r or '사유 없음'})지만 엘베앱 상태는 진행 중 — 통과")
                return True
            why = reason_r or why
        # 상한까지 갔다 — 끊되, **마지막으로 본 사유를 문구에 남긴다**(종전엔 거부 문자열만 남아
        # 운영자가 원인을 못 가렸다).
        _auto_notify("누르기를 계속하지 못해 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", f"재시도 {_PRESS_RETRY_MAX}회 모두 거부: {why} — "
                          f"{_press_block_help(st)} — 여정 중단")
        return False
    else:
        _auto_notify("누르기 명령을 보내지 못해 안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", f"누르기 거부: {why} — 여정 중단")
        return False

    if not _auto_hold("누르기 재시도"):
        _auto_notify("안내를 종료했습니다", stow_hint=True)
        _auto_set("오류", "취소됨 — 여정 중단")
        return False
    ok2, reason2 = _elev_press()      # 재시도는 여기 한 번뿐
    if ok2:
        return True
    st2 = _elev_status()
    if st2 is not None and (st2.get("pressing") or st2.get("scene_next_ok")):
        _log("AUTO", f"재시도 거부({reason2 or '사유 없음'})지만 엘베앱 상태는 진행 중 — 통과")
        return True
    _auto_notify("누르기 명령을 보내지 못해 안내를 종료했습니다", stow_hint=True)
    _auto_set("오류", f"재시도도 거부: {reason2 or '사유 없음'} — 여정 중단")
    return False


def _auto_run(dest):
    """반자동 여정 상태머신 (백그라운드 스레드)."""
    global _elev_started_mono, _rescue_hold, _floor_confirmed, _current_floor
    # 지난 여정의 구조 유지 플래그를 물려받지 않는다 — 앱을 끄지 않고 새 여정을
    # 시작하면 True인 채 상속돼 이번 여정의 finally도 반납을 건너뛴다(가드가 계속
    # 꺼진 채 남는 #91 재발). 이건 해제(release)가 아니라 진입 시 상태 위생이고,
    # 실제 해제 지점은 여전히 /elevator_app {running:false} 한 곳뿐이다.
    _rescue_hold = False
    # 🔴 이 래치의 뜻을 2026-09-30 에 좁혔다. **"팔이 접혔다"가 아니라 "누르기 시퀀스가
    #    끝났다"** 이다. 엘베앱의 누르기 '복귀'는 0 이 아니라 start_ext(누르기를 시작한
    #    시점의 팔 길이)로 돌아가므로, press_done=True 여도 팔은 뻗은 채일 수 있다
    #    (9/30 15:29:26 `5/6 복귀 중… →0.372m`). 그 오해가 ② 문앞 23초 주행을 냈다.
    # → 팔이 실제로 접혔는지는 **재서** 확인한다: `_elev_arm_stowed()`(엘베앱 /status 의
    #   arm_ext). ② 문앞은 자세 전환 직후 그 측정을 통과해야만 주행한다.
    # 이 래치를 푸는 곳은 여전히 아래 단 두 곳(press_done True)뿐이고, 다른 데서 True로
    # 만들면 근거 없는 주장이 된다 — 다만 이제 그 주장의 범위가 "누르기가 끝났다"까지다.
    arm_safe = True     # 여정 시작 시점의 "가정" — 잰 값이 아니다. 직전에
                        # 운영자가 팔을 뻗어둔 채 여정을 시작하면 이 가정은 틀린다.
    _AUTO["arm_safe"] = arm_safe   # 블랙박스 미러(run_end.state) — 아래 4곳도 같다. 판정에 안 쓴다
    # 🔴 손잡이가 죽은 채로 여정을 시작하면 **사람이 로봇을 멈출 수단이 없는 상태로**
    #    도는 것이다(당김 = 정지 요청). 지금은 막지 않는다 — 실기가 이 상태로 돌고
    #    있고 막으면 리허설이 통째로 불가능해진다. 대신 **조용히 넘어가지 않는다.**
    #    무인 운전 3단계에서는 이것을 하드 게이트로 승격해야 한다.
    _h = _readiness_signal("handle", "손잡이")
    if _h["status"] != "ok":
        _log("AUTO", f"⚠ 손잡이 신호 없음({_h['detail']}) — 여정 중 당김(정지 요청)을 "
                     "받을 수 없다. 여정은 진행한다(1단계 경고)")
        _auto_notify("손잡이 신호가 없습니다. 안내 중 손잡이를 당겨도 "
                     "정지 요청이 전달되지 않습니다")
    try:
        with _auto_lock:
            # 토글은 **여기서 한 번만** 읽는다 — 도는 중에 바뀌어도 이번 여정은 안 바뀐다.
            _AUTO.update(active=True, dest=dest, cancel=False, force=False,
                         auto_advance=_auto_advance_pref,
                         phase="", mode="", paused=False)
        d = _loc(dest)
        if not d:
            _auto_set("오류", f"'{dest}' 좌표를 location.yaml에서 못 찾음"); return
        dest_floor = str(d.get("floor") or _current_floor)
        with _auto_lock:
            _AUTO["dest_floor"] = dest_floor

        # 🔴 층이 미확정이면 이 아래 판정이 전부 어긋난다 — 같은 층 여부도, ▲▼도.
        #    같은 층 주행은 거부하지 않는다(여기서 막으면 평소 복도 주행이 통째로
        #    멈춘다). 엘베 여정만 거부한다 — 거기서만 틀린 층이 "반대 버튼을 누른다"가
        #    되기 때문이다. 같은 층 쪽은 사실을 로그로 남기고 진행한다.
        # 🔴 판정 **직전**에 확정이 아직 유효한지 다시 본다. 런치를 재시작하면
        #    지도는 5층으로 되돌아가는데 확정은 남아 있어, 그 값으로 ▲▼ 를 정하면
        #    거꾸로 누른다(아래 주석 참조).
        _ab = _ablation()
        if _ab != "FULL":
            _log("AUTO", f"🧪 절제 조건 {_ab} 로 돌고 있다 — 평소 설계가 아니다")
        _floor_confirm_revalidate("여정 시작")
        if not _floor_confirmed:
            _log("AUTO", f"⚠ 현재 층 미확정(부팅 초기값 {_current_floor}층 그대로) — "
                         f"'{dest}'={dest_floor}층 판정을 그 값으로 한다")
        # 🔴 캐빈 안에서 시작하면 Nav2 를 내지 않는다 (_in_cabin / _auto_cabin_start_exit).
        #    같은 층 분기보다 **앞**에 둔다 — 그쪽도 첫 동작이 `/goto` 라 똑같이 위험하고,
        #    층 미확정 거부보다도 앞이어야 "층을 모르는 채 캐빈에 갇힌" 경우가 풀린다.
        _cab_in, _cab_why = _in_cabin()
        # 🔴 **세 결과를 모두 남긴다.** False 만 조용하면 "검사가 돌고 아니었다"와
        #    "검사가 아예 안 돌았다"가 로그에서 구분되지 않는다 — 2026-11-13 하네스에서
        #    실제로 그 둘을 가리지 못했다. 여정당 1줄이라 소음이 아니다.
        _log("AUTO", "🛗 시작 위치 검사 — 캐빈 안? "
                     + {True: "예", False: "아니오"}.get(_cab_in, "모름")
                     + f" · {_cab_why}")
        if _cab_in:
            _auto_cabin_start_exit(dest, dest_floor, _cab_why)
            return
        if _cab_in is None:
            _log("AUTO", "캐빈 여부를 모르므로 기존 동작으로 진행한다(거부만 추가하는 게이트다)")
        # 같은 층이면 엘베 없이 바로
        if dest_floor == _current_floor:
            with _auto_lock:
                _AUTO["mode"] = "same"
            _auto_set("주행", f"{dest} 바로 이동 (같은 층)", phase="drive")
            if not _nav_params_restore_normal(f"같은 층 {dest}"):
                _auto_set("오류", "🚨 Nav2 파라미터를 평소값으로 되돌리지 못했다 — "
                                  "주행 거부(좁은 안전거리로 복도를 달릴 수 있다)")
                return
            if not _auto_hold("같은 층 주행"):
                _auto_set("완료", "도착 실패", phase="done"); return   # 도착 대기의 취소 결말과 같게
            _write("iface", f"/goto {dest}")
            _auto_set("완료", f"{dest} 도착 ✅" if _auto_wait_arrival(dest) else "도착 실패",
                      phase="done")
            return

        with _auto_lock:
            _AUTO["mode"] = "elevator"
        # 🔴 미확정 상태로 엘베를 타면 안 된다. 1층에서 켜고 4층으로 가면
        #    up = 4 > 5 = False 가 되어 **▼를 누른다**. 정상 여정을 한 번 돌면
        #    하차 시 /switch_map 이 추적하므로 구멍은 '부팅 직후 첫 여정'이다.
        #    5층에서만 켠다는 것은 운영 관행이고 코드 보증이 아니다.
        if not _floor_confirmed:
            # 음성에서 "대시보드에서 …" 를 뺀다 — 사용자는 대시보드를 쓸 수 없다.
            # 화면(_auto_set)에는 그 지시가 그대로 있다.
            _auto_notify("지금 몇 층인지 확인되지 않아 엘리베이터를 쓸 수 없습니다. "
                         "도움을 요청하세요")
            _auto_set("오류", f"🚨 현재 층 미확정 — 엘베 여정 거부 (부팅 초기값 "
                              f"{_current_floor}층 그대로다). 대시보드에서 층을 "
                              "선택하면 풀린다", phase="board")
            return
        up = int(dest_floor) > int(_current_floor)
        dir_txt = "▲ 상행" if up else "▼ 하행"
        _auto_set("시작", f"{dest}={dest_floor}층 / 현재 {_current_floor}층 → 엘베 {dir_txt}",
                  phase="board")

        # 1) 승차지점 주행 (자동)
        _auto_set("주행", "엘리베이터 탑승지점으로 이동 중...", phase="board")
        if not _nav_params_restore_normal("승차지점"):
            _auto_set("오류", "🚨 Nav2 파라미터를 평소값으로 되돌리지 못했다 — "
                              "승차지점 주행 거부")
            return
        if not _auto_hold("승차지점 주행"):
            _auto_set("오류", "승차지점 도착 실패(취소/시간초과)"); return
        _write("iface", "/goto 엘리베이터 탑승지점")
        # wait_nav_done=True — **Nav2 의 완료 판정을 읽는다**(2026-10-07). 여기 '도착'이 Nav2
        # 완료보다 중앙값 9.3초 먼저 떠서, 그 선언이 `_nav_release_wheels` 의 `/cancel` 로
        # **마지막 정렬을 끊고 있었다**(전수 22건 중 4건). `check_yaw` 는 켜지 않는다 —
        # 역할이 겹치고(우리가 재기 vs Nav2 판정 읽기) 같이 켜면 효과를 못 가린다.
        _board_arrived = _auto_wait_arrival("엘리베이터 탑승지점", wait_nav_done=True)
        if not _board_arrived:
            # 🔴 2026-10-07: 여기에 바퀴를 놓는 자리가 **없었다.** 실패하면 그대로 return 해서
            #    아래 `_nav_release_wheels`(승차지점)까지 못 가고, `_auto_run` 의 finally 도
            #    리스·플래그만 건드린다 → **Nav2 목표가 살아 있다.** 화면엔 "도착 실패"가 뜨는데
            #    사람이 잡고 걷는 로봇은 계속 간다. ②·목적지와 **같은 모양**으로 맞춘다.
            #    fail-closed 가 성립한다: 이 시점엔 엘베앱이 아직 안 떴지만, 여정이 끝나면서
            #    대시보드가 통째로 돌아오고(`/cmd` 수동주행은 `_journey_gate` 에 안 걸린다)
            #    팔은 아직 뻗지 않았다(엘베 씬 진입 전).
            if not _nav_release_wheels(_board_arrived, "승차지점"):
                _auto_notify("로봇이 멈췄는지 확인하지 못해 안내를 종료했습니다. 도움을 요청하세요")
                _auto_set("오류", "🚨 Nav2 가 바퀴를 놓았는지 확인 못 함 — 승차지점 중단")
                return
            # 사유를 재서 문구에 싣는다 — "취소/시간초과"만 뜨면 운영자가 원인을 못 가린다.
            _d_b = _dist_to((_loc("엘리베이터 탑승지점") or {}).get("x"),
                            (_loc("엘리베이터 탑승지점") or {}).get("y"))
            _auto_set("오류", "승차지점 도착 실패 — "
                              + ("남은 거리 ?" if _d_b is None else f"남은 거리 {_d_b*100:.0f}cm")
                              + " (취소이거나, Nav2 가 끝내 목표에 못 섰다)")
            return
        # 🔴 폴백이면 문구를 **눈으로 갈리게** 한다. 추가대기를 다 쓴 구간이 곧 방향이
        #    제일 나빴던 구간이고(실측 Δyaw −41.1° · −29.6°), 사용자가 그 자리에서 '다음'을
        #    누른다. 블랙박스에만 남기면 **현장에서는 못 본다.**
        if _last_arrival_fell_back:
            _auto_set("도착", "승차지점 도착 ⚠ (Nav2 미완료로 진행 — 방향이 덜 맞을 수 있음)",
                      phase="board")
        else:
            _auto_set("도착", "승차지점 도착 ✅", phase="board")

        # 2) 엘베앱 ON + 제어권 리스 부여 (한 여정에 1회 — 유일한 자동 grant 지점)
        if not _elev_app_up_and_lease("엘베 여정 시작"):
            return

        # ── 엘리베이터 6 시나리오 ──────────────────────────────────────────
        #   버튼 선택(상/하행·층)·정렬 = 자동 / 누르기(press) = '다음'에 포함.
        #   씬: 0=①호출 1=②문앞 2=③문열림 3=④엘베안 4=⑤층 5=⑥하차 (SCENES와 1:1)
        #   🔴 ④ 는 **캐빈 안**이다. location.yaml 의 `엘리베이터 탑승지점`(복도 쪽
        #      호출 지점)과 다른 장소다 — 예전에 둘 다 "탑승"이라 불러 섞였다.

        # ① 호출 press: 인식자세 → 호출버튼(상/하행) 자동선택 → 정렬 → '다음'에 누르기
        _auto_set("① 호출", f"인식 자세 + {dir_txt} 버튼 자동 선택·정렬 중...", phase="call")
        # 인식자세 자체는 lift·손목만 잡고 arm_extension은 건드리지 않는다.
        # 팔이 실제로 뻗는 것은 그 뒤 자동 접근·서보와 누르기 시퀀스다 —
        # 여기서 내려두는 건 "이 지점부터는 수납을 장담 못 한다"는 뜻이다.
        arm_safe = False
        _AUTO["arm_safe"] = arm_safe
        if not _auto_hold("① 인식 자세"): _auto_abort_elev(); return
        _elev_scene(0)                          # place=hall + 인식자세(블로킹)
        if not _auto_hold("① 호출 버튼 선택"): _auto_abort_elev(); return
        # 선택+정렬을 재시도까지 묶어서 돈다 (위 _elev_align_with_retry 주석)
        _align_ok = _elev_align_with_retry("^" if up else "s", "① 호출", dir_txt)
        if _align_ok:
            _auto_set("① 호출", f"정렬 완료 ✅ — '다음' 누르면 호출({dir_txt}) 누름", wait=True)
        else:
            _auto_set("① 호출", f"🚨 {_ALIGN_FAIL_MARK} ({ALIGN_TRY_MAX}회 시도) — 사람이 도와야 합니다 "
                                "(엘베앱 조종 패드로 맞춘 뒤 '다음')", wait=True)
        # 정렬 성공일 때만 자동으로 넘긴다. 실패는 사람이 엘베UI 에서 맞춰야 풀린다.
        if not _auto_wait_confirm(auto_ok=_align_ok): _auto_abort_elev(); return
        if not _press_or_pass():                # 다음 → 호출버튼 누르기
            _auto_abort_elev(); return
        _auto_set("① 호출", "호출 버튼 누르는 중... (팔 복귀까지 대기)")
        # 눌림+팔복귀+그리퍼열기 완료까지 대기. 접촉 판정 실패면 끊지 않고 사람에게 묻는다
        # (_press_done_or_confirm 주석 — ①⑤ 같은 처리다).
        if not _press_done_or_confirm(_elev_wait_press_done(), "① 호출",
                                      0, "^" if up else "s"):
            _auto_abort_elev(); return
        arm_safe = True                         # 유일한 release 지점 (1/2)
        _AUTO["arm_safe"] = arm_safe
        # 이 시점의 팔 길이를 **잰 값으로** 남긴다. 래치는 "누르기가 끝났다"까지만
        # 말하고 팔 자세는 말하지 않으므로, 둘이 갈라지는 순간을 기록으로 붙잡아 둔다
        # (9/30 사고 때 이 한 줄이 있었으면 로그만 보고 원인을 알 수 있었다).
        _ok1, _why1 = _elev_arm_stowed()
        _log("AUTO", f"① 누르기 종료 시점 팔 상태 — {_why1}"
                     + ("" if _ok1 else " · 이동 전 자세 전환이 반드시 선행해야 한다"))

        # ② 문앞 정렬 — 09-09 Nav2 로 바꿨다가 11-18(83c7b3d) 좌표 안무로 되돌림(_auto_front_nav2 독스트링).
        # 팔 수납 확인은 그대로 선행한다(⑥ 직전과 같은 게이트). Nav2 든 3단이든
        # 뻗은 팔로 문틀 옆을 지나면 부딪힌다.
        # 🔴 아래 `if not arm_safe` 는 "누르기가 끝났나"만 본다. **팔이 접혔나는 여기서
        #    판정하지 않는다** — 이 자리의 팔은 아직 뻗어 있는 것이 정상이고(누르기 복귀가
        #    start_ext 다), 접는 것은 _auto_front_nav2() 첫머리의 자세 전환이다. 실제
        #    수납 판정은 그 직후 _elev_arm_stowed() 가 하고, 거기서 막히면 주행을 안 한다.
        if not arm_safe:
            _auto_notify("팔이 안전한지 확인되지 않아 안내를 종료했습니다", stow_hint=True)
            _auto_set("오류", "팔 복귀 미확인 — 베이스 이동 거부(② 문앞정렬)")
            _auto_abort_elev(); return
        if not _auto_front_nav2(): _auto_abort_elev(); return

        # ③ 문 열림 대기 (자동 감지) — 2026-10-06: door_open 을 '다음'의 게이트로 쓴다.
        # 전에는 ③이 SCENE_MOVES 에 없어 noanmu 로 **즉시** '다음'이 열렸다 — 엘베앱의
        # door_open(③ 문대기 전방 여유 점프 감지, elevator_button_press/main.py 약 2092)
        # 을 여정이 한 번도 읽지 않은 게 원인이라, 문이 닫힌 채로도 누를 수 있었다.
        # _auto_scene_step 과 같은 모양(잠금→전송→대기→결과와 함께 개방)을 따르되,
        # "대기"만 안무 완료가 아니라 door_open 으로 바꿨다 — _auto_scene_step 자체는
        # 안 건드린다. 호출처는 원래 ③·④ 둘뿐이고 ⑥은 애초에 그 함수를 안 쓴다
        # (_elev_wait_exit_done 이 따로 있다) — 그래서 이 변경은 ④에 무영향이다.
        with _auto_lock:
            _AUTO["force"] = False
        _auto_set("③ 문열림", "문 열림 감시 준비 중...", wait=False, phase="door")
        if not _auto_hold("③ 문열림"): _auto_abort_elev(); return
        _sent3, _ = _elev_scene(2)
        if not _sent3:
            _auto_set("③ 문열림", "⚠ 엘베앱에 ③ 문열림 전송 실패 — 확인 후 '다음'",
                      wait=True, phase="door")
            ok_ = _auto_wait_confirm()
        else:
            _auto_set("③ 문열림", "문이 닫혀 있습니다 — 열리면 자동으로 '다음'이 열립니다",
                      wait=False, phase="door")
            _why3 = _elev_wait_door_open()
            if _why3 == "cancel":
                _auto_abort_elev(); return
            if _why3 == "forced":
                # _auto_scene_step 의 "forced" 분기와 같은 뜻 — 확인 절차까지 건너뛴다.
                # 여기서 다시 wait=True 로 열면 방금 강제를 누른 사람에게 한 번 더
                # 누르라고 요구하는 셈이라 버튼의 의미가 없어진다.
                _auto_set("③ 문열림", "⏭ 강제로 넘어감 — 문 열림 미확인 상태로 진행",
                          wait=False, phase="door")
                ok_ = True
            else:
                if _why3 == "ok":
                    _auto_set("③ 문열림", "🚪 문 열림 감지 — '다음'", wait=True, phase="door")
                elif _why3 == "timeout":
                    _auto_set("③ 문열림",
                              f"⚠ {_DOOR_OPEN_TIMEOUT_S:.0f}초 안에 문 열림을 감지하지 "
                              "못했습니다 — 직접 확인 후 '다음'", wait=True, phase="door")
                else:   # "unavailable" — 감지 불가, 기존 동작(게이트 없이 즉시 개방)으로 폴백
                    _auto_set("③ 문열림", "문 열림 대기 중... 문 열리면 '다음'",
                              wait=True, phase="door")
                # 🔴 `_why3=="ok"`(실제 감지) 일 때만 자동. timeout(90초 안에 감지 못 함)·
                #   전송 실패에서 자동으로 넘기면 **닫힌 문으로 전진한다.**
                ok_ = _auto_wait_confirm(auto_ok=(_why3 == "ok"))
        if not ok_: _auto_abort_elev(); return

        # ④ 엘리베이터 안: 전진 187.5 (자동 안무)
        if not arm_safe:
            _auto_notify("팔이 안전한지 확인되지 않아 안내를 종료했습니다", stow_hint=True)
            _auto_set("오류", "팔 복귀 미확인 — 베이스 이동 거부(④ 엘리베이터 안)")
            _auto_abort_elev(); return
        ok_, _why, _res = _auto_scene_step(
            "④ 엘리베이터 안", 3,
            "엘리베이터 안으로 전진 중... 로봇이 멈추면 '다음'이 열립니다",
            "④ 엘리베이터 안 — 다 탔으면 '다음'", "ride")
        if not ok_:
            # 🔴 2026-10-12 — ④ 도 ⑥ 과 같은 **구조 모드**로 끝낸다.
            #   종전에는 `_auto_abort_elev()` 뿐이었다 = 엘베앱 SIGTERM → **조종 패드가 사라진다.**
            #   그런데 ④ 가 막히는 자리는 **문턱**이다(187.5cm 전진 중 미달). 로봇이 캐빈 문에
            #   반쯤 걸친 채로 패드를 잃으면 사람에게 남는 수단은 대시보드 수동주행뿐인데,
            #   그건 라이다 가드가 켜진 상태라 **좁은 캐빈과 같이 탄 사람을 장애물로 본다.**
            #   ⑥(하차)은 이미 `_exit_failed` 가 `_rescue_hold=True` 로 앱·리스를 살려 둔다
            #   — **진입과 하차가 같은 문턱인데 처리가 달랐다.** 그 비대칭을 없앤다.
            #   해제는 ⑥ 과 같은 한 곳: `/elevator_app{running:false}`
            #   (제어권 회수 → 정지 → SIGTERM 순서라 안전하다).
            # (`global _rescue_hold` 는 _auto_run 머리에 이미 있다)
            _rescue_hold = True
            # 음성에서 "엘베UI 조종 패드로 밀어 넣거나" 를 뺀다 — 사용자는 패드를 쓸 수 없다.
            # 구조용 패드는 화면 문구와 제어권 유지로 운영자에게 남겨 둔다.
            _auto_notify("엘리베이터에 다 타지 못했습니다 — 로봇이 문에 걸쳐 있을 수 있습니다. "
                         "도움을 요청하세요")
            _auto_set("오류", f"④ 엘리베이터 안 미완료({_why or '사유 없음'}) — "
                              "제어권 유지(구조용 조종 패드 보존). 엘베앱을 끄면 해제됩니다",
                      phase="ride")
            _log("AUTO", f"④ 미완료({_why}) — _rescue_hold=True, 엘베앱 유지(⑥ 과 같은 처리)")
            return

        # ⑤ 층 press: 인식자세 → 목적층 자동선택 → 정렬 → '다음'에 누르기
        _auto_set("⑤ 층선택", f"인식 자세 + {dest_floor}층 버튼 자동 선택·정렬 중...",
                  phase="floor")
        arm_safe = False                        # 씬0과 같은 이유(위 주석 참고)
        _AUTO["arm_safe"] = arm_safe
        # 🔴 ⑤ 이후의 중단은 **캐빈 안**이다 — 앱을 죽이지 않는다(_auto_cancel_in_cabin).
        if not _auto_hold("⑤ 인식 자세"):
            _auto_cancel_in_cabin(dest_floor, "⑤ 인식 자세"); return
        _elev_scene(4)                          # place=cab + 인식자세
        if not _auto_hold("⑤ 층 버튼 선택"):
            _auto_cancel_in_cabin(dest_floor, "⑤ 층 버튼 선택"); return
        # 선택+정렬을 재시도까지 묶어서 돈다 (위 _elev_align_with_retry 주석)
        _align_ok = _elev_align_with_retry(dest_floor, "⑤ 층선택", f"{dest_floor}층")
        _self_pressed = False     # 사용자가 직접 눌렀다 → 로봇 누르기를 건너뛴다
        if _align_ok:
            _auto_set("⑤ 층선택", f"정렬 완료 ✅ — '다음' 누르면 {dest_floor}층 누름", wait=True)
        else:
            # 🔴 2026-11-12 — **1단계: 사용자에게 직접 눌러 달라고 한다.**
            #   종전 문구는 "엘베앱 조종 패드로 맞춘 뒤 '다음'" 뿐이었다. 사용자 지적:
            #   "왜 엘베앱 조종 패드로 맞춰야 해? 시각장애인을 위한 건데." 맞다 — 로봇을
            #   잡고 캐빈 안에 서 있는 사람은 화면을 볼 수 없다. 그 사람이 **할 수 있는**
            #   조치는 패널을 더듬어 버튼을 누르는 것이고, 그건 실제로 가능하다.
            #   조종 패드 경로를 **버리지는 않는다** — 확인을 받은 뒤 press_ready 를 물어
            #   둘을 가른다(아래). 새 버튼·새 라우트 0개.
            _auto_set("⑤ 층선택",
                      f"🚨 {_ALIGN_FAIL_MARK} ({ALIGN_TRY_MAX}회 시도) — "
                      f"{dest_floor}층 버튼을 직접 눌러 주세요 — 누르셨으면 '다음' "
                      f"(엘베앱 패드로 맞춘 뒤 '다음' 도 그대로 동작)", wait=True)
            _auto_notify(f"버튼을 누르지 못했습니다. {dest_floor}층 버튼을 눌러 주세요. "
                         "누르셨으면 손잡이 버튼을 눌러 주세요")
        # 정렬 성공일 때만 자동으로 넘긴다. 실패는 사람의 손을 기다린다.
        # 🔴 실패 뒤 대기 상한은 900초가 아니라 AUTO_SELF_PRESS_SEC(2분)다 — 그 상수 주석.
        if not _auto_wait_confirm(auto_ok=_align_ok,
                                  timeout=(900 if _align_ok else AUTO_SELF_PRESS_SEC)):
            if _AUTO.get("cancel"):
                # 취소(대부분 손잡이 당김) — 멈추고 나갈 길을 남긴다. 자동 후진은 안 한다.
                _auto_cancel_in_cabin(dest_floor, "⑤ 층선택")
            elif _align_ok:
                # 정렬은 됐는데 900초 동안 아무도 '다음'을 안 눌렀다 = 사람이 없다.
                # 여기서 앱을 죽이면 캐빈 안에 방치된다 — 같은 처리로 보낸다.
                _auto_cancel_in_cabin(dest_floor, "⑤ 층선택 확인 없음")
            else:
                # 2단계 — 1단계(직접 누르기)도 응답이 없었다. **나간다.**
                _auto_exit_cabin_unmoved(dest_floor, "층 버튼을 누를 사람이 없었습니다")
            return
        if not _align_ok:
            # 사람이 '다음' 을 눌렀다. 뜻이 둘이고 **물어서** 가린다 — 추측하면 둘 다 틀린다:
            #   · ready(centered && press_ready) = 누군가 패드로 정렬을 고쳤다
            #       → 로봇이 누른다 (종전 동작 그대로 보존)
            #   · 아니면 = 사용자가 직접 눌렀다
            #       → 로봇 누르기를 **건너뛴다**. 틀어진 채 /press 를 쏘면 허공을 누르거나
            #         옆 버튼을 누른다. 그리고 **켜진 버튼을 다시 누르면 호출이 취소된다**
            #         (사용자 확정) — 이미 눌린 버튼에 팔을 쏘는 것은 되돌리는 일이다.
            _st5 = _elev_status()
            if _st5 is None:
                _self_pressed = True
                _log("AUTO", "⑤ 정렬 실패 뒤 확인 — 엘베앱 상태 불명 → 누르기 생략"
                             "(모르면 팔을 쏘지 않는다)")
            elif _st5.get("ready"):
                _log("AUTO", "⑤ 정렬 실패 뒤 확인 — ready 복구(패드로 교정됨) → 로봇이 누른다")
            else:
                _self_pressed = True
                _log("AUTO", "⑤ 정렬 실패 뒤 확인 — ready 아님 → 사용자가 직접 누른 것으로 "
                             "보고 누르기 생략")
        if _self_pressed:
            # 🔴 arm_safe 의 **두 번째** release 지점이다(종전에는 아래 한 곳뿐).
            #   무조건 True 로 놓지 않는다 — `_elev_arm_stowed()` 로 **재서** 푼다.
            #   그래서 종전 release 보다 근거가 약하지 않다(그쪽은 무조건 True 였다).
            #   못 재면 arm_safe 는 False 로 남고, ⑥ 직전 게이트가 이동을 거부한다 —
            #   2026-09-30(팔 37cm 로 23초 주행)이 그 게이트를 만든 사고다.
            _ok5, _why5 = _elev_arm_stowed()
            _log("AUTO", f"⑤ 사용자 직접 누름 — 팔 상태 {_why5}")
            if not _ok5:
                _http_self("/stow_arm", {})
                _ok5, _why5 = _elev_wait_arm_stowed()
                _log("AUTO", f"⑤ 사용자 직접 누름 — 수납 요청 결과 {_why5}")
            arm_safe = bool(_ok5)
            _AUTO["arm_safe"] = arm_safe
            _auto_set("⑤ 층선택", f"{dest_floor}층 — 사용자가 직접 누름 (로봇 누르기 생략)")
        else:
            if not _press_or_pass():                # 다음 → 층버튼 누르기
                _auto_cancel_in_cabin(dest_floor, "⑤ 누르기 거부"); return
            _auto_say(f"{dest_floor}층 버튼을 누르겠습니다")
            _auto_set("⑤ 층선택", f"{dest_floor}층 버튼 누르는 중... (팔 복귀까지 대기)")
            # 눌림+팔복귀 완료까지 대기. 접촉 판정 실패면 사람 확인으로 간다(① 과 같은 처리).
            if not _press_done_or_confirm(_elev_wait_press_done(), "⑤ 층선택",
                                          4, dest_floor):
                _auto_cancel_in_cabin(dest_floor, "⑤ 누르기 미확인"); return
            # 🔴 여기서 말한다 — 아래 `if not _ok2:` 블록의 "눌렀습니다 — 팔 접는 중"
            #    자리는 **팔이 이미 접혀 있으면 실행되지 않아** 안내가 조건부가 된다.
            #    그리고 로봇이 누른 경우만이다(_self_pressed 분기는 사용자가 눌렀다).
            _auto_say(f"{dest_floor}층 버튼을 눌렀습니다")
            arm_safe = True                         # release 지점 (2/2) — 위 _self_pressed 와 둘
            _AUTO["arm_safe"] = arm_safe
        # (1/2) 와 같은 이유의 기록. ⑥ 은 씬 이동이라 자세 전환이 _elev_scene(5) **안에**
        # 붙어 있어 여기서 게이트를 걸면 정상 여정을 막는다 — 재서 남기기만 한다.
        _ok2, _why2 = _elev_arm_stowed()
        _log("AUTO", f"⑤ 누르기 종료 시점 팔 상태 — {_why2}")
        # 🔴 2026-10-12 — **층 버튼을 눌렀으면 바로 접는다.**
        #   종전에는 ⑥ 이 시작될 때(_elev_scene(5) 안의 자세 전환)에야 접혔다. 그래서
        #   누르기가 끝난 뒤 **엘리베이터를 타고 가는 내내 팔이 37~41cm 뻗은 채**였고,
        #   그 구간에 '이동중' 사람 대기까지 들어 있어 수십 초~수 분이 될 수 있다.
        #   좁은 캐빈에 사람이 같이 타고, 사용자는 로봇을 잡고 서 있다 — 뻗은 팔이
        #   사람·벽·문틀에 직접 닿는다.
        #   🔴 그리고 2026-10-12 에 사용자가 **도착 전에 실수로 '다음'을 눌렀다.** 그때
        #   팔이 뻗어 있으면 그대로 후진을 시작한다. 접어 두면 그 실수의 대가가 작아진다.
        #   `/stow_arm` 은 여정 중에도 열려 있는 **안전 조치** 경로다(그쪽 주석 참조) —
        #   누르기 중(pressing)이면 스스로 거부하므로 두 주인이 될 일이 없다.
        if not _ok2:
            _auto_set("⑤ 층선택", f"{dest_floor}층 눌렀습니다 — 팔 접는 중...")
            _http_self("/stow_arm", {})
            _sok, _swhy = _elev_wait_arm_stowed()
            _log("AUTO", f"⑤ 누르기 뒤 즉시 수납 — {_swhy}")
            # 🔴 실패해도 여정을 끊지 않는다. 접기는 **더 안전하게 하려는 것**이고,
            #    여기서 끊으면 사람이 캐빈 안에 선 채로 여정을 잃는다. ⑥ 의 자세 전환이
            #    여전히 선행하고, 그 앞의 arm_safe 게이트도 그대로다.
            if not _sok:
                _log("AUTO", "⑤ 즉시 수납 미확인 — ⑥ 자세 전환이 다시 접는다(여정 계속)")

        # 엘베 이동 대기 → ⑥ 하차: 후진 187.5 (자동 안무)
        # 🔴 점등 확인을 **여기서** 묻는다 — 이미 있는 게이트라 클릭이 안 늘어난다.
        #   2026-10-12 에 누르기 '접촉 판정'을 없앴다(00fd9de). 그 판정은 틀린 쪽으로 틀렸고
        #   (닿았는데 "허공"), 맞아도 코드가 할 수 있는 일이 없었다. 다만 그걸 없애면서
        #   **"불 켜졌나" 를 사람에게 묻던 자리도 같이 사라졌다.** 판정은 되살리지 않는다 —
        #   대신 사람이 이미 멈춰 서는 이 자리에서 **묻기만** 한다.
        #   특히 3·4층은 버튼 높이가 2026-10-12 줄자 추정값이고 **눌러서 확인된 적이 0회**다.
        # 사용자 지정 문구(2026-11-18). ⚠ 이 자리는 **엘베가 아직 움직이기 전**이다
        #   (실기: 누르기 완료 13:42:20 → 이 단계 13:42:24 → 사람이 57.9초 뒤 확인).
        #   로봇은 도착을 알 방법이 없어서 사람에게 묻는 자리이고, 그래서 "N층입니다"는
        #   **도착 선언이 아니라 목표 층 안내**로 들려야 한다. 문구 결정은 사용자.
        _auto_say(f"{dest_floor}층입니다. 버튼을 누르면 하차하겠습니다")
        _auto_set("이동중",
                  f"{dest_floor}층 버튼에 불이 켜졌는지 확인하고 '다음' — "
                  "안 켜졌으면 엘베UI에서 다시 누르세요",
                  wait=True, phase="moving")
        if not _auto_wait_confirm():
            _auto_cancel_in_cabin(dest_floor, "이동중"); return
        if not arm_safe:
            _auto_notify("팔이 안전한지 확인되지 않아 안내를 종료했습니다", stow_hint=True)
            _auto_set("오류", "팔 복귀 미확인 — 베이스 이동 거부(⑥ 하차)")
            _auto_abort_elev(); return
        _auto_set("⑥ 하차", "하차(후진) 중...", phase="exit")
        # seq 를 받아 넘긴다 — 내가 시킨 그 회차의 기록만 인정하기 위해서다.
        # 🔴 반환 둘을 **모두** 확인한다. _elev_scene 독스트링이 "bool 하나면 '전송
        # 실패'와 '안무 없음'을 못 가른다. 그래서 튜플이다"라고 적어 둔 그 구분을
        # 여기서 버리면 양방향으로 틀린다:
        #   · seq=None 로 폴링에 들어가면 첫 검사(seq 비교)가 통째로 건너뛰어지고
        #     n 비교만 남는다. ⑤ press 는 SCENE_MOVES 에 없어 ⑥ 직전 마지막 기록은
        #     항상 ④(n=3) → 즉시 noanmu → **후진 중인 로봇을 세운다.**
        #   · 더 나쁜 쪽: 같은 앱 세션에서 ⑥을 한 번 성공시킨 뒤 다시 돌면 기록이
        #     n=5/running=False/ok=True 로 남아 **후진 0cm 로 done 이 난다.** 그 뒤
        #     리스 반납 → switch_map → 앱 종료(구조 패드 소멸) → /goto 가
        #     사람을 태운 채 돈다. #92 그 자체다.
        # ※ POST 실패(_sent5=False)는 "안 떴다"와 "떴는데 응답만 늦다"를 **가르지
        #   못한다** — /scene 라우트가 자세 전환을 블로킹으로 끝낸 뒤에야
        #   _scene_run_begin 을 부르므로 타임아웃이 두 경우에 다 걸린다. 그래서
        #   추측하지 않고 _exit_failed 로 보낸다: 거기서 /step_stop 이 먼저 나가
        #   혹시 움직이고 있었다면 멈춘다.
        # 멈춘 채 '다음'(하차)을 눌러도 여기서 막힌다 — 정지가 하차보다 우선한다(추가 코드 없이).
        if not _auto_hold("⑥ 하차"):
            _auto_cancel_in_cabin(dest_floor, "⑥ 하차"); return
        _sent5, _seq5 = _elev_scene(5)
        if not _sent5 or _seq5 is None:
            _exit_failed("post" if not _sent5 else "noseq", None, None)
            return
        # 상수 대기로 넘기면(#92) 후진 187.5cm가 10초 넘게 걸리는 동안 리스가 반납돼
        # 이동이 통째로 거부되고, 그 실패가 여기로 전파될 길이 없어 사람을 태운 채
        # 캐빈/문턱에서 /switch_map·/goto로 넘어간다. 씬 ①②③④와 ⑥직전이 전부
        # 확인 대기를 거치는데 이 한 자리만 상수였다.
        ex_reason, ex_res, ex_cm = _elev_wait_exit_done(_seq5)
        # 블랙박스: 하차 종료 시점의 측위. 하차지점 초기화를 끈 뒤(3f31e43)로는 캐빈 안에서 흔들린
        # AMCL 을 목적지 주행이 그대로 이어받는다 — 그 출발값을 남긴다(odom 은 구독 없음).
        _jr("ev", "amcl", where="exit_done", exit_reason=ex_reason, pose=_jr_pose(),
            elev=_jr("elev_brief"))
        if ex_reason == "fallback":
            # 좌표가 거부돼 하드코딩(-187.5cm)으로 물러섰지만 그 후진은 완주했다 =
            # 엘리베이터에서는 나왔다. 목표 자세는 아니므로 경고는 하되 구조 절차는
            # 부르지 않는다 — 나온 로봇을 두고 "도움을 요청하세요"는 오경보다.
            # ⚠ 예전에는 바로 뒤 /switch_map{init_exit} 가 AMCL 을 하차지점으로 재초기화해
            #   폴백을 유발한 측위 오류를 그 단계에서 교정했다. 2026-09-11 그 초기화를 껐으므로
            #   (아래 7단계 주석) 이제 교정되지 않는다 — 목적지 주행이 그 측위를 이어받는다.
            # ex_cm 은 None 일 수 있다(첫 폴링 전에 끝난 경우). 포맷에서 터지면
            # except 로 떨어져 _rescue_hold=False 로 리스가 반납된다 — 도달 가능성은
            # 사실상 0 이지만 결과가 나쁘므로 방어한다.
            _log("AUTO", "⑥ 하차 — 좌표 경로 거부 → 하드코딩 폴백으로 탈출 완주 "
                         + ("(누적 확인 불가)" if not isinstance(ex_cm, float)
                            else f"(누적 {ex_cm:+.1f}cm)")
                         + f". 사유: {(ex_res or {}).get('reason')}"
                         # ⚠ fallback_ok 의 의미가 약하다 — 별건으로 고친다.
                         # _run_scene_moves_legacy 는 _step_abort 와 '스텝이 0.3cm 도
                         # 안 움직임' 둘에서만 ok=False 다. 진동 break 도, 잔여가 남은
                         # 채 끝나도 ok=True 이고, ⑥은 guard_off=True 라 가드 분기도
                         # 죽는다. 즉 fallback_ok=True 는 "엘베에서 나왔다"가 아니라
                         # "명령을 다 쐈고 odom 이 조금 늘었다"에 가깝다. 그런데 이
                         # 값 하나로 구조 절차를 건너뛰고 지도전환·앱종료·/goto 로
                         # 직행한다. 다음 회차에 '나왔는지'의 직접 증거로 바꿔야 한다.
                         )
            # 음성에서 "다음 주행 시작 위치를 확인하세요" 를 뺀다 — 사용자는 위치를
            # 확인할 수 없다. 사실만 알린다(여정은 계속된다).
            _auto_notify("엘리베이터에서 나왔습니다. 자세가 정확하지 않을 수 있습니다")
        elif ex_reason != "done":
            # 지도전환·AMCL 초기화·앱 종료·목적지 주행은 하나도 실행하지 않는다.
            _exit_failed(ex_reason, ex_cm, ex_res)
            return

        # 🔴 층 확정 — 근거는 **사용자의 하차 확인**이다(2026-09-11 사용자 결정).
        #    사용자: "내가 1층으 가기로 했으면 내가 어느 버튼을 눌러 내릴떄는 거기는 무조건 1층인거야.
        #            사람이 귀로 듣고 내리니까"
        #    '이동중' 대기에서 사람이 도착층 안내를 듣고 '다음'을 눌렀고, ⑥ 이 엘리베이터에서 나왔다
        #    (done·fallback — 나오지 못한 경우는 위에서 _exit_failed 로 끝났다). 그러니 여기는 목적층이다.
        #    지도 전환 결과를 근거로 삼지 않는다 — 전 층 yaml 이 같은 지도(all.pgm)라 전환 성공이 층을
        #    말해 주지 않고, 전환이 실패해도 사람은 목적층에 내렸다.
        #    지도 전환·리스 반납 **앞**에 둔다 — 반납이 실패해 여정이 끊겨도 로봇은 이미 목적층 밖이다.
        #    이렇게 해야 다음 여정의 ▲▼ 판정이 옛 층으로 뒤집히지 않는다(verifier S3 재현 경로).
        _current_floor   = dest_floor
        _floor_confirmed = True
        _log("AUTO", f"🗺 층 → {dest_floor}층 확정(사용자 하차 확인)")
        _elev_post("/floor", {"floor": dest_floor, "confirmed": True}, timeout=2)   # /switch_map 과 같은 통보

        # 리스 반납 — 지도전환·AMCL초기화·목적지주행은 가드(라이다 충돌가드)가
        # 켜진 상태로 시작해야 함. 앱 종료(8단계)까지 리스를 끌고 가지 않는다.
        if not _grant_elev_lease(False, "하차 완료"):
            _auto_abort_elev()   # 순서 중요: abort가 먼저(문구 "취소" 세팅) →
                                  # 아래 _auto_set("오류",...)로 덮어써야 UI에 사고원인이 남음
            _auto_set("오류", "🚨 엘베 가드 미복원 — 여정 중단(앱 강제종료)")
            return

        # 7) 지도 전환 (자동) — 하차지점 AMCL 초기화는 하지 않는다(2026-09-11 사용자 결정).
        #    사용자: "하차지점 초기화는 끄자. 이건 안 쓰는 기능 같아"
        #    · `엘리베이터 하차지점` 좌표가 `엘리베이터 문앞` 과 29.22cm / 8.00° 어긋나 있어
        #      (FINDINGS #182/#196) 켜 두면 매 회차 틀린 pose 를 AMCL 에 심는다.
        #    · 전 층 yaml 이 같은 지도(all.pgm)라 AMCL 은 캐빈을 오가며 계속 추적한다.
        #      2026-11-11 층별 지도로 갈라졌지만, 1~4층 지도를 floor5 좌표계로 옮겨 캐빈·문앞이
        #      다섯 층에서 같은 좌표다 — 캐빈 근처 포즈는 지도를 바꿔도 그대로 유효하다.
        #      ⚠ 실기 미확인: 다른 층 지도로 바꾼 직후 AMCL 이 캐빈에서 수렴하는지 확인할 것.
        #    대가: 캐빈 안에서 흔들린 AMCL 을 목적지 주행이 그대로 이어받는다(캐빈 odom 대비
        #    AMCL 28cm 차이 실측). 백엔드 init_exit·_amcl_init_exit 는 남겨 둔다 — 여정과 UI 의
        #    호출처는 이 변경으로 0 이 됐다.
        _auto_set("지도전환", f"{dest_floor}층 지도 전환", phase="exit")
        # 🔴 결과를 본다(2026-09-11 verifier S3 재현). 예전에는 반환을 버렸다 — ok=False 가
        #    HTTP 200 으로 와도, 10s 시간초과가 나도 그대로 /goto 로 갔다. 그러면 틀린 층에서
        #    "🎉 도착"을 선언하고(전 층이 같은 지도 all.pgm 이라 AMCL 이 반박하지 않는다),
        #    _current_floor·확정이 옛 층에 남아 **다음 여정의 ▲▼ 판정이 확정 플래그를 통과한다.**
        #    확인 근거는 **우리가 보낸 이 POST 의 성공 응답**뿐이다. GET /switch_map 의
        #    loaded_floor 는 근거가 못 된다 — 층 지도가 전부 같은 이미지라 틀린 층도 일치로 보인다.
        #    시간초과·예외·본문 없음은 '모름'이다. 모르면 목적지 주행 전에 멈춘다(아래).
        #    층 확정은 내리지 않는다 — 층은 위에서 사용자 하차 확인으로 이미 정해졌고, 지도 전환
        #    실패는 층이 아니라 지도·map_server 쪽 문제다(C2b).
        # 🔵 계측만 — 거동은 바꾸지 않는다(2026-10-02). (당시) `maps/all.yaml` 과 `maps/floor1.yaml`
        #    이 같은 이미지(all.pgm)·같은 origin 인데도 판정이 `5 != 1` 이라 load_map 을 실제로
        #    한다. 그때 AMCL 이 파티클을 재생성하며 **마지막 initialpose(= 여정 전 RViz 로 찍은
        #    5층 포즈)로 돌아갈 가능성**이 있고, 그러면 거기서 60m 주행이 시작된다.
        #    **아직 정황이고 실기 증거는 0건이다.** 전환 전후 포즈가 남으면 주행 한 번으로
        #    확증 또는 반증이 된다 — 그게 이 두 줄의 전부다. 기존 "amcl" ev 모양 그대로다.
        _jr("ev", "amcl", where="before_switch_map", pose=_jr_pose(),
            floor_from=_current_floor, floor_to=dest_floor)
        _sw_body, _sw_err = _http_self_json("/switch_map", {"floor": dest_floor},
                                            _SWITCH_MAP_TIMEOUT)
        _jr("ev", "amcl", where="after_switch_map", pose=_jr_pose(),
            floor_from=_current_floor, floor_to=dest_floor,
            switch_ok=bool(_sw_body) and (_sw_body or {}).get("ok") is True)
        _sw_ok = bool(_sw_body) and _sw_body.get("ok") is True \
            and str(_sw_body.get("floor")) == str(dest_floor)
        _sw_why = ""
        if not _sw_ok:
            _sw_why = (_sw_body or {}).get("error") or _sw_err or f"응답 이상 {_sw_body}"
            _log("AUTO", f"🚨 {dest_floor}층 지도 전환을 확인하지 못했다 — {_sw_why}. 층은 사용자 "
                         f"하차 확인으로 {_current_floor}층 확정 그대로다")
        time.sleep(2)

        # 7.5) Nav2 파라미터 검사를 엘베앱 종료 **앞**으로 당긴다 (2026-11-13)
        #   왜: 이 검사는 ros2 CLI 로 그래프에서 노드 이름을 찾는다. 8) 이 엘베앱을
        #   죽이면 ROS 노드 한 무더기가 동시에 그래프에서 빠지고, 그 1초 뒤에 묻다가
        #   "Node not found" 를 맞았다(2026-11-13 13:16:48 실기 — 노드는 살아 있었고
        #   값도 이미 평소값이었다). 읽기·쓰기는 로봇을 움직이지 않으므로 엘베앱이
        #   떠 있는 동안 해도 안전하다 — 결과만 들고 가서 8) 뒤에 거부한다.
        #   🔴 거부 자리는 옮기지 않았다. 사람이 엘리베이터 밖에 선 뒤에 알린다.
        #   (지도 전환이 이미 실패했으면 결과를 쓸 데가 없다 — 묻지 않는다. 안 물으면
        #    재시도 대기만큼 사용자 통보가 늦어진다.)
        _pad_ok = _nav_params_restore_normal(f"하차 후 {dest}") if _sw_ok else False

        # 8) 엘베앱 OFF (제어권 회수 + 종료)
        _auto_set("엘베종료", "엘리베이터 앱 종료 + 제어권 회수", phase="exit")
        _http_self("/elevator_app", {"running": False})
        time.sleep(1)

        if not _sw_ok:
            # 지도 전환을 확인 못 한 채 목적지로 가지 않는다. 앱 종료(8)까지는 정상 경로와 같게 두었다 —
            # 리스는 이미 반납했고 로봇은 엘리베이터 밖이라, 앱을 남겨 둘 이유가 없다.
            # 음성은 새로 만들지 않는다 — 같은 단계(하차 뒤 목적지 출발 불가)의 기존 문구를 쓴다.
            _auto_notify("엘리베이터에서 나왔지만 목적지로 출발할 수 없습니다. "
                         "도움을 요청하세요")
            _auto_set("오류", f"🚨 {dest_floor}층 지도 전환 확인 실패({_sw_why}) — 목적지 주행 거부 "
                              f"(하차는 완료, 층은 {dest_floor}층 확정). 대시보드에서 지도 전환을 "
                              "다시 하세요", phase="drive")
            return

        if not _pad_ok:
            # 하차는 끝났으니 사람은 엘리베이터 밖이다. 목적지까지는 못 간다 —
            # 조용히 서 있지 않고 사실대로 알린다(뿌리 B: 실패가 사용자에 전달 안 됨).
            # 검사 자체는 7.5) 에서 이미 돌았다(엘베앱이 살아 있는 동안).
            _auto_notify("엘리베이터에서 나왔지만 목적지로 출발할 수 없습니다. "
                         "도움을 요청하세요")
            _auto_set("오류", "🚨 Nav2 파라미터 복원 실패 — 목적지 주행 거부 "
                              "(하차는 완료)", phase="drive")
            return

        # 9) 목적지 주행 (자동)
        _auto_set("주행", f"{dest}로 이동 중...", phase="drive")
        if not _auto_hold("목적지 주행"):
            _auto_set("완료", "목적지 도착 실패", phase="done"); return   # 도착 대기의 취소 결말과 같게
        _jr("ev", "amcl", where="before_dest_goto", pose=_jr_pose(), elev=_jr("elev_brief"))
        _write("iface", f"/goto {dest}")
        arrived = _auto_wait_arrival(dest)
        if not arrived:
            # 🔴 2026-10-02: 여기에 바퀴를 놓는 자리가 **없었다.** 목적지 주행이 실패하거나
            #    시간초과되면 화면에는 '목적지 도착 실패'가 뜨는데 **Nav2 목표는 살아 있어
            #    로봇은 계속 간다.** 사용자가 로봇을 잡고 걷는 중이라 이게 제일 나쁘다.
            #    ②(_auto_front_nav2)·승차지점과 **같은 모양**으로 맞춘다 — 확인 못 하면
            #    fail-closed 로 알리고 끝낸다. 문구도 그 둘의 것을 그대로 쓴다.
            #    도착한 경우에는 부르지 않는다: 정상 종료는 Nav2 가 스스로 서고, 첫 제어권 부여(_elev_app_up_and_lease)가
            #    arrived=True 로 부르는 것은 **제어권을 엘베앱에 넘기기 때문**이다.
            #    여기는 넘길 상대가 없다(여정의 끝).
            if not _nav_release_wheels(arrived, "목적지"):
                _auto_notify("로봇이 멈췄는지 확인하지 못해 안내를 종료했습니다. 도움을 요청하세요")
                _auto_set("오류", "🚨 Nav2 가 바퀴를 놓았는지 확인 못 함 — 목적지 주행 중단",
                          phase="done")
                return
        _auto_set("완료", f"🎉 {dest} 도착! 여정 완료" if arrived
                  else "목적지 도착 실패", phase="done")
    except Exception as e:
        _jr("exception")                        # traceback 전문 — repr 만으로는 줄번호가 없다
        _auto_set("오류", f"여정 예외: {e!r}")
    finally:
        # 최종 보루 — 위 정상 반납(하차 직후)을 못 탄 모든 이탈 경로(예외·취소·
        # 좌표없음 등)에서 리스가 켜진 채 방치되면 가드가 계속 꺼져 있다.
        try:
            if _rescue_hold:
                # ⑥ 하차 미완료 — 반납하면 엘베앱 패드가 첫 줄에서 거부돼 문턱에 낀
                # 로봇을 빼낼 수단이 사라진다. 해제는 /elevator_app {running:false}
                # 한 곳에서만 (거기서 리스도 물리적으로 소멸).
                _log("ELEVLEASE", "구조 대기 — 제어권 유지(하차 미완료). "
                                  "엘베앱 종료 시 해제됨")
            elif _elev_lease_held and not _grant_elev_lease(False, "여정 종료(finally)"):
                _log("ELEVLEASE", "🚨 최후보루 반납 실패")
        except Exception:
            pass
        with _auto_lock:
            _AUTO["active"] = False; _AUTO["waiting"] = False; _AUTO["paused"] = False
        _jr_end()     # 블랙박스 run_end — finally 맨 끝(리스 반납 결과까지 담는다)


# ── 여정 블랙박스 훅 보조 ─────────────────────────────────────────────────────────
# 전부 **메모리 값만** 읽고 스스로 예외를 삼킨다(여정 스레드에서 불린다).
# 파일·/proc·pgrep 이 드는 것은 deferred 로 writer 스레드에 넘긴다.

def _jr_pose():
    """pose 복사본 + 신선도. amcl_pose 는 정지 중 갱신되지 않는 게 정상이라 pose_age 하나로는
    '멈춤'과 '측위 사망'을 못 가른다 → 마지막 0 아닌 cmd_vel 경과를 나란히 둔다
    ("명령은 나가는데 pose 가 안 온다"만이 측위 사망 시그니처다)."""
    try:
        now = time.monotonic()
        pa = _ready.get("amcl") or 0.0
        return dict(_robot_pose,
                    pose_age_s=(round(now - pa, 1) if pa > 0 else None),
                    cmd_age_s=(round(now - _last_move_cmd, 1) if _last_move_cmd > 0 else None),
                    cov={k: _amcl_cov.get(k) for k in ("xx", "yy", "yawyaw")})
    except Exception:
        return None


def _jr_sample():
    """1Hz 샘플 — 여정 스레드가 아니라 샘플러 스레드에서 불린다."""
    # 🔴 2026-10-12 — 사람 추적을 같이 남긴다(메모: "사회적 이동이 제대로 됐는지 나중에 확인").
    #   종전에는 **경유지를 실제로 끼웠을 때만** interface 쪽 로그에 `[Modifier]` 한 줄이
    #   남았다. 그래서 "사람이 없어서 안 비켰다" 와 "추적기가 안 떠서 못 비켰다" 를
    #   **사후에 가를 수 없었다**(2026-10-12 12:50 주행: 토글 ON 기록은 있는데 경유지 0건).
    #   여기 같은 파일·같은 시계에 남기면 여정 단계와 바로 대조된다.
    _pn, _page, _pcls = _people_snapshot()
    return {"pose": _jr_pose(), "step": _AUTO.get("step"), "phase": _AUTO.get("phase"),
            "waiting": _AUTO.get("waiting"), "floor": _current_floor,
            "lease_held": _elev_lease_held,
            # 🔴 전압·전류 (2026-11-05). HB(10초)보다 촘촘한 1Hz 기록이고, 여정 단계와
            #   같은 파일·같은 시계에 남아 "어느 단계에서 전압이 떨어졌나"를 바로 본다.
            #   11/05 전원 차단 때 이 필드가 없어서 brownout 을 확정할 수 없었다.
            "batt_v": _battery.get("voltage"), "batt_a": _battery.get("current"),
            "charging": _battery.get("charging"),
            # people_n=None 은 "한 번도 못 받았다"(추적기 미기동)이고 0 은 "봤는데 없었다"다.
            # 둘을 반드시 구분해서 적는다 — 이 구분이 없어서 오늘 원인을 못 가렸다.
            "people_n": _pn, "people_age_s": _page, "people_cls": _pcls or None,
            "social_nav": _social_nav_enabled}


def _jr_procs():
    """writer 스레드에서 — 세 프로세스가 **실제로 로드한** 코드의 정체(/proc·mtime·md5).
    엘베앱은 이미 떠 있으면 재사용되므로(아래 _auto_run) pid 로 기동 시각을 따로 잰다."""
    out = {"dash": _jlog.proc_identity(os.getpid(), __file__, at_import=_DASH_SRC)}
    ip = _procs.get("iface")
    out["iface"] = _jlog.proc_identity(
        getattr(ip, "pid", None) if (ip is not None and ip.poll() is None) else None,
        THIS_DIR / "interface.py")
    ep = _procs.get("elevator")
    if ep is not None and ep.poll() is None:
        pids, via = [ep.pid], "popen"
    else:
        pids, via = _elev_app_pids(), "proc_scan"
    out["elev"] = _jlog.proc_identity(pids[0] if pids else None,
                                      THIS_DIR / "elevator_button_press/main.py",
                                      found=len(pids), via=via)
    return out


def _jr_begin(dest, remote_addr=None):
    """run_start — /auto_goto 가 여정 스레드를 띄우기 **직전**(요청 스레드)."""
    if _JR is None:
        return
    try:
        _JR.begin(dest, {
            "remote_addr": remote_addr, "cur_floor": _current_floor,
            "floor_confirmed": _floor_confirmed, "loaded_map_path": _loaded_map_path,
            "manual_mode": _manual_mode, "lease_held": _elev_lease_held,
            "rescue_hold": _rescue_hold, "battery": dict(_battery), "pose": _jr_pose(),
            "readiness": {"amcl": _readiness_amcl(),
                          "battery": _readiness_signal("battery", "배터리"),
                          "handle": _readiness_signal("handle", "손잡이"),
                          "nav2": _readiness_polled("nav2", "nav2"),
                          "gripper_camera": _readiness_polled("gripper_camera", "그리퍼캠"),
                          "elev_app": _readiness_polled("elev_app", "엘베앱"),
                          "people_tracker": _readiness_people()},
        }, deferred={
            "dest_floor": lambda: (_loc(dest) or {}).get("floor"),   # yaml 읽기 — writer 에서
            "procs": _jr_procs,
            # 🔴 이 주행이 "사회적 회피를 켜고 돌린 것"인지 **시작 시점에 못 박는다.**
            #   실제 효력은 /tmp/social_nav_enabled 파일에 있으므로 메모리가 아니라
            #   파일을 읽는다. 없으면 OFF(interface 와 같은 fail-closed).
            # 🔴 deferred 는 {필드명: **함수**}다 — 괄호를 붙여 호출하면 값이 들어가고
            #   writer 가 그 값을 호출하려다 TypeError 로 기록을 통째로 잃는다
            #   (2026-11-02 실측: 블랙박스 5건에 deferred_err, ablation 은 추가 후
            #    2건 전부 유실 — 어느 절제 조건이었는지 로그에 안 남았다).
            "social_nav": _read_social_nav_flag,
            "people_tracker": lambda: (_people_snapshot()[0] is not None),
            # 🔴 절제 조건을 **시작 시점에** 박는다. 나중에 로그만 보고 "이건 어느
            #   조건이었지"를 되짚을 수 없으면 그 주행은 데이터로 못 쓴다.
            "ablation": _ablation,
        }, sample_fn=_jr_sample)
    except Exception:
        pass


def _jr_end():
    """run_end — `_auto_run` finally 맨 끝. 물리 상태는 '실패한 단계부터 재개'의 입력이 된다.

    🔴 구간 게이트도 여기서 반드시 푼다. 여정이 어떻게 끝나든(성공·취소·예외)
    이 자리는 지나므로, 엘베 구간에서 중단된 채 끝나도 사람 추종이 영구히
    꺼진 상태로 남지 않는다."""
    _social_nav_suspend(False, "여정 종료")
    if _JR is None:
        return
    try:
        _JR.end({"dest": _AUTO.get("dest"),
                 "arm_safe": _AUTO.get("arm_safe"), "lease_held": _elev_lease_held,
                 "rescue_hold": _rescue_hold, "cancel_flag": bool(_AUTO.get("cancel")),
                 "mode": _AUTO.get("mode"), "dest_floor": _AUTO.get("dest_floor"),
                 "floor": _current_floor, "floor_confirmed": _floor_confirmed,
                 "pose": _jr_pose()},
                deferred={"elev_running": _elev_app_running})   # pgrep — writer 에서
    except Exception:
        pass


def _jr_gate_arrival(name, tx, ty, t0, stable_since, tol, timeout, why, result,
                     yaw_still=None, yaw_err=None, d_line=None,
                     nav_done=None, fell_back=None, extra_waited_s=None):
    """_auto_wait_arrival 의 판정 — 마지막 거리·정지 지속·경과·pose 신선도·yaw 정지량·방위 오차.

    yaw_still_deg: 마지막 폴링 간 yaw 변화(°). 도착 '정지' 판정의 두 축 중 하나인데(다른 하나는
    xy 2cm) 여기 없어서 C4(f2973cb, 제자리 회전 중 도착 선언 A2 수정)를 기록으로 증명할 수
    없었다. 임계는 _ARRIVE_YAW_STILL_DEG(1.0°) — 값이 그보다 작으면 yaw 축은 통과였다는 뜻이다.
    None = 비교할 직전 표본이 없었다(첫 폴링·멈춤 직후).

    yaw_err_deg / yaw_tol_deg / aligned: 2026-10-07 에 판정에 **더해진** 방향 항(목표 방위와의
    절대 오차). yaw_still 때와 같은 이유로 기록한다 — 없으면 "방향이 맞아서 통과했다"를
    블랙박스로 증명할 수 없다. yaw_err_deg=None 이면 방향 검사를 **안 한 호출**이라는 뜻이고
    (목표에 z/w 가 없거나 check_yaw=False), 그때 aligned 는 True 로 남는다 = 예전과 같은 판정."""
    if _JR is None:
        return
    try:
        now = time.monotonic()
        _JR.gate("arrival", inputs={"name": name, "x": tx, "y": ty, "tol": tol,
                                    "timeout": timeout},
                 result=result, why=why,
                 d_last=(_dist_to(tx, ty) if tx is not None else None),
                 settled_s=(round(now - stable_since, 2) if stable_since else None),
                 elapsed_s=(round(now - t0, 1) if t0 else None), pose=_jr_pose(),
                 yaw_still_deg=(round(yaw_still, 2) if isinstance(yaw_still, (int, float)) else None),
                 yaw_still_thr_deg=_ARRIVE_YAW_STILL_DEG,
                 yaw_err_deg=(round(yaw_err, 2) if isinstance(yaw_err, (int, float)) else None),
                 yaw_tol_deg=_ARRIVE_YAW_TOL_DEG,
                 aligned=(True if not isinstance(yaw_err, (int, float))
                          else abs(yaw_err) <= _ARRIVE_YAW_TOL_DEG),
                 # Nav2 완료 신호(`/tmp/navigation_active`). nav_done=None 이면 신호를 **안 쓴
                 # 호출**이고(wait_nav_done=False), fell_back=True 는 **추가대기를 다 쓰고도
                 # 완료를 못 보고 통과한** 구간이다 — 실측상 방향이 제일 나빴던 구간이라
                 # 이 플래그가 쌓이는 것을 보고 "실패로 올릴지"를 나중에 결정한다.
                 nav_done=nav_done, fell_back=fell_back, extra_waited_s=extra_waited_s,
                 # 상한이 왜 그 값이었나 — 거리로 만든 경우 직선거리도 같이 남긴다.
                 timeout_s=timeout, d_line_m=d_line)
    except Exception:
        pass


def _jr_confirm_id(step, msg):
    """'다음' 자리 식별자 — 리포트가 자리별로 묶는 키
    (wip/20260911-confirm-points-inventory.md 의 C1~C9). `_auto_set(..., wait=True)` 의 단계
    이름·문구로 가른다. 문구를 바꾸면 여기도 같이 볼 것 — 못 가르면 'C?_<단계>' 로 남아
    리포트에서 바로 보인다."""
    m = msg or ""
    if step in ("③ 문열림", "④ 엘리베이터 안") and "전송 실패" in m:
        return "C5_scene_post_fail"
    if step == "② 문앞정렬":
        return "C3_front_arrive_fail" if "도착 실패" in m else "C4_front_arrived"
    return {"① 호출": "C1_call_press", "재시도": "C2_press_retry_manual",
            "③ 문열림": "C6_door_open", "④ 엘리베이터 안": "C7_ride_in",
            "⑤ 층선택": "C8_floor_press", "이동중": "C9_moving_exit"}.get(step, f"C?_{step}")


if _JR is not None:
    _JR.pose_fn = _jr_pose
    _JR.confirm_id_fn = _jr_confirm_id


@app.after_request
def _jr_after_request(resp):
    """블랙박스 — 응답을 **읽기만** 한다. 무엇이 터져도 resp 를 그대로 돌려준다.
    두 가지를 잡는다(2026-09-11 verifier):
      · /auto_goto 거부 사유 — 지금은 화면 토스트로만 사라진다(여정 파일이 안 생기는 실패).
      · /switch_map 응답 본문 — ok=False 가 HTTP 200 으로 와서 `_http_self` 가 True 로 넘긴다.
        여정의 하차 후 지도 전환이 그 반환을 보지 않는다. 여기서는 **기록만** 한다."""
    try:
        if _JR is not None and request.method == "POST":
            if request.path == "/switch_map":
                _JR.gate("switch_map_resp", status=resp.status_code,
                         body=resp.get_json(silent=True), req=request.get_json(silent=True))
            elif request.path == "/auto_goto":
                body = resp.get_json(silent=True) or {}
                if not body.get("ok"):
                    _JR.reject((request.get_json(silent=True) or {}).get("dest"),
                               body.get("error"), status=resp.status_code,
                               remote_addr=request.remote_addr)
    except Exception:
        pass
    return resp

@app.route("/auto_goto", methods=["POST"])
def auto_goto():
    if _AUTO["active"]:
        return jsonify(ok=False, error="이미 여정 진행 중")
    dest = ((request.json or {}).get("dest") or "").strip()
    if not dest:
        return jsonify(ok=False, error="목적지 없음"), 400
    if _manual_mode:
        return jsonify(ok=False, error="수동 모드 — 자동 모드로 전환하세요")
    # 사진모드 엘베앱으로 여정을 돌리면 detections가 영원히 비어 _elev_wait_ready가
    # 45s 타임아웃 → /press 거부 → 재시도도 거부 → 여정 중단이다. fail-closed라
    # 물리 사고는 없지만 arm_safe가 False로 남아 이후 베이스 이동이 전부 거부된다 —
    # 시각장애인이 팔 나온 채 홀에 발이 묶인다. 시작 전에 막는다.
    if _elev_app_running():
        # 한 번 못 읽었다고 단정하지 않는다. 엘베앱은 start_infer_server()의 모델
        # 로딩(블로킹, 수초)을 마친 뒤에야 :5000을 여는데, 그 창이 최대 20초다
        # (_wait_elev_app_up의 timeout=20이 그 기대치를 말해준다). 그 사이 /status는
        # 계속 None이라, 즉시 거부하면 아무 이상 없는 정상 기동을 잘라버린다.
        # (사진모드는 모델 로딩을 건너뛰어 빠르므로 이 창에 걸리는 건 정상 모드다.)
        _st = None
        for _i in range(3):
            _st = _elev_status(timeout=1.0)
            if _st is not None:
                break
            if _i < 2:          # 마지막 회차 뒤엔 잘 이유가 없다(순수 낭비 0.4s)
                time.sleep(0.4)
        if _st is None:
            # 모르면 안 움직인다. 앱이 떠 있는데 상태를 못 읽으면 모드도 모르는
            # 것이고, 그 상태로 여정이 성공할 시나리오가 없다 — 하류가 어차피
            # 실패하는데 그 실패는 팔이 나온 채 홀에 발이 묶이는 형태다.
            # 사유는 사진모드와 구분해서 낸다(운영자가 원인을 알아야 한다).
            # 재시도 1.2초로는 20초 로딩 창을 못 덮으므로, 문구가 그 가능성을
            # 말해야 한다 — "엘베앱을 확인하세요"는 할 일을 틀리게 지시한다.
            return jsonify(ok=False, error="엘베앱 상태를 읽을 수 없어 여정을 시작하지 "
                                           "않습니다 — 기동 중일 수 있습니다(OCR 모델 "
                                           "로딩, 최대 20초). 잠시 후 다시 시도하세요"), 409
        if _st.get("no_ocr"):
            return jsonify(ok=False, error="사진모드에서는 여정을 시작할 수 없습니다 "
                                           "— 엘베앱을 정상 모드로 다시 켜세요"), 409
    _jr_begin(dest, request.remote_addr)     # 블랙박스 run_start — 스레드 시작 직전
    threading.Thread(target=_auto_run, args=(dest,), daemon=True).start()
    return jsonify(ok=True, dest=dest)

@app.route("/auto_advance", methods=["POST"])
def auto_advance_set():
    """자동 넘김 토글. 여정 **밖에서만** 바꾼다 — 도는 중에 바꾸면 흐름이 갈린다."""
    global _auto_advance_pref
    if _AUTO.get("active"):
        return jsonify(ok=False, error="여정 중에는 바꿀 수 없습니다 — 다음 여정부터 적용"), 409
    _auto_advance_pref = bool((request.json or {}).get("on", False))
    _log("AUTO", f"자동 넘김 토글 — {'ON' if _auto_advance_pref else 'OFF'}")
    return jsonify(ok=True, on=_auto_advance_pref)


@app.route("/auto_confirm", methods=["POST"])
def auto_confirm():
    """블로커 단계 '다음 확인' — 대기 해제.

    안무가 도는 동안(waiting=False)에는 아무 일도 하지 않는다. UI가 버튼을 비활성으로
    두지만 그건 화면일 뿐이고, 여기서도 막아야 잠금이 진짜 잠금이 된다.
    그때 진행하려면 /auto_force 를 써야 한다 — 그쪽은 로봇을 먼저 멈춘다.

    🔴 멈춤(paused) 중에도 막는다. 예전에는 여기서 waiting=False 로 **접수**됐고,
    _auto_wait_confirm 은 멈춤 동안 _auto_pause_wait 에 막혀 있다가 ▶ 재개 순간 그 값을
    보고 즉시 다음으로 넘어갔다. 사고 모양: ① 정렬 완료 → ■ 정지 → 사람이 로봇 앞으로 감
    → 습관적으로 '다음'(화면은 무반응처럼 보인다) → ▶ 재개 → **팔이 즉시 버튼으로 뻗는다.**
    화면만 막으면 옛 탭·폰이 샌다 — 그래서 서버가 본체다."""
    with _auto_lock:
        step = _AUTO.get("step", "")          # 블랙박스·로그용 — 판정에 안 쓴다
        if _AUTO.get("active") and _AUTO.get("paused"):
            locked = "paused"
        elif _AUTO.get("active") and not _AUTO.get("waiting"):
            locked = "busy"
        else:
            _AUTO["waiting"] = False
            # 접수된 '다음'만 번호를 올린다 — 위 confirm_n 주석(당김과 구분).
            _AUTO["confirm_n"] = _AUTO.get("confirm_n", 0) + 1
            locked = None
    if locked == "paused":
        _log("AUTO", f"'다음 확인' 무시 — [{step}] 멈춤 중이다 (▶ 재개 후 다시)")
        _jr("human", "confirm_paused", step=step, remote_addr=request.remote_addr)
        return jsonify(ok=False, error="멈춤 중 — ▶ 재개 후 다시"), 409
    if locked == "busy":
        _log("AUTO", f"'다음 확인' 무시 — [{step}] 동작 중이라 잠겨 있다 "
                     "(그래도 넘어가려면 '강제로 넘어가기')")
        _jr("human", "confirm_locked", step=step, remote_addr=request.remote_addr)
        return jsonify(ok=False, error="동작 중 — 잠김"), 409
    if _AUTO.get("active"):
        # 받아들인 클릭도 남긴다 — 예전엔 잠겨서 무시된 클릭만 로그가 있어 "누가 언제 눌러
        # 넘어갔나"가 없었다(2026-09-11 advisor). 대기 시간은 블랙박스가 잰다.
        _w = _jr("human", "confirm", step=step, remote_addr=request.remote_addr)
        _log("AUTO", f"'다음 확인' 수락 — [{step}]"
                     + (f" (대기 {_w:.0f}s)" if isinstance(_w, (int, float)) else ""))
    return jsonify(ok=True)


@app.route("/auto_force", methods=["POST"])
def auto_force():
    """'강제로 넘어가기' — 진행 중인 안무를 **먼저 멈추고**, 그다음 대기를 푼다.

    순서를 바꾸면 안 된다. 로봇이 도는 채로 다음 씬으로 넘어가면, 이 잠금이 막으려던
    바로 그 상황이 된다. 정지가 먼저, 진행이 나중이다.
    """
    with _auto_lock:
        if not _AUTO.get("active"):
            return jsonify(ok=False, error="자동 여정이 진행 중이 아닙니다"), 409
        step = _AUTO.get("step", "")
        paused = bool(_AUTO.get("paused"))
    if paused:
        # 멈춤 중 강제는 '다음 확인'보다 나쁘다 — 대기를 건너뛰는 신호(force)를 세워 두면
        # ▶ 재개 순간 확인 절차 **없이** 다음 단계가 시작된다. 멈춤을 먼저 풀게 한다.
        _log("AUTO", f"'⏭ 강제' 무시 — [{step}] 멈춤 중이다 (▶ 재개 후 다시)")
        _jr("human", "force_paused", step=step, remote_addr=request.remote_addr)
        return jsonify(ok=False, error="멈춤 중 — ▶ 재개 후 다시"), 409
    # 1) 정지가 먼저 (_step_abort → 안무 스레드와 현재 스텝 중단)
    # 🔴 2026-11-18 — 누르기 시퀀스는 _step_abort 를 안 본다(런스톱만). 엘베앱이
    #   pressing 을 같이 돌려주므로 그 사실을 로그·응답에 싣는다.
    _sr = _elev_post("/step_stop", {}, timeout=3)
    stopped = _sr is not None
    _press_on = bool((_sr or {}).get("pressing"))
    # 2) 무엇을 어떤 상태에서 강제했는지 남긴다 — 다음 로그 판독에 이게 필요하다
    res = (_elev_status(timeout=1.5) or {}).get("scene_result") or {}
    where = (f"씬{res.get('n')} " + ("실행 중" if res.get("running") else
             ("완료" if res.get("ok") else f"미달·중단({res.get('reason')})"))
             + (f" — {_scene_res_txt(res)}" if _scene_res_txt(res) else "")
             ) if res else "엘베앱 상태 조회 실패"
    _log("AUTO", f"⏭ 강제로 넘어가기 — [{step}] 에서 사람이 눌렀다. "
                 + ("베이스 정지 요청 전송됨" if stopped
                    else "🚨 정지 요청 전송 실패 — 로봇이 계속 움직일 수 있다")
                 + ("" if not _press_on else
                    "  🚨 누르기 진행 중이라 팔은 안 선다 — 런스톱만 듣는다")
                 + f" / 그 시점: {where}")
    _jr("human", "force", step=step, stopped=stopped, pressing=_press_on, where=where,
        remote_addr=request.remote_addr)
    # 3) 그다음에 진행
    with _auto_lock:
        _AUTO["force"] = True
        _AUTO["waiting"] = False
    return jsonify(ok=True, stopped=stopped, pressing=_press_on)

@app.route("/auto_cancel", methods=["POST"])
def auto_cancel():
    """⏹ 여정 취소. notify_iface=False 면 interface 로 /cancel 을 되돌려 보내지 않는다.

    🔴 되돌림이 필요한 쪽과 해로운 쪽이 다르다:
      · 화면의 ⏹ → 인터페이스는 모르므로 /cancel 로 세운다(기본값). ⚠ 당김은 interface._handle_pull 이 직접 기본값으로 부른다 — 되돌림이 PAUSED 를 덮는다(미해결, docs/handover/SoNA_인수인계서 15장 열린 결함 참고)
      · 인터페이스가 **스스로** 부른 취소(목적지 변경·종료·무응답) → 그 되돌림이
        이벤트 큐에 들어와 `_go_locked("수동 모드 전환")` 으로 **방금 정한 상태를
        덮는다.** 2026-11-18 13:45:02 실측: 당김이 "문제가 있으신가요?"를 말하고
        3.4초 뒤 스스로 LOCKED 가 되어 사용자가 답할 틈이 없었다. 그쪽 경로는
        인터페이스가 자기 상태를 이미 정했으므로 되돌림이 해롭기만 하다.
    """
    _notify = True
    try:
        _notify = bool((request.json or {}).get("notify_iface", True))
    except Exception:
        pass                      # 본문 없음·파싱 실패 = 기존 동작(되돌림 보냄)
    with _auto_lock:
        _AUTO["cancel"] = True; _AUTO["waiting"] = False
    _jr("human", "cancel", step=_AUTO.get("step"), remote_addr=request.remote_addr)
    if _notify:
        _write("iface", "/cancel")
    else:
        _log("AUTO", "⏹ 취소 — interface 가 스스로 부른 것이므로 /cancel 을 "
                     "되돌려 보내지 않는다(그쪽 상태를 덮지 않게)")
    return jsonify(ok=True)


@app.route("/auto_pause", methods=["POST"])
def auto_pause():
    """⏸ 멈춤 — 돌고 있는 여정만 멈춘다(풀기는 /auto_resume). 아니면 409.

    왜 필요한가 (2026-11-18 실기): 손잡이 버튼이 **주행 중**에 눌리면 인터페이스가
    NAV→PAUSED 로 가도록 원래 설계돼 있었다(`_handle_button` 의 `State.NAV` 분기).
    그런데 여정 중에는 버튼이 전부 /auto_confirm 으로 가로채여 409 로 거부되고
    `return` 으로 끝났다 — 그 분기가 죽어 있었다. 사용자가 13:37:39·13:44:23~55 에
    여섯 번 눌렀고 여섯 번 다 **침묵**이었다(음성 0건).

    그 분기를 살리려면 **대시보드도 같이 멈춰야** 한다. 인터페이스만 멈추면
    (_go_paused → nav.stop) 여정 스레드는 계속 주행 중이라 믿고, 도착 대기가
    시간초과돼 '목적지 도착 실패'로 끝난다. 멈춤이면 `_auto_wait_arrival` 이
    멈춘 시간을 시간초과에서 빼고 풀릴 때 목표를 다시 낸다 — 그 경로를 탄다.

    ■ 정지(/stop)와 다른 점: /stop 은 인터페이스에 /cancel 을 되돌려 보내
    LOCKED(무음)로 만든다. 여기서는 인터페이스가 **스스로** PAUSED 로 가서
    "문제가 있으신가요?"를 말하므로, 되돌려 보내면 그 음성을 덮는다.
    그래서 이 라우트는 멈춤 플래그만 세운다(바퀴는 부른 쪽이 이미 세웠다).
    """
    with _auto_lock:
        active  = bool(_AUTO.get("active"))
        already = bool(_AUTO.get("paused"))
        ok = active and not already
        if ok:
            _AUTO["paused"] = True
        step = _AUTO.get("step", "")
    if not ok:
        return jsonify(ok=False,
                       error=("이미 멈춤" if already else "여정이 없습니다")), 409
    _log("AUTO", f"⏸ 멈춤 — [{step}] 손잡이·외부 요청 ({request.remote_addr})")
    _jr("human", "pause", step=step, remote_addr=request.remote_addr)
    return jsonify(ok=True)

@app.route("/auto_resume", methods=["POST"])
def auto_resume():
    """▶ 재개 — 멈춘 여정만 푼다(STOP S2). 여정이 없거나 멈춤이 아니면 409.
    끊긴 명령의 재발행은 여정 스레드가 한다(S1: 도착 대기는 /goto, 조준 대기는 /select — 누르기는 안 한다)."""
    with _auto_lock:
        ok = bool(_AUTO.get("active") and _AUTO.get("paused"))
        if ok:
            _AUTO["paused"] = False
        step = _AUTO.get("step", "")
    if not ok:
        return jsonify(ok=False, error="멈춘 여정이 없습니다"), 409
    _log("AUTO", f"▶ 재개 — [{step}] ({request.remote_addr})")
    _jr("human", "resume", step=step, remote_addr=request.remote_addr)
    return jsonify(ok=True)

@app.route("/auto_status")
def auto_status():
    with _auto_lock:
        return jsonify(**{k: _AUTO[k] for k in
                          ("active", "dest", "step", "msg", "waiting",
                           "force", "phase", "dest_floor", "mode", "paused",
                           # step_t0: 단계 경과 표시용(#jv-elapsed). auto_advance:
                           # "이 여정이 단계마다 나를 기다리는가" — 화면에 없으면
                           # 운영자가 토글을 켜 놓고도 왜 멈췄는지 알 수 없다
                           # (2026-11-05 사용자가 실제로 그걸 물었다).
                           "step_t0", "auto_advance")})

# 장소 목록의 ✅ 배지 기준. 2026-11-02 사용자 결정: location.yaml 의 좌표는 전부
# 실측·검증된 것이므로 모두 ✅ 로 표시한다(아래 /locations 가 confirmed=True 고정).
# 그 전에는 옛 ITRC 행사장 부스 이름 7개만 담은 집합이어서 현재 목록(101~528호)과
# 하나도 겹치지 않아 143개가 **전부 ⬜** 였다 — 배지가 정보를 0 비트 담고 있었다.
# 나중에 "주행 검증된 방만 ✅" 로 되살리려면 여기 집합을 되돌리고 confirmed 를
# `n in _CONFIRMED_LOCATIONS` 로 바꾸면 된다.

@app.route("/goto", methods=["POST"])
def goto():
    """장소 목록 클릭 → 즉시 출발 (2026-07-24 사용자 결정: 확인 절차 생략).
    interface의 /goto 직행 통로 사용 — GPT·별칭 해석·마이크 전부 건너뜀.
    (음성 흐름의 확인 절차는 별개로 유지 — 이건 클릭 전용 경로)"""
    _g = _journey_gate('장소 클릭 주행')
    if _g:
        return _g
    name = ((request.json or {}).get("name") or "").strip()
    if not name:
        return jsonify(ok=False, error="이름 없음"), 400
    if _manual_mode:
        return jsonify(ok=False, error="수동 모드에서는 불가 — 자동 모드로 전환하세요")
    if not _nav_params_restore_normal(f"수동 /goto {name}"):
        return jsonify(ok=False, error="Nav2 파라미터를 평소값으로 되돌리지 못했습니다 "
                                       "— 주행을 거부했습니다(로그 확인)"), 409
    _write("iface", f"/goto {name}")
    # 🔴 출발 직전에 드라이버 모드를 보장한다 — position 모드로 남아 있으면 Nav2 가
    #   경로를 내도 바퀴가 한 번도 안 돈다(2026-10-14, 281회 거부). 이미 navigation
    #   모드면 그대로 성공이라 매번 불러도 안전하다.
    _ensure_navigation_mode(f"출발 {name}")
    _log("MAIN", f"🖱 장소 클릭 → '{name}' 즉시 출발")
    return jsonify(ok=True)

@app.route("/locations")
def get_locations():
    import yaml
    yaml_path = THIS_DIR / "../config/location.yaml"
    try:
        data = yaml.safe_load(yaml_path.read_text("utf-8")) or {}
        locs = data.get("locations") or {}
    except Exception:
        locs = {}
    return jsonify(locations=[
        {"name": n, "confirmed": True,
         "floor": (v or {}).get("floor")}   # 층 메타데이터 (없으면 null = 공용)
        for n, v in locs.items()
    ])

# ── 시스템 프로세스 관리 ──────────────────────────────────────────────────────────
_sys_procs: dict = {}

_ROS_SOURCE = (
    "source /opt/ros/humble/setup.bash && "
    "source /home/hello-robot/ament_ws/install/setup.bash 2>/dev/null; "
)

_SYS_PROC_DEFS = {
    "launch": {
        "label": "ROS2 Launch",
        # exec: bash가 ros2 launch 프로세스로 자체 교체됨
        # → proc.pid = ros2 launch 자신 → proc.wait()가 모든 노드 종료 후까지 대기
        # exec 없이는 bash만 대기하고 ros2 launch + rplidar 등이 orphan으로 남아 모터가 계속 돔
        "cmd": ["bash", "-c",
                _ROS_SOURCE +
                "exec ros2 launch /home/hello-robot/GitHub/visually-impaired-navigation-robot/"
                "src/blind_nav_system/launch/stretch_robot_process.launch.xml"],
        "log_tag": "ROS2",
        "kill_timeout": 20,    # ros2 launch의 모든 노드 graceful shutdown 완료 대기
        "auto_free_lock": True, # 만약 SIGKILL로 강제 종료됐을 때 Stretch filelock 안전망
        # 🔴 라이다를 띄우는 것은 **런치뿐이다.** 종료 뒤 rplidar 정리·모터 정지를
        #   돌려도 되는 유일한 항목이라는 표시다(2026-10-14, 아래 _do_kill 참조).
        "owns_lidar": True,
    },
    "rviz": {
        "label": "RViz2",
        # 사전 구성 설정(-d)으로 실행: Map(Transient Local)·RobotModel·LaserScan·
        # 2D Pose Estimate 도구 포함 — 맨 RViz의 "지도 안 뜸" 수동 설정 반복 제거.
        # 설정 파일이 없으면 맨 RViz로 폴백.
        "cmd": ["bash", "-c", _ROS_SOURCE +
                "if [ -f /home/hello-robot/robot_view.rviz ]; then "
                "exec ros2 run rviz2 rviz2 -- -d /home/hello-robot/robot_view.rviz; "
                "else exec ros2 run rviz2 rviz2; fi"],
        "log_tag": "RVIZ",
    },
    "battery": {
        "label": "배터리 확인",
        "cmd": ["bash", "-c", "stretch_robot_battery_check.py"],
        "log_tag": "BATT",
    },
    "free": {
        "label": "프로세스 정리",
        "cmd": ["bash", "-c", "stretch_free_robot_process.py"],
        "log_tag": "FREE",
    },
    "home": {
        "label": "홈 위치",
        "cmd": ["bash", "-c", "stretch_robot_home.py"],
        "log_tag": "HOME",
    },
}


def _proc_zombie(pid) -> bool:
    """좀비(Z)인가. os.kill(pid, 0)은 좀비에도 성공하므로 그것만으로는 못 가른다.
    comm에 공백·괄호가 들어갈 수 있어 마지막 ')' 뒤부터 파싱한다(상태는 그 첫 필드)."""
    try:
        with open(f"/proc/{pid}/stat", "rb") as f:
            tail = f.read().decode("utf-8", "replace").rsplit(")", 1)[-1].split()
        return bool(tail) and tail[0] == "Z"
    except Exception:
        return False


def _proc_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except (ProcessLookupError, OSError):
        return False
    return not _proc_zombie(pid)


# 외부(= 이 대시보드가 띄우지 않은) 프로세스 탐지. name → pid.
# _sys_procs와 섞지 않는다 — 그건 Popen 핸들 dict이고 poll()에 의미가 있다.
# 가짜 핸들을 섞으면 대시보드가 자기 상태에 대해 거짓말하는 구조가 하나 더 생긴다.
# (나중에 종료를 지원하게 되면 여기서 PID를 꺼내 쓰면 된다.)
_sys_ext: dict = {}

# 런치 경로를 여기에 다시 적지 않는다 — _SYS_PROC_DEFS의 cmd에서 뽑는다.
# 두 곳에 적으면 한쪽만 바뀌었을 때 탐지가 '조용히' 죽고 이중 기동 방지가 통째로
# 사라진다(무음 실패라 미러 드리프트 중에서도 나쁜 쪽이다).
# 뽑기에 실패하면 빈 문자열이 되어 "" in cmdline 이 항상 참이 되는 참사가 나므로,
# 실패를 플래그로 남기고 _sys_start_gate가 fail-closed로 거부한다.
import re as _re_sys
_m_launch = _re_sys.search(r"/\S+\.launch\.xml", _SYS_PROC_DEFS["launch"]["cmd"][-1])
_LAUNCH_XML = _m_launch.group(0) if _m_launch else "\0"   # 절대 매치되지 않는 값
_LAUNCH_XML_OK = _m_launch is not None

# 탐지 대상은 launch·rviz 둘뿐이다. battery·free·home은 몇 초짜리 단발 스크립트라
# "실행 중(외부)" 깜빡임만 만들고, 이중 기동 방지 대상도 아니다.
# 표시(_SHOW)와 시작 게이트(_GATE)를 비대칭으로 둔다 — rviz 참고.
_SYS_EXT_SHOW = {
    "launch": (_LAUNCH_XML,),
    # 표시는 자식 바이너리만 본다. 래퍼(ros2 run)만 보고 "실행 중"이라고 하면
    # 렌더러가 죽어도 켜졌다고 말하게 된다 — 사용자가 보는 건 창이지 래퍼가 아니다.
    "rviz":   ("/opt/ros/humble/lib/rviz2/rviz2",),
}
_SYS_EXT_GATE = {
    "launch": (_LAUNCH_XML,),
    # 시작 거부는 래퍼든 바이너리든 하나라도 있으면 한다(fail-closed). 이 비대칭이
    # "렌더러만 죽어 꺼짐으로 보이는데 켜기를 눌러 래퍼 고아가 남는" 경로를 막는다.
    "rviz":   ("/opt/ros/humble/lib/rviz2/rviz2", "ros2 run rviz2", "rviz2 rviz2"),
}


def _scan_sys_ext():
    """/proc를 직접 읽어 외부 launch·rviz를 찾는다. (표시용, 게이트용) 둘 다 name→pid.

    pgrep을 쓰지 않는다: 이 저장소는 pgrep -f가 자기 명령줄을 매치해 오판한 사고를
    겪었다. /proc 순회는 os.getpid()만 건너뛰면 그 오판이 원천적으로 불가능하고
    (패턴을 담은 명령줄 자체가 존재하지 않는다), 2초 폴링마다 fork하지도 않으며,
    PID·cmdline·PGID를 한 번에 얻는다.

    이 대시보드가 띄운 것은 PGID로 걸러낸다 — Popen이 start_new_session=True라
    자식 세션의 PGID가 곧 그 Popen의 pid다. rviz처럼 프로세스가 둘인 경우도
    부모·자식이 같은 PGID라 한 번에 빠진다.

    순회 자체가 실패하면 (None, None)을 돌려준다 — 호출부가 '모름'을 알아야
    시작을 막을 수 있다. 빈 dict(=아무것도 없음)와 구분되어야 한다."""
    me = os.getpid()
    mine = set()
    for pr in list(_sys_procs.values()):
        try:
            if pr.poll() is None:
                mine.add(pr.pid)          # start_new_session=True → pgid == pid
        except Exception:
            pass
    try:
        entries = [d for d in os.listdir("/proc") if d.isdigit()]
    except Exception as e:
        _log("SYS", f"/proc 순회 실패 — 외부 프로세스 판정 불가: {e}")
        return None, None
    show, gate = {}, {}
    for d in entries:
        try:
            with open(f"/proc/{d}/cmdline", "rb") as f:
                argv = [a for a in f.read().decode("utf-8", "replace").split("\0") if a]
        except Exception:
            continue          # 순회 도중 죽은 프로세스 — 정상이다
        if not argv:
            continue          # 커널 스레드
        # 명령줄에 문자열이 '있는' 것과 그 프로세스'인' 것은 다르다. 실측에서
        # 패턴을 인자로 담고 있던 남의 셸이 그대로 잡혔다 — pgrep -f를 못 쓰게 만든
        # 그 함정이 /proc 순회에도 똑같이 있다(다른 세션이 이 문자열을 grep하기만
        # 해도 걸린다). 그래서 argv[0]/argv[1]로 정체를 먼저 가른다.
        # [전제] 규칙이 인자 '위치'에 묶여 있다 — python3 -u .../ros2 launch 나
        # stdbuf 래핑처럼 토큰이 하나만 밀리면 못 잡는다. 지금 성립하는 이유:
        # /opt/ros/humble/bin/ros2가 shebang #!/usr/bin/python3 스크립트라
        # exec ros2 launch ... 가 커널에서 python3 .../ros2 launch ... 로 펼쳐지고,
        # 그래서 대시보드가 띄우는 형태와 사람이 터미널에서 치는 형태가 같은 argv가
        # 된다. 이 전제가 깨지면 탐지가 무음으로 죽는다.
        # [예정] colcon 패키지로 전환하면 패키지 상대 형태
        # (ros2 launch blind_nav_system ...)도 같이 봐야 한다. 지금은 colcon이
        # 아니라 절대경로가 유일한 실행 형태다.
        is_rviz_bin = argv[0] == "/opt/ros/humble/lib/rviz2/rviz2"
        is_ros2 = any(len(argv) > i + 1 and os.path.basename(argv[i]) == "ros2"
                      and argv[i + 1] in ("launch", "run") for i in (0, 1))
        if not (is_rviz_bin or is_ros2):
            continue
        cl = " ".join(argv)
        hit_show = [n for n, pats in _SYS_EXT_SHOW.items() if any(x in cl for x in pats)]
        hit_gate = [n for n, pats in _SYS_EXT_GATE.items() if any(x in cl for x in pats)]
        if not hit_show and not hit_gate:
            continue          # 흔한 경우 — 여기서 끝내 open을 한 번만 한다
        pid = int(d)
        if pid == me or _proc_zombie(pid):
            continue
        try:
            if os.getpgid(pid) in mine:
                continue      # 이 대시보드가 띄운 것 — 외부가 아니다
        except Exception:
            pass
        for n in hit_show:
            show.setdefault(n, pid)
        for n in hit_gate:
            gate.setdefault(n, pid)
    return show, gate


def _sys_start_gate(name):
    """시스템 프로세스 시작 관문. 막을 이유가 있으면 (사유, HTTP코드), 없으면 None.
    _manual_arm_gate와 같은 형식이다 — 조용히 안 되는 조작기를 하나 더 만들지 않는다.

    이중 기동은 무해한 실수가 아니다: stretch_driver 2개(바디 락 충돌) +
    rplidar 2개(같은 시리얼) + amcl/map_server 2개(TF 파손)다."""
    global _sys_ext
    pr = _sys_procs.get(name)
    if pr and pr.poll() is None:
        return f"이미 실행 중입니다 (PID {pr.pid})", 409
    if name not in _SYS_EXT_GATE:
        return None            # 단발 스크립트는 이중 기동 대상이 아니다
    if name == "launch" and not _LAUNCH_XML_OK:
        return ("런치 경로를 확인하지 못해 시작하지 않습니다 — 탐지가 불가능한 상태라 "
                "이중 기동을 막을 수 없습니다"), 409
    show, gate = _scan_sys_ext()
    if gate is None:
        # 모르면 막는다. 비대칭이 근거다 — 거짓 "안 돌고 있음"의 대가는 이중 기동
        # (드라이버·라이다 중복, TF 파손)이고, 거짓 "돌고 있음"의 대가는 사용자가
        # 한 번 확인하는 것뿐이다.
        return "실행 여부를 확인하지 못해 시작하지 않습니다 — 잠시 후 다시 시도하세요", 409
    _sys_ext = show
    pid = gate.get(name)
    if pid:
        return (f"실행 중(외부) — PID {pid}, 이 대시보드가 띄운 게 아닙니다. "
                "끄려면 터미널에서."), 409
    return None


def _stop_lidar_motor():
    """rplidar_composition 종료 후 시리얼로 직접 모터 정지."""
    import time as _t
    try:
        import serial
        with serial.Serial('/dev/hello-lrf', 115200, timeout=1) as ser:
            ser.write(b'\xa5\x25')   # RPLIDAR_CMD_STOP (스캔 정지)
            _t.sleep(0.05)
            ser.rts = False          # RTS 내림 → RPLiDAR 모터 PWM 정지
        _log("SYS", "LiDAR 모터 정지 완료 (시리얼 RTS)")
    except ImportError:
        _log("SYS", "LiDAR 시리얼 정지 실패: pyserial 없음 (pip install pyserial)")
    except Exception as e:
        _log("SYS", f"LiDAR 시리얼 정지 실패: {e}")


def _pgid_members(pgid: int) -> list:
    """그 프로세스 그룹에 아직 살아 있는(좀비 아닌) PID 들. /proc 순회다.

    외부에서 인수한 프로세스는 우리 자식이 아니라 `Popen.wait()` 이 없다. 그래서
    "다 죽었나"를 이걸로 센다. pgrep 을 쓰지 않는 이유는 _scan_sys_ext 주석과 같다.
    """
    out = []
    try:
        for d in os.listdir("/proc"):
            if not d.isdigit():
                continue
            pid = int(d)
            try:
                if os.getpgid(pid) == pgid and not _proc_zombie(pid):
                    out.append(pid)
            except Exception:
                continue      # 그새 죽음 — 정상
    except Exception:
        return []
    return out


def _wait_pgid_gone(pgid: int, timeout: float):
    """그룹이 비워질 때까지 대기. 시간이 차면 `subprocess.TimeoutExpired` 를 던진다.

    예외 형태를 `Popen.wait` 과 **일부러 똑같이** 맞췄다 — 그래야 종료 순서를 한 번만
    적고 대기 방법만 바꿔 끼울 수 있다. 두 번 적으면 한쪽만 고치는 드리프트가 난다
    (이 파일의 `_LAUNCH_XML` 주석이 경계하는 그 실패 모양이다).
    """
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if not _pgid_members(pgid):
            return
        time.sleep(0.3)
    raise subprocess.TimeoutExpired(f"pgid {pgid}", timeout)


def _pgid_stop_seq(pid: int, label: str, kill_timeout: int, waiter, owned: str) -> bool:
    """**종료 순서의 단일 구현.** SIGINT → kill_timeout 대기 → SIGKILL. 정상 종료면 True.

    `waiter(timeout)` 가 종료를 기다리고 시간이 차면 TimeoutExpired 를 던진다
    (내 자식이면 `proc.wait`, 인수한 외부 프로세스면 `_wait_pgid_gone`).
    `owned` 는 로그 문구용 — "내가 띄운 것"과 "인수한 것"을 사람이 구분해야 한다.

    SIGINT 를 쓰는 이유(SIGTERM 금지)는 _kill_proc_group 독스트링에 있다.
    """
    pgid = os.getpgid(pid)
    # 자기 그룹엔 절대 보내지 않는다 — 대시보드가 자살한다.
    if pgid in (0, 1) or pgid == os.getpgid(0):
        _log("SYS", f"{label} 종료 거부 — PGID {pgid} 가 대시보드 자신의 그룹이거나 비정상")
        return False
    try:
        with open(f"/proc/{pid}/comm") as f:
            pname = f.read().strip()
    except Exception:
        pname = "?"
    _log("SYS", f"{label} SIGINT → PID={pid}({pname}) PGID={pgid} "
                f"[{owned}] (최대 {kill_timeout}s 대기)")
    os.killpg(pgid, signal.SIGINT)
    try:
        t0 = time.monotonic()
        waiter(kill_timeout)
        _log("SYS", f"{label} 정상 종료 ({time.monotonic() - t0:.1f}s) [{owned}]")
        return True
    except subprocess.TimeoutExpired:
        _log("SYS", f"{label} {kill_timeout}s 초과 → SIGKILL 강제 종료 [{owned}]")
        os.killpg(pgid, signal.SIGKILL)
        try:
            waiter(3)
        except Exception:
            pass
        return False


def _kill_ext_pgid(pid: int, label: str, kill_timeout: int = 6) -> bool:
    """**다른 대시보드가 띄워 고아가 된** 런치/RViz 를 인수해서 끈다.

    왜 필요한가 — 대시보드는 `Popen(start_new_session=True)` 로 런치를 띄우므로,
    대시보드 창을 X 로 닫으면 **런치는 모터·라이다·카메라를 돌린 채 살아남는다.**
    새로 띄운 대시보드는 `_sys_procs` 가 비어 있어 그것을 "내 것"으로 보지 못하고,
    그러면 **끌 수단이 사라진다.** 2026-09-10 에 사용자가 실제로 그 상태에 빠졌고
    (`로봇이 도는데 끌 방법이 없다`) 사람이 터미널에서 손으로 killpg 해야 했다.
    물리 안전 문제라서, 소유권이 없어도 끄는 것은 허용한다.

    🔴 **자동으로는 절대 죽이지 않는다.** 기동·폴링은 표시만 하고, 이 함수는 사람이
       버튼을 누른 경로에서만 불린다. 대시보드를 켜는 것만으로 로봇이 멈추면 그게 더
       위험하다.
    🔴 남의 프로세스는 안 건드린다 — 대상은 `_scan_sys_ext` 가 **우리 런치 파일 경로·
       우리 rviz 바이너리**를 argv 에서 확인한 것뿐이다(pgrep 금지, argv 판별).
    종료 순서는 내 자식과 **같은 구현**을 쓴다(`_pgid_stop_seq`).
    """
    if not _proc_alive(pid):
        _log("SYS", f"{label} 인수 종료 — 이미 사라졌다 (PID {pid})")
        return True
    try:
        pgid = os.getpgid(pid)
        return _pgid_stop_seq(pid, label, kill_timeout,
                              lambda t: _wait_pgid_gone(pgid, t), "인수(외부)")
    except (ProcessLookupError, OSError) as e:
        _log("SYS", f"{label} 인수 종료 실패 — {e!r}")
        return False


def _kill_proc_group(proc: subprocess.Popen, label: str, kill_timeout: int = 6) -> bool:
    """
    프로세스 그룹 전체 종료. 정상 종료 성공 여부 반환.
    exec ros2 launch 패턴에서 proc.pid = ros2 launch 자신이므로
    proc.wait()가 모든 자식 노드 종료 후까지 대기함.
    SIGINT를 쓰는 이유(SIGTERM 금지):
    - ros2 launch는 SIGTERM을 받으면 자식 노드를 정리하지 않고 즉시 종료 (고아 발생)
    - rplidar_composition은 SIGINT에만 모터 정지 경로가 연결됨 —
      SIGTERM이면 rclcpp 컨텍스트 shutdown 후 publish 예외로 SIGABRT 크래시,
      모터 정지 명령(setMotorSpeed(0))이 시리얼로 안 나가서 LiDAR가 계속 돎
    """
    if proc is None or proc.poll() is not None:
        return True
    try:
        # 순서는 _pgid_stop_seq 한 곳에만 있다. 여기서는 **대기 방법**만 준다 —
        # proc.wait 는 자식을 reap 까지 하므로 내 자식에는 그게 맞다.
        return _pgid_stop_seq(proc.pid, label, kill_timeout,
                              lambda t: proc.wait(timeout=t), "내가 띄움")
    except (ProcessLookupError, OSError):
        try:
            proc.kill()
        except Exception:
            pass
        return True


@app.route("/sys_proc/<name>", methods=["POST"])
def sys_proc_ctrl(name):
    if name not in _SYS_PROC_DEFS:
        return jsonify(ok=False, error="unknown"), 400
    defn    = _SYS_PROC_DEFS[name]
    action  = (request.json or {}).get("action", "toggle")
    p       = _sys_procs.get(name)
    running = bool(p and p.poll() is None)

    # 🔴 2026-10-14 — **외부 프로세스도 toggle 로 끌 수 있어야 한다.**
    #   running 은 _sys_procs(내가 띄운 Popen 핸들)로만 판정하므로 외부 것은 항상
    #   False 다. 그대로 두면 toggle 이 종료가 아니라 **시작** 분기로 가서
    #   '시작 거부 — 실행 중(외부)' 로 끝난다 — 버튼은 '외부 종료' 인데 아무 일도
    #   안 일어난다(17:22:33 실측). UI 쪽에서 'stop' 을 명시하게도 고쳤지만,
    #   **여기서도 막아야** 오래된 페이지·curl·UI 상태 지연에서 같은 일이 안 난다.
    ext_running = False
    if not running and name in _SYS_EXT_GATE:
        _sh, _gt = _scan_sys_ext()
        ext_running = bool((_gt or {}).get(name))
    if action == "stop" or (action == "toggle" and (running or ext_running)):
        # 내가 띄운 게 아니면 여기서 끝낸다. p가 None인 채로 내려가면
        # _kill_proc_group(None, ...)이 곧바로 True를 돌려주고, 그 뒤 pgrep으로
        # 잡힌 '외부 런치의' rplidar에 SIGKILL + 모터 정지까지 나간다 — 남의
        # 프로세스를 죽이지 않는다는 이 기능의 불변식이 정확히 여기서 깨진다.
        # UI는 external이면 버튼을 비활성으로 두지만 라우트는 열려 있다(오래된
        # 페이지·curl로 도달 가능). 진입만 막는 것이고 종료 로직은 손대지 않는다.
        _ext_pid = None
        if p is None and name in _SYS_EXT_GATE:
            show, gate = _scan_sys_ext()
            _ext_pid = (gate or {}).get(name)
            if gate is None:
                # 판정 불가는 여전히 거부다(fail-closed) — 무엇을 끄는지 모르는 채로
                # killpg 를 쏘지 않는다.
                _log("SYS", f"{defn['label']} 종료 거부 — 외부 여부 판정 불가")
                return jsonify(ok=False, error=(
                    "실행 여부를 확인하지 못해 종료하지 않습니다 — 터미널에서 확인하세요."
                )), 409
            if _ext_pid is None:
                _log("SYS", f"{defn['label']} 종료 요청 — 실행 중인 것이 없다")
                return jsonify(ok=True, running=False)
            # 🔴 여기서 **인수한다.** 예전에는 거부했는데("터미널에서 끄세요"),
            #    2026-09-10 에 사용자가 대시보드를 X 로 닫아 **로봇이 도는데 끌 수단이
            #    없는 상태**에 빠졌다. 모터·라이다가 도는 것을 끄는 수단이 화면에서
            #    사라지는 것이 물리 안전 문제라, 소유권이 없어도 끄게 한다.
            #    대상은 argv 로 우리 런치 파일·우리 rviz 바이너리를 확인한 것뿐이다.
            _log("SYS", f"{defn['label']} 인수 종료 시작 — PID {_ext_pid} "
                        "(이 대시보드가 띄운 것이 아니다. 다른 대시보드가 띄우고 "
                        "닫혀서 고아로 남은 것을 인수한다)")
        _sys_procs.pop(name, None)
        kill_timeout = defn.get("kill_timeout", 6)
        auto_free    = defn.get("auto_free_lock", False)

        def _do_kill():
            import time as _t
            # 내 자식이면 Popen 경로, 인수한 것이면 pgid 경로 — **순서는 같은 구현**이다.
            # 뒤의 rplidar 정리·모터 정지·filelock 해제는 양쪽에서 그대로 돈다(고아
            # 런치를 끈 뒤가 오히려 그 정리가 더 필요한 상황이다).
            graceful = (_kill_proc_group(p, defn["label"], kill_timeout=kill_timeout)
                        if p is not None else
                        _kill_ext_pgid(_ext_pid, defn["label"], kill_timeout=kill_timeout))
            _log("SYS", f"{defn['label']} 종료 완료 ({'graceful' if graceful else 'SIGKILL'})")

            # rplidar_composition 처리: ros2 launch가 0s 만에 종료해도 rplidar는 고아로 남을 수 있음
            # → 소멸자(destructor)가 모터를 멈출 시간을 주고, 안 되면 강제 종료 + 시리얼 정지
            # 🔴 2026-10-14 — **라이다 정리는 소유자(런치)를 끌 때만 한다.**
            #   종전에는 어느 항목을 끄든 이 블록이 돌았다. 그래서 RViz 를 껐을 뿐인데
            #   pgrep 이 **런치의** rplidar 를 잡아 SIGKILL + 모터 정지까지 나갔다:
            #       17:22:56 RViz2 종료 완료 → rplidar 고아 감지 [27525]
            #       17:23:01 rplidar 종료 안 됨 → SIGKILL → LiDAR 모터 정지
            #   27525 는 런치(27484)의 자식이었고, 런치는 살아 있는데 /scan 과
            #   /amcl_pose 만 끊겨 **주행 불가**가 됐다. 바로 위 5449 줄 주석이
            #   경고하던 '남의 프로세스를 죽이지 않는다'는 불변식이 깨진 자리다.
            _owns_lidar = bool(defn.get("owns_lidar"))
            r = (subprocess.run(["pgrep", "-a", "rplidar"], capture_output=True, text=True)
                 if _owns_lidar else subprocess.CompletedProcess([], 0, "", ""))
            rplidar_pids = []
            for line in r.stdout.strip().splitlines():
                try:
                    rplidar_pids.append(int(line.split()[0]))
                except (ValueError, IndexError):
                    pass

            if rplidar_pids:
                _log("SYS", f"rplidar 고아 프로세스 감지 {rplidar_pids} → 종료 대기 (최대 5s)")
                deadline = _t.monotonic() + 5.0
                while _t.monotonic() < deadline:
                    _t.sleep(0.3)
                    rplidar_pids = [pid for pid in rplidar_pids
                                    if _proc_alive(pid)]
                    if not rplidar_pids:
                        break

                if rplidar_pids:
                    _log("SYS", "rplidar 종료 안 됨 → SIGKILL")
                    for pid in rplidar_pids:
                        try:
                            os.kill(pid, signal.SIGKILL)
                        except Exception:
                            pass
                # 고아로 남았다는 것 자체가 비정상 경로 — 프로세스가 빨리 죽었어도
                # SIGABRT 크래시 등으로 모터 정지 명령이 안 나갔을 수 있음 (실측: Signal 6 crash 기록).
                # "빨리 죽음 = 소멸자 실행 = 모터 정지"로 추론하지 말고 무조건 시리얼 정지.
                _t.sleep(0.4)  # 포트 해제 대기
                _stop_lidar_motor()
            elif not _owns_lidar:
                pass            # 내 소유가 아니다 — 남의 라이다·모터를 건드리지 않는다
            elif graceful:
                _log("SYS", "rplidar 프로세스 없음 (launch가 정상 정리)")
            else:
                # 그룹째 SIGKILL된 경우 rplidar도 모터 정지 없이 죽었을 수 있음
                _t.sleep(0.4)
                _stop_lidar_motor()

            if auto_free:
                try:
                    subprocess.run(["stretch_free_robot_process.py"], timeout=5,
                                   capture_output=True)
                    _log("SYS", "Stretch filelock 해제 완료")
                except Exception:
                    pass

        threading.Thread(target=_do_kill, daemon=True).start()
        return jsonify(ok=True, running=False)

    # [FastDDS 찌꺼기 청소는 여기서 하면 안 됨 — 부팅 시(main, 노드 생성 전)로 이동]
    # 여기서 청소하면 이미 살아있는 대시보드/interface 자신의 노드 세그먼트를 지워
    # DDS 유령(발행·수신 전부 침묵)을 만든다. "대시보드 자신의 세마포어는 unlink돼도
    # 계속 유효"라는 기존 가정은 틀림 — unlink된 세그먼트 파일은 이후 시작한
    # 프로세스가 열 수 없어, 옛/새 프로세스가 서로 다른 섬으로 갈라진다
    # (2026-07-21 실측: 수동 전진 버튼 무반응 + 새 CLI에서 드라이버 노드 실종 사건)

    # 여정 중에는 **시작 계열만** 막는다(free·home·battery 스크립트, launch·rviz 기동).
    # 종료는 열어 둔다 — launch 종료는 화면에서 모터·라이다를 끌 마지막 수단이고
    # (2026-09-10 대시보드를 닫아 끌 수단이 사라진 사건), rviz 종료는 부하만 줄인다.
    _g = _journey_gate(f"{defn['label']} 시작")
    if _g:
        return _g
    blocked = _sys_start_gate(name)
    if blocked:
        _log("SYS", f"{defn['label']} 시작 거부 — {blocked[0]}")
        return jsonify(ok=False, error=blocked[0]), blocked[1]

    try:
        proc = subprocess.Popen(
            defn["cmd"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1,
            start_new_session=True,   # 자체 프로세스 그룹 → killpg로 자식까지 종료 가능
        )
        _sys_procs[name] = proc
        threading.Thread(target=_capture, args=(proc, defn["log_tag"]), daemon=True).start()
        _log("SYS", f"{defn['label']} 시작 PID={proc.pid}")
        return jsonify(ok=True, running=True)
    except Exception as e:
        _log("SYS", f"{defn['label']} 시작 실패: {e}")
        return jsonify(ok=False, error=str(e)), 500

@app.route("/sys_proc_status")
def sys_proc_status_route():
    """이름 → {state, running, pid}. state = mine(내가 띄움) / external(외부 실행 중)
    / unknown(판정 실패) / off. '외부 실행 중'은 오류가 아니라 소유권 정보다 —
    준비바에서 빨갛게 만들 것이 아니라 '내가 끌 수 없다'는 사실을 알리는 것이다."""
    global _sys_ext
    show, _gate = _scan_sys_ext()
    if show is not None:
        _sys_ext = show
    out = {}
    for name in _SYS_PROC_DEFS:
        pr = _sys_procs.get(name)
        if pr and pr.poll() is None:
            out[name] = {"state": "mine", "running": True, "pid": pr.pid}
        elif show is not None and show.get(name):
            out[name] = {"state": "external", "running": True, "pid": show[name]}
        elif show is None and name in _SYS_EXT_GATE:
            out[name] = {"state": "unknown", "running": False, "pid": None}
        else:
            out[name] = {"state": "off", "running": False, "pid": None}
    return jsonify(out)

# 시각장애인 안내 로봇 관련 알려진 프로세스 이름 (정확히 일치)
_ROBOT_PROC_NAMES = [
    "rplidar_composition",
    "realsense2_camera_node", "realsense2_camera",
    "robot_state_publisher",
    "amcl", "map_server",
    "lifecycle_manager", "nav2_lifecycle_manager",
    "controller_server", "planner_server",
    "behavior_server", "bt_navigator",
    "waypoint_follower", "velocity_smoother",
    "collision_monitor", "costmap_2d",
    "rviz2",
    "component_container",
    "static_transform_publisher",
]

_killall_running = False

@app.route("/killall_robot", methods=["POST"])
def killall_robot():
    global _killall_running
    if _killall_running:
        return jsonify(ok=False, error="이미 실행 중")
    _killall_running = True

    def _do():
        global _killall_running
        import time as _t
        try:
            _log("SYS", "=== 로봇 프로세스 전체 정리 시작 ===")

            # 1. 대시보드가 추적 중인 프로세스 먼저 종료
            for n, proc in list(_sys_procs.items()):
                if proc and proc.poll() is None:
                    defn = _SYS_PROC_DEFS.get(n, {})
                    _kill_proc_group(proc, defn.get("label", n))
            _sys_procs.clear()

            # 2. 이름으로 시스템 전체 검색 → SIGINT (Ctrl+C 동일 — ROS 노드 정상 종료 경로)
            # pkill -x는 comm(15자 잘림)과 비교하므로 이름을 15자로 잘라야 매치됨
            # (예: rplidar_composition의 comm은 "rplidar_composi")
            killed = []
            for pname in _ROBOT_PROC_NAMES:
                r = subprocess.run(["pkill", "-INT", "-x", pname[:15]], capture_output=True)
                if r.returncode == 0:
                    killed.append(pname)
            if killed:
                _log("SYS", f"SIGINT: {', '.join(killed)}")
            else:
                _log("SYS", "실행 중인 로봇 프로세스 없음")

            # 3. 3초 대기 (graceful shutdown)
            _t.sleep(3)

            # 4. 살아남은 것 SIGKILL (comm 15자 잘림 주의)
            force_killed = []
            for pname in _ROBOT_PROC_NAMES:
                r = subprocess.run(["pkill", "-KILL", "-x", pname[:15]], capture_output=True)
                if r.returncode == 0:
                    force_killed.append(pname)
            if force_killed:
                _log("SYS", f"SIGKILL: {', '.join(force_killed)}")

            # 5. rplidar 확인 후 시리얼 모터 정지
            _t.sleep(0.4)
            r = subprocess.run(["pgrep", "-x", "rplidar_composition"[:15]], capture_output=True)
            if r.returncode != 0:  # 종료됨 → 포트 사용 가능
                _stop_lidar_motor()

            # 6. Stretch filelock 해제
            try:
                subprocess.run(["stretch_free_robot_process.py"], timeout=5, capture_output=True)
                _log("SYS", "Stretch filelock 해제 완료")
            except Exception:
                pass

            _log("SYS", "=== 전체 정리 완료 ===")
        finally:
            _killall_running = False

    threading.Thread(target=_do, daemon=True).start()
    return jsonify(ok=True)

# ── 시리얼 루프 ───────────────────────────────────────────────────────────────
def serial_loop():
    if not _SERIAL_OK:
        _log("ARD", "시리얼 비활성화 (pyserial 없음)")
        return

    pull_detect = _make_pull_detector()
    last_pull_t = 0.0
    ser = None

    # 🔴 재시도 로그를 접는다. 2026-09-10 실측: 3초마다 같은 줄을 찍어 7일 누적
    #    10,307줄(세션 최대 2,474줄)이 됐는데 **아무 정보도 못 줬다** — 정보가 없어서가
    #    아니라 같은 정보가 너무 많아서다. 첫 실패 1줄 + 사유가 바뀔 때 + 주기 요약만.
    _wait, _n, _last_msg, _last_sum = 3.0, 0, None, time.monotonic()
    _t0 = time.monotonic()
    # 장치 경로가 **없다가 생기면** 백오프를 즉시 되감는다 — 사람이 손잡이를 꽂은
    # 순간이 그것이고, 그때 최대 60초를 기다리게 하면 "꽂았는데 안 되네"가 된다.
    _path_seen = os.path.exists(SERIAL_PORT)
    while ser is None:
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD, timeout=1)
            _log("ARD", f"시리얼 연결됨: {SERIAL_PORT}"
                        + (f" — 실패 {_n}회 / {(time.monotonic() - _t0) / 60:.0f}분 뒤 복구"
                           if _n else ""))
        except Exception as e:
            _n += 1
            _msg = str(e)
            if _n == 1:
                _log("ARD", f"🚨 손잡이 시리얼 연결 실패 — {SERIAL_PORT} ({_msg}). "
                            f"재시도는 계속하되 로그는 접는다 "
                            f"(3s→{_SERIAL_BACKOFF_MAX:.0f}s 백오프 · "
                            f"{_SERIAL_SUM_SEC / 60:.0f}분마다 1줄). "
                            "준비바의 '손잡이' 칸이 고장 여부를 말한다")
            elif _msg != _last_msg:
                _log("ARD", f"손잡이 시리얼 실패 사유 변경({_n}회째): {_msg}")
            elif time.monotonic() - _last_sum >= _SERIAL_SUM_SEC:
                _last_sum = time.monotonic()
                _log("ARD", f"손잡이 시리얼 여전히 안 붙는다 — {_n}회 누적, "
                            f"{(time.monotonic() - _t0) / 60:.0f}분째 (대기 {_wait:.0f}s)")
            _last_msg = _msg
            time.sleep(_wait)
            _now_seen = os.path.exists(SERIAL_PORT)
            if _now_seen and not _path_seen:
                _log("ARD", f"장치 경로가 나타났다({SERIAL_PORT}) — 백오프 되감고 즉시 재시도")
                _wait = 3.0
            else:
                _wait = min(_wait * 2.0, _SERIAL_BACKOFF_MAX)
            _path_seen = _now_seen

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            text = raw.decode("utf-8", errors="replace").strip()
            parts = text.split(",")
            if len(parts) < 3:
                continue

            tag = parts[0].strip()
            now = time.monotonic()
            _ready["handle"] = now

            if tag == "TRIG" and len(parts) >= 3:
                btn = parts[1].strip()
                if btn == "1":
                    _write("iface", "/button")
                    _log("HW", "버튼1")
                elif btn == "2":
                    _write("vision", "/vision")
                    _log("HW", "버튼2 → 시각 분석")
                # 버튼 누르는 순간 압력이 PULL_TRIG를 넘으므로 2초 잠금
                last_pull_t = now + 2.0

            elif tag == "DATA" and len(parts) >= 4:
                try:
                    pressure = int(parts[3].strip())
                except ValueError:
                    continue
                if pull_detect(pressure) and (now - last_pull_t) > _DEBOUNCE:
                    last_pull_t = now
                    _write("iface", "/pull")
                    _log("HW", "당김 감지")
    except Exception as e:
        _log("ARD", f"시리얼 오류: {e}")
    finally:
        if ser:
            ser.close()

# ── 진입점 ────────────────────────────────────────────────────────────────────
def _clean_stale_shm_at_boot():
    """FastDDS 잔재 청소 — 반드시 '자기 ROS 노드를 만들기 전'에만 호출할 것.
    ROS 프로세스가 하나도 없을 때만 안전 (잔재가 전부 주인 없는 상태).
    비정상 종료 후 잔재는 "기존 노드는 멀쩡한데 새 프로그램만 통신 실패"를 만들고
    (2026-07-15 실측), 노드 생성 후의 청소는 자기 자신을 유령으로 만든다
    (2026-07-21 실측) — 그래서 위치가 '부팅 직후, init_ros() 이전' 딱 한 곳이다."""
    try:
        # 주의: ROS 노드를 가진 "우리 앱들"도 반드시 포함 — 빠지면 그 앱이
        # 살아있는 채로 청소가 돌아 그 앱을 유령으로 만든다 (섬 분리 사고)
        r = subprocess.run(["pgrep", "-f",
                            "ros2 launch|stretch_driver|rplidar|realsense2|"
                            "component_container|nav2|amcl|map_server|"
                            "elevator_button_press|interface.py|vision_assistant.py|"
                            "rviz2|mouse_teleop|obstacle|people_tracker"],
                           capture_output=True, text=True)
        _alive = r.stdout.strip()
        if _diaglog:
            _n = len(_alive.splitlines()) if _alive else 0
            _diaglog.log("SHM", f"부팅 청소 판단: 살아있는 ROS 프로세스 {_n}개 → "
                                f"{'건너뜀(기존 프로세스 보호)' if _alive else '청소 진행'}")
        if not _alive:
            import glob as _glob
            stale = _glob.glob("/dev/shm/fastrtps_*") + \
                    _glob.glob("/dev/shm/fast_datasharing*") + \
                    _glob.glob("/dev/shm/sem.fastrtps*")
            for f in stale:
                try:
                    os.remove(f)
                except OSError:
                    pass
            if stale:
                _log("SYS", f"FastDDS 잔재 {len(stale)}개 청소 (부팅 시, 노드 생성 전)")
    except Exception:
        pass   # 청소 실패가 대시보드 시작을 막으면 안 됨


def main():
    global _diaglog
    if _diag is not None:
        try:
            _diaglog = _diag.DiagLogger("system")
            _diaglog.boot_snapshot()
        except Exception as _le:
            _diaglog = None
            _log("SYS", f"robot_diag 로거 생성 실패 — 파일 로그 비활성: {_le}")
        else:
            if not getattr(_diaglog, "ok", True):
                _log("SYS", "파일 로그 열기 실패 — 계측 비활성")
    else:
        _log("SYS", "robot_diag 임포트 실패 — 파일 로그 비활성")   # 계측이 조용히 죽는 것 방지(#15)
    _jr("boot")   # 코드 정체 한 줄([CODE]) — git 은 백그라운드, run_start 가 그 캐시를 싣는다
    if not (WEB_DIR / "index.html").is_file():
        # 없으면 '/'가 404로 조용히 죽는다 — 로그로 드러내야 원인을 안다.
        _log("SYS", f"index.html 없음 — 대시보드 UI 비활성: {WEB_DIR / 'index.html'}")
    Path("/tmp/social_nav_enabled").write_text("1" if _social_nav_enabled else "0")
    Path("/tmp/obstacle_push_enabled").write_text("1" if _obstacle_push_enabled else "0")
    _clean_stale_shm_at_boot()   # ← init_ros()보다 반드시 먼저
    init_ros()
    start_subprocesses()

    threading.Thread(target=serial_loop, daemon=True).start()
    threading.Thread(target=_manual_loop, daemon=True).start()

    threading.Timer(1.5, lambda: webbrowser.open("http://localhost:8080")).start()
    _log("MAIN", "대시보드: http://localhost:8080")

    # 종료 신호 로깅 (원래 동작은 그대로, 로그만 추가) — app.run 직전에 설치
    if _diag is not None and _diaglog is not None:
        _diag.install_signal_logging(_diaglog, reraise=False)

    # 🔴 자식 정리는 **시그널 로깅 설치 뒤**에 건다 — 우리 핸들러가 이전 것을
    #    보관했다가 같이 부르므로 로깅도 그대로 남는다.
    _install_shutdown()

    app.run(host="0.0.0.0", port=8080, threaded=True)


if __name__ == "__main__":
    main()
