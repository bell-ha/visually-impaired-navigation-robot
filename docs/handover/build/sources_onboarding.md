<!-- 근거:
[공식 문서, 2026-12-22 WebFetch]
- docs.hello-robot.com/0.3/getting_started/safety_guide/, /0.3/ros2/getting_started/, /0.3/getting_started/command_line_tools/ → 모두 "Page Not Found". docs.hello-robot.com/sitemap.md 는 Stretch 4 문서만 나열. Stretch 3 문서는 docs-arch.hello-robot.com/0.3/ (WebSearch 결과로 확인).
- docs-arch.../0.3/getting_started/hello_robot/: 런스톱 탭 → 삑·깜박·주요 관절 backdrivable, 해제 "hold the button down for two to three seconds"; 홈 약 30초 끝나면 삑 1회; stow(Y 2초); stretch_gamepad_teleop.py.
- docs-arch.../0.3/getting_started/stretch_hardware_overview/: `stretch_system_check.py`("If all checks pass..."; 홈 필요 여부 알려 줌), 홈 전원마다 1회·약 30초·충돌 없게, `stretch_robot_home.py`, 런스톱·backdrive·PC 재시작은 재홈 불필요, 충전기 "Supply" 모드.
- docs-arch.../0.3/hardware/hardware_guide_stretch_3/: 런스톱 = base·lift·arm 펌웨어 수준 Safety Mode; 전원 스위치; USB 허브.
- docs-arch.../0.3/developing/cli/: stretch_robot_system_check.py, stretch_robot_home.py, stretch_robot_stow.py, stretch_robot_battery_check.py, stretch_robot_keyboard_teleop.py, stretch_gamepad_teleop.py, stretch_free_robot_process.py(설명 없음), REx_* 공장 도구 경고(부상·파손·보정값 덮어쓰기).
- docs-arch.../0.3/developing/basics/: ~/stretch_user 구성(stretch-yyy-xxxx 보정, maps, log 등).
- docs-arch.../0.3/software/updating_software/: `pip3 install -U hello-robot-stretch-<pkg_name>`, `REx_firmware_updater.py --recommended/--install`.
- docs-arch.../0.3/installation/ros_workspace/: `./stretch_update_ros_workspace.sh` (replace existing or create new workspaces).
- docs-arch.../0.3/ros2/robot_drivers/: 모드 정의(position 기본, navigation 0.5 s 정지, trajectory, homing/stowing/runstopped), 모드 토픽 `/stretch/mode`(문서 표기).
- docs-arch.../0.3/ros2/teleoperating_stretch/: `ros2 launch stretch_core stretch_driver.launch.py mode:=navigation`, `ros2 run teleop_twist_keyboard teleop_twist_keyboard cmd_vel:=stretch/cmd_vel`, `mode:=gamepad`.
- docs-arch.../0.3/ros2/follow_joint_trajectory/: position 모드 예제, 조인트 이름.
- docs-arch.../0.3/ros2/getting_started/: 튜토리얼 목차(10.8절 제목들).

[포크 bell-ha/stretch_ros2, gh api 읽기]
- repos/bell-ha/stretch_ros2: fork=false, parent=null, 브랜치 bell-ha/human-nav 하나.
- 커밋 목록: 업스트림 24d0323(2025-06-24) 위에 Jongha Lee 커밋 8개(4d6ea36 2026-08-04 ~ b6afa56 2026-12-16).
- compare 24d0323...bell-ha/human-nav: nav2_params_human.yaml 추가, BT 3개 추가, navigation_launch.py(bond_timeout 30.0), nav2_params.yaml 수정, mapper/voxel 머리 주석만, stretch_description/batch/prince/urdf/stretch_main.xacro 가 /home/hello-robot/GitHub/visually-impaired-navigation-robot/src/urdf/human_safety_zone.xacro include.
- hello-robot/stretch_ros2 humble 최신: 73decc6, 6f03611(2026-05-26, cmd_vel 리맵), 751e701(2026-10-06) — 포크에 없음.
- stretch_core/stretch_core/stretch_driver.py: 106-113 cmd_vel 은 navigation 모드에서만(오류 문구), 612-656 모드 정의, 893 mode 기본 "position", 964-978 퍼블리셔(odom, battery, is_homed, mode, is_runstopped), 982 cmd_vel 구독, 1010 joint_states, 1021-1079 서비스(/switch_to_*_mode, /stop_the_robot, /home_the_robot, /stow_the_robot, /runstop SetBool).
- stretch_core/launch/stretch_driver.launch.py: 43 mode 기본 position, 74-79 joint_state_publisher source_list /stretch/joint_states, 103-104 리맵 cmd_vel→/stretch/cmd_vel, joint_states→/stretch/joint_states.
- stretch_core/stretch_core/joint_trajectory_server.py: 44 액션 /stretch_controller/follow_joint_trajectory, 132 position·trajectory·navigation 모드 수락.
- stretch_nav2/config/nav2_params_human.yaml: 217-233 local costmap observation_sources scan depth_camera, 232 /camera/camera/depth/color/points; 267 global 은 scan 만.
- README 머리(b6afa56): 바꾼 파일 4개, 경로 고정.

[이 저장소]
- src/blind_nav_system/launch/stretch_robot_process.launch.xml: 14 params_file 절대경로, 23-26 driver mode navigation·broadcast_odom_tf, 29-33 rplidar /dev/hello-lrf, 42-64 D435if serial 250222073610·424x240x6 근거 주석(49-54), 66-89 D405 serial 130322271074·include 사고(67-73)·프로파일 미지정, 96-97 cmd_vel 리맵, 135-138 global_costmap_cleaner.
- main.py: 546-567 _battery_callback(NaN), 869-911 init_ros(구독·클라이언트 목록, 903-908 F-D 주석), 1301·6050 _ensure_navigation_mode 호출, 3172-3204 _ensure_navigation_mode, 6107-6117 stretch_*.py 버튼, 6538·6673 stretch_free_robot_process.py("Stretch filelock 해제").
- navigation_client.py: 63-69 액션·퍼블리셔, 108 /obstacle_pusher/decision, 130-133 costmap clear.
- elevator_button_press/main.py: 144-160 토픽 후보, 3970-4049 구독·액션, 3971 주석 wrist_extension 은 /stretch/joint_states 에만, 3992 /is_runstopped.
- people_tracker/ros_publisher.py 19-22, people_tracker/main.py 39, navigation_modifier.py 8·23, vision_assistant.py 84-86, robot_diag_nav.py 60·77-78.
- grep: 이 저장소 *.py 에 stretch_body import 0건, switch_to_position_mode 호출 0건.
- setup/bashrc.snippet(ROS_DOMAIN_ID, RMW, FASTRTPS_DEFAULT_PROFILES_FILE), setup/fastdds_no_shm.xml(SHM off, interfaceWhiteList 127.0.0.1), setup/README.md.
- docs/HARDWARE.md:107 전원 30초, docs/NAVIGATION.md:113-116 stretch_gamepad_teleop.py 금지.
- .claude/FINDINGS.md: F-D(726-732), #35(85-91), #62(175), #198(405, 당시 0건 — 지금은 엘베앱만 구독), #20/#76(D405).
- .claude/DECISIONS.md: #9(162-), #15(296-305: node list 데몬 캐시, --no-daemon, daemon stop 무효).
- docs/handover/SoNA_인수인계서.md: 중복 피하려 참조만 — 4.4, 5.1, 10장(처음 설치), 11장(실행과 종료), 12장(관제 대시보드, NOCO 충전기), 13장, 14.1, 15장.
-->
