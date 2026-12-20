"""터미널 한 줄 사건: 거르기·사건 문장."""
import json
import sys
import types

from mobile_robot_tools import robot_cli as rc


def test_robot_cli_drops_launch_noise_and_prefix():
    assert rc.filter_line('[INFO] [launch]: All log files can be found below /x\n') is None
    assert rc.filter_line('[INFO] [mission_node-6]: process started with pid [1]\n') is None
    assert rc.filter_line('[INFO] [tts_node-4]: process has finished cleanly [pid 2]\n') is None
    assert rc.filter_line('[event_console-1] 17:55:40  🎤 "이리 와" → 손 든 분께 가기\n') == '17:55:40  🎤 "이리 와" → 손 든 분께 가기'
    died = "[ERROR] [mission_node-6]: process has died [pid 3, exit code 1, cmd 'x']"
    assert rc.filter_line(died).startswith('❌ mission_node')
    assert rc.filter_line(died, stopping=True) is None              # 끄는 중엔 숨김
    assert rc.filter_line('[approach_node-10] Traceback (most recent call last):', stopping=True) is None
    assert rc.keep_when_stopping('[arm_server-1] 팔이 home 이 아니라서 힘을 유지합니다')


def test_event_console_helpers():
    sys.modules.setdefault('rcl_interfaces', types.ModuleType('rcl_interfaces'))
    msg = types.ModuleType('rcl_interfaces.msg')
    msg.Log = type('Log', (), {'DEBUG': 10, 'INFO': 20, 'WARN': 30, 'ERROR': 40, 'FATAL': 50})
    sys.modules['rcl_interfaces.msg'] = msg
    from mobile_robot_tools import event_console as ec
    assert ec.parse_event(json.dumps({'icon': '🦾', 'text': '팔 연결됨'})) == ('🦾', '팔 연결됨')
    assert ec.parse_event('그냥 글자') == ('•', '그냥 글자')
    assert ec.rosout_line(20, 'x', 'info') is None
    assert ec.rosout_line(30, 'stt_node', '마이크') == ('⚠️', '[stt_node] 마이크')
    assert ec.rosout_line(40, 'arm', '에러')[0] == '❌'
    d = ec.Dedup(5.0)
    assert d.ok('a', 0.0) and not d.ok('a', 3.0) and d.ok('a', 9.0)


# ---------- 켤 때 준비 점검 (2026-12-02) ----------
def _ec():
    sys.modules.setdefault('rcl_interfaces', types.ModuleType('rcl_interfaces'))
    msg = types.ModuleType('rcl_interfaces.msg')
    msg.Log = type('Log', (), {'DEBUG': 10, 'INFO': 20, 'WARN': 30, 'ERROR': 40, 'FATAL': 50})
    sys.modules.setdefault('rcl_interfaces.msg', msg)
    from mobile_robot_tools import event_console as ec
    return ec


def Readiness(*a):
    return _ec().Readiness(*a)


def test_ready_checklist_then_done():
    r = Readiness(['arm', 'camera', 'odom'], 0.0)
    assert r.seen('arm', 1.0, 'idle') == []                   # 켜는 동안은 조용히 (12-20)
    assert r.tick(2.0) == []
    r.seen('camera', 2.0)
    r.seen('odom', 2.5)
    out = r.tick(2.6)
    assert len(out) == 1 and out[0][1].startswith('준비 완료 (팔 연결') and '빅핑키 바퀴' in out[0][1]
    assert r.tick(2.7) == []


def test_missing_after_wait_says_what_to_check():
    r = Readiness(['arm', 'odom', 'scan'], 0.0)
    r.seen('arm', 1.0)
    assert r.tick(31.0) == []                                 # 60초까지는 기다림 (늦게 켜지는 노드)
    out = r.tick(61.0)
    assert len(out) == 1 and '안 켜짐' in out[0][1] and '빅핑키 바퀴' in out[0][1] and '라이다' in out[0][1] and 'bringup' in out[0][1]
    assert r.tick(62.0) == []                                 # 한 번만


def test_no_lost_warning_before_ready():
    r = Readiness(['odom', 'scan'], 0.0)
    r.seen('odom', 1.0)
    assert r.tick(10.0) == []                                 # 라이다가 아직 → 바퀴 끊김도 안 알림


def test_benign_startup_warnings_hidden():
    ec = _ec()
    assert ec.rosout_line(30, 'amcl', 'Failed to transform initial pose in time (...)') is None
    assert ec.rosout_line(30, 'camera.usb_cam', 'framerate: 15.000000') is None
    assert ec.rosout_line(40, 'amcl', 'Failed to transform initial pose') is not None   # 오류는 그대로


def test_signal_lost_and_back():
    r = Readiness(['odom', 'arm'], 0.0)
    r.seen('odom', 1.0)
    r.seen('arm', 1.0)
    r.tick(1.1)
    lost = r.tick(5.0)
    assert lost and '빅핑키 바퀴 신호 끊김' in lost[0][1]     # 바퀴는 끊김을 봄
    assert r.tick(6.0) == []
    assert r.seen('odom', 7.0) == [('✅', '빅핑키 바퀴 신호 돌아옴')]
    assert all('팔' not in t for _, t in r.tick(60.0))        # 팔은 상태 토픽이 계속 오므로 끊김 대상 아님(arm_bridge 가 알림)


def test_diag_logger_writes_file_not_terminal(tmp_path, capsys):
    from mobile_robot_common.diag import diag_logger
    log = diag_logger('t_unit', root=str(tmp_path))
    log.info('당김 대기: 팔 움직임 0.05/0.6')
    for h in log.handlers:
        h.flush()
    files = list(tmp_path.rglob('t_unit.log'))
    assert files and '당김 대기' in files[0].read_text()
    assert '당김 대기' not in capsys.readouterr().err


def test_mission_and_mux_agree_on_arm_moving():
    import mobile_robot_mission.mission_node as mn
    import mobile_robot_safety.mux_core as mux
    assert mn.ARM_MOVING == mux.ARM_MOVING


def test_robot_cli_arm_server_only_safety_lines():
    assert rc.filter_line('[arm_server-2] [arm] moving_run ') is None
    assert rc.filter_line("[arm_server-2] [arm] 요청 'run' → OK 시작") is None
    assert rc.filter_line('[arm_server-2]   모터 속도 상한: 30 rpm (팔 관절)') is None
    assert rc.filter_line('[arm_server-2] [arm] 이동 중 멈춤: 보낸 자세와 실제 차이 9.1 (부딪힘?)').startswith('🦾 이동 중 멈춤')
    assert rc.filter_line("[arm_server-2] [arm] 요청 'run' → 거절 범위 밖") is not None
    assert rc.filter_line('[arm_server-2] [arm] 켤 때 home 이 아님 → 힘 유지 (공구 쥠)') is not None


def test_single_async_trigger_warning_is_shown_calmly():
    import mobile_robot_tools.event_console as ec
    icon, text = ec.rosout_line(30, 'omx.controller_manager.hardware_component.system.mobile_robot_arm',
                                "Trigger read/write called while the previous async trigger is still in progress for hardware interface")
    assert icon == 'ℹ️' and '정상' in text
