"""가져와줘 임무 상태 머신. ROS 없음: 실제 동작은 io 객체가 한다 (노드에서는 ROS·팔 서버, 테스트에서는 가짜).

상태 흐름 (상태도: mobile_robot_mission/README.md, 결정: docs/ENGINEERING_LOG.md D22)

  IDLE ─fetch─▶ CHECK ─▶ PICK ─▶ FIND_HAND ─▶ [FIT_DIST] ─▶ GIVE ─▶ WAIT_TAKE ─당김/"됐어"─▶ RELEASE ─▶ [TURN_BACK] ─▶ DONE
                  │        │         │                                   │
                FAILED   FAILED      └─앞에 사람이 없음─▶ PUT_BACK        └─30초─▶ PUT_BACK ─▶ DONE
  어느 단계든 "멈춰" ─▶ STOPPED ─"됐어"─▶ PUT_BACK ─▶ DONE

건네기 원칙 (2026-12-07 단순화, 업계 방식: 건넬 자리는 한 번 정하고, 마지막 10~20 cm 는 사람이 맞춘다)
  - 손을 한 번만 본다. 내민 손이 보이면 그 높이, 안 보이면 기본 높이(보정 가운데)로 내민다.
  - 몸 돌리기·거리 맞추기도 한 번씩. "뒤로/가까이" 안내는 하지 않는다 (너무 가까울 때만 빼고: 안전).
  - 내민 뒤에는 팔을 절대 움직이지 않는다 (사람이 잡으려고 손을 뻗는 걸 '손이 옮겨 감'으로 보고 팔을 다시 움직이면
    느리고, 손이 공구에 닿은 채 팔이 움직여 위험. 12-07 실기 6번 중 5번이 그랬음).
  - 앞에 사람이 아예 없으면(좌우 한 번 둘러봐도) 팔을 뻗지 않고 제자리에 넣는다.

팔 경로 (tray_teach.py 로 저장, 이름 고정)
  pick_slot<N> home → 칸 위 → 잡기(그리퍼 닫힘) → 들어올림 → 들고 있는 자세      필수
  give         들고 있는 자세 → 작업자 쪽으로 내밂                              선택 (손 건네기를 안 쓸 때)
  release      내민 자세 → 그리퍼 열기 → 물러남 → home                          필수
  되돌려 넣기는 저장하지 않는다: give 를 거꾸로 → pick_<tool> 을 거꾸로 (잡은 자리에서 그리퍼가 열려 공구가 칸에 들어감)

모방학습으로 잡기 (D40, 칸에 정책이 있을 때 = policy=True)
  pick_slot<N> 을 칸 위(3번)까지 → 정책 노드 RunPolicy('grasp') → 쥔 채 위로 빼고 끝남 → pick_slot<N> 6번(들어 올린 점)부터
  실패: 빈손·시간 초과 → 칸 위에서 한 번 더 → 좌표(pick_slot<N> 3번부터) / 정책 없음 → 좌표
        너무 깊음·너무 멂(공구가 밀렸을 수 있음) → 다시 안 함, 칸 위에서 home / 그 밖(오류) → 움직이지 않음
  되돌려 넣기: 들고 있는 자세 → 6번 → RunPolicy('place', 쥐었던 자리에 손목만 똑바로, D51) → 칸 위에서 home
  잡는 중 "멈춰" → 그 자리 유지. "됐어" → 쥐고 있으면 place, 빈손이면 RunPolicy('retreat', 열고 칸 위) → home
"""

import time

from mobile_robot_common import handover as ho

TOOL_NAMES = {'driver': '드라이버', 'wrench': '스패너', 'hammer': '망치', 'axe': '도끼'}
DEFAULT_SLOTS = ['driver', 'wrench']          # 칸 번호 = 순서+1 (1번 드라이버, 2번 스패너). 나중엔 팀 시스템의 적재 정보


def pick_path(tool, slots, has_path):
    """공구 → 집기 경로 이름 (D28). 적재표에서 칸을 찾아 pick_slot<N>, 없으면 예전 이름 pick_<공구>.
    (칸, 경로) 튜플. 칸을 모르면 칸 None."""
    slot = slots.index(tool) + 1 if tool in (slots or []) else None
    if slot and has_path(f'pick_slot{slot}'):
        return slot, f'pick_slot{slot}'
    return slot, f'pick_{tool}'

# 센서 판단 기준 (2026-11-27 측정: 빈손 닫힘 47.5, 드라이버 쥠 50.5, 흔들림 ±0.01)
GRASP_MIN = 48.2        # 꽉 쥐기 실측: 빈손 47.5, 드라이버 48.8~50.5. 집은 뒤 그리퍼 위치가 이보다 작으면 빈손
P3 = 3                  # pick_slot<N> 의 칸 위 점 (모방학습 시작, D29)
RESUME = 6              # 정책이 쥐고 위로 뺀 뒤 이어 갈 점: 6번(찍어 둔 들어 올린 점) → 7번(들고 있는 자세). 검토 12-09: 7번으로 바로 가면
                        # 찍어 둔 들어 올리기를 건너뜀 (공구가 길면 칸 벽에 걸릴 수 있음)


class Cancelled(Exception):
    pass


class FetchMission:
    def __init__(self, io, tool, take_timeout=30.0, grasp_min=GRASP_MIN, pick_retry=1, hand=None, pick=None, slot=None,
                 policy=False, policy_retry=1, approach_up=0.3, start_up=0.1):
        self.io = io
        self.tool = tool
        self.pick = pick or f'pick_{tool}'      # 집기 경로 (칸 기준 pick_slot<N>, pick_path)
        self.slot = slot
        self.name = TOOL_NAMES.get(tool, tool)
        self.take_timeout = take_timeout
        self.grasp_min = grasp_min
        self.pick_retry = pick_retry
        self.gave = False            # 팔을 내밀었나: False / 'give'(고정 경로) / 'pose'(계산한 자세, 시작하는 순간부터)
        # 손 건네기 설정 (None 이면 안 씀 → 고정 give). 키: hfov, deadband, max_turn, turn_sign, look_sec, react_sec,
        #   dir_tol, search_offsets, settle_sec, peek_sec, min_give_dist
        self.hand = hand
        self.hand_yaw = 0.0          # 임무가 몸을 돌린 각도 (끝나면 되돌림)
        self.target_off = 0.0        # 그 사람 방향 (시작 때 정면 = 0, 둘러보다 찾으면 갱신)
        self.hand_target = None      # 내민 자세 (손 높이 또는 기본 높이). None 이면 고정 give 경로
        self.hand_side = None        # 고른 손 ('l'/'r')
        self.policy = policy         # 이 칸은 모방학습 정책으로 잡나 (D40)
        self.policy_retry = policy_retry
        self.approach_up = approach_up   # 칸 위(3번)에 들어갈 땐 이만큼(3→4 거리 대비) 위에서 수직으로 내려옴 (D54, 0 = 예전처럼 경로 그대로)
        self.start_up = start_up         # 정책 시작 자세 = 3번보다 이만큼 위 (3번에 서 있기만 해도 공구에 닿음, D55). 3번 좌표는 그대로
        self.ask_hand = None             # 사람에게 손 내밀어 달라는 말 (넣어줘는 다르게)
        self.by_policy = False       # 정책으로 쥐었나 → 되돌려 넣기도 정책(쥐었던 자세)으로
        self.policy_mid = False      # 정책이 잡는 중에 빈손으로 멈췄나 → "됐어" 때 열고 칸 위로
        self.near_slot = False       # 쥔 채 칸 근처에서 멈췄나 → 되돌려 넣을 때 들고 있는 자세로 가지 않고 바로 place
        # 임무 기록 (12-10): ACT 로 잡았나·좌표로 잡았나, 어떻게 넣었나, 그 칸에 공구가 어떻게 놓여 있었나 → mission.jsonl
        self.log_rec = {'kind': 'fetch', 'tool': tool, 'slot': slot, 'pick': None, 'policy': [], 'put': None, 'events': []}

    # ---------- 공통 ----------
    def ev(self, icon, text):
        """터미널 한 줄 사건 (io 에 event 가 없으면 조용히 넘어감: 테스트용 가짜 io)."""
        self.log_rec['events'].append([time.strftime('%H:%M:%S'), icon, text])
        f = getattr(self.io, 'event', None)
        if f:
            f(icon, text)

    def slot_put(self, how):
        """이 칸에 공구가 어떻게 놓였나 기록 (mission_record.slot_put 의 how). io 에 없으면 넘어감 (테스트용 가짜 io)."""
        self.log_rec['put'] = self.log_rec['put'] or how
        f = getattr(self.io, 'set_slot_put', None)
        if f and self.slot:
            try:
                f(self.slot, how)
            except Exception:
                pass                                 # 기록 실패는 임무에 영향 없음

    def begin_rec(self, kind):
        self.log_rec.update(kind=kind, t0=time.strftime('%Y-%m-%d %H:%M:%S'))
        f = getattr(self.io, 'slot_put', None)
        try:
            self.log_rec['slot_before'] = f(self.slot) if f and self.slot else None
        except Exception:
            self.log_rec['slot_before'] = None

    def end_rec(self, result):
        self.log_rec['result'] = result
        f = getattr(self.io, 'mission_record', None)
        if f:
            try:
                f(self.log_rec)
            except Exception:
                pass

    def state(self, s):
        self.io.set_state(s)

    def arm(self, seq, after, reverse=False, **extra):
        """팔 경로 실행 후 끝날 때까지 기다림. 성공 True. 멈춤이면 Cancelled.
        extra: start(경로 몇 번부터) / qs·grip(계산한 자세 직접) / open_here"""
        self.check_cancel()                          # "멈춰" 뒤엔 새 동작을 보내지 않음 (팔 서버는 서 있을 때 stop 을 무시)
        ok, msg = self.io.arm_run(seq, after=after, reverse=reverse, **extra)
        if not ok:
            self.io.log(f'팔 거절: {seq} {msg}')
            return False
        final = self.io.arm_wait()                  # 'holding' / 'idle' / 'stopped' / 'error' / 'offline'
        if final == 'stopped' or self.io.cancelled():
            raise Cancelled()
        return final == after

    def check_cancel(self):
        if self.io.cancelled():
            raise Cancelled()

    # ---------- 실행 ----------
    def run(self):
        """끝나면 'DONE' / 'FAILED' / 'STOPPED' 를 돌려준다. 하는 동안 녹화 (녹화 노드가 켜져 있으면)."""
        self.rec(f'start fetch-{self.tool}')
        self.begin_rec('fetch')
        result = 'ERROR'
        try:
            result = self._run()
            return result
        except Cancelled:
            self.state('STOPPED')
            self.io.say('멈췄어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
            result = 'STOPPED'
            return result
        finally:
            self.rec('stop')
            self.end_rec(result)

    def rec(self, cmd):
        f = getattr(self.io, 'record', None)
        if f:
            f(cmd)

    def _run(self):
        io = self.io
        self.state('CHECK')
        arm = io.arm_state()
        if arm == 'offline':
            io.say('팔이 준비되지 않았어요.')
            return self.fail()
        if arm != 'idle':
            io.say('지금 다른 작업 중이에요. 하던 걸 먼저 끝내 주세요.')
            return self.fail()
        cam_ok = getattr(io, 'hand_camera_ok', None)
        if self.hand and cam_ok and not cam_ok():      # 손 카메라가 안 켜졌으면 집기 전에 멈춤 (12-02 실기)
            paused = getattr(io, 'hand_camera_paused', None)
            if paused and paused():                    # 고장이 아니라 일부러 놓음 (D41): 원인을 바로 알게
                self.ev('⚠️', '손 카메라(아래)를 놓은 상태 (/policy/camera_on=true 를 보내는 프로그램이 켜져 있음) → 시작 안 함')
                io.say('아래 카메라를 다른 카메라에 넘겨 둔 상태라 시작하지 않을게요.')
                return self.fail()
            self.ev('⚠️', '손 카메라(아래)가 안 켜져 가져와줘를 시작하지 않음')
            io.say('아래 카메라가 안 켜져서 손을 볼 수 없어요. 카메라 연결을 확인해 주세요.')
            return self.fail()
        if not io.has_path(self.pick) or not io.has_path('release'):
            io.say(f'아직 {self.name} 가져오는 동작을 배우지 않았어요.')
            return self.fail()

        # 바퀴 주인은 한 명: 가져와줘 동안은 임무만 바퀴를 움직인다 → 다가가기를 끄고 응답 확인
        off = getattr(io, 'follow_off', None)
        if off and not off():
            io.say('다가가기를 멈추지 못해서 시작하지 않을게요.')
            return self.fail()

        # 1. 집기
        self.state('PICK')
        self.ev('🦾', f'{self.name} 집으러 감' + (f' ({self.slot}번 칸)' if self.slot else ''))
        io.say(f'네, {self.name} 가져다 드릴게요.')
        how = self.pick_by_policy() if self.policy else 'coord1'
        self.log_rec['pick'] = {'ok': 'policy', 'coord': 'coord_after_policy', 'coord1': 'coord'}.get(how, 'failed')
        if how == 'FAILED':
            return self.fail()
        if how != 'ok' and not self.pick_by_path(start=P3 if how == 'coord' else 1):
            return self.fail()

        # 2. 내밀기 (손 건네기: 사람 확인 → 손 한 번 보기 → 몸·거리 한 번 → 한 번에 내밂)
        given = self.present() if self.hand else False
        if given is None:                             # 사람이 없음 / 너무 가까움 / 거리를 못 잼 → 팔을 뻗지 않고 제자리에 넣기
            io.say(f'{self.name}는 제자리에 넣을게요. 필요하면 다시 불러 주세요.')
            return self.put_back()
        if not given:                                 # 손 건네기를 안 씀 / 보정이 없음 / 팔이 거절 → 고정 give
            if not io.has_path('give'):               # 고정 자세도 없으면 들고 있는 자세로 기다리지 않음 (놓을 때 팔이 튀어나감)
                io.say(f'건넬 자세가 없어서 {self.name}를 제자리에 넣을게요.')
                return self.put_back()
            self.state('GIVE')
            if not self.arm('give', after='holding'):
                io.say('건네다가 문제가 생겼어요.')
                return self.fail()
            self.gave = 'give'

        # 3. 기다리기: 팔은 움직이지 않는다. 반쯤 지나면 한 번만 다시 안내
        self.state('WAIT_TAKE')
        how = '잡아서 가져가세요.' if getattr(io, 'use_pull', False) else '잡으시고 "됐어"라고 말해 주세요.'
        io.say(f'{self.name} 여기 있어요. {how}')
        # 한 번만 기다림 (두 번으로 나누면 당김 기준이 다시 잡혀 잡고 있던 손을 놓을 때 잘못 놓을 수 있음)
        got = io.wait_take(self.take_timeout, remind=(self.take_timeout / 2, lambda: io.say(f'{self.name} 받으세요.')))
        if got == 'cancel':
            raise Cancelled()
        self.ev(*{'pull': ('✅', '당김 감지 → 놓음'), 'confirm': ('✅', '"됐어" → 놓음'),
                  'timeout': ('↩️', '안 가져가셔서 제자리에 넣음'), 'hot': ('🌡️', '그리퍼가 뜨거워 제자리에 넣음'),
                  'slip': ('⚠️', '공구가 그리퍼에서 빠짐')}.get(got, ('•', got)))
        if got == 'timeout':
            io.say('안 가져가셔서 다시 넣어 둘게요.')
            return self.put_back()
        if got == 'hot':
            io.say('그리퍼가 뜨거워져서 다시 넣어 둘게요. 잠시 쉬었다 불러 주세요.')
            return self.put_back()
        if got == 'slip':                            # 이미 빈손: 그 자리에서 열고 home 으로
            io.say(f'{self.name}가 그리퍼에서 빠졌어요. 가져가셨으면 괜찮아요.')
            if self.release() == 'STOPPED':
                return 'STOPPED'
            return self.fail()

        # 4. 놓기
        r = self.release()
        if r != 'OK':
            return r
        self.slot_put('given_out')                    # 사람이 가져감: 다음에 이 칸에 있으면 손으로 놓은 것
        self.state('DONE')
        self.ev('🏁', '건네기 끝')
        io.say('필요하면 또 불러 주세요.')
        return 'DONE'

    def pick_by_path(self, start=1):
        """찍어 둔 좌표 경로로 집기 (예전 방식). start: 정책 실패 뒤 칸 위(3번)에 서 있으면 3번부터."""
        io = self.io
        for attempt in range(self.pick_retry + 1):
            if not self.arm(self.pick, after='holding', **({'start': start} if start > 1 else {})):
                io.say(f'{self.name}를 집다가 문제가 생겼어요.')
                return False
            start = 1
            if self.grasped():
                return True
            # 빈손: 집기 경로를 거꾸로 돌려 home 으로 (그리퍼가 칸 위에서 열리므로 안전)
            self.arm(self.pick, after='idle', reverse=True)
            if attempt < self.pick_retry:
                io.say('잘 못 잡은 것 같아요. 다시 집어 볼게요.')
        io.say(f'{self.name}를 못 집었어요. 공구가 제자리에 있는지 확인해 주세요.')
        return False

    def pick_by_policy(self):
        """모방학습으로 잡기 (D40). 'ok' = 쥐고 들고 있는 자세 / 'coord' = 칸 위(열림)에 서서 좌표로 넘김 / 'FAILED'."""
        io = self.io
        for attempt in range(self.policy_retry + 1):
            # 처음: home → 칸 위 (그리퍼 열림). 다시 할 때: 이미 칸 위 → 칸 위 한 점만 (home 으로 휘두르지 않음, 검토 12-09)
            if not (self.approach_p3() if attempt == 0 else self.to_start()):
                io.say(f'{self.name}를 집다가 문제가 생겼어요.')
                return 'FAILED'
            self.ev('🧠', f'{self.name} 정책으로 잡기 ({self.slot}번 칸)')
            self.policy_mid = True
            r = io.run_policy('grasp', self.tool, self.slot)
            self.log_rec['policy'].append(r['reason'] if r else 'no_node')
            if r is None:                                                # 정책 노드가 없음: 칸 위에 그대로 → 좌표로
                self.policy_mid = False
                self.ev('⚠️', '정책 노드 없음 → 좌표로 집기')
                return 'coord'
            if r['reason'] == 'stopped':
                raise Cancelled()                                        # 빈손으로 그 자리 유지 (policy_mid = True 로 남김)
            if r['reason'] == 'lost':                                    # 정책 노드가 죽음 (D47): 팔은 칸 근처에서 힘 유지. 좌표로 휘두르지 않음
                self.ev('❌', f'정책 노드 응답 없음 → 멈춤. 정책 노드를 다시 켠 뒤 "제자리로"')
                io.say('정책 프로그램이 멈췄어요. 정책을 다시 켠 뒤 제자리로라고 말해 주세요.')
                raise Cancelled()                                        # policy_mid = True 로 남김 → 정리는 다시 켠 정책 노드의 retreat
            if r['reason'] == 'stopped_holding':                         # 쥔 채 그 자리 유지 → 되돌려 넣기는 바로 place
                self.policy_mid, self.by_policy, self.near_slot = False, True, True
                raise Cancelled()
            self.policy_mid = False
            if r['success']:
                self.by_policy = True                                    # 멈춤을 보기 전에 먼저 (쥔 공구를 공중에서 열지 않게, 검토 12-09)
                self.check_cancel()
                self.ev('🦾', f'{self.name} 정책으로 집음')
                if not self.arm(self.pick, after='holding', start=RESUME):   # 위로 뺀 자리 → 들고 있는 자세
                    io.say(f'{self.name}를 들다가 문제가 생겼어요.')
                    return 'FAILED'
                return 'ok'
            self.ev('⚠️', f'정책 잡기 실패: {r["message"]}')
            if r['reason'] in ('no_model', 'busy'):                      # 정책을 못 씀: 칸 위에 그대로 → 좌표로
                return 'coord'
            if r['reason'] in ('too_deep', 'too_far', 'slow'):           # 공구가 밀렸을 수 있음·GPU 가 바쁨 → 다시 하지 않음 (교차 검증 12-09)
                io.say(f'{self.name}를 잡다가 멈췄어요. 공구가 제자리에 있는지 확인해 주세요.')
                self.home_from_p3()
                return 'FAILED'
            if r['reason'] not in ('empty', 'timeout'):                  # 오류·모르는 이유: 팔이 어디 있는지 확실하지 않음 → 움직이지 않음
                io.say('팔이 멈췄어요. 팔 주변을 확인해 주세요.')
                return 'FAILED'
            if attempt < self.policy_retry:                              # 빈손·시간 초과: 칸 위(열림)에서 한 번 더
                io.say('잘 못 잡은 것 같아요. 다시 잡아 볼게요.')
        if r['reason'] == 'empty':                                       # 손목 카메라가 두 번 다 빈 집게를 봄 (D46): 칸이 비었을 가능성 큼
            io.say(f'칸에 {self.name}가 없는 것 같아요. 확인해 주세요.')   # → 좌표로 또 잡으면 확인 없이 빈손을 가져감. 칸 위에서 home 으로
            self.ev('📭', f'{self.slot}번 칸 비어 있음 ({r["message"]})')
            self.home_from_p3()
            return 'FAILED'
        self.ev('↪️', '정책으로 못 잡음 → 좌표로 집기')
        return 'coord'

    def approach_p3(self):
        """home → 2번 점 → 칸 위(3번)보다 조금 위 → 수직으로 3번 (D54).
        정책은 정확히 3번에서 시작해야 함(녹화가 3번에서 시작, D34) → 3번은 그대로 두고 들어가는 길만 바꿈:
        옆으로 쓸고 들어오다 높게 놓인 공구 끝에 닿지 않게. 경로가 짧거나 approach_up=0 이면 예전처럼."""
        pts = self.io.path_q(self.pick)
        if self.approach_up <= 0 or len(pts) < P3 + 1:
            return self.arm(self.pick, after='holding', end=P3) if self.start_up <= 0 else \
                self.arm(self.pick, after='holding', end=P3 - 1) and self.to_start()
        up = self.above_p3(pts, max(self.approach_up, self.start_up))
        if not self.arm(self.pick, after='holding', end=P3 - 1):
            return False
        return self.arm('', after='holding', qs=[{'q': up, 'keep_grip': True, 'slow': False},
                                                 {'q': self.above_p3(pts, self.start_up), 'keep_grip': True, 'slow': True}])

    def above_p3(self, pts, k):
        """3번 점에서 3→4(내려가기) 반대 방향으로 k 만큼 위 (좌우·회전·그리퍼는 3번 그대로)."""
        p3, p4 = pts[P3 - 1], pts[P3]
        up = dict(p3)
        for m in ('shoulder_lift', 'elbow_flex', 'wrist_flex'):
            up[m] = p3[m] - k * (p4[m] - p3[m])
        return up

    def to_start(self):
        """정책 시작 자세(3번보다 start_up 위)로. 다시 잡을 때는 이미 칸 위(정책 정리가 3번에 둠) → 그 자리에서 조금만 위로."""
        pts = self.io.path_q(self.pick)
        if self.start_up <= 0 or len(pts) < P3 + 1:
            return self.arm(self.pick, after='holding', start=P3, end=P3)
        return self.arm('', after='holding', qs=[{'q': self.above_p3(pts, self.start_up), 'keep_grip': True, 'slow': True}])

    def home_from_p3(self):
        """칸 위(3번)에서 home 으로: 집기 경로를 거꾸로, 3번 점부터."""
        n = len(self.io.path_q(self.pick))
        return self.arm(self.pick, after='idle', reverse=True, start=max(1, n - P3 + 1))

    def release(self):
        """내민 자리에서 놓고 home → 몸 되돌리기. 'OK' / 'STOPPED' / 'FAILED'. 팔이 home 에 못 가면 바퀴를 안 돌림."""
        io = self.io
        self.state('RELEASE')
        if self.hand_target is not None:              # 계산한 자세: 그 자리에서 그리퍼만 열고 → release 2번부터 (물러나기 → home)
            # 팔 관절은 움직이지 않는다: 잰 자세(처짐·당김이 섞임)를 다시 보내면 범위 밖이라 거절될 수 있음 (2026-12-01 실기)
            if not self.arm('', after='holding', open_here=True):
                io.say('놓지 못했어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
                self.state('STOPPED')
                return 'STOPPED'
            ok = self.arm('release', after='idle', start=2)
        else:
            ok = self.arm('release', after='idle')
        if not ok:
            io.say('놓다가 문제가 생겼어요.')
            return self.fail()
        self.turn_back()
        return 'OK'

    def grasped(self):
        """그리퍼 위치로 공구를 쥐었는지. 센서 값을 못 읽으면 쥐었다고 본다 (예전처럼 진행)."""
        g = self.io.arm_sense().get('grip_pos')
        if g is None:
            self.io.log('그리퍼 위치를 못 읽음: 잡았나 확인 건너뜀')
            return True
        self.io.log(f'그리퍼 위치 {g:.1f} (기준 {self.grasp_min}) → {"쥠" if g >= self.grasp_min else "빈손"}')
        self.ev('🦾', f'{self.name} 집음' if g >= self.grasp_min else f'빈손 (그리퍼 {g:.1f}) → 다시 집기')
        return g >= self.grasp_min

    def put_back(self):
        """들고 있는 공구를 칸에 도로 넣는다. 바퀴는 팔을 접은 뒤에만 돌린다.
        - 고정 give 로 내밂: give 거꾸로 → 몸 되돌리기 → pick 거꾸로
        - 계산한 자세로 내밂: pick 거꾸로 (첫 점 = 들고 있는 자세 → 내밀 때 온 길을 그대로 되돌아감) → 몸 되돌리기
          (give 경로가 없어도 됨. 예전엔 give 거꾸로를 써서 give 가 없으면 내민 채로 실패했음)
        - 안 내밂: 몸 되돌리기 → pick 거꾸로"""
        self.state('PUT_BACK')
        if self.policy_mid:                          # 정책이 잡는 중에 멈춤: 그 자리 → 열기 → 칸 위 → home (D40)
            r = self.io.run_policy('retreat', self.tool, self.slot)
            if not r or not r['success'] or not self.home_from_p3():
                self.io.say('팔을 정리하지 못했어요. 공구를 손으로 빼 주세요.')
                return self.fail()
            self.policy_mid = False
            self.slot_put('policy_retreat')          # 잡던 중 놓고 물러남: 공구가 밀렸을 수 있음
            self.state('DONE')
            self.ev('↩️', '잡던 것을 놓고 home')
            return 'DONE'
        if self.gave == 'give' and not self.arm('give', after='holding', reverse=True):
            return self.fail()
        if self.gave != 'pose':
            self.turn_back()
        if self.by_policy:                           # 정책으로 쥠: 들고 있는 자세 → 6번 → 쥐었던 자세로 내려놓기 → 칸 위 → home
            n = len(self.io.path_q(self.pick))
            ok = self.near_slot or self.arm(self.pick, after='holding', reverse=True, end=max(1, n - RESUME + 1))
            r = self.io.run_policy('place', self.tool, self.slot) if ok else None
            if not r or not r['success']:
                self.io.say('공구를 제자리에 넣지 못했어요. 손으로 빼 주세요.')
                return self.fail()
            self.by_policy = self.near_slot = False  # 이미 넣었음 (아래에서 멈춰도 다시 place 하지 않게)
            self.slot_put('policy_place')            # 쥐었던 자세 + 손목만 일자 (D51)
            if not self.home_from_p3():
                self.io.say('넣다가 문제가 생겼어요.')
                return self.fail()
        elif not self.arm(self.pick, after='idle', reverse=True):
            self.io.say('넣다가 문제가 생겼어요.')
            return self.fail()
        else:
            self.slot_put('coord')                   # 찍어 둔 좌표 경로 그대로 (가운데·일자)
        if self.gave == 'pose':
            self.turn_back()
        self.state('DONE')
        self.ev('↩️', f'{self.name} 제자리에 넣음')
        self.io.say(f'{self.name} 제자리에 넣었어요.')
        return 'DONE'

    def turn_back(self):
        if abs(self.hand_yaw) >= 1.0:
            self.state('TURN_BACK')
            self.io.turn(-self.hand_yaw)
        self.hand_yaw = 0.0

    def turn_by(self, deg):
        """몸을 deg 만큼. 시작 방향에서 ±(max_turn + 둘러보기 각) 안으로만. 실제로 돌았으면 hand_yaw 에 더함."""
        hc = self.hand
        lim = hc['max_turn'] + max([abs(o) for o in hc.get('search_offsets', [30.0, -30.0])] or [0.0])
        deg = max(-lim, min(lim, self.hand_yaw + deg)) - self.hand_yaw   # 한계는 '돈 총량'에 (예전: 둘러본 뒤 반대로 돎)
        if abs(deg) < hc['deadband']:                 # turn() 은 3° 안이면 안 돎 → 쌓이지 않게 deadband 보다 작으면 안 돎
            return
        if self.io.turn(deg):
            self.hand_yaw += deg
        self.check_cancel()

    # ---------- 손 건네기 (2026-12-07 단순화) ----------
    def present(self):
        """사람 확인 → 손 한 번 보기 → 거리·몸 한 번 → 한 번에 내밂.
        True = 내밂 / False = 고정 give 로 (보정 없음, 팔 거절) / None = 팔을 뻗지 않음 (사람 없음, 너무 가까움)."""
        io, hc = self.io, self.hand
        calib, grid = io.hand_calib(), io.path_q('give_grid')
        if not calib or not grid:
            io.log('손 건네기: 보정(give_setup) 또는 give_grid 가 없음 → 고정 자세')
            return False
        pairs = ho.grid_by_v(calib, grid)
        ref = (calib['u_ref'], pairs[len(pairs) // 2][0])    # 기본 높이 = 보정 가운데
        self.state('FIND_HAND')

        # ① 앞에 사람이 있나 (손 카메라·앞 카메라). 없으면 좌우 한 번 둘러봄
        if not self.person_here():
            self.ev('🔎', '앞에 사람이 안 보임 → 둘러보기')
            if not self.search_person():
                self.ev('↩️', '사람을 못 찾아 팔을 안 내밂')
                return None

        # ② 손 한 번 보기 (못 찾아도 사람은 있으니 기본 높이로)
        io.say(self.ask_hand or f'{self.name} 드릴게요. 손을 내밀어 주세요.')
        io.sleep(hc.get('react_sec', 1.5))           # 말이 끝나고 사람이 손을 내밀 시간
        h = self.look(ref, hc['look_sec'])
        cam_ok = getattr(io, 'hand_camera_ok', None)
        if h is None and cam_ok and not cam_ok():
            self.ev('⚠️', '손 카메라(아래) 영상이 끊김 → 팔을 안 내밂')
            return None

        # ③ 거리 한 번 (조금 멀면 다가감) → 팔 뻗기 직전: 지금 사람이 있고 너무 가깝지 않은지 (안전)
        fresh = True
        if self.dist_ready(calib) and self.fit_once(calib['dist']) and h is not None:
            h2 = self.look(ref, 1.5)                  # 움직였으면 손을 다시 (짧게)
            fresh, h = h2 is not None, h2 or h
        if not self.room_to_give():
            return None
        self.check_cancel()

        # ④ 몸 한 번: 손(없거나 다가간 뒤 다시 못 보면 몸 가운데)이 그리퍼 앞에 오게
        u = h[0] if (h and fresh) else self.person_u()
        if u is not None:
            err = ho.yaw_error_deg(u, calib['u_ref'], calib.get('w', 640), hc['hfov'])
            self.turn_by(-err * hc['turn_sign'])

        # ⑤ 한 번에 내밂: 가는 길 70% 는 보통 속도, 마지막 30% 는 천천히
        v = h[1] if h else ref[1]
        target = ho.blend_height(v, pairs)
        cur = io.arm_pose()
        if not cur:
            return False
        mid = {m: cur[m] + (target[m] - cur[m]) * 0.7 for m in cur}
        self.state('GIVE')
        self.gave = 'pose'                            # 움직이기 전부터: 도중에 멈춰도 되돌려 넣을 때 팔부터 접음
        if not self.arm('', after='holding', qs=[{'q': mid, 'slow': False}, {'q': target, 'slow': True}]):
            io.log('계산한 자세로 못 감 → 고정 자세')
            return False
        self.hand_target = target
        turned = f' (몸 {self.hand_yaw:+.0f}°)' if abs(self.hand_yaw) >= 1 else ''
        if h:
            io.log(f'손 위치 u={h[0]:.0f} v={h[1]:.0f} → 손 높이로 내밂{turned}')
            self.ev('✋', '손 높이로 내밂' + turned)
        else:
            io.log(f'내민 손이 안 보임 → 기본 높이(v={v:.0f})로 내밂{turned}')
            self.ev('✋', '기본 높이로 내밂' + turned)
        return True

    def look(self, ref, sec):
        """sec 초 동안 내민 손을 찾아 0.5초 가만있으면 (u, v), 아니면 None.
        '내민 손'(아래팔이 로봇 쪽으로 올라옴)만 고르고, 그 사람(그 방향) 것만 본다. 찾아서 가만있기를 기다리던
        중에 시간이 끝나면 grace 만큼 한 번 더 기다림 (12-02 실기)."""
        io = self.io
        filt = {}
        t_end = io.now() + sec
        extended = False
        # 왜 못 봤나 세기 (12-10 실기: 4번 중 3번 '내민 손이 안 보임' → 원인을 로그로): 화면 수·사람 없음·다른 방향·내민 손 아님·손목 안 보임·흔들림
        cnt = dict(frames=0, nobody=0, other_dir=0, not_reaching=0, no_wrist=0, unstable=0)
        grace = (self.hand or {}).get('grace_sec', 2.0)
        while True:
            if io.now() >= t_end:
                if not extended and any(f.buf and io.now() - f.buf[-1][0] < 0.5 for f in filt.values()):
                    t_end, extended = io.now() + grace, True
                else:
                    break
            self.check_cancel()
            msg = io.hand_frame()
            cnt['frames'] += 1
            if not msg or ho.biggest(msg) is None:
                cnt['nobody'] += 1
            elif not self.in_target_dir(msg):              # 다른 사람(그 방향이 아님)의 손엔 건네지 않음
                cnt['other_dir'] += 1
                msg = None
            if msg and not self.in_target_dir(msg):
                msg = None
            side = self.hand_side
            if msg and side is None:
                p = ho.biggest(msg)
                side = ho.reaching_side(p) if p else None
                if side is None:                       # 아직 아무도 손을 안 내밂 → 기다림
                    cnt['not_reaching'] += 1
                    filt.clear()
                    io.sleep(0.05)
                    continue
            h = ho.offered_hand(msg, ref, side=side) if msg else None
            if msg and not h:
                cnt['no_wrist'] += 1
            if h:
                f = filt.setdefault(h['side'], ho.HandFilter())
                f.add(io.now(), h['u'], h['v'])
                st = f.stable()
                if st:
                    self.hand_side = h['side']
                    io.log(f'고른 손: {"왼손" if h["side"] == "l" else "오른손"} (화면 기준)')
                    return st[0], st[1]
                cnt['unstable'] += 1
            io.sleep(0.05)
        io.log('손 못 찾음 원인 (확인 횟수, 0.05초마다): ' + ', '.join(f'{k} {v}' for k, v in cnt.items()))
        return None

    # ---------- 사람 확인·둘러보기 ----------
    # '그 사람' = 가져와줘를 시작할 때 로봇 정면 (이리 와가 사람을 정면에 두고 섬). 그 뒤 몸은 임무가 돌린 만큼만
    # 돌므로 그 사람 방향(지금 몸 기준) = target_off − hand_yaw. 표본: Nav2 opennav_following (마지막 방향 → 좌우 → 횟수 제한)
    def target_dir(self):
        return self.target_off - self.hand_yaw

    def person_dir(self, msg, p):
        """손 카메라 화면의 그 사람 몸 가운데 방향 [도, 왼쪽 +]."""
        hc = self.hand or {}
        w = msg.get('w', 640)
        return -ho.yaw_error_deg(ho.torso_u(p), w / 2, w, hc.get('hfov', 70.0)) * hc.get('turn_sign', 1.0)

    def in_target_dir(self, msg):
        p = ho.biggest(msg)
        if p is None:
            return False
        tol = (self.hand or {}).get('dir_tol', 20.0)
        return abs(self.person_dir(msg, p) - self.target_dir()) <= tol

    def person_here(self, sec=1.0):
        """sec 초 안에 그 사람이 보이나: 손 카메라(그 방향) 또는 앞 카메라(정면). 1 m 에선 손 카메라에 어깨가
        잘려도 몸은 잡히고, 앞 카메라엔 몸 전체가 보인다."""
        io = self.io
        front = getattr(io, 'front_sees_person', None)
        t_end = io.now() + sec
        while io.now() < t_end:
            self.check_cancel()
            m = io.hand_frame()
            if m and self.in_target_dir(m):
                return True
            if front and front():
                return True
            io.sleep(0.05)
        return False

    def person_u(self):
        """손 카메라 화면의 그 사람 몸 가운데 u (안 보이면 None)."""
        m = self.io.hand_frame()
        if not m or not self.in_target_dir(m):
            return None
        return ho.torso_u(ho.biggest(m))

    def search_person(self):
        """그 사람 방향 → 좌우로 (돌기 → 멈춤 → 잠깐 보기) 한 바퀴만. 찾으면 True.
        못 찾으면 그 사람 방향으로 돌아와서 False. 도는 만큼 hand_yaw 에 쌓여 끝나면 turn_back 이 되돌림."""
        io, hc = self.io, self.hand
        offs = list(hc.get('search_offsets', [30.0, -30.0]))
        for off in [0.0] + offs:
            want = self.target_dir() + off              # 지금 몸 기준으로 돌 각도
            room = hc['max_turn'] + max(abs(o) for o in offs or [0.0]) - abs(self.hand_yaw)
            deg = max(-room, min(room, want))
            if abs(deg) >= 1.0:
                if not io.turn(deg):
                    break
                self.hand_yaw += deg
                io.sleep(hc.get('settle_sec', 0.3))      # 멈춘 뒤 보기 (돌면서 보면 번지고 각도가 밀림)
            t_end = io.now() + hc.get('peek_sec', 0.6)
            while io.now() < t_end:
                self.check_cancel()
                m = io.hand_frame()
                p = ho.biggest(m) if m else None
                if p is not None:
                    d = self.person_dir(m, p)
                    if abs(d) <= hc.get('dir_tol', 20.0):
                        self.target_off = self.hand_yaw + d   # 찾은 사람을 '그 사람'으로 (방향 갱신)
                        return True
                io.sleep(0.05)
        back = self.target_dir()
        if abs(back) >= 1.0 and io.turn(back):
            self.hand_yaw += back
        return False

    # ---------- 거리 ----------
    def room_to_give(self):
        """팔을 뻗기 직전 라이다로 지금 사람 거리 확인 (안전). 잰 거리가 min_give_dist 이상일 때만 True.
        - 너무 가까움: 한 번 부탁하고 다시 잼
        - 못 잼(손 카메라에 사람이 없음 = 그새 떠났거나 앞 카메라에만 보일 만큼 가까움): 한 번 더 잼
        라이다가 없는 io(테스트용 가짜)는 True."""
        io, hc = self.io, self.hand
        near = hc.get('min_give_dist', 0.6)
        if not hasattr(io, 'person_dist'):
            return True
        d = None
        for attempt in range(2):
            self.check_cancel()
            d = io.person_dist()
            if d is not None and d >= near:
                return True
            if d is None:
                io.log('팔 뻗기 전 사람 거리를 못 잼')
                continue
            io.log(f'사람이 너무 가까움 {d:.2f} m (< {near} m)')
            if attempt == 0:
                io.say('팔을 내밀게요. 조금만 뒤로 가 주세요.')
                io.sleep(2.5)
        if d is None:
            self.ev('⚠️', '사람 거리를 못 재서 팔을 안 내밂')
        else:
            self.ev('⚠️', f'사람이 너무 가까워 팔을 안 내밂 ({d:.2f} m)')
        return False

    def dist_ready(self, calib):
        d = calib.get('dist')
        return isinstance(d, (int, float)) and 0.45 <= d <= 1.5 and hasattr(self.io, 'person_dist')

    def fit_once(self, D):
        """라이다로 잰 사람 거리가 건넴 거리 D 보다 조금(최대 dist_max_move) 멀면 한 번 천천히 다가감. 말은 안 함.
        더 멀면 그대로 (사람이 와서 잡음). 바퀴를 움직였으면 True."""
        io = self.io
        tol, reach = getattr(io, 'dist_tol', 0.08), getattr(io, 'dist_max_move', 0.40)
        d = io.person_dist()
        if d is None:
            io.log('사람 거리를 못 잼 → 거리 맞추기 건너뜀')
            return False
        err = d - D
        io.log(f'사람 거리 {d:.2f} m (건넴 거리 {D:.2f} m, 차이 {err:+.2f})')
        if not (tol < err <= reach + tol):
            return False
        self.state('FIT_DIST')
        self.ev('🚗', f'건넴 거리로 다가감 ({d:.2f} → {D:.2f} m)')
        ok, why = io.drive_to(D)
        self.hand_yaw += getattr(io, 'last_drive_yaw', 0.0)   # 가면서 돈 만큼도 끝나고 되돌림
        if not ok:
            io.log(f'거리 맞추기 멈춤: {why}')
            if why == '멈춤':
                raise Cancelled()
        return True

    def fail(self):
        self.ev('❌', getattr(self.io, 'last_said', '') or '임무 실패')
        self.state('FAILED')
        return 'FAILED'


class StoreMission(FetchMission):
    """"이거 N번 칸에 넣어줘" (D55): 사람 → 칸. 가져와줘의 반대.
    빈손으로 들고 있는 자세 → 손 든 사람 찾아 팔 내밀고 열기 → 손목 카메라가 공구를 1초 계속 보면 "잡을게요" → 닫기
    → 손목 카메라로 쥐었는지 확인 → 칸으로 돌아와 찍어 둔 좌표로 가운데에 넣기 → home.
    칸이 비었는지는 아직 안 봄 (팀 DB 가 앎, 나중에). 손목 카메라 판단은 정책 노드(RunPolicy 'receive'·'check')."""
    RECEIVE_RETRY = 1

    def __init__(self, io, tool, slot, pick, **k):
        super().__init__(io, tool or 'tool', pick=pick, slot=slot, **k)
        self.name = TOOL_NAMES.get(tool, '공구')
        self.ask_hand = f'{self.name} 받을게요. 손을 내밀어 주세요.'   # 가져와줘('… 드릴게요. 손을 내밀어 주세요.')와 같은 짧은 말 (12-10 사용자)

    def run(self):
        self.rec(f'start store-{self.slot}')
        self.begin_rec('store')
        result = 'ERROR'
        try:
            result = self._run()
            return result
        except Cancelled:
            self.state('STOPPED')
            self.io.say('멈췄어요.')
            result = 'STOPPED'
            return result
        finally:
            self.rec('stop')
            self.end_rec(result)

    def _run(self):
        io = self.io
        self.state('CHECK')
        arm = io.arm_state()
        if arm != 'idle':
            io.say('팔이 준비되지 않았어요.' if arm == 'offline' else '지금 다른 작업 중이에요.')
            return self.fail()
        pts = io.path_q(self.pick)
        if len(pts) < RESUME + 1:
            io.say(f'{self.slot}번 칸에 넣는 동작을 배우지 않았어요.')
            return self.fail()
        off = getattr(io, 'follow_off', None)
        if off and not off():
            io.say('다가가기를 멈추지 못해서 시작하지 않을게요.')
            return self.fail()
        self.state('READY')
        self.ev('📥', f'{self.slot}번 칸에 넣기: 빈손으로 들고 있는 자세')
        io.say(f'네, {self.slot}번 칸에 넣을게요.')
        # home → 들고 있는 자세(7번) 바로, 그리퍼 열어 둠 (12-09 18:01: 칸 쪽 2·6번을 거쳐 갔다 옴 → 사용자 "올라와서 돌기만")
        if not self.arm('', after='holding', qs=[{'q': pts[RESUME]}], grip='open'):
            io.say('팔을 준비하지 못했어요.')
            return self.fail()

        given = self.present() if self.hand else False
        if given is None:
            io.say('팔을 내밀 수 없어서 돌아갈게요.')                      # 사람이 없음·너무 가까움·거리를 못 잼
            return self.go_home_empty(pts)
        if not given:
            give = io.path_q('give')
            if not give:
                io.say('팔을 내밀 자세가 없어요.')
                return self.go_home_empty(pts)
            # 고정 give 를 경로 이름으로 돌리면 찍을 때의 그리퍼 값(공구를 쥔 채)·'쥐고 있음' 규칙으로 닫힘
            # (12-09 18:01: 내밀면서 닫고 → 열고 → 그 뒤 받음). 같은 점들을 그리퍼 연 채로 보냄. 카메라는 팔이 가는 동안 미리 켬
            self.state('RECEIVE')
            # 속도는 찍어 둔 '천천히' 표시 그대로 = 가져와줘의 give(경로 이름)와 같음 (12-10: 마지막 점을 천천히로 고정해 15초 걸림, 가져와줘 3초)
            ps = getattr(io, 'path_slow', None)
            flags = ps('give') if ps else []
            if len(flags) != len(give):
                flags = [i == len(give) - 1 for i in range(len(give))]   # 표시를 못 읽으면 예전처럼 마지막만 천천히
            if not self.arm('', after='holding', qs=[{'q': q, 'slow': flags[i]} for i, q in enumerate(give)],
                            grip='open'):
                return self.fail()
            self.gave = 'give'
        if not self.arm('', after='holding', open_here=True):        # 내민 자리에서 열기 (이미 열려 있으면 그대로)
            return self.fail()

        for attempt in range(self.RECEIVE_RETRY + 1):
            self.state('RECEIVE')
            r = io.run_policy('receive', self.tool, self.slot)
            if r is None or r['reason'] == 'no_model':
                io.say('손목 카메라를 쓸 수 없어서 받지 못해요.')
                return self.back_empty()
            if r['reason'] in ('stopped', 'lost'):
                raise Cancelled()
            if not r['success']:
                io.say('공구를 안 주셔서 돌아갈게요.')
                return self.back_empty()
            io.say('잡을게요.')
            io.sleep(0.8)                                            # 손을 뗄 시간
            self.state('GRIP')
            if not self.arm('', after='holding', qs=[{'q': self.give_pose()}], grip='firm'):
                return self.fail()
            c = io.run_policy('check', self.tool, self.slot)
            if c and c['success']:
                self.ev('✅', f'받음 ({c["message"]})')
                break
            self.ev('⚠️', f'안 잡힘 ({(c or {}).get("message", "확인 못 함")})')
            if not self.arm('', after='holding', open_here=True):
                return self.fail()
            if attempt == self.RECEIVE_RETRY:
                io.say('잘 안 잡혀서 돌아갈게요.')
                return self.back_empty()
            io.say('잘 안 잡혔어요. 다시 넣어 주세요.')

        # 칸으로: 찍어 둔 좌표 그대로 (가운데에 넣고 연 뒤 home) — 가져와줘의 좌표 되돌려 넣기와 같음
        r = self.put_back()                                          # '… 제자리에 넣었어요' 는 put_back 이 말함
        if r == 'DONE':
            self.ev('🏁', f'{self.slot}번 칸에 넣음')
        return r

    def give_pose(self):
        """닫을 때 보낼 자세: 계산해서 내민 자세, 없으면 고정 give 경로의 끝 (잰 자세는 처짐이 섞여 범위 밖일 수 있음)."""
        if self.hand_target is not None:
            return dict(self.hand_target)
        g = self.io.path_q('give')
        return dict(g[-1]) if g else dict(self.io.arm_pose())

    def back_empty(self):
        """빈손으로 내민 자리 → home (release 경로) → 몸 되돌리기."""
        r = self.release()
        if r == 'OK':
            self.state('FAILED')
        return 'FAILED' if r == 'OK' else r

    def go_home_empty(self, pts):
        """들고 있는 자세(빈손) → 6번 → 2번 → home → 몸 되돌리기."""
        self.arm('', after='idle', qs=[{'q': pts[0]}], grip='open')       # 들고 있는 자세 → home (올 때와 같은 길)
        self.turn_back()
        return self.fail()


def recover(io, tool, gave, yaw=0.0, pick=None, slot=None, by_policy=False, policy_mid=False, near_slot=False):
    """STOPPED 뒤 "됐어": 공구를 제자리(가져온 칸)에 넣는다. yaw = 멈출 때까지 몸을 돌린 양 (되돌림).
    by_policy / policy_mid: 정책으로 쥐었나 / 정책이 잡는 중에 멈췄나 (D40)"""
    m = FetchMission(io, tool, pick=pick, slot=slot)
    m.gave, m.hand_yaw, m.by_policy, m.policy_mid, m.near_slot = gave, yaw, by_policy, policy_mid, near_slot
    m.begin_rec('recover')
    result = 'ERROR'
    try:
        result = m.put_back()
        return result
    except Cancelled:
        m.state('STOPPED')
        result = 'STOPPED'
        return result
    finally:
        m.end_rec(result)
