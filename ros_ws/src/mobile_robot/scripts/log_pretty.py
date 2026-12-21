#!/usr/bin/env python3
"""mobile_up 화면 정리 (12-20): 아이콘 없이 '시각  분류  내용', 역할이 바뀔 때 구분선.

  tail -F robot.log nav.log ... | python3 -u log_pretty.py
원래 기록 파일(~/robot_logs/...)은 그대로 둠 — 화면만 바꿈.
"""
import re
import sys

# 아이콘 → 역할 (없으면 어느 기록 파일에서 왔는지로)
ROLE_ICON = {
    '주행': '🗺️🧭↪️🚪💾🚗✋⛔🛑🚧',
    '도킹': '🔌🔧📐📂🛰️🔙📏🅿🎯🔎↔️↩️',
    '팔': '🦾',
    '정책': '📦📷⚙️',
    '메인': '🌐',
    '미션': '🔄▶️⏹',
}
ROLE_FILE = {'nav': '주행', 'docking': '도킹', 'policy': '정책', 'exec': '정책', 'robot': '시스템'}
LEVEL = {'❌': '오류', '⚠️': '경고'}
EMOJI = re.compile('[\u2194\u2196-\u2199\u21a9\u21aa\u2300-\u23ff\u2460-\u27bf\u2b00-\u2bff\ufe0f\u200d\U0001f000-\U0001faff]')
TIME = re.compile(r'^(?:\[([\w.-]+)\]\s+)?(\d{2}:\d{2}:\d{2})(\s+)(.*)$')
HEAD = re.compile(r'^==> .*/(\w+)\.log <==$')
SEP = '-' * 12


DROP = re.compile(r'^(결과|문 앞 라이다 기록|라이다 위치 \(base_link)')   # 숫자 기록 파일 안내 (기록엔 남음)


def clean(t):
    t = EMOJI.sub('', t)
    t = re.sub(r'\s*\((?:/|~/)[^)]*\)', '', t)            # (/home/.../파일) 경로
    t = re.sub(r'(시작):\s*/\S+.*$', r'\1', t)               # '도킹 시작: /…/dock_assembly --ros-args …'
    t = re.sub(r'\s*—\s*재려면 .*$', '', t)
    return re.sub(r'\s{2,}', ' ', t).strip(' —-·')


def role_of(icon_part, src):
    for role, icons in ROLE_ICON.items():
        if any(ic and ic in icon_part for ic in icons):
            return role
    return ROLE_FILE.get(src, '시스템')


def convert(line, src):
    """한 줄 → (역할, '시각  [수준]  내용') 또는 None (화면에 안 냄)."""
    line = line.rstrip('\n')
    m = TIME.match(line)
    if m and src == 'docking' and not any(k in m.group(4)[:3] for k in LEVEL):
        return None   # 마커 보기(1초마다) 줄은 화면에 안 냄. 도킹 진행은 주행 기록(go_area)에 나옴
    if m:
        proc, hhmmss, gap, rest = m.groups()
        head = rest[:3]
        level = next((v for k, v in LEVEL.items() if k in head), '')
        text = clean(rest)
        if not text or DROP.match(text):
            return None
        role = role_of(head, src)
        if proc and proc.startswith('go_area') and len(gap) > 1:
            role = '도킹'   # go_area 가 띄워 쓴 도킹·언도킹 프로그램 줄 (한 칸 더 들여 씀)
        if level and role in ('시스템', '정책'):   # 경고·오류는 내용으로 역할 찾기
            role = '주행' if re.search(r'nav|planner|controller|bt_|amcl|go_area|문 통과', text) else \
                   '팔' if re.search(r'팔|omx|arm', text) else \
                   '도킹' if re.search(r'dock|도킹|카메라', text) else role
        return role, f'{hhmmss}  {level + "  " if level else ""}{text}'
    if 'process has died' in line:
        name = re.search(r'\[([\w.-]+?)(?:-\d+)?\]: process has died', line)
        node = re.search(r'__node:=(\w+)', line)
        return '오류', f'          오류  프로그램 꺼짐: {name.group(1) if name else "?"}{" (" + node.group(1) + ")" if node else ""}'
    if re.search(r'FATAL|Traceback', line):
        return '오류', '          오류  ' + clean(line)[:160]
    return None


def main():
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C 는 mobile_up 이 받아서 끔 (여기서 Traceback 안 냄)
    src, last, docking = 'robot', None, False
    for line in sys.stdin:
        h = HEAD.match(line.strip())
        if h:
            src = h.group(1)
            continue
        r = convert(line, src)
        if not r:
            continue
        role, out = r
        if src == 'nav':   # go_area 도킹·언도킹 중 줄은 모두 도킹 (오픈암 도킹은 들여 쓰지 않음)
            if re.search(r'(도킹|언도킹) 시작', out):
                docking = True
            elif re.search(r'go_area (SUCCEEDED|FAILED|CANCELED)|시작점에 섬|관문까지 뒤로|출발 ', out):
                docking = False
            if docking and role in ('주행', '정책', '팔', '시스템'):
                role = '도킹'
        if role != last:
            print(f'{SEP} {role} {SEP}')
            last = role
        print(out, flush=True)


if __name__ == '__main__':
    main()
