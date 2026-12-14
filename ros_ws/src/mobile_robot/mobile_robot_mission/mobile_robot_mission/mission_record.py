"""임무 기록 (12-10): 임무마다 한 줄 + 칸마다 '마지막으로 어떻게 놓였나'. 판단은 안 함, 문제를 볼 때 읽는 기록.

  ~/robot_logs/YYYYMMDD/mission.jsonl   임무마다 한 줄 {kind, tool, slot, slot_before, pick, policy, put, result, events}
  ~/robot_logs/slot_put.json             칸마다 마지막 놓임 {"1": {"how": "coord", "t": "..."}} — 로봇을 다시 켜도 남음

slot_put 의 how: coord(좌표 경로로 넣음: 넣어줘·좌표 되돌려 넣기) / policy_place(정책이 쥐었던 자세 + 손목만 일자, D51)
                 / given_out(사람이 가져감 → 다음에 칸에 있으면 손으로 놓은 것) / policy_retreat(잡던 중 멈춰 놓고 물러남: 공구가 밀렸을 수 있음)
목적: 정책이 못 잡은 판이 '어떻게 놓인 공구'였는지 기록으로 바로 보기 (12-10 실기: 넣어줘로 넣은 드라이버를 정책이 두 번 못 잡음)."""
import json
import os
import time

ROOT = os.path.expanduser('~/robot_logs')


def write(rec, root=ROOT):
    d = os.path.join(root, time.strftime('%Y%m%d'))
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, 'mission.jsonl'), 'a', encoding='utf-8') as f:
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')


def _slot_file(root):
    return os.path.join(root, 'slot_put.json')


def slot_put(slot, root=ROOT):
    try:
        with open(_slot_file(root), encoding='utf-8') as f:
            return json.load(f).get(str(slot))
    except (OSError, ValueError):
        return None


def set_slot_put(slot, how, root=ROOT):
    p = _slot_file(root)
    try:
        with open(p, encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    d[str(slot)] = {'how': how, 't': time.strftime('%Y-%m-%d %H:%M:%S')}
    os.makedirs(root, exist_ok=True)
    tmp = p + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(d, f, ensure_ascii=False)
    os.replace(tmp, p)                                   # 쓰다 끊겨도 반쪽 파일이 남지 않게
