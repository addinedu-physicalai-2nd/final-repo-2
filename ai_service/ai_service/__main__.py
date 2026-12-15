"""ai_service 실행

  python -m ai_service --mic                    # 마이크 → Whisper → 해석 → main_service (config 의 mic_name, stt_*)
  python -m ai_service --list-mics              # 마이크 목록
  python -m ai_service                          # 한 줄씩 입력 → 해석 → main_service 로 보냄
  python -m ai_service --text "핑키야, 드라이버 가져와"   # 한 문장만 (호출어로 대상 로봇)
  python -m ai_service --dry-run                # 보내지 않고 결과만
  python -m ai_service --no-llm                 # 규칙만
  python -m ai_service --eval tests/cases.tsv   # 정답 표로 LLM·규칙 맞는 비율·지연 재기 (보내지 않음)
설정: config.yaml (--config), 명령줄 값이 우선
"""
import argparse
import json
import os
import statistics
import sys
import time

from . import rules
from .llm import OllamaIntent
from .pipeline import Interpreter
from .schema import validate
from .sender import MainServiceClient
from .wake import DEFAULT_WAKE, split_wake

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULTS = {
    'station_id': 'ws1',
    'ollama_url': 'http://localhost:11434',
    'model': 'exaone3.5:7.8b',
    'think': None,
    'llm_timeout': 1.5,
    'main_url': 'http://localhost:8090/voice_intent',
    'wake_words': DEFAULT_WAKE,
    'wake_window': 5.0,
    'mic_name': 'MATA',
    'stt_model': 'large-v3-turbo',
    'stt_device': 'cuda',
    'stt_prompt': '',
}


def load_config(path):
    cfg = dict(DEFAULTS)
    if path and os.path.exists(path):
        import yaml
        cfg.update(yaml.safe_load(open(path, encoding='utf-8')) or {})
    return cfg


def show(msg):
    keep = {k: v for k, v in msg.items() if v not in ('', -1, 0) or k in ('action', 'source')}
    keep.pop('stamp', None)
    return json.dumps(keep, ensure_ascii=False)


def read_cases(path):
    cases = []
    for line in open(path, encoding='utf-8'):
        line = line.rstrip('\n')
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        text, want = line.split('\t', 1)
        w = json.loads(want)
        it = None if w.get('module') is None else \
            rules.intent(w['action'], w.get('tool'), w.get('slot'), w.get('area'), w.get('count'))
        cases.append((text, w.get('module'), it))
    return cases


def evaluate(path, llm, timeout, wake):
    """정답 = (호출어로 정한 로봇, 의도). 호출어가 없는 문장은 로봇 None (보내지 않음)"""
    cases = read_cases(path)
    ok_rule = ok_llm = ok_final = fails = 0
    lat = []
    for full, want_mod, want_it in cases:
        mod, text = split_wake(full, wake)
        want = (want_mod, want_it)
        r = (mod, rules.parse_for(mod, text) if mod else None)
        ok_rule += r == want
        got, note = (mod, None), ''
        if llm is not None and mod:
            try:
                raw, dt = llm.parse(text, mod, timeout=max(timeout, 10))   # 지연을 재려고 넉넉히, 1.5초 넘은 건 따로 셈
                lat.append(dt)
                got = (mod, validate(raw, text, mod))
                note = f'{dt:.2f}s' + (' (늦음)' if dt > timeout else '')
            except Exception as e:
                fails += 1
                note = f'실패 {type(e).__name__}'
            ok_llm += got == want
        elif llm is not None:
            ok_llm += got == want
        final = r if (r[1] is None or r[1]['action'] != 'unknown' or llm is None) else got   # 실제 동작: 규칙 우선
        ok_final += final == want
        mark_r = 'O' if r == want else 'X'
        mark_l = '-' if llm is None else ('O' if got == want else 'X')
        print(f'규칙 {mark_r}  LLM {mark_l}  {full:<28} {note}')
        if r != want:
            print(f'     규칙 결과 {r}')
        if llm is not None and got != want:
            print(f'     LLM 결과  {got}')
        if r != want or (llm is not None and got != want):
            print(f'     정답      {want}')
    n = len(cases)
    print(f'\n정답 표 {n}개: 실제 동작(규칙 우선) {ok_final}/{n} · 규칙만 {ok_rule}/{n}', end='')
    if llm is not None:
        print(f' · LLM만 {ok_llm}/{n} (실패 {fails})', end='')
        if lat:
            slow = sum(d > timeout for d in lat)
            print(f' · 지연 중앙 {statistics.median(lat):.2f}s, 최대 {max(lat):.2f}s, {timeout}s 넘음 {slow}개', end='')
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=os.path.join(os.path.dirname(HERE), 'config.yaml'))
    ap.add_argument('--text')
    ap.add_argument('--model')
    ap.add_argument('--main-url')
    ap.add_argument('--station')
    ap.add_argument('--module', choices=['mobile', 'assembly', 'openarm'], help='호출어 없이 이 로봇으로 (시험용)')
    ap.add_argument('--no-llm', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--eval')
    ap.add_argument('--mic', action='store_true', help='마이크로 듣기 (Whisper)')
    ap.add_argument('--list-mics', action='store_true')
    ap.add_argument('--mic-name', help='마이크 이름 일부 (기본 config mic_name)')
    ap.add_argument('--stt-model', help='tiny / small / medium / large-v3-turbo')
    ap.add_argument('--stt-device', choices=['cuda', 'cpu'])
    a = ap.parse_args()
    if a.list_mics:
        from .mic import list_mics
        print(list_mics())
        return
    cfg = load_config(a.config)
    for k, v in (('model', a.model), ('main_url', a.main_url), ('station_id', a.station), ('mic_name', a.mic_name),
                 ('stt_model', a.stt_model), ('stt_device', a.stt_device)):
        if v:
            cfg[k] = v

    llm = None if a.no_llm else OllamaIntent(cfg['ollama_url'], cfg['model'], cfg['llm_timeout'], cfg['think'])
    if llm is not None:
        print(f'LLM {cfg["model"]} 올리는 중…', flush=True)
        t0 = time.monotonic()
        ok, why = llm.warmup()
        if ok:
            print(f'  준비 ({time.monotonic() - t0:.1f}s)')
        else:
            print(f'  LLM 못 씀 ({cfg["ollama_url"]}): {why} → 규칙만 씀')
            llm = None
    if a.eval:
        evaluate(a.eval, llm, cfg['llm_timeout'], cfg['wake_words'])
        return

    it = Interpreter(llm, cfg['llm_timeout'], cfg['station_id'], cfg['wake_words'])
    out = None if a.dry_run else MainServiceClient(cfg['main_url'])

    def handle(text):
        msg = it.interpret(text, module=a.module)
        if msg is None:
            print('  호출어 없음 → 안 보냄')
            return
        print(f'→ {show(msg)}')
        if out is not None:
            ok, why = out.send(msg)
            print(f'  main_service: {"보냄" if ok else "못 보냄"} ({why})')

    if a.text:
        handle(a.text)
        return
    if a.mic:
        from .mic import run
        print(f'보내는 곳: {"없음 (dry-run)" if out is None else cfg["main_url"]}')
        try:
            run(handle, cfg)
        except KeyboardInterrupt:
            pass
        return
    wakes = ', '.join(f'{ws[0]}={m}' for m, ws in cfg['wake_words'].items())
    print(f'문장을 입력 (호출어 {wakes}, 끝: Ctrl+D). 보내는 곳: {"없음 (dry-run)" if out is None else cfg["main_url"]}')
    for line in sys.stdin:
        if line.strip():
            handle(line.strip())


if __name__ == '__main__':
    main()
