"""마이크 단계: 장치·Whisper 없이 호출어 창과 반복 흐름만 시험"""
from ai_service import mic
from ai_service.wake import DEFAULT_WAKE, split_wake


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_wake_window():
    c = Clock()
    g = mic.WakeWindow(split_wake, DEFAULT_WAKE, window=5.0, clock=c)
    assert g.feed('핑키야, 부품 세 개 작업장으로 갖다줘') == '핑키야, 부품 세 개 작업장으로 갖다줘'
    assert g.feed('핑키야') is None and g.armed            # 호출어만 → 창 열림
    c.t = 3.0
    assert g.feed('부품 세 개 작업장으로 갖다줘') == '핑키야, 부품 세 개 작업장으로 갖다줘'
    assert not g.armed
    assert g.feed('부품 가져와') == '부품 가져와'           # 창 닫힘 → 호출어 없음 (해석기가 버림)
    g.feed('핑키야')
    c.t = 9.0                                             # 5초 지남
    assert g.feed('멈춰') == '멈춰'


def test_run_loop(monkeypatch):
    said = iter(['핑키야', '부품 3개 작업장으로 갖다줘', '시청해주셔서 감사합니다', ''])
    monkeypatch.setattr(mic, 'refresh_devices', lambda: None)
    monkeypatch.setattr(mic, 'find_mic', lambda name: 7)

    class Rec:
        in_sr = 48000

        def __init__(self, device=None, **kw):
            assert device == 7

        def calibrate(self):
            return 0.02

        def listen(self, stop):
            return [0.0] * 16000

        def close(self):
            pass

    class Stt:
        def __init__(self, *a, **kw):
            pass

        def __call__(self, audio):
            t = next(said)
            return '' if '시청' in t else t

    monkeypatch.setattr(mic, 'Recorder', Rec)
    monkeypatch.setattr(mic, 'Transcriber', Stt)
    got, n = [], {'i': 0}

    def stop():
        n['i'] += 1
        return n['i'] > 4

    cfg = {'stt_model': 'x', 'stt_device': 'cpu', 'wake_words': DEFAULT_WAKE, 'wake_window': 5.0, 'mic_name': 'MATA'}
    mic.run(got.append, cfg, log=lambda m: None, stop=stop)
    assert got == ['핑키야, 부품 3개 작업장으로 갖다줘']
