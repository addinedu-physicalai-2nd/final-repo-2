"""마이크 녹음 + 한국어 STT (faster-whisper). ROS 없이 단독 실행 가능.

단독 테스트:  ros2 run mobile_robot_voice stt_test
마이크 목록:  ros2 run mobile_robot_voice stt_test --list
"""
import argparse
import collections
import queue
import re
import time

import numpy as np
import sounddevice as sd
from faster_whisper import WhisperModel

SR = 16000          # Whisper 입력 샘플레이트
BLOCK = 480         # 30 ms

# 이동 명령에 나올 단어를 미리 알려 주면 인식이 좋아진다
DEFAULT_PROMPT = '핑키야, 이리 와. 제자리로 가. A구역으로 가. B구역으로 가. 대기 위치로 가. 충전하러 가. 멈춰. 받쳐줘. 됐어. 드라이버 가져와줘. 스패너 가져와줘. 망치 가져와줘. 도끼 가져와줘. 1번 칸에 넣어줘.'

# 조용할 때 Whisper가 지어내는 대표 문장들
HALLUCINATIONS = ('시청해주셔서', '구독', '좋아요', 'MBC 뉴스', '자막')

# 호출어. Whisper가 비슷하게 잘못 적는 경우도 같이 받는다
WAKE_WORDS = ('핑키야', '핑키', '핑끼야', '핑기야', '핑키아', '빙키야', '핑크야', '인기야', '인키야', '링키야')   # 링키야: 2026-12-01 실기 오인식
_IGNORE = re.compile(r'[\s,.!?~·…]')


def split_wake(text, words=WAKE_WORDS):
    """문장이 호출어로 시작하면 (True, 나머지 문장), 아니면 (False, 원문)."""
    norm = _IGNORE.sub('', text)
    for w in sorted(words, key=len, reverse=True):
        if norm.startswith(w):
            n = 0
            for i, ch in enumerate(text):
                if not _IGNORE.match(ch):
                    n += 1
                if n == len(w):
                    rest = text[i + 1:]
                    return True, rest.lstrip(' ,.!?~·…').strip()
    return False, text


class WakeGate:
    """호출어를 들은 명령만 통과시킨다.

    - "핑키야 A구역으로 가"  → "A구역으로 가"
    - "핑키야" 다음 window초 안에 "A구역으로 가" → "A구역으로 가"
    - 호출어 없이 한 말 → None
    """

    def __init__(self, window=5.0, words=WAKE_WORDS):
        self.window = window
        self.words = words
        self.armed_until = 0.0

    @property
    def armed(self):
        return time.time() < self.armed_until

    def feed(self, text):
        has, rest = split_wake(text, self.words)
        if has:
            if rest:
                self.armed_until = 0.0
                return rest
            self.armed_until = time.time() + self.window
            return None
        if self.armed:
            self.armed_until = 0.0
            return text
        return None


def refresh_devices():
    """PortAudio 장치 목록을 새로 읽는다 (USB 마이크를 나중에 꽂았을 때)."""
    try:
        sd._terminate()
        sd._initialize()
    except Exception:
        pass


def find_mic(name):
    """이름에 name 이 들어간 첫 입력 장치 번호. 없으면 None. (번호는 장치를 뺐다 꽂으면 바뀌지만 이름은 안 바뀜)"""
    for i, d in enumerate(sd.query_devices()):
        if d['max_input_channels'] > 0 and name.lower() in d['name'].lower():
            return i
    return None


class MicLost(RuntimeError):
    """마이크에서 소리 블록이 안 들어옴 (빠졌거나 꺼짐)."""


class Recorder:
    """소리가 나면 녹음을 시작하고, 조용해지면 끝낸다."""

    def __init__(self, device=None, start_ratio=3.0, min_rms=0.01,
                 silence_sec=0.8, max_sec=8.0, preroll_sec=0.3):
        self.start_ratio = start_ratio
        self.min_rms = min_rms
        self.silence_blocks = int(silence_sec * SR / BLOCK)
        self.max_blocks = int(max_sec * SR / BLOCK)
        self.preroll = collections.deque(maxlen=int(preroll_sec * SR / BLOCK))
        self.threshold = min_rms
        self.q = queue.Queue()
        # USB 마이크를 hw 장치로 직접 열면 16 kHz를 지원하지 않을 수 있다.
        # 그때는 마이크 기본 샘플레이트로 열고 16 kHz로 바꿔서 쓴다.
        try:
            sd.check_input_settings(device=device, channels=1, samplerate=SR)
            self.in_sr = SR
        except Exception:
            self.in_sr = int(sd.query_devices(device, 'input')['default_samplerate'])
        in_block = int(round(BLOCK * self.in_sr / SR))
        self._x_in = np.linspace(0.0, 1.0, in_block, endpoint=False)
        self._x_out = np.linspace(0.0, 1.0, BLOCK, endpoint=False)
        self.stream = sd.InputStream(samplerate=self.in_sr, channels=1, dtype='float32',
                                     blocksize=in_block, device=device,
                                     callback=self._cb)
        self.stream.start()

    def _cb(self, indata, frames, t, status):
        x = indata[:, 0]
        if self.in_sr != SR:
            x = np.interp(self._x_out, self._x_in, x).astype(np.float32)
        self.q.put(x.copy())

    def _clear(self):
        while not self.q.empty():
            self.q.get_nowait()

    @staticmethod
    def _rms(x):
        return float(np.sqrt(np.mean(x * x)))

    def calibrate(self, sec=1.0):
        """주변 소음을 재서 시작 기준을 정한다. 이때는 말하지 않는다."""
        self._clear()
        n = int(sec * SR / BLOCK)
        levels = [self._rms(self.q.get()) for _ in range(n)]
        self.threshold = max(self.min_rms, float(np.median(levels)) * self.start_ratio)
        return self.threshold

    def listen(self, stop=lambda: False):
        """한 문장을 녹음해 float32 배열로 돌려준다. stop()이 True면 None."""
        self._clear()
        self.preroll.clear()
        # 1) 소리가 날 때까지 기다림
        empty = 0
        while not stop():
            try:
                b = self.q.get(timeout=0.2)
            except queue.Empty:
                empty += 1                      # 정상이면 30 ms 마다 블록이 온다. 2초 동안 없으면 마이크가 빠진 것
                if empty >= 10:
                    raise MicLost('마이크 신호 없음')
                continue
            empty = 0
            if self._rms(b) > self.threshold:
                chunks = list(self.preroll) + [b]
                break
            self.preroll.append(b)
        else:
            return None
        # 2) 조용해질 때까지 녹음
        quiet = 0
        while len(chunks) < self.max_blocks and not stop():
            try:
                b = self.q.get(timeout=2.0)
            except queue.Empty:
                raise MicLost('마이크 신호 없음')
            chunks.append(b)
            quiet = quiet + 1 if self._rms(b) < self.threshold else 0
            if quiet >= self.silence_blocks:
                break
        return np.concatenate(chunks)

    def close(self):
        try:
            self.stream.stop()
            self.stream.close()
        except Exception:
            pass


def _preload_cuda_libs():
    """pip로 설치한 cuBLAS·cuDNN을 미리 불러 둔다 (LD_LIBRARY_PATH 설정 없이 GPU 사용)."""
    import ctypes
    import glob
    import os
    dirs = []
    for mod in ('nvidia.cublas.lib', 'nvidia.cudnn.lib'):
        try:
            m = __import__(mod, fromlist=['_'])
            dirs.append(os.path.dirname(m.__file__) if m.__file__ else list(m.__path__)[0])
        except ImportError:
            pass
    libs = [f for d in dirs for f in sorted(glob.glob(os.path.join(d, 'lib*.so*')))]
    # 서로 의존하는 순서가 있어서 될 때까지 몇 번 돌린다
    for _ in range(3):
        left = []
        for f in libs:
            try:
                ctypes.CDLL(f, mode=ctypes.RTLD_GLOBAL)
            except OSError:
                left.append(f)
        if not left:
            break
        libs = left


class Transcriber:
    def __init__(self, model='small', device='cpu', compute_type='',
                 language='ko', prompt=DEFAULT_PROMPT):
        if device == 'cuda':
            _preload_cuda_libs()
        if not compute_type:
            compute_type = 'float16' if device == 'cuda' else 'int8'
        self.model = WhisperModel(model, device=device, compute_type=compute_type)
        self.language = language
        self.prompt = prompt or None

    def __call__(self, audio):
        if audio is None or len(audio) < 0.3 * SR:
            return ''
        segments, _ = self.model.transcribe(
            audio, language=self.language, beam_size=1,
            initial_prompt=self.prompt, condition_on_previous_text=False,
            vad_filter=True)
        text = ''.join(s.text for s in segments).strip()
        if any(h in text for h in HALLUCINATIONS):
            return ''
        return text


def main():
    ap = argparse.ArgumentParser(description='한국어 STT 단독 테스트')
    ap.add_argument('--list', action='store_true', help='마이크 목록 보기')
    ap.add_argument('--mic', type=int, default=None, help='마이크 번호 (--list 참고)')
    ap.add_argument('--mic-name', default='', help='마이크 이름 일부 (예: MATA). 번호보다 우선')
    ap.add_argument('--model', default='small',
                    help='tiny / base / small / medium / large-v3-turbo')
    ap.add_argument('--device', default='cpu', help='cpu 또는 cuda (NVIDIA GPU)')
    ap.add_argument('--wake', action='store_true', help='호출어("핑키야")를 들은 명령만 출력')
    args = ap.parse_args()

    if args.list:
        print(sd.query_devices())
        return

    print(f'모델 불러오는 중: {args.model} (처음 한 번은 다운로드합니다)')
    stt = Transcriber(model=args.model, device=args.device)
    gate = WakeGate() if args.wake else None
    mic = find_mic(args.mic_name) if args.mic_name else args.mic
    if args.mic_name and mic is None:
        raise SystemExit(f'"{args.mic_name}" 가 들어간 입력 장치가 없습니다. --list 로 확인하세요')
    rec = Recorder(device=mic)
    print(f'마이크 샘플레이트: {rec.in_sr} Hz' + ('' if rec.in_sr == SR else f' → {SR} Hz로 변환'))
    print('주변 소음 측정 중... 1초간 조용히 해 주세요')
    print(f'시작 기준 RMS = {rec.calibrate():.4f}')
    print('말해 보세요. 끝내려면 Ctrl+C')
    try:
        while True:
            audio = rec.listen()
            t0 = time.time()
            text = stt(audio)
            dt = time.time() - t0
            head = f'[{len(audio) / SR:.1f}s 녹음, {dt:.1f}s 변환]'
            if gate is None or not text:
                print(f'{head} {text or "(인식 안 됨)"}')
                continue
            cmd = gate.feed(text)
            if cmd:
                print(f'{head} {text}  →  [명령] {cmd}')
            elif gate.armed:
                print(f'{head} {text}  →  (호출됨, {gate.window:.0f}초 안에 명령하세요)')
            else:
                print(f'{head} {text}  →  (호출어 없음, 무시)')
    except KeyboardInterrupt:
        pass
    finally:
        rec.close()


if __name__ == '__main__':
    main()
