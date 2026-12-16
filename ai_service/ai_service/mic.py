"""마이크 → 한 문장 녹음 → 한국어 받아쓰기 (faster-whisper). 받아 적은 문장은 텍스트 입력과 같은 길로 해석.

모바일 팀원 stt_core (JunYeoby/gongubot_mobile_robot, mobile_robot_voice) 의 녹음·받아쓰기를 그대로 가져옴
(같은 무선 마이크 MATA 를 이제 5090 에 꽂음):
  - 녹음: 시작 1초 주변 소음 → 그 3배보다 크면 시작, 0.8초 조용하면 끝, 최대 8초, 앞 0.3초도 붙임
  - 마이크가 16 kHz 를 못 열면 기본(48 kHz)으로 열고 16 kHz 로 바꿈
  - Whisper: language ko, beam 1, VAD, 인식 힌트(prompt), 조용할 때 지어내는 문장은 버림
  - 마이크는 이름 일부(mic_name)로 찾음 (USB 를 뺐다 꽂으면 번호가 바뀜). 없거나 빠지면 3초마다 다시 찾음
호출어: "핑키야" 만 말하고 멈춘 뒤 wake_window 초 안에 명령을 말해도 받음 (팀원 WakeGate 와 같은 동작)

필요: pip install -r requirements-voice.txt, sudo apt install libportaudio2
"""
import collections
import queue
import time

SR = 16000          # Whisper 입력 샘플레이트
BLOCK = 480         # 30 ms

# 명령에 나올 단어를 미리 알려 주면 인식이 좋아짐 (팀원 힌트 + 부품·작업장)
DEFAULT_PROMPT = ('핑키야, 부품 세 개 작업장으로 갖다줘. 부품 두 개 가져와. 이리 와. 작업장으로 와. 제자리로 가. '
                  '멈춰. 받쳐줘. 됐어. 드라이버 가져와줘. 스패너 가져와줘. 망치 가져와줘. 도끼 가져와줘. '
                  '드라이버 받아줘. 1번 칸에 넣어줘.')

# 조용할 때 Whisper 가 지어내는 대표 문장들
HALLUCINATIONS = ('시청해주셔서', '구독', '좋아요', 'MBC 뉴스', '자막')


class MicLost(RuntimeError):
    """마이크에서 소리 블록이 안 들어옴 (빠졌거나 꺼짐)."""


def _sd():
    import sounddevice as sd
    return sd


def refresh_devices():
    """PortAudio 장치 목록을 새로 읽음 (USB 마이크를 나중에 꽂았을 때)."""
    sd = _sd()
    try:
        sd._terminate()
        sd._initialize()
    except Exception:
        pass


def list_mics():
    return str(_sd().query_devices())


def find_mic(name):
    """이름에 name 이 들어간 첫 입력 장치 번호. 없으면 None."""
    for i, d in enumerate(_sd().query_devices()):
        if d['max_input_channels'] > 0 and name.lower() in d['name'].lower():
            return i
    return None


class Recorder:
    """소리가 나면 녹음을 시작하고, 조용해지면 끝냄."""

    def __init__(self, device=None, start_ratio=3.0, min_rms=0.01,
                 silence_sec=0.8, max_sec=8.0, preroll_sec=0.3):
        import numpy as np
        sd = _sd()
        self.np = np
        self.start_ratio = start_ratio
        self.min_rms = min_rms
        self.silence_blocks = int(silence_sec * SR / BLOCK)
        self.max_blocks = int(max_sec * SR / BLOCK)
        self.preroll = collections.deque(maxlen=int(preroll_sec * SR / BLOCK))
        self.threshold = min_rms
        self.q = queue.Queue()
        try:                                       # USB 마이크는 16 kHz 를 못 열 수 있음 → 기본으로 열고 바꿈
            sd.check_input_settings(device=device, channels=1, samplerate=SR)
            self.in_sr = SR
        except Exception:
            self.in_sr = int(sd.query_devices(device, 'input')['default_samplerate'])
        in_block = int(round(BLOCK * self.in_sr / SR))
        self._x_in = np.linspace(0.0, 1.0, in_block, endpoint=False)
        self._x_out = np.linspace(0.0, 1.0, BLOCK, endpoint=False)
        self.stream = sd.InputStream(samplerate=self.in_sr, channels=1, dtype='float32',
                                     blocksize=in_block, device=device, callback=self._cb)
        self.stream.start()

    def _cb(self, indata, frames, t, status):
        x = indata[:, 0]
        if self.in_sr != SR:
            x = self.np.interp(self._x_out, self._x_in, x).astype(self.np.float32)
        self.q.put(x.copy())

    def _clear(self):
        while not self.q.empty():
            self.q.get_nowait()

    def _rms(self, x):
        return float(self.np.sqrt(self.np.mean(x * x)))

    def calibrate(self, sec=1.0):
        """주변 소음을 재서 시작 기준을 정함. 이때는 말하지 않음."""
        self._clear()
        n = int(sec * SR / BLOCK)
        levels = [self._rms(self.q.get(timeout=2.0)) for _ in range(n)]
        self.threshold = max(self.min_rms, float(self.np.median(levels)) * self.start_ratio)
        return self.threshold

    def listen(self, stop=lambda: False):
        """한 문장을 녹음해 float32 배열로. stop() 이 True 면 None."""
        self._clear()
        self.preroll.clear()
        empty = 0
        while not stop():                          # 1) 소리가 날 때까지
            try:
                b = self.q.get(timeout=0.2)
            except queue.Empty:
                empty += 1                         # 30 ms 마다 블록이 와야 함. 2초 동안 없으면 마이크가 빠진 것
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
        quiet = 0
        while len(chunks) < self.max_blocks and not stop():   # 2) 조용해질 때까지
            try:
                b = self.q.get(timeout=2.0)
            except queue.Empty:
                raise MicLost('마이크 신호 없음')
            chunks.append(b)
            quiet = quiet + 1 if self._rms(b) < self.threshold else 0
            if quiet >= self.silence_blocks:
                break
        return self.np.concatenate(chunks)

    def close(self):
        try:
            self.stream.stop()
            self.stream.close()
        except Exception:
            pass


def _preload_cuda_libs():
    """pip 로 설치한 cuBLAS·cuDNN 을 미리 불러 둠 (LD_LIBRARY_PATH 설정 없이 GPU 사용)."""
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
    for _ in range(3):                             # 서로 의존하는 순서가 있어서 될 때까지 몇 번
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
    def __init__(self, model='large-v3-turbo', device='cuda', compute_type='', language='ko', prompt=DEFAULT_PROMPT):
        from faster_whisper import WhisperModel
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
        segments, _ = self.model.transcribe(audio, language=self.language, beam_size=1, initial_prompt=self.prompt,
                                            condition_on_previous_text=False, vad_filter=True)
        text = ''.join(s.text for s in segments).strip()
        if any(h in text for h in HALLUCINATIONS):
            return ''
        return text


class WakeWindow:
    """'핑키야' 만 말하고 멈추면 window 초 동안 다음 말을 명령으로 받음 → 호출어를 붙여서 넘김.

    호출어가 붙은 문장은 그대로 (해석기가 호출어로 로봇을 정함). 호출어 없는 말은 창이 열려 있을 때만.
    """

    def __init__(self, split_wake, table, window=5.0, clock=time.monotonic):
        self.split_wake = split_wake
        self.table = table
        self.window = window
        self.clock = clock
        self.until = 0.0
        self.word = ''

    @property
    def armed(self):
        return self.clock() < self.until

    def feed(self, text):
        """보낼 문장 (호출어 포함) 또는 None"""
        mod, rest = self.split_wake(text, self.table)
        if mod is not None:
            if rest.strip():
                self.until = 0.0
                return text
            self.word = self.table[mod][0]         # 호출어만 → 창 열기
            self.until = self.clock() + self.window
            return None
        if self.armed and text.strip():
            self.until = 0.0
            return f'{self.word}, {text}'
        return text                                # 호출어 없는 말 → 해석기가 '호출어 없음' 으로 버림 (화면에 보이게)


def run(handle, cfg, log=print, stop=lambda: False):
    """마이크에서 문장을 받아 handle(text) 로 넘기는 반복. 마이크가 없거나 빠지면 3초마다 다시 찾음."""
    from .wake import split_wake
    log(f'Whisper {cfg["stt_model"]} ({cfg["stt_device"]}) 불러오는 중… (처음 한 번은 다운로드)')
    stt = Transcriber(cfg['stt_model'], cfg['stt_device'], prompt=cfg.get('stt_prompt') or DEFAULT_PROMPT)
    gate = WakeWindow(split_wake, cfg['wake_words'], cfg.get('wake_window', 5.0))
    name = cfg.get('mic_name') or ''
    rec, last_warn = None, None

    def warn(m):
        nonlocal last_warn
        if m != last_warn:
            log(m)
            last_warn = m

    try:
        while not stop():
            if rec is None:
                refresh_devices()
                dev = find_mic(name) if name else None
                if name and dev is None:
                    warn(f'마이크 "{name}" 찾는 중… (수신기 꽂혀 있는지, 전원 확인. 목록: --list-mics)')
                    time.sleep(3)
                    continue
                try:
                    rec = Recorder(device=dev, start_ratio=cfg.get('start_ratio', 3.0),
                                   silence_sec=cfg.get('silence_sec', 0.8), max_sec=cfg.get('max_sec', 8.0))
                    log('주변 소음 재는 중… 1초 조용히')
                    th = rec.calibrate()
                except Exception as e:
                    warn(f'마이크 {dev} 를 열 수 없음: {e}')
                    if rec is not None:
                        rec.close()
                    rec = None
                    time.sleep(3)
                    continue
                last_warn = None
                log(f'마이크 {dev} ({rec.in_sr} Hz) 연결, 시작 기준 RMS {th:.4f}. 말하세요 ("핑키야, …"), 끝: Ctrl+C')
            try:
                audio = rec.listen(stop)
            except MicLost as e:
                warn(f'{e} → 다시 찾음')
                rec.close()
                rec = None
                continue
            if audio is None:
                continue
            t0 = time.monotonic()
            text = stt(audio)
            head = f'[{len(audio) / SR:.1f}s 녹음, {time.monotonic() - t0:.1f}s 받아쓰기]'
            if not text:
                log(f'{head} (인식 안 됨)')
                continue
            out = gate.feed(text)
            if out is None:
                log(f'{head} {text}  → 호출됨, {gate.window:.0f}초 안에 명령')
                continue
            log(f'{head} {text}')
            handle(out)
    finally:
        if rec is not None:
            rec.close()
