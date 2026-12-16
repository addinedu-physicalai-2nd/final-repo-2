"""arm_server 소켓 클라이언트 + 음성 문장 → 팔 명령 규칙 (ROS 없음, 단위 테스트 가능)."""
import json
import re
import socket

# Whisper 가 자주 틀리게 쓰는 형태까지 포함. 띄어쓰기·문장부호를 지운 뒤 포함 여부로 본다.
SUPPORT_WORDS = ('받쳐줘', '받쳐', '바쳐줘', '받혀줘', '받처줘', '바처줘', '트레이줘')
DONE_WORDS = ('됐어', '됬어', '됐다', '됐어요', '돼써', '됐음', '다했어', '끝났어', '끝났다')
STOP_WORDS = ('멈춰', '멈처', '스톱', '정지')


def norm(text):
    return re.sub(r'[\s\.,!?~·]', '', text)


def to_arm_cmd(text):
    """'받쳐줘' → 'support', '됐어' → 'done', '멈춰' → 'stop', 그 밖 → None.
    멈춰가 같이 들리면 멈춰가 우선."""
    t = norm(text)
    if any(w in t for w in STOP_WORDS):
        return 'stop'
    if any(w in t for w in SUPPORT_WORDS):
        return 'support'
    if any(w in t for w in DONE_WORDS):
        return 'done'
    return None


def send(cmd, host='127.0.0.1', port=5577, timeout=1.0, **extra):
    """arm_server 에 명령 하나를 보내고 응답 dict 를 돌려준다. 서버가 없으면 ok=False.
    extra: run 명령의 seq / reverse / after 등"""
    try:
        with socket.create_connection((host, port), timeout=timeout) as s:
            s.sendall((json.dumps({'cmd': cmd, **extra}) + '\n').encode())
            buf = b''
            while not buf.endswith(b'\n'):
                chunk = s.recv(4096)
                if not chunk:
                    break
                buf += chunk
        return json.loads(buf.decode())
    except (OSError, ValueError) as e:
        return {'ok': False, 'state': 'offline', 'msg': f'arm_server 연결 실패: {e}'}
