"""main_service 로 보내기: HTTP POST JSON (ai_service 는 ROS 를 안 씀, main_service 에만 보냄)"""
import json
import urllib.error
import urllib.request


class MainServiceClient:
    def __init__(self, url='http://localhost:8090/voice_intent', timeout=1.0):
        self.url = url
        self.timeout = timeout

    def send(self, intent):
        """→ (성공, 설명). main_service 가 꺼져 있어도 ai_service 는 계속 돎"""
        req = urllib.request.Request(self.url, data=json.dumps(intent, ensure_ascii=False).encode(),
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return 200 <= r.status < 300, f'HTTP {r.status}'
        except urllib.error.HTTPError as e:
            return False, f'HTTP {e.code}'
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            return False, f'연결 실패: {getattr(e, "reason", e)}'
