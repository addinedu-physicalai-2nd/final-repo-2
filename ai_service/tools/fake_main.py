"""가짜 main_service: ai_service 가 보낸 VoiceIntent 를 받아 출력만 (main_service 가 생기기 전 시험용)

  python tools/fake_main.py [--port 8090]
"""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class H(BaseHTTPRequestHandler):
    def do_POST(self):
        body = self.rfile.read(int(self.headers.get('Content-Length', 0)))
        try:
            m = json.loads(body.decode())
            keep = {k: v for k, v in m.items() if v not in ('', -1, 0) or k == 'action'}
            print(f'{self.path} ← {json.dumps(keep, ensure_ascii=False)}', flush=True)
            self.send_response(200)
        except ValueError:
            self.send_response(400)
        self.end_headers()

    def log_message(self, *a):
        pass


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8090)
    a = ap.parse_args()
    print(f'가짜 main_service :{a.port}', flush=True)
    ThreadingHTTPServer(('0.0.0.0', a.port), H).serve_forever()
