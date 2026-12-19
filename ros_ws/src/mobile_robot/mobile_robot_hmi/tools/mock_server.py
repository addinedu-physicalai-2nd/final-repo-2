#!/usr/bin/env python3
"""현장 화면 혼자 보기 (ROS·로봇 없이, 오프라인 도구). 진짜 지도·자리(areas.yaml)에 가짜 상태를 얹어 web/index.html 을 띄움.

  python3 tools/mock_server.py [--port 8090] [--scene idle|moving|door|error]
  → 브라우저 http://localhost:8090
명령 버튼은 받기만 하고 (로그에 남김) 로봇에 보내지 않음. 화면 모양을 고칠 때 씀.
"""
import argparse
import json
import math
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
NAV = os.path.join(PKG, '..', 'mobile_robot_navigation')
WORD = {'workspace': '작업장', 'assembly': '조립대', 'openarm': '오픈암', 'home': '오픈암 칸'}


def map_json():
    m = yaml.safe_load(open(os.path.join(NAV, 'maps', 'map_1217_clean.yaml')))
    a = yaml.safe_load(open(os.path.join(NAV, 'config', 'areas.yaml')))
    pres = {v['pre'] for v in a['nodes'].values() if isinstance(v, dict) and v.get('pre')}
    places = []
    for n, v in a['nodes'].items():
        if 'x' not in v:
            continue
        kind = 'via' if 'yaw' not in v else 'pre' if n in pres else 'start' if v.get('goal') is False else 'dock' if v.get('dock') else 'goal'
        places.append({'name': n, 'word': WORD.get(n, n), 'x': v['x'], 'y': v['y'], 'yaw': v.get('yaw'), 'kind': kind})
    routes = [{'key': k, 'via': list(v)} for k, v in (a.get('routes') or {}).items()]
    return {'resolution': m['resolution'], 'origin': m['origin'][:2], 'places': places, 'routes': routes,
            'doors': a.get('doors') or []}


def state(scene, log):
    p = lambda lv, t: {'level': lv, 'text': t}
    now = time.time()
    s = {
        'pills': {'link': p('ok', 'link 연결'), 'nav': p('ok', 'Nav2 켜짐'), 'dock': p('ok', '칸 밖'),
                  'arm': p('ok', '팔 제자리'), 'pose': p('ok', '위치 있음')},
        'alarms': [],
        'module': {'state': 0, 'word': '대기', 'task_id': '', 'message': '', 'queue': 0},
        'task': {'task_id': '', 'state': None, 'word': '', 'stage': '', 'message': '', 'flow': [], 'type': '', 'area': '',
                 'title': '', 'from': ''},
        'inside': {'mission': 'IDLE', 'mission_word': '대기', 'arm': 'idle', 'arm_word': '제자리', 'follow': 'IDLE'},
        'pose': {'x': 0.43, 'y': -0.12, 'yaw': -1.64, 'age': 0.2},
        'camera': {'on': False},
        'can': {'go_area': True, 'mission': True, 'confirm': True, 'cancel': False},
        'log': log, 'tools': ['driver', 'hammer', 'axe', 'wrench'],
        'deck': {'slots': ['', ''], 'known': True, 'tray': 'on', 'tray_word': '있음'},
    }
    if scene == 'take':                                   # 12-19: 오픈암 트레이에서 받기 (들고 기다림)
        s['pose'] = {'x': 2.62, 'y': -4.86, 'yaw': 3.14, 'age': 0.2}
        s['pills']['dock'] = p('ok', '도킹 오픈암')
        s['module'] = {'state': 2, 'word': '기다리는 중', 'task_id': 'c1219-5', 'message': '트레이에서 공구를 받아 들고 기다림 (트레이 치우면 confirm)', 'queue': 0}
        flow = [('받음', 2, 1), ('확인', 2, 1), ('집기', 2, 30), ('공구 들고 트레이 치우길 기다림', 1, 12), ('칸에 넣기', 0, -1)]
        s['task'] = {'task_id': 'c1219-5', 'state': 1, 'word': '하는 중', 'stage': '공구 들고 트레이 치우길 기다림', 'message': 'WAIT_CLEAR',
                     'flow': [{'name': n, 'status': st, 'secs': sc, 'seen': sc >= 0} for n, st, sc in flow],
                     'type': 'take_from_tray', 'area': '', 'title': '망치 트레이에서 받기', 'from': '서버'}
        s['deck'] = {'slots': ['', ''], 'known': True, 'tray': 'on', 'tray_word': '있음'}
    if scene == 'done':
        s['pose'] = {'x': 2.62, 'y': -4.86, 'yaw': 3.14, 'age': 0.2}
        s['deck'] = {'slots': ['hammer', ''], 'known': True, 'tray': 'held', 'tray_word': '팔이 들고 있음'}
    if scene in ('moving', 'door'):
        k = (now % 30) / 30
        if scene == 'moving':
            x, y, yaw = -2.08, -0.11 - 7.7 * k, -math.pi / 2
            stage, msg = '이동', '지금 → door1 → door3 → door4 → workspace'
        else:
            x, y, yaw = -2.0 + 2.6 * k, -7.82 - 0.13 * k, -0.05
            stage, msg = '이동', 'door3 → door4 문 통과 (여유 4 cm, 가장 좁은 곳 -1.28, -7.86)'
        s['pose'] = {'x': x, 'y': y, 'yaw': yaw, 'age': 0.2}
        s['module'] = {'state': 1, 'word': '작업 중', 'task_id': 'hmi-224512-3', 'message': '자리 이동 ' + stage, 'queue': 1}
        el = int(now % 30)
        s['task'] = {'task_id': 'hmi-224512-3', 'state': 1, 'word': '하는 중', 'stage': stage, 'message': msg,
                     'type': 'go_area', 'area': 'workspace', 'title': '작업장으로 이동', 'from': '서버',
                     'flow': [{'name': '받음', 'status': 2, 'secs': 0.4, 'seen': True},
                              {'name': '빠지기', 'status': 2, 'secs': -1, 'seen': False},
                              {'name': '경로', 'status': 2, 'secs': 1.2, 'seen': True},
                              {'name': '이동', 'status': 1, 'secs': 40 + el, 'seen': True},
                              {'name': '도착', 'status': 0, 'secs': -1, 'seen': False}]}
        s['can'] = {'go_area': False, 'mission': False, 'confirm': True, 'cancel': True}
    if scene == 'fetch':
        el = int(now % 20)
        s['module'] = {'state': 1, 'word': '작업 중', 'task_id': 'T1-fetch-2', 'message': '거리 맞추기', 'queue': 1}
        s['task'] = {'task_id': 'T1-fetch-2', 'state': 1, 'word': '하는 중', 'stage': '거리 맞추기', 'message': '손까지 32 cm',
                     'type': 'fetch_tool', 'area': '', 'title': '도끼 가져다주기', 'from': '서버',
                     'flow': [{'name': '받음', 'status': 2, 'secs': 0.2, 'seen': True},
                              {'name': '집기', 'status': 2, 'secs': 9.5, 'seen': True},
                              {'name': '손 찾기', 'status': 2, 'secs': 3.1, 'seen': True},
                              {'name': '거리 맞추기', 'status': 1, 'secs': 4 + el, 'seen': True}] +
                             [{'name': n, 'status': 0, 'secs': -1, 'seen': False} for n in ['건네기', '가져가길 기다림', '놓기', '몸 되돌리기']]}
        s['inside'] = {'mission': 'FIT_DIST', 'mission_word': '거리 맞추기', 'arm': 'moving', 'arm_word': '움직이는 중', 'follow': 'APPROACH'}
        s['pills']['arm'] = p('busy', '팔 움직이는 중')
        s['pose'] = {'x': 0.85, 'y': -8.7, 'yaw': -1.1, 'age': 0.2}
        s['can'] = {'go_area': False, 'mission': False, 'confirm': True, 'cancel': True}
    if scene == 'error':
        s['pills']['dock'] = p('bad', '도킹 상태 모름')
        s['pills']['arm'] = p('bad', '팔 오류')
        s['alarms'] = [p('bad', '도킹 상태 모름 → 로봇을 칸 밖으로 옮긴 뒤 상태 초기화 (echo undocked > ~/.ros/mobile_dock_state)'),
                       p('bad', "팔 오류: 팔 주변 확인 후 '팔 제자리'")]
        s['module'] = {'state': 3, 'word': '오류', 'task_id': '', 'message': '팔 오류 (팔 주변 확인 후 제자리로)', 'queue': 0}
        s['task'] = {'task_id': 'hmi-224001-1', 'state': 3, 'word': '실패', 'stage': '도킹', 'message': '도킹 실패 (종료 코드 1)',
                     'type': 'go_area', 'area': 'openarm', 'title': '오픈암으로 이동', 'from': '화면',
                     'flow': [{'name': n, 'status': 2, 'secs': t, 'seen': True} for n, t in
                              [('받음', 0.3), ('빠지기', 6.0), ('경로', 1.1), ('이동', 52.0), ('도착', 1.0)]] +
                             [{'name': '도킹', 'status': 3, 'secs': 31.0, 'seen': True}]}
        s['pose'] = {'x': 2.36, 'y': -0.93, 'yaw': -1.54, 'age': 0.3}
        s['can'] = {'go_area': False, 'mission': False, 'confirm': True, 'cancel': False}
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--scene', default='moving', choices=['idle', 'moving', 'door', 'error', 'fetch', 'take', 'done'])
    a = ap.parse_args()
    t0 = time.time()
    log = [{'t': t0 - 5, 'kind': 'say', 'text': '망치를 1번 칸에 넣었어요.'},
           {'t': t0 - 6, 'kind': 'good', 'text': '망치 트레이에서 받기 성공'},
           {'t': t0 - 50, 'kind': 'task', 'text': '망치 트레이에서 받기 시작'},
           {'t': t0 - 70, 'kind': 'bad', 'text': '사람에게 가기 실패: /person/select 없음'},
           {'t': t0 - 90, 'kind': 'warn', 'text': '팔 USB 확인'},
           {'t': t0 - 120, 'kind': 'good', 'text': '오픈암으로 이동 성공'}]
    pgm = open(os.path.join(NAV, 'maps', 'map_1217_clean.pgm'), 'rb').read()
    html_path = os.path.join(PKG, 'web', 'index.html')

    class H(BaseHTTPRequestHandler):
        def _send(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                self._send(open(html_path, 'rb').read(), 'text/html; charset=utf-8')
            elif self.path.startswith('/api/state'):
                self._send(json.dumps(state(a.scene, log), ensure_ascii=False).encode(), 'application/json')
            elif self.path.startswith('/api/map'):
                self._send(json.dumps(map_json(), ensure_ascii=False).encode(), 'application/json')
            elif self.path.startswith('/map.pgm'):
                self._send(pgm, 'image/x-portable-graymap')
            else:
                self._send(b'', 'text/plain', 404)

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or b'{}')
            log.insert(0, {'t': time.time(), 'kind': 'cmd', 'text': '화면 명령 (가짜 서버, 보내지 않음) ' + json.dumps(body, ensure_ascii=False)})
            self._send(json.dumps({'ok': True, 'task_id': 'mock-%d' % len(log)}).encode(), 'application/json')

        def log_message(self, *args):
            pass

    print(f'현장 화면 (가짜 상태 {a.scene}): http://localhost:{a.port}')
    ThreadingHTTPServer(('0.0.0.0', a.port), H).serve_forever()


if __name__ == '__main__':
    main()
