"""주기적으로 나오는 숫자(당김 대기 값, 그리퍼 온도 등)는 터미널·ROS 로그가 아니라 날짜별 파일로 (2026-12-02).

  ~/robot_logs/YYYYMMDD/<이름>.log      한 줄: 시각 + 내용
문제를 볼 때만 열어 본다:  tail -f ~/robot_logs/$(date +%Y%m%d)/mission.log
"""
import logging
import os
import time

ROOT = os.path.expanduser('~/robot_logs')


def diag_logger(name, root=ROOT):
    log = logging.getLogger(f'diag.{name}')
    if not log.handlers:
        d = os.path.join(root, time.strftime('%Y%m%d'))
        os.makedirs(d, exist_ok=True)
        h = logging.FileHandler(os.path.join(d, f'{name}.log'), encoding='utf-8')
        h.setFormatter(logging.Formatter('%(asctime)s.%(msecs)03d %(message)s', '%H:%M:%S'))
        log.addHandler(h)
        log.setLevel(logging.INFO)
        log.propagate = False          # 터미널로 새지 않게
    return log
