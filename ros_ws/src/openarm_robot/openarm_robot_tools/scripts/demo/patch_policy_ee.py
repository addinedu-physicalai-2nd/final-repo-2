#!/usr/bin/env python3
"""policy_node.py 에 ee_shift(손끝 보정) 연결을 넣는 패치. 이미 들어가 있으면 아무것도 안 함."""
import sys
f = sys.argv[1]
s = open(f).read()
def stop_patch():
    global s
    if 'end_tol_loose' in s:
        print('자동 정지 보완: 이미 패치됨'); return
    o1 = """        self.grip_hold = P('grip_hold_s', 1.0)
"""
    n1 = """        self.grip_hold = P('grip_hold_s', 1.0)
        # 보완: 잡은 채(grip_hold+1s) 팔이 멈췄고 끝 자세에서 end_tol_loose 안이면 정지 (손끝 보정으로 끝 자세가 조금 달라질 때)
        self.end_tol_loose = np.radians(P('end_tol_loose_deg', 25.0))
        self.still_rad2 = P('still_rad_loose', 0.03)
        self.still_s2 = P('still_s_loose', 1.5)
"""
    o2 = """                    if (now - t_start > self.min_run and grip_since and now - grip_since >= self.grip_hold
                            and err < self.end_tol):
                        msg = f'{end_name} 도착 + 잡기 유지 (오차 {np.degrees(err):.1f}°, finger={f:.4f})'
                        break
"""
    n2 = o2 + """                    hist.append((now, qn, f))
                    hist = [h for h in hist if h[0] > now - self.still_s2]
                    if (now - t_start > self.min_run and grip_since and now - grip_since >= self.grip_hold + 1.0
                            and err < self.end_tol_loose and len(hist) >= 10):
                        mv = float(np.max(np.ptp(np.array([h[1] for h in hist]), axis=0)))
                        if mv < self.still_rad2:
                            msg = (f'잡은 채 멈춤 (끝 자세까지 {np.degrees(err):.1f}° < {np.degrees(self.end_tol_loose):.0f}°, '
                                   f'움직임 {np.degrees(mv):.1f}°, finger={f:.4f})')
                            break
"""
    for o_, n_ in ((o1, n1), (o2, n2)):
        if s.count(o_) != 1:
            sys.exit(f'자동 정지 보완 패치 실패: 찾는 코드가 {s.count(o_)}개 — {o_[:60]!r}')
        s = s.replace(o_, n_)
    print('자동 정지 보완 패치 완료')

if 'ee_dx_cm' in s:
    print('ee 연결: 이미 패치됨')
    stop_patch()
    open(f, 'w').write(s)
    sys.exit(0)
def r(o, n):
    global s
    if s.count(o) != 1:
        sys.exit(f'패치 실패: 찾는 코드가 {s.count(o)}개 — {o[:60]!r}')
    s = s.replace(o, n)
r("""        self.sf_cmd = P('safety_filter_cmd', 'ros2 launch openarm_safety safety_filter.launch.py')
""", """        self.sf_cmd = P('safety_filter_cmd', 'ros2 launch openarm_safety safety_filter.launch.py')
        # 손끝 보정 (ee_shift.py): 실행마다 다시 읽음 → ros2 param set /policy_node ee_dx_cm 1.5
        for k in ('ee_dx_cm', 'ee_dy_cm', 'ee_dz_cm'):
            P(k, 0.0)
        P('ee_x_on', -1.0)
        P('ee_x_full', -1.0)
        P('ee_shift_script', '~/dev_ws/edu_openarm/ee_shift.py')
""")
r("""            self._kill(sf)
""", """            self._kill(sf)
            self._kill(ee)
""")
r("""        sf = p = None
""", """        sf = p = ee = None
""")
r("""            if self.own_sf:
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {self.sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
""", """            gp = lambda k: self.get_parameter(k).value  # noqa: E731
            d = [gp('ee_dx_cm'), gp('ee_dy_cm'), gp('ee_dz_cm')]
            use_ee = any(abs(v) > 1e-6 for v in d) and self.own_sf
            sf_cmd = self.sf_cmd
            if use_ee:
                # 정책 → /safety_filter/command → ee_shift → /ee_shift/out → safety_filter(구독 토픽만 바꿔서 직접 실행)
                sf_cmd = ('ros2 run openarm_safety safety_filter --ros-args --params-file '
                          '"$(ros2 pkg prefix openarm_safety)/share/openarm_safety/config/safety_filter.yaml" '
                          '-r /safety_filter/command:=/ee_shift/out')
                xo, xf = gp('ee_x_on'), gp('ee_x_full')
                ee_cmd = (f'/usr/bin/python3 "{os.path.expanduser(gp("ee_shift_script"))}" --in-topic /safety_filter/command '
                          f'--out-topic /ee_shift/out --dx {d[0]} --dy {d[1]} --dz {d[2]} --tool "{g.tool}"'
                          + (f' --x-on {xo}' if xo > 0 else '') + (f' --x-full {xf}' if xf > 0 else ''))
                self.get_logger().info(f'손끝 보정 켬: {d} cm — {ee_cmd}')
                ee = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec env PYTHONUNBUFFERED=1 {ee_cmd}'],
                                      start_new_session=True)
            if self.own_sf:
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
            if use_ee and ee.poll() is not None:
                self.get_logger().error('ee_shift 가 바로 꺼짐 (위 로그 확인) → 보정 없이 원래 safety_filter 로 진행')
                self._kill(sf)
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {self.sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
""")
stop_patch()
open(f, 'w').write(s)
print('패치 완료:', f)
