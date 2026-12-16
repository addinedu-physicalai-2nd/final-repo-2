"""조립대 도킹 (12-15 D104): 가르친 중간점으로 — 테이블 밖에서 줄에 다 맞추고, 테이블 아래에선 거의 직진만.
D103 까지: 중간점이 없어서 끝(테이블 아래)에서 옆을 고치려 몸을 틂 → 테이블에 비빔·마커가 화면에서 빠짐.
→ 예전 팀 프로젝트(ros-repo-2) 방식: 가르치기(dock_teach)가 최종에서 곧게 후진하며 정한 중간점·시작점을 씀.

  ros2 run mobile_robot_docking dock_assembly                                  # 시작점 근처(천장 마커가 보이는 곳)에서
  ros2 run mobile_robot_docking dock_assembly --ros-args -p repeat:=10         # 10번 반복 측정 (판마다 시작점으로 곧게 빠졌다 다시)
  ros2 run mobile_robot_docking dock_assembly --ros-args -p skip_align:=true   # 천장 정렬 건너뛰기 (이미 시작점)

순서: 1 천장 id0 으로 시작점 (docking_server, 대략 ±3 cm)
      2 곧게 중간점까지 (가르칠 때 시작점→중간점 거리)
      3 중간점에서 멈춰 id10 15장 → 줄(최종 자세) 계산 → 옆 5 mm·방향 0.5°·앞뒤 1 cm 안이 될 때까지 테이블 밖에서 고침
        (옆은 줄 따라 20 cm 빠졌다 다시 오며 — 제자리 90° 돌기 없음)
      4 줄 따라 거의 직진으로 최종 (최대 3° 기울임, 새 id10 사진으로 목표를 조금씩)
      5 멈춰 id10 15장으로 확인 → 옆 > 1 cm 면 중간점으로 곧게 빠졌다 3부터 다시 (최대 3번), 작은 방향·앞뒤만 마무리
결과는 판마다 ~/dock_logs/dock_assembly.jsonl 한 줄 (앞뒤·옆·각도, 중간점에서 처음 어긋남, 다시 들어간 횟수, 시간).
'가르친 자리에서' 값은 로봇 카메라로 잰 것 (가르칠 때와 같은 그림인지). 카메라 쐐기·테이블이 움직이면 못 잡음 → 처음엔 바닥 테이프+자로 같이 확인.
"""
import json
import math
import os
import time

import numpy as np

from mobile_robot_docking import dock_core as dc
from mobile_robot_docking.dock_base import DockBase, log, snaps_dir, spin_and_run


def load_teach(path, station):
    """가르치기 기록: path → ~/dock_snaps → 설치된 data/ 순서."""
    cands = [path] if path else []
    cands.append(os.path.join(snaps_dir(), f'dock_teach_{station}.json'))
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory('mobile_robot_docking'), 'data', f'dock_teach_{station}.json'))
    except Exception:                                    # noqa: BLE001
        pass
    for c in cands:
        c = os.path.expanduser(c)
        if os.path.exists(c):
            return json.load(open(c)), c
    raise RuntimeError('가르치기 기록 없음 → 먼저 ros2 run mobile_robot_docking dock_teach')


class DockAssembly(DockBase):
    def __init__(self):
        super().__init__('dock_assembly')
        p = self.declare_parameter
        self.station = p('station', 'assembly').value
        self.teach, self.teach_path = load_teach(p('teach_file', '').value, self.station)
        self.final_rec, self.mid_rec = self.teach['final'], self.teach['mid']
        self.s_mid, self.s_start = float(self.teach['s_mid']), float(self.teach['s_start'])
        self.tol_xy = p('tol_xy', 0.01).value
        self.tol_yaw = math.radians(p('tol_yaw_deg', 1.0).value)
        self.mid_tol_lat = p('mid_tol_lat', 0.005).value
        self.side_back = p('side_back', 0.20).value
        self.entry_steer = p('entry_steer_deg', 3.0).value
        self.skip_align = p('skip_align', False).value
        self.repeat = int(p('repeat', 1).value)
        self.log_file = os.path.expanduser(p('log_file', '~/dock_logs/dock_assembly.jsonl').value)
        tc = self.teach.get('cam')
        if tc:                                   # 가르칠 때와 같은 카메라 값으로 비교 (dock_make_config 가 기울기를 다시 계산해도 그대로)
            self.cam = (float(tc['x']), 0.0, float(tc['z']))
            self.cam_pitch = float(tc['pitch_deg'])
            self.cam_q = dc.camera_quat(self.cam_pitch)

    # ---------- 단계 ----------
    def to_mid(self, final, cur_final_dist=None):
        """줄(final)을 따라 중간점(최종에서 s_mid)까지 곧게, 앞이든 뒤든."""
        remain = dc.lane_offset(self.odom_se2(), final)[0] if cur_final_dist is None else cur_final_dist
        if abs(remain - self.s_mid) > 0.002:
            self.drive_lane(final, forward=remain > self.s_mid, stop_at=self.s_mid)

    def settle_mid(self, info):
        """중간점에서: 재기 → 옆·방향·앞뒤를 테이블 밖에서 고침 (최대 4번). 반환 줄(최종 자세) 또는 None."""
        for k in range(1, 5):
            m = self.measure('table', frames=15)
            if m is None:
                log('⚠️', '중간점에서 id10 이 안 보임')
                return None
            pose = self.odom_se2()
            mid_goal = dc.goal_from_marker(pose, m, self.mid_rec, self.cam, self.cam_q)
            final = dc.final_from_mid(mid_goal, self.s_mid)
            kind, remain, lat, dth = dc.mid_check(pose, mid_goal, tol_lat=self.mid_tol_lat)
            if 'mid_first' not in info:
                info['mid_first'] = {'along_mm': -remain * 1000, 'lat_mm': lat * 1000, 'yaw_deg': math.degrees(dth)}
            log('📏', f'3/5 중간점 재기 ({k}): 앞뒤 {-remain * 100:+.1f} cm, 옆 {lat * 1000:+.1f} mm, 방향 {math.degrees(dth):+.2f}°'
                + ('' if kind == 'ok' else f' → {dict(side="옆: 줄 따라 빠졌다 다시", turn="방향만", along="앞뒤만")[kind]}'))
            if kind == 'ok':
                return final
            info['mid_fixes'] = info.get('mid_fixes', 0) + 1
            if kind == 'side':
                self.drive_lane(final, forward=False, stop_at=self.s_mid + self.side_back)
                self.drive_lane(final, forward=True, stop_at=self.s_mid)
            elif kind == 'turn':
                self.turn_to(final[2])
            else:
                self.to_mid(final)
        _, _, lat, _ = dc.mid_check(self.odom_se2(), dc.final_from_mid(final, -self.s_mid))
        if abs(lat) <= 2 * self.mid_tol_lat:
            log('⚠️', f'중간점이 4번에도 딱 안 맞음 (옆 {lat * 1000:+.1f} mm) → 그대로 들어감')
            return final
        return None

    def run_once(self, n):
        info = {'run': n}
        t0 = time.time()
        if not self.skip_align or n > 1:
            log('🧭', '1/5 천장 마커로 시작점 정렬 (대략)')
            ok, code = self.dock_server('assembly_align', 'ceiling')
            if not ok:
                info['why'] = f'천장 정렬 실패 (error {code})'
                log('⚠️', info['why'] + ': 천장 마커가 보이는지')
                return False, info
        d = self.s_start - self.s_mid
        log('➡️', f'2/5 곧게 중간점까지 {d * 100:.0f} cm')
        p = self.odom_se2()
        self.drive_lane(dc.se2_compose(p, dc.se2(d, 0, 0)), forward=True, stop_at=0.0)
        if self.fresh('table', age=0.5) is None:
            log('🔎', 'id10 이 아직 안 보임 → 15 cm 까지 천천히 더')
            gate = dc.ForwardGate(5, 0.15)
            p0 = self.odom_se2()
            while True:
                pp = self.odom_se2()
                st = gate.update(time.time(), self.last_t('table'), math.hypot(pp[0] - p0[0], pp[1] - p0[1]))
                if st != 'go':
                    break
                self.send(0.02, 0.0)
                time.sleep(0.02)
            self.stop_wheels()
            if st != 'found':
                info['why'] = '중간점 근처에서 id10 이 안 잡힘'
                log('⚠️', info['why'])
                return False, info

        final = None
        for entry in range(1, 4):
            info['entries'] = entry
            final = self.settle_mid(info)
            if final is None:
                info['why'] = '중간점에서 줄을 못 맞춤'
                log('⚠️', info['why'])
                return False, info
            log('🎯', f'4/5 줄 따라 거의 직진으로 {self.s_mid * 100:.0f} cm (최대 {self.entry_steer:.0f}° 기울임)')
            final = self.drive_lane(final, forward=True, stop_at=0.0, steer_deg=self.entry_steer, live=self.final_rec)
            m = self.measure('table', frames=15)
            if m is None:
                info['why'] = '최종에서 id10 이 안 보임'
                log('⚠️', info['why'])
                return False, info
            fin = dc.goal_from_marker(self.odom_se2(), m, self.final_rec, self.cam, self.cam_q)
            fx, fy, fyaw = dc.lane_offset(self.odom_se2(), fin)
            if abs(fy) <= self.tol_xy and abs(fyaw) <= math.radians(3.0):
                break
            if entry == 3:
                break
            log('↩️', f'최종 옆 {fy * 100:+.1f} cm·{math.degrees(fyaw):+.1f}° → 중간점으로 곧게 빠졌다 다시')
            self.drive_lane(fin, forward=False, stop_at=self.s_mid)
        if abs(fyaw) > math.radians(0.5):
            self.turn_to(fin[2])                            # 작은 각만 (3° 넘으면 위에서 빠졌다 다시)
        if abs(fx) > 0.004:
            self.drive_lane(fin, forward=fx > 0, stop_at=0.0, steer_deg=self.entry_steer)
        m = self.measure('table', frames=15)
        if m is None:
            info['why'] = '확인 실패: id10 이 안 보임'
            log('⚠️', info['why'])
            return False, info
        fin = dc.goal_from_marker(self.odom_se2(), m, self.final_rec, self.cam, self.cam_q)
        fx, fy, fyaw = dc.lane_offset(self.odom_se2(), fin)
        good = abs(fx) <= self.tol_xy and abs(fy) <= self.tol_xy and abs(fyaw) <= self.tol_yaw
        info.update(final={'along_mm': -fx * 1000, 'lat_mm': fy * 1000, 'yaw_deg': math.degrees(fyaw)},
                    sec=time.time() - t0)
        log('✅' if good else '⚠️', f'5/5 도킹 끝 {info["sec"]:.0f}초 · 가르친 자리에서: 앞뒤 {-fx * 1000:+.1f} mm, 옆 {fy * 1000:+.1f} mm, '
            f'각도 {math.degrees(fyaw):+.2f}° (목표 ±{self.tol_xy * 1000:.0f} mm·±{math.degrees(self.tol_yaw):.0f}°, 다시 들어감 {info["entries"] - 1}번)')
        self._final = fin
        return good, info

    def write(self, ok, info):
        os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
        row = dict(t=time.strftime('%Y-%m-%d %H:%M:%S'), station=self.station, ok=ok, teach_t=self.teach.get('t'), **info)
        with open(self.log_file, 'a') as f:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')

    def run(self):
        if not self.wait_ready():
            return False
        log('📂', f'가르치기 {self.teach.get("t")} ({self.teach_path}): 중간점 {self.s_mid * 100:.1f} cm·시작점 {self.s_start * 100:.1f} cm')
        rows = []
        for n in range(1, self.repeat + 1):
            if self.repeat > 1:
                log('🔁', f'{n}/{self.repeat}번째')
            self._final = None
            ok, info = False, {'run': n}
            try:
                ok, info = self.run_once(n)
            finally:
                self.stop_wheels()
                self.write(ok, info)
            rows.append((ok, info))
            if not ok:
                break
            if n < self.repeat:
                if not self.arm_ok():
                    log('⛔', f'팔이 idle 이 아님 ({self.arm}) → 반복 멈춤')
                    break
                log('⬅️', f'시작점으로 곧게 빠짐 ({self.s_start * 100:.0f} cm)')
                self.drive_lane(self._final, forward=False, stop_at=self.s_start)
                time.sleep(1.0)
        fins = [r[1]['final'] for r in rows if 'final' in r[1]]
        if len(fins) > 1:
            def s(k):
                a = np.array([f[k] for f in fins])
                return f'평균 {a.mean():+.1f}·퍼짐(표준편차) {a.std(ddof=1):.1f}·최대 {np.abs(a).max():.1f}'
            log('📊', f'{len(fins)}판 — 앞뒤 mm {s("along_mm")} / 옆 mm {s("lat_mm")} / 각도° {s("yaw_deg")} → {self.log_file}')
        return all(r[0] for r in rows) and len(rows) == self.repeat


def main():
    spin_and_run(DockAssembly)


if __name__ == '__main__':
    main()
