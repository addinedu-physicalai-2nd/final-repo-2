"""조립대 도킹 가르치기 (12-15 D104): 최종 자리에서 곧게 뒤로 빠지며 전부 기록 — 예전 팀 프로젝트(ros-repo-2 dock_record) 방식, 사용자 안.

  ros2 run mobile_robot_docking dock_teach            # 로봇을 최종 자리에 손으로 반듯하게 두고 (뒤쪽 1.5 m 비우기)

사람이 하는 건 최종 자리에 두는 것 하나. 나머지는 로봇이 재고 정함 (사람이 cm 를 잴 필요 없음):
  1. 최종: 테이블 아래 id10 을 30장 (가장 가까움 = 가장 정확)
  2. 곧게 천천히 후진 (3 cm/s, 방향 고정)하며 id10·천장 id0 을 모든 사진마다 기록 → id10 이 0.5초 넘게 안 보이면 멈춤 (그 거리 = s_lost)
  3. 중간점 = s_lost − 10 cm 로 곧게 되돌아가 id10·천장을 30장씩 (도킹 때 여기서 '줄'을 재고 테이블 밖에서 옆을 고침)
  4. 시작점 = s_lost + 20 cm 로 곧게 후진해 천장 id0 을 30장 (도킹 서버 천장 정렬이 끝나는 곳)
저장 (~/dock_snaps): dock_teach_assembly.json (전부 + 후진 경로), dock_pose_assembly_start.json·final.json (dock_make_config 용).
끝나면 로봇은 시작점에 서 있음 → 바로 dock_assembly 시험 가능 (설정을 다시 만든 뒤).
"""
import time

from mobile_robot_docking import dock_core as dc
from mobile_robot_docking.dock_base import DockBase, log, rec_of, save_json, snaps_dir, spin_and_run


class DockTeach(DockBase):
    def __init__(self):
        super().__init__('dock_teach')
        p = self.declare_parameter
        self.station = p('station', 'assembly').value
        self.max_back = p('max_back', 1.2).value
        self.mid_margin = p('mid_margin', 0.10).value
        self.start_extra = p('start_extra', 0.20).value

    def save_path_debug(self, path, st, gate, final):
        """후진 기록은 성공·실패와 상관없이 남김 (12-15 실기: 8 cm 에서 놓쳤는데 기록이 없어 원인을 못 봄)."""
        d = snaps_dir()
        f = f'{d}/dock_teach_{self.station}_path.json'
        save_json(f, {'t': time.strftime('%Y-%m-%d %H:%M:%S'), 'result': st, 'last_s': gate.last_s, 'n_table': gate.n,
                      'loop_gap': self.loop_gap, 'odom_gap': self.odom_gap, 'odom_n': self.odom_n,
                      'final': final, 'path': path})
        tab = [x for x in path if x['m'] == 'table']
        if tab:
            last = tab[-1]
            gaps = [(b['t'] - a['t'], a['s']) for a, b in zip(tab, tab[1:])]
            g, gs = max(gaps) if gaps else (0.0, 0.0)
            log('🗂️', f'후진 기록 {f}: id10 {len(tab)}장 ({len(tab) / max(last["t"], 0.1):.1f}/s), 가장 긴 끊김 {g:.2f}초 ({gs * 100:.1f} cm 에서), '
                f'마지막 {last["s"] * 100:.1f} cm·{last["t"]:.1f}초에 카메라 기준 x {last["x"] * 100:+.1f}·y {last["y"] * 100:+.1f}·z {last["z"] * 100:.1f} cm '
                f'(루프 최대 멈춤 {self.loop_gap:.2f}초, odom 최대 간격 {self.odom_gap:.2f}초)')

    def run(self):
        if not self.wait_ready():
            return False
        t0 = time.time()
        log('📏', '1/4 최종 자리: 테이블 아래 id10 30장 (로봇·마커 건드리지 않기)')
        final = self.measure('table', frames=30, timeout=5.0)
        if final is None:
            log('⛔', '최종 자리에서 id10 이 안 보임 → 카메라·마커 확인 (docking.launch 켰는지)')
            return False
        final_ceil = self.measure('ceiling', frames=30, timeout=4.0, settle=0.0)
        log('✅', f'최종 id10: 거리 {final["z"] * 100:.1f} cm, 흔들림 {final["z_std"] * 1000:.2f} mm·'
            f'{max(final["roll_std"], final["pitch_std"], final["yaw_std"]) * 57.3:.2f}°'
            + ('' if final_ceil else ' (천장은 여기서 안 보임)'))

        p0 = self.odom_se2()                      # 줄 = 최종 자리의 방향
        log('⬅️', f'2/4 곧게 천천히 후진 ({self.speed * 100:.0f} cm/s, 최대 {self.max_back * 100:.0f} cm) — id10 이 안 보일 때까지 기록')
        gate = dc.BackGate(self.max_back, lost_gap=0.5)
        path = []
        t_back = time.time()
        self.drain('table'), self.drain('ceiling')
        try:
            while True:
                p = self.odom_se2()
                s, lat, dth = dc.lane_offset(p, p0)    # s = 최종에서 뒤로 간 거리
                for which in ('table', 'ceiling'):
                    for m, t in self.drain(which):
                        r = rec_of(m)
                        path.append({'t': round(t - t_back, 3), 's': round(s, 4), 'lat': round(lat, 4), 'dth': round(dth, 5), 'm': which,
                                     'x': round(r['x'], 4), 'y': round(r['y'], 4), 'z': round(r['z'], 4),
                                     'yaw': round(r['yaw'], 4)})
                st = gate.update(time.time(), self.last_t('table'), s)
                if st != 'go':
                    self.stop_wheels()
                    break
                v, w = dc.lane_cmd(p, p0, -self.speed)
                self.send(v, w)
                self.tick()
                time.sleep(0.02)
        except Exception as e:                       # noqa: BLE001 — 끊겨 멈춰도 기록은 남김
            self.stop_wheels()
            self.save_path_debug(path, f'error: {e}', gate, final)
            raise
        self.save_path_debug(path, st, gate, final)
        if st == 'no_marker':
            log('⛔', '후진을 시작하자마자 id10 이 안 보임 → 멈춤')
            return False
        if st == 'too_far':
            log('⛔', f'{self.max_back * 100:.0f} cm 빠져도 id10 이 계속 보임 → 멈춤 (max_back 을 늘려 다시)')
            return False
        s_lost = gate.last_s
        try:
            s_mid, s_start = dc.plan_teach(s_lost, self.mid_margin, self.start_extra)
        except ValueError as e:
            log('⛔', str(e))
            return False
        n_t = sum(1 for x in path if x['m'] == 'table')
        n_c = sum(1 for x in path if x['m'] == 'ceiling')
        log('📍', f'id10 은 {s_lost * 100:.1f} cm 까지 보임 (사진 {n_t}장, 천장 {n_c}장) → 중간점 {s_mid * 100:.1f} cm, 시작점 {s_start * 100:.1f} cm')

        log('➡️', f'3/4 중간점으로 곧게 앞으로 ({s_mid * 100:.1f} cm)')
        self.drive_lane(p0, forward=True, stop_at=s_mid)
        mid = self.measure('table', frames=30, timeout=5.0)
        if mid is None:
            log('⛔', '중간점에서 id10 이 안 보임 → mid_margin 을 늘려 다시 (예: -p mid_margin:=0.15)')
            return False
        mid_ceil = self.measure('ceiling', frames=30, timeout=4.0, settle=0.0)
        s_mid_real, lat_mid, dth_mid = dc.lane_offset(self.odom_se2(), p0)
        log('✅', f'중간점 id10: 거리 {mid["z"] * 100:.1f} cm, 흔들림 {mid["x_std"] * 1000:.2f}·{mid["y_std"] * 1000:.2f} mm, '
            f'{mid["yaw_std"] * 57.3:.2f}° (최종에서 {s_mid_real * 100:.1f} cm, 줄에서 옆 {lat_mid * 1000:+.1f} mm)')

        log('⬅️', f'4/4 시작점으로 곧게 후진 ({s_start * 100:.1f} cm)')
        self.drive_lane(p0, forward=False, stop_at=s_start)
        start = self.measure('ceiling', frames=30, timeout=5.0)
        if start is None:
            log('⛔', '시작점에서 천장 id0 이 안 보임 → 천장 마커·조명 확인')
            return False
        s_start_real, lat_s, dth_s = dc.lane_offset(self.odom_se2(), p0)
        log('✅', f'시작점 천장 id0: 거리 {start["z"] * 100:.0f} cm, 흔들림 거리 방향 {start["z_std"] * 1000:.1f} mm '
            f'(최종에서 {s_start_real * 100:.1f} cm, 줄에서 옆 {lat_s * 1000:+.1f} mm, 방향 {dth_s * 57.3:+.2f}°)')

        stamp = time.strftime('%Y-%m-%d %H:%M:%S')
        d = snaps_dir()
        teach = {'t': stamp, 'station': self.station,
                 'cam': {'x': self.cam[0], 'z': self.cam[2], 'pitch_deg': self.cam_pitch},
                 'speed': self.speed, 's_lost': s_lost, 's_mid': s_mid_real, 's_start': s_start_real,
                 'final': final, 'final_ceiling': final_ceil, 'mid': mid, 'mid_ceiling': mid_ceil, 'start_ceiling': start,
                 'drift': {'mid_lat': lat_mid, 'mid_dth': dth_mid, 'start_lat': lat_s, 'start_dth': dth_s},
                 'path': path}
        save_json(f'{d}/dock_teach_{self.station}.json', teach)
        for name, rec, topic in (('start', start, '/dock/marker/ceiling'), ('final', final, '/dock/marker/table')):
            save_json(f'{d}/dock_pose_{self.station}_{name}.json',
                      dict(rec, t=stamp, topic=topic, frame='hand_cam_optical_frame', sec=0.0))
        log('💾', f'{d}/dock_teach_{self.station}.json + dock_pose_{self.station}_start·final.json ({time.time() - t0:.0f}초)')
        log('👉', '다음: dock_make_config 로 설정을 다시 만든 뒤 docking.launch 를 다시 켜고 dock_assembly (로봇은 지금 시작점)')
        return True


def main():
    spin_and_run(DockTeach)


if __name__ == '__main__':
    main()
