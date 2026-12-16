"""가르친 두 자리 → 도킹 서버 설정 yaml (12-14 D101).

  ros2 run mobile_robot_docking dock_make_config                     # ~/dock_snaps/dock_pose_assembly_{start,final}.json
  ros2 run mobile_robot_docking dock_make_config --out ~/my.yaml     # 다른 곳에 (기본: 저장소 config 를 바꾸지 않고 ~/dock_snaps/docking_assembly.yaml)
카메라 위치는 --cam-x/--cam-z (m), 기울기는 두 마커에서 계산 (--pitch 로 고정 가능).
"""
import argparse
import json
import math
import os

from mobile_robot_docking import dock_core as dc

TEMPLATE = '''# 조립대 도킹 (Nav2 opennav_docking) — dock_make_config 가 만듦 {made}
# 가르친 자리: start = 천장 id0 ({start_t}), final = 테이블 아래 id10 ({final_t})
# 카메라: 앞 {cx:.3f} m, 높이 {cz:.3f} m, 위로 {pitch:.1f}° (두 마커로 계산, 수평 오차 합 {perr:.1f}°), 거꾸로
docking_server:
  ros__parameters:
    controller_frequency: 20.0
    initial_perception_timeout: 5.0
    wait_charge_timeout: 5.0
    dock_approach_timeout: 40.0
    undock_linear_tolerance: 0.05
    undock_angular_tolerance: 0.1
    max_retries: 0                    # 실패하면 그 자리에 섬 (확인·재시도는 dock_assembly 가)
    base_frame: base_local            # odom_tf_relay: 빅핑키 /odom 을 노트북 시계로 (D102, 와이파이 TF 늦음)
    fixed_frame: odom_local
    dock_backwards: false
    dock_prestaging_tolerance: 0.5
    controller:
      k_phi: 3.0
      k_delta: 2.0
      v_linear_min: 0.02
      v_linear_max: {vmax}             # 첫 시험은 느리게
      v_angular_max: 0.3
      slowdown_radius: 0.25
      use_collision_detection: false  # 코스트맵 없음 (맵 전). 사람이 "멈춰" 준비
      transform_tolerance: 0.5
    dock_plugins: ["ceiling_align", "table_dock"]
    ceiling_align:                    # 1단계: 천장 id0 으로 시작점에 정렬 (거리 방향 ±3 cm 흔들림 → 대충)
      plugin: "opennav_docking::SimpleNonChargingDock"
      use_external_detection_pose: true
      external_detection_timeout: 3.0
{start_prm}
      filter_coef: 0.03               # 12-14 실기: 3.9 m 천장 마커는 거리 방향 ±3 cm 흔들림 → 더 세게 거름
      docking_threshold: 0.06
      staging_x_offset: -0.3
      staging_yaw_offset: 0.0
    table_dock:                       # 3단계: 테이블 아래 id10 으로 최종 (흔들림 0.1~0.3 mm)
      plugin: "opennav_docking::SimpleNonChargingDock"
      use_external_detection_pose: true
      external_detection_timeout: 3.0
{final_prm}
      filter_coef: 0.1
      docking_threshold: 0.012
      staging_x_offset: -0.3
      staging_yaw_offset: 0.0
    docks: ["assembly_align", "assembly_dock"]
    assembly_align:
      type: "ceiling_align"
      frame: "odom_local"
      pose: [0.0, 0.0, 0.0]           # 이름표: 검출이 덮어씀
    assembly_dock:
      type: "table_dock"
      frame: "odom_local"
      pose: [0.0, 0.0, 0.0]

# dock_assembly 가 읽는 값 (가르친 자리의 로봇 기준 마커, 확인용)
dock_assembly:
  ros__parameters:
    cam_x: {cx}
    cam_z: {cz}
    cam_pitch_deg: {pitch:.2f}
    final_marker: [{fm}]
'''


def prm_lines(prm):
    order = ['external_detection_translation_x', 'external_detection_translation_y',
             'external_detection_rotation_yaw', 'external_detection_rotation_pitch', 'external_detection_rotation_roll']
    return '\n'.join(f'      {k}: {prm[k]:.5f}' for k in order)


def build(start, final, cam_x, cam_z, pitch=None, vmax=0.05, made=''):
    perr = 0.0
    if pitch is None:
        pitch, perr = dc.pitch_from_markers([start, final])
    cq = dc.camera_quat(pitch)
    cam = (cam_x, 0.0, cam_z)
    fm = [final[k] for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
    return TEMPLATE.format(made=made, start_t=start.get('t', ''), final_t=final.get('t', ''), cx=cam_x, cz=cam_z,
                           pitch=pitch, perr=perr, vmax=vmax,
                           start_prm=prm_lines(dc.dock_params(start, cam, cq)),
                           final_prm=prm_lines(dc.dock_params(final, cam, cq)),
                           fm=', '.join(f'{v:.6f}' for v in fm)), pitch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default='~/dock_snaps')
    ap.add_argument('--cam-x', type=float, default=0.13)
    ap.add_argument('--cam-z', type=float, default=0.61)
    ap.add_argument('--pitch', type=float, default=None,
                    help='카메라 위로 기운 각. 안 주면 가르치기 기록(dock_teach_assembly.json)의 값 → 없으면 36 (launch TF 와 같음). '
                         '마커로 다시 계산하려면 --pitch-from-markers')
    ap.add_argument('--pitch-from-markers', action='store_true')
    ap.add_argument('--vmax', type=float, default=0.05)
    ap.add_argument('--out', default='~/dock_snaps/docking_assembly.yaml')
    a = ap.parse_args()
    d = os.path.expanduser(a.dir)
    start = json.load(open(os.path.join(d, 'dock_pose_assembly_start.json')))
    final = json.load(open(os.path.join(d, 'dock_pose_assembly_final.json')))
    import time
    # 12-15 D109: 마커로 매번 다시 계산하면 천장 마커 잡음에 따라 33.9° 처럼 바뀌는데, launch 의 카메라 TF 는 36° 고정 → 도킹 서버가 어긋난 목표를 봄.
    # 그래서 기본은 가르칠 때 쓴 값 (= launch TF 와 같아야 함) 을 그대로 씀
    pitch = a.pitch
    if pitch is None and not a.pitch_from_markers:
        pitch = teach_pitch(os.path.join(d, 'dock_teach_assembly.json'))
    text, pitch = build(start, final, a.cam_x, a.cam_z, pitch, a.vmax, made=time.strftime('%Y-%m-%d %H:%M'))
    out = os.path.expanduser(a.out)
    with open(out, 'w') as f:
        f.write(text)
    est, err = dc.pitch_from_markers([start, final])
    print(f'카메라 위로 {pitch:.1f}° (마커로 계산하면 {est:.1f}°, 차이가 2° 넘으면 카메라 쐐기 확인) → {out}')


def teach_pitch(path, default=36.0):
    """가르치기 기록의 카메라 기울기 (없으면 launch TF 와 같은 36°)."""
    try:
        with open(path) as f:
            return float(json.load(f)['cam']['pitch_deg'])
    except (OSError, KeyError, ValueError, TypeError):
        return default


if __name__ == '__main__':
    main()
