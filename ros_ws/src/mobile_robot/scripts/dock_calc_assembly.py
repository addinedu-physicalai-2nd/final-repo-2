#!/usr/bin/env python3
# 12-14 D100: 조립대 가르친 두 자리(~/dock_snaps/dock_pose_assembly_{final,start}.json) + 카메라 위치(앞 13 cm, 높이 61 cm)로
# 카메라 기울기·마커 위치(로봇 기준)를 계산. 경로는 노트북에서 쓰면 ~/dock_snaps 로 바꿔서.
import json, math, numpy as np
from scipy.spatial.transform import Rotation as R
def Ry(d): return R.from_euler('y', d, degrees=True)
M = R.from_matrix(np.array([[0,0,1],[-1,0,0],[0,-1,0]]))   # body(x fwd,y left,z up) <- optical (cols: opt x=-y_b, opt y=-z_b, opt z=x_b)
def cam_rot(pitch_up_deg):
    return Ry(-pitch_up_deg) * M * R.from_euler('z', 180, degrees=True)
L = {k: json.load(open(f'/mnt/user-data/uploads/dock_snaps/dock_pose_assembly_{k}.json')) for k in ('final','start')}
# best pitch: marker normal (z axis of marker) should be (0,0,-1) in base
best=None
for p in np.arange(20,50,0.1):
    Rc = cam_rot(p); err=0
    for k,d in L.items():
        Rm = R.from_euler('xyz',[d['roll'],d['pitch'],d['yaw']])
        nz = (Rc*Rm).apply([0,0,1])
        err += math.degrees(math.acos(np.clip(-nz[2],-1,1)))
    if best is None or err<best[1]: best=(p,err)
p=best[0]; print('camera pitch up = %.1f deg (sum tilt err %.2f deg)'%best)
Rc = cam_rot(p); t_c = np.array([0.13,0,0.61])
for k,d in L.items():
    Rm = R.from_euler('xyz',[d['roll'],d['pitch'],d['yaw']])
    Rb = Rc*Rm; pb = Rc.apply([d['x'],d['y'],d['z']]) + t_c
    nz = Rb.apply([0,0,1])
    print(k, 'marker in base xyz (m)', np.round(pb,3), ' marker normal', np.round(nz,3), ' marker yaw(x-axis) deg', round(math.degrees(math.atan2(Rb.apply([1,0,0])[1], Rb.apply([1,0,0])[0])),1))
xyz = Rc.as_euler('xyz')  # extrinsic xyz = roll,pitch,yaw for static_transform_publisher
print('static TF rpy (rad)', np.round(xyz,4), 'quat', np.round(Rc.as_quat(),4))
