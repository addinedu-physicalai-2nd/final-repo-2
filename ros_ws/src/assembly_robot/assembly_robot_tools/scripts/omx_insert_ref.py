"""결합 기준 E 구하기: 허깅페이스 녹화 데이터셋 → E (m) → bringup yaml 의 insert_ref_E 에 적기

E = 결합이 끝난 순간 (오른팔 손끝 - 왼팔 손끝). 성공 에피소드마다 '왼팔이 놓기 시작한 순간' 값을 구해 중앙값.
결합 정책을 새로 녹화·재학습했을 때만 다시 돌리면 됨 (셀 실행 중에는 yaml 값만 씀)

il_venv (huggingface_hub, numpy) 에서, 레포 안에서 실행:
  python ros_ws/src/assembly_robot/assembly_robot_tools/scripts/omx_insert_ref.py            # 계산만
  python ros_ws/src/assembly_robot/assembly_robot_tools/scripts/omx_insert_ref.py --write    # yaml 에 적기
데이터셋 이름은 yaml 의 insert_ref_dataset (바꾸려면 --dataset). 받는 파일은 data.npz, meta.json 만 (영상 안 받음)
"""
import argparse
import datetime
import importlib.util
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))           # ros_ws/src/assembly_robot
YAML = os.path.join(PKG_ROOT, 'assembly_robot_bringup', 'config', 'assembly_robot.yaml')
KIN = os.path.join(PKG_ROOT, 'assembly_robot_policy', 'assembly_robot_policy', 'kin.py')


def load_kin():
    spec = importlib.util.spec_from_file_location('kin', KIN)
    kin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(kin)
    return kin


def yaml_value(text, key):
    m = re.search(rf'^\s*{key}:\s*([^\s#]+)', text, re.M)
    return m.group(1).strip('\'"') if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--yaml', default=YAML)
    ap.add_argument('--dataset', help='허깅페이스 데이터셋 (기본: yaml 의 insert_ref_dataset)')
    ap.add_argument('--revision', default=None, help='데이터셋 커밋 (기본: 최신)')
    ap.add_argument('--local', help='허깅페이스 대신 로컬 녹화 폴더')
    ap.add_argument('--j4-offset', type=float, default=0.0)
    ap.add_argument('--write', action='store_true', help='yaml 의 insert_ref_E 를 바꿈')
    a = ap.parse_args()

    text = open(a.yaml, encoding='utf-8').read()
    if a.local:
        ep_dir, source = a.local, f'local:{a.local}'
    else:
        ds = a.dataset or yaml_value(text, 'insert_ref_dataset')
        if not ds:
            sys.exit('데이터셋 이름 없음: yaml 의 insert_ref_dataset 또는 --dataset')
        from huggingface_hub import HfApi, snapshot_download
        rev = a.revision or HfApi().dataset_info(ds).sha
        print(f'받는 중: {ds}@{rev[:7]} (data.npz, meta.json 만)')
        ep_dir = snapshot_download(ds, repo_type='dataset', revision=rev, allow_patterns=['*/data.npz', '*/meta.json'])
        source = f'hf:{ds}@{rev[:7]}'

    kin = load_kin()
    Es = kin.insert_ref_from_episodes(ep_dir, kin.RightModel(a.j4_offset))
    if len(Es) < 3:
        sys.exit(f'성공 에피소드 {len(Es)}개 → 3개 이상 필요')
    E = np.median(Es, axis=0)
    spread = np.std(Es, axis=0) * 1000
    print(f'성공 {len(Es)}개 → E = [{", ".join(f"{v:.5f}" for v in E)}] m  '
          f'(= {np.round(E * 1000, 1)} mm, 표준편차 {np.round(spread, 1)} mm)')

    if not a.write:
        print('yaml 에 적으려면 --write')
        return
    line = (f'insert_ref_E: [{", ".join(f"{v:.5f}" for v in E)}]   '
            f'# {source} 성공 {len(Es)}개 중앙값 ({datetime.date.today()})')
    new, n = re.subn(r'^(\s*)insert_ref_E:.*$', lambda m: m.group(1) + line, text, flags=re.M)
    if n != 1:
        sys.exit(f'yaml 에 insert_ref_E 줄이 {n}개 (1개여야 함)')
    open(a.yaml, 'w', encoding='utf-8').write(new)
    print(f'적음: {a.yaml}\n  {line}\n다시 빌드: colcon build --packages-select assembly_robot_bringup')


if __name__ == '__main__':
    main()
