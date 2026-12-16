# C++ arm_core ↔ Python 원본 숫자 비교

같은 티칭 파일로 Python 원본(omx_cell_infer 의 설정·집기 코드를 그대로 실행)과 C++ arm_core 를 돌려
준비 자세, 위 자세, 소켓·플러그 집기 경로(관절값 점 하나하나), 두 팔 동시 집기 거리를 비교.

```bash
# 1) Python 기준값 (원본 omx_*.py 가 있는 폴더를 첫 인자로)
python3 py_ref.py ~/omx teach_left.yaml teach_right.yaml ref.json
# 2) C++ 비교
ros2 run assembly_robot_arm arm_parity_test teach_left.yaml teach_right.yaml ref.json
```

2026-12-08 결과 (실제 티칭 teach_left_sample / teach_right_sample, 새 오른팔 12-04): **모두 같음**, 관절값 최대 차이 ~2.5e-12 rad.
완성품 칸 위로 가는 경로(place_near, M_insert 에서 출발, 칸 1~5)도 점 개수 같고 최대 차이 ~2.5e-12 rad.
- `OK*` 4건: 구간 시간이 정확히 x.5 스텝(소켓 진입 30 mm / 45 mm/s = 1.25 s)이라
  부동소수 끝자리 반올림으로 Python·C++ 점 개수가 하나 다름. 끝 자세는 같음 (Python 끼리도 칸마다 갈림).
