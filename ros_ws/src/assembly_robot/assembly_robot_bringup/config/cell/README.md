# 셀 실물 설정

이 셀(OMX 양팔 조립 셀 1대)에 딸린 파일. launch 가 기본으로 여기 파일을 씀 (`cell_dir` 인자로 바꿀 수 있음).

| 파일 | 만드는 법 | 쓰는 노드 |
|---|---|---|
| `teach_left.yaml` | 왼팔 티칭 결과 | arm_node, policy_node |
| `teach_right.yaml` | 오른팔 티칭 결과 | arm_node, policy_node |
| `slots_cam.yaml` | 탑캠 칸 위치 보정 (`omx_slot_cam.py calib`) | perception_node |

다시 티칭·보정했거나 트레이·카메라를 옮겼으면 여기 파일을 덮어쓰고 커밋 (무엇을 왜 바꿨는지 커밋 메시지에).

레포에 없는 것
- 결합 녹화 원본: 허깅페이스 데이터셋 `nuntasha/omx_episodes_bi_v4` (yaml `insert_ref_dataset`).
  여기서 구한 결합 기준 E 3개만 `assembly_robot.yaml` 의 `insert_ref_E` 에 적어 둠 (`assembly_robot_tools/scripts/omx_insert_ref.py --write`)
- 정책 가중치: 허깅페이스 (`nuntasha/omx_act_bi_v4`, `nuntasha/omx_act_place_v4c`)
