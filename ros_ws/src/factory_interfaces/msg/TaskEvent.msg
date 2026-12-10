# 작업 진행·결과 (모듈 → main_service). 토픽 /<module>/task/event
# QoS: reliable, depth 50. 한 작업은 ACCEPTED → RUNNING(여러 번, stage 바뀔 때) → 끝 상태 하나
# 끝 상태: SUCCEEDED / FAILED / CANCELED / REJECTED (이 뒤로는 그 task_id 의 이벤트 없음)

uint8 ACCEPTED=0
uint8 RUNNING=1
uint8 SUCCEEDED=2
uint8 FAILED=3
uint8 CANCELED=4
uint8 REJECTED=5

builtin_interfaces/Time stamp
string task_id
string module_id
uint8 state
string stage        # 지금 단계 (모듈마다, 예 "grasping" / "결합")
float32 progress    # 0~1 (-1 = 모름)
string message      # 실패·거절 이유 등
