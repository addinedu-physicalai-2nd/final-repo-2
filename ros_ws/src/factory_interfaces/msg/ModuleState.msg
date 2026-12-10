# 모듈 상태 (모듈 → main_service·관제). 토픽 /<module>/state
# 1초마다 + 바뀔 때. QoS: reliable, transient_local, depth 1 (늦게 붙은 서버도 마지막 상태를 받음)

uint8 IDLE=0        # 명령 대기
uint8 RUNNING=1     # 작업 중
uint8 WAITING=2     # 작업은 있지만 기다리는 중 (부품 없음 등, message 에 이유)
uint8 ERROR=3       # 오류로 멈춤, 사람이 고쳐야 함
uint8 PAUSED=4      # 멈춤 (정지 요청 또는 사람 확인 필요), resume 으로 이어서 / cancel 로 취소. message 에 이유

builtin_interfaces/Time stamp
string module_id    # "assembly" / "mobile" / "openarm"
string station_id   # 작업대 ("" = 정하지 않음)
uint8 state
string task_id      # 지금 하는 작업 ("" = 없음)
uint32 queue_len    # 기다리는 작업 수 (지금 하는 것 포함)
string message      # 사람이 읽는 설명
