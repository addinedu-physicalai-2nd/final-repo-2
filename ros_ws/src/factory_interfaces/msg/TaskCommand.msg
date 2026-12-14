# 작업 명령 (main_service → 모듈). 토픽 /<module>/task/command
# QoS: reliable, depth 20. 같은 task_id 가 다시 오면 모듈은 한 번만 실행
# 모르는 type 은 모듈이 바로 TaskEvent REJECTED

builtin_interfaces/Time stamp
string task_id          # main_service 가 매김, 명령마다 다름 (예 "c1214152500-102"). 기계용: 이벤트 짝짓기·중복 무시
string job_id           # 사람 명령 하나 (예 "D1"). 그 명령의 세부 단계는 다 같은 값. 화면·로그·DB 용 ("" = 없음)
string module_id        # 받는 모듈 (토픽 namespace 와 같음)
string station_id       # 어느 작업대 일인지 ("" = 상관없음)
string type             # 모듈마다 정한 작업 이름 (README 표). 공통: "cancel"
string tool             # 공구 id ("" = 없음)        — mobile·openarm
int32 slot              # 칸 번호 (-1 = 없음)        — mobile·openarm
string area             # 장소 이름 ("" = 없음)      — mobile
int32 count             # 몇 개 (0 = 1개)           — assembly
string target_task_id   # type "cancel" 일 때 취소할 작업
string utterance_id     # 음성 명령에서 왔으면 그 id (추적용, "" = 아님)
