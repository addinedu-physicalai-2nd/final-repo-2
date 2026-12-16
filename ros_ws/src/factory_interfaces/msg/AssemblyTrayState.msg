# 조립 셀 트레이·공정 (assembly → main_service·관제). 토픽 /assembly/tray
# 관제 화면용 + 서버가 "완성품 트레이 꽉 참" 같은 판단에 씀. QoS: reliable, transient_local, depth 1

builtin_interfaces/Time stamp
bool[] socket           # 칸마다 부품 있음 (1번 칸부터)
bool[] plug
bool[] product
bool known              # 탑캠으로 한 번이라도 봤는지 (false 면 위 값은 모름)
int8 socket_slot        # 지금 쓰는 칸 (-1 = 없음)
int8 plug_slot
int8 product_slot
int8 next_socket_slot   # 왼팔이 미리 집은 다음 소켓 (-1 = 없음)
uint8 step              # 0 대기 1 판정 2 집기 3 결합 4 칸 위로 5 놓기 6 다음 7 부품 대기 8 멈춤
string step_name
uint32 cycle            # 시작한 사이클 수
uint32 done             # 성공
uint32 failed
float32 last_cycle_s    # 마지막 사이클 시간
