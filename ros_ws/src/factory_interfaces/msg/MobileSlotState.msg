# 모바일 로봇 적재 칸 (mobile → main_service·관제). 토픽 /mobile/slots
# 모바일 위 카메라로 칸을 확인할 때마다 (공구를 싣거나 꺼낸 뒤). main_service 는 이걸로 "공구가 실려 있나" 판단
# QoS: reliable, transient_local, depth 1 (늦게 붙은 서버도 마지막 값을 받음)

builtin_interfaces/Time stamp
string[] slot_tool      # 칸마다 실린 공구 id (1번 칸부터). driver / hammer / axe / wrench, 빈 칸 ""
bool known              # 카메라로 한 번이라도 확인했는지 (false 면 위 값은 모름)
int32 product_count     # 완성품 트레이에 실린 개수 (-1 = 모름)
