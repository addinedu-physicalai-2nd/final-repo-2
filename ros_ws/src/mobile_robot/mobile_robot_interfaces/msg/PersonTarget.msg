# 손 든 사람 인식 결과 (raised_hand_node → 따라가기 노드)
std_msgs/Header header        # stamp = 카메라 프레임 시각, frame_id = 카메라

bool found                    # 따라갈 대상이 있는지
int32 track_id                # 대상 추적 ID (없으면 -1)
float32 bearing               # 대상 방향 [rad]. 카메라 정면 0, 왼쪽 +, 오른쪽 -
float32 raise_score           # 손 든 점수 (어깨 대비 손목 높이, 어깨너비 단위)
float32 box_height            # 대상 박스 높이 [px]. 거리 대략 판단용

int32[] raised_ids            # 지금 손 든 것으로 확정된 사람 ID 전부
bool selecting                # 새 대상을 고르는 중인지 (음성 명령 뒤 일정 시간)
