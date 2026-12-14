# 팔 자세 하나 (LeRobot 단위: 팔 관절 -100~100 ≈ ±180°, 그리퍼 0~100). 저장된 경로·보정 파일과 같은 단위.
# 관절 순서: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll
float64[5] q
float64 gripper   # NaN = 지금 그리퍼 목표 그대로 (꽉 쥐고 있으면 계속 꽉)
bool slow         # 이 점까지는 천천히 (5 단위/s, 보통 20)
