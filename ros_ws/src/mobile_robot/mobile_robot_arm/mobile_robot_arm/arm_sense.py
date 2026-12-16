"""ros2_control 표준 토픽에서 팔 값을 읽어 예전 arm_server 'sense' 와 같은 모양으로 (arm_node·mission_node 가 씀).

  /omx/joint_states          관절 rad → LeRobot 단위 (팔 −100~100, 그리퍼 0~100)
  /omx/dynamic_joint_states  모터별 gpio 값: dxl11~13 'Present Load'(XL430), dxl14~16 'Present Current'(XL330),
                         dxl16 'Present Temperature'. LeRobot 이 'Present_Current' 로 읽던 같은 주소(126)의 원시값이라
                         당김 기준(cur_delta 25)이 그대로 맞음.
값 변환은 ROS 없이 시험할 수 있게 함수로 (parse_*).
"""
import threading
import time

from mobile_robot_arm import topics
from mobile_robot_arm.joint_units import JOINTS, rad_to_lerobot

MOTORS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
ARM = MOTORS[:-1]
GPIO = {f'dxl{11 + i}': m for i, m in enumerate(MOTORS)}       # dxl11 = shoulder_pan … dxl16 = gripper
EFFORT_ITEMS = ('Present Load', 'Present Current')
STALE = 0.5


def signed16(v):
    v = int(round(v))
    return v - 65536 if v > 32767 else v


def parse_joint_states(names, positions):
    """JointState → {우리 이름: LeRobot 값}."""
    back = {j: m for m, j in JOINTS.items()}
    return {back[n]: rad_to_lerobot(back[n], p) for n, p in zip(names, positions) if n in back}


def parse_dynamic(joint_names, interface_values):
    """DynamicJointState → ({우리 이름: 전류·부하 원시값}, 그리퍼 온도 또는 None)."""
    cur, temp = {}, None
    for name, iv in zip(joint_names, interface_values):
        m = GPIO.get(name)
        if m is None:
            continue
        vals = dict(zip(iv.interface_names, iv.values))
        for item in EFFORT_ITEMS:
            if item in vals:
                cur[m] = signed16(vals[item])
        if m == 'gripper' and 'Present Temperature' in vals:
            temp = int(round(vals['Present Temperature']))
    return cur, temp


class JointReader:
    """노드에 붙여 쓰는 읽기 도우미."""

    def __init__(self, node):
        from control_msgs.msg import DynamicJointState
        from sensor_msgs.msg import JointState
        self.lock = threading.Lock()
        self.q, self.q_t = {}, 0.0
        self.cur, self.temp, self.cur_t = {}, None, 0.0
        node.create_subscription(JointState, topics.JOINT_STATES, self.on_js, 10)
        node.create_subscription(DynamicJointState, topics.DYNAMIC_JOINT_STATES, self.on_dyn, 10)

    def on_js(self, m):
        q = parse_joint_states(m.name, m.position)
        with self.lock:
            self.q.update(q)
            self.q_t = time.time()

    def on_dyn(self, m):
        cur, temp = parse_dynamic(m.joint_names, m.interface_values)
        with self.lock:
            self.cur.update(cur)
            if temp is not None:
                self.temp = temp
            self.cur_t = time.time()

    def fresh(self):
        return time.time() - self.q_t < STALE and all(m in self.q for m in MOTORS)

    def pose(self):
        """{우리 이름: LeRobot 값} 6개 또는 None (안 옴·오래됨)."""
        with self.lock:
            return dict(self.q) if self.fresh() else None

    def sense(self):
        """예전 arm_server 'sense' 모양: grip_pos, q(팔 5개), cur, grip_temp. 못 읽으면 {}."""
        q = self.pose()
        if q is None:
            return {}
        out = {'grip_pos': q['gripper'], 'q': {m: q[m] for m in ARM}}
        with self.lock:
            if time.time() - self.cur_t < STALE and self.cur:
                out['cur'] = dict(self.cur)
            if self.temp is not None and time.time() - self.cur_t < STALE:
                out['grip_temp'] = self.temp
        return out
