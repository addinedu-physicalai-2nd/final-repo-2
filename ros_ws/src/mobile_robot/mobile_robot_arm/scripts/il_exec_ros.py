"""C++ policy_executor 와 이야기하는 쪽 (12-10, C++ 전환 ②). 정책 노드(il_policy_node --executor cpp)가 씀.

il_grasp.grasp(executor=...) 가 부르는 모양 그대로:
  start(goal dict) → (ok, 말)        /arm/policy_exec 목표 보내기 (PolicyExec.action)
  publish(t0, dt, 동작들)            /arm/policy_chunk (ActionChunk): 지금 동작 + 앞으로 할 동작
  result() → None(도는 중) / dict    끝난 결과
  latched() → 쥠 고정됐나 (피드백)
  cancel(), wait_result(초)          "멈춰" 등: 취소하면 C++ 가 그 자리 유지 한 점 보내고 끝냄
노드의 실행기는 정책 노드 것을 같이 씀 (여기서 spin 하지 않음).
"""
import time

from mobile_robot_arm import il_core as c

NAMES = list(c.NAMES)      # joint1~5, gripper_joint_1


def future_fn(policy, post, k=14):
    """정책이 이미 계산해 둔 '앞으로 할 동작' (지금 동작 뒤). LeRobot ACT 0.4.4 내부:
    시간 앙상블이면 temporal_ensembler.ensembled_actions (지금까지 섞은 값), 아니면 _action_queue (남은 묶음).
    정규화된 값 → postprocessor 로 rad. 못 꺼내면 빈 목록 (C++ 는 지금 동작에서 섬)."""
    import torch

    def fut():
        te = getattr(policy, 'temporal_ensembler', None)
        if getattr(policy.config, 'temporal_ensemble_coeff', None) is not None and te is not None:
            ea = getattr(te, 'ensembled_actions', None)
            if ea is None or ea.shape[1] == 0:
                return []
            a = ea[0, :k]
        else:
            q = list(getattr(policy, '_action_queue', []))[:k]
            if not q:
                return []
            a = torch.stack([x[0] for x in q])
        out = post(a.clone())
        return out.detach().cpu().numpy().reshape(-1, len(NAMES)).tolist()
    return fut


class CppExecutor:
    def __init__(self, node, cb=None):
        from rclpy.action import ActionClient
        from mobile_robot_interfaces.action import PolicyExec
        from mobile_robot_interfaces.msg import ActionChunk
        self.PolicyExec, self.ActionChunk = PolicyExec, ActionChunk
        self.node = node
        self.ac = ActionClient(node, PolicyExec, '/arm/policy_exec', callback_group=cb)
        self.pub = node.create_publisher(ActionChunk, '/arm/policy_chunk', 10)
        self.gh = self.res_fut = None
        self.fb_latched, self.seq = False, 0

    def ready(self, sec=2.0):
        return self.ac.wait_for_server(timeout_sec=sec)

    def start(self, goal):
        self.gh = self.res_fut = None
        self.fb_latched = False
        if not self.ready(2.0):
            return False, 'policy_executor 가 없음 (ros2 run mobile_robot_policy_executor policy_executor)'
        g = self.PolicyExec.Goal()
        for k, v in goal.items():
            setattr(g, k, [float(x) for x in v] if isinstance(v, list) else (int(v) if k in ('sub', 'latch_n') else float(v)))
        fut = self.ac.send_goal_async(g, feedback_callback=self._fb)
        t = time.time() + 2.0
        while not fut.done() and time.time() < t:
            time.sleep(0.005)
        if not fut.done() or not fut.result().accepted:
            return False, '목표 거절 (이미 도는 중이거나 응답 없음)'
        self.gh = fut.result()
        self.res_fut = self.gh.get_result_async()
        return True, ''

    def _fb(self, m):
        self.fb_latched = bool(m.feedback.latched)

    def publish(self, t0, dt, acts):
        from builtin_interfaces.msg import Time
        m = self.ActionChunk()
        m.stamp = Time(sec=int(t0), nanosec=int((t0 % 1) * 1e9))
        m.dt = float(dt)
        m.joint_names = NAMES
        m.data = [float(x) for a in acts for x in a[:len(NAMES)]]
        self.seq += 1
        m.seq = self.seq
        self.pub.publish(m)

    def latched(self):
        return self.fb_latched

    def result(self):
        if self.res_fut is None or not self.res_fut.done():
            return None
        r = self.res_fut.result().result
        return {'reason': r.reason, 'message': r.message, 'q_grasp': list(r.q_grasp), 'latched': r.latched,
                'n_actions': r.n_actions, 'chunks': r.chunks, 'future_used': r.future_used, 'clamped': r.clamped,
                'depth_max': r.depth_max, 'depth_stop': r.depth_stop,
                'tick_max_ms': round(r.tick_max_ms, 1), 'late_max_ms': round(r.late_max_ms, 1)}

    def cancel(self):
        if self.gh is not None:
            self.gh.cancel_goal_async()

    def wait_result(self, sec):
        t = time.time() + sec
        while time.time() < t:
            r = self.result()
            if r is not None:
                return r
            time.sleep(0.01)
        return None
