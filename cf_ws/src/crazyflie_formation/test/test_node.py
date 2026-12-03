"""편대 노드 상태기계 시험: 가짜 기체(무선 없음)로 이륙 → 정렬 → 이동 → 봉 회피 → 착륙까지 돌린다.

rclpy와 motion_capture_tracking_interfaces가 있어야 한다(컨테이너 또는 ROS를 source한 셸).
실제 서버·무선·모캡에는 연결하지 않는다. 시간은 가짜 시계로 흘려보낸다.
"""

import json
import math
import types

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
mocap_msgs = pytest.importorskip('motion_capture_tracking_interfaces.msg')

from std_msgs.msg import String  # noqa: E402

from crazyflie_formation import settings  # noqa: E402
from crazyflie_formation.node import FormationNode  # noqa: E402

NAMES = ('cf1', 'cf2', 'cf3', 'cf4')


class FakeCrazyflie:
    """명령을 2차 응답으로 따라가는 점질량."""

    def __init__(self, name, position):
        self.prefix = '/' + name
        self.pos, self.vel = np.array(position, dtype=float), np.zeros(3)
        self.target, self.setpoint = None, None      # 고수준 목표 / 저수준 setpoint
        self.armed, self.calls = False, []

    def arm(self, arm=True):
        self.armed = arm
        self.calls.append('arm' if arm else 'disarm')
        if not arm:
            self.target = self.setpoint = None

    def takeoff(self, targetHeight, duration, groupMask=0):
        self.calls.append('takeoff')
        self.target = np.array([self.pos[0], self.pos[1], targetHeight])

    def land(self, targetHeight, duration, groupMask=0):
        self.calls.append('land')
        self.setpoint = None
        self.target = np.array([self.pos[0], self.pos[1], targetHeight])

    def cmdFullState(self, pos, vel, acc, yaw, omega):
        assert all(isinstance(v, float) and math.isfinite(v) for v in (*pos, *vel, *acc, yaw))
        self.setpoint = (np.array(pos), np.array(vel), np.array(acc))

    def step(self, dt):
        if not self.armed or (self.setpoint is None and self.target is None):
            self.vel[:] = 0.0
            return
        if self.setpoint is not None:
            p, v, a = self.setpoint
        else:   # 고수준: 목표로 0.4 m/s
            d = self.target - self.pos
            v = d / max(np.linalg.norm(d), 1e-6) * min(0.4, np.linalg.norm(d) * 3)
            p, a = self.pos + v * 0.05, np.zeros(3)
        acc = a + 49.0 * (p - self.pos) + 11.2 * (v - self.vel)
        self.vel += acc * dt
        self.pos += self.vel * dt
        self.pos[2] = max(self.pos[2], 0.0)


class Harness:
    def __init__(self, overrides=None, wand=None):
        if not rclpy.ok():
            rclpy.init()
        self.ros = rclpy.create_node('formation_test')
        self.cfs = [FakeCrazyflie(n, (-1.3, 0.9 - 0.6 * i, 0.0)) for i, n in enumerate(NAMES)]
        self.ros.crazyflies = self.cfs
        self.emergencies = 0
        self.ros.emergency = lambda: setattr(self, 'emergencies', self.emergencies + 1)
        self.t = 100.0
        self.wand = wand                      # t(초) → 위치 또는 None
        self.lost = set()                     # 모캡이 놓친 기체
        cfg = settings.load(None, overrides)
        self.node = FormationNode(types.SimpleNamespace(allcfs=self.ros), cfg)
        self.node.now = lambda: self.t
        self.min_pair, self.min_wand = math.inf, math.inf
        self.phases = [self.node.phase]

    def send(self, op):
        self.node._control(String(data=json.dumps({'op': op})))

    def run(self, seconds, until=None):
        """50 Hz tick. until()이 참이 되면 일찍 끝낸다. 참이 됐는지를 돌려준다."""
        for _ in range(int(seconds / 0.02)):
            for _ in range(2):                # 100 Hz 모캡, 물리 5 ms
                for _ in range(2):
                    for cf in self.cfs:
                        cf.step(0.005)
                self.t += 0.01
                message = mocap_msgs.NamedPoseArray()
                wand = self.wand(self.t - 100.0) if self.wand else None
                items = [(cf.prefix[1:], cf.pos) for cf in self.cfs if cf.prefix[1:] not in self.lost]
                if wand is not None:
                    items.append(('wand', wand))
                    self.min_wand = min(self.min_wand, min(float(np.linalg.norm(cf.pos - wand)) for cf in self.cfs))
                for name, p in items:
                    pose = mocap_msgs.NamedPose()
                    pose.name = name
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in p)
                    pose.pose.orientation.w = 1.0
                    message.poses.append(pose)
                nan = mocap_msgs.NamedPose()   # QTM은 놓친 rigid body를 NaN으로 보낸다
                nan.name = 'wand2'
                nan.pose.position.x = nan.pose.position.y = nan.pose.position.z = float('nan')
                message.poses.append(nan)
                self.node._poses(message)
            self.node.tick()
            if self.node.phase != self.phases[-1]:
                self.phases.append(self.node.phase)
            if any(cf.pos[2] > 0.3 for cf in self.cfs):
                for i, a in enumerate(self.cfs):
                    for b in self.cfs[i + 1:]:
                        self.min_pair = min(self.min_pair, float(np.linalg.norm(a.pos - b.pos)))
            if until and until():
                return True
        return False

    def close(self):
        self.ros.destroy_node()


@pytest.fixture
def harness():
    created = []

    def make(**kwargs):
        created.append(Harness(**kwargs))
        return created[-1]
    yield make
    for item in created:
        item.close()


def test_mission_with_wand(harness):
    # 편대가 골로 가는 도중(약 12~19초) 봉이 경로를 가로지른다.
    def wand(t):
        return np.array([-0.2, -1.6 + 0.5 * (t - 12.0), 1.0]) if 12.0 <= t <= 18.5 else None
    h = harness(wand=wand)
    h.run(1.0)
    assert h.node.phase == 'IDLE' and all(not cf.calls for cf in h.cfs)       # start 전에는 아무 명령도 안 나간다
    h.send('start')
    assert h.run(15.0, lambda: h.node.stage == 'READY'), h.node.phase
    assert all(cf.calls[:2] == ['arm', 'takeoff'] for cf in h.cfs)
    assert h.run(40.0, lambda: h.node.stage == 'ARRIVED'), (h.node.phase, h.node.stage)
    assert h.node.planner.destination == 'goal'
    slots = h.node.planner.slots()
    assert max(np.linalg.norm(cf.pos - slots[cf.prefix[1:]]) for cf in h.cfs) < 0.1
    assert h.min_wand > 0.3, h.min_wand            # 봉을 피했다 (설정 반경 0.45, 접촉은 약 0.1)
    assert h.min_pair > 0.36, h.min_pair
    h.send('land')
    assert h.run(15.0, lambda: h.node.phase == 'IDLE'), h.node.phase
    assert h.phases == ['IDLE', 'TAKEOFF', 'FLYING', 'BRAKING', 'DESCENDING', 'IDLE']
    assert all(cf.calls[-1] == 'disarm' and cf.pos[2] < 0.1 for cf in h.cfs)
    assert all('land' not in cf.calls for cf in h.cfs)                       # 고수준 land로 넘기지 않는다
    assert h.emergencies == 0


def test_hover_mode_waits_and_back(harness):
    h = harness(overrides={'mode': 'hover'})
    h.send('start')
    assert h.run(15.0, lambda: h.node.stage == 'READY')
    h.run(6.0)
    assert h.node.stage == 'READY' and h.node.planner.destination == 'start'   # hover는 스스로 출발하지 않는다
    h.send('go')
    assert h.run(30.0, lambda: h.node.stage == 'ARRIVED') and h.node.planner.destination == 'goal'
    h.send('back')
    assert h.run(30.0, lambda: h.node.stage == 'ARRIVED') and h.node.planner.destination == 'start'
    assert h.min_pair > 0.36, h.min_pair


def test_start_refused_when_too_close(harness):
    h = harness()
    h.cfs[1].pos[:2] = h.cfs[0].pos[:2] + [0.2, 0.0]
    h.send('start')
    h.run(12.0)
    assert h.node.phase == 'IDLE' and all(not cf.calls for cf in h.cfs)


def test_pose_loss_lands_everyone(harness):
    h = harness(overrides={'mode': 'hover'})
    h.send('start')
    assert h.run(15.0, lambda: h.node.stage == 'READY')
    h.lost.add('cf3')
    assert h.run(15.0, lambda: h.node.phase == 'IDLE')
    assert 'DESCENDING' in h.phases and all(cf.calls[-1] == 'disarm' for cf in h.cfs)


def test_emergency(harness):
    h = harness(overrides={'mode': 'hover'})
    h.send('start')
    assert h.run(15.0, lambda: h.node.phase == 'FLYING')
    h.send('emergency')
    h.run(0.5)
    assert h.node.phase == 'EMERGENCY' and h.emergencies == 1
