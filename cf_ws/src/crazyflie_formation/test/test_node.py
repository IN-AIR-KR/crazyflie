"""편대 노드 상태기계 시험: 가짜 기체(무선 없음)로 이륙 → 정렬 → 이동 → 봉 회피 → 착륙까지 돌린다.

rclpy와 motion_capture_tracking_interfaces가 있어야 한다(컨테이너 또는 ROS를 source한 셸).
실제 서버·무선·모캡에는 연결하지 않는다. 시간은 가짜 시계로 흘려보낸다.
"""

import json
import math
from pathlib import Path
import types

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
mocap_msgs = pytest.importorskip('motion_capture_tracking_interfaces.msg')

from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from crazyflie_formation import settings  # noqa: E402
from crazyflie_formation.node import FormationNode  # noqa: E402

NAMES = ('cf1', 'cf2', 'cf3', 'cf5')


class FakeCrazyflie:
    """명령을 2차 응답으로 따라가는 점질량."""

    def __init__(self, name, position):
        self.prefix = '/' + name
        self.pos, self.vel = np.array(position, dtype=float), np.zeros(3)
        self.target, self.setpoint = None, None      # 고수준 목표 / 저수준 setpoint
        self.armed, self.calls = False, []
        self.yaw = self.command_yaw = 0.0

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
        self.command_yaw = yaw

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
    def __init__(self, overrides=None, wand=None, hardware=False):
        if not rclpy.ok():
            rclpy.init()
        self.ros = rclpy.create_node('formation_test')
        self.cfs = [FakeCrazyflie(n, (-1.3, 0.9 - 0.6 * i, 0.0)) for i, n in enumerate(NAMES)]
        self.ros.crazyflies = self.cfs
        self.emergencies = 0
        self.ros.emergency = lambda: setattr(self, 'emergencies', self.emergencies + 1)
        self.t = 100.0
        self.wand_name = 'wand'
        self.wand = wand                      # t(초) → 위치 또는 None
        self.lost = set()                     # 모캡이 놓친 기체
        cfg = settings.load(None, overrides)
        self.node = FormationNode(types.SimpleNamespace(allcfs=self.ros), cfg, hardware=hardware)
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
                    items.append((self.wand_name, wand))
                    self.min_wand = min(self.min_wand, min(float(np.linalg.norm(cf.pos - wand)) for cf in self.cfs))
                for name, p in items:
                    pose = mocap_msgs.NamedPose()
                    pose.name = name
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in p)
                    yaw = self.cfs[NAMES.index(name)].yaw if name in NAMES else 0.0
                    pose.pose.orientation.z = math.sin(yaw / 2)
                    pose.pose.orientation.w = math.cos(yaw / 2)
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


@pytest.mark.parametrize('mission', [False, True])
def test_real_prearm_status_logged_once_per_robot(harness, monkeypatch, mission):
    from crazyflie_interfaces.msg import Status
    from crazyflie_py.crazyflie import Crazyflie
    from unittest.mock import Mock

    h = harness(hardware=True, overrides={'flight': {'auto_land': True}})
    h.run(1.0)
    records = []
    def capture(message):
        if message.startswith('이륙 전 상태'):
            assert all(not cf.calls for cf in h.cfs)
            records.append(message)

    h.node.log = Mock()
    h.node.log.info.side_effect = h.node.log.warning.side_effect = capture
    for cf in h.cfs:
        cf.status = {}
        monkeypatch.setattr(cf, 'get_status', types.MethodType(Crazyflie.get_status, cf), raising=False)
    for cf, voltage, pm, flags, timestamp in [
            (h.cfs[0], 4.05, Status.PM_STATE_BATTERY, Status.SUPERVISOR_INFO_CAN_BE_ARMED, 100),
            (h.cfs[1], 3.25, Status.PM_STATE_LOW_POWER, Status.SUPERVISOR_INFO_IS_LOCKED, 100),
            (h.cfs[2], 3.80, Status.PM_STATE_BATTERY, Status.SUPERVISOR_INFO_IS_ARMED, 95)]:
        msg = Status(battery_voltage=voltage, pm_state=pm, supervisor_info=flags)
        msg.header.stamp.sec = timestamp
        Crazyflie.status_topic_callback(cf, msg)
    if mission:
        assert h.node._start_mission(Trigger.Request(), Trigger.Response()).success
    else:
        h.send('start')
    h.run(0.1)
    assert len(records) == 4
    assert '[cf1] battery_voltage=4.050 V pm_state=0(BATTERY)' in records[0]
    assert 'locked=False can_arm=True armed=False' in records[0]
    assert '[cf2] battery_voltage=3.250 V pm_state=3(LOW_POWER)' in records[1]
    assert 'locked=True can_arm=False armed=False' in records[1]
    assert '[cf3] 최신 상태 확인 불가' in records[2] and 'armed=True' in records[2]
    assert '[cf5] /cf5/status 미수신' in records[3]
    assert all(cf.calls == ['arm', 'takeoff'] for cf in h.cfs)


def test_obstacle_distances_in_log(harness):
    from unittest.mock import Mock

    h = harness(wand=lambda _: (-1.3, 0.9, 0.8))
    h.node.log = Mock()
    h.run(0.8)

    def distance_lines():
        return [c.args[0] for c in h.node.log.info.call_args_list if c.args[0].startswith('장애물 거리')]

    assert distance_lines() == ['장애물 거리 [wand] cf1=0.80 m, cf2=1.00 m, cf3=1.44 m, cf5=1.97 m']
    h.lost.add('cf3')
    h.run(1.4)
    assert 'cf3=위치 미수신' in distance_lines()[-1]
    h.wand = None
    h.run(1.2)
    assert distance_lines()[-1] == '장애물 거리 [wand] 장애물 위치 미수신'
    h.node.cfg['obstacles']['enabled'] = False
    h.node.log.reset_mock()
    h.run(1.2)
    assert not distance_lines()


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


def test_hover_keeps_measured_layout_and_yaw(harness):
    h = harness(overrides={'mode': 'hover', 'flight': {'auto_land': True}})
    h.cfs[0].yaw = 0.6
    h.send('start')
    assert h.run(10, lambda: h.node.stage == 'HOVERING')
    anchors = {n: p.copy() for n, p in h.node.planner.slots().items()}
    for cf in h.cfs:
        np.testing.assert_allclose(anchors[cf.prefix[1:]][:2], cf.pos[:2])
    h.cfs[0].yaw = 0.9
    h.cfs[1].pos[0] += 0.14
    h.send('go')
    h.run(6)
    assert h.node.stage == 'HOVERING' and h.node.planner.destination == 'hover'
    assert h.cfs[0].command_yaw == pytest.approx(0.6)
    for n, p in h.node.planner.slots().items():
        np.testing.assert_allclose(p, anchors[n])


def test_unstable_hover_restarts_gate_without_recapturing(harness):
    h = harness()
    h.send('start')
    assert h.run(10, lambda: h.node.stage == 'HOVERING')
    h.run(0.8)
    cf = h.cfs[0]
    target = h.node.planner.slots()['cf1'].copy()
    cf.pos[0] += 0.16
    h.run(0.06)
    cf.pos[:] = target
    cf.vel[:] = 0.0
    h.run(0.90)
    assert h.node.stage == 'HOVERING'
    np.testing.assert_allclose(h.node.planner.slots()['cf1'], target)
    assert h.run(2, lambda: h.node.stage == 'FORMING')


@pytest.mark.parametrize('hardware_route', [False, True])
def test_configured_mission_lands_after_one_start(harness, hardware_route):
    cfg = settings.load(Path(__file__).resolve().parents[1] / 'config' / 'formation.yaml', hardware=hardware_route)
    h = harness(overrides=cfg, wand=(lambda _: (0.25, 0.15, 0.5)) if hardware_route else None)
    if hardware_route:
        h.wand_name = 'obstacle'  # 현장 QTM의 실제 6DOF 이름

    def request_mission():
        return h.node._start_mission(Trigger.Request(), Trigger.Response())

    assert not request_mission().success  # 첫 위치 수신 전
    h.run(1.0)
    assert h.node.phase == 'IDLE' and all(not cf.calls for cf in h.cfs)
    assert request_mission().success
    if hardware_route:
        [(name, position, _)] = h.node.tracker.current(h.t)
        assert name == 'obstacle'
        np.testing.assert_allclose(position, [0.25, 0.15, 0.5])
    assert not request_mission().success  # 같은 틱의 중복 요청
    assert h.run(10, lambda: h.node.stage == 'HOVERING')
    captured = {n: t.position[:2].copy() for n, t in h.node.tracks.items()}
    h.run(0.02)
    for cf in h.cfs:
        np.testing.assert_allclose(cf.setpoint[0][:2], captured[cf.prefix[1:]], atol=1e-9)
    assert h.run(4, lambda: h.node.stage == 'FORMING')
    vmax = np.array([cfg['limits']['speed']] * 2 + [cfg['limits']['vertical_speed']])
    amax = np.array([cfg['limits']['acceleration']] * 2 + [cfg['limits']['vertical_acceleration']])
    for _ in range(10):
        previous = [cf.setpoint for cf in h.cfs]
        h.run(0.02)
        for cf, (p0, v0, _) in zip(h.cfs, previous):
            p, v, a = cf.setpoint
            assert np.all(np.abs(p-p0) <= 0.02 * vmax + 1e-5)
            assert np.all(np.abs(v-v0) <= 0.02 * amax + 1e-5)
            assert np.all(np.abs(v) <= vmax + 1e-5) and np.all(np.abs(a) <= amax + 1e-5)
    assert h.run(20.0, lambda: h.node.stage == 'READY')
    assert not request_mission().success
    ready = h.t
    assert h.run(10.0, lambda: h.node.stage == 'TRANSIT')
    assert h.t - ready >= cfg['flight']['hold_before_go']
    if hardware_route:
        # 앞·뒤 슬롯의 직선 경로에서 0.15 m 떨어진 봉을 둔 뒤 위로 들어 올린다.
        h.run(8.0)
        assert h.node.stage == 'TRANSIT'
        lift_start = h.t - 100.0
        h.wand = lambda t: (0.25, 0.15, 0.5 + min(1.5, 0.4 * (t - lift_start)))
    assert h.run(30.0, lambda: h.node.stage == 'ARRIVED')
    if hardware_route:
        assert h.min_wand >= cfg['obstacles']['radius'] - 0.05
    arrived = h.t
    assert h.node.planner.destination == 'goal'
    assert h.run(10.0, lambda: h.node.phase == 'BRAKING')
    assert h.t - arrived >= cfg['flight']['auto_land_delay']
    assert h.run(15.0, lambda: h.node.phase == 'IDLE')
    assert h.phases == ['IDLE', 'TAKEOFF', 'FLYING', 'BRAKING', 'DESCENDING', 'IDLE']
    assert all(cf.calls == ['arm', 'takeoff', 'disarm'] and cf.pos[2] < 0.1 for cf in h.cfs)


def test_start_refused_when_too_close(harness):
    h = harness()
    h.cfs[1].pos[:2] = h.cfs[0].pos[:2] + [0.2, 0.0]
    h.send('start')
    h.run(12.0)
    assert h.node.phase == 'IDLE' and all(not cf.calls for cf in h.cfs)


@pytest.mark.parametrize('lost', [{'cf3'}, set(NAMES)])
def test_pose_loss_lands_everyone(harness, lost):
    h = harness(overrides={'mode': 'hover'})
    h.send('start')
    assert h.run(15.0, lambda: h.node.stage == 'HOVERING')
    h.lost.update(lost)
    assert h.run(15.0, lambda: h.node.phase == 'LANDING_UNCONFIRMED')
    assert all(cf.calls[-1] == 'disarm' for cf in h.cfs)
    h.lost.clear()
    assert h.run(15.0, lambda: h.node.phase == 'IDLE')
    assert 'DESCENDING' in h.phases and all(cf.calls[-1] == 'disarm' for cf in h.cfs)


def test_emergency(harness):
    h = harness(overrides={'mode': 'hover'})
    h.send('start')
    assert h.run(15.0, lambda: h.node.phase == 'FLYING')
    h.send('emergency')
    h.run(0.5)
    assert h.node.phase == 'EMERGENCY' and h.emergencies == 1
