"""편대 비행 ROS 노드: 모캡 위치 → 편대 DMPC → 기체별 cmdFullState.

단계(phase)
  IDLE        start 명령 대기. 위치가 들어오는지, 봉이 보이는지 주기적으로 알려 준다.
  TAKEOFF     기체별(unicast) 고수준 takeoff. 같은 채널의 다른 기체는 반응하지 않는다.
  FLYING      편대 DMPC. stage: HOVERING → FORMING(자리 잡기) → READY → TRANSIT(이동) → ARRIVED
  BRAKING     착륙 전 제자리 정지
  DESCENDING  저수준 setpoint로 바닥까지 내린 뒤 disarm (고수준 land로 넘기면 SUP: Crashed가 났던 이력)
  EMERGENCY   모터 즉시 정지

명령: /formation/control (std_msgs/String, JSON)  {"op": "start" | "go" | "back" | "land" | "emergency"}
상태: /formation/status (JSON), /formation/markers (RViz)
"""

import argparse
import itertools
import json
import math
import sys

import numpy as np

from . import settings
from .planner import FormationPlanner
from .tracking import ObstacleTracker, Track


class FormationNode:
    def __init__(self, swarm, cfg, *, hardware=False):
        from geometry_msgs.msg import PoseStamped
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tf2_msgs.msg import TFMessage
        from visualization_msgs.msg import MarkerArray

        self.swarm, self.node, self.cfg = swarm, swarm.allcfs, cfg
        self.hardware = hardware
        self.handles = {cf.prefix.strip('/'): cf for cf in self.node.crazyflies}
        self.names = tuple(sorted(self.handles))
        if self.names != ('cf1', 'cf2', 'cf3', 'cf5'):
            raise RuntimeError(f'연결된 기체 {self.names}: cf1, cf2, cf3, cf5가 필요합니다.')
        self.log = self.node.get_logger()
        self.planner = FormationPlanner(self.names, cfg)     # 설정 검증 포함 (편대 간격, 경계)
        self.tracks = {name: Track() for name in self.names}
        self.tracker = ObstacleTracker(cfg)
        self.yaw = {name: 0.0 for name in self.names}       # 측정한 기수 방향
        self.yaw_command = dict(self.yaw)                   # 이륙 순간의 기수 방향을 비행 내내 유지한다
        self.frame = cfg['frame']
        self.low, self.high = np.asarray(cfg['bounds'], dtype=float)
        self.height = float(cfg['route']['height'])

        self.phase, self.phase_started = 'IDLE', self.now()
        self.stage, self.stage_started = None, None
        self.start_requested_at = None
        self.formed_since = None
        self.error_since = {}
        self.descent = None
        self.tick_count = 0
        self.plan_every = max(1, round(cfg['mpc']['stream_rate'] / cfg['mpc']['plan_rate']))
        self.last_log = {}
        self.fallback_since = None
        self._String, self._MarkerArray = String, MarkerArray

        source = cfg['state_source']
        self.subscriptions = [self.node.create_subscription(String, '/formation/control', self._control, 10)]
        self.node.create_service(Trigger, '/formation/start_mission', self._start_mission)
        try:
            from motion_capture_tracking_interfaces.msg import NamedPoseArray
            self.subscriptions.append(self.node.create_subscription(NamedPoseArray, '/poses', self._poses, qos_profile_sensor_data))
        except ImportError:
            if source == 'poses' or cfg['obstacles']['enabled']:
                raise RuntimeError('motion_capture_tracking_interfaces가 없어 /poses를 받을 수 없습니다.') from None
        if source == 'tf':
            self.subscriptions.append(self.node.create_subscription(TFMessage, '/tf', self._tf, qos_profile_sensor_data))
        elif source == 'pose':
            for name in self.names:
                self.subscriptions.append(self.node.create_subscription(
                    PoseStamped, f'/{name}/pose', lambda msg, robot=name: self._pose(robot, msg), qos_profile_sensor_data))
        self.status_pub = self.node.create_publisher(String, '/formation/status', 10)
        self.marker_pub = self.node.create_publisher(MarkerArray, '/formation/markers', 10)
        self.timer = self.node.create_timer(1.0 / cfg['mpc']['stream_rate'], self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        obs = cfg['obstacles']
        self.log.info(f"편대 노드: {', '.join(self.names)} | mode={cfg['mode']} | 위치 출처={source} | "
                      f"장애물={'/'.join(obs['names']) if obs['enabled'] else '사용 안 함'}")
        self.log.info(f"start {cfg['route']['start']} → goal {cfg['route']['goal']}, 높이 {self.height} m, "
                      f"편대 {cfg['formation']['shape']} {cfg['formation']['spacing']} m")
        self.log.info('지상 대기 중. 임무 시작: ros2 launch crazyflie_formation mission.launch.py'
                      if cfg['mode'] == 'mission' else '지상 대기 중. hover 시작: ctl start')

    # ---- 입력 ----
    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def _poses(self, message):
        now = self.now()
        from_mocap = self.cfg['state_source'] == 'poses'
        for item in message.poses:
            p = item.pose.position
            if from_mocap and item.name in self.tracks:
                self.tracks[item.name].update((p.x, p.y, p.z), now)
                self._heading(item.name, item.pose.orientation)
            else:
                self.tracker.update(item.name, (p.x, p.y, p.z), now)

    def _tf(self, message):
        now = self.now()
        for transform in message.transforms:
            name = transform.child_frame_id.strip('/')
            if transform.header.frame_id.strip('/') == self.frame and name in self.tracks:
                p = transform.transform.translation
                self.tracks[name].update((p.x, p.y, p.z), now)
                self._heading(name, transform.transform.rotation)

    def _pose(self, name, message):
        p = message.pose.position
        self.tracks[name].update((p.x, p.y, p.z), self.now())
        self._heading(name, message.pose.orientation)

    def _heading(self, name, q):
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if math.isfinite(yaw):
            self.yaw[name] = yaw

    def _start_mission(self, request, response):
        now = self.now()
        flight = self.cfg['flight']
        if self.phase != 'IDLE' or self.start_requested_at is not None:
            reason = f'이미 출발 요청을 받았거나 비행 중입니다 (단계 {self.phase}).'
        elif len(self.names) != 4:
            reason = f'4대 임무에 연결된 기체가 {len(self.names)}대입니다.'
        elif self.cfg['mode'] != 'mission' or not (flight['auto_go'] and flight['auto_land']):
            reason = '준비 설정에서 mode=mission, auto_go=true, auto_land=true가 필요합니다.'
        else:
            reason = self._not_ready(now)
        response.success = reason is None
        if response.success:
            self.start_requested_at = now
            response.message = '4대 이륙 조건 확인. 편대 노드가 목표 이동과 착륙까지 진행합니다.'
            self.log.info(response.message)
        else:
            response.message = reason
        return response

    def _control(self, message):
        try:
            op = json.loads(message.data).get('op')
        except (ValueError, TypeError, AttributeError):
            self.log.warning(f'알 수 없는 명령: {message.data}')
            return
        now = self.now()
        if op == 'emergency':
            self._emergency()
        elif op == 'start':
            if self.phase == 'IDLE':
                self.start_requested_at = now
                self.log.info('start 요청: 이륙 조건을 확인합니다.')
            else:
                self.log.warning(f'start 무시: 지금 단계는 {self.phase}')
        elif op == 'land':
            if self.phase == 'IDLE':
                self.start_requested_at = None
            elif self.phase == 'TAKEOFF':
                self._land_high_level('land 명령')
            elif self.phase == 'FLYING':
                self._brake('land 명령')
        elif op in ('go', 'back'):
            if self.phase == 'FLYING' and self.stage in ('READY', 'ARRIVED', 'TRANSIT'):
                target = 'goal' if op == 'go' else 'start'
                self.planner.go(target)
                self._stage('TRANSIT', now)
                self.log.info(f'{target} 지점으로 편대 이동')
            else:
                self.log.warning(f'{op} 무시: 편대가 정렬된 뒤에 보낼 수 있습니다 (지금 {self.phase}/{self.stage})')
        else:
            self.log.warning(f'알 수 없는 op: {op}')

    # ---- 단계 전환 ----
    def _phase(self, phase, now, reason=''):
        self.phase, self.phase_started = phase, now
        self.log.info(f'단계: {phase}' + (f' ({reason})' if reason else ''))

    def _stage(self, stage, now):
        self.stage, self.stage_started, self.formed_since = stage, now, None

    def _emergency(self):
        if self.phase != 'EMERGENCY':
            self.node.emergency()
            self._phase('EMERGENCY', self.now())
            self.log.error('비상 정지: 모터를 껐습니다. 기체 전원을 껐다 켜야 합니다.')

    def _brake(self, reason):
        now = self.now()
        self.planner.hold(now)
        self._phase('BRAKING', now, reason)

    def _land_high_level(self, reason):
        """아직 저수준 setpoint를 보내기 전(이륙 중)에만 쓴다."""
        for handle in self.handles.values():
            handle.land(targetHeight=self.cfg['flight']['land_height'], duration=3.0)
        self._phase('LANDING', self.now(), reason)

    def _every(self, key, period, now):
        if now - self.last_log.get(key, -math.inf) >= period:
            self.last_log[key] = now
            return True
        return False

    # ---- 이륙 전 점검 ----
    def _log_prearm_status(self, now):
        from crazyflie_interfaces.msg import Status

        power_states = {
            Status.PM_STATE_BATTERY: 'BATTERY', Status.PM_STATE_CHARGING: 'CHARGING',
            Status.PM_STATE_CHARGED: 'CHARGED', Status.PM_STATE_LOW_POWER: 'LOW_POWER',
            Status.PM_STATE_SHUTDOWN: 'SHUTDOWN',
        }
        for name in self.names:
            status = self.handles[name].get_status()
            prefix = f'이륙 전 상태 [{name}]'
            if not status:
                self.log.warning(f'{prefix} /{name}/status 미수신')
                continue
            age = now - (status['timestamp_sec'] + status['timestamp_nsec'] * 1e-9)
            power = status['pm_state']
            flags = status['supervisor']
            detail = (f"battery_voltage={status['battery']:.3f} V "
                      f"pm_state={power}({power_states.get(power, 'UNKNOWN')}) "
                      f"supervisor_info=0x{flags:04x} locked={bool(flags & Status.SUPERVISOR_INFO_IS_LOCKED)} "
                      f"can_arm={bool(flags & Status.SUPERVISOR_INFO_CAN_BE_ARMED)} "
                      f"armed={bool(flags & Status.SUPERVISOR_INFO_IS_ARMED)} age={age:.2f}s")
            if 0 <= age <= 2.0:  # 실물 /status 기본 주기는 1초
                self.log.info(f'{prefix} {detail}')
            else:
                self.log.warning(f'{prefix} 최신 상태 확인 불가 (마지막 샘플) {detail}')

    def _not_ready(self, now):
        safety = self.cfg['safety']
        stale = [n for n in self.names if self.tracks[n].age(now) > safety['pose_timeout']]
        if stale:
            return f"위치가 안 들어옴: {', '.join(stale)} (QTM rigid body 이름·모캡 연결 확인)"
        reasons = []
        for name in self.names:
            track = self.tracks[name]
            spread = track.spread(safety['start_stable_window'])
            p = track.position
            if spread is None:
                reasons.append(f'{name} 위치 수집 중')
            elif spread > safety['start_stable_spread']:
                reasons.append(f'{name} 흔들림 {spread * 100:.1f} cm')
            elif p[2] > safety['ground_height']:
                reasons.append(f'{name} 바닥이 아님 (z={p[2]:.2f})')
            elif np.any(p[:2] < self.low[:2]) or np.any(p[:2] > self.high[:2]):
                reasons.append(f'{name} 비행 공간(bounds) 밖 ({p[0]:.2f}, {p[1]:.2f})')
        for a, b in itertools.combinations(self.names, 2):
            gap = float(np.linalg.norm((self.tracks[a].position - self.tracks[b].position)[:2]))
            if gap < self.planner.d_min:
                reasons.append(f'{a}-{b} 간격 {gap:.2f} m < {self.planner.d_min} m')
        return '; '.join(reasons) or None

    # ---- 주기 실행 ----
    def tick(self):
        now = self.now()
        self.tick_count += 1
        try:
            handler = getattr(self, '_tick_' + self.phase.lower())
            handler(now)
        except Exception as exc:   # 계획 코드의 예외로 노드가 죽으면 기체가 setpoint를 잃는다
            self.log.error(f'tick 예외 ({self.phase}): {exc!r}')
            if self.phase in ('FLYING', 'BRAKING') and self.planner.plans:
                self._start_descent(now, 'tick 예외')
        if self.tick_count % 10 == 0:
            self._publish(now)
        if self.cfg['obstacles']['enabled'] and self._every('obstacle_distances', 1.0, now):
            self._log_obstacle_distances(now)

    def _log_obstacle_distances(self, now):
        for name, obstacle in self.tracker.tracks.items():
            prefix = f'장애물 거리 [{name}]'
            if obstacle.age(now) > self.cfg['obstacles']['timeout']:
                self.log.info(f'{prefix} 장애물 위치 미수신')
                continue
            distances = []
            for robot, track in self.tracks.items():
                if track.age(now) > self.cfg['safety']['pose_timeout']:
                    distances.append(f'{robot}=위치 미수신')
                else:
                    distance = np.linalg.norm(track.position - obstacle.position)
                    distances.append(f'{robot}={distance:.2f} m')
            self.log.info(f"{prefix} {', '.join(distances)}")

    def _tick_idle(self, now):
        if self.start_requested_at is None:
            if self._every('idle', 3.0, now):
                seen = [n for n in self.names if self.tracks[n].age(now) <= self.cfg['safety']['pose_timeout']]
                wand = [n for n, _, _ in self.tracker.current(now)]
                self.log.info(f"대기: 위치 수신 {len(seen)}/{len(self.names)} ({', '.join(seen) or '없음'}), "
                              f"장애물 {', '.join(wand) or '안 보임'}")
            return
        reason = self._not_ready(now)
        if reason is None:
            self.start_requested_at = None
            flight = self.cfg['flight']
            if self.hardware:
                self._log_prearm_status(now)
            for handle in self.handles.values():
                handle.arm(True)
            for handle in self.handles.values():    # 기체별 unicast: 브로드캐스트 takeoff는 켜져 있는 다른 기체도 띄운다
                handle.takeoff(targetHeight=self.height, duration=flight['takeoff_duration'])
            self._phase('TAKEOFF', now)
        elif now - self.start_requested_at > self.cfg['safety']['start_timeout']:
            self.start_requested_at = None
            self.log.warning(f'start 취소 ({reason}). 고친 뒤 start를 다시 보내세요.')
        elif self._every('wait', 1.0, now):
            self.log.info(f'이륙 대기: {reason}')

    def _tick_takeoff(self, now):
        flight, safety = self.cfg['flight'], self.cfg['safety']
        elapsed = now - self.phase_started
        fresh = all(self.tracks[n].age(now) <= safety['pose_timeout'] for n in self.names)
        if elapsed >= flight['takeoff_duration'] + 0.5 and fresh and all(
                abs(self.tracks[n].position[2] - self.height) <= 0.15 and np.linalg.norm(self.tracks[n].velocity) <= 0.2 for n in self.names):
            positions = {n: np.array([*self.tracks[n].position[:2], self.height]) for n in self.names}
            self.planner.hover_at_takeoff(positions, now)
            self.yaw_command = dict(self.yaw)
            self.error_since, self.fallback_since = {}, None
            self._phase('FLYING', now)
            self._stage('HOVERING', now)
            slots = ', '.join(f'{n}→({p[0]:+.2f},{p[1]:+.2f})' for n, p in self.planner.slots().items())
            self.log.info(f'제자리 호버링 기준: {slots}')
        elif elapsed > flight['takeoff_timeout']:
            heights = ', '.join(f'{n} z={self.tracks[n].position[2]:.2f}' for n in self.names if self.tracks[n].position is not None)
            self._land_high_level(f'이륙 시간 초과: {heights}')

    def _tick_landing(self, now):
        if now - self.phase_started >= 3.5:
            for handle in self.handles.values():
                handle.arm(False)
            self._finish_landing(now)

    def _tick_emergency(self, now):
        pass

    def _stream(self, now):
        setpoints = self.planner.sample(now)
        for name in self.names:
            p, v, a = setpoints[name]
            self.handles[name].cmdFullState(p.tolist(), v.tolist(), a.tolist(), self.yaw_command[name], [0.0, 0.0, 0.0])
        return setpoints

    def _tick_flying(self, now):
        setpoints = self._stream(now)             # 먼저 보내고(지연 최소화) 그다음 계획한다
        reason = self._check_safety(now, setpoints)
        if reason:
            self._brake(reason)
            return
        if self.tick_count % self.plan_every:
            return
        self._plan(now)
        flight = self.cfg['flight']
        formed = self.planner.formed(now, {n: self.tracks[n].position for n in self.names})
        self.formed_since = (self.formed_since if self.formed_since is not None else now) if formed else None
        settled = self.formed_since is not None and now - self.formed_since >= 1.0
        if self.stage == 'HOVERING' and self.cfg['mode'] == 'mission':
            slots = self.planner.slots()
            if all(track.stable_at(slots[name], self.stage_started, flight['formed_tolerance'],
                                   self.cfg['safety']['pose_timeout'])
                   for name, track in self.tracks.items()):
                # Only the references change. The running trajectories are continuous.
                self.planner.assign('start')
                self._stage('FORMING', now)
                self.log.info(f'마름모 형성 시작 t={now:.9f}')
        elif self.stage == 'FORMING' and settled:
            self._stage('READY', now)
            self.log.info('편대 정렬 완료' + ('' if self.cfg['mode'] == 'mission' and flight['auto_go'] else ' (go 명령을 기다립니다)'))
        elif self.stage == 'READY' and not formed:
            self._stage('FORMING', now)
        elif self.stage == 'READY' and self.cfg['mode'] == 'mission' and flight['auto_go'] and now - self.stage_started >= flight['hold_before_go']:
            self.planner.go('goal')
            self._stage('TRANSIT', now)
            self.log.info('goal 지점으로 편대 이동 시작')
        elif self.stage == 'TRANSIT' and self.planner.leader.arrived and settled:
            self._stage('ARRIVED', now)
            self.log.info(f'{self.planner.destination} 도착, 편대 유지 중')
        elif self.stage == 'ARRIVED' and not formed:
            self._stage('TRANSIT', now)
        elif (self.stage == 'ARRIVED' and self.cfg['mode'] == 'mission' and flight['auto_land']
              and now - self.stage_started >= flight['auto_land_delay']):
            self._brake('도착 후 자동 착륙')

    def _plan(self, now):
        safety = self.cfg['safety']
        for name in self.names:
            track = self.tracks[name]
            error = float(np.linalg.norm(track.position - self.planner.plans[name].sample(now)[0]))
            if error > safety['tracking_reset_distance']:
                self.planner.resync(name, track.position, track.velocity)
        obstacles = self.tracker.current(now)
        self.planner.set_obstacles(obstacles)
        info = self.planner.step(now)
        if info['status'] == 'OK':
            self.fallback_since = None
        else:
            self.fallback_since = self.fallback_since if self.fallback_since is not None else now
            if self._every('fallback', 1.0, now):
                self.log.warning(f"계획 {info['status']}: failed={info['failed']} conflict={info['conflict']} → 직전 계획 유지")
        budget = 1e3 / self.cfg['mpc']['plan_rate']
        if info['solve_ms'] > budget and self._every('slow', 2.0, now):
            self.log.warning(f"계획 시간 {info['solve_ms']:.0f} ms > {budget:.0f} ms (plan_rate를 낮추거나 steps를 줄이세요)")
        if self._every('flight', 1.0, now):
            pair = min((float(np.linalg.norm(self.tracks[a].position - self.tracks[b].position))
                        for a, b in itertools.combinations(self.names, 2)), default=math.inf)
            wand = min((float(np.linalg.norm(self.tracks[n].position - p)) for n in self.names for _, p, _ in obstacles), default=None)
            error = max(self.planner.formation_error(now).values())
            self.log.info(f"{self.stage}: 기체간 최소 {pair:.2f} m, 봉 {'-' if wand is None else f'{wand:.2f} m'}, "
                          f"편대 오차 {error:.2f} m, 계획 {info['solve_ms']:.0f} ms")

    def _check_safety(self, now, setpoints):
        """착륙해야 하는 이유(문자열) 또는 None."""
        safety = self.cfg['safety']
        margin = safety['geofence_margin']
        for name in self.names:
            track = self.tracks[name]
            if track.age(now) > safety['pose_timeout']:
                return f'{name} 위치가 {track.age(now):.1f} s 끊김'
            p = track.position
            if np.any(p[:2] < self.low[:2] - margin) or np.any(p[:2] > self.high[:2] + margin) or p[2] > self.high[2] + margin:
                return f'{name} 비행 공간 이탈 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})'
            error = float(np.linalg.norm(p - setpoints[name][0]))
            if error > safety['max_tracking_error']:
                self.error_since.setdefault(name, now)
                if now - self.error_since[name] > safety['tracking_error_time']:
                    return f'{name} 추종 오차 {error:.2f} m'
            else:
                self.error_since.pop(name, None)
        return None

    def _tick_braking(self, now):
        setpoints = self._stream(now)
        if self.tick_count % self.plan_every == 0:
            self.planner.set_obstacles(self.tracker.current(now))
            self.planner.step(now)
        stopped = all(np.linalg.norm(v) < 0.05 for _, v, _ in setpoints.values())
        if (stopped and now - self.phase_started > 0.3) or now - self.phase_started > 3.0:
            self._start_descent(now)

    def _start_descent(self, now, reason=''):
        self.descent = {name: self.planner.plans[name].sample(now)[0] for name in self.names}
        self._phase('DESCENDING', now, reason)

    def _tick_descending(self, now):
        flight = self.cfg['flight']
        elapsed = now - self.phase_started
        floor, speed = flight['land_height'], flight['land_speed']
        longest = 0.0
        for name in self.names:
            x, y, z0 = self.descent[name]
            duration = max(0.0, z0 - floor) / speed
            longest = max(longest, duration)
            z, vz = (z0 - speed * elapsed, -speed) if elapsed < duration else (floor, 0.0)
            self.handles[name].cmdFullState([float(x), float(y), float(z)], [0.0, 0.0, vz], [0.0, 0.0, 0.0], self.yaw_command[name], [0.0, 0.0, 0.0])
        if elapsed < longest + flight['land_settle']:
            return
        if self._all_down(now) or elapsed > longest + flight['land_settle'] + flight['land_timeout']:
            for handle in self.handles.values():
                handle.arm(False)
            self._finish_landing(now)

    def _all_down(self, now):
        return all(track.age(now) <= self.cfg['safety']['pose_timeout']
                   and track.position[2] <= self.cfg['flight']['land_height'] + 0.12
                   for track in self.tracks.values())

    def _finish_landing(self, now):
        self.descent, self.stage = None, None
        if self._all_down(now):
            self._phase('IDLE', now, '전 기체 착륙 확인, disarm')
        else:
            self._phase('LANDING_UNCONFIRMED', now, 'disarm 전송, 전 기체의 지상 위치 확인 대기')

    def _tick_landing_unconfirmed(self, now):
        if self._all_down(now):
            self._finish_landing(now)

    # ---- 출력 ----
    def _publish(self, now):
        robots = {}
        flying = self.phase in ('FLYING', 'BRAKING') and self.planner.plans
        slots = self.planner.slots() if flying else {}
        for name in self.names:
            track = self.tracks[name]
            entry = dict(position=None if track.position is None else [round(float(v), 3) for v in track.position],
                         age=None if track.stamp is None else round(now - track.stamp, 3))
            if flying:
                entry['command'] = [round(float(v), 3) for v in self.planner.plans[name].sample(now)[0]]
                entry['slot'] = [round(float(v), 3) for v in slots[name]]
            robots[name] = entry
        info = {k: v for k, v in self.planner.info.items() if k in ('status', 'failed', 'scale', 'solve_ms')} if flying else {}
        obstacles = {n: [round(float(v), 3) for v in p] for n, p, _ in self.tracker.current(now)}
        data = dict(phase=self.phase, stage=self.stage, mode=self.cfg['mode'], destination=self.planner.destination,
                    leader=[round(float(v), 3) for v in self.planner.leader.pos], robots=robots, obstacles=obstacles, planner=info)
        self.status_pub.publish(self._String(data=json.dumps(data)))
        self._markers(now, slots, obstacles)

    def _markers(self, now, slots, obstacles):
        from visualization_msgs.msg import Marker
        stamp = self.node.get_clock().now().to_msg()
        array = self._MarkerArray()

        def sphere(ns, index, position, diameter, color):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = self.frame, stamp
            marker.ns, marker.id, marker.type, marker.action = ns, index, Marker.SPHERE, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (float(v) for v in position)
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = float(diameter)
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            marker.lifetime.nanosec = 500_000_000
            array.markers.append(marker)

        for index, name in enumerate(self.names):
            if name in slots:
                sphere('slot', index, slots[name], 0.08, (0.1, 0.8, 0.2, 0.9))
            if self.tracks[name].position is not None:
                sphere('robot', index, self.tracks[name].position, 0.12, (0.1, 0.4, 1.0, 0.9))
        for index, position in enumerate(obstacles.values()):
            sphere('obstacle', index, position, 2 * self.cfg['obstacles']['radius'], (1.0, 0.3, 0.1, 0.35))
        for index, key in enumerate(('start', 'goal')):
            sphere('route', index, self.planner.anchors[key], 0.1, (0.9, 0.9, 0.1, 0.9))
        self.marker_pub.publish(array)


def options(args=None):
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser(description='Crazyflie 편대 DMPC 노드')
    parser.add_argument('--config', default=None, help='formation.yaml 경로')
    parser.add_argument('--hardware', action='store_true', help='실물 백엔드의 설정을 적용')
    parser.add_argument('--mode', default='', help='mission / hover (비우면 YAML 값)')
    parser.add_argument('--start', default='', help='스타트 x,y (비우면 YAML 값)')
    parser.add_argument('--goal', default='', help='골 x,y (비우면 YAML 값)')
    parser.add_argument('--obstacle', default='', help='true / false: 봉 회피 사용 (비우면 YAML 값)')
    parser.add_argument('--state-source', default='', help='poses / tf / pose (비우면 YAML 값)')
    return parser.parse_args(remove_ros_args(sys.argv)[1:] if args is None else args)


def overrides(opt):
    """실행 인자 → settings.load()의 overrides."""
    result = {}
    if opt.mode:
        result['mode'] = opt.mode
    if opt.state_source:
        result['state_source'] = opt.state_source
    route = {}
    if opt.start:
        route['start'] = settings.parse_xy(opt.start, 'start')
    if opt.goal:
        route['goal'] = settings.parse_xy(opt.goal, 'goal')
    if route:
        result['route'] = route
    if opt.obstacle:
        if opt.obstacle.lower() not in ('true', 'false'):
            raise ValueError('obstacle은 true/false입니다.')
        result['obstacles'] = {'enabled': opt.obstacle.lower() == 'true'}
    return result


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from crazyflie_py import Crazyswarm

    opt = options(args)
    cfg = settings.load(opt.config, overrides(opt), hardware=opt.hardware)
    swarm = Crazyswarm()      # 서버가 모든 기체에 연결될 때까지 기다린다
    try:
        FormationNode(swarm, cfg, hardware=opt.hardware)
        rclpy.spin(swarm.allcfs)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        swarm.allcfs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
