"""편대 노드 조작 도구.

    python3 -m crazyflie_formation.ctl start | go | back | land | emergency
    python3 -m crazyflie_formation.ctl status
    python3 -m crazyflie_formation.ctl wait-idle [초]     # 착륙이 끝날 때까지(또는 노드가 사라질 때까지) 기다린다
"""

import json
import sys
import time

OPS = ('start', 'go', 'back', 'land', 'emergency')


def describe(data):
    lines = [f"단계 {data['phase']}" + (f"/{data['stage']}" if data.get('stage') else '') + f" | mode {data['mode']} | 목적지 {data['destination']}"]
    for name, robot in data['robots'].items():
        p = robot['position']
        where = '위치 없음' if p is None else f'({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:+.2f})  {robot["age"]:.2f} s 전'
        slot = f"  자리 ({robot['slot'][0]:+.2f}, {robot['slot'][1]:+.2f})" if 'slot' in robot else ''
        lines.append(f'  {name}: {where}{slot}')
    obstacles = ', '.join(f'{n} ({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:+.2f})' for n, p in data['obstacles'].items())
    lines.append(f"  장애물: {obstacles or '안 보임'}")
    if data.get('planner'):
        lines.append(f"  계획: {data['planner'].get('status')} {data['planner'].get('solve_ms', 0):.0f} ms")
    return '\n'.join(lines)


def main():
    import rclpy
    from std_msgs.msg import String

    command = sys.argv[1] if len(sys.argv) > 1 else ''
    if command not in (*OPS, 'status', 'wait-idle'):
        raise SystemExit(__doc__)
    rclpy.init()
    node = rclpy.create_node('formation_ctl')
    latest = []
    node.create_subscription(String, '/formation/status', lambda message: latest.append(json.loads(message.data)), 10)
    code = 0
    try:
        if command in OPS:
            publisher = node.create_publisher(String, '/formation/control', 10)
            deadline = time.monotonic() + 3.0
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if publisher.get_subscription_count() == 0:
                print(f'{command} 보내지 못함: 편대 노드가 실행 중이 아닙니다.')
                code = 1
            else:
                publisher.publish(String(data=json.dumps({'op': command})))
                for _ in range(5):
                    rclpy.spin_once(node, timeout_sec=0.1)
                print(f'{command} 보냄')
        elif command == 'status':
            deadline = time.monotonic() + 3.0
            while not latest and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            print(describe(latest[-1]) if latest else '상태를 받지 못함: 편대 노드가 실행 중이 아닙니다.')
            code = 0 if latest else 1
        else:
            limit = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
            began = last_seen = time.monotonic()
            while time.monotonic() - began < limit:
                count = len(latest)
                rclpy.spin_once(node, timeout_sec=0.2)
                if len(latest) > count:
                    last_seen = time.monotonic()
                    if latest[-1]['phase'] in ('IDLE', 'EMERGENCY'):
                        break
                elif time.monotonic() - last_seen > 3.0:
                    break           # 노드가 없다: 기다릴 것이 없다
            else:
                code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
