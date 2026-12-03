"""시뮬레이션용 가짜 봉: 경로 한가운데를 가로질러 왕복하는 'wand'를 /poses로 내보낸다.

실기체(모캡) 실행에서는 쓰지 않는다. 진짜 모캡 노드와 같은 토픽에 내보내므로 함께 켜면 안 된다.
"""

import argparse
import sys

import numpy as np

from . import settings


def main(args=None):
    import rclpy
    from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description='가짜 봉 발행 (시뮬레이션 전용)')
    parser.add_argument('--config', default=None)
    parser.add_argument('--start', default='')
    parser.add_argument('--goal', default='')
    parser.add_argument('--name', default='wand')
    parser.add_argument('--delay', type=float, default=5.0, help='노드 시작 후 봉이 나타나기까지 [s]')
    parser.add_argument('--speed', type=float, default=0.4, help='봉 속도 [m/s]')
    parser.add_argument('--reach', type=float, default=1.3, help='경로 중심선에서 좌우로 가는 거리 [m]')
    opt = parser.parse_args(remove_ros_args(sys.argv)[1:] if args is None else args)
    route = {}
    if opt.start:
        route['start'] = settings.parse_xy(opt.start, 'start')
    if opt.goal:
        route['goal'] = settings.parse_xy(opt.goal, 'goal')
    cfg = settings.load(opt.config, {'route': route} if route else None)
    start, goal = np.asarray(cfg['route']['start'], float), np.asarray(cfg['route']['goal'], float)
    along = (goal - start) / max(np.linalg.norm(goal - start), 1e-6)
    across = np.array([-along[1], along[0]])
    middle, height = (start + goal) / 2, float(cfg['route']['height'])
    period = 4 * opt.reach / opt.speed

    rclpy.init()
    node = rclpy.create_node('fake_wand')
    publisher = node.create_publisher(NamedPoseArray, '/poses', qos_profile_sensor_data)
    began = None

    def tick():
        nonlocal began
        now = node.get_clock().now()
        seconds = now.nanoseconds / 1e9
        if began is None:
            began = seconds
        t = seconds - began - opt.delay
        if t < 0:
            return
        phase = (t % period) / period                       # 삼각파: -reach → +reach → -reach
        side = -opt.reach + 4 * opt.reach * (phase if phase < 0.5 else 1 - phase)
        xy = middle + across * side
        message = NamedPoseArray()
        message.header.stamp, message.header.frame_id = now.to_msg(), cfg['frame']
        pose = NamedPose()
        pose.name = opt.name
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(xy[0]), float(xy[1]), height
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
        publisher.publish(message)

    node.create_timer(0.01, tick)
    node.get_logger().info(f'가짜 봉 "{opt.name}": {opt.delay:g} s 뒤부터 {opt.speed} m/s로 경로를 가로질러 왕복')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
