"""준비된 편대에 임무 시작을 한 번 요청한다. 비행은 기존 편대 노드가 수행한다."""

import rclpy
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger


def start_mission(context):
    ros = Context()
    rclpy.init(args=[], context=ros)
    node = rclpy.create_node('formation_mission_request', context=ros)
    executor = SingleThreadedExecutor(context=ros)
    try:
        executor.add_node(node)
        client = node.create_client(Trigger, '/formation/start_mission')
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(
                f'ROS 도메인 {ros.get_domain_id()}에서 /formation/start_mission 서비스를 5초 동안 찾지 못했습니다. '
                '이륙 요청은 보내지 않았습니다. 준비 터미널에서 crazyflie_server와 formation 노드의 '
                '시작 오류를 확인하세요. 준비 전이면 docker/start.sh real 또는 sim을 먼저 실행하세요.')
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=5.0)
        if not future.done():
            raise RuntimeError('임무 요청의 응답이 없습니다. 준비 터미널에서 비행 단계를 확인하세요.')
        response = future.result()
        if not response.success:
            raise RuntimeError(f'임무 시작 거부: {response.message}')
        return [LogInfo(msg=response.message)]
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown(context=ros)


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=start_mission)])
