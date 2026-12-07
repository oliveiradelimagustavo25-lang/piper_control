#!/usr/bin/env python3
"""重复命名姿态，采集段首目标、实际关节状态和 MuJoCo 执行器力矩。

先 source ROS 和 install/setup.bash；使用空闲 ROS 域。
输出 samples.json 与 launch.log，不修改控制增益。
"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import tempfile

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.msg import JointTrajectoryControllerState
from moveit_msgs.msg import DisplayTrajectory
from my_robot_interface.action import MoveToNamed
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[2]


class MotionRecorder(Node):
    def __init__(self):
        super().__init__('motion_start_probe')
        self.rows, self.forces, self.marks = [], [], []
        self.plans = []
        self.create_subscription(JointTrajectoryControllerState,
                                 '/arm_controller/controller_state', self.on_state, 100)
        self.create_subscription(JointState, '/mujoco_actuators_states', self.on_force, 100)
        self.named = ActionClient(self, MoveToNamed, '/manipulation/move_to_named')
        self.create_subscription(DisplayTrajectory, '/display_planned_path', self.on_plan, 10)

    def on_plan(self, message):
        for trajectory in message.trajectory:
            joints = trajectory.joint_trajectory
            self.plans.append({
                'received_t': self.rows[-1]['t'] if self.rows else None,
                'names': list(joints.joint_names),
                'points': [{'t': point.time_from_start.sec + point.time_from_start.nanosec * 1e-9,
                            'q': list(point.positions), 'v': list(point.velocities)}
                           for point in joints.points],
            })

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def on_state(self, message):
        self.rows.append({
            't': self.stamp(message), 'names': list(message.joint_names),
            'desired': list(message.desired.positions), 'actual': list(message.actual.positions),
            'velocity': list(message.actual.velocities),
            'desired_velocity': list(message.desired.velocities),
        })

    def on_force(self, message):
        # 插件发布的是 MuJoCo qfrc_actuator，而不是轨迹控制器的期望力矩。
        self.forces.append({
            't': self.stamp(message), 'names': list(message.name),
            'q': list(message.position), 'v': list(message.velocity),
            'effort': list(message.effort),
        })

    def wait_for(self, condition, process, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('仿真提前退出，检查 launch.log')
            if condition():
                return
            rclpy.spin_once(self, timeout_sec=0.02)
        raise TimeoutError('等待接口或动作超时，检查 launch.log')

    def settle(self, seconds=2):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def move(self, target, process):
        self.marks.append({'target': target, 't': self.rows[-1]['t'], 'phase': 'send'})
        sent = self.named.send_goal_async(MoveToNamed.Goal(target=target))
        self.wait_for(sent.done, process, 15)
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{target} 被拒绝')
        result = handle.get_result_async()
        self.wait_for(result.done, process, 90)
        outcome = result.result()
        if outcome is None or outcome.status != GoalStatus.STATUS_SUCCEEDED or not outcome.result.success:
            raise RuntimeError(f'{target} 执行失败：{outcome}')
        print(f'{target} 执行成功', flush=True)
        self.marks.append({'target': target, 't': self.rows[-1]['t'], 'phase': 'done'})
        self.settle()


def prepare_variants(model, controllers, runtime, gravity_compensation, open_loop):
    """只生成本次测试副本，场景物块不参与机器人重力补偿。"""
    import mujoco
    import yaml

    spec = mujoco.MjSpec.from_file(str(model.resolve()))
    for mesh in spec.meshes:
        mesh.file = str((model.resolve().parent / spec.meshdir / mesh.file).resolve())
    if gravity_compensation:
        for body in spec.bodies:
            if body.name != 'world':
                body.gravcomp = 1
        # 补偿力计入执行器通道，继续服从模型已有的关节力矩上限。
        for joint in spec.joints:
            joint.actgravcomp = True
    spec.compile()
    model_copy = runtime / 'robot.xml'
    model_copy.write_text(spec.to_xml())

    config = yaml.safe_load(controllers.read_text())
    arm = config['arm_controller']['ros__parameters']
    arm['state_publish_rate'] = 100.0
    arm['open_loop_control'] = open_loop
    config_copy = runtime / 'controllers.yaml'
    config_copy.write_text(yaml.safe_dump(config))
    return model_copy, config_copy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ros-domain-id', type=int, default=191, help='专用空闲 ROS 域')
    parser.add_argument('--model', type=Path, default=ROOT / 'src/my_robot_description/mjcf/control.xml')
    parser.add_argument('--targets', nargs='+', default=['pose_1', 'pose_1', 'pose_1'])
    parser.add_argument('--gravity-compensation', action='store_true',
                        help='仅在临时机器人副本中启用 body gravcomp=1')
    parser.add_argument('--open-loop', action='store_true',
                        help='对照 JTC 从旧指令插值的效果；不改变 MoveIt 的实测起点')
    parser.add_argument('--output', type=Path, default=ROOT / 'log' /
                        ('motion_start_' + datetime.now().strftime('%Y%m%d_%H%M%S')))
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain_id), ROS_LOCALHOST_ONLY='1')
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = MotionRecorder()
    process = None
    runtime = tempfile.TemporaryDirectory(prefix='piper_motion_probe_')
    try:
        # 在启动仿真前检查域，避免重复机器人污染采样或接收本次动作。
        node.settle(2)
        others = [name for name in node.get_node_names() if name != node.get_name()]
        if others:
            raise RuntimeError(f'ROS 域已有节点，请换空闲域：{others}')
        model, controllers = prepare_variants(
            args.model, ROOT / 'src/my_robot_description/config/ros2_controllers.yaml',
            Path(runtime.name), args.gravity_compensation, args.open_loop)
        # 保留实际测试配置，便于检查模型差异和重复实验。
        (args.output / 'robot.xml').write_text(model.read_text())
        (args.output / 'controllers.yaml').write_text(controllers.read_text())
        with (args.output / 'launch.log').open('w') as log:
            process = subprocess.Popen([
                'ros2', 'launch', 'my_robot_bringup', 'mujoco.launch.py',
                'headless:=true', 'with_rviz:=false', 'with_perception:=false',
                'with_camera:=false', f'robot_model:={model}',
                f'controllers_file:={controllers}',
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            node.wait_for(lambda: node.named.server_is_ready() and node.rows, process, 60)
            node.settle()
            for target in args.targets:
                node.move(target, process)
    finally:
        # 即便动作失败也保留已采到的数据，仅关闭本次启动的进程组。
        data = {'rows': node.rows, 'forces': node.forces, 'marks': node.marks,
                'plans': node.plans, 'gravity_compensation': args.gravity_compensation,
                'open_loop': args.open_loop, 'targets': args.targets}
        (args.output / 'samples.json').write_text(json.dumps(data))
        node.destroy_node()
        rclpy.shutdown()
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
        runtime.cleanup()
        print(f'采样输出：{args.output}', flush=True)


if __name__ == '__main__':
    main()
