#!/usr/bin/env python3
"""启动独立 MuJoCo，验证 MoveIt 场景同步和障碍碰撞。"""

import argparse
import copy
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

import rclpy
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from my_robot_interface.action import MoveToNamed, PickPlace
from my_robot_interface.msg import DetectedObject, DetectedObjectArray, GraspCandidate
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[2]


class SceneCheck(Node):
    def __init__(self, process, objects_topic):
        super().__init__('mujoco_scene_check')
        self.process = process
        catalog = yaml.safe_load((ROOT/'src/my_robot_perception/config/object_classes.yaml').read_text())['classes']
        self.dimensions = next(c['geometry']['dimensions'] for c in catalog if c['id'] == 1)
        self.get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.named = ActionClient(self, MoveToNamed, '/manipulation/move_to_named')
        self.pick = ActionClient(self, PickPlace, '/manipulation/pick_place')
        self.release = self.create_client(Trigger, '/manipulation/release_held_object')
        self.objects = self.create_publisher(DetectedObjectArray, objects_topic, 10)

    def wait(self, condition, timeout, description):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            if self.process.poll() is not None:
                raise RuntimeError('仿真提前退出，请查看启动日志')
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f'等待超时：{description}')

    def call(self, client, request, timeout=8):
        future = client.call_async(request)
        self.wait(future.done, timeout, '规划场景服务')
        if future.result() is None:
            raise RuntimeError('规划场景服务失败')
        return future.result()

    def scene(self):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                          PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        return self.call(self.get_scene, request).scene

    def arm_joints(self):
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        joint_state = self.call(self.get_scene, request).scene.robot_state.joint_state
        return {name: value for name, value in zip(joint_state.name, joint_state.position)
                if name in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')}

    def make_object(self, object_id, x, y, z, class_id=1):
        obj = DetectedObject(object_id=object_id, color=1, class_id=class_id)
        obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = x, y, z
        obj.pose.orientation.w = 1.0
        obj.dimensions.x, obj.dimensions.y, obj.dimensions.z = self.dimensions
        return obj

    def publish_objects(self, *objects):
        message = DetectedObjectArray(objects=list(objects))
        # Zero timestamp denotes a static test observation, independent of simulation time.
        message.header.frame_id = 'base_link'
        # The planner and executor subscribe independently; both must see the test observation.
        self.wait(lambda: self.objects.get_subscription_count() >= 2, 15, '视觉物块订阅者')
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.objects.publish(message)
            rclpy.spin_once(self, timeout_sec=0.1)

    def publish_object(self, *args):
        obj = self.make_object(*args)
        self.publish_objects(obj)
        return obj

    def action_outcome(self, client, goal, timeout=60):
        self.wait(client.server_is_ready, 30, '动作接口')
        future = client.send_goal_async(goal)
        self.wait(future.done, 10, '动作接收')
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('动作目标被拒绝')
        result = handle.get_result_async()
        self.wait(result.done, timeout, '动作完成')
        outcome = result.result()
        if outcome is None:
            raise RuntimeError('动作没有返回结果')
        return outcome

    def action(self, client, goal, timeout=60):
        outcome = self.action_outcome(client, goal, timeout)
        if outcome.status != GoalStatus.STATUS_SUCCEEDED or not outcome.result.success:
            raise RuntimeError(f'动作失败：{outcome}')
        return outcome.result

    def check_world_and_snapshot(self):
        self.wait(self.get_scene.service_is_ready, 30, 'MoveIt 场景服务')
        self.wait(self.named.server_is_ready, 40, '命名姿态接口')
        scene_objects = self.scene().world.collision_objects
        ground = next((obj for obj in scene_objects if obj.id == 'environment/ground'), None)
        if (ground is None or list(ground.primitives[0].dimensions) != [4.0, 4.0, 0.02]
                or abs(ground.pose.position.z + 0.01) > 1e-6):
            raise AssertionError('地面碰撞盒不存在或尺寸不正确')
        board = next((obj for obj in scene_objects if obj.id == 'environment/aruco_board'), None)
        config = yaml.safe_load((ROOT/'src/my_robot_commander/config/manipulation.yaml').read_text())
        board_enabled = 'aruco_board' in config['pick_place_executor']['ros__parameters']['scene_boxes']
        if not board_enabled and board is not None:
            raise AssertionError('已屏蔽的标记板仍存在于碰撞场景')
        if board_enabled and (board is None or list(board.primitives[0].dimensions) != [0.2, 0.01, 0.2]
                or abs(board.pose.position.x - 0.5) > 1e-6
                or abs(board.pose.position.z - 0.1) > 1e-6
                or abs(abs(board.pose.orientation.z) - math.sqrt(0.5)) > 1e-6):
            raise AssertionError('标记板碰撞盒不存在或位姿、尺寸不正确')

        self.publish_object('scene_probe_cube', 0.30, 0.20, 0.05)
        self.action(self.named, MoveToNamed.Goal(target='pose_1'))
        objects = self.scene().world.collision_objects
        cube = next((obj for obj in objects if obj.id == 'scene_probe_cube'), None)
        if cube is None:
            raise AssertionError(f'视觉物块未同步到 MoveIt 场景：{[obj.id for obj in objects]}')
        if abs(cube.pose.position.y - 0.20) > 1e-6:
            raise AssertionError(f'视觉物块坐标不一致：{cube.pose.position}')
        self.publish_object('scene_probe_cube', 0.30, 0.24, 0.05)
        self.action(self.named, MoveToNamed.Goal(target='pose_1'))
        cube = next(obj for obj in self.scene().world.collision_objects if obj.id == 'scene_probe_cube')
        if abs(cube.pose.position.y - 0.24) > 1e-6:
            raise AssertionError('下一次运动前没有更新视觉物块位置')
        # 与有效物体同位置的坏尺寸/坏四元数不能通过别名合并删除有效盒。
        msg = DetectedObjectArray()
        msg.header.frame_id = 'base_link'
        valid = DetectedObject()
        valid.object_id, valid.color, valid.class_id = 'scene_probe_cube', 1, 1
        valid.pose.position.x, valid.pose.position.y, valid.pose.position.z = 0.30, 0.24, 0.05
        valid.pose.orientation.w = 1.0
        valid.dimensions.x, valid.dimensions.y, valid.dimensions.z = self.dimensions
        bad_size, bad_pose = copy.deepcopy(valid), copy.deepcopy(valid)
        bad_size.object_id, bad_size.dimensions.x = 'invalid_size', -0.01
        bad_pose.object_id, bad_pose.pose.orientation.w = 'invalid_pose', 0.0
        msg.objects = [valid, bad_size, bad_pose]
        for _ in range(10):
            self.objects.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.action(self.named, MoveToNamed.Goal(target='pose_1'))
        ids = {o.id for o in self.scene().world.collision_objects}
        assert 'scene_probe_cube' in ids and not {'invalid_size', 'invalid_pose'} & ids, ids
        print('通过：地面、标记板、视觉物块及坏观测隔离', flush=True)

    def check_class_alias(self):
        # Hypotheses for the same red body disagree by ~9 mm, above the old 4 mm alias rule.
        old = self.make_object('false_red_box', 0.32, -0.031, 0.015)
        cylinder = self.make_object('red_cylinder', 0.32, -0.04, 0.015, 5)
        remote = self.make_object('other_red_box', 0.32, -0.14, 0.015)
        neighbor = self.make_object('touching_red_box', 0.32, -0.067, 0.015)
        blue = self.make_object('blue_box', 0.328, -0.04, 0.015, 3)

        def sync(*objects):
            self.publish_objects(*objects)
            self.action(self.named, MoveToNamed.Goal(target='pose_1'))
            return {o.id: o for o in self.scene().world.collision_objects}

        assert old.object_id in sync(old, remote, neighbor, blue)
        assert old.object_id in sync(old, cylinder), '同帧仍报告旧物体，不能删'
        old.tracking_uncertain = True
        assert old.object_id in sync(old, cylinder), '同帧不确定不是消失'
        competing = self.make_object('ambiguous_cylinder', 0.327, -0.04, 0.015, 5)
        assert old.object_id in sync(cylinder, competing), '一个旧对象匹配多个新观测时不能删'
        # Use the same ID with no competing close observation at a second isolated position.
        stale = self.make_object('false_red_box_unique', 0.28, 0.111, 0.015)
        fresh = self.make_object('red_cylinder_unique', 0.28, 0.12, 0.015, 5)
        assert stale.object_id in sync(stale)
        world = sync(fresh)
        assert stale.object_id not in world
        assert world[fresh.object_id].primitives[0].type == SolidPrimitive.CYLINDER
        assert all(o.object_id in world for o in (old, remote, neighbor, blue)), '其他障碍不得清除'
        print('通过：只替换唯一、缺席且几何互斥的跨类别碰撞别名', flush=True)

    def check_collision(self):
        self.wait(self.apply_scene.service_is_ready, 15, '场景写入服务')
        self.wait(self.validity.service_is_ready, 15, '状态碰撞检测服务')
        request = GetStateValidity.Request()
        request.group_name = 'arm'
        request.robot_state.is_diff = True
        if not self.call(self.validity, request).valid:
            raise AssertionError('加入障碍前机器人状态已碰撞')

        blocker = CollisionObject()
        blocker.id, blocker.header.frame_id, blocker.operation = 'scene_probe_blocker', 'base_link', CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type, shape.dimensions = SolidPrimitive.BOX, [2.0, 2.0, 2.0]
        pose = Pose()
        pose.position.z, pose.orientation.w = 0.5, 1.0
        blocker.primitives, blocker.primitive_poses = [shape], [pose]
        update = ApplyPlanningScene.Request()
        update.scene.is_diff = update.scene.robot_state.is_diff = True
        update.scene.world.collision_objects = [blocker]
        if not self.call(self.apply_scene, update).success:
            raise RuntimeError('无法添加测试障碍')
        try:
            result = self.call(self.validity, request)
            if result.valid or not any('scene_probe_blocker' in (c.contact_body_1, c.contact_body_2)
                                       for c in result.contacts):
                raise AssertionError('MoveIt 未检测到测试障碍碰撞')
        finally:
            blocker.operation = CollisionObject.REMOVE
            self.call(self.apply_scene, update)
        if not self.call(self.validity, request).valid:
            raise AssertionError('移除障碍后机器人状态仍然碰撞')
        print('通过：障碍加入后碰撞、移除后恢复', flush=True)

    def arm_delta(self, before, after):
        """手臂关节变化超过 1e-3 rad 的项；夹爪关节不在统计范围。"""
        return {name: after[name] - before[name] for name in before
                if abs(after[name] - before[name]) > 1e-3}

    def recover(self, expect_message=None):
        """调用负载恢复服务，返回 (是否移动手臂, 响应消息)。"""
        self.wait(self.release.service_is_ready, 10, '负载恢复服务')
        before = self.arm_joints()
        response = self.call(self.release, Trigger.Request(), timeout=90)
        moved = bool(self.arm_delta(before, self.arm_joints()))
        if expect_message and expect_message not in response.message:
            raise AssertionError(f'恢复服务消息缺少 {expect_message!r}：{response.message}')
        return moved, response

    def switch_arm_controller(self, activate):
        """只切换本次仿真启用或停用的手臂控制器，夹爪控制器保持不动。"""
        switch = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.wait(switch.service_is_ready, 10, '控制器切换接口')
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        if activate:
            request.activate_controllers = ['arm_controller']
        else:
            request.deactivate_controllers = ['arm_controller']
        return self.call(switch, request).ok

    def detach(self, object_id):
        """从 MoveIt 侧外部解除附着，制造夹爪状态与场景状态不一致。"""
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        detached = AttachedCollisionObject()
        detached.object.id, detached.object.operation = object_id, CollisionObject.REMOVE
        request.scene.robot_state.attached_collision_objects = [detached]
        self.wait(self.apply_scene.service_is_ready, 15, '场景写入服务')
        if not self.call(self.apply_scene, request).success:
            raise RuntimeError('外部解除附着失败')

    def check_candidate_release(self):
        """第一个候选松爪受阻时，继续尝试不同接触位置的候选。"""
        obj = self.publish_object('red_cube', 0.32, -0.08, self.dimensions[2] / 2)
        goal = PickPlace.Goal()
        goal.object_id, goal.class_id = obj.object_id, obj.class_id
        goal.object_pose.header.frame_id = 'base_link'
        goal.object_pose.pose = obj.pose
        goal.object_dimensions = obj.dimensions
        goal.place_pose.header.frame_id = 'base_link'
        goal.place_pose.pose.position.x = 0.26
        goal.place_pose.pose.position.y = -0.06
        goal.place_pose.pose.position.z = self.dimensions[2] / 2
        goal.place_pose.pose.orientation.w = 1.0

        first = GraspCandidate(object_id=obj.object_id, width=0.03)
        first.tcp_pose = copy.deepcopy(goal.object_pose)
        first.tcp_pose.pose.position.z += 0.013
        first.tcp_pose.pose.orientation.y = 1.0
        first.tcp_pose.pose.orientation.w = 0.0
        second = copy.deepcopy(first)
        second.tcp_pose.pose.position.x -= 0.019
        goal.grasp_candidates = [first, second]

        blocker = CollisionObject()
        blocker.id = 'candidate_release_blocker'
        blocker.header.frame_id = 'base_link'
        blocker.operation = CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type, shape.dimensions = SolidPrimitive.BOX, [0.006, 0.010, 0.020]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = 0.287, -0.06, 0.025
        pose.orientation.w = 1.0
        blocker.primitives, blocker.primitive_poses = [shape], [pose]
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [blocker]
        if not self.call(self.apply_scene, request).success:
            raise RuntimeError('无法添加候选松爪测试障碍')
        try:
            outcome = self.action(self.pick, goal, timeout=90)
            assert outcome.grasp_source_used == 'graspnet', outcome
            assert outcome.released and not outcome.holding, outcome
        finally:
            blocker.operation = CollisionObject.REMOVE
            request.scene.world.collision_objects = [blocker]
            if not self.call(self.apply_scene, request).success:
                raise RuntimeError('无法清除候选松爪测试障碍')
        print('通过：松爪受阻候选被跳过，继续执行备选', flush=True)

    def close_probe_goal(self, object_id='close_probe_cube'):
        obj = self.publish_object(object_id, 0.32, -0.08, self.dimensions[2] / 2)
        goal = PickPlace.Goal(object_id=obj.object_id, class_id=obj.class_id, object_dimensions=obj.dimensions)
        goal.object_pose.header.frame_id = goal.place_pose.header.frame_id = 'base_link'
        goal.object_pose.pose = obj.pose
        goal.place_pose.pose.position.x, goal.place_pose.pose.position.y = 0.26, -0.06
        goal.place_pose.pose.position.z, goal.place_pose.pose.orientation.w = self.dimensions[2] / 2, 1.0
        return goal

    def check_close_plan_failure(self):
        goal = self.close_probe_goal()
        blocker = CollisionObject(id='close_probe_blocker', operation=CollisionObject.ADD)
        blocker.header.frame_id = 'base_link'
        shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.006, 0.004, 0.006])
        pose = Pose()
        # 靠近闭合时的指尖，张爪下降和放置处的松爪预检不会碰到。
        pose.position.x, pose.position.y, pose.position.z = 0.32, -0.065, 0.023
        pose.orientation.w = 1.0
        blocker.primitives, blocker.primitive_poses = [shape], [pose]
        update = ApplyPlanningScene.Request()
        update.scene.is_diff = update.scene.robot_state.is_diff = True
        update.scene.world.collision_objects = [blocker]
        assert self.call(self.apply_scene, update).success, '无法添加闭爪测试障碍'
        try:
            outcome = self.action_outcome(self.pick, goal, timeout=90)
            result = outcome.result
            assert outcome.status == GoalStatus.STATUS_ABORTED, outcome
            assert 'Close gripper planning failed; retreated unloaded' in result.message, result
            assert not result.holding and not result.released and result.ready_for_next_pick, result
            scene = self.scene()
            assert not scene.robot_state.attached_collision_objects, scene.robot_state.attached_collision_objects
            assert any(o.id == goal.object_id for o in scene.world.collision_objects), scene.world
            request = GetPlanningScene.Request()
            request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            matrix = self.call(self.get_scene, request).scene.allowed_collision_matrix
            assert goal.object_id not in matrix.entry_names, matrix
        finally:
            blocker.operation = CollisionObject.REMOVE
            update.scene.world.collision_objects = [blocker]
            assert self.call(self.apply_scene, update).success, '无法清除闭爪测试障碍'
        retry = self.action(self.pick, goal, timeout=90)
        assert retry.released and not retry.holding, retry
        print('通过：闭爪规划碰撞后无附着、空载撤离，移除障碍后能继续', flush=True)

    def check_close_execution_failure(self):
        goal = self.close_probe_goal()
        self.wait(self.pick.server_is_ready, 30, '抓放接口')
        switch = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.wait(switch.service_is_ready, 10, '控制器切换接口')
        before = self.arm_joints()
        sent = self.pick.send_goal_async(goal)
        self.wait(sent.done, 10, '抓放目标接收')
        handle = sent.result()
        assert handle is not None and handle.accepted
        result = handle.get_result_async()
        # 执行器已张开且开始移动手臂时，只让夹爪控制器不可用；手臂下降仍可执行。
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and not result.done():
            if any(abs(delta) > 0.02 for delta in self.arm_delta(before, self.arm_joints()).values()):
                break
        else:
            raise AssertionError('闭爪故障注入前未观察到接近运动')
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        request.deactivate_controllers = ['gripper_controller']
        assert self.call(switch, request).ok, '无法停用本次仿真的夹爪控制器'
        try:
            self.wait(result.done, 50, '闭爪执行失败的动作结果')
            outcome = result.result()
            assert outcome.status == GoalStatus.STATUS_ABORTED, outcome
            assert 'Close gripper execution unconfirmed' in outcome.result.message, outcome.result
            assert outcome.result.holding and not outcome.result.ready_for_next_pick, outcome.result
            assert any(o.object.id == goal.object_id for o in self.scene().robot_state.attached_collision_objects)
            retry = self.pick.send_goal_async(goal)
            self.wait(retry.done, 10, '可能持物时的新抓放请求')
            assert retry.result() is not None and not retry.result().accepted
        finally:
            request.deactivate_controllers = []
            request.activate_controllers = ['gripper_controller']
            assert self.call(switch, request).ok, '无法恢复本次仿真的夹爪控制器'
        moved, response = self.recover()
        assert moved and response.success, response
        print('通过：闭爪执行未确认时保留可能负载并拒绝新抓取，恢复后卸载', flush=True)

    def check_cartesian_not_dispatched(self):
        """笛卡尔下降未下发时只允许改试自由规划；两者都不可达时空载退出并可重试。"""
        goal = self.close_probe_goal('cartesian_probe_cube')
        # 薄板夹在预抓取点和夹持点之间，且比张开的指间距宽：指尖能停在预抓取位，
        # 下降直线上必碰，自由规划的抓取位也同样碰撞，因此两条路径都到不了。
        plate = CollisionObject(id='cartesian_probe_plate', operation=CollisionObject.ADD)
        plate.header.frame_id = 'base_link'
        shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.06, 0.09, 0.002])
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = 0.32, -0.08, 0.041
        pose.orientation.w = 1.0
        plate.primitives, plate.primitive_poses = [shape], [pose]
        update = ApplyPlanningScene.Request()
        update.scene.is_diff = update.scene.robot_state.is_diff = True
        update.scene.world.collision_objects = [plate]
        assert self.call(self.apply_scene, update).success, '无法添加笛卡尔测试薄板'
        try:
            outcome = self.action_outcome(self.pick, goal, timeout=90)
            result = outcome.result
            assert outcome.status == GoalStatus.STATUS_ABORTED, outcome
            assert 'Descend to grasp failed' in result.message, result
            assert not result.holding and not result.released and result.ready_for_next_pick, result
            assert not self.scene().robot_state.attached_collision_objects
        finally:
            plate.operation = CollisionObject.REMOVE
            update.scene.world.collision_objects = [plate]
            assert self.call(self.apply_scene, update).success, '无法清除笛卡尔测试薄板'
        retry = self.action(self.pick, goal, timeout=90)
        assert retry.released and not retry.holding, retry
        print('通过：笛卡尔未下发后只改试自由规划，仍不可达时空载退出且可重试', flush=True)

    def check_attachment(self, mode, reachable_candidate=False):
        obj = self.publish_object('red_cube', 0.32, -0.08, self.dimensions[2] / 2)
        goal = PickPlace.Goal()
        goal.object_id = obj.object_id
        goal.class_id = obj.class_id
        goal.object_pose.header.frame_id = 'base_link'
        goal.object_pose.pose = obj.pose
        goal.object_dimensions = obj.dimensions
        goal.place_pose.header.frame_id = 'base_link'
        goal.place_pose.pose.position.x, goal.place_pose.pose.position.y = 0.26, -0.06
        goal.place_pose.pose.position.z, goal.place_pose.pose.orientation.w = self.dimensions[2] / 2, 1.0
        if mode == 'grasp':
            wrong_object = GraspCandidate(object_id='different_object', width=0.03)
            wrong_object.tcp_pose = copy.deepcopy(goal.object_pose)
            wrong_object.tcp_pose.pose.position.z += 0.005
            wrong_object.tcp_pose.pose.orientation.y = 1.0
            wrong_object.tcp_pose.pose.orientation.w = 0.0
            candidate = GraspCandidate(object_id=obj.object_id, width=0.03)
            candidate.tcp_pose = copy.deepcopy(goal.object_pose)
            candidate.tcp_pose.pose.position.z += 0.013 if reachable_candidate else 0.047
            if reachable_candidate:
                goal.face_yaw_valid = True
                goal.object_pose.pose.orientation.z = goal.place_pose.pose.orientation.z = math.sin(math.pi / 12)
                goal.object_pose.pose.orientation.w = goal.place_pose.pose.orientation.w = math.cos(math.pi / 12)
                candidate.tcp_pose.pose.position.x += 0.008
            candidate.tcp_pose.pose.orientation.y = 1.0
            candidate.tcp_pose.pose.orientation.w = 0.0
            # 错物体候选必须跳过；下一个候选可以用于测试采用或传统降级。
            goal.grasp_candidates = [wrong_object, candidate]

        self.wait(self.pick.server_is_ready, 30, '抓放接口')
        sent = self.pick.send_goal_async(goal)
        self.wait(sent.done, 10, '抓放目标接收')
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('抓放目标被拒绝')
        result = handle.get_result_async()
        attached_seen = False
        cancel_sent = False
        detached = False
        deadline = time.monotonic() + 90
        while not result.done() and time.monotonic() < deadline:
            scene = self.scene()
            attached_seen |= any(item.object.id == obj.object_id and
                                 {'link7', 'link8'}.issubset(item.touch_links)
                                 for item in scene.robot_state.attached_collision_objects)
            if mode == 'cancel' and attached_seen and not cancel_sent:
                request = handle.cancel_goal_async()
                self.wait(request.done, 10, '取消抓放')
                if not request.result().goals_canceling:
                    raise RuntimeError('取消请求未被接受')
                cancel_sent = True
            if mode == 'desync' and attached_seen and not detached:
                # 夹爪仍夹着物块时抽掉 MoveIt 附着，逼近松爪与场景解除不同步的窗口。
                self.detach(obj.object_id)
                detached = True
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result.done():
            raise RuntimeError('抓放动作超时')
        outcome = result.result()
        if outcome is None:
            raise RuntimeError('抓放动作没有返回结果')
        if mode == 'cancel':
            if outcome.status != GoalStatus.STATUS_CANCELED:
                raise RuntimeError(f'取消后的动作状态不正确：{outcome.status}')
            assert outcome.result.holding and not outcome.result.released, outcome.result
        elif mode != 'desync':
            if outcome.status != GoalStatus.STATUS_SUCCEEDED or not outcome.result.success:
                raise RuntimeError(f'抓放动作失败：{outcome}')
            assert (outcome.result.released and not outcome.result.holding
                    and outcome.result.ready_for_next_pick), outcome.result
        if mode == 'desync':
            # 附着被外部抽走时 release() 应幂等自愈：动作照常完成，不把执行器锁死在“带载”。
            if outcome.status != GoalStatus.STATUS_SUCCEEDED or not outcome.result.released \
                    or outcome.result.holding:
                raise AssertionError(
                    f'附着失步后没有自愈：status={outcome.status} {outcome.result}')
            in_world = any(item.id == obj.object_id for item in self.scene().world.collision_objects)
            print(f'自愈后的场景记录：world 中{"仍" if in_world else "已"}有该物块，'
                  f'ready_for_next_pick={outcome.result.ready_for_next_pick}', flush=True)
            moved, response = self.recover()
            if moved or not response.success:
                raise AssertionError(
                    f'失步自愈后不应留下可用恢复目标：moved={moved} {response.message}')
            print('通过：外部抽走附着时幂等自愈，执行器未被锁死', flush=True)
            return
        scene = self.scene()
        if mode == 'cancel':
            if not attached_seen or not any(item.object.id == obj.object_id
                                            for item in scene.robot_state.attached_collision_objects):
                raise AssertionError('取消后没有保留规划场景中的附着物')
            blocked = self.pick.send_goal_async(goal)
            self.wait(blocked.done, 10, '带载时的抓放请求')
            if blocked.result() is None or blocked.result().accepted:
                raise AssertionError('保留负载时不应接收新的抓放请求')
            # 命名运动同样不得把带载手臂移走；拒绝必须归还执行权，否则后续请求永久被拒。
            named = self.named.send_goal_async(MoveToNamed.Goal(target='pose_1'))
            self.wait(named.done, 10, '带载时的命名运动请求')
            if named.result() is None or named.result().accepted:
                raise AssertionError('保留负载时不应接收命名运动请求')
            # 手臂控制器停用时，恢复路径的笛卡尔运动已下发却无法执行；
            # 此时既不能当成功，也不能重发，必须保留负载。
            if not self.switch_arm_controller(False):
                raise RuntimeError('无法停用本次仿真的手臂控制器')
            try:
                unconfirmed_moved, unconfirmed = self.recover()
            finally:
                if not self.switch_arm_controller(True):
                    raise RuntimeError('无法恢复本次仿真的手臂控制器')
            if unconfirmed.success or 'load retained' not in unconfirmed.message:
                raise AssertionError(f'执行未确认时恢复服务不应报告成功：{unconfirmed.message}')
            if unconfirmed_moved:
                raise AssertionError(f'执行未确认时不应移动手臂：{unconfirmed.message}')
            # 保留的恢复目标必须可用：搬运到放置点再松爪，而不是原地开爪。
            moved, response = self.recover()
            if not response.success or not moved:
                raise AssertionError(f'带载取消后恢复目标不可用：success={response.success} '
                                     f'moved={moved} {response.message}')
            scene = self.scene()
        released = next((item for item in scene.world.collision_objects if item.id == obj.object_id), None)
        still_attached = any(item.object.id == obj.object_id
                             for item in scene.robot_state.attached_collision_objects)
        if not attached_seen or released is None or still_attached:
            raise AssertionError('抓放期间没有观察到附着，或释放后场景状态不正确')
        position = released.pose.position
        if abs(position.x - 0.26) > 0.03 or abs(position.y + 0.06) > 0.03:
            raise AssertionError(f'释放后的碰撞盒位置不在目标附近：{position}')
        if mode == 'grasp':
            expected_source = 'graspnet' if reachable_candidate else 'traditional'
            assert outcome.result.grasp_source_used == expected_source, outcome.result
            # 正常放置已清除恢复目标；空载调用恢复服务只开爪、不得移动手臂。
            moved, response = self.recover()
            if not response.success:
                raise RuntimeError(f'空载恢复服务失败：{response.message}')
            if moved:
                raise AssertionError(f'空载调用恢复服务不应移动手臂：{response.message}')
            final = self.scene()
            if any(item.object.id == obj.object_id
                   for item in final.robot_state.attached_collision_objects):
                raise AssertionError('空载恢复服务不应附着物体')
            if not any(item.id == obj.object_id for item in final.world.collision_objects):
                raise AssertionError('空载恢复服务后物体不在世界场景')
        if mode == 'cancel':
            # 恢复服务已确认释放并清除目标；再次调用不应再移动手臂。
            moved, response = self.recover()
            if moved:
                raise AssertionError(f'恢复服务成功后仍留下可用目标：{response.message}')
            # 拒绝带载命名运动时归还了执行权：空载后同一命名运动必须可执行。
            self.action(self.named, MoveToNamed.Goal(target='pose_1'))
        print({'grasp': '通过：正常放置后不留恢复目标，空载调用只开爪',
               'cancel': '通过：带载取消保留可用目标，恢复服务搬运放置后清除'}
              .get(mode), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ros-domain-id', type=int, default=185, help='本次独立测试使用的 ROS 域')
    parser.add_argument('--objects-topic', default='/perception/objects', help='测试使用的视觉物体话题')
    parser.add_argument('--reachable-candidate', action='store_true',
                        help='配合 --grasp 验证错物体候选之后可达候选被采用')
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument('--grasp', action='store_true', help='执行单物块抓放，检查附着、释放与目标清除')
    checks.add_argument('--recovery', action='store_true', help='在附着后取消，检查保留目标可用且用后清除')
    checks.add_argument('--desync', action='store_true',
                        help='抓放途中从 MoveIt 侧抽掉附着，检查释放幂等自愈、不锁死执行器')
    checks.add_argument('--candidate-release', action='store_true',
                        help='检查第一候选松爪受阻时继续尝试可用备选')
    checks.add_argument('--class-alias', action='store_true', help='检查旧跨类形状别名与保留障碍')
    checks.add_argument('--close-plan-failure', action='store_true',
                        help='检查闭爪规划受阻时空载退出且可以继续')
    checks.add_argument('--close-execution-failure', action='store_true',
                        help='检查闭爪执行未确认时保守保留负载')
    checks.add_argument('--cartesian-not-dispatched', action='store_true',
                        help='检查笛卡尔插值失败时只改试自由规划、空载退出并可重试')
    args = parser.parse_args()
    if args.reachable_candidate and not args.grasp:
        parser.error('--reachable-candidate requires --grasp')
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(args.ros_domain_id), ROS_LOCALHOST_ONLY='1')
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain_id), ROS_LOCALHOST_ONLY='1')
    # 不能让测试客户端误连到已经运行的控制器或真实机器人。
    try:
        nodes = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], env=env,
                               capture_output=True, text=True, timeout=10, check=True)
    except (OSError, subprocess.SubprocessError) as error:
        print(f'无法检查测试 ROS 域：{error}', file=sys.stderr)
        return 1
    if nodes.stdout.strip():
        print(f'ROS 域 {args.ros_domain_id} 已有节点，请指定空闲域：\n{nodes.stdout}', file=sys.stderr)
        return 1
    log_dir = ROOT / 'log' / 'planning_scene'
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / f'{time.time_ns()}.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'my_robot_bringup', 'mujoco.launch.py',
             f'launch_config:={ROOT / "config/mujoco_launch.yaml"}', 'headless:=true',
             'with_rviz:=false', 'with_camera:=false', 'with_perception:=false',
             f'objects_topic:={args.objects_topic}'],
            cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = None
        try:
            rclpy.init()
            node = SceneCheck(process, args.objects_topic)
            node.check_world_and_snapshot()
            node.check_collision()
            if args.class_alias:
                node.check_class_alias()
            if args.close_plan_failure:
                node.check_close_plan_failure()
            if args.close_execution_failure:
                node.check_close_execution_failure()
            if args.cartesian_not_dispatched:
                node.check_cartesian_not_dispatched()
                assert 'Cartesian motion was not dispatched; retrying with free planning' \
                    in log_path.read_text(), '笛卡尔未下发时未改试自由规划'
            if args.candidate_release:
                node.check_candidate_release()
                log_text = log_path.read_text()
                assert 'rejected batch rank=1: placement release space blocked' in log_text
                assert 'Grasp red_cube: batch rank=2 ' in log_text
            mode = 'cancel' if args.recovery else 'desync' if args.desync else 'grasp'
            if args.grasp or args.recovery or args.desync:
                node.check_attachment(mode, reachable_candidate=args.reachable_candidate)
            if args.grasp:
                if args.reachable_candidate:
                    text = log_path.read_text()
                    assert 'square side refinement=yes' in text and 'opening-to-face=0.00 deg' in text, \
                        '可达候选没有按方块相对侧面细化'
                else:
                    assert 'TCP vertical offset' in log_path.read_text(), '高空候选未触发高度筛选'
                assert 'candidate object_id does not match the target' in log_path.read_text(), '错物体候选未被拒绝'
            print(f'规划场景测试通过；启动日志：{log_path}', flush=True)
            return 0
        except (AssertionError, OSError, RuntimeError) as error:
            print(f'规划场景测试失败：{error}；启动日志：{log_path}', file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            return 130
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)


if __name__ == '__main__':
    raise SystemExit(main())
