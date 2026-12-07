#!/usr/bin/env python3
"""隔离域中的调度逻辑测试；使用合成观测和模拟执行器，不证明物理抓取。"""
import argparse
import copy
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from my_robot_interface.action import MoveToNamed, PickPlace, SortObjects
from my_robot_interface.msg import DetectedObject, DetectedObjectArray, GraspCandidate, GraspCandidateArray
from std_srvs.srv import Trigger
import yaml

ROOT = Path(__file__).resolve().parents[2]


def obj(name, color, x, y, z=0.005):
    o = DetectedObject()
    o.object_id, o.color, o.class_id = name, color, color
    o.pose.position.x, o.pose.position.y, o.pose.position.z = x, y, z
    o.pose.orientation.w = 1.0
    o.dimensions.x = o.dimensions.y = o.dimensions.z = 0.01
    return o


class FakeCell(Node):
    def __init__(self):
        super().__init__('adaptive_planner_probe')
        self.lock = threading.RLock()
        self.scene, self.calls = [], []
        self.behavior = lambda goal, attempt: 'success'
        self.filter_frame = None
        self.recoveries = 0
        self.recovery_fails = False
        self.frame_count = 0
        self.issues = []
        self.group = ReentrantCallbackGroup()
        self.publisher = self.create_publisher(DetectedObjectArray, '/verification/objects', 10)
        self.candidates = self.create_publisher(GraspCandidateArray, '/grasp/candidates', 10)
        self.create_timer(0.03, self.publish, callback_group=self.group)
        self.named = ActionServer(self, MoveToNamed, '/manipulation/move_to_named', self.move_named,
                                  callback_group=self.group, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.pick = ActionServer(self, PickPlace, '/manipulation/pick_place', self.execute,
                                 callback_group=self.group, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_service(Trigger, '/manipulation/release_held_object', self.recover, callback_group=self.group)
        self.client = ActionClient(self, SortObjects, '/sorting/sort_objects', callback_group=self.group)
        self.pending = None

    def publish(self):
        msg = DetectedObjectArray()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            self.frame_count += 1
            msg.objects = copy.deepcopy(self.scene)
            msg.issues = list(self.issues)
            if self.filter_frame is not None and not self.filter_frame(msg):
                return
        self.publisher.publish(msg)

    def move_named(self, handle):
        handle.succeed()
        return MoveToNamed.Result(success=True)

    def move_object(self, goal):
        for o in self.scene:
            if o.object_id == goal.object_id:
                o.pose = copy.deepcopy(goal.place_pose.pose)

    def execute(self, handle):
        goal = handle.request
        with self.lock:
            self.calls.append(copy.deepcopy(goal))
            attempt = sum(g.object_id == goal.object_id for g in self.calls)
            outcome = self.behavior(goal, attempt)
            if outcome == 'holding':
                self.pending = copy.deepcopy(goal)
            elif outcome in ('success', 'success_new_id'):
                self.move_object(goal)
                if outcome == 'success_new_id':
                    next(o for o in self.scene if o.object_id == goal.object_id).object_id += '_placed'
        time.sleep(0.03)
        result = PickPlace.Result()
        result.success = outcome in ('success', 'success_new_id', 'empty')
        result.released = result.success
        result.holding = outcome == 'holding'
        # 真实执行器在预检前提错误时尚未张爪，ready_for_next_pick 为假。
        result.ready_for_next_pick = not result.holding and outcome != 'precondition'
        result.unreachable_placement = outcome in (
            'unreachable', 'pre_grasp_ik', 'place_ik', 'release_space')
        result.precheck_failure = {
            'unreachable': PickPlace.Result.PRECHECK_PRE_GRASP_IK,
            'pre_grasp_ik': PickPlace.Result.PRECHECK_PRE_GRASP_IK,
            'place_ik': PickPlace.Result.PRECHECK_PLACE_IK,
            'release_space': PickPlace.Result.PRECHECK_RELEASE_SPACE,
            'precondition': PickPlace.Result.PRECHECK_PRECONDITION,
        }.get(outcome, PickPlace.Result.PRECHECK_NONE)
        result.message = outcome
        if result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    def recover(self, _, response):
        with self.lock:
            self.recoveries += 1
            if self.recovery_fails:
                response.success = False
                response.message = 'simulated recovery blocked'
                return response
            if self.pending:
                self.move_object(self.pending)
                self.pending = None
        response.success = True
        return response


def wait(condition, timeout, process=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        if process is not None and process.poll() is not None:
            raise AssertionError(f'planner exited: {process.returncode}')
        time.sleep(0.02)
    raise AssertionError('Probe timed out')


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run_case(cell, name, scene, behavior=None, overrides=None, expected=None, cancel_when=None,
             colors=None, issues=None, legacy_colors=None, candidate_drift=None, candidate_delay=0.0,
             filter_frame=None):
    params = dict(objects_topic='/verification/objects', observation_target='',
                  end_effector_frame='base_link', observation_settle_time=0.02,
                  idle_timeout=0.35, verification_timeout=0.25, slot_tolerance=0.01,
                  max_observation_age=1.0)
    params.update({'classes.1.place_slots': [0.26, -0.06, 0.005, 0.34, -0.06, 0.005],
                   'classes.2.place_slots': [0.26, 0.0, 0.005, 0.34, 0.0, 0.005],
                   'classes.3.place_slots': [0.26, 0.06, 0.005, 0.34, 0.06, 0.005]})
    for key, value in (overrides or {}).items():
        if value is None:
            params.pop(key, None)
        else:
            params[key] = value
    logs = ROOT / 'log/adaptive_planner'
    logs.mkdir(parents=True, exist_ok=True)
    config, log = logs / f'{name}.yaml', logs / f'{name}.log'
    config.write_text(yaml.safe_dump({'task_planner': {'ros__parameters': params}}))
    with cell.lock:
        cell.scene, cell.calls = copy.deepcopy(scene), []
        cell.behavior = behavior or (lambda goal, attempt: 'success')
        cell.filter_frame = filter_frame
        cell.pending, cell.recoveries, cell.frame_count = None, 0, 0
        cell.issues = list(issues or [])
    with log.open('w') as output:
        process = subprocess.Popen([str(ROOT / 'install/my_robot_planner/lib/my_robot_planner/task_planner'),
                                    '--ros-args', '--params-file', str(config)],
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait(cell.client.server_is_ready, 10, process)
            batch = None
            if candidate_drift is not None:
                wait(lambda: cell.candidates.get_subscription_count() > 0, 5, process)
                batch = GraspCandidateArray(object_id=scene[0].object_id)
                batch.header.stamp = cell.get_clock().now().to_msg()
                batch.observed_center.header = copy.deepcopy(batch.header)
                batch.observed_center.header.frame_id = 'base_link'
                batch.observed_center.point = copy.deepcopy(scene[0].pose.position)
                batch.observed_center.point.x -= candidate_drift
                candidate = GraspCandidate(object_id=batch.object_id)
                candidate.tcp_pose.header = batch.observed_center.header
                candidate.tcp_pose.pose = scene[0].pose
                batch.candidates = [candidate]
                if not candidate_delay:
                    cell.candidates.publish(batch)
            goal = SortObjects.Goal()
            goal.class_order = colors or []
            if legacy_colors is not None:
                goal.color_order = legacy_colors
            sent = cell.client.send_goal_async(goal)
            wait(sent.done, 5, process)
            handle = sent.result()
            assert handle.accepted, name
            result = handle.get_result_async()
            if candidate_delay:
                time.sleep(candidate_delay)
                assert not cell.calls, 'Planner dispatched before the first-candidate wait'
                if batch is not None:
                    cell.candidates.publish(batch)
            if cancel_when:
                wait(lambda: cancel_when(cell), 12, process)
                canceled = handle.cancel_goal_async()
                wait(canceled.done, 5, process)
            wait(result.done, 15, process)
            outcome = result.result()
            if cancel_when:
                assert outcome.status == GoalStatus.STATUS_CANCELED, outcome
            elif expected is not None:
                assert outcome.result.success == expected, (name, outcome.result)
            calls = copy.deepcopy(cell.calls)
            print(f'PASS {name}: {[g.object_id for g in calls]} | {outcome.result.message}', flush=True)
            return calls, outcome.result
        finally:
            stop(process)
            time.sleep(0.2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ros-domain-id', type=int, default=186)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain_id), ROS_LOCALHOST_ONLY='1')
    existing = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], capture_output=True, text=True,
                              timeout=10, check=True)
    if existing.stdout.strip():
        raise RuntimeError('Test domain already occupied; select another domain')
    rclpy.init()
    cell = FakeCell()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(cell)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        red = obj('red_1', 1, 0.32, -0.12)
        green = obj('green_1', 2, 0.32, 0.04)
        blue = obj('blue_1', 3, 0.32, 0.12)
        for drift, accepted in ((0.005, True), (0.035, False)):
            calls, _ = run_case(cell, f'candidate_drift_{drift}', [red], expected=True, candidate_drift=drift)
            assert len(calls) == 1 and bool(calls[0].grasp_candidates) == accepted
        first_wait = {'grasp_candidate_first_wait': 0.6}
        calls, _ = run_case(cell, 'first_candidate_arrives', [red], overrides=first_wait,
                            candidate_drift=0.005, candidate_delay=0.25, expected=True)
        assert len(calls) == 1 and calls[0].grasp_candidates
        calls, _ = run_case(cell, 'first_candidate_timeout', [red, green], overrides=first_wait,
                            candidate_delay=0.25, expected=True)
        assert len(calls) == 2 and not any(call.grasp_candidates for call in calls)
        calls, _ = run_case(cell, 'first_candidate_ready_other_object', [green, red], overrides=first_wait,
                            candidate_drift=0.005, expected=True)
        assert [call.object_id for call in calls] == ['green_1', 'red_1'] and calls[0].grasp_candidates
        calls, _ = run_case(cell, 'multi', [red, obj('red_2', 1, 0.32, -0.04), green, blue], expected=True)
        assert len(calls) == 4 and [g.object_id for g in calls[:2]] == ['red_2', 'red_1']
        assert calls[0].place_pose.pose.position != calls[1].place_pose.pose.position
        calls, _ = run_case(cell, 'missing_blue', [red, green], expected=True)
        assert len(calls) == 2
        calls, _ = run_case(cell, 'retry', [red, green],
                            lambda g, n: 'failure' if g.object_id == 'red_1' and n < 3 else 'success', expected=True)
        assert [g.object_id for g in calls] == ['red_1', 'red_1', 'red_1', 'green_1']
        calls, _ = run_case(cell, 'exhausted', [red, green],
                            lambda g, n: 'failure' if g.object_id == 'red_1' else 'success', expected=False)
        assert len(calls) == 4 and calls[-1].object_id == 'green_1'
        calls, _ = run_case(cell, 'unreachable_slot', [red],
                            lambda g,n: 'unreachable' if g.place_pose.pose.position.x == 0.26 else 'success', expected=True)
        assert len(calls)==2 and calls[1].place_pose.pose.position.x==0.34
        # 松爪空间受阻同样切换候选。
        calls, _ = run_case(cell, 'release_space_slot', [red],
                            lambda g,n: 'release_space' if g.place_pose.pose.position.x == 0.26 else 'success', expected=True)
        assert len(calls)==2 and calls[1].place_pose.pose.position.x==0.34
        # 唯一候选被预检拒绝：按候选上限重试后停止，报告原因而不是“区域已满”。
        calls, outcome = run_case(cell, 'candidate_retry_limit', [red], lambda g,n: 'pre_grasp_ik',
                                  overrides={'classes.1.place_slots': [0.26, -0.06, 0.005],
                                             'on_slots_full': 'finish'}, expected=False)
        assert len(calls)==2, len(calls)
        assert 'rejected by precheck' in outcome.message, outcome.message
        assert 'Placement area full' not in outcome.message
        assert '[candidate pre_grasp_ik:2]' in outcome.message, outcome.message

        # 环境变化后重评被拒候选。
        def moved_after_reject(goal, attempt):
            if attempt == 1:
                cell.scene[0].pose.position.x -= 0.03
                return 'place_ik'
            return 'success'
        calls, _ = run_case(cell, 'candidate_scene_reeval', [red], moved_after_reject,
                            overrides={'classes.1.place_slots': [0.26, -0.06, 0.005]}, expected=True)
        assert len(calls)==2, len(calls)

        # 前提错误不消耗抓取次数、不调用恢复服务；条件恢复后完成。
        calls, _ = run_case(cell, 'precondition_retry', [red],
                            lambda g,n: 'precondition' if n==1 else 'success', expected=True)
        assert len(calls)==2 and cell.recoveries==0
        calls, outcome = run_case(cell, 'precondition_exhausted', [red], lambda g,n: 'precondition',
                                  expected=False)
        assert len(calls)==3, len(calls)
        assert 'skipped_targets=1' in outcome.message and 'precondition' in outcome.message

        # 单点规则被拒：报告“无备选目标”，不得冒充“区域已满”。
        single={'place_position_modes':['absolute']*3, 'place_positions.1':[0.26,-0.06,0.005],
                'on_slots_full':'finish'}
        calls, outcome = run_case(cell, 'single_point_rejected', [red], lambda g,n: 'place_ik',
                                  overrides=single, expected=False)
        assert 'no alternative target' in outcome.message, outcome.message
        assert 'Placement area full' not in outcome.message

        # 绝对区域：同类多物体按半径升序填格。
        region={'place_position_modes':['absolute']*3,
                'place_regions.1':[0.26,-0.06,0.34,-0.06,0.005]}
        calls,_=run_case(cell,'rules_region_multi',
                         [obj('red_1',1,0.30,-0.14),obj('red_2',1,0.32,-0.10),obj('red_3',1,0.34,-0.02)],
                         overrides=region,expected=True)
        xs=[round(g.place_pose.pose.position.x,6) for g in calls]
        assert xs==[0.26,0.30,0.34], xs
        assert all(abs(g.place_pose.pose.position.y+0.06)<1e-9 for g in calls)
        # 被预检拒绝的候选达上限后换下一个；单候选上限调成 1 时两次调用完成。
        calls,_=run_case(cell,'rules_region_skip_rejected',[obj('red_1',1,0.32,-0.12)],
                         lambda g,n:'place_ik' if abs(g.place_pose.pose.position.x-0.26)<1e-6 else 'success',
                         overrides={**region,'max_candidate_attempts':1},expected=True)
        assert [round(g.place_pose.pose.position.x,6) for g in calls]==[0.26,0.30], calls
        # 全部候选被拒：按候选上限结束，原因不是“区域已满”。
        calls,outcome=run_case(cell,'rules_region_exhausted',[obj('red_1',1,0.32,-0.12)],lambda g,n:'place_ik',
                               overrides={**region,'max_candidate_attempts':1,'on_slots_full':'finish'},expected=False)
        assert len(calls)==3, len(calls)
        assert 'rejected by precheck' in outcome.message and 'Placement area full' not in outcome.message
        # 已在候选位的物体占位，后续物体换下一格。
        calls,_=run_case(cell,'rules_region_occupied',
                         [obj('already_sorted',1,0.26,-0.06),obj('red_1',1,0.32,-0.12)],
                         overrides=region,expected=True)
        assert len(calls)==1 and round(calls[0].place_pose.pose.position.x,6)==0.30, calls
        # 区域类与点类混合：点类仍按物体冻结目标，保留尺寸预留检查。
        mixed={**region,'place_positions.2':[0.30,0.06,0.005]}
        calls,_=run_case(cell,'rules_region_mixed',[green,red],overrides=mixed,expected=True)
        targets={(round(g.place_pose.pose.position.x,6),round(g.place_pose.pose.position.y,6)) for g in calls}
        assert targets=={(0.26,-0.06),(0.30,0.06)}, targets
        # 场景持续变化也只为每个候选复活有限次，避免冻结目标的无限重试。
        def reject_and_move(goal,attempt):
            cell.scene[0].pose.position.x+=0.02
            return 'pre_grasp_ik'
        calls,_=run_case(cell,'rules_region_reeval_cap',[obj('red_1',1,0.32,-0.12)],reject_and_move,
                         overrides={**region,'max_candidate_attempts':1,'max_candidate_reevaluations':1,
                                    'on_slots_full':'finish'},expected=False)
        assert len(calls)==6, len(calls)
        # 区域放置后暂时漏检：点类目标仍不得与预留位置重叠。
        mixed_hidden={'place_position_modes':['absolute']*3,
                      'place_regions.1':[0.30,-0.06,0.34,-0.06,0.005],
                      'place_positions.2':[0.30,-0.06,0.005],
                      'placement_verification':'motion','on_slots_full':'finish'}
        def hide_placed(goal,attempt):
            cell.scene=[o for o in cell.scene if o.object_id!=goal.object_id]
            return 'success'
        calls,outcome=run_case(cell,'rules_mixed_hidden_point',[red,green],hide_placed,
                               overrides=mixed_hidden,expected=False)
        assert len(calls)==1, len(calls)
        # 反向：点规则放置后漏检，区域候选要避开它的预留位置。
        calls,_=run_case(cell,'rules_mixed_hidden_region',[red,green],hide_placed,
                         overrides=mixed_hidden,colors=[2,1],expected=True)
        assert [round(g.place_pose.pose.position.x,6) for g in calls]==[0.30,0.34], calls
        # 短区域数组在索引前被拒绝：Planner 继续运行并跳过该类别。
        calls,outcome=run_case(cell,'rules_region_short_array',[red],
                               overrides={'place_position_modes':['absolute']*3,
                                          'place_regions.1':[0.30,-0.06]},expected=False)
        assert not calls and 'no applicable placement rule' in outcome.message, outcome.message
        calls, _ = run_case(cell, 'empty_grasp', [red], lambda g, n: 'empty' if n == 1 else 'success', expected=True)
        assert len(calls) == 2

        def moved(goal, attempt):
            if attempt == 1:
                cell.scene[0].pose.position.x += 0.008
                return 'failure'
            return 'success'
        calls, _ = run_case(cell, 'moved_retry', [red], moved, expected=True)
        assert len(calls) == 2 and calls[1].object_pose.pose.position.x > calls[0].object_pose.pose.position.x
        calls, _ = run_case(cell, 'recovery', [red], lambda g, n: 'holding', expected=True)
        assert len(calls) == 1 and cell.recoveries == 1
        calls, _ = run_case(cell, 'overlapping_regions', [obj('already_sorted', 1, 0.26, -0.06), red], expected=True)
        assert len(calls) == 1 and calls[0].place_pose.pose.position.x == 0.34
        calls, _ = run_case(cell, 'swapped_colors', [obj('red_1', 1, 0.26, 0.0),
                            obj('green_1', 2, 0.26, -0.06)], expected=True)
        assert len(calls) == 2 and calls[0].place_pose.pose.position.x == 0.34
        calls, _ = run_case(cell, 'roi', [red, blue], overrides={
            'workspace_min': [0.30, -0.15, 0.0], 'workspace_max': [0.40, 0.0, 0.10]}, expected=True)
        assert [g.object_id for g in calls] == ['red_1']

        def reappear(goal, attempt):
            if goal.object_id == 'red_1' and attempt == 1:
                cell.scene = [o for o in cell.scene if o.object_id != 'red_1']
                return 'failure'
            if goal.object_id == 'green_1':
                cell.scene += [copy.deepcopy(red), copy.deepcopy(blue)]
            return 'success'
        calls, _ = run_case(cell, 'reappear_priority', [red, green], reappear, expected=True)
        assert [g.object_id for g in calls] == ['red_1', 'green_1', 'red_1', 'blue_1']
        calls, _ = run_case(cell, 'watch_cancel', [], overrides={'finish_mode': 'watch'},
                            cancel_when=lambda _: cell.frame_count >= 30)
        assert not calls
        calls, _ = run_case(cell, 'full_wait', [red, obj('blocker', 2, 0.26, -0.06)], colors=[1], overrides={
            'classes.1.place_slots': [0.26, -0.06, 0.005]},
            cancel_when=lambda _: cell.frame_count >= 30 and not cell.calls)
        assert not calls
        for policy, expected_order in [('priority', ['red_2', 'red_1', 'red_2']),
                                       ('immediate', ['red_2', 'red_2', 'red_1'])]:
            def shift_failed(goal, attempt):
                if goal.object_id == 'red_2' and attempt == 1:
                    next(o for o in cell.scene if o.object_id == 'red_2').pose.position.x = 0.40
                    return 'failure'
                return 'success'
            calls, _ = run_case(cell, f'retry_{policy}', [red, obj('red_2', 1, 0.32, -0.04)],
                                shift_failed, overrides={'retry_policy': policy}, expected=True)
            assert [g.object_id for g in calls] == expected_order
        cell.recovery_fails = True
        run_case(cell, 'cancel_failed_recovery', [red], lambda g, n: 'holding',
                 cancel_when=lambda _: cell.recoveries >= 1)
        cell.recovery_fails = False
        planner = yaml.safe_load((ROOT/'src/my_robot_planner/config/task_planner.yaml').read_text())['task_planner']['ros__parameters']
        region = {k:v for k,v in planner.items() if k.endswith(('.place_region','.place_position')) or k=='placement_step'}
        region.update({'classes.'+str(c)+'.place_slots':None for c in [1,2,3]})
        for counts in [(0,4,0),(3,1,1),(4,0,0),(0,0,4)]:
            objects=[]
            for color,n in enumerate(counts,1):
                for i in range(n):
                    index=len(objects)
                    objects.append(obj(f'c{color}_{i}',color,0.32+0.06*(index//4),[-0.04,0.04,-0.12,0.12][index%4]))
            calls,_=run_case(cell,'region_'+'_'.join(map(str,counts)),objects,overrides=region,expected=True)
            assert len(calls)==sum(counts), (counts,len(calls))
        relative={'place_position_modes':['relative']*3,
                  **{'place_positions.'+str(c):[-0.05,-0.01,0.0005] for c in [1,2,3]}}
        calls,_=run_case(cell,'relative_xyz',[red],overrides=relative,expected=True)
        p=calls[0].place_pose.pose.position
        assert len(calls)==1 and abs(p.x-0.27)<1e-9 and abs(p.y+0.13)<1e-9 and abs(p.z-0.0055)<1e-9
        mixed={**relative,'place_position_modes':['relative','absolute','absolute'],
               'place_positions.1':[-0.05,-0.06,-0.12]}
        calls,_=run_case(cell,'mixed_xyz',[red],overrides=mixed,expected=True)
        p=calls[0].place_pose.pose.position
        assert abs(p.x-0.27)<1e-9 and p.y==-0.06 and p.z==-0.12
        absolute={**mixed,'place_position_modes':['absolute']*3,'place_positions.1':[0.26,-0.06,-0.12]}
        calls,_=run_case(cell,'absolute_xyz',[red],overrides=absolute,expected=True)
        p=calls[0].place_pose.pose.position
        assert p.x==0.26 and p.y==-0.06 and p.z==-0.12
        calls,_=run_case(cell,'relative_frozen_retry',[red],moved,overrides=relative,expected=True)
        assert len(calls)==2 and calls[0].place_pose.pose==calls[1].place_pose.pose
        assert calls[1].object_pose.pose.position.x>calls[0].object_pose.pose.position.x
        calls,_=run_case(cell,'relative_empty_grasp',[red],lambda g,n:'empty' if n==1 else 'success',
                         overrides=relative,expected=True)
        assert len(calls)==2 and calls[0].place_pose.pose==calls[1].place_pose.pose
        calls,_=run_case(cell,'relative_changed_id',[red],lambda g,n:'success_new_id',overrides=relative,expected=True)
        assert len(calls)==1

        def off_target_new_id(goal, attempt):
            if goal.object_id != 'red_1':
                return 'success'
            cell.move_object(goal)
            released = next(o for o in cell.scene if o.object_id == 'red_1')
            released.object_id = 'red_rediscovered'
            released.pose.position.x -= 0.02
            return 'empty'  # Released at the injected position, not at the nominal target.

        for name, rules in [('relative', relative), ('slot', {})]:
            calls, outcome = run_case(cell, f'{name}_unverified_alias',
                [red, obj('red_2', 1, 0.37, 0.12), green], off_target_new_id,
                overrides={**rules, 'shortage_timeout': 0.8}, expected=False)
            assert [g.object_id for g in calls] == ['red_1', 'red_2', 'green_1']
            assert 'verified/completed=2' in outcome.message and 'unresolved_placements=1' in outcome.message

        for name, rules in [('relative', relative), ('slot', {})]:
            outlier_frame = None

            def arm_outlier(goal, attempt):
                nonlocal outlier_frame
                if goal.object_id == 'green_1':
                    outlier_frame = cell.frame_count + 5  # after red was verified and green released
                return 'success'

            def inject_one_outlier(msg):
                if outlier_frame is None:
                    return True
                if cell.frame_count == outlier_frame:
                    next(o for o in msg.objects if o.object_id == 'red_1').pose.position.x -= 0.025
                # Ensure the planner has time to consume this single frame, not multiple copies.
                return not outlier_frame < cell.frame_count <= outlier_frame + 6

            calls, _ = run_case(cell, f'{name}_verified_single_outlier', [red, green], arm_outlier,
                overrides=rules, expected=True, filter_frame=inject_one_outlier)
            assert [g.object_id for g in calls] == ['red_1', 'green_1']

            def move_verified_object(goal, attempt):
                if goal.object_id == 'green_1':
                    next(o for o in cell.scene if o.object_id == 'red_1').pose.position.x -= 0.025
                return 'success'

            calls, _ = run_case(cell, f'{name}_verified_actually_moved', [red, green], move_verified_object,
                overrides=rules, expected=True)
            assert [g.object_id for g in calls] == ['red_1', 'green_1', 'red_1']
            assert calls[0].place_pose.pose == calls[2].place_pose.pose

        calls,_=run_case(cell,'relative_multi',[red,obj('red_2',1,0.32,-0.04),green],overrides=relative,expected=True)
        assert len(calls)==3 and len({(g.place_pose.pose.position.x,g.place_pose.pose.position.y) for g in calls})==3
        zero={**relative,**{'place_positions.'+str(c):[0.0,0.0,0.0] for c in [1,2,3]}}
        calls,_=run_case(cell,'relative_zero',[red],overrides=zero,expected=True)
        assert not calls
        calls,_=run_case(cell,'relative_blocked',[red,obj('blocker',2,0.27,-0.13)],overrides=relative,colors=[1],
                         cancel_when=lambda _:cell.frame_count>=30 and not cell.calls)
        assert not calls
        # 类别引用/放置规则不完整时，仍处理有完整规则的目标，不回退旧槽位。
        partial={'place_position_modes':['relative']*3,'place_positions.1':[-0.05,-0.01,0.0005]}
        calls,outcome=run_case(cell,'missing_class_rule',[red,green],overrides=partial,expected=False)
        assert [g.object_id for g in calls]==['red_1'] and 'no applicable placement rule' in outcome.message
        unknown=obj('unknown_249',249,0.4,0.12)
        calls,outcome=run_case(cell,'unknown_class',[red,unknown],overrides={**partial,'place_positions.249':[0,0,0]},expected=False)
        assert len(calls)==1 and 'undefined class' in outcome.message
        calls,outcome=run_case(cell,'unknown_rule_no_fallback',[red],overrides={'place_positions.249':[0.2,0.0,0.005]},expected=False)
        assert not calls and 'no applicable placement rule' in outcome.message
        calls,outcome=run_case(cell,'incomplete_perception',[red],overrides=partial,
            issues=['undefined class 10'],expected=False)
        assert len(calls)==1 and 'perception:undefined class 10' in outcome.message

        catalog=yaml.safe_load((ROOT/'src/my_robot_perception/config/object_classes.yaml').read_text())
        fourth=copy.deepcopy(catalog['classes'][0])
        fourth.update(id=250,name='other_red_box')
        catalog['classes'].append(fourth)
        catalog_path=ROOT/'log/adaptive_planner/classes.yaml'
        catalog_path.write_text(yaml.safe_dump(catalog))
        alien=obj('other_red',250,0.4,0.12)
        alien.color=1
        def wrong_class_at_goal(goal,attempt):
            placed=copy.deepcopy(alien)
            placed.pose=copy.deepcopy(goal.place_pose.pose)
            cell.scene=[placed]
            return 'empty'
        calls,outcome=run_case(cell,'same_color_wrong_class',[red],wrong_class_at_goal,
            overrides={**partial,'class_config_override':str(catalog_path)},
            cancel_when=lambda _:len(cell.calls)==1 and cell.frame_count>=35)
        assert len(calls)==1 and 'verified/completed=0' in outcome.message

        alternate=copy.deepcopy(catalog)
        alternate['classes']=alternate['classes'][:3]
        for entry,cid in zip(alternate['classes'],[11,27,42]):
            entry['id']=cid
        alternate_path=ROOT/'log/adaptive_planner/alternate_classes.yaml'
        alternate_path.write_text(yaml.safe_dump(alternate))
        marked=copy.deepcopy(red)
        marked.class_id=11
        custom={'class_config_override':str(alternate_path),'place_positions.11':[-0.05,-0.01,0.0005],
                'place_position_modes':['relative']*3}
        calls,_=run_case(cell,'non_contiguous_class',[marked],overrides=custom,expected=True)
        assert len(calls)==1
        calls,_=run_case(cell,'legacy_color_mapping',[marked],overrides=custom,legacy_colors=[1],expected=True)
        assert len(calls)==1

        large=copy.deepcopy(red)
        large.dimensions.x=0.10
        small=copy.deepcopy(green)
        def hide_released(goal,attempt):
            cell.scene=[o for o in cell.scene if o.object_id!=goal.object_id]
            return 'success'
        calls,_=run_case(cell,'reservation_dimensions',[large,small],hide_released,
            overrides={'place_positions.1':[0.26,0.0,0.005],'place_positions.2':[0.30,0.0,0.005],
                       'slot_clearance':0.0,'placement_verification':'motion'},
            cancel_when=lambda _:len(cell.calls)==1 and cell.frame_count>=30)
        assert len(calls)==1
        # 水平与高度分别在容差内，即使三维合成距离超限也应核验成功。
        def diagonal_error(goal, attempt):
            cell.move_object(goal)
            cell.scene[0].pose.position.x += .009
            cell.scene[0].pose.position.z += .005
            return 'empty'  # 保留手工扰动后的观测，不让模拟执行器再次覆盖位姿。
        calls,_=run_case(cell,'separate_xy_height',[red],diagonal_error,expected=True)
        assert len(calls)==1

        # 高度异常期间保留预留、继续处理绿色目标；恢复观测后核验，不能重复抓红块。
        repair=[]
        def uncertain_height(goal, attempt):
            if goal.object_id=='red_1':
                cell.move_object(goal)
                repair.append(copy.deepcopy(cell.scene[0]))
                cell.scene[0].pose.position.z -= .009
                cell.issues=['class 1: uncertain height below nearby support surface']
                return 'empty'
            else:
                cell.scene[0]=repair[0]
                cell.issues=[]
            return 'success'
        calls,outcome=run_case(cell,'height_uncertain_then_recover',[red,green],uncertain_height,expected=True)
        assert [g.object_id for g in calls]==['red_1','green_1'] and 'verified/completed=2' in outcome.message

        calls,_=run_case(cell,'missing_released_waits',[red],hide_released,
            cancel_when=lambda _:len(cell.calls)==1 and cell.frame_count>=35)
        assert len(calls)==1
        print('All adaptive planner logic probes passed (synthetic observations).', flush=True)
    finally:
        executor.shutdown(timeout_sec=3)
        thread.join(3)
        cell.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
