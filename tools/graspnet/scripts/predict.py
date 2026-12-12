#!/usr/bin/env python3
"""ROS-free offline inference: class-mask sampling, staged metrics and full grasps.

Attribution is a position-based proxy, not a grasp success or Piper TCP check.
Sampling is seeded per item; CUDA extensions may still be nondeterministic.

两个入口共用同一评测路径（validate_params + evaluate）：
- CLI（--input/--out/--proposals）：一个 manifest 一次调用，进程退出即释放模型。
- --serve：常驻进程，stdin 逐行 JSON 请求、stdout 逐行文本回复，模型只加载一次后串行复用。
  回复走启动时 dup 出的协议描述符，之后 fd1 指向 stderr，本脚本和第三方库的 stdout
  输出都只进日志，不会污染协议。
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import traceback

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

BASE = Path(__file__).resolve().parents[1]
STAGES = ('after_nms', 'width_filtered')


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def valid_depth(depth):
    return np.isfinite(depth) & (depth > 0.05) & (depth < 3.0)


def build_cloud(depth, k):
    if depth.ndim != 2 or not all(np.isfinite(k[v]) for v in ('fx', 'fy', 'cx', 'cy')):
        raise ValueError('Expected 2D metre depth and finite intrinsics')
    if k['fx'] <= 0 or k['fy'] <= 0:
        raise ValueError('Focal lengths must be positive')
    v, u = np.indices(depth.shape)
    points = np.stack([(u-k['cx'])*depth/k['fx'], (v-k['cy'])*depth/k['fy'], depth], -1)
    return points[valid_depth(depth)].astype(np.float32)


def voxel_downsample(points, voxel_m):
    if not len(points):
        return points
    keys = np.floor(points / voxel_m).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(index)]


def sample(points, count, rng):
    if not len(points):
        return points
    return points[rng.choice(len(points), count, replace=len(points) < count)]


def item_seed(seed, item_id):
    # Independent of discovery order and --limit; the two clouds use separate RNGs.
    return [seed, int.from_bytes(hashlib.sha256(item_id.encode()).digest()[:4], 'little')]


def postprocess(group, scene, params, detector):
    """Keep each processing stage; GraspGroup.nms returns a NEW group."""
    raw = group.grasp_group_array.copy()
    blocked = (detector(scene, voxel_size=params['collision_voxel']).detect(
        group, approach_dist=params['approach_dist'], collision_thresh=params['collision_thresh'])
        if len(group) else np.zeros(0, dtype=bool))
    group = group[~blocked]
    after_collision = group.grasp_group_array.copy()
    if len(group):
        group = group.nms()
        group.sort_by_score()
    after_nms = group.grasp_group_array.copy()
    width_filtered = after_nms[(after_nms[:, 1] > 0) &
                               (after_nms[:, 1] <= params['width_max'])]
    return dict(raw=raw, after_collision=after_collision, after_nms=after_nms,
                width_filtered=width_filtered)


def evaluate_stage(array, matrix, targets, tol, top_k=1):
    positions = array[:, 13:16] @ matrix[:3, :3].T + matrix[:3, 3]
    attribution = {}
    for body in targets:
        ranks = np.flatnonzero(np.all(np.abs(positions - body['center']) <= tol, axis=1))
        attribution[body['body']] = dict(top1=bool(len(ranks) and ranks[0] == 0),
                                       top5=bool(len(ranks) and ranks[0] < 5),
                                       best_rank=int(ranks[0]) if len(ranks) else None,
                                       # 同一目标的前 K 个归属候选（array 已按 score 降序）：
                                       # top-1 常常偏心或腕部不可达，执行端需要备选。
                                       best_ranks=[int(r) for r in ranks[:max(1, top_k)]])
    rotations = matrix[:3, :3] @ array[:, 4:13].reshape(-1, 3, 3)
    candidates = [dict(rank=i, reference_position_base=positions[i].tolist(),
                       reference_rotation_base=rotations[i].tolist(),
                       approach_base=rotations[i, :, 0].tolist(),
                       width=float(row[1]), score=float(row[0]),
                       height=float(row[2]), depth=float(row[3]))
                  for i, row in enumerate(array[:10])]
    widths = array[:, 1] * 1000
    approach = np.degrees(np.arccos(np.clip(-rotations[:, 2, 0], -1, 1)))
    # 抓取坐标系：+z=接近轴（R 第 0 列）、+x=开合轴（第 1 列）、+y=第 2 列（右手系保持）。
    proposals = []
    for body in targets:
        for rank in attribution[body['body']]['best_ranks']:
            grasp_frame = np.stack([rotations[rank][:, 1], rotations[rank][:, 2],
                                    rotations[rank][:, 0]], axis=1)
            proposals.append(dict(body=body['body'], rank=int(rank),
                                  position=positions[rank].tolist(),
                                  quaternion=Rotation.from_matrix(grasp_frame).as_quat().tolist(),
                                  width=float(array[rank, 1]), score=float(array[rank, 0])))
    return dict(attribution=attribution, candidates_top=candidates, proposals=proposals,
                width_mm=dict(min=float(widths.min()) if len(array) else None,
                              med=float(np.median(widths)) if len(array) else None,
                              max=float(widths.max()) if len(array) else None),
                depth_bins={f'{d:.2f}': int(np.isclose(array[:, 3], d, atol=1e-6, rtol=0).sum())
                            for d in (.01, .02, .03, .04)},
                approach_deg_med=float(np.median(approach)) if len(array) else None)


def online_proposals(arrays, matrix, targets, params, top_k, group_type):
    """Preserve near-vertical alternatives before score-based suppression."""
    tol = params.get('attrib_tol_m', .02)
    threshold = np.cos(np.radians(params['preferred_tilt_deg']))

    def preferred(array, center):
        delta = array[:, 13:16] @ matrix[:3, :3].T + matrix[:3, 3] - center
        approach = array[:, 4:13].reshape(-1, 3, 3)[:, :, 0] @ matrix[:3, :3].T
        return ((-approach[:, 2] >= threshold) & (np.linalg.norm(delta[:, :2], axis=1) <= tol)
                & (np.abs(delta[:, 2]) <= tol))

    result = []
    available = arrays['after_collision']
    generic = arrays['after_nms']
    for target in targets:
        near_vertical = available[preferred(available, target['center'])]
        choices = []
        if len(near_vertical):
            group = group_type(near_vertical).nms()
            group.sort_by_score()
            choices = evaluate_stage(group.grasp_group_array, matrix, [target], tol, top_k)['proposals']
        result.extend(choices)
        remaining = top_k - len(choices)
        if remaining > 0:
            other = generic[~preferred(generic, target['center'])]
            result.extend(evaluate_stage(other, matrix, [target], tol, remaining)['proposals'])
    return result


class Evaluator:
    """模型的一次性加载与串行复用。

    CLI 进程内只评测一个 manifest，`model()` 只调用一次；serve 进程跨请求复用同一个 net。
    每个请求开始都按 CLI 启动时的同一位置重置 torch CPU/CUDA RNG：在线推理路径上没有
    随机采样消费者（见 check_graspnet_worker.py 与 README 的 RNG 说明），重置是防御性对齐。
    """

    def __init__(self, weights):
        self.weights = Path(weights)
        self.state = None
        self.weights_sha256 = None   # 实际加载文件的指纹，只读一次
        self.load_ms = 0.0
        self.warmup_ms = 0.0
        self.warmed = False

    def model(self, seed):
        self.load_ms, self.warmup_ms = 0.0, 0.0
        if self.state is None:
            # 指纹对应本次真正加载的文件；之后权重文件被替换也不改已载入模型的身份。
            self.weights_sha256 = sha256(self.weights)
            started = time.perf_counter()
            self.state = load_model(self.weights, seed)
            self.load_ms = (time.perf_counter()-started)*1000
            return self.state
        torch = self.state[0]
        torch.manual_seed(seed)
        torch.cuda.manual_seed_all(seed)
        return self.state

    def warm(self, net, pc):
        """首个成功点云上的两次预热前向；每个进程只执行一次。

        与 CLI 的 `warmed` 标志一致：生命周期从“进程内首个 item”变成“worker 进程首个请求”。
        """
        if self.warmed:
            return
        torch = self.state[0]
        started = time.perf_counter()
        with torch.no_grad():
            for _ in range(2):
                net({'point_clouds': pc})
        torch.cuda.synchronize()
        self.warmed = True
        self.warmup_ms = (time.perf_counter()-started)*1000


def load_model(weights, seed):
    # Heavy dependencies stay out of reporting and CPU regression checks.
    import torch
    for directory in ('models', 'utils', 'pointnet2', 'knn'):
        sys.path.insert(0, str(BASE/'third_party/graspnet-baseline'/directory))
    from graspnet import GraspNet, pred_decode
    from graspnetAPI import GraspGroup
    from collision_detector import ModelFreeCollisionDetector

    torch.manual_seed(seed)
    if not torch.cuda.is_available():
        raise RuntimeError('CUDA unavailable; check the selected environment and GPU access')
    torch.cuda.manual_seed_all(seed)
    net = GraspNet(0, 300, 12, 4, .05, -.02, [.01, .02, .03, .04], is_training=False)
    checkpoint = torch.load(weights, map_location='cpu', weights_only=True)
    net.load_state_dict(checkpoint['model_state_dict'])
    net.cuda().eval()
    return torch, net, pred_decode, GraspGroup, ModelFreeCollisionDetector, checkpoint


def validate_params(params, top_k):
    """CLI 与 serve 共用的 manifest 参数校验；不合法时抛 ValueError。"""
    if not isinstance(params, dict):
        raise ValueError('manifest params must be an object')
    required = ('seed', 'sample_mode', 'n_points', 'voxel_m', 'collision_voxel', 'width_max')
    missing = [key for key in required if key not in params]
    if missing:
        raise ValueError('manifest params missing: ' + ', '.join(missing))
    if 'preferred_tilt_deg' in params and not 0 < params['preferred_tilt_deg'] < 90:
        raise ValueError('preferred_tilt_deg must be between 0 and 90')
    if params['sample_mode'] not in ('scene_random', 'masked_random', 'masked_voxel'):
        raise ValueError('Unknown sample_mode')
    if (params['n_points'] < 1 or params['voxel_m'] <= 0 or params['collision_voxel'] <= 0 or
            params['width_max'] <= 0 or params.get('collision_points_max', 80000) < 1):
        raise ValueError('Point counts, voxel sizes and width limit must be positive')
    if top_k < 1:
        raise ValueError('top_k must be at least 1')


def evaluate(manifest, evaluator, output_path, proposals_path, top_k):
    """执行一份 manifest 并落盘，返回 (results, timings_ms)。

    模型由 evaluator 持有：CLI 进程内用一次，serve 进程内跨请求复用。样例生成、碰撞、
    NMS、宽度过滤、TOP_K、候选精度和 results/candidates/proposals 布局都与原 CLI 相同。
    """
    params, items = manifest['params'], manifest['items']
    validate_params(params, top_k)
    torch, net, decode, group_type, detector, checkpoint = evaluator.model(params['seed'])
    output = Path(output_path).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    arrays_dir = output.parent/'candidates'
    arrays_dir.mkdir(exist_ok=True)
    meta = dict(schema_version=2, evaluation_scope='class_mask',
                reference_frame_semantics='model grasp reference, NOT calibrated Piper TCP',
                weights=str(evaluator.weights.resolve()),
                weights_sha256=evaluator.weights_sha256,
                epoch=int(checkpoint.get('epoch', -1)), torch=torch.__version__,
                numpy=np.__version__, params=params, n_items=len(items),
                # CLI 兼容字段：首个成功点云上的预热前向次数。serve 模式下每进程只执行一次，
                # 实际耗时用 perf_counter 包住这 2 次前向加 torch.cuda.synchronize() 计入
                # 回复的 warmup_ms（只在该请求非零）。
                warmup_forwards=2, stages=list(STAGES))
    results = []

    def save():
        output.write_text(json.dumps(dict(meta=meta, results=results), indent=1, allow_nan=False))

    save()
    for index, item in enumerate(items):
        identity = {k: item.get(k, '') for k in ('id', 'root', 'run', 'scenario')}
        identity['target_bodies'] = [t['body'] for t in item['targets']]
        seed = item_seed(params['seed'], item['id'])
        rng = np.random.default_rng(seed)
        rng_cloud = np.random.default_rng([*seed, 1])
        t0 = time.perf_counter()
        try:
            if 'depth_raw' in item:
                shape = item['shape']
                depth = np.fromfile(item['depth_raw'], dtype='<f4').reshape(
                    shape[0], shape[1]).astype(np.float32)
            else:
                depth = np.load(item['depth'], allow_pickle=False).astype(np.float32)
            labels = np.array(Image.open(item['labels']))
            if depth.shape != labels.shape:
                raise ValueError('Depth and class label shapes differ')
            matrix = np.asarray(item['M'], dtype=float)
            if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
                raise ValueError('Expected finite 4x4 base-from-camera matrix')
            full = build_cloud(depth, item['K'])
            masked = full[(labels == item['class'])[valid_depth(depth)]]
            points = (full if params['sample_mode'] == 'scene_random' else
                      voxel_downsample(masked, params['voxel_m'])
                      if params['sample_mode'] == 'masked_voxel' else masked)
            points = sample(points, params['n_points'], rng)
            if not len(points):
                raise ValueError('Empty input cloud')
        except (OSError, ValueError, KeyError) as error:
            results.append(dict(identity, error=str(error)))
            save()
            continue
        cloud_ms = (time.perf_counter()-t0)*1000
        pc = torch.from_numpy(points[None]).cuda()
        evaluator.warm(net, pc)
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        with torch.no_grad():
            prediction = net({'point_clouds': pc})
        torch.cuda.synchronize()
        forward_ms = (time.perf_counter()-t0)*1000
        t0 = time.perf_counter()
        group = group_type(decode(prediction)[0].cpu().numpy())
        if params['collision_cloud'] == 'masked':
            scene = masked
        else:
            count = min(params.get('collision_points_max', 80000), len(full))
            scene = full[rng_cloud.choice(len(full), count, replace=False)]
        arrays = postprocess(group, scene, params, detector)
        stages = {stage: evaluate_stage(arrays[stage], matrix, item['targets'],
                                       params.get('attrib_tol_m', .02), top_k)
                  for stage in STAGES}
        online = {}
        if 'preferred_tilt_deg' in params:
            online['online_proposals'] = online_proposals(
                arrays, matrix, item['targets'], params, top_k, group_type)
        post_ms = (time.perf_counter()-t0)*1000
        array_path = arrays_dir/f'{index:05d}.npz'
        # Preserve every candidate at native precision, full rotations and source transform.
        np.savez_compressed(array_path, **arrays, base_from_camera=matrix)
        results.append(dict(identity, sampling_seed=seed,
                            counts=dict(raw=len(arrays['raw']),
                                        collision_blocked=len(arrays['raw'])-len(arrays['after_collision']),
                                        after_collision=len(arrays['after_collision']),
                                        after_nms=len(arrays['after_nms']),
                                        width_pass=len(arrays['width_filtered'])),
                            stages=stages, candidate_arrays=str(array_path.relative_to(output.parent)), **online,
                            timings_ms=dict(cloud=cloud_ms, forward=forward_ms, post=post_ms)))
        save()
        print(f'{index+1}/{len(items)} {item["id"]}: '
              f'NMS={len(arrays["after_nms"])} width={len(arrays["width_filtered"])}', flush=True)
    if proposals_path:
        lines = []
        for index, item in enumerate(items):
            result = results[index]
            if 'error' in result:
                continue
            stamp = float(item.get('stamp', 0.0))
            lines.append(f'ITEM {index} {stamp:.6f} {item["class"]}')
            for entry in result.get('online_proposals', result['stages']['after_nms']['proposals']):
                p, q = entry['position'], entry['quaternion']
                lines.append('BEST {} {} {} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} '
                             '{:.6f} {:.6f} {:.4f} {:.3f}'.format(
                                 index, entry['body'], entry['rank'],
                                 p[0], p[1], p[2], q[0], q[1], q[2], q[3],
                                 entry['width'], entry['score']))
        Path(proposals_path).write_text('\n'.join(lines) + '\n')
        best = sum(1 for line in lines if line.startswith('BEST '))
        print(f'wrote {proposals_path}: {best} proposals', flush=True)
    print(f'wrote {output}: {len(results)} items', flush=True)
    return results, dict(load_ms=evaluator.load_ms, warmup_ms=evaluator.warmup_ms)


def one_line(text, limit=400):
    """把异常压成单行，避免换行或超长文本破坏行协议。"""
    return ' '.join(str(text).split())[:limit] or 'unknown error'


def redirect_log(path):
    """把本次请求的 stdout/stderr 切到每请求日志；协议描述符不受影响。

    父进程只把启动期的 stderr 指向一个每次启动都截断的启动日志，单个文件不会无限增长；
    每请求日志随请求目录由父进程的 keep 机制回收，崩溃堆栈也留在对应目录里。
    """
    handle = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(handle, 2)
    os.dup2(handle, 1)
    os.close(handle)


def serve(evaluator, top_k):
    """常驻模式：stdin 逐行 JSON 请求，stdout 逐行回复；模型加载一次后串行复用。

    推理异常可能污染 CUDA 上下文，回复 ERR 后退出，由父进程重建进程；请求或输入文件
    损坏只回复 ERR 并继续复用现有模型。父进程关闭协议端时读到 EOF 正常退出。
    """
    sys.stdout.flush()
    protocol = os.fdopen(os.dup(sys.stdout.fileno()), 'w', encoding='utf-8', buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    print('serve: waiting for requests; model loads on the first one', file=sys.stderr, flush=True)
    for raw in sys.stdin:
        started = time.perf_counter()
        request_id, reply, fatal = -1, '', False
        try:
            request = json.loads(raw)
            request_id = int(request['id'])
            manifest = json.loads(Path(request['input']).read_text())
            output, proposals = request['out'], request['proposals']
            validate_params(manifest['params'], top_k)
            redirect_log(request['log'])
        except (KeyError, TypeError, ValueError, OSError) as error:
            reply = f'ERR id={request_id} detail=bad request: {one_line(error)}'
        else:
            try:
                results, timings = evaluate(manifest, evaluator, output, proposals, top_k)
            except Exception as error:
                traceback.print_exc()
                reply = f'ERR id={request_id} detail={one_line(error)}'
                fatal = True
            else:
                item_errors = sum(1 for item in results if 'error' in item)
                reply = (f'OK id={request_id} items={len(results)} errors={item_errors} '
                         f'elapsed_ms={(time.perf_counter()-started)*1000:.1f} '
                         f'load_ms={timings["load_ms"]:.1f} '
                         f'warmup_ms={timings["warmup_ms"]:.1f}')
        try:
            protocol.write(reply + '\n')
            protocol.flush()
        except OSError:   # 父进程已关闭协议端：无需继续
            return 0
        if fatal:
            return 1
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', help='manifest JSON；serve 模式从请求字段读取')
    parser.add_argument('--out', help='results.json 路径；serve 模式从请求字段读取')
    parser.add_argument('--proposals', default='',
                        help='行式候选输出（ITEM/BEST，供 ROS 节点零依赖解析）；'
                             '姿态取 after_nms 阶段，参考点语义同 meta 说明')
    parser.add_argument('--weights', default=str(BASE/'models/artifacts/checkpoint-rs.tar'))
    parser.add_argument('--top-k', type=int, default=1, dest='top_k',
                       help='每个目标输出前 K 个归属候选（BEST 行）；ROS 节点用它做候选内选择')
    parser.add_argument('--serve', action='store_true',
                        help='常驻服务：stdin 逐行 JSON 请求、stdout 逐行文本回复；'
                             '模型只加载一次并串行复用（ROS 在线节点）')
    args = parser.parse_args()
    if not Path(args.weights).is_file():
        parser.error('Weights missing; see tools/graspnet/models/README.md or pass --weights')
    if args.top_k < 1:
        parser.error('--top-k must be at least 1')
    if args.serve:
        if args.input or args.out:
            parser.error('--serve reads paths from stdin requests; drop --input/--out')
        return serve(Evaluator(args.weights), args.top_k)
    if not args.input or not args.out:
        parser.error('--input and --out are required unless --serve')
    manifest = json.loads(Path(args.input).read_text())
    try:
        evaluate(manifest, Evaluator(args.weights), args.out, args.proposals, args.top_k)
    except ValueError as error:
        parser.error(str(error))
    return 0


if __name__ == '__main__':
    sys.exit(main())
