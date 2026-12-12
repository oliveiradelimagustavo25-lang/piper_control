#!/usr/bin/env python3
"""predict.py --serve 行协议检查：请求解析、id 回传、错误恢复、模型实例只建一次、
每请求日志重定向（协议与日志分流）、含空格路径和退出码，以及真实 `Evaluator` 的
CPU 行为（load_model 只调用一次、每请求按自己的 seed 重置、warmup 只执行一次）。
另有一项用 g++ 编译并运行 `tools/graspnet/runtime/graspnet_worker.cpp` 与
`fixtures/check_graspnet_worker.cpp`，直接检查真实 C++ 监管器（进程无 colcon 目标）。
评测和模型加载都被替换为替身，因此不需要 ROS/GPU。

真实模型加载、前向与候选一致性由 GPU 冒烟（log/v01_impl/）和上述监管器检查覆盖。
"""
import contextlib
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
PREDICT = ROOT/'tools/graspnet/scripts/predict.py'
RUNTIME = ROOT/'tools/graspnet/runtime'
WORKER_FIXTURE = ROOT/'test/probes/fixtures/check_graspnet_worker.cpp'

# 子进程内的引导代码：加载真实 predict.py，只替换 Evaluator 与 evaluate。
BOOTSTRAP = r'''
import importlib.util, sys

spec = importlib.util.spec_from_file_location('predict_serve_check', sys.argv[1])
predict = importlib.util.module_from_spec(spec)
spec.loader.exec_module(predict)
root = sys.argv[2]

class StubEvaluator:
    def __init__(self, weights):
        with open(root + '/instances.txt', 'a') as handle:
            handle.write('init\n')

def stub_evaluate(manifest, evaluator, output, proposals, top_k):
    if manifest.get('boom'):
        raise RuntimeError('simulated inference failure\nsecond line')
    with open(root + '/evaluations.txt', 'a') as handle:
        handle.write('%s|%s|%s|%d\n' % (manifest['items'][0]['id'], output, proposals, top_k))
    open(proposals, 'w').write('BEST 0 body 0 0 0 0 0 0 0 1 0.05 0.9\n')
    print('evaluation noise on stdout')          # 必须进本请求日志，不能进协议
    return [dict(id=item['id']) for item in manifest['items']], dict(load_ms=12.5, warmup_ms=7.5)

predict.Evaluator = StubEvaluator
predict.evaluate = stub_evaluate
sys.exit(predict.serve(predict.Evaluator(root + '/weights.tar'), 3))
'''

PARAMS = dict(sample_mode='masked_voxel', n_points=20000, seed=1, voxel_m=0.001,
              collision_voxel=0.01, width_max=0.07, preferred_tilt_deg=25)


def load_predict():
    spec = importlib.util.spec_from_file_location('predict_check', PREDICT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ServeCheck(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='serve check ')
        self.root = Path(self.tmp.name)
        self.child = subprocess.Popen(
            [sys.executable, '-c', BOOTSTRAP, str(PREDICT), str(self.root)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, bufsize=1)

    def tearDown(self):
        if self.child.poll() is None:
            self.child.kill()
        self.child.wait(timeout=10)
        for stream in (self.child.stdin, self.child.stdout, self.child.stderr):
            if not stream.closed:
                stream.close()
        self.tmp.cleanup()

    def manifest(self, name, **extra):
        path = self.root/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(dict(items=[dict(id=name)], params=PARAMS, **extra)))
        return path

    def send(self, request, raw=None):
        self.child.stdin.write(raw if raw is not None else json.dumps(request) + '\n')
        self.child.stdin.flush()

    def reply(self, timeout=10.0):
        ready, _, _ = select.select([self.child.stdout], [], [], timeout)
        self.assertNotEqual(ready, [], 'worker did not answer within %.1f s' % timeout)
        return self.child.stdout.readline().rstrip('\n')

    def request(self, index, name, **extra):
        manifest = self.manifest(name, **extra)
        directory = manifest.parent
        request = dict(id=index, input=str(manifest),
                       out=str(directory/'results.json'),
                       proposals=str(directory/'proposals.txt'),
                       log=str(directory/'predict.log'))
        self.send(request)
        return self.reply(), directory

    def test_reuses_one_evaluator_and_separates_logs(self):
        first, first_dir = self.request(1, 'first.json')
        self.assertTrue(first.startswith('OK id=1 items=1 errors=0 elapsed_ms='), first)
        self.assertIn('load_ms=12.5', first)
        self.assertIn('warmup_ms=7.5', first)
        second, _ = self.request(2, 'second.json')
        self.assertTrue(second.startswith('OK id=2 items=1 errors=0'), second)
        instances = (self.root/'instances.txt').read_text().split()
        self.assertEqual(len(instances), 1, 'model holder must be constructed once')
        evaluations = (self.root/'evaluations.txt').read_text().splitlines()
        self.assertEqual(len(evaluations), 2)
        self.assertEqual(evaluations[0].split('|')[0], 'first.json')
        self.assertTrue(evaluations[0].endswith('|3'), 'top_k is passed through')
        self.assertTrue((first_dir/'proposals.txt').read_text().startswith('BEST 0 body 0'))
        # 协议端只有回复行；评测的 stdout 输出进本请求日志，不进回复。
        self.assertNotIn('evaluation noise', first)
        self.assertIn('evaluation noise on stdout',
                      (first_dir/'predict.log').read_text())

    def test_paths_with_spaces(self):
        reply, directory = self.request(7, 'dir with spaces/item.json')
        self.assertTrue(reply.startswith('OK id=7'), reply)
        seen = (self.root/'evaluations.txt').read_text().strip().split('|')
        self.assertEqual(seen[0], 'dir with spaces/item.json')
        self.assertIn('dir with spaces', seen[1])
        self.assertEqual(seen[2], str(directory/'proposals.txt'))
        self.assertTrue((directory/'predict.log').is_file())

    def test_requests_need_a_log_path(self):
        manifest = self.manifest('no_log.json')
        directory = manifest.parent
        self.send(dict(id=2, input=str(manifest), out=str(directory/'r.json'),
                       proposals=str(directory/'p.txt')))
        self.assertTrue(self.reply().startswith('ERR id=2 detail=bad request'), 'missing log')
        valid, _ = self.request(3, 'after_log.json')
        self.assertTrue(valid.startswith('OK id=3'), valid)

    def test_bad_request_keeps_worker_alive(self):
        self.send(None, raw='this is not json\n')
        self.assertTrue(self.reply().startswith('ERR id=-1 detail=bad request'),
                        'malformed request')
        self.send(dict(id=3, input=str(self.root/'missing.json'), out='a', proposals='b',
                       log=str(self.root/'x.log')))
        self.assertTrue(self.reply().startswith('ERR id=3 detail=bad request'), 'missing input')
        valid, _ = self.request(4, 'after.json')
        self.assertTrue(valid.startswith('OK id=4'), valid)

    def test_invalid_params_are_rejected_without_reload(self):
        manifest = self.root/'bad_params.json'
        manifest.write_text(json.dumps(dict(items=[dict(id='x')], params={'seed': 1})))
        self.send(dict(id=5, input=str(manifest), out=str(self.root/'r.json'),
                       proposals=str(self.root/'p.txt'), log=str(self.root/'p.log')))
        self.assertTrue(self.reply().startswith('ERR id=5 detail=bad request'), 'invalid params')
        valid, _ = self.request(6, 'after_params.json')
        self.assertTrue(valid.startswith('OK id=6'), valid)

    def test_inference_failure_exits_for_supervisor_restart(self):
        manifest = self.root/'boom.json'
        manifest.write_text(json.dumps(dict(items=[dict(id='x')], params=PARAMS, boom=True)))
        self.send(dict(id=8, input=str(manifest), out=str(self.root/'r.json'),
                       proposals=str(self.root/'p.txt'), log=str(self.root/'p.log')))
        self.assertTrue(self.reply().startswith('ERR id=8 detail=simulated inference failure'),
                        'inference failure')
        self.assertEqual(self.child.wait(timeout=10), 1, 'fatal error exits for a fresh process')
        # 崩溃堆栈留在本请求日志里，而不是启动日志。
        self.assertIn('Traceback', (self.root/'p.log').read_text())

    def test_eof_exits_cleanly(self):
        self.request(9, 'before_eof.json')
        self.child.stdin.close()
        self.assertEqual(self.child.wait(timeout=10), 0)
        startup = self.child.stderr.read()
        self.assertIn('serve: waiting for requests', startup)
        self.assertNotIn('evaluation noise on stdout', startup,
                         'request output must go to the per-request log')

    def test_cli_requires_input_and_out(self):
        for arguments in ([], ['--input', 'x.json'], ['--out', 'y.json']):
            result = subprocess.run([sys.executable, str(PREDICT), *arguments],
                                    capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 2, arguments)
            self.assertIn('--input and --out are required unless --serve', result.stderr)
        result = subprocess.run([sys.executable, str(PREDICT), '--serve', '--input', 'x.json'],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 2)
        self.assertIn('drop --input/--out', result.stderr)


class EvaluatorCheck(unittest.TestCase):
    """真实 Evaluator 的 CPU 行为：只加载一次、每请求重置 seed、warmup 只执行一次。"""

    class FakeCuda:
        def __init__(self, calls):
            self.calls = calls

        def manual_seed_all(self, seed):
            self.calls.append(('cuda_seed', seed))

        def synchronize(self):
            self.calls.append(('synchronize', None))

    class FakeTorch:
        def __init__(self):
            self.calls = []
            self.cuda = EvaluatorCheck.FakeCuda(self.calls)

        def manual_seed(self, seed):
            self.calls.append(('seed', seed))

        @contextlib.contextmanager
        def no_grad(self):
            yield

    def setUp(self):
        self.predict = load_predict()
        self.tmp = tempfile.TemporaryDirectory(prefix='evaluator check ')
        self.loads = []
        self.torch = self.FakeTorch()
        self.forwards = []

        def fake_load_model(weights, seed):
            self.loads.append((str(weights), seed))
            return (self.torch, self.forwards.append, None, None, None, {})

        self.predict.load_model = fake_load_model

    def tearDown(self):
        self.tmp.cleanup()

    def weights_file(self, content=b'weights'):
        path = Path(self.tmp.name)/'weights.tar'
        path.write_bytes(content)
        return str(path)

    def test_model_loads_once_and_resets_seed_per_request(self):
        weights = self.weights_file()
        evaluator = self.predict.Evaluator(weights)
        first = evaluator.model(7)
        self.assertEqual(self.loads, [(weights, 7)], 'model is loaded once')
        self.assertGreater(evaluator.load_ms, 0.0)
        self.assertIs(evaluator.model(9), first, 'the same model state is reused')
        self.assertEqual(self.loads, [(weights, 7)])
        self.assertEqual(self.torch.calls, [('seed', 9), ('cuda_seed', 9)],
                         'each request reseeds from its own seed')
        evaluator.model(11)
        self.assertEqual(evaluator.load_ms, 0.0, 'hot requests report no model load')
        self.assertEqual(self.torch.calls[-2:], [('seed', 11), ('cuda_seed', 11)])

    def test_weight_digest_is_taken_once_from_the_loaded_file(self):
        path = Path(self.weights_file(b'first weights'))
        evaluator = self.predict.Evaluator(str(path))
        evaluator.model(1)
        first = evaluator.weights_sha256
        self.assertEqual(first, hashlib.sha256(b'first weights').hexdigest())
        path.write_bytes(b'replaced weights')   # 运行中替换文件不改已加载模型的指纹
        evaluator.model(2)
        self.assertEqual(evaluator.weights_sha256, first)

    def test_warmup_runs_once_for_the_worker(self):
        evaluator = self.predict.Evaluator(self.weights_file())
        evaluator.model(1)
        net = evaluator.state[1]
        evaluator.warm(net, 'point cloud')
        self.assertEqual(len(self.forwards), 2, 'the first request warms up twice')
        self.assertTrue(evaluator.warmed)
        self.assertGreater(evaluator.warmup_ms, 0.0)
        evaluator.model(2)
        evaluator.warm(net, 'point cloud')
        self.assertEqual(len(self.forwards), 2, 'later requests do not warm up again')
        self.assertEqual(evaluator.warmup_ms, 0.0, 'hot requests report no warmup')


class ValidationCheck(unittest.TestCase):
    def setUp(self):
        self.predict = load_predict()

    def test_validate_params(self):
        self.predict.validate_params(dict(PARAMS), 1)
        for params, top_k in ((dict(PARAMS, seed=1, preferred_tilt_deg=90), 1),
                              (dict(PARAMS, sample_mode='unknown'), 1),
                              (dict(PARAMS, n_points=0), 1),
                              (dict(PARAMS), 0),
                              ({'seed': 1}, 1)):
            with self.assertRaises(ValueError):
                self.predict.validate_params(params, top_k)

    def test_one_line_reply_field(self):
        self.assertEqual(self.predict.one_line(RuntimeError('a\nb  c')), 'a b c')
        self.assertEqual(self.predict.one_line(ValueError('')), 'unknown error')
        self.assertLessEqual(len(self.predict.one_line(ValueError('x'*1000))), 400)


class SupervisorCheck(unittest.TestCase):
    """真实 GraspnetWorker：临时目录里 g++ 编译生产实现与 fixture，不经过 colcon/安装树。"""

    def test_supervisor_contract(self):
        compiler = shutil.which('g++')
        self.assertIsNotNone(compiler, 'requires g++')
        with tempfile.TemporaryDirectory(prefix='graspnet worker check ') as directory:
            binary = Path(directory)/'check_graspnet_worker'
            subprocess.run([
                compiler, '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror',
                '-I', str(RUNTIME),
                str(RUNTIME/'graspnet_worker.cpp'), str(WORKER_FIXTURE), '-o', str(binary),
            ], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=300,
                                    env=dict(os.environ, CHECK_PYTHON=sys.executable))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('ALL CHECKS PASSED', result.stdout)


if __name__ == '__main__':
    unittest.main()
