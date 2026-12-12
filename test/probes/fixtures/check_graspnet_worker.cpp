// 无 GPU 的 GraspnetWorker 检查：用真实 fork/exec/协议/超时/回收路径驱动一个替身 Python
// 子进程，覆盖惰性启动、进程复用、每请求新目录、预存输出拒绝、含空格路径、超时、取消、
// 崩溃、断管、畸形/错位/重复/超长回复、缺输出文件、exec 失败、启动日志截断与析构回收。
// 不加载模型，不需要 ROS/GPU。
//
// 由 test/probes/check_graspnet_worker.py 用 g++ 连同真实生产实现
// tools/graspnet/runtime/graspnet_worker.cpp 编译并运行，没有 colcon 目标。
// 替身子进程默认用 /usr/bin/python3，可用 CHECK_PYTHON 覆盖。

#include "graspnet_worker.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <signal.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;
namespace
{
const char * kFakeWorker = R"PY(
import json, os, sys, time

OK = 'OK id=%d items=1 errors=0 elapsed_ms=1.0 load_ms=0.0 warmup_ms=0.0\n'

while True:
    line = sys.stdin.readline()
    if not line:
        break
    request = json.loads(line)
    mode = os.path.basename(request['input']).split('.')[0]
    if mode == 'hang':
        time.sleep(30)
        continue
    if mode == 'crash':
        os._exit(3)
    if mode == 'garbage':
        sys.stdout.write('this is not a reply\n')
        sys.stdout.flush()
        continue
    if mode == 'wrongid':
        sys.stdout.write(OK % (request['id'] + 7))
        sys.stdout.flush()
        continue
    if mode == 'idjunk':
        sys.stdout.write('OK id=%djunk items=1 errors=0 elapsed_ms=1.0 load_ms=0.0 warmup_ms=0.0\n'
                         % request['id'])
        sys.stdout.flush()
        continue
    if mode == 'dupid':
        sys.stdout.write('OK id=%d id=%d items=1\n' % (request['id'], request['id']))
        sys.stdout.flush()
        continue
    if mode == 'longline':
        sys.stdout.write('A' * 70000 + '\n')
        sys.stdout.flush()
        continue
    if mode == 'longnobreak':
        sys.stdout.write('A' * 70000)
        sys.stdout.flush()
        continue
    if mode == 'nofile':
        sys.stdout.write(OK % request['id'])
        sys.stdout.flush()
        continue
    with open(request['proposals'], 'w') as handle:
        handle.write('%s|%s|%s|%s\n' % (request['input'], request['out'], request['proposals'],
                                        request['log']))
    with open(request['log'], 'w') as handle:
        handle.write('log for %s\n' % mode)
    sys.stdout.write(OK % request['id'])
    sys.stdout.flush()
    sys.stderr.write('fake worker handled %s\n' % mode)
    sys.stderr.flush()
)PY";

int failures = 0;
int request_counter = 0;

void check(bool condition, const std::string & name)
{
  std::cout << (condition ? "PASS " : "FAIL ") << name << std::endl;
  if (!condition) {
    ++failures;
  }
}

std::string read_text(const fs::path & path)
{
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

bool alive(pid_t pid)
{
  return pid > 0 && fs::exists(fs::path("/proc") / std::to_string(pid));
}

double seconds_since(const std::chrono::steady_clock::time_point & started)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
}

struct Outcome
{
  bool ok = false;
  std::string error;
  GraspnetWorker::Reply reply;
  fs::path manifest, results, proposals, log;
};

GraspnetWorker::Config make_config(const fs::path & python, const fs::path & script,
  const fs::path & log, double timeout, const std::atomic<bool> * cancel = nullptr)
{
  GraspnetWorker::Config config;
  config.python = python.string();
  config.script = script.string();
  config.log_path = log.string();
  config.top_k = 3;
  config.request_timeout = timeout;
  config.cancel = cancel;
  return config;
}

// 每次请求用一个全新目录（与发布器一致），mode 由 manifest 文件名决定，替身按它切换行为。
Outcome request(GraspnetWorker & worker, const fs::path & base, const std::string & mode)
{
  const fs::path directory = base / std::to_string(++request_counter);
  fs::create_directories(directory);
  Outcome outcome;
  outcome.manifest = directory / (mode + ".json");
  outcome.results = directory / "results.json";
  outcome.proposals = directory / "proposals.txt";
  outcome.log = directory / "predict.log";
  std::ofstream(outcome.manifest) << "{}";
  outcome.ok = worker.run(outcome.manifest.string(), outcome.results.string(),
      outcome.proposals.string(), outcome.log.string(), &outcome.reply, &outcome.error);
  return outcome;
}
}  // namespace

int main()
{
  const fs::path root = fs::temp_directory_path() /
    ("graspnet_worker_check_" + std::to_string(getpid()));
  const fs::path requests = root / "requests";
  fs::create_directories(requests);
  const fs::path script = root / "fake_worker.py";
  std::ofstream(script) << kFakeWorker;
  const char * python_env = std::getenv("CHECK_PYTHON");
  const fs::path python = python_env ? fs::path(python_env) : fs::path("/usr/bin/python3");
  const fs::path log = root / "worker.log";

  std::cout << "python=" << python << " root=" << root << std::endl;

  {
    // 请求目录分配：只新建空目录，已存在的目录/同名文件跳过且不改动，不删除任何东西。
    const fs::path base = root / "fresh";
    fs::create_directories(base / "1");
    std::ofstream(base / "2") << "user file";
    fs::create_directories(base / "3");
    int64_t index = 0;
    std::string error;
    const fs::path created = graspnet_request::create_fresh_dir(base, index, 100, &error);
    check(created == base / "4" && fs::is_directory(created) && error.empty(),
      "fresh request directory skips existing directories and files");
    check(fs::is_directory(base / "1") && fs::is_directory(base / "3"),
      "existing request directories are not touched");
    check(fs::is_regular_file(base / "2") && read_text(base / "2") == "user file",
      "existing non-directory is not touched");
    check(graspnet_request::create_fresh_dir(base, index, 100, &error) == base / "5",
      "consecutive requests continue numbering");
    int64_t exhausted = 0;
    const fs::path none = graspnet_request::create_fresh_dir(base, exhausted, 5, &error);
    check(none.empty() && error.find("no free request directory") != std::string::npos,
      "exhausted directory probes are reported instead of reusing a directory");

    // 清理只动本节点拥有的目录；非拥有目录与 keep=0 都保留。
    const fs::path prune_root = root / "prune";
    for (const char * name : {"1", "2", "3", "user_dir"}) {
      fs::create_directories(prune_root / name);
    }
    std::deque<fs::path> owned{prune_root / "1", prune_root / "2", prune_root / "3"};
    graspnet_request::prune_owned_dirs(owned, 2);
    check(!fs::exists(prune_root / "1") && fs::exists(prune_root / "2") &&
      fs::exists(prune_root / "3"), "pruning removes only the oldest owned request directory");
    check(fs::exists(prune_root / "user_dir"), "pruning leaves directories it does not own");
    std::deque<fs::path> kept{prune_root / "2", prune_root / "3"};
    graspnet_request::prune_owned_dirs(kept, 0);
    check(fs::exists(prune_root / "2") && fs::exists(prune_root / "3"),
      "keep_work_dirs=0 keeps every owned directory");

    // 首次启动时工作根目录不存在也要能用（旧行为会建父目录）。
    const fs::path new_root = root / "missing_root";
    int64_t fresh = 0;
    const fs::path made = graspnet_request::create_fresh_dir(new_root, fresh, 3, &error);
    check(made == new_root / "1" && fs::is_directory(made),
      "missing work root is created for the first request");
  }

  {
    // 惰性启动：构造不产生进程。
    GraspnetWorker worker(make_config(python, script, log, 5.0));
    check(!worker.running(), "construction does not start the worker");
    const Outcome first = request(worker, requests, "ok");
    check(first.ok, "first request succeeds");
    check(worker.pid() > 0, "worker process exists after the first request");
    const pid_t pid = worker.pid();
    const Outcome second = request(worker, requests, "ok");
    check(second.ok && worker.pid() == pid, "second request reuses the same worker process");
    check(first.proposals != second.proposals && fs::exists(first.proposals) &&
      fs::exists(second.proposals), "repeated requests use their own new directories");
    const auto expected = [](const Outcome & outcome) {
        return outcome.manifest.string() + "|" + outcome.results.string() + "|" +
               outcome.proposals.string() + "|" + outcome.log.string() + "\n";
      };
    check(read_text(first.proposals) == expected(first), "first proposals belong to its request");
    check(read_text(second.proposals) == expected(second),
      "second proposals are not the first result");
    check(fs::exists(first.log) && read_text(first.log) == "log for ok\n",
      "per-request log path is delivered to the worker");
    const Outcome spaced = request(worker, root / "dir with spaces", "ok");
    check(spaced.ok, "paths with spaces are accepted without a shell");
    check(read_text(spaced.proposals) == expected(spaced),
      "worker receives paths with spaces verbatim");
  }

  {
    // 启动日志每次启动截断，不会因常驻进程无限增长。
    std::ofstream(log) << std::string(200000, 'X');
    GraspnetWorker worker(make_config(python, script, log, 5.0));
    check(request(worker, requests, "ok").ok, "worker used before startup-log check");
    check(fs::file_size(log) < 4096, "startup log is truncated on every spawn");
  }

  {
    // 预存输出：目录里已有 results/proposals 时拒绝，且不发请求、不启动进程、不改动文件。
    GraspnetWorker worker(make_config(python, script, log, 5.0));
    const fs::path directory = requests / "prestored";
    fs::create_directories(directory);
    std::ofstream(directory / "manifest.json") << "{}";
    std::ofstream(directory / "results.json") << "{}";
    std::ofstream(directory / "proposals.txt") << "STALE\n";
    GraspnetWorker::Reply reply;
    std::string error;
    const bool ok = worker.run((directory / "manifest.json").string(),
        (directory / "results.json").string(), (directory / "proposals.txt").string(),
        (directory / "predict.log").string(), &reply, &error);
    check(!ok && error.find("already exists") != std::string::npos,
      "pre-existing outputs are rejected");
    check(!worker.running(), "rejected pre-existing outputs do not start the worker");
    check(read_text(directory / "proposals.txt") == "STALE\n",
      "rejected request leaves the pre-existing file untouched");
    fs::remove(directory / "proposals.txt");
    error.clear();
    const bool only_results = worker.run((directory / "manifest.json").string(),
        (directory / "results.json").string(), (directory / "proposals.txt").string(),
        (directory / "predict.log").string(), &reply, &error);
    check(!only_results && error.find("results.json") != std::string::npos,
      "a pre-existing results file alone is rejected");
    check(request(worker, requests, "ok").ok, "request after a rejected output still works");
  }

  {
    GraspnetWorker worker(make_config(python, script, log, 5.0));
    const Outcome crashed = request(worker, requests, "crash");
    check(!crashed.ok && !crashed.error.empty(), "crashed worker reports an error");
    check(!worker.running(), "crashed worker is reaped");
    const Outcome recovered = request(worker, requests, "ok");
    check(recovered.ok, "request after a crash restarts the worker");
    const pid_t pid = worker.pid();

    const Outcome garbage = request(worker, requests, "garbage");
    check(!garbage.ok && !worker.running(), "malformed reply is rejected and reaped");
    const Outcome after_garbage = request(worker, requests, "ok");
    check(after_garbage.ok && worker.pid() != pid, "request after a malformed reply succeeds");

    const pid_t current = worker.pid();
    const Outcome wrong = request(worker, requests, "wrongid");
    check(!wrong.ok && wrong.error.find("does not match") != std::string::npos,
      "reply with another request id is rejected");
    check(!worker.running(), "mismatched reply reaps the worker");
    const Outcome after_wrong = request(worker, requests, "ok");
    check(after_wrong.ok && worker.pid() != current,
      "request after a mismatched reply restarts the worker");

    for (const auto & mode : {"idjunk", "dupid"}) {
      const Outcome outcome = request(worker, requests, mode);
      check(!outcome.ok && outcome.error.find("id") != std::string::npos,
        std::string("reply is rejected for ") + mode);
      check(!worker.running(), std::string("rejected reply reaps the worker: ") + mode);
    }

    for (const auto & mode : {"longline", "longnobreak"}) {
      const Outcome outcome = request(worker, requests, mode);
      check(!outcome.ok && outcome.error.find("protocol limit") != std::string::npos,
        std::string("over-long reply is rejected: ") + mode);
      check(!worker.running(), std::string("over-long reply reaps the worker: ") + mode);
    }

    const Outcome nofile = request(worker, requests, "nofile");
    check(!nofile.ok && nofile.error.find("no readable proposals file") != std::string::npos,
      "ok reply without a proposals file is rejected");
    check(!worker.running(), "missing output reaps the worker");
  }

  {
    // 超时：请求在 request_timeout 内失败，子进程被回收，随后可恢复。
    GraspnetWorker worker(make_config(python, script, log, 1.0));
    const auto started = std::chrono::steady_clock::now();
    const Outcome hung = request(worker, requests, "hang");
    const double elapsed = seconds_since(started);
    check(!hung.ok && hung.error.find("timeout") != std::string::npos,
      "hung request fails with a timeout");
    check(elapsed < 6.0, "hung request is bounded by request_timeout plus the kill grace");
    check(!worker.running(), "timed-out worker is reaped");
    check(request(worker, requests, "ok").ok, "request after a timeout restarts the worker");
  }

  {
    // 取消：节点关停时中断等待，不需要等到请求超时。
    std::atomic<bool> running{true};
    GraspnetWorker worker(make_config(python, script, log, 20.0, &running));
    check(request(worker, requests, "ok").ok, "cancelled worker starts normally");
    Outcome hung;
    const auto started = std::chrono::steady_clock::now();
    std::thread caller([&]() {hung = request(worker, requests, "hang");});
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    running = false;
    caller.join();
    check(!hung.ok && hung.error.find("cancel") != std::string::npos,
      "cancellation interrupts the wait");
    check(seconds_since(started) < 6.0, "cancellation does not block until the request timeout");
    check(!worker.running(), "cancelled worker is reaped");
  }

  {
    // exec 失败：立即报错，不留下进程，也不挂起。
    GraspnetWorker worker(make_config(root / "missing_python", script, log, 5.0));
    const auto started = std::chrono::steady_clock::now();
    const Outcome failed = request(worker, requests, "ok");
    check(!failed.ok && !failed.error.empty(), "worker start failure is reported");
    check(seconds_since(started) < 3.0, "worker start failure does not hang");
  }

  {
    // 子进程在两次请求之间自行退出：下一次请求前非阻塞回收，不留僵尸并重新启动。
    GraspnetWorker worker(make_config(python, script, log, 5.0));
    check(request(worker, requests, "ok").ok, "worker used before idle-exit check");
    const pid_t stale = worker.pid();
    kill(stale, SIGKILL);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const Outcome recovered = request(worker, requests, "ok");
    check(recovered.ok, "request after an idle worker exit restarts the worker");
    check(worker.pid() != stale, "restarted worker has a new process id");
    check(!alive(stale), "idle-exited worker is reaped instead of left as a zombie");
  }

  {
    // 析构回收：正常请求后关闭 stdin 让子进程退出，waitpid 回收，/proc 条目消失。
    pid_t pid = -1;
    {
      GraspnetWorker worker(make_config(python, script, log, 5.0));
      check(request(worker, requests, "ok").ok, "worker used before destructor check");
      pid = worker.pid();
      check(alive(pid), "worker is alive before destruction");
    }
    const auto started = std::chrono::steady_clock::now();
    while (alive(pid) && seconds_since(started) < 3.0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    check(!alive(pid), "destructor reaps the worker without leaving a zombie");
  }

  fs::remove_all(root);
  std::cout << (failures ? "FAILURES: " + std::to_string(failures) : std::string("ALL CHECKS PASSED"))
            << std::endl;
  return failures == 0 ? 0 : 1;
}
