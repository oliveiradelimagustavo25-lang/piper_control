// GraspNet 常驻推理子进程监管：惰性启动一个 conda Python 进程（predict.py --serve），
// 串行复用已加载的模型，消除每请求的解释器启动/导入/权重加载/CUDA 预热。
//
// 协议是 socket 上的行式文本，不经过 shell（路径含空格无需转义，也不触发 system() 的
// 全局信号行为）：
//   请求（父 → 子）：{"id": N, "input": <manifest>, "out": <results>, "proposals": <path>,
//                     "log": <本次请求日志>}
//   回复（子 → 父）：OK id=N items=I errors=E elapsed_ms=.. load_ms=.. warmup_ms=..
//                    或 ERR id=N detail=<单行消息>
// 子进程启动期的 stderr 写入 log_path（每次启动截断），每个请求再把 stdout/stderr 切到该请求
// 自己的 log 文件；stdout 只承载协议。
// 超时、取消、崩溃、断管、畸形回复、回包 id 不全或不符、重复字段、输出已存在或不可读时，
// 子进程被终止并由 waitpid 回收（输出已存在属于调用方错误，不惩罚 worker），run() 返回失败
// 且不读取任何输出；下一个请求重新启动进程。
//
// 本文件与 graspnet_worker.cpp 是本工具目录里的纯 POSIX C++ 运行时，只被 ROS 侧的
// grasp_candidate_publisher 使用：src/my_robot_perception/CMakeLists.txt 用相对路径显式
// 编译成包内私有静态库（不导出、不安装），因此编译不需要 Python、模型或 GPU。
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <string>
#include <sys/types.h>
#include <system_error>

// 推理请求工作目录的分配策略（发布器与无 GPU 检查共用）。
//
// 每个请求必须是本次原子新建的空目录：只要同名目录或同名文件已经存在就跳过，绝不删除，
// 也不复用其中的 results/proposals，避免把上一轮或跨重启残留的候选当成当前观测结果。
// 目录号由调用方持有并自增，与请求 seed（manifest 的 seed）互相独立：capture 用全新根目录时
// 两者从 1 开始同步前进，遇到已有目录时目录号跳过而 seed 不变。
namespace graspnet_request
{
inline std::filesystem::path create_fresh_dir(
  const std::filesystem::path & root, int64_t & next_index, int max_probes, std::string * error)
{
  // 首次启动时工作根目录可能不存在；只建目录，不碰已有内容。
  std::error_code root_ec;
  if (!std::filesystem::create_directories(root, root_ec) && root_ec) {
    if (error) {
      *error = "cannot create work root " + root.string() + ": " + root_ec.message();
    }
    return {};
  }
  for (int probe = 0; probe < max_probes; ++probe) {
    const std::filesystem::path dir = root / std::to_string(++next_index);
    std::error_code ec;
    if (std::filesystem::create_directory(dir, ec)) {
      return dir;
    }
    if (ec && ec != std::errc::file_exists) {
      if (error) {
        *error = "cannot create " + dir.string() + ": " + ec.message();
      }
      return {};
    }
  }
  if (error) {
    *error = "no free request directory under " + root.string() + " after " +
      std::to_string(max_probes) + " probes";
  }
  return {};
}

// 只回收调用方亲手创建的请求目录（owned 由调用方维护）；keep == 0 表示全部保留（capture）。
// 不在 owned 里的目录/文件一概不动。
inline void prune_owned_dirs(std::deque<std::filesystem::path> & owned, size_t keep)
{
  while (keep != 0 && owned.size() > keep) {
    std::error_code ec;
    std::filesystem::remove_all(owned.front(), ec);
    owned.pop_front();
  }
}
}  // namespace graspnet_request

class GraspnetWorker
{
public:
  struct Config
  {
    std::string python;          // conda 解释器绝对路径
    std::string script;          // tools/graspnet/scripts/predict.py
    std::string weights;         // 为空时使用 predict.py 默认权重
    std::string log_path;        // 启动期 stderr（每次启动截断，有界）
    int top_k = 1;
    double request_timeout = 60.0;   // 单请求上限秒数，含第一个请求的模型加载
    const std::atomic<bool> * cancel = nullptr;   // 置 false 时中断等待
  };

  struct Reply
  {
    int items = 0;
    int item_errors = 0;
    double elapsed_ms = 0.0;
    double load_ms = 0.0;
    double warmup_ms = 0.0;
  };

  explicit GraspnetWorker(Config config);
  ~GraspnetWorker();
  GraspnetWorker(const GraspnetWorker &) = delete;
  GraspnetWorker & operator=(const GraspnetWorker &) = delete;

  // 必要时启动子进程，发送一次请求并等待回复。失败时返回 false 并填写 error；
  // 失败请求的子进程已被回收（输出已存在属于调用方错误，worker 保持健康），
  // 下一次调用重新启动。不会无限阻塞（受 request_timeout 约束）。
  bool run(const std::string & manifest, const std::string & results,
           const std::string & proposals, const std::string & log,
           Reply * reply, std::string * error);

  bool running() const {return pid_ > 0;}
  pid_t pid() const {return pid_;}

private:
  using Deadline = std::chrono::steady_clock::time_point;

  bool start(std::string * error);
  void stop(bool graceful);
  bool send_line(const std::string & line, Deadline deadline, std::string * error);
  bool read_line(std::string * line, Deadline deadline, std::string * error);
  bool fail(const std::string & message, std::string * error);

  Config config_;
  pid_t pid_ = -1;
  int socket_ = -1;
  unsigned long long next_id_ = 0;
};
