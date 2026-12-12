#include "graspnet_worker.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <fstream>
#include <map>
#include <poll.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace
{
constexpr size_t kMaxReplyBytes = 65536;   // 单行回复上限，超长按畸形协议处理
constexpr int kPollSliceMs = 100;          // 轮询切片，使 cancel 能在 100 ms 内生效

std::string json_escape(const std::string & text)
{
  std::string escaped;
  escaped.reserve(text.size() + 8);
  for (const char c : text) {
    switch (c) {
      case '"': escaped += "\\\""; break;
      case '\\': escaped += "\\\\"; break;
      case '\n': escaped += "\\n"; break;
      case '\r': escaped += "\\r"; break;
      case '\t': escaped += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned char>(c));
          escaped += buffer;
        } else {
          escaped += c;
        }
    }
  }
  return escaped;
}

std::string errno_text(const std::string & action)
{
  return action + ": " + std::strerror(errno);
}
}  // namespace

GraspnetWorker::GraspnetWorker(Config config)
: config_(std::move(config))
{
}

GraspnetWorker::~GraspnetWorker()
{
  stop(true);
}

bool GraspnetWorker::start(std::string * error)
{
  if (pid_ > 0) {
    return true;
  }
  // exec 参数在 fork 前准备好：子进程里只做 async-signal-safe 调用。
  std::vector<std::string> args = {config_.python, config_.script, "--serve"};
  if (!config_.weights.empty()) {
    args.push_back("--weights");
    args.push_back(config_.weights);
  }
  args.push_back("--top-k");
  args.push_back(std::to_string(config_.top_k));
  std::vector<char *> argv;
  argv.reserve(args.size() + 1);
  for (auto & arg : args) {
    argv.push_back(arg.data());
  }
  argv.push_back(nullptr);

  int pair[2] = {-1, -1};
  if (socketpair(AF_UNIX, SOCK_STREAM, 0, pair) != 0) {
    *error = errno_text("socketpair for graspnet worker");
    return false;
  }
  const pid_t pid = fork();
  if (pid < 0) {
    *error = errno_text("fork graspnet worker");
    close(pair[0]);
    close(pair[1]);
    return false;
  }
  if (pid == 0) {
    // 子进程：stdin/stdout 都是协议端，stderr 进日志文件。
    if (dup2(pair[1], STDIN_FILENO) < 0 || dup2(pair[1], STDOUT_FILENO) < 0) {
      _exit(127);
    }
    const int log = open(config_.log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (log >= 0) {
      if (dup2(log, STDERR_FILENO) < 0) {
        _exit(127);
      }
      if (log > STDERR_FILENO) {
        close(log);
      }
    }
    close(pair[0]);
    close(pair[1]);
    execv(argv[0], argv.data());
    _exit(127);
  }
  close(pair[1]);
  socket_ = pair[0];
  pid_ = pid;
  // 非阻塞只作用于父端描述符，不影响子进程持有的 pair[1]。
  const int flags = fcntl(socket_, F_GETFL, 0);
  if (flags >= 0) {
    fcntl(socket_, F_SETFL, flags | O_NONBLOCK);
  }
  fcntl(socket_, F_SETFD, FD_CLOEXEC);
  return true;
}

void GraspnetWorker::stop(bool graceful)
{
  if (socket_ >= 0) {
    close(socket_);   // 空闲的 Python 子进程读到 EOF 后自行退出
    socket_ = -1;
  }
  if (pid_ <= 0) {
    return;
  }
  const pid_t pid = pid_;
  pid_ = -1;
  const auto reap_until = [pid](std::chrono::milliseconds timeout) {
      const auto deadline = std::chrono::steady_clock::now() + timeout;
      while (std::chrono::steady_clock::now() < deadline) {
        int status = 0;
        const pid_t done = waitpid(pid, &status, WNOHANG);
        if (done == pid) {
          return true;
        }
        if (done < 0 && errno != EINTR) {
          return true;   // ECHILD：已被回收
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      return false;
    };
  // 有界退出：正常路径给 2 s 自行结束；异常中断 SIGTERM 后再给 2 s，最后 SIGKILL。
  if (reap_until(std::chrono::milliseconds(graceful ? 2000 : 500))) {
    return;
  }
  kill(pid, SIGTERM);
  if (reap_until(std::chrono::milliseconds(2000))) {
    return;
  }
  kill(pid, SIGKILL);
  int status = 0;
  while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
}

bool GraspnetWorker::send_line(const std::string & line, Deadline deadline, std::string * error)
{
  size_t sent = 0;
  while (sent < line.size()) {
    if (config_.cancel && !config_.cancel->load()) {
      *error = "request cancelled";
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      *error = "request timeout while sending";
      return false;
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - now).count();
    struct pollfd waiting{socket_, POLLOUT, 0};
    const int ready = poll(&waiting, 1,
      static_cast<int>(std::min<long long>(kPollSliceMs, remaining)));
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      *error = errno_text("poll worker socket");
      return false;
    }
    if (ready == 0) {
      continue;
    }
    const ssize_t count = send(socket_, line.data() + sent, line.size() - sent, MSG_NOSIGNAL);
    if (count < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      *error = errno_text("send request to worker");
      return false;
    }
    sent += static_cast<size_t>(count);
  }
  return true;
}

bool GraspnetWorker::read_line(std::string * line, Deadline deadline, std::string * error)
{
  line->clear();
  while (true) {
    if (config_.cancel && !config_.cancel->load()) {
      *error = "request cancelled";
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      *error = "request timeout";
      return false;
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - now).count();
    struct pollfd waiting{socket_, POLLIN, 0};
    const int ready = poll(&waiting, 1,
      static_cast<int>(std::min<long long>(kPollSliceMs, remaining)));
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      *error = errno_text("poll worker socket");
      return false;
    }
    if (ready == 0) {
      continue;
    }
    char buffer[4096];
    const ssize_t count = recv(socket_, buffer, sizeof(buffer), 0);
    if (count < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      *error = errno_text("read worker reply");
      return false;
    }
    if (count == 0) {
      *error = "worker closed the protocol channel";
      return false;
    }
    line->append(buffer, static_cast<size_t>(count));
    const auto newline = line->find('\n');
    const size_t end = newline == std::string::npos ? line->size() : newline;
    // 限长作用于整行：含换行的超长回复同样拒绝，不能靠提前遇到换行绕过。
    if (end > kMaxReplyBytes) {
      *error = "worker reply exceeds the protocol limit";
      return false;
    }
    if (newline != std::string::npos) {
      line->resize(end);
      return true;
    }
  }
}

bool GraspnetWorker::fail(const std::string & message, std::string * error)
{
  stop(false);
  if (error) {
    *error = message;
  }
  return false;
}

bool GraspnetWorker::run(const std::string & manifest, const std::string & results,
  const std::string & proposals, const std::string & log, Reply * reply, std::string * error)
{
  std::string local_error;
  std::string & reason = error ? *error : local_error;
  reason.clear();
  // 预设输出属于上一轮或别的请求：直接拒绝，不发送请求。
  // 调用方应使用全新目录；这里不惩罚 worker（保持健康，不重新加载模型）。
  for (const std::string * path : {&results, &proposals}) {
    std::error_code ec;
    if (std::filesystem::exists(*path, ec)) {
      reason = "request output already exists: " + *path;
      return false;
    }
  }
  // 上一次请求后子进程可能已自行退出（崩溃/被外部终止）：先非阻塞回收，避免残留僵尸。
  if (pid_ > 0) {
    int status = 0;
    if (waitpid(pid_, &status, WNOHANG) == pid_) {
      pid_ = -1;
      if (socket_ >= 0) {
        close(socket_);
        socket_ = -1;
      }
    }
  }
  const Deadline deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(
    static_cast<long long>(config_.request_timeout * 1000));
  if (!start(&reason)) {
    return false;
  }
  const unsigned long long id = ++next_id_;
  std::ostringstream request;
  request << "{\"id\": " << id
          << ", \"input\": \"" << json_escape(manifest)
          << "\", \"out\": \"" << json_escape(results)
          << "\", \"proposals\": \"" << json_escape(proposals)
          << "\", \"log\": \"" << json_escape(log) << "\"}\n";
  std::string response;
  if (!send_line(request.str(), deadline, &reason) ||
    !read_line(&response, deadline, &reason))
  {
    // 带上解释器与脚本，启动失败（如解释器路径错误）时可以定位。
    return fail(reason + " (worker: " + config_.python + " " + config_.script + ")", error);
  }

  std::istringstream stream(response);
  std::string tag;
  if (!(stream >> tag)) {
    return fail("worker reply is empty", error);
  }
  std::map<std::string, std::string> fields;
  std::string token;
  while (stream >> token) {
    const auto split = token.find('=');
    if (split == std::string::npos) {
      return fail("malformed worker reply field: " + token, error);
    }
    const std::string key = token.substr(0, split);
    std::string value = token.substr(split + 1);
    if (key == "detail") {
      // detail 是最后一个字段，可能含空格。
      std::string rest;
      std::getline(stream, rest);
      value += rest;
    }
    if (fields.find(key) != fields.end()) {
      return fail("duplicate worker reply field: " + key, error);
    }
    fields[key] = value;
    if (key == "detail") {
      break;
    }
  }
  const auto integer = [&fields](const std::string & key, int fallback) {
      const auto found = fields.find(key);
      if (found == fields.end()) {
        return fallback;
      }
      try {
        return std::stoi(found->second);
      } catch (const std::exception &) {
        return fallback;
      }
    };
  const auto number = [&fields](const std::string & key, double fallback) {
      const auto found = fields.find(key);
      if (found == fields.end()) {
        return fallback;
      }
      try {
        return std::stod(found->second);
      } catch (const std::exception &) {
        return fallback;
      }
    };
  // 只接受本次请求 id 的回复：不是纯数字或多了尾巴（如 1junk）都说明协议错位，
  // 不能把结果当成当前请求的。
  const auto found_id = fields.find("id");
  if (found_id == fields.end()) {
    return fail("worker reply has no request id", error);
  }
  unsigned long long reply_id = 0;
  const auto parsed = std::from_chars(found_id->second.data(),
    found_id->second.data() + found_id->second.size(), reply_id);
  if (parsed.ec != std::errc() || parsed.ptr != found_id->second.data() +
    found_id->second.size())
  {
    return fail("worker reply id is not a complete number: " + found_id->second, error);
  }
  if (reply_id != id) {
    return fail("worker reply id " + std::to_string(reply_id) + " does not match request " +
      std::to_string(id), error);
  }
  if (tag == "ERR") {
    const auto detail = fields.find("detail");
    return fail("worker reported error: " +
      (detail == fields.end() ? std::string("unknown") : detail->second), error);
  }
  if (tag != "OK") {
    return fail("unknown worker reply tag: " + tag, error);
  }
  // 回复 ok 却没有本次请求可读的候选文件，不能当成空结果继续。
  std::ifstream written(proposals);
  if (!written.good()) {
    return fail("worker reported ok but wrote no readable proposals file", error);
  }
  if (reply) {
    reply->items = integer("items", 0);
    reply->item_errors = integer("errors", 0);
    reply->elapsed_ms = number("elapsed_ms", 0.0);
    reply->load_ms = number("load_ms", 0.0);
    reply->warmup_ms = number("warmup_ms", 0.0);
  }
  return true;
}
