/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/Forked.hpp"

#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
// kill() and SIGKILL are POSIX: the C++ <csignal> does not declare them.
#include <signal.h> // NOLINT(modernize-deprecated-headers)
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <format>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#endif
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif
#ifdef __linux__
#include <linux/prctl.h>
#include <sched.h>
#include <sys/prctl.h>
#endif
#if !defined(_WIN32) && !defined(__linux__)
#include <sys/time.h>
#endif

#ifdef MQT_SCPD_COVERAGE
// The function of libgcov that writes the coverage counts.
extern "C" void __gcov_dump();
#endif

namespace mqt::scpd::pipeline::forked {
namespace {

/// The budget of the process tree. A task inherits it with the rest of the
/// process.
struct Process {
  /// How many processes the open budget allows, or zero when none is open.
  std::uint32_t budgetThreads = 0;
  /// How many Budget objects of the calling process hold the open budget.
  std::uint32_t holders = 0;
  /// The ends of the token pipe of the budget.
  int tokensIn = -1;
  int tokensOut = -1;
  /// How deep in forked tasks this process is; zero for the calling process.
  std::uint32_t depth = 0;
  /// The write end of the answer of this task, or -1 in the calling process.
  int answerOut = -1;
};

[[nodiscard]] Process& process() {
  static Process state;
  return state;
}

/// Guards the budget against Budget objects of two threads. A task never
/// takes it: the copy of a locked mutex stays locked.
[[nodiscard]] std::mutex& budgetMutex() {
  static std::mutex mutex;
  return mutex;
}

#ifndef _WIN32
/// The most processes that a budget allows.
constexpr std::uint32_t MAX_THREADS = 64;

/// The message of the error that the last failed system call left in errno.
[[nodiscard]] std::string lastError() {
  return std::generic_category().message(errno);
}

/// Opens a pipe that a program started by the process does not inherit. Such
/// a program would keep the pipe open after the task that writes into it ends.
[[nodiscard]] bool openPipe(std::array<int, 2>& ends) {
#ifdef __linux__
  return ::pipe2(ends.data(), O_CLOEXEC) == 0;
#else
  if (::pipe(ends.data()) != 0) {
    return false;
  }
  for (const auto end : ends) {
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): fcntl is variadic.
    ::fcntl(end, F_SETFD, FD_CLOEXEC);
  }
  return true;
#endif
}

/// The performance cores on macOS, the cores that the process may run on on
/// Linux, and every core elsewhere.
[[nodiscard]] std::uint32_t defaultThreads() {
#ifdef __APPLE__
  int cores = 0;
  std::size_t size = sizeof(cores);
  if (::sysctlbyname("hw.perflevel0.logicalcpu", &cores, &size, nullptr, 0) ==
          0 &&
      cores > 0) {
    return static_cast<std::uint32_t>(cores);
  }
#endif
#ifdef __linux__
  // glibc declares cpu_set_t in a header that <sched.h> includes, so
  // misc-include-cleaner finds no direct include for it.
  cpu_set_t allowed; // NOLINT(misc-include-cleaner)
  CPU_ZERO(&allowed);
  if (::sched_getaffinity(0, sizeof(allowed), &allowed) == 0) {
    const auto cores = CPU_COUNT(&allowed);
    if (cores > 0) {
      return static_cast<std::uint32_t>(cores);
    }
  }
#endif
  const auto all = std::thread::hardware_concurrency();
  return all > 0 ? all : 4U;
}

/// The end of the answer of a task: its length and a mark, so that an answer
/// that a dying task cut short differs from a whole one.
constexpr std::uint32_t MARK = 0x5CD0F0C4U;

/// The mark and the exit status of a task that threw: its answer is the
/// message of the error.
constexpr std::uint32_t ERROR_MARK = 0x5CD0E77AU;
constexpr int ERROR_STATUS = 3;

/// The size of one read from the pipe of a task.
constexpr std::size_t CHUNK = std::size_t{1} << 16U;

[[nodiscard]] bool takeToken() {
  if (process().tokensIn < 0) {
    return false;
  }
  char token = 0;
  while (true) {
    const auto got = ::read(process().tokensIn, &token, 1);
    if (got == 1) {
      return true;
    }
    if (got < 0 && errno == EINTR) {
      continue;
    }
    return false;
  }
}

void giveToken() {
  if (process().tokensOut < 0) {
    return;
  }
  const char token = '+';
  while (::write(process().tokensOut, &token, 1) < 0 && errno == EINTR) {
  }
}

/// Ends a task without unwinding anything of the caller. A coverage build
/// first writes the coverage counts of the task, which _exit() would lose.
/// They include the counts that the task inherited from the caller, so the
/// counts grow, but every line that a task runs counts as covered.
[[noreturn]] void endTask(const int status) {
#ifdef MQT_SCPD_COVERAGE
  __gcov_dump();
#endif
  ::_exit(status);
}

/// Writes all of `bytes`, or ends the task with status 4.
void writeAll(const int fd, std::string_view bytes) {
  while (!bytes.empty()) {
    const auto put = ::write(fd, bytes.data(), bytes.size());
    if (put < 0) {
      if (errno == EINTR) {
        continue;
      }
      endTask(4);
    }
    bytes.remove_prefix(static_cast<std::size_t>(put));
  }
}

/// A task that runs: its process, the read end of its pipe, its index,
/// whether it holds a token, and what it has written so far.
struct Running {
  pid_t pid = -1;
  int fd = -1;
  std::size_t index = 0;
  bool token = false;
  /// Whether this task has already failed once.
  bool retried = false;
  std::string bytes;
};

/// Writes `answer`, its length and `mark` into the answer of the task.
void hand(std::string answer, const std::uint32_t mark) {
  const auto size = static_cast<std::uint64_t>(answer.size());
  answer.append(reinterpret_cast<const char*>(&size), sizeof(size));
  answer.append(reinterpret_cast<const char*>(&mark), sizeof(mark));
  writeAll(process().answerOut, answer);
  ::close(process().answerOut);
}

/// Ends this task when its caller, the process `caller`, dies.
void endWithCaller(const pid_t caller) {
#ifdef __linux__
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): prctl is variadic.
  ::prctl(PR_SET_PDEATHSIG, SIGKILL);
#else
  // Only Linux signals the death of the caller. Elsewhere a timer looks for it
  // twice a second.
  static volatile pid_t expected = 0;
  expected = caller;
  struct sigaction watch{};
  watch.sa_handler = [](int /*signal*/) {
    if (::getppid() != expected) {
      ::_exit(1);
    }
  };
  watch.sa_flags = SA_RESTART;
  sigemptyset(&watch.sa_mask);
  ::sigaction(SIGALRM, &watch, nullptr);
  constexpr timeval period{.tv_sec = 0, .tv_usec = 500'000};
  constexpr itimerval timer{.it_interval = period, .it_value = period};
  ::setitimer(ITIMER_REAL, &timer, nullptr);
#endif
  // The caller may have died before this process began to watch it.
  if (::getppid() != caller) {
    endTask(1);
  }
}

/// Runs the task `index`, writes its answer and ends the process. A task that
/// throws writes the message of the error instead. No exception leaves this
/// function, as the copy must not go on in the code of the caller.
[[noreturn]] void
runTask(const std::size_t index,
        const std::function<std::string(std::size_t)>& work) noexcept {
  try {
    std::string answer;
    bool threw = true;
    try {
      answer = work(index);
      threw = false;
    } catch (const std::exception& error) {
      answer = error.what();
    } catch (...) {
      answer = "forked task: unknown error";
    }
    hand(std::move(answer), threw ? ERROR_MARK : MARK);
    endTask(threw ? ERROR_STATUS : 0);
  } catch (...) {
    // There was no memory for the answer.
    endTask(4);
  }
}

/// Forks the task `index`. The copy runs `work`, writes the answer and its end
/// into a pipe and exits without unwinding anything of the caller.
[[nodiscard]] Running
launch(const std::size_t index,
       const std::function<std::string(std::size_t)>& work,
       const std::vector<Running>& running) {
  // Do not let a concurrent launch inherit the write end of this pipe. It
  // would keep the caller waiting for EOF after its own task had exited.
  std::unique_lock lock(budgetMutex(), std::defer_lock);
  if (process().depth == 0) {
    lock.lock();
  }
  std::array<int, 2> ends{-1, -1};
  if (!openPipe(ends)) {
    throw std::runtime_error(
        std::format("forked task: no pipe ({})", lastError()));
  }
  // The copy starts with the signal handlers of the caller. Hold back a request
  // to stop until the copy has replaced them.
  // glibc defines sigset_t in a private header included by <signal.h>.
  // NOLINTBEGIN(misc-include-cleaner)
  sigset_t stops{};
  sigset_t before{};
  // NOLINTEND(misc-include-cleaner)
  sigemptyset(&stops);
  sigaddset(&stops, SIGINT);
  sigaddset(&stops, SIGTERM);
  ::pthread_sigmask(SIG_BLOCK, &stops, &before);
  const pid_t caller = ::getpid();
  const pid_t pid = ::fork();
  if (pid == 0) {
    // The handlers of the caller, such as those of Python, only note an
    // interrupt for the caller to act on. A task ends on it instead.
    // NOLINTBEGIN(cert-err33-c): the default action cannot be refused.
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
    // NOLINTEND(cert-err33-c)
    ::pthread_sigmask(SIG_UNBLOCK, &stops, nullptr);
    endWithCaller(caller);
    // The task keeps only its own answer open, so that the end of the task
    // closes it, whatever tasks it runs itself.
    ::close(ends[0]);
    if (process().answerOut >= 0) {
      ::close(process().answerOut);
    }
    process().answerOut = ends[1];
    for (const auto& other : running) {
      ::close(other.fd);
    }
    ++process().depth;
    runTask(index, work);
  }
  const auto cause = pid < 0 ? lastError() : std::string{};
  ::pthread_sigmask(SIG_SETMASK, &before, nullptr);
  ::close(ends[1]);
  if (pid < 0) {
    ::close(ends[0]);
    throw std::runtime_error(std::format(
        "forked task: fork failed ({}); fewer threads fork fewer processes",
        cause));
  }
  Running child;
  child.pid = pid;
  child.fd = ends[0];
  child.index = index;
  return child;
}

/// How a task ended.
enum class Ended : std::uint8_t {
  /// It handed back a whole answer.
  Answer,
  /// It threw; its answer is the message of the error.
  Error,
  /// An interrupt or a request to stop ended it.
  Interrupted,
  /// It died or cut its answer short.
  Broken,
};

// glibc defines the W* macros of a wait status in a header that <sys/wait.h>
// includes, so misc-include-cleaner finds no direct include for them.
// NOLINTBEGIN(misc-include-cleaner)

/// How the task that wrote `bytes` and ended with `status` ended. An answer
/// or an error loses its end. Without a status, the mark alone decides.
[[nodiscard]] Ended endOf(std::string& bytes, const std::optional<int> status) {
  if (status && WIFSIGNALED(*status) &&
      (WTERMSIG(*status) == SIGINT || WTERMSIG(*status) == SIGTERM)) {
    return Ended::Interrupted;
  }
  if (status && !WIFEXITED(*status)) {
    return Ended::Broken;
  }
  constexpr auto tail = sizeof(std::uint64_t) + sizeof(MARK);
  if (bytes.size() < tail) {
    return Ended::Broken;
  }
  std::uint64_t size = 0;
  std::uint32_t mark = 0;
  std::memcpy(&size, &bytes[bytes.size() - tail], sizeof(size));
  std::memcpy(&mark, &bytes[bytes.size() - sizeof(MARK)], sizeof(mark));
  if ((mark != MARK && mark != ERROR_MARK) || size != bytes.size() - tail) {
    return Ended::Broken;
  }
  if (status && WEXITSTATUS(*status) != (mark == MARK ? 0 : ERROR_STATUS)) {
    return Ended::Broken;
  }
  bytes.resize(static_cast<std::size_t>(size));
  return mark == MARK ? Ended::Answer : Ended::Error;
}

/// A wait status in words.
[[nodiscard]] std::string statusText(const std::optional<int> status) {
  if (!status) {
    return "unknown exit status";
  }
  if (WIFSIGNALED(*status)) {
    return std::format("signal {}", WTERMSIG(*status));
  }
  return std::format("exit status {}", WEXITSTATUS(*status));
}

// NOLINTEND(misc-include-cleaner)

/// Reaps a task after its pipe closes. The return value is its wait status, or
/// nothing when the system or the host program already reaped the task, as
/// happens where SIGCHLD is ignored.
[[nodiscard]] std::optional<int> reap(const pid_t pid) {
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) {
      return std::nullopt;
    }
  }
  return status;
}

/// Ends the tasks that still run when map() leaves, by an error or an
/// exception of `done`: kills them, reaps them and gives their tokens back.
/// Their answers are of no use, so it does not read them.
class Survivors {
public:
  explicit Survivors(const std::vector<Running>& tasks) : running(tasks) {
    if (process().depth != 0) {
      // A task running a nested map must reap its own children before
      // exiting. Do not change the signal handlers of the host process.
      interrupt = 0;
      static_cast<void>(std::signal(SIGINT, requestStop));
      static_cast<void>(std::signal(SIGTERM, requestStop));
    }
  }
  Survivors(const Survivors&) = delete;
  Survivors& operator=(const Survivors&) = delete;
  Survivors(Survivors&&) = delete;
  Survivors& operator=(Survivors&&) = delete;
  ~Survivors() {
    for (const auto& child : running) {
      ::kill(child.pid, SIGTERM);
      ::close(child.fd);
    }
    for (const auto& child : running) {
      // The work of a task can block or handle the request to stop. Bound the
      // wait for it.
      for (int attempt = 0;; ++attempt) {
        // NOLINTNEXTLINE(misc-include-cleaner)
        const auto result = ::waitpid(child.pid, nullptr, WNOHANG);
        if (result > 0 || (result < 0 && errno != EINTR)) {
          break;
        }
        if (attempt == 100) {
          ::kill(child.pid, SIGKILL);
          static_cast<void>(reap(child.pid));
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (child.token) {
        giveToken();
      }
    }
    if (process().depth != 0) {
      static_cast<void>(std::signal(SIGINT, SIG_DFL));
      static_cast<void>(std::signal(SIGTERM, SIG_DFL));
      if (interrupt != 0) {
        static_cast<void>(std::raise(interrupt));
      }
    }
  }

  /// Whether a nested map must stop and reap its tasks.
  [[nodiscard]] static bool stopping() { return interrupt != 0; }

private:
  static void requestStop(const int signal) { interrupt = signal; }
  static inline volatile std::sig_atomic_t interrupt = 0;
  const std::vector<Running>& running;
};
#endif

} // namespace

Budget::Budget(const std::uint32_t threads) {
#ifndef _WIN32
  auto& state = process();
  if (state.depth != 0) {
    return;
  }
  const std::scoped_lock lock(budgetMutex());
  if (state.budgetThreads != 0) {
    ++state.holders;
    opened = true;
    return;
  }
  const auto wanted =
      std::clamp(threads == 0 ? defaultThreads() : threads, 1U, MAX_THREADS);
  std::array<int, 2> ends{-1, -1};
  if (!openPipe(ends)) {
    return;
  }
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): fcntl is variadic.
  ::fcntl(ends[0], F_SETFL, ::fcntl(ends[0], F_GETFL) | O_NONBLOCK);
  state.tokensIn = ends[0];
  state.tokensOut = ends[1];
  state.budgetThreads = wanted;
  state.holders = 1;
  for (std::uint32_t token = 1; token < wanted; ++token) {
    giveToken();
  }
  opened = true;
#else
  static_cast<void>(threads);
#endif
}

Budget::~Budget() {
#ifndef _WIN32
  if (!opened) {
    return;
  }
  auto& state = process();
  const std::scoped_lock lock(budgetMutex());
  if (--state.holders != 0) {
    return;
  }
  ::close(state.tokensIn);
  ::close(state.tokensOut);
  state.tokensIn = -1;
  state.tokensOut = -1;
  state.budgetThreads = 0;
#endif
}

std::uint32_t Budget::threads() {
  const auto threads = process().budgetThreads;
  return threads == 0 ? 1U : threads;
}

void map(const std::size_t count,
         const std::function<std::string(std::size_t)>& work,
         const std::function<void(std::size_t, const std::string&)>& done) {
#ifdef _WIN32
  for (std::size_t index = 0; index < count; ++index) {
    done(index, work(index));
  }
#else
  std::vector<std::string> answers(count);
  std::vector<char> answered(count, 0);
  std::vector<Running> running;
  running.reserve(std::min(count, static_cast<std::size_t>(MAX_THREADS)));
  const Survivors survivors(running);
  std::size_t next = 0;
  std::size_t told = 0;
  std::string chunk(CHUNK, '\0');
  const auto start = [&](const std::size_t index, const bool token,
                         const bool retried) {
    try {
      running.push_back(launch(index, work, running));
      running.back().token = token;
      running.back().retried = retried;
    } catch (...) {
      if (token) {
        giveToken();
      }
      throw;
    }
  };
  while (!Survivors::stopping()) {
    while (next < count && !Survivors::stopping()) {
      // One running task needs no token, but not always the oldest: it may
      // end before the others.
      const bool token = std::ranges::any_of(
          running, [](const Running& child) { return !child.token; });
      if (token && !takeToken()) {
        break;
      }
      start(next++, token, false);
    }
    if (running.empty() || Survivors::stopping()) {
      break;
    }
    // glibc declares poll() and its types and flags in headers that <poll.h>
    // includes, so misc-include-cleaner finds no direct include for them.
    // NOLINTNEXTLINE(misc-include-cleaner)
    std::vector<pollfd> polls;
    polls.reserve(running.size() + 1);
    for (const auto& child : running) {
      // NOLINTNEXTLINE(misc-include-cleaner)
      polls.push_back({.fd = child.fd, .events = POLLIN, .revents = 0});
    }
    if (next < count) {
      // A token that another process gives back lets the next task start.
      polls.push_back(
          // NOLINTNEXTLINE(misc-include-cleaner)
          {.fd = process().tokensIn, .events = POLLIN, .revents = 0});
    }
    // A stop request can arrive just before poll() starts.
    const int timeout = process().depth == 0 ? -1 : 100;
    // NOLINTNEXTLINE(misc-include-cleaner)
    if (::poll(polls.data(), static_cast<nfds_t>(polls.size()), timeout) < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw std::runtime_error(
          std::format("forked task: poll failed ({})", lastError()));
    }
    if (Survivors::stopping()) {
      break;
    }
    for (std::size_t at = running.size(); at-- > 0;) {
      if (polls[at].revents == 0) {
        continue;
      }
      auto& child = running[at];
      const auto got = ::read(child.fd, chunk.data(), chunk.size());
      if (got > 0) {
        child.bytes.append(chunk.data(), static_cast<std::size_t>(got));
        continue;
      }
      if (got < 0 && errno == EINTR) {
        continue;
      }
      auto ended = std::move(child);
      running.erase(running.begin() + static_cast<std::ptrdiff_t>(at));
      ::close(ended.fd);
      const auto status = reap(ended.pid);
      const auto how = endOf(ended.bytes, status);
      if (how == Ended::Broken && !ended.retried) {
        // Keep polling the other tasks and checking for interrupts during
        // the retry. It holds the same token as the failed task.
        start(ended.index, ended.token, true);
        continue;
      }
      if (ended.token) {
        giveToken();
      }
      switch (how) {
      case Ended::Answer:
        break;
      case Ended::Error:
        throw std::runtime_error(ended.bytes);
      case Ended::Interrupted:
        throw std::runtime_error(
            std::format("forked task {} was interrupted", ended.index));
      case Ended::Broken:
        throw std::runtime_error(std::format("forked task {} failed twice ({})",
                                             ended.index, statusText(status)));
      }
      answers[ended.index] = std::move(ended.bytes);
      answered[ended.index] = 1;
    }
    while (told < count && answered[told] != 0) {
      done(told, answers[told]);
      answers[told].clear();
      ++told;
    }
  }
#endif
}

} // namespace mqt::scpd::pipeline::forked
