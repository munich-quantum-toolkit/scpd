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
#include <functional>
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
#include <cstdio>
#include <cstring>
#include <format>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>
#endif
#ifdef __APPLE__
#include <sys/sysctl.h>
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
  /// The ends of the token pipe of the budget.
  int tokensIn = -1;
  int tokensOut = -1;
  /// How deep in forked tasks this process is; zero for the calling process.
  std::uint32_t depth = 0;
};

[[nodiscard]] Process& process() {
  static Process state;
  return state;
}

#ifndef _WIN32
/// The most processes that a budget allows.
constexpr std::uint32_t MAX_THREADS = 64;

/// The performance cores of the machine, or every core where the machine does
/// not tell them apart.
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
  const auto all = std::thread::hardware_concurrency();
  return all > 0 ? all : 4U;
}

/// The end of the answer of a task: its length and a mark, so that an answer
/// that a dying task cut short differs from a whole one.
constexpr std::uint32_t MARK = 0x5CD0F0C4U;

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
  std::string bytes;
};

/// Forks the task `index`. The copy runs `work`, writes the answer and its end
/// into a pipe and exits without unwinding anything of the caller.
[[nodiscard]] Running
launch(const std::size_t index,
       const std::function<std::string(std::size_t)>& work,
       const std::vector<Running>& running) {
  std::array<int, 2> ends{-1, -1};
  if (::pipe(ends.data()) != 0) {
    throw std::runtime_error("forked task: no pipe");
  }
  // NOLINTNEXTLINE(cert-err33-c): a failed flush loses only buffered output.
  std::fflush(nullptr);
  const pid_t pid = ::fork();
  if (pid < 0) {
    ::close(ends[0]);
    ::close(ends[1]);
    throw std::runtime_error("forked task: fork failed");
  }
  if (pid == 0) {
    ::close(ends[0]);
    for (const auto& other : running) {
      ::close(other.fd);
    }
    ++process().depth;
    std::string answer;
    try {
      answer = work(index);
    } catch (...) {
      endTask(3);
    }
    const auto size = static_cast<std::uint64_t>(answer.size());
    answer.append(reinterpret_cast<const char*>(&size), sizeof(size));
    answer.append(reinterpret_cast<const char*>(&MARK), sizeof(MARK));
    writeAll(ends[1], answer);
    ::close(ends[1]);
    endTask(0);
  }
  ::close(ends[1]);
  Running child;
  child.pid = pid;
  child.fd = ends[0];
  child.index = index;
  return child;
}

/// Whether what a task wrote is whole. A whole answer loses its end.
[[nodiscard]] bool whole(std::string& bytes, const int status) {
  // glibc defines WIFEXITED and WEXITSTATUS in a header that <sys/wait.h>
  // includes, so misc-include-cleaner finds no direct include for them.
  // NOLINTNEXTLINE(misc-include-cleaner)
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    return false;
  }
  constexpr auto tail = sizeof(std::uint64_t) + sizeof(MARK);
  if (bytes.size() < tail) {
    return false;
  }
  std::uint64_t size = 0;
  std::uint32_t mark = 0;
  std::memcpy(&size, &bytes[bytes.size() - tail], sizeof(size));
  std::memcpy(&mark, &bytes[bytes.size() - sizeof(MARK)], sizeof(mark));
  if (mark != MARK || size != bytes.size() - tail) {
    return false;
  }
  bytes.resize(static_cast<std::size_t>(size));
  return true;
}

/// Reads the pipe of a task to its end and reaps the task.
[[nodiscard]] int drain(Running& child) {
  std::string chunk(CHUNK, '\0');
  while (true) {
    const auto got = ::read(child.fd, chunk.data(), chunk.size());
    if (got > 0) {
      child.bytes.append(chunk.data(), static_cast<std::size_t>(got));
      continue;
    }
    if (got < 0 && errno == EINTR) {
      continue;
    }
    break;
  }
  ::close(child.fd);
  child.fd = -1;
  int status = 0;
  while (::waitpid(child.pid, &status, 0) < 0 && errno == EINTR) {
  }
  return status;
}
#endif

} // namespace

Budget::Budget(const std::uint32_t threads) {
#ifndef _WIN32
  auto& state = process();
  if (state.budgetThreads != 0 || state.depth != 0) {
    return;
  }
  const auto wanted =
      std::clamp(threads == 0 ? defaultThreads() : threads, 1U, MAX_THREADS);
  std::array<int, 2> ends{-1, -1};
  if (::pipe(ends.data()) != 0) {
    return;
  }
  // NOLINTBEGIN(cppcoreguidelines-pro-type-vararg): fcntl is variadic.
  ::fcntl(ends[0], F_SETFL, ::fcntl(ends[0], F_GETFL) | O_NONBLOCK);
  ::fcntl(ends[0], F_SETFD, FD_CLOEXEC);
  ::fcntl(ends[1], F_SETFD, FD_CLOEXEC);
  // NOLINTEND(cppcoreguidelines-pro-type-vararg)
  state.tokensIn = ends[0];
  state.tokensOut = ends[1];
  state.budgetThreads = wanted;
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
  std::size_t next = 0;
  std::size_t told = 0;
  // A task that failed runs once more, alone. A second failure ends every
  // running task and throws.
  const auto again = [&](const Running& failed) {
    auto child = launch(failed.index, work, running);
    const auto status = drain(child);
    if (!whole(child.bytes, status)) {
      for (auto& other : running) {
        ::kill(other.pid, SIGKILL);
        static_cast<void>(drain(other));
        if (other.token) {
          giveToken();
        }
      }
      throw std::runtime_error(std::format(
          "forked task {} failed twice (status {})", failed.index, status));
    }
    return std::move(child.bytes);
  };
  std::string chunk(CHUNK, '\0');
  while (true) {
    while (next < count) {
      bool token = false;
      if (!running.empty()) {
        if (!takeToken()) {
          break;
        }
        token = true;
      }
      auto child = launch(next++, work, running);
      child.token = token;
      running.push_back(std::move(child));
    }
    if (running.empty()) {
      break;
    }
    // glibc declares poll() and its types and flags in headers that <poll.h>
    // includes, so misc-include-cleaner finds no direct include for them.
    // NOLINTNEXTLINE(misc-include-cleaner)
    std::vector<pollfd> polls;
    polls.reserve(running.size());
    for (const auto& child : running) {
      // NOLINTNEXTLINE(misc-include-cleaner)
      polls.push_back({.fd = child.fd, .events = POLLIN, .revents = 0});
    }
    // NOLINTNEXTLINE(misc-include-cleaner)
    if (::poll(polls.data(), static_cast<nfds_t>(polls.size()), -1) < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw std::runtime_error("forked task: poll failed");
    }
    for (std::size_t at = running.size(); at-- > 0;) {
      // NOLINTNEXTLINE(misc-include-cleaner)
      if ((polls[at].revents & (POLLIN | POLLHUP | POLLERR)) == 0) {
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
      const auto status = drain(ended);
      if (ended.token) {
        giveToken();
      }
      if (!whole(ended.bytes, status)) {
        ended.bytes = again(ended);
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
