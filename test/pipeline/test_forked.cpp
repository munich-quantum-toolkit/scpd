/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The forked tasks of the feedline insertion: the budget of processes, the
// order of the answers, what a task leaves of the caller's state, the
// descriptors that stay open, the second run of a task that dies, the errors
// and interrupts of tasks, the tasks that still run when map() leaves by an
// exception or the caller dies, and the bytes of an answer.

#include "mqt-scpd/pipeline/Forked.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
// SIGKILL is POSIX: the C++ <csignal> does not declare it.
#include <signal.h> // NOLINT(modernize-deprecated-headers)
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#endif

namespace mqt::scpd::pipeline::forked {
namespace {

#ifndef _WIN32
/// Whether every task that the test process forked is reaped.
[[nodiscard]] bool allReaped() {
  // glibc defines WNOHANG in a header that <sys/wait.h> includes, so
  // misc-include-cleaner finds no direct include for it.
  // NOLINTNEXTLINE(misc-include-cleaner)
  return ::waitpid(-1, nullptr, WNOHANG) < 0 && errno == ECHILD;
}

/// The open descriptors that a program started now would inherit.
[[nodiscard]] std::vector<int> inheritedDescriptors() {
  std::vector<int> open;
  for (int fd = 0; fd < 256; ++fd) {
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): fcntl is variadic.
    const auto flags = ::fcntl(fd, F_GETFD);
    if (flags >= 0 && (static_cast<unsigned>(flags) & FD_CLOEXEC) == 0) {
      open.push_back(fd);
    }
  }
  return open;
}

/// A marker file of a test that no other run of the test shares.
[[nodiscard]] std::filesystem::path freshMarker() {
  std::random_device seed;
  auto marker =
      std::filesystem::temp_directory_path() /
      ("mqt-scpd-forked-" + std::to_string(seed()) + std::to_string(seed()));
  std::filesystem::remove(marker);
  return marker;
}
#endif

TEST(Forked, OpensOneBudgetAtATime) {
  EXPECT_EQ(Budget::threads(), 1U);
  {
    const Budget budget(3);
#ifdef _WIN32
    EXPECT_EQ(Budget::threads(), 1U);
#else
    EXPECT_EQ(Budget::threads(), 3U);
    {
      const Budget inner(5);
      EXPECT_EQ(Budget::threads(), 3U);
    }
    EXPECT_EQ(Budget::threads(), 3U);
#endif
  }
  EXPECT_EQ(Budget::threads(), 1U);
#ifndef _WIN32
  {
    // A budget that holds the open one keeps it open after the first goes.
    std::optional<Budget> first;
    std::optional<Budget> second;
    first.emplace(2);
    second.emplace(7);
    first.reset();
    EXPECT_EQ(Budget::threads(), 2U);
    second.reset();
    EXPECT_EQ(Budget::threads(), 1U);
  }
  {
    const Budget budget(100);
    EXPECT_EQ(Budget::threads(), 64U);
  }
  {
    const Budget budget(0);
    EXPECT_GE(Budget::threads(), 1U);
  }
#endif
}

TEST(Forked, HandsBackTheAnswersInTheOrderOfTheTasks) {
  for (const std::uint32_t threads : {1U, 3U}) {
    const Budget budget(threads);
    int touched = 0;
    std::vector<std::pair<std::size_t, std::string>> answers;
    map(
        6,
        [&touched](const std::size_t index) {
          // The later tasks end first.
          std::this_thread::sleep_for(
              std::chrono::milliseconds(5 * (6 - index)));
          ++touched;
          return std::string(index + 1, 'x');
        },
        [&answers](const std::size_t index, const std::string& answer) {
          answers.emplace_back(index, answer);
        });

    ASSERT_EQ(answers.size(), 6U) << threads;
    for (std::size_t index = 0; index < answers.size(); ++index) {
      EXPECT_EQ(answers[index].first, index) << threads;
      EXPECT_EQ(answers[index].second, std::string(index + 1, 'x')) << threads;
    }
#ifdef _WIN32
    EXPECT_EQ(touched, 6) << threads;
#else
    // Every task runs in a copy, so what it changes stays there.
    EXPECT_EQ(touched, 0) << threads;
#endif
  }
}

#ifndef _WIN32
TEST(Forked, KeepsAsManyTasksRunningAsTheBudgetAllows) {
  using Clock = std::chrono::steady_clock;
  const auto now = [] { return Clock::now().time_since_epoch().count(); };
  const Budget budget(2);
  std::vector<std::pair<Clock::rep, Clock::rep>> spans;
  map(
      3,
      [&now](const std::size_t index) {
        Writer out;
        out.put(now());
        // The first task ends while the second one still runs.
        std::this_thread::sleep_for(
            std::chrono::milliseconds(index == 1 ? 1500 : 50));
        out.put(now());
        return out.take();
      },
      [&spans](const std::size_t /*index*/, const std::string& answer) {
        Reader in(answer);
        const auto begin = in.get<Clock::rep>();
        spans.emplace_back(begin, in.get<Clock::rep>());
      });

  ASSERT_EQ(spans.size(), 3U);
  EXPECT_LT(spans[1].first, spans[0].second) << "the tasks ran in turn";
  EXPECT_GE(spans[2].first, spans[0].second) << "three tasks ran at once";
  EXPECT_LT(spans[2].first, spans[1].second)
      << "the place of the first task stayed empty";
}

TEST(Forked, HandsBackAnAnswerLargerThanAPipeHolds) {
  constexpr std::size_t size = 300'000;
  const Budget budget(2);
  std::size_t answered = 0;
  map(
      2,
      [](const std::size_t index) {
        return std::string(size + index, static_cast<char>('a' + index));
      },
      [&answered](const std::size_t index, const std::string& answer) {
        EXPECT_EQ(answer,
                  std::string(size + index, static_cast<char>('a' + index)));
        ++answered;
      });
  EXPECT_EQ(answered, 2U);
}

TEST(Forked, OpensNoDescriptorThatAnotherProgramInherits) {
  const auto before = inheritedDescriptors();
  const Budget budget(2);
  map(
      2,
      [&before](const std::size_t /*index*/) {
        return std::string(inheritedDescriptors() == before ? "same" : "more");
      },
      [&before](const std::size_t /*index*/, const std::string& answer) {
        EXPECT_EQ(answer, "same");
        EXPECT_EQ(inheritedDescriptors(), before);
      });
}

TEST(Forked, KeepsTheErrorOfATaskWhenSigchldIsIgnored) {
  const auto before = std::signal(SIGCHLD, SIG_IGN);
  const Budget budget(2);
  try {
    map(
        2,
        [](const std::size_t index) -> std::string {
          if (index == 1) {
            throw std::runtime_error("no answer");
          }
          return "0";
        },
        [](const std::size_t /*index*/, const std::string& answer) {
          EXPECT_EQ(answer, "0");
        });
    ADD_FAILURE() << "map() did not throw";
  } catch (const std::runtime_error& error) {
    EXPECT_EQ(std::string_view(error.what()), "no answer");
  }
  static_cast<void>(std::signal(SIGCHLD, before));
}

TEST(Forked, EndsATaskThatWasJustForkedWithoutDelay) {
  // The caller only notes a request to stop. A task that copied the handler
  // would miss a request right after the fork, and map() would wait for it.
  const auto before = std::signal(SIGTERM, [](int /*signal*/) {});
  const Budget budget(3);
  const auto start = std::chrono::steady_clock::now();
  for (int run = 0; run < 40; ++run) {
    EXPECT_THROW(
        map(
            3,
            [](const std::size_t index) -> std::string {
              if (index == 0) {
                throw std::runtime_error("stop");
              }
              std::this_thread::sleep_for(std::chrono::seconds(30));
              return "";
            },
            [](const std::size_t /*index*/, const std::string& /*answer*/) {}),
        std::runtime_error);
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
  static_cast<void>(std::signal(SIGTERM, before));
  EXPECT_TRUE(allReaped());
}

TEST(Forked, EndsATaskWhenItsCallerDies) {
  // The task holds the write end of the pipe, so the pipe ends with the task.
  std::array<int, 2> ends{-1, -1};
  ASSERT_EQ(::pipe(ends.data()), 0);
  const auto caller = ::fork();
  ASSERT_GE(caller, 0);
  if (caller == 0) {
    ::close(ends[0]);
    map(
        1,
        [&ends](const std::size_t /*index*/) -> std::string {
          static_cast<void>(::write(ends[1], "+", 1));
          std::this_thread::sleep_for(std::chrono::seconds(30));
          return "";
        },
        [](const std::size_t /*index*/, const std::string& /*answer*/) {});
    std::_Exit(0);
  }
  ::close(ends[1]);
  char started = 0;
  EXPECT_EQ(::read(ends[0], &started, 1), 1);
  ::kill(caller, SIGKILL);
  // glibc declares poll() in a header that <poll.h> includes.
  // NOLINTBEGIN(misc-include-cleaner)
  pollfd ended{.fd = ends[0], .events = POLLIN, .revents = 0};
  EXPECT_EQ(::poll(&ended, 1, 10'000), 1) << "the task still runs";
  // NOLINTEND(misc-include-cleaner)
  ::close(ends[0]);
  EXPECT_EQ(::waitpid(caller, nullptr, 0), caller);
}

TEST(Forked, RunsATaskThatDiesOnceMore) {
  const auto marker = freshMarker();
  const Budget budget(2);
  std::vector<std::string> answers;
  map(
      2,
      [&marker](const std::size_t index) {
        if (index == 1 && !std::filesystem::exists(marker)) {
          // The task ends without an error, but hands back no answer.
          std::ofstream(marker) << "died";
          std::_Exit(0);
        }
        return std::to_string(index);
      },
      [&answers](const std::size_t /*index*/, const std::string& answer) {
        answers.push_back(answer);
      });
  std::filesystem::remove(marker);

  EXPECT_EQ(answers, (std::vector<std::string>{"0", "1"}));
}

TEST(Forked, ThrowsWhenATaskDiesTwice) {
  // A task that hands back no answer, that ends with a status of its own, and
  // that a signal kills.
  const std::vector<std::pair<int, std::string_view>> deaths{
      {0, "exit status 0"}, {5, "exit status 5"}, {-SIGKILL, "signal 9"}};
  for (const auto& [death, words] : deaths) {
    const Budget budget(2);
    try {
      map(
          2,
          [death](const std::size_t index) -> std::string {
            if (index == 1) {
              if (death < 0) {
                static_cast<void>(std::raise(-death));
              }
              std::_Exit(death);
            }
            return "0";
          },
          [](const std::size_t /*index*/, const std::string& /*answer*/) {});
      ADD_FAILURE() << "map() did not throw for " << words;
    } catch (const std::runtime_error& error) {
      EXPECT_EQ(std::string_view(error.what()),
                std::format("forked task 1 failed twice ({})", words));
    }
    EXPECT_TRUE(allReaped()) << words;
  }
}

TEST(Forked, ThrowsWhatATaskThrowsThatIsNoException) {
  const Budget budget(2);
  try {
    map(
        1, [](const std::size_t /*index*/) -> std::string { throw 1; },
        [](const std::size_t /*index*/, const std::string& /*answer*/) {});
    ADD_FAILURE() << "map() did not throw";
  } catch (const std::runtime_error& error) {
    EXPECT_EQ(std::string_view(error.what()), "forked task: unknown error");
  }
  EXPECT_TRUE(allReaped());
}

TEST(Forked, ThrowsTheErrorOfATaskAndEndsTheOthers) {
  const auto marker = freshMarker();
  const auto nested = freshMarker();
  const auto retry = freshMarker();
  const Budget budget(4);
  const auto start = std::chrono::steady_clock::now();
  try {
    map(
        2,
        [&marker, &nested, &retry](const std::size_t index) -> std::string {
          if (index == 1) {
            if (std::filesystem::exists(marker)) {
              return "ran twice";
            }
            // Wait until a nested task has started so we can check its exit.
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::seconds(5);
            pid_t pid = 0;
            while (!(std::ifstream(nested) >> pid)) {
              if (std::chrono::steady_clock::now() >= deadline) {
                throw std::runtime_error("nested task did not start");
              }
              std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            std::ofstream(marker) << "ran";
            throw std::runtime_error("no answer");
          }
          // A retry must not block the caller from noticing the other error.
          if (!std::filesystem::exists(retry)) {
            std::ofstream(retry) << "retry";
            std::_Exit(0);
          }
          // Still running, with tasks of its own, when the other task throws.
          map(
              2,
              [&nested](const std::size_t task) -> std::string {
                if (task == 0) {
                  std::ofstream(nested) << ::getpid();
                }
                std::this_thread::sleep_for(std::chrono::seconds(10));
                return "";
              },
              [](const std::size_t /*nested*/, const std::string& /*answer*/) {
              });
          return "0";
        },
        [](const std::size_t /*index*/, const std::string& /*answer*/) {});
    ADD_FAILURE() << "map() did not throw";
  } catch (const std::runtime_error& error) {
    // The error of a task comes back as it was thrown, and the task does not
    // run again.
    EXPECT_EQ(std::string_view(error.what()), "no answer");
  }
  std::filesystem::remove(marker);
  std::filesystem::remove(retry);
  pid_t pid = 0;
  std::ifstream(nested) >> pid;
  std::filesystem::remove(nested);
  ASSERT_GT(pid, 0);
  EXPECT_TRUE(::kill(pid, 0) < 0 && errno == ESRCH);
  // map() does not wait for the work in the other tasks to finish.
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(8));
  EXPECT_TRUE(allReaped());
}

TEST(Forked, EndsATaskOnAnInterruptThatTheCallerIgnores) {
  const auto before = std::signal(SIGINT, SIG_IGN);
  // glibc defines sigset_t in a private header included by <signal.h>.
  // NOLINTBEGIN(misc-include-cleaner)
  sigset_t blocked{};
  sigset_t original{};
  // NOLINTEND(misc-include-cleaner)
  sigemptyset(&blocked);
  sigaddset(&blocked, SIGINT);
  ::sigprocmask(SIG_BLOCK, &blocked, &original);
  const Budget budget(2);
  try {
    map(
        1,
        [](const std::size_t /*index*/) -> std::string {
          static_cast<void>(std::raise(SIGINT));
          return "not interrupted";
        },
        [](const std::size_t /*index*/, const std::string& /*answer*/) {});
    ADD_FAILURE() << "map() did not throw";
  } catch (const std::runtime_error& error) {
    EXPECT_EQ(std::string_view(error.what()), "forked task 0 was interrupted");
  }
  ::sigprocmask(SIG_SETMASK, &original, nullptr);
  static_cast<void>(std::signal(SIGINT, before));
  EXPECT_TRUE(allReaped());
}

TEST(Forked, EndsTheTasksThatStillRunWhenTheCallerThrows) {
  const Budget budget(3);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(
      map(
          3,
          [](const std::size_t index) -> std::string {
            if (index > 0) {
              std::this_thread::sleep_for(std::chrono::seconds(30));
            }
            return "";
          },
          [](const std::size_t /*index*/, const std::string& /*answer*/) {
            throw std::runtime_error("stop");
          }),
      std::runtime_error);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(20));
  EXPECT_TRUE(allReaped());
}
#endif

TEST(Forked, ReadsBackWhatTheWriterWrote) {
  Writer out;
  out.put(std::uint32_t{7});
  out.put(std::string_view("way"));
  out.put(std::vector<std::uint16_t>{1, 2, 3});
  const auto bytes = out.take();

  Reader in(bytes);
  EXPECT_EQ(in.get<std::uint32_t>(), 7U);
  EXPECT_EQ(in.text(), "way");
  EXPECT_EQ(in.vector<std::uint16_t>(), (std::vector<std::uint16_t>{1, 2, 3}));
  EXPECT_THROW(static_cast<void>(in.get<std::uint8_t>()), std::runtime_error);

  Reader cut(std::string_view(bytes).substr(0, bytes.size() - 1));
  static_cast<void>(cut.get<std::uint32_t>());
  static_cast<void>(cut.text());
  EXPECT_THROW(static_cast<void>(cut.vector<std::uint16_t>()),
               std::runtime_error);
}

} // namespace
} // namespace mqt::scpd::pipeline::forked
