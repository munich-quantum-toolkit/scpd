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
// order of the answers, what a task leaves of the caller's state, the second
// run of a task that dies, and the bytes of an answer.

#include "mqt-scpd/pipeline/Forked.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline::forked {
namespace {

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
TEST(Forked, RunsATaskThatDiesOnceMore) {
  std::random_device seed;
  const auto marker =
      std::filesystem::temp_directory_path() /
      ("mqt-scpd-forked-" + std::to_string(seed()) + std::to_string(seed()));
  std::filesystem::remove(marker);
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

TEST(Forked, ThrowsWhenATaskFailsTwice) {
  const Budget budget(2);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(
      map(
          2,
          [](const std::size_t index) -> std::string {
            if (index == 1) {
              throw std::runtime_error("no answer");
            }
            // Still running when the other task fails for the second time.
            std::this_thread::sleep_for(std::chrono::seconds(30));
            return "0";
          },
          [](const std::size_t /*index*/, const std::string& /*answer*/) {}),
      std::runtime_error);
  // The failure ends the task that still runs.
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(30));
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
