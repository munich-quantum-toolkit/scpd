/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#pragma once

#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

/**
 * @brief The parallel tasks of the feedline insertion.
 *
 * A task runs in a copy of the process forked off the state it starts from.
 * The copy shares every page of the process until it writes one, so a task
 * sees exactly that state, whatever the other tasks do, and only the bytes it
 * hands back reach the caller. So the result of a set of tasks does not depend
 * on how many tasks run at once, as long as the caller does not change what
 * the tasks read while it takes the answers.
 *
 * One budget limits how many processes run at once in the whole process tree,
 * nested tasks included. A pipe holds a token for every process beyond the
 * first, as the jobserver of make does. A process that waits on its tasks runs
 * none itself, so it may always keep one task running without a token. Every
 * further task takes a token and gives it back when it ends.
 *
 * Windows has no fork: there the tasks run one after the other in the calling
 * process, so a task must leave the state that later tasks read as it was.
 */
namespace mqt::scpd::pipeline::forked {

/**
 * @brief The budget of processes that run at once.
 *
 * One budget is open at a time. A budget opened while another is open holds
 * the open one, and the budget closes when the last object that holds it
 * goes. So stages in two threads share one budget. A budget opened in a task
 * changes nothing.
 */
class MQT_SCPD_PIPELINE_EXPORT Budget {
public:
  /**
   * @brief Opens the budget.
   * @param threads How many processes run at once, at most 64. Zero takes the
   * performance cores on macOS and the cores that the process may run on
   * elsewhere.
   */
  explicit Budget(std::uint32_t threads);
  Budget(const Budget&) = delete;
  Budget& operator=(const Budget&) = delete;
  Budget(Budget&&) = delete;
  Budget& operator=(Budget&&) = delete;
  ~Budget();

  /**
   * @brief The number of processes that the open budget allows.
   * @return The number, or one when no budget is open and on Windows.
   */
  [[nodiscard]] static std::uint32_t threads();

private:
  bool opened = false;
};

/**
 * @brief Runs tasks, each in a forked copy of the process.
 *
 * At most as many tasks run at once as the open budget allows. A task that
 * dies or hands back an answer that is not whole runs once more while the
 * caller waits for it. A task ends on an interrupt (SIGINT) or a request to
 * stop (SIGTERM), whatever the caller does on them, and when the caller dies.
 * When map() leaves by an
 * exception, it first kills and reaps the tasks that still run.
 *
 * @param count The number of tasks.
 * @param work Runs the task of an index and returns its answer.
 * @param done Receives the index and the answer of each task, in the order of
 * the indices, as soon as the answers up to that index are in. Tasks that have
 * not started yet see what it changes, so it must not change what `work` reads.
 * @throws std::runtime_error With the message of the error when a task
 * throws; when a task is interrupted or fails twice; or when a pipe or a fork
 * cannot be made. An exception of `done` passes through.
 */
MQT_SCPD_PIPELINE_EXPORT void
map(std::size_t count, const std::function<std::string(std::size_t)>& work,
    const std::function<void(std::size_t, const std::string&)>& done);

/**
 * @brief The bytes that a task hands back, written field by field.
 */
class Writer {
public:
  /**
   * @brief Writes a value as its bytes.
   * @param value The value.
   */
  template <typename T>
    requires std::is_trivially_copyable_v<T>
  void put(const T& value) {
    const auto* const first = reinterpret_cast<const char*>(&value);
    bytes.append(first, sizeof(T));
  }

  /**
   * @brief Writes a text and its length.
   * @param text The text.
   */
  void put(const std::string_view text) {
    put(static_cast<std::uint64_t>(text.size()));
    bytes.append(text);
  }

  /**
   * @brief Writes the values of a vector and their count.
   * @param values The values.
   */
  template <typename T>
    requires std::is_trivially_copyable_v<T>
  void put(const std::vector<T>& values) {
    put(static_cast<std::uint64_t>(values.size()));
    const auto* const first = reinterpret_cast<const char*>(values.data());
    bytes.append(first, values.size() * sizeof(T));
  }

  /**
   * @brief Takes the bytes written so far.
   * @return The bytes.
   */
  [[nodiscard]] std::string take() { return std::move(bytes); }

private:
  std::string bytes;
};

/**
 * @brief Reads back what a Writer wrote, in the same order.
 */
class Reader {
public:
  /**
   * @brief Starts to read an answer.
   * @param answer The bytes. They must outlive the reader.
   */
  explicit Reader(const std::string_view answer) : bytes(answer) {}

  /**
   * @brief Reads a value.
   * @return The value.
   * @throws std::runtime_error When the answer ends before the value.
   */
  template <typename T>
    requires std::is_trivially_copyable_v<T>
  [[nodiscard]] T get() {
    T value{};
    need(sizeof(T));
    std::memcpy(&value, bytes.data() + at, sizeof(T));
    at += sizeof(T);
    return value;
  }

  /**
   * @brief Reads a text.
   * @return The text.
   * @throws std::runtime_error When the answer ends before the text.
   */
  [[nodiscard]] std::string text() {
    const auto size = static_cast<std::size_t>(get<std::uint64_t>());
    need(size);
    std::string out(bytes.substr(at, size));
    at += size;
    return out;
  }

  /**
   * @brief Reads the values of a vector.
   * @return The values.
   * @throws std::runtime_error When the answer ends before the values.
   */
  template <typename T>
    requires std::is_trivially_copyable_v<T>
  [[nodiscard]] std::vector<T> vector() {
    const auto size = static_cast<std::size_t>(get<std::uint64_t>());
    if (size > (bytes.size() - at) / sizeof(T)) {
      throw std::runtime_error("forked task: answer cut short");
    }
    std::vector<T> out(size);
    if (size > 0) {
      std::memcpy(out.data(), bytes.data() + at, size * sizeof(T));
    }
    at += size * sizeof(T);
    return out;
  }

private:
  void need(const std::size_t size) const {
    if (size > bytes.size() - at) {
      throw std::runtime_error("forked task: answer cut short");
    }
  }
  std::string_view bytes;
  std::size_t at = 0;
};

} // namespace mqt::scpd::pipeline::forked
