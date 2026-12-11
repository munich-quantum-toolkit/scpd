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

#include "mqt-scpd/grid/mqt_scpd_grid_export.hpp"

#include <cstddef>
#include <vector>

namespace mqt::scpd::grid {

/// Asks the kernel to back the pages within a range of memory with huge
/// pages, where the platform offers them on request (Linux: transparent
/// huge pages in `madvise` mode). The range keeps what it holds; where the
/// platform offers nothing, nothing happens. A search that touches a large
/// array at random misses the translation lookaside buffer at most
/// accesses on small pages, and seldom on huge ones.
///
/// Ask before the range is first touched: a page the process already holds
/// stays small until the kernel collapses it on its own.
MQT_SCPD_GRID_EXPORT void adviseHugePages(void* begin, std::size_t bytes);

/// Gives a vector `count` value-initialized elements on new storage that is
/// advised to be huge-page backed. What the vector held is dropped.
template <typename T>
void allocateOnHugePages(std::vector<T>& vector, const std::size_t count) {
  std::vector<T> fresh;
  // The storage is reserved, advised and then filled, in that order: the
  // advice has to come before the first touch, and `data()` names the
  // reserved storage on every standard library the project builds with.
  fresh.reserve(count);
  adviseHugePages(fresh.data(), count * sizeof(T));
  fresh.resize(count);
  vector.swap(fresh);
}

} // namespace mqt::scpd::grid
