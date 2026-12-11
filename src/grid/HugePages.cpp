/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/HugePages.hpp"

#include <cstddef>

#if defined(__linux__)
#include <sys/mman.h>
#include <unistd.h>

#include <cstdint>
#endif

namespace mqt::scpd::grid {

void adviseHugePages([[maybe_unused]] void* begin,
                     [[maybe_unused]] const std::size_t bytes) {
#if defined(__linux__) && defined(MADV_HUGEPAGE)
  const auto pageSize = sysconf(_SC_PAGESIZE);
  if (begin == nullptr || bytes == 0 || pageSize <= 0) {
    return;
  }
  // The advice takes whole pages: the first page that begins within the
  // range to the last that ends within it.
  const auto page = static_cast<std::uintptr_t>(pageSize);
  const auto start = reinterpret_cast<std::uintptr_t>(begin);
  const std::uintptr_t first = (start + page - 1) & ~(page - 1);
  const std::uintptr_t end = (start + bytes) & ~(page - 1);
  if (end <= first) {
    return;
  }
  // A refusal leaves the range as it is: the advice is a hint.
  static_cast<void>(
      madvise(reinterpret_cast<void*>(first), end - first, MADV_HUGEPAGE));
#endif
}

} // namespace mqt::scpd::grid
