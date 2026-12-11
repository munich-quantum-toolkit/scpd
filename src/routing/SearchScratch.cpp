/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/SearchScratch.hpp"

#include "mqt-scpd/grid/HugePages.hpp"
#include "mqt-scpd/routing/Heading.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace mqt::scpd::routing {

SearchScratch::SearchScratch(const uint32_t width, const uint32_t height)
    : width_(width), height_(height), stride_(width == 0 ? 1 : width) {
  const std::size_t states =
      static_cast<std::size_t>(width) * height * NUM_HEADINGS;
  if (states > 0xFFFFFFFFULL) {
    throw std::invalid_argument("the grid has more states than a search index");
  }
  grid::allocateOnHugePages(cost_, states);
  grid::allocateOnHugePages(move_, states);
  setWindow(0, 0, width, height);
}

void SearchScratch::setWindow(const uint32_t originX, const uint32_t originY,
                              const uint32_t stride, const uint32_t rows) {
  originX_ = originX;
  originY_ = originY;
  stride_ = stride == 0 ? 1 : stride;
  const std::size_t states =
      static_cast<std::size_t>(stride_) * rows * NUM_HEADINGS;
  reached_.resize((states + 63) / 64);
}

void SearchScratch::beginSearch() {
  std::fill(reached_.begin(), reached_.end(), uint64_t{0});
}

void SearchScratch::setStart(const uint32_t index) {
  reach(index, 0);
  move_[index] = packMove(0, index & 7U);
}

} // namespace mqt::scpd::routing
