#pragma once

#include <cstddef>

namespace glidepath::test {

// Heap allocations since program start, counted by the replaced global
// operator new.
std::size_t AllocationCount() noexcept;

}  // namespace glidepath::test