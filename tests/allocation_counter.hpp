#pragma once

#include <cstddef>

// Heap allocations since program start, counted by the replaced global
// operator new.
std::size_t AllocationCount() noexcept;
