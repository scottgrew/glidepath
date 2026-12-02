#include "tests/allocation_counter.hpp"

#include <atomic>
#include <cstdlib>
#include <new>

std::atomic<std::size_t> g_test_allocations{0};

namespace glidepath::test {

std::size_t AllocationCount() noexcept {
  return g_test_allocations.load(std::memory_order_relaxed);
}

}  // namespace glidepath::test

void* operator new(std::size_t size) {
  void* ptr = std::malloc(size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  g_test_allocations.fetch_add(1, std::memory_order_relaxed);
  return ptr;
}

void* operator new[](std::size_t size) {
  void* ptr = std::malloc(size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  g_test_allocations.fetch_add(1, std::memory_order_relaxed);
  return ptr;
}

void operator delete(void* ptr) noexcept {
  std::free(ptr);
}
void operator delete[](void* ptr) noexcept {
  std::free(ptr);
}
void operator delete(void* ptr, std::size_t) noexcept {
  std::free(ptr);
}
void operator delete[](void* ptr, std::size_t) noexcept {
  std::free(ptr);
}