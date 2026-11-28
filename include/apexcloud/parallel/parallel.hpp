#pragma once
#include <algorithm>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace apexcloud {
// Static, disjoint chunks. fn(i) must be safe for concurrent invocation.
// A worker exception is propagated after all workers join. No rollback is promised.
template<class Function>
void parallel_for(std::size_t count, Function fn, std::size_t threads = 1) {
  if (threads == 0) threads = std::max(1u, std::thread::hardware_concurrency());
  threads = std::min(threads, count);
  if (threads <= 1) { for (std::size_t i=0; i<count; ++i) fn(i); return; }
  std::exception_ptr error;
  std::mutex mutex;
  std::vector<std::jthread> workers;
  workers.reserve(threads);
  std::size_t begin = 0;
  for (std::size_t t=0; t<threads; ++t) {
    const auto end = begin + count / threads + (t < count % threads ? 1 : 0);
    workers.emplace_back([&, begin, end] {
      try { for (auto i=begin; i<end; ++i) fn(i); }
      catch (...) { std::lock_guard lock(mutex); if (!error) error=std::current_exception(); }
    });
    begin=end;
  }
  for (auto& worker : workers) worker.join();
  if (error) std::rethrow_exception(error);
}
}
