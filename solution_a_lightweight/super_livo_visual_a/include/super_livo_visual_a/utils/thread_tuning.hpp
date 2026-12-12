#pragma once

#include <pthread.h>
#include <sched.h>

#include <initializer_list>
#include <string>
#include <vector>

#include <cctype>
#include <cstdlib>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace superlivo_a {

/// 把当前线程绑到指定 CPU 核（失败时静默忽略，不改变原有调度行为）。
/// 用途：4 核开发板上把视觉管道线程固定到 1-3 号核，0 号核留给 LIO。
inline void setCurrentThreadAffinity(std::initializer_list<int> cores) {
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cores) {
    CPU_SET(c, &set);
  }
  (void)pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &set);
}

/// 解析 "8-13,15" 形式的 CPU 集合；非法项返回空。
inline std::vector<int> parseCpuSet(const std::string& text) {
  std::vector<int> cores;
  std::size_t pos = 0;
  while (pos < text.size()) {
    const std::size_t comma = text.find(',', pos);
    const std::string item = text.substr(
        pos, comma == std::string::npos ? std::string::npos : comma - pos);
    if (item.empty()) return {};
    const std::size_t dash = item.find('-');
    const std::string first = item.substr(0, dash);
    const std::string last = dash == std::string::npos ? first : item.substr(dash + 1);
    if (first.empty() || last.empty()) return {};
    char* end = nullptr;
    const long a = std::strtol(first.c_str(), &end, 10);
    if (end != first.c_str() + first.size() || a < 0 || a >= CPU_SETSIZE) return {};
    const long b = std::strtol(last.c_str(), &end, 10);
    if (end != last.c_str() + last.size() || b < a || b >= CPU_SETSIZE) return {};
    for (long c = a; c <= b; ++c) cores.push_back(static_cast<int>(c));
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return cores;
}

inline bool setCurrentThreadAffinity(const std::vector<int>& cores) {
  if (cores.empty()) return true;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cores) CPU_SET(c, &set);
  return pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &set) == 0;
}

/// 设置当前线程后续 OpenMP 并行域的线程数（ICV 是线程私有的，
/// 因此视觉 worker 设 3 不会影响 LIO 线程上的 1）。
inline void setCurrentThreadOmpThreads(int n) {
  (void)n;
#ifdef _OPENMP
  omp_set_num_threads(n);
#endif
}

}  // namespace superlivo_a
