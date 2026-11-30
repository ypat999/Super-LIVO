#pragma once

#include <pthread.h>
#include <sched.h>

#include <initializer_list>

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

/// 设置当前线程后续 OpenMP 并行域的线程数（ICV 是线程私有的，
/// 因此视觉 worker 设 3 不会影响 LIO 线程上的 1）。
inline void setCurrentThreadOmpThreads(int n) {
  (void)n;
#ifdef _OPENMP
  omp_set_num_threads(n);
#endif
}

}  // namespace superlivo_a
