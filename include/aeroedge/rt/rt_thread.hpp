#pragma once

#include <cerrno>
#include <cstdint>
#include <ctime>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <thread>

namespace aeroedge::rt {

struct RtConfig {
  int cpu_core = -1;       // >= 0 pins thread to specific CPU core
  int rt_priority = 0;     // 1..99 attempts SCHED_FIFO; 0 leaves SCHED_OTHER
  bool lock_memory = false;
  const char* name = "aeroedge_rt";
};

struct RtStatus {
  bool affinity_applied = false;
  bool sched_fifo_applied = false;
  bool mlockall_applied = false;
  int applied_core = -1;
  int applied_priority = 0;
  int affinity_errno = 0;
  int sched_errno = 0;
  int mlock_errno = 0;

  [[nodiscard]] const char* ModeString() const noexcept {
    if (sched_fifo_applied && affinity_applied) return "SCHED_FIFO+PINNED";
    if (sched_fifo_applied) return "SCHED_FIFO";
    if (affinity_applied) return "SCHED_OTHER+PINNED(UNPRIVILEGED)";
    return "SCHED_OTHER(UNPINNED)";
  }
};

inline uint64_t NowMonotonicRawNs() noexcept {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
         static_cast<uint64_t>(ts.tv_nsec);
}

inline RtStatus ConfigureCurrentThread(const RtConfig& cfg) noexcept {
  RtStatus st{};
  const pthread_t self = pthread_self();

  if (cfg.name != nullptr) {
    pthread_setname_np(self, cfg.name);
  }

  // 1. CPU Affinity (works without root on Linux)
  if (cfg.cpu_core >= 0) {
    const unsigned int hw_cores = std::thread::hardware_concurrency();
    const int target_core =
        (hw_cores > 0U) ? (cfg.cpu_core % static_cast<int>(hw_cores)) : 0;
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(static_cast<std::size_t>(target_core), &cpuset);
    const int rc = pthread_setaffinity_np(self, sizeof(cpu_set_t), &cpuset);
    if (rc == 0) {
      st.affinity_applied = true;
      st.applied_core = target_core;
    } else {
      st.affinity_errno = rc;
    }
  }

  // 2. Lock memory pages against paging jitter (requires CAP_IPC_LOCK or RLIMIT_MEMLOCK)
  if (cfg.lock_memory) {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
      st.mlockall_applied = true;
    } else {
      st.mlock_errno = errno;
    }
  }

  // 3. Real-time SCHED_FIFO scheduling (requires CAP_SYS_NICE or RLIMIT_RTPRIO)
  if (cfg.rt_priority > 0) {
    sched_param sp{};
    sp.sched_priority = cfg.rt_priority;
    const int rc = pthread_setschedparam(self, SCHED_FIFO, &sp);
    if (rc == 0) {
      st.sched_fifo_applied = true;
      st.applied_priority = cfg.rt_priority;
    } else {
      st.sched_errno = rc;
    }
  }

  return st;
}

}  // namespace aeroedge::rt
