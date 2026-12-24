#include <Eigen/Dense>
#include <iostream>
#include <sched.h>
#include <sys/resource.h>
#include <thread>
#include <vector>

#include "aeroedge/version.hpp"

#ifdef AEROEDGE_HAS_VERILATOR
#include "aeroedge/sim/axis_smoke_harness.hpp"
#endif

int main() {
  std::cout << aeroedge::kProjectName << " v" << aeroedge::kProjectVersion
            << " environment self-check\n";
  std::cout << "  Hardware threads : " << std::thread::hardware_concurrency()
            << "\n";

  rlimit rt_lim{};
  if (getrlimit(RLIMIT_RTPRIO, &rt_lim) == 0) {
    std::cout << "  RLIMIT_RTPRIO    : soft=" << rt_lim.rlim_cur
              << " hard=" << rt_lim.rlim_max << "\n";
  }

  // Eigen3 quaternion sanity check
  const Eigen::Quaterniond q =
      Eigen::Quaterniond(Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()))
          .normalized();
  std::cout << "  Eigen3 norm      : " << q.norm() << "\n";

#ifdef AEROEDGE_HAS_VERILATOR
  std::vector<aeroedge::sim::AxisBeat> beats;
  for (uint32_t i = 0; i < 64; ++i) {
    beats.push_back({0xA0000000U | i, i == 63});
  }
  const auto res = aeroedge::sim::RunAxisRegSliceBackpressureTest(
      beats, /*seed=*/42U, /*valid_prob=*/0.7, /*ready_prob=*/0.6);
  std::cout << "  Verilator AXI-S  : sent=" << beats.size()
            << " recv=" << res.received.size()
            << " cycles=" << res.total_cycles
            << " timeout=" << (res.timed_out ? "true" : "false") << "\n";
#endif
  return 0;
}
