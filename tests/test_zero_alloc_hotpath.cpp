// Standalone executable proving ZERO dynamic heap allocations occur inside the
// RT hot path (SPSC pop -> ESKF Predict/Update -> SafetyFsm -> SPSC push).

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <new>

#include "aeroedge/common/types.hpp"
#include "aeroedge/fault/fault_injector.hpp"
#include "aeroedge/fusion/eskf.hpp"
#include "aeroedge/rt/spsc_ring_buffer.hpp"

namespace {

thread_local bool g_guard_active = false;
thread_local uint64_t g_alloc_count = 0;

struct ScopedNoHeapAllocGuard {
  ScopedNoHeapAllocGuard() noexcept {
    g_alloc_count = 0;
    g_guard_active = true;
  }
  ~ScopedNoHeapAllocGuard() noexcept { g_guard_active = false; }
  [[nodiscard]] uint64_t Allocations() const noexcept { return g_alloc_count; }
};

}  // namespace

#if !defined(__SANITIZE_ADDRESS__) && !defined(__SANITIZE_THREAD__)
void* operator new(std::size_t size) {
  if (g_guard_active) {
    ++g_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1 : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }
#endif

int main() {
  using aeroedge::AuxType;
  using aeroedge::ImuFramePacket;
  using aeroedge::TelemetryRecord;
  using aeroedge::fault::SafetyFsm;
  using aeroedge::fusion::Eskf;
  using aeroedge::rt::SpscRingBuffer;

  auto in_q = std::make_unique<SpscRingBuffer<ImuFramePacket, 1024>>();
  auto out_q = std::make_unique<SpscRingBuffer<TelemetryRecord, 1024>>();
  Eskf eskf;
  SafetyFsm fsm;

  ImuFramePacket sample{};
  sample.valid_frame = true;
  sample.filtered_imu.accel_m_s2 = {0.1, -0.2, 9.81};
  sample.filtered_imu.gyro_rad_s = {0.02, -0.01, 0.03};
  sample.aux_baro.type = AuxType::kBaro;
  sample.aux_baro.baro_alt_m = 10.0;
  sample.aux_mag.type = AuxType::kMag;
  sample.aux_mag.mag_body = {0.42, 0.0, -0.9075};
  sample.aux_vo.type = AuxType::kVo;
  sample.aux_vo.vo_pos_m = {0.0, 0.0, 10.0};
  sample.aux_vo.vo_vel_m_s = {0.0, 0.0, 0.0};

  uint64_t hot_path_allocs = 0;
  {
    ScopedNoHeapAllocGuard guard;
    for (uint32_t i = 0; i < 2000; ++i) {
      sample.raw_imu.timestamp_ns = static_cast<uint64_t>(i) * 1'000'000ULL;
      sample.raw_imu.seq = i;
      (void)in_q->TryPush(sample);

      ImuFramePacket pkt{};
      if (in_q->TryPop(pkt)) {
        eskf.Predict(pkt.filtered_imu, 0.001);
        bool mag_rej = false;
        if ((i % 20U) == 0U) {
          eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
          mag_rej = !eskf.UpdateMag(Eigen::Vector3d(
              pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
          eskf.UpdateVo(
              Eigen::Vector3d(pkt.aux_vo.vo_pos_m[0], pkt.aux_vo.vo_pos_m[1],
                              pkt.aux_vo.vo_pos_m[2]),
              Eigen::Vector3d(pkt.aux_vo.vo_vel_m_s[0], pkt.aux_vo.vo_vel_m_s[1],
                              pkt.aux_vo.vo_vel_m_s[2]));
        }
        const auto dec = fsm.Step(pkt, eskf.AttitudeStdDeg(), mag_rej, 400000U);
        eskf.SetImuNoiseScale(dec.imu_noise_scale);

        TelemetryRecord rec{};
        rec.seq = i;
        rec.safety_state = dec.state;
        (void)out_q->TryPush(rec);
        TelemetryRecord drained{};
        (void)out_q->TryPop(drained);
      }
    }
    hot_path_allocs = guard.Allocations();
  }

  std::cout << "RT Hot-Path Zero-Allocation Proof (2000 ESKF+FSM+SPSC iterations): "
            << "heap_allocs=" << hot_path_allocs << "\n";
  if (hot_path_allocs != 0) {
    std::cerr << "FAIL: Detected " << hot_path_allocs << " heap allocations in RT hot path!\n";
    return 1;
  }
  return 0;
}
