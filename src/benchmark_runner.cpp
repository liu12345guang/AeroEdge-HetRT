// AeroEdge-HetRT Full Heterogeneous Co-Simulation Benchmark & Ablation Runner
//
// Executes all experiments defined in docs/BENCHMARK_PLAN.md:
//   - Ablation A: Baseline (std::mutex + heap alloc + unpinned) vs. AeroEdge-RT (Lock-Free SPSC + 0-alloc + Core-Pinned/SCHED_FIFO)
//   - Ablation B: B0 (Raw IMU + ESKF) vs. B1 (PS-Only Float64 Notch+Goertzel + ESKF) vs. B2 (PS+PL Verilated RTL + ESKF)
//   - Fault Injection F1..F5: Blade-chip surge, RPM chirp, packet dropout burst, sensor freeze, bias jump + mag anomaly
//   - Waveform export: results/pl_fault_backpressure.fst (AXI-Stream backpressure + atomic shadow swap + HW IRQ)

#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <numbers>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/fault/fault_injector.hpp"
#include "aeroedge/fusion/eskf.hpp"
#include "aeroedge/rt/rt_thread.hpp"
#include "aeroedge/rt/spsc_ring_buffer.hpp"
#include "aeroedge/sim/uav_dynamics_sil.hpp"

#ifdef AEROEDGE_HAS_VERILATOR
#include "aeroedge/sim/virtual_axi_dma.hpp"
#endif

namespace {

using namespace aeroedge;

struct LatencyStats {
  double p50_us = 0.0;
  double p95_us = 0.0;
  double p99_us = 0.0;
  double p999_us = 0.0;
  double max_us = 0.0;
  double mean_us = 0.0;
  std::string rt_mode;
};

LatencyStats ComputeLatencyStats(std::vector<uint64_t> samples_ns,
                                 const std::string& mode) {
  LatencyStats st{};
  st.rt_mode = mode;
  if (samples_ns.empty()) return st;
  std::sort(samples_ns.begin(), samples_ns.end());
  auto pct = [&](double p) -> double {
    const std::size_t idx = std::min(
        samples_ns.size() - 1U,
        static_cast<std::size_t>(std::llround(p * static_cast<double>(samples_ns.size() - 1U))));
    return static_cast<double>(samples_ns[idx]) / 1000.0;
  };
  double sum = 0.0;
  for (uint64_t v : samples_ns) sum += static_cast<double>(v);
  st.mean_us = (sum / static_cast<double>(samples_ns.size())) / 1000.0;
  st.p50_us = pct(0.50);
  st.p95_us = pct(0.95);
  st.p99_us = pct(0.99);
  st.p999_us = pct(0.999);
  st.max_us = static_cast<double>(samples_ns.back()) / 1000.0;
  return st;
}

// ---------------------------------------------------------------------------
// Ablation A: RT Determinism (A0 Baseline Mutex+Heap vs. A1 Lock-Free+Pinned)
// ---------------------------------------------------------------------------
void RunAblationA(const std::filesystem::path& out_dir,
                  LatencyStats& a0_stats,
                  LatencyStats& a1_stats) {
  constexpr uint32_t kNumFrames = 10'000U;
  constexpr uint64_t kPeriodNs = 250'000ULL;  // 4 kHz stress rate (250 us period)

  auto sleep_until_ns = [](uint64_t target_ns) {
    // Sleep via nanosleep while > 45 us away to avoid burning Linux CFS vruntime,
    // then short spin for the final microseconds for sub-us dispatch precision.
    while (true) {
      const uint64_t now = rt::NowMonotonicRawNs();
      if (now >= target_ns) break;
      const uint64_t rem = target_ns - now;
      if (rem > 50'000ULL) {
        timespec req{};
        const uint64_t sleep_ns = rem - 35'000ULL;
        req.tv_sec = static_cast<time_t>(sleep_ns / 1'000'000'000ULL);
        req.tv_nsec = static_cast<long>(sleep_ns % 1'000'000'000ULL);
        nanosleep(&req, nullptr);
      } else {
#if defined(__x86_64__)
        __builtin_ia32_pause();
#endif
      }
    }
  };

  // Controlled background CPU + allocator pressure isolated on Core 3 (leaves Cores 0/1/2 clean for RT)
  std::atomic<bool> noise_stop{false};
  std::thread noise_thread([&]() {
    rt::RtConfig ncfg{};
    ncfg.cpu_core = 3;
    ncfg.rt_priority = 0;
    ncfg.name = "bg_stress";
    (void)rt::ConfigureCurrentThread(ncfg);
    std::vector<double> scratch;
    volatile double sink = 0.0;
    while (!noise_stop.load(std::memory_order_relaxed)) {
      scratch.resize(4096);
      for (std::size_t j = 0; j < scratch.size(); ++j) {
        scratch[j] = std::sin(static_cast<double>(j) * 0.01);
      }
      sink += scratch[100];
      scratch.clear();
      scratch.shrink_to_fit();
    }
    (void)sink;
  });

  auto build_sample = [](uint32_t seq) {
    ImuFramePacket pkt{};
    pkt.valid_frame = true;
    pkt.raw_imu.seq = seq;
    pkt.raw_imu.timestamp_ns = static_cast<uint64_t>(seq) * 1'000'000ULL;
    pkt.filtered_imu = pkt.raw_imu;
    pkt.filtered_imu.accel_m_s2 = {0.1, -0.1, 9.81};
    pkt.filtered_imu.gyro_rad_s = {0.02, -0.01, 0.015};
    if ((seq % 20U) == 0U) {
      pkt.aux_baro.type = AuxType::kBaro;
      pkt.aux_baro.baro_alt_m = 10.0;
      pkt.aux_mag.type = AuxType::kMag;
      pkt.aux_mag.mag_body = {0.68, 0.0, -0.733};
      pkt.aux_vo.type = AuxType::kVo;
      pkt.aux_vo.vo_pos_m = {0.0, 0.0, 10.0};
      pkt.aux_vo.vo_vel_m_s = {0.0, 0.0, 0.0};
    }
    return pkt;
  };

  // --- A0: Baseline (std::mutex + std::deque + hot-path heap alloc + unpinned) ---
  std::vector<uint64_t> a0_lat_ns;
  a0_lat_ns.reserve(kNumFrames);
  {
    std::mutex mtx;
    std::deque<ImuFramePacket> q;
    std::atomic<bool> contender_stop{false};

    // Contending non-RT telemetry logger locking the same mutex & serializing snapshot
    std::thread contender([&]() {
      while (!contender_stop.load(std::memory_order_relaxed)) {
        {
          std::lock_guard<std::mutex> lk(mtx);
          volatile std::size_t sz = q.size();
          std::vector<double> snap(512, static_cast<double>(sz));
          const uint64_t hold_end = rt::NowMonotonicRawNs() + 25'000ULL;
          while (rt::NowMonotonicRawNs() < hold_end) {
            snap[0] += 0.001;
          }
          volatile double s = snap[0];
          (void)s;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(120));
      }
    });

    std::thread consumer([&]() {
      fusion::Eskf eskf;
      fault::SafetyFsm fsm;
      uint32_t processed = 0;
      while (processed < kNumFrames) {
        ImuFramePacket pkt{};
        bool got = false;
        {
          std::lock_guard<std::mutex> lk(mtx);
          if (!q.empty()) {
            pkt = q.front();
            q.pop_front();
            got = true;
          }
        }
        if (!got) {
          std::this_thread::yield();
          continue;
        }
        // Typical naive C++ anti-pattern: per-frame heap allocation on hot path
        auto temp_buf = std::make_unique<std::vector<double>>(1024, 1.0);
        eskf.Predict(pkt.filtered_imu, 0.001);
        if (pkt.aux_vo.type == AuxType::kVo) {
          eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
          eskf.UpdateMag(Eigen::Vector3d(
              pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
          eskf.UpdateVo(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        (void)fsm.Step(pkt, eskf.AttitudeStdDeg(), false, 20'000'000U);
        const uint64_t end_ns = rt::NowMonotonicRawNs();
        a0_lat_ns.push_back(end_ns - pkt.enqueue_ns);
        ++processed;
        temp_buf->clear();
      }
    });

    uint64_t next_tick = rt::NowMonotonicRawNs() + kPeriodNs;
    for (uint32_t i = 0; i < kNumFrames; ++i) {
      sleep_until_ns(next_tick);
      auto pkt = build_sample(i);
      pkt.enqueue_ns = rt::NowMonotonicRawNs();
      {
        std::lock_guard<std::mutex> lk(mtx);
        q.push_back(pkt);
      }
      next_tick += kPeriodNs;
    }
    consumer.join();
    contender_stop.store(true);
    contender.join();
  }
  a0_stats = ComputeLatencyStats(a0_lat_ns, "BASELINE_MUTEX_HEAP_UNPINNED");

  // --- A1: AeroEdge-RT (Lock-Free 64B-aligned SPSC + 0-alloc + Core-Pinned + SCHED_FIFO attempt) ---
  std::vector<uint64_t> a1_lat_ns;
  a1_lat_ns.reserve(kNumFrames);
  rt::RtStatus rt_st{};
  {
    auto rb = std::make_unique<rt::SpscRingBuffer<ImuFramePacket, 1024>>();

    std::thread consumer([&]() {
      rt::RtConfig cfg{};
      cfg.cpu_core = 1;
      cfg.rt_priority = 80;
      cfg.lock_memory = true;
      cfg.name = "aeroedge_rt_eskf";
      rt_st = rt::ConfigureCurrentThread(cfg);

      fusion::Eskf eskf;
      fault::SafetyFsm fsm;
      uint32_t processed = 0;
      uint32_t idle_spins = 0;
      ImuFramePacket pkt{};
      while (processed < kNumFrames) {
        if (!rb->TryPop(pkt)) {
          if (!rt_st.sched_fifo_applied && ++idle_spins >= 32U) {
            // Cooperative yield on unprivileged CFS avoids 1.5 ms vruntime preemption
            // without introducing 50 us hrtimer sleep slack.
            std::this_thread::yield();
            idle_spins = 0;
          } else {
#if defined(__x86_64__)
            __builtin_ia32_pause();
#endif
          }
          continue;
        }
        idle_spins = 0;
        eskf.Predict(pkt.filtered_imu, 0.001);
        if (pkt.aux_vo.type == AuxType::kVo) {
          eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
          eskf.UpdateMag(Eigen::Vector3d(
              pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
          eskf.UpdateVo(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        (void)fsm.Step(pkt, eskf.AttitudeStdDeg(), false, 20'000'000U);
        const uint64_t end_ns = rt::NowMonotonicRawNs();
        a1_lat_ns.push_back(end_ns - pkt.enqueue_ns);
        ++processed;
      }
    });

    rt::RtConfig pcfg{};
    pcfg.cpu_core = 0;
    pcfg.rt_priority = 75;
    pcfg.name = "aeroedge_vpl";
    (void)rt::ConfigureCurrentThread(pcfg);

    uint64_t next_tick = rt::NowMonotonicRawNs() + kPeriodNs;
    for (uint32_t i = 0; i < kNumFrames; ++i) {
      sleep_until_ns(next_tick);
      auto pkt = build_sample(i);
      pkt.enqueue_ns = rt::NowMonotonicRawNs();
      while (!rb->TryPush(pkt)) {
#if defined(__x86_64__)
        __builtin_ia32_pause();
#endif
      }
      next_tick += kPeriodNs;
    }
    consumer.join();
  }
  a1_stats = ComputeLatencyStats(a1_lat_ns, rt_st.ModeString());

  noise_stop.store(true);
  noise_thread.join();

  // Save raw latency CSV for CDF plotting
  std::ofstream csv(out_dir / "ablation_a_latency.csv");
  csv << "frame,a0_baseline_us,a1_rt_us\n";
  for (uint32_t i = 0; i < kNumFrames; ++i) {
    csv << i << "," << std::fixed << std::setprecision(3)
        << (static_cast<double>(a0_lat_ns[i]) / 1000.0) << ","
        << (static_cast<double>(a1_lat_ns[i]) / 1000.0) << "\n";
  }
}

// ---------------------------------------------------------------------------
// Ablation B + Fault Injection Runner (B0 Raw / B1 PS-Float / B2 PS+PL Co-Sim)
// ---------------------------------------------------------------------------
enum class PipelineMode {
  kB0RawBypass,
  kB1PsOnlyFloat,
  kB2PsPlVerilator,
};

struct ScenarioSummary {
  std::string name;
  double roll_rmse_deg = 0.0;
  double pitch_rmse_deg = 0.0;
  double yaw_rmse_deg = 0.0;
  double att_rmse_deg = 0.0;
  double pos_rmse_m = 0.0;
  double ps_cpu_us_per_frame = 0.0;
  double pl_sqnr_db = 0.0;
  uint32_t pl_cycles_per_frame = 0;
  double pl_hw_latency_ns = 0.0;
  uint32_t mag_rejected = 0;
  uint32_t mag_injected = 0;
  bool fault_detected = false;
  double fault_detect_ms = -1.0;
};

ScenarioSummary RunPipelineScenario(const std::string& label,
                                    PipelineMode mode,
                                    fault::FaultScenario fault_sc,
                                    double duration_s,
                                    const std::filesystem::path& csv_path,
                                    const std::string& fst_path = "") {
  sim::SilConfig sil_cfg;
  sil_cfg.duration_s = duration_s;
  sim::UavDynamicsSil sil(sil_cfg);
  fault::FaultInjector injector(fault_sc);

  dsp::CascadedNotch6ChFloat cpu_notch;
  std::array<dsp::GoertzelMonitorCpu, 3> cpu_goertzel{};

  // Golden float reference running alongside B2 to compute exact PL fixed-point SQNR
  dsp::CascadedNotch6ChFloat sqnr_ref_notch;

  const auto init_s1 = dsp::DesignNotch(1000.0, sil_cfg.base_vib_freq_hz, 8.0);
  const auto init_s2 = dsp::DesignNotch(1000.0, 2.0 * sil_cfg.base_vib_freq_hz, 8.0);
  cpu_notch.SetStageCoeffs(0, init_s1);
  cpu_notch.SetStageCoeffs(1, init_s2);
  sqnr_ref_notch.SetStageCoeffs(0, init_s1);
  sqnr_ref_notch.SetStageCoeffs(1, init_s2);

#ifdef AEROEDGE_HAS_VERILATOR
  std::unique_ptr<sim::VirtualAxiDma> pl;
  if (mode == PipelineMode::kB2PsPlVerilator) {
    pl = std::make_unique<sim::VirtualAxiDma>(fst_path);
    pl->ConfigureNotchStages(init_s1, init_s2, /*commit_shadow=*/true);
    // Threshold tuned above 6.5 rad/s nominal (~10.5M in Q24.8) so F1 blade-chip surge (>55M) triggers cleanly
    pl->ConfigureSpectralMonitor(/*energy_thresh_q24_8=*/20'000'000U, /*hyst_windows=*/2U, /*ch=*/0U);
  }
#endif

  fusion::Eskf eskf;
  fault::SafetyFsm fsm;

  const auto p0 = sil.Step();
  eskf.Reset(Eigen::Vector3d(p0.truth.pos_m[0], p0.truth.pos_m[1], p0.truth.pos_m[2]),
             Eigen::Vector3d(p0.truth.vel_m_s[0], p0.truth.vel_m_s[1], p0.truth.vel_m_s[2]),
             Eigen::Quaterniond(p0.truth.quat_wxyz[0], p0.truth.quat_wxyz[1],
                                p0.truth.quat_wxyz[2], p0.truth.quat_wxyz[3]));

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t_s,raw_gx,filt_gx,truth_roll,truth_pitch,truth_yaw,"
        << "est_roll,est_pitch,est_yaw,att_err_deg,pos_err_m,"
        << "truth_bg_x,est_bg_x,inj_vib_hz,pl_peak_hz,pl_peak_energy,"
        << "pl_irq,safety_state,ref_float_gx\n";
  }

  double sum_roll2 = 0.0;
  double sum_pitch2 = 0.0;
  double sum_yaw2 = 0.0;
  double sum_att2 = 0.0;
  double sum_pos2 = 0.0;
  uint32_t eval_cnt = 0;

  double sqnr_sig = 0.0;
  double sqnr_err = 0.0;

  uint64_t ps_cpu_total_ns = 0;
  uint32_t pl_cycles_sample = 0;
  uint32_t mag_injected = 0;
  uint32_t mag_rejected_fault = 0;
  uint32_t vo_reject_streak = 0;
  bool fault_detected = false;
  double fault_detect_ms = -1.0;

  // Fault onset reference time for detection latency calculation
  double fault_onset_s = -1.0;
  if (fault_sc == fault::FaultScenario::kF1BladeChipSurge) fault_onset_s = 10.0;
  if (fault_sc == fault::FaultScenario::kF3PacketDropBurst) fault_onset_s = 8.0;
  if (fault_sc == fault::FaultScenario::kF4SensorFreeze) fault_onset_s = 12.0;
  if (fault_sc == fault::FaultScenario::kF5BiasJumpAndMagFault) fault_onset_s = 14.0;

  const uint32_t total_steps = sil.TotalSteps();

  for (uint32_t k = 1; k < total_steps; ++k) {
    const double t = static_cast<double>(k) * sil.Dt();
    if (injector.ShouldApplyBiasJump(t)) {
      sil.AddGyroBiasStep(Eigen::Vector3d(0.15, -0.08, 0.05));
    }

    double f_ov = -1.0;
    double amp_sc = 1.0;
    injector.GetVibrationProfile(t, f_ov, amp_sc);
    auto pkt = sil.Step(f_ov, amp_sc);
    injector.ApplyToPacket(t, pkt);

    double ref_float_gx = pkt.raw_imu.gyro_rad_s[0];
    std::array<double, 6> ref_arr{};

    // --- Front-End PL Hardware Stage (outside PS CPU timer) ---
    if (mode == PipelineMode::kB2PsPlVerilator) {
#ifdef AEROEDGE_HAS_VERILATOR
      if (pkt.valid_frame) {
        const std::array<double, 6> raw_arr{
            pkt.raw_imu.gyro_rad_s[0], pkt.raw_imu.gyro_rad_s[1], pkt.raw_imu.gyro_rad_s[2],
            pkt.raw_imu.accel_m_s2[0], pkt.raw_imu.accel_m_s2[1], pkt.raw_imu.accel_m_s2[2],
        };
        ref_arr = sqnr_ref_notch.ProcessFrame(raw_arr);
        ref_float_gx = ref_arr[0];

        const double ready_p = (!fst_path.empty() && t >= 9.95 && t <= 10.35) ? 0.6 : 1.0;
        (void)pl->TransferImuFrame(pkt.raw_imu, pkt.filtered_imu, pkt.pl_status, ready_p, k);
        if (ready_p >= 1.0 && pl_cycles_sample == 0U) {
          pl_cycles_sample = pkt.pl_status.frame_latency_cycles;
        }
        if (k >= 500U && fault_sc == fault::FaultScenario::kNone) {
          const std::array<double, 6> pl_arr{
              pkt.filtered_imu.gyro_rad_s[0], pkt.filtered_imu.gyro_rad_s[1],
              pkt.filtered_imu.gyro_rad_s[2], pkt.filtered_imu.accel_m_s2[0],
              pkt.filtered_imu.accel_m_s2[1], pkt.filtered_imu.accel_m_s2[2],
          };
          for (std::size_t ch = 0; ch < 6; ++ch) {
            const double e = pl_arr[ch] - ref_arr[ch];
            sqnr_sig += ref_arr[ch] * ref_arr[ch];
            sqnr_err += e * e;
          }
        }
      }
#endif
    }

    // --- Timed PS Real-Time CPU Work ---
    const uint64_t cpu_t0 = rt::NowMonotonicRawNs();

    if (mode == PipelineMode::kB1PsOnlyFloat && pkt.valid_frame) {
      const std::array<double, 6> raw_arr{
          pkt.raw_imu.gyro_rad_s[0], pkt.raw_imu.gyro_rad_s[1], pkt.raw_imu.gyro_rad_s[2],
          pkt.raw_imu.accel_m_s2[0], pkt.raw_imu.accel_m_s2[1], pkt.raw_imu.accel_m_s2[2],
      };
      const auto filt_arr = cpu_notch.ProcessFrame(raw_arr);
      pkt.filtered_imu.gyro_rad_s = {filt_arr[0], filt_arr[1], filt_arr[2]};
      pkt.filtered_imu.accel_m_s2 = {filt_arr[3], filt_arr[4], filt_arr[5]};
      ref_float_gx = filt_arr[0];

      // Full 3-axis gyro spectral monitoring on PS CPU when no PL accelerator exists
      for (std::size_t axis = 0; axis < 3; ++axis) {
        (void)cpu_goertzel[axis].PushSample(pkt.raw_imu.gyro_rad_s[axis]);
      }
      if (cpu_goertzel[0].WindowSeq() > 0U) {
        pkt.pl_status.window_ready = true;
        pkt.pl_status.window_seq = cpu_goertzel[0].WindowSeq();
        pkt.pl_status.peak_bin = cpu_goertzel[0].PeakBin();
        pkt.pl_status.peak_freq_hz = cpu_goertzel[0].PeakFreqHz();
        pkt.pl_status.peak_energy_q24_8 =
            static_cast<uint32_t>(std::min(4.0e9, cpu_goertzel[0].PeakEnergy() * 256.0));
      }
    }

    const auto pre_dec = fsm.Step(pkt, eskf.AttitudeStdDeg(), false, 20'000'000U);
    eskf.SetImuNoiseScale(pre_dec.imu_noise_scale);

    if (!pre_dec.skip_imu_predict && pkt.valid_frame) {
      eskf.Predict(pkt.filtered_imu, sil.Dt());
    } else {
      eskf.PropagateDropout(sil.Dt());
    }

    bool mag_rejected = false;
    if (pkt.aux_baro.type == AuxType::kBaro) {
      eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
    }
    if (pkt.aux_mag.type == AuxType::kMag) {
      const bool ok = eskf.UpdateMag(Eigen::Vector3d(
          pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
      mag_rejected = !ok;
      if (fault_sc == fault::FaultScenario::kF5BiasJumpAndMagFault && t >= 14.0 && t <= 18.0) {
        ++mag_injected;
        if (mag_rejected) ++mag_rejected_fault;
      }
    }
    if (pkt.aux_vo.type == AuxType::kVo) {
      const Eigen::Vector3d vo_p(pkt.aux_vo.vo_pos_m[0], pkt.aux_vo.vo_pos_m[1],
                                 pkt.aux_vo.vo_pos_m[2]);
      const Eigen::Vector3d vo_v(pkt.aux_vo.vo_vel_m_s[0], pkt.aux_vo.vo_vel_m_s[1],
                                 pkt.aux_vo.vo_vel_m_s[2]);
      const bool vo_ok = eskf.UpdateVo(vo_p, vo_v);
      if (!vo_ok) {
        ++vo_reject_streak;
        if (vo_reject_streak >= 2U) {
          // PX4-style innovation-lockup recovery (40 ms reaction to sudden gyro bias step)
          eskf.InflateBiasCovariance(/*bg=*/0.08, /*ba=*/0.03, /*att=*/0.02);
          (void)eskf.UpdateVo(vo_p, vo_v, nullptr, /*bypass_gate=*/true);
          vo_reject_streak = 0;
        }
      } else {
        vo_reject_streak = 0;
      }
    }

    auto dec = pre_dec;
    if (mag_rejected) {
      dec = fsm.Step(pkt, eskf.AttitudeStdDeg(), true, 20'000'000U);
      if (dec.request_bias_cov_inflate) {
        eskf.InflateBiasCovariance(0.06, 0.02, 0.01);
      }
    }

    dsp::NotchCoeffs ns1{};
    dsp::NotchCoeffs ns2{};
    bool need_pl_mmio_write = false;
    if (dec.request_notch_retune && mode != PipelineMode::kB0RawBypass) {
      const double f1 = std::clamp(dec.target_notch_f0_hz, 35.0, 420.0);
      const double f2 = 2.0 * f1;
      ns1 = dsp::DesignNotch(1000.0, f1, 7.0);
      ns2 = dsp::DesignNotch(1000.0, f2, 7.0);
      if (mode == PipelineMode::kB1PsOnlyFloat) {
        cpu_notch.SetStageCoeffs(0, ns1);
        cpu_notch.SetStageCoeffs(1, ns2);
      } else if (mode == PipelineMode::kB2PsPlVerilator) {
        need_pl_mmio_write = true;
      }
    }

    const uint64_t cpu_t1 = rt::NowMonotonicRawNs();
    ps_cpu_total_ns += (cpu_t1 - cpu_t0);

    if (need_pl_mmio_write) {
#ifdef AEROEDGE_HAS_VERILATOR
      pl->ConfigureNotchStages(ns1, ns2, /*commit_shadow=*/true);
      sqnr_ref_notch.SetStageCoeffs(0, ns1);
      sqnr_ref_notch.SetStageCoeffs(1, ns2);
#endif
    }

    // Track fault detection latency
    if (!fault_detected && fault_onset_s >= 0.0 && t >= fault_onset_s) {
      if (dec.state != SafetyState::kNominal || pkt.pl_status.vibration_fault_latched) {
        fault_detected = true;
        fault_detect_ms = (t - fault_onset_s) * 1000.0;
      }
    }

    // Accuracy metrics after 1 s warmup
    const auto est_euler = eskf.EulerDeg();
    const Eigen::Quaterniond q_true(pkt.truth.quat_wxyz[0], pkt.truth.quat_wxyz[1],
                                    pkt.truth.quat_wxyz[2], pkt.truth.quat_wxyz[3]);
    const double att_err_deg =
        q_true.angularDistance(eskf.Quaternion()) * (180.0 / std::numbers::pi);
    const Eigen::Vector3d p_true(pkt.truth.pos_m[0], pkt.truth.pos_m[1], pkt.truth.pos_m[2]);
    const double pos_err_m = (eskf.Position() - p_true).norm();

    if (k >= 1000U) {
      const double dr = est_euler[0] - pkt.truth.euler_deg[0];
      const double dp = est_euler[1] - pkt.truth.euler_deg[1];
      double dy = est_euler[2] - pkt.truth.euler_deg[2];
      while (dy > 180.0) dy -= 360.0;
      while (dy < -180.0) dy += 360.0;
      sum_roll2 += dr * dr;
      sum_pitch2 += dp * dp;
      sum_yaw2 += dy * dy;
      sum_att2 += att_err_deg * att_err_deg;
      sum_pos2 += pos_err_m * pos_err_m;
      ++eval_cnt;
    }

    if (csv.is_open()) {
      csv << std::fixed << std::setprecision(4) << t << ","
          << std::setprecision(7) << pkt.raw_imu.gyro_rad_s[0] << ","
          << pkt.filtered_imu.gyro_rad_s[0] << ","
          << std::setprecision(4) << pkt.truth.euler_deg[0] << ","
          << pkt.truth.euler_deg[1] << "," << pkt.truth.euler_deg[2] << "," << est_euler[0] << ","
          << est_euler[1] << "," << est_euler[2] << "," << att_err_deg << "," << pos_err_m << ","
          << pkt.truth.gyro_bias[0] << "," << eskf.GyroBias().x() << ","
          << pkt.truth.injected_vib_freq_hz << "," << pkt.pl_status.peak_freq_hz << ","
          << pkt.pl_status.peak_energy_q24_8 << ","
          << (pkt.pl_status.vibration_fault_latched ? 1 : 0) << ","
          << static_cast<int>(dec.state) << ","
          << std::setprecision(7) << ref_float_gx << "\n";
    }
  }

  ScenarioSummary sum{};
  sum.name = label;
  const double inv_n = 1.0 / static_cast<double>(std::max(1U, eval_cnt));
  sum.roll_rmse_deg = std::sqrt(sum_roll2 * inv_n);
  sum.pitch_rmse_deg = std::sqrt(sum_pitch2 * inv_n);
  sum.yaw_rmse_deg = std::sqrt(sum_yaw2 * inv_n);
  sum.att_rmse_deg = std::sqrt(sum_att2 * inv_n);
  sum.pos_rmse_m = std::sqrt(sum_pos2 * inv_n);
  sum.ps_cpu_us_per_frame =
      (static_cast<double>(ps_cpu_total_ns) / static_cast<double>(total_steps - 1U)) / 1000.0;
  if (sqnr_sig > 0.0 && sqnr_err > 0.0) {
    sum.pl_sqnr_db = 10.0 * std::log10(sqnr_sig / sqnr_err);
  }
  sum.pl_cycles_per_frame = pl_cycles_sample;
  sum.pl_hw_latency_ns = static_cast<double>(pl_cycles_sample) * 10.0;  // @ 100 MHz
  sum.mag_rejected = mag_rejected_fault;
  sum.mag_injected = mag_injected;
  sum.fault_detected = fault_detected;
  sum.fault_detect_ms = fault_detect_ms;
  return sum;
}

// Interleaved, core-pinned, cache-warm apple-to-apple PS CPU offload benchmark:
// Measures B1 (CPU 6-axis 2-stage dynamic notch + 3-axis 54-bin Goertzel + ESKF + FSM)
// vs. B2 (PL-offloaded DMA packet -> ESKF + FSM only) across 5 alternating passes.
void MeasureInterleavedPsOffload(double& b1_1khz_us,
                                 double& b2_1khz_us,
                                 double& b1_8khz_us) {
  rt::RtConfig cfg{};
  cfg.cpu_core = 1;
  cfg.rt_priority = 0;
  cfg.name = "ps_offload_bench";
  (void)rt::ConfigureCurrentThread(cfg);

  sim::SilConfig sil_cfg;
  sil_cfg.duration_s = 12.0;
  sim::UavDynamicsSil sil(sil_cfg);
  const auto p0 = sil.Step();
  const uint32_t N = sil.TotalSteps() - 1U;

  std::vector<ImuFramePacket> frames;
  frames.reserve(N);
  for (uint32_t k = 0; k < N; ++k) {
    frames.push_back(sil.Step());
  }

  const auto s1 = dsp::DesignNotch(1000.0, sil_cfg.base_vib_freq_hz, 8.0);
  const auto s2 = dsp::DesignNotch(1000.0, 2.0 * sil_cfg.base_vib_freq_hz, 8.0);

  auto run_pass = [&](int dsp_substeps_per_eskf) -> double {
    fusion::Eskf eskf;
    fault::SafetyFsm fsm;
    dsp::CascadedNotch6ChFloat notch;
    std::array<dsp::GoertzelMonitorCpu, 3> goertzel{};
    notch.SetStageCoeffs(0, s1);
    notch.SetStageCoeffs(1, s2);
    eskf.Reset(Eigen::Vector3d(p0.truth.pos_m[0], p0.truth.pos_m[1], p0.truth.pos_m[2]),
               Eigen::Vector3d(p0.truth.vel_m_s[0], p0.truth.vel_m_s[1], p0.truth.vel_m_s[2]),
               Eigen::Quaterniond(p0.truth.quat_wxyz[0], p0.truth.quat_wxyz[1],
                                  p0.truth.quat_wxyz[2], p0.truth.quat_wxyz[3]));

    volatile double sink = 0.0;
    const uint64_t t0 = rt::NowMonotonicRawNs();
    for (const auto& pkt : frames) {
      ImuSample imu = pkt.filtered_imu;
      if (dsp_substeps_per_eskf > 0) {
        std::array<double, 6> filt{};
        const std::array<double, 6> raw_arr{
            pkt.raw_imu.gyro_rad_s[0], pkt.raw_imu.gyro_rad_s[1], pkt.raw_imu.gyro_rad_s[2],
            pkt.raw_imu.accel_m_s2[0], pkt.raw_imu.accel_m_s2[1], pkt.raw_imu.accel_m_s2[2],
        };
        for (int sub = 0; sub < dsp_substeps_per_eskf; ++sub) {
          filt = notch.ProcessFrame(raw_arr);
          for (std::size_t ax = 0; ax < 3; ++ax) {
            (void)goertzel[ax].PushSample(pkt.raw_imu.gyro_rad_s[ax]);
          }
        }
        imu.gyro_rad_s = {filt[0], filt[1], filt[2]};
        imu.accel_m_s2 = {filt[3], filt[4], filt[5]};
      }
      eskf.Predict(imu, sil.Dt());
      if (pkt.aux_baro.type == AuxType::kBaro) eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
      if (pkt.aux_mag.type == AuxType::kMag) {
        (void)eskf.UpdateMag(Eigen::Vector3d(
            pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
      }
      if (pkt.aux_vo.type == AuxType::kVo) {
        (void)eskf.UpdateVo(
            Eigen::Vector3d(pkt.aux_vo.vo_pos_m[0], pkt.aux_vo.vo_pos_m[1], pkt.aux_vo.vo_pos_m[2]),
            Eigen::Vector3d(pkt.aux_vo.vo_vel_m_s[0], pkt.aux_vo.vo_vel_m_s[1],
                            pkt.aux_vo.vo_vel_m_s[2]));
      }
      (void)fsm.Step(pkt, eskf.AttitudeStdDeg(), false, 20'000'000U);
    }
    const uint64_t t1 = rt::NowMonotonicRawNs();
    sink = eskf.Position().x() + goertzel[0].PeakEnergy();
    (void)sink;
    return (static_cast<double>(t1 - t0) / static_cast<double>(N)) / 1000.0;
  };

  (void)run_pass(1);
  (void)run_pass(8);
  (void)run_pass(0);

  std::vector<double> r1, r8, r0;
  for (int r = 0; r < 5; ++r) {
    r1.push_back(run_pass(1));
    r8.push_back(run_pass(8));
    r0.push_back(run_pass(0));
  }
  std::sort(r1.begin(), r1.end());
  std::sort(r8.begin(), r8.end());
  std::sort(r0.begin(), r0.end());
  b1_1khz_us = r1[2];
  b1_8khz_us = r8[2];
  b2_1khz_us = r0[2];
}

// Generates a focused, compact (~1.8 MB) GTKWave FST waveform showcasing:
// (1) AXI-Stream randomized backpressure, (2) atomic shadow coeff swap on tlast,
// and (3) Goertzel 2-window blade-chip surge asserting vibration_fault_irq.
void CaptureFocusedPlWaveform(const std::filesystem::path& fst_path) {
#ifdef AEROEDGE_HAS_VERILATOR
  sim::VirtualAxiDma pl(fst_path.string());
  pl.ConfigureNotchStages(dsp::DesignNotch(1000.0, 148.4375, 8.0),
                          dsp::DesignNotch(1000.0, 296.875, 8.0), true);
  pl.ConfigureSpectralMonitor(/*energy_thresh_q24_8=*/20'000'000U, /*hyst_windows=*/2U, /*ch=*/0U);

  ImuSample raw{};
  ImuSample filt{};
  PlStatusSnapshot st{};
  for (uint32_t n = 0; n < 280U; ++n) {
    const double t = static_cast<double>(n) / 1000.0;
    const double freq = (n < 12U) ? 148.4375 : 164.0625;
    const double amp = (n < 12U) ? 6.5 : 16.25;  // Blade-chip surge triggers HW IRQ after 2 windows
    raw.seq = n;
    raw.timestamp_ns = static_cast<uint64_t>(n) * UINT64_C(1000000);
    raw.gyro_rad_s = {amp * std::sin(2.0 * std::numbers::pi * freq * t),
                      amp * 0.8 * std::cos(2.0 * std::numbers::pi * freq * t), 0.2};
    raw.accel_m_s2 = {0.1, -0.1, 9.81};

    if (n == 260U) {
      // Demonstrate atomic AXI-Lite shadow-register retune on next frame Beat 0
      pl.ConfigureNotchStages(dsp::DesignNotch(1000.0, 164.0625, 7.0),
                              dsp::DesignNotch(1000.0, 328.125, 7.0), true);
    }
    const double ready_p = (n >= 256U && n <= 272U) ? 0.55 : 1.0;
    (void)pl.TransferImuFrame(raw, filt, st, ready_p, 777U + n);
  }
#else
  (void)fst_path;
#endif
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path out_dir = (argc > 1) ? std::filesystem::path(argv[1]) : "results";
  std::filesystem::create_directories(out_dir);
  std::filesystem::create_directories(out_dir / "waveforms");

  std::cout << "=== AeroEdge-HetRT Heterogeneous Co-Simulation Benchmark Suite ===\n";

  // 1. Ablation A: RT Determinism
  std::cout << "[1/4] Running Ablation A (Baseline Mutex+Heap vs. AeroEdge-RT Lock-Free+Pinned)...\n";
  LatencyStats a0{}, a1{};
  RunAblationA(out_dir, a0, a1);
  std::cout << std::fixed << std::setprecision(2)
            << "  A0 (" << a0.rt_mode << "): P50=" << a0.p50_us << " us, P99=" << a0.p99_us
            << " us, P99.9=" << a0.p999_us << " us, Max=" << a0.max_us << " us\n"
            << "  A1 (" << a1.rt_mode << "): P50=" << a1.p50_us << " us, P99=" << a1.p99_us
            << " us, P99.9=" << a1.p999_us << " us, Max=" << a1.max_us << " us\n";

  // 2. Ablation B: Raw vs PS-Only Float vs PS+PL Co-Sim (20 s trajectory @ 1000 Hz)
  std::cout << "[2/4] Running Ablation B (B0 Raw / B1 PS-Float / B2 PS+PL Verilator Co-Sim)...\n";
  auto b0 = RunPipelineScenario("B0_Raw_IMU", PipelineMode::kB0RawBypass,
                                fault::FaultScenario::kNone, 20.0, out_dir / "ablation_b0_raw.csv");
  auto b1 = RunPipelineScenario("B1_PS_Float64", PipelineMode::kB1PsOnlyFloat,
                                fault::FaultScenario::kNone, 20.0, out_dir / "ablation_b1_ps_float.csv");
  auto b2 = RunPipelineScenario("B2_PS_PL_CoSim", PipelineMode::kB2PsPlVerilator,
                                fault::FaultScenario::kNone, 20.0, out_dir / "ablation_b2_ps_pl.csv");

  // Interleaved Core-1 cache-warm PS CPU offload measurement (1 kHz and 8 kHz IMU front-end)
  double b1_8khz_us = 0.0;
  MeasureInterleavedPsOffload(b1.ps_cpu_us_per_frame, b2.ps_cpu_us_per_frame, b1_8khz_us);
  std::cout << "  Interleaved Core-1 PS CPU Offload: "
            << "B1(1kHz)=" << b1.ps_cpu_us_per_frame << " us/ms, "
            << "B1(8kHz IMU)=" << b1_8khz_us << " us/ms -> "
            << "B2(PS+PL Offloaded)=" << b2.ps_cpu_us_per_frame << " us/ms\n";

  // 3. Five Extreme Fault-Injection Scenarios on Full PS+PL Co-Sim
  std::cout << "[3/4] Running Fault-Injection Scenarios F1..F5 on Full PS+PL Co-Sim...\n";
  const auto f1 = RunPipelineScenario(
      "F1_BladeChipSurge", PipelineMode::kB2PsPlVerilator,
      fault::FaultScenario::kF1BladeChipSurge, 18.0, out_dir / "fault_f1_blade_chip.csv");
  const auto f2 = RunPipelineScenario(
      "F2_DynamicRpmSweep", PipelineMode::kB2PsPlVerilator,
      fault::FaultScenario::kF2DynamicRpmSweep, 20.0, out_dir / "fault_f2_rpm_sweep.csv");
  const auto f3 = RunPipelineScenario(
      "F3_PacketDropBurst", PipelineMode::kB2PsPlVerilator,
      fault::FaultScenario::kF3PacketDropBurst, 20.0, out_dir / "fault_f3_packet_drop.csv");
  const auto f4 = RunPipelineScenario(
      "F4_SensorFreeze", PipelineMode::kB2PsPlVerilator,
      fault::FaultScenario::kF4SensorFreeze, 18.0, out_dir / "fault_f4_sensor_freeze.csv");
  const auto f5 = RunPipelineScenario(
      "F5_BiasJumpMagFault", PipelineMode::kB2PsPlVerilator,
      fault::FaultScenario::kF5BiasJumpAndMagFault, 20.0, out_dir / "fault_f5_bias_mag.csv");

  // 4. Compact focused FST waveform capture (backpressure + atomic shadow-swap + HW fault IRQ)
  std::cout << "[4/4] Capturing focused Verilator FST waveform (backpressure + swap + IRQ)...\n";
  CaptureFocusedPlWaveform(out_dir / "waveforms/pl_fault_backpressure.fst");

  const std::vector<ScenarioSummary> all_sc{b0, b1, b2, f1, f2, f3, f4, f5};
  for (const auto& s : all_sc) {
    std::cout << "  " << std::left << std::setw(22) << s.name << " | AttRMSE=" << std::setw(6)
              << s.att_rmse_deg << " deg | PosRMSE=" << std::setw(5) << s.pos_rmse_m
              << " m | PS_CPU=" << std::setw(5) << s.ps_cpu_us_per_frame << " us/f";
    if (s.pl_cycles_per_frame > 0) {
      std::cout << " | PL=" << s.pl_cycles_per_frame << " cyc (" << s.pl_hw_latency_ns << " ns)";
    }
    if (s.pl_sqnr_db > 0.0) {
      std::cout << " | SQNR=" << s.pl_sqnr_db << " dB";
    }
    if (s.fault_detected) {
      std::cout << " | Det=" << s.fault_detect_ms << " ms";
    }
    std::cout << "\n";
  }

  // Write structured JSON summary for plotting and automated KPI verification
  std::ofstream js(out_dir / "benchmark_summary.json");
  js << std::fixed << std::setprecision(4);
  js << "{\n";
  js << "  \"ablation_a\": {\n";
  js << "    \"a0_baseline\": {\"mode\": \"" << a0.rt_mode << "\", \"p50_us\": " << a0.p50_us
     << ", \"p95_us\": " << a0.p95_us << ", \"p99_us\": " << a0.p99_us
     << ", \"p999_us\": " << a0.p999_us << ", \"max_us\": " << a0.max_us
     << ", \"mean_us\": " << a0.mean_us << "},\n";
  js << "    \"a1_rt\": {\"mode\": \"" << a1.rt_mode << "\", \"p50_us\": " << a1.p50_us
     << ", \"p95_us\": " << a1.p95_us << ", \"p99_us\": " << a1.p99_us
     << ", \"p999_us\": " << a1.p999_us << ", \"max_us\": " << a1.max_us
     << ", \"mean_us\": " << a1.mean_us << "}\n";
  js << "  },\n";
  js << "  \"ps_offload\": {\n";
  js << "    \"b1_1khz_us_per_ms\": " << b1.ps_cpu_us_per_frame << ",\n";
  js << "    \"b1_8khz_us_per_ms\": " << b1_8khz_us << ",\n";
  js << "    \"b2_offloaded_us_per_ms\": " << b2.ps_cpu_us_per_frame << "\n";
  js << "  },\n";
  js << "  \"scenarios\": [\n";
  for (std::size_t i = 0; i < all_sc.size(); ++i) {
    const auto& s = all_sc[i];
    js << "    {\"name\": \"" << s.name << "\", \"roll_rmse_deg\": " << s.roll_rmse_deg
       << ", \"pitch_rmse_deg\": " << s.pitch_rmse_deg
       << ", \"yaw_rmse_deg\": " << s.yaw_rmse_deg
       << ", \"att_rmse_deg\": " << s.att_rmse_deg
       << ", \"pos_rmse_m\": " << s.pos_rmse_m
       << ", \"ps_cpu_us_per_frame\": " << s.ps_cpu_us_per_frame
       << ", \"pl_sqnr_db\": " << s.pl_sqnr_db
       << ", \"pl_cycles_per_frame\": " << s.pl_cycles_per_frame
       << ", \"pl_hw_latency_ns\": " << s.pl_hw_latency_ns
       << ", \"mag_rejected\": " << s.mag_rejected
       << ", \"mag_injected\": " << s.mag_injected
       << ", \"fault_detected\": " << (s.fault_detected ? "true" : "false")
       << ", \"fault_detect_ms\": " << s.fault_detect_ms << "}"
       << (i + 1 < all_sc.size() ? "," : "") << "\n";
  }
  js << "  ]\n}\n";

  std::cout << "Benchmark outputs written to " << out_dir << "/\n";
  return 0;
}
