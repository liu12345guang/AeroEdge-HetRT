#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#ifdef AEROEDGE_HAS_VERILATOR
#include "aeroedge/sim/axis_smoke_harness.hpp"
#endif

TEST(EnvSmokeTest, EigenQuaternionNormalization) {
  Eigen::Quaterniond q(1.0, 0.1, -0.2, 0.3);
  q.normalize();
  EXPECT_NEAR(q.norm(), 1.0, 1e-12);
}

TEST(EnvSmokeTest, AtomicAcquireReleaseSanity) {
  std::atomic<uint64_t> counter{0};
  uint64_t payload = 0;

  std::thread producer([&]() {
    payload = 0xDEADBEEFULL;
    counter.store(1, std::memory_order_release);
  });

  std::thread consumer([&]() {
    while (counter.load(std::memory_order_acquire) == 0) {
      std::this_thread::yield();
    }
    EXPECT_EQ(payload, 0xDEADBEEFULL);
  });

  producer.join();
  consumer.join();
}

#ifdef AEROEDGE_HAS_VERILATOR
TEST(VerilatorSmokeTest, AxisRegSliceFullThroughputNoBackpressure) {
  std::vector<aeroedge::sim::AxisBeat> stimulus;
  stimulus.reserve(128);
  for (uint32_t i = 0; i < 128; ++i) {
    stimulus.push_back({i * 3U + 7U, (i % 16U) == 15U});
  }

  const auto result = aeroedge::sim::RunAxisRegSliceBackpressureTest(
      stimulus, /*seed=*/1U, /*valid_prob=*/1.0, /*ready_prob=*/1.0);

  ASSERT_FALSE(result.timed_out);
  ASSERT_EQ(result.received.size(), stimulus.size());
  // 1 cycle register latency + 128 beats = 129 cycles at 100% throughput.
  EXPECT_EQ(result.total_cycles, stimulus.size() + 1U);
  for (std::size_t i = 0; i < stimulus.size(); ++i) {
    EXPECT_EQ(result.received[i].data, stimulus[i].data) << "at beat " << i;
    EXPECT_EQ(result.received[i].last, stimulus[i].last) << "at beat " << i;
  }
}

TEST(VerilatorSmokeTest, AxisRegSliceRandomBackpressureNoDropNoDeadlock) {
  std::vector<aeroedge::sim::AxisBeat> stimulus;
  stimulus.reserve(512);
  for (uint32_t i = 0; i < 512; ++i) {
    stimulus.push_back({0x1000U + i, (i % 32U) == 31U});
  }

  for (uint32_t seed : {7U, 42U, 1337U}) {
    const auto result = aeroedge::sim::RunAxisRegSliceBackpressureTest(
        stimulus, seed, /*valid_prob=*/0.55, /*ready_prob=*/0.45);
    ASSERT_FALSE(result.timed_out) << "seed=" << seed;
    ASSERT_EQ(result.received.size(), stimulus.size()) << "seed=" << seed;
    for (std::size_t i = 0; i < stimulus.size(); ++i) {
      EXPECT_EQ(result.received[i].data, stimulus[i].data)
          << "seed=" << seed << " beat=" << i;
      EXPECT_EQ(result.received[i].last, stimulus[i].last)
          << "seed=" << seed << " beat=" << i;
    }
  }
}
#endif
