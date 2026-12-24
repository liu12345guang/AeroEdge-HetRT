# AeroEdge-HetRT — Project Handoff & GitHub Publishing Guide

## 1. Current Delivery Status (100% Complete — RTL v3 + HAL + CI)

- **Target GitHub Repository**: https://github.com/liu12345guang/AeroEdge-HetRT
- **Local VM Repository**: `/home/antigravity/AeroEdge-HetRT` (clean `main` git branch)
- **Google Drive Mirror**: `Fpga_prj/AeroEdge-HetRT/` (`folder_id: 1H7J7eGk3Ze0bqyBMjEe2Ca3fJhrCL-qU`)
  - URL: https://drive.google.com/drive/folders/1H7J7eGk3Ze0bqyBMjEe2Ca3fJhrCL-qU
  - Includes all source code, RTL v3, Vivado Zynq-7010 `.xdc`/`.tcl`, Linux UIO HAL, GitHub Actions CI, specs, self-review log, interview guide, resume bullets, 5 high-DPI PNG figures, Yosys synthesis summaries (`v1`, `v2`, `v3`), `benchmark_summary.json`, and the 1.8 MB GTKWave waveform (`results/waveforms/pl_fault_backpressure.fst`).

## 2. GitHub Publishing Commands

```bash
git remote add origin https://github.com/liu12345guang/AeroEdge-HetRT.git
# If the remote repo was initialized with an empty README commit, rebase or force-with-lease cleanly:
git push -u origin main --force-with-lease
```

Recommended GitHub repository topics:
`fpga` `systemverilog` `verilator` `yosys` `zynq` `embedded-linux` `cpp20` `real-time` `lock-free` `eskf` `uav` `flight-controller` `dsp`

## 3. Verification & Benchmark Commands

```bash
# Native one-command full pipeline (math -> RTL lint/scc/Yosys -> C++20 release tests -> benchmarks -> 5 PNG plots)
./run_cosim_benchmark.sh

# Full 42/42 multi-sanitizer verification (Release + ASan+UBSan + TSan)
cmake --preset release && cmake --build --preset release && ctest --preset release --output-on-failure
cmake --preset asan    && cmake --build --preset asan    && ctest --preset asan    --output-on-failure
cmake --preset tsan    && cmake --build --preset tsan    && ctest --preset tsan    --output-on-failure

# Clean-room Docker verification
docker build -f docker/Dockerfile -t aeroedge-hetrt .
docker run --rm aeroedge-hetrt

# Vivado Zynq-7010 out-of-context synthesis (if Vivado is installed)
vivado -mode batch -source fpga/zynq7010/build_vivado_ip.tcl

# Incremental idempotent sync to Google Drive Fpga_prj/AeroEdge-HetRT/
python3 scripts/sync_to_gdrive.py
```
