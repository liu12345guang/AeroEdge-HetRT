# Milestone 1 Red-Team Review Prompt (Copy to External Gemini)

If you want external Gemini to perform an independent "DJI / Huawei HiSilicon Staff Engineer" red-team review of Milestone 1 before RTL & C++ implementation starts, attach or point Gemini to the 3 files synced in Google Drive `Fpga_prj/AeroEdge-HetRT/docs/`:
- `ARCHITECTURE.md`
- `MATH_SPEC.md`
- `BENCHMARK_PLAN.md`

And paste the prompt below:

---

> 请你扮演 **大疆飞控系统架构师 + 华为海思 FPGA/DSP 首席专家**，对我同步到 Google Drive `Fpga_prj/AeroEdge-HetRT/docs/` 里的三份设计文档（`ARCHITECTURE.md`、`MATH_SPEC.md`、`BENCHMARK_PLAN.md`）做一次最严苛的红队代码/架构前审稿（Red-Team Design Review）。
>
> 请重点挑刺以下 5 个维度，不要客气，只提具体可落地的漏洞、边界条件或面试可能被拷问穿帮的点：
> 1. **PL 定点与硬件微架构**：3-multiply TDF-II 陷波器（`Q8.15` 数据 / `Q2.22` 系数 / `Q12.27` 状态）是否存在潜在极限环、阶跃瞬态、通道复用状态切换或 AXI-Lite 双缓冲 `tlast` 原子切换的时序竞争？
> 2. **Goertzel 硬件监控**：54-bin $N=128$ Goertzel 在定点运算下的动态范围溢出风险（$s_1, s_2$ 峰值增长）如何定界？需要多少位宽才保证绝对不溢出？
> 3. **15 维 ESKF 数学细节**：离散 $\mathbf{F}_x$、噪声协方差 $\mathbf{Q}_i$、磁力计雅可比 $\mathbf{H}_{\text{mag}}$、Joseph 形式更新与复位雅可比 $\mathbf{G}$ 是否有符号或坐标系约定漏洞？
> 4. **嵌入式 Linux 实时性与无锁 SPSC**：内存序、伪共享、以及容器/云主机降级策略是否经得起大厂深挖？
> 5. **消融实验与 KPI**：有没有指标设置不合理、缺乏说服力或容易被质疑“造假”的地方？
>
> 请按 **P0（必须修）/ P1（强烈建议修）/ P2（锦上添花）** 列出问题清单，我会直接发回给 Antigravity 修订后再开写 RTL 和 C++ 代码。
