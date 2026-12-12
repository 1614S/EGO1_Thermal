# 综合 / 实现报告归档

本目录保存**可复现的**工程度量报告，作为赛题"时序与资源"指标（技术指标 7）的证据。

| 文件 | 内容 | 关键结论（2026-12-12） |
|---|---|---|
| `util.rpt` | 实现后资源占用（`report_utilization`） | **Slice LUT 4943 / 20800 = 23.76 %**；FF 3204；DSP 50/90；BRAM 0 |
| `timing.rpt` | 实现后时序（`report_timing_summary`） | **WNS +0.003 ns**，TNS 0.000，**0 / 9557 失败端点**；WHS +0.067 ns |
| `power.rpt` | 功耗估算（`report_power`） | 总 **0.268 W**（动态 0.206 + 静态 0.062） |
| `drc.rpt` | 布线后 DRC（`report_drc`） | 0 Error |

## 生成环境

| 项 | 值 |
|---|---|
| 器件 | `xc7a35ticsg324-1L` |
| 工具 | **Vivado 2025.2**（E:\tool\2025.2） |
| 工程脚本 | `.work/real_build.tcl`（**不是** 根目录的 `Thermal.xpr`，那个是 2026.1 建的，2025.2 只读） |
| 对应提交 | FIFO + `D` 命令 + 死锁修复（见 `docs/17` 步骤 1） |
| 生成时间 | 2026-12-12 14:45 |
| 比特流 | `.work/prj_35t/ego1_35t.runs/impl_1/ego1_thermal_top.bit` |
| 复现命令 | `vivado -mode batch -source .work/real_build.tcl`（本机约 2 分钟） |

## 阅读要点

1. **这是包含全部功能模块的完整构建**（`cmd_proc`、加热闭环、虚拟热台、采集 FIFO 全在），不是早期骨架。
   2026-11-15 那一版（LUT 5.35 %、WNS +0.340 ns）只是 v0.2 骨架，已不可引用。
2. **WNS 余量几乎为零（+0.003 ns）**。最差路径**不在**新加的 FIFO 上，而在
   `freq_monitor`（`u_fmon/gate_reg`，`clk_ref` 200 MHz / 5 ns 域）——同一份 RTL 连续两次
   构建分别得到 +0.085 和 +0.003 ns，是布局布线的抖动，不是逻辑变动。
   **指标只要求 WNS ≥ 0，现在刚好满足；但任何再改动都必须重跑本报告**，
   要留余量就应当给 `freq_monitor` 的频率闸门加一级流水（或放宽 `clk_ref` 约束）。
   `clk_core` 域按 150 MHz（6.667 ns）约束，余量约 5 ns。
3. 历史上出现过 **WNS −0.966 ns**：XADC `code×63/2 − 69926` 单周期组合链超时，
   已拆两级流水修复；另一次 −0.020 通过给 `ext_loop` 的 target 加一级流水修复。
4. 功耗 0.268 W **仍是估算值**（无向量翻转，`report_power` 按默认翻转率算），
   不能当作实测功耗写进报告；芯片 θ 的不确定度（25 %）主导项就是它没实测。
5. `timing.xdc` 里对 `fan_tach` 的 `set_false_path` 会报 CRITICAL WARNING（该端口已随 TACH
   删除）。**不影响时序结果**，但属于该清的残留约束。

## 更新方式

```bat
vivado -mode batch -source .work\real_build.tcl
copy .work\r_timing.rpt docs\reports\timing.rpt
copy .work\r_util.rpt   docs\reports\util.rpt
copy .work\r_power.rpt  docs\reports\power.rpt
copy .work\r_drc.rpt    docs\reports\drc.rpt
```

改动较大时在提交说明里注明报告对应的 commit，便于追溯。
