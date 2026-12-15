# 综合 / 实现报告归档

本目录保存**可复现的**工程度量报告，作为赛题"时序与资源"指标（技术指标 7）的证据。

| 文件 | 内容 | 关键结论（2026-12-15 构建） |
|---|---|---|
| `util.rpt` | 实现后资源占用（`report_utilization`） | **Slice LUT 5747 / 20800 = 27.63 %**；FF 4173（10.03 %）；DSP 50/90；BRAM 0 |
| `timing.rpt` | 实现后时序（`report_timing_summary`） | **WNS +0.088 ns**，TNS 0.000，**0 / 11356 失败端点**；WHS +0.051 ns |
| `power.rpt` | 功耗估算（`report_power`） | 总 **0.280 W**（动态 0.218 + 静态 0.062） |
| `drc.rpt` | 布线后 DRC（`report_drc`，2026-12-15 重新生成） | 0 Error（141 Warning，均为 IP 流水线/配置电压提示） |

## 生成环境

| 项 | 值 |
|---|---|
| 器件 | `xc7a35ticsg324-1L` |
| 工具 | **Vivado 2026.1**（D:\2026-1\FPGA\2026.1） |
| 工程脚本 | `scripts/build.tcl`（根目录 `Thermal.xpr`） |
| 对应提交 | `43b5f78`（12-15：8 V 前馈自整定 + 低区放宽互斥 + 条件积分 + `saturated` 修复） |
| 生成时间 | 2026-12-15 17:50 |
| 比特流 | `Thermal.runs/impl_1/ego1_thermal_top.bit` |
| 复现命令 | `vivado -mode batch -source scripts\build.tcl`（本机约 6 分钟） |

## 阅读要点

1. **这是包含全部功能模块的完整构建**（`cmd_proc`、加热闭环、虚拟热台、采集 FIFO 全在），不是早期骨架。
   2026-11-15 那一版（LUT 5.35 %、WNS +0.340 ns）只是 v0.2 骨架，已不可引用。
2. **WNS = +0.088 ns（0 失败端点，2026-12-15 构建）**；12-12 那版曾是 +0.238 ns。WNS 是"真余量"，但会随 RTL/布线变化。
   12-12 当天曾多次出现 +0.003 / −0.019 / −0.155 ns —— 那些都是**临界路径随布线漂移**：
   同一份 RTL 换个实现就换一条最差路径。最后靠**三处流水化**才稳定下来：
   - 前馈 `ff_base_c → 乘法 → 限幅` 之间加一级寄存器（`ff_base_r`）
   - 虚拟传感器 `am2301_vplant` 的 `ta_err → ×42950` 之间加一级（`ta_err_r`）
   - 命令通道 Q8.8 换算拆两级（`S_Q1` / `S_Q2` + `q88_r`）
   三者都是慢路径（前馈 100 ms 才更新、虚拟传感器是演示用、命令是人手敲的），
   各多一两拍完全没有副作用。**再改动仍要重跑本报告。**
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
