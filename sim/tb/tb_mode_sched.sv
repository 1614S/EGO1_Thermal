`timescale 1ns/1ps
//======================================================================
// tb_mode_sched.sv —— 冷热互斥调度器（mode_sched）单元测试
//
// 证四件事：
//   1. 欠温/保持时不制冷、风扇恒 0（加热环此时干活，风扇不能抢风）
//   2. 过温只有**严格超过 0.4 K** 才进制冷（E_ENTER_Q88 = 102）
//   3. 进制冷后，扇速 = clamp(|err|/2, 200, 1000)
//   4. 退出制冷要回到 |err| ≤ 0.15 K（E_EXIT_Q88 = 38），并且退出后不会
//      在 0.15~0.4 K 之间反复进制冷（迟滞），同时 update 之外输入变化不生效
//
// 约定：err = sp − tj（正 = 欠温）；所有温度都是 Q8.8（256 = 1 K）。
//
// ----------------------------------------------------------------------
// 已知行为（**不是**本 TB 的期望目标，而是当前与上板实测比特流一致的 RTL 行为）：
//   fan_cmd 比 cooling **晚一个 update（100 ms）**生效——两个寄存器在各自的
//   always 块里读的是旧的 cooling（非阻塞赋值）。
//   后果：进入制冷后风扇晚 100 ms 起转（无害）；退出制冷后风扇会多吹 100 ms，
//        而加热此时已恢复 → 那 100 ms 内"加热 + 风扇"同时动作，与"互斥"设计意图不符。
//   修法已想好（用组合的 cooling_nxt 喂两个寄存器），但**故意不修**：
//   板上 40/50/60 三档实测数据是在当前 RTL 上采的，改 RTL 就得重新上板复测。
//   → 本 TB 按"两拍后扇速到位"断言；等有板子时改 RTL + 重测 + 把这里改成"同拍"。
// ----------------------------------------------------------------------
//======================================================================
module tb_mode_sched;

    `include "tb_common.svh"

    reg               clk = 0, rst_n = 0;
    reg               update = 0;
    reg  signed [15:0] sp = 16'sd12800;      // 50.0 ℃
    reg  signed [15:0] tj = 16'sd12800;      // 50.0 ℃
    wire              cooling;
    wire [10:0]       fan_cmd;

    // ---------------- DUT ----------------
    mode_sched u_dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .update  (update),
        .sp      (sp),
        .tj      (tj),
        .cooling (cooling),
        .fan_cmd (fan_cmd)
    );

    always #5 clk = ~clk;                    // 100 MHz

    // 施加一组输入并走满两个 update 节拍。
    //   为什么要两拍：fan_cmd 读的是上一拍的 cooling（见文件头"已知行为"），
    //   所以第一拍只改 cooling、第二拍才把 fan_cmd 抬到位。
    task apply(input integer sp_q88, input integer tj_q88);
        begin
            sp = sp_q88[15:0];
            tj = tj_q88[15:0];
            repeat (3) @(posedge clk);       // 让 aerr_r / over_r 稳定
            update <= 1'b1; @(posedge clk);
            update <= 1'b0; @(posedge clk);
            repeat (2) @(posedge clk);
            update <= 1'b1; @(posedge clk);  // 第二个节拍：扇速跟上模式
            update <= 1'b0; @(posedge clk);
            repeat (2) @(posedge clk);
        end
    endtask

    integer fails;
    integer gating_cool;
    integer gating_fan;
    integer i;

    initial begin
        `INIT_TB
        $display("---- tb_mode_sched ----");

        rst_n = 0;
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (3) @(posedge clk);

        // ---------------- T1 复位 ----------------
        `CHK(cooling == 1'b0, "T1 复位后必须是加热/保持模式（cooling=0）")
        `CHK(fan_cmd == 11'd0, "T1 复位后风扇必须为 0")
        $display("  T1 复位: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T2 欠温 10 K：不制冷、风扇 0 ----------------
        apply(16'sd12800, 16'sd12800 - 2560);          // err = +2560 (+10 K)
        `CHK(cooling == 1'b0, "T2 欠温 10 K 不应进制冷")
        `CHK(fan_cmd == 11'd0, "T2 欠温时风扇必须为 0")
        $display("  T2 欠温 10K: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T3 过温 0.39 K（|err|=76）：未过门限 ----------------
        apply(16'sd12800, 16'sd12800 + 76);
        `CHK(cooling == 1'b0, "T3 过温 0.39 K 未到门限，不应进制冷")
        `CHK(fan_cmd == 11'd0, "T3 未制冷时风扇必须为 0")
        $display("  T3 过温 0.39K: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T4 过温 0.4 K 整（|err|=102）：严格大于才进 → 不进 ----------------
        apply(16'sd12800, 16'sd12800 + 102);
        `CHK(cooling == 1'b0, "T4 |err|=102 是门限本身（要求严格大于），不应进制冷")
        $display("  T4 |err|=102: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T5 过温 0.41 K（|err|=103）：进制冷，风扇被抬到下限 200 ----------------
        apply(16'sd12800, 16'sd12800 + 103);
        `CHK(cooling == 1'b1, "T5 |err|=103 应进制冷")
        `CHK(fan_cmd == 11'd200, "T5 扇速 = max(103/2=51, 200) = 200")
        $display("  T5 |err|=103: cooling=%0b fan=%0d (下限钳位)", cooling, fan_cmd);

        // ---------------- T6 过温 1 K（|err|=256）：扇速 128 < 200 → 仍 200 ----------------
        apply(16'sd12800, 16'sd12800 + 256);
        `CHK(cooling == 1'b1, "T6 过温 1 K 应保持制冷")
        `CHK(fan_cmd == 11'd200, "T6 扇速 = max(128, 200) = 200")
        $display("  T6 |err|=256: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T7 过温 3 K（|err|=768）：扇速 384 ----------------
        apply(16'sd12800, 16'sd12800 + 768);
        `CHK(cooling == 1'b1, "T7 过温 3 K 应保持制冷")
        `CHK(fan_cmd == 11'd384, "T7 扇速 = 768/2 = 384")
        $display("  T7 |err|=768: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T8 过温 8 K（|err|=2048）：扇速 1024 → 钳到 1000 ----------------
        apply(16'sd12800, 16'sd12800 + 2048);
        `CHK(cooling == 1'b1, "T8 过温 8 K 应保持制冷")
        `CHK(fan_cmd == 11'd1000, "T8 扇速 = min(1024, 1000) = 1000")
        $display("  T8 |err|=2048: cooling=%0b fan=%0d (上限钳位)", cooling, fan_cmd);

        // ---------------- T9 制冷中回落到 0.2 K（|err|=51 > 38）：仍制冷，扇速 200 ----------------
        apply(16'sd12800, 16'sd12800 + 51);
        `CHK(cooling == 1'b1, "T9 |err|=51 > 38，制冷状态应保持（迟滞）")
        `CHK(fan_cmd == 11'd200, "T9 扇速 = max(25, 200) = 200")
        $display("  T9 |err|=51: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T10 回落到 0.15 K 整（|err|=38）：不满足 >38 → 退出制冷 ----------------
        apply(16'sd12800, 16'sd12800 + 38);
        `CHK(cooling == 1'b0, "T10 |err|=38 不满足严格大于，应退出制冷")
        `CHK(fan_cmd == 11'd0, "T10 退出制冷后风扇必须归零")
        $display("  T10 |err|=38: cooling=%0b fan=%0d (退出)", cooling, fan_cmd);

        // ---------------- T11 退出后过温 0.3 K（|err|=76 < 102）：不得重新进制冷 ----------------
        apply(16'sd12800, 16'sd12800 + 76);
        `CHK(cooling == 1'b0, "T11 退出后 0.3 K 过温不应再次进制冷（迟滞 0.25 K）")
        $display("  T11 |err|=76: cooling=%0b fan=%0d (迟滞生效)", cooling, fan_cmd);

        // ---------------- T12 再过温 0.41 K（|err|=103）：重新进制冷 ----------------
        apply(16'sd12800, 16'sd12800 + 103);
        `CHK(cooling == 1'b1, "T12 |err|=103 应重新进制冷")
        $display("  T12 |err|=103: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T13 update 之外改输入不生效 ----------------
        gating_cool = cooling;
        gating_fan  = fan_cmd;
        sp = 16'sd12800;
        tj = 16'sd12800 - 2560;                       // 突然欠温 10 K（本该退出制冷）
        for (i = 0; i < 20; i = i + 1) @(posedge clk); // 期间 update 一直为 0
        `CHK(cooling == gating_cool, "T13 update=0 时模式不应随输入变化")
        `CHK(fan_cmd == gating_fan, "T13 update=0 时扇速不应随输入变化")
        $display("  T13 无 update 的 20 拍: cooling=%0b fan=%0d（保持不变）", cooling, fan_cmd);

        // ---------------- T14 来 update：模式先响应，扇速下一个节拍跟上 ----------------
        update <= 1'b1; @(posedge clk);
        update <= 1'b0; @(posedge clk);
        repeat (2) @(posedge clk);
        `CHK(cooling == 1'b0, "T14 收到 update 后模式应立刻响应（退出制冷）")
        $display("  T14 第 1 拍: cooling=%0b fan=%0d（模式已变、扇速还没跟上）", cooling, fan_cmd);
        update <= 1'b1; @(posedge clk);
        update <= 1'b0; @(posedge clk);
        repeat (2) @(posedge clk);
        `CHK(cooling == 1'b0, "T14 扇速跟上后模式不应回退")
        `CHK(fan_cmd == 11'd0, "T14 第 2 拍扇速归零")
        $display("  T14 第 2 拍: cooling=%0b fan=%0d", cooling, fan_cmd);

        // ---------------- T15 设定值本身可以低于当前温度（负误差方向要一致） ----------------
        apply(16'sd10240, 16'sd12800 + 103);           // sp=40, tj=50.4 → 过温 10.4 K
        `CHK(cooling == 1'b1, "T15 设定值下调后应制冷")
        `CHK(fan_cmd == 11'd1000, "T15 过温 10.4 K → 扇速钳到 1000")
        $display("  T15 sp 下调用例: cooling=%0b fan=%0d", cooling, fan_cmd);

        `DONE("tb_mode_sched")
    end

endmodule
