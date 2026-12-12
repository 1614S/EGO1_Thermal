`timescale 1ns/1ps
//======================================================================
// heat_load_gen.v —— 可调自热负载（2026-12-12 重写）
//
// 历史坑：
//   1. 老版本输出 act 在顶层没有消费者 → 综合时整块 LFSR 被删
//      （Vivado: "Unused sequential element l_reg[4] was removed"），
//      板上 u_load 只剩 50 个 FF（应为 512），自热完全不发力。
//   2. 中间版本用 always @(*) 组合块算奇偶 → iverilog/Vivado 对"内存数组
//      驱动组合块"的处理不一致，仿真里 act 根本不翻转。
//
// 现在全部改成**寄存器流水**，不依赖任何组合块读内存：
//   l[0..63] (2048 FF) --奇偶--> par_r[63:0] (64 FF) --折叠--> acc[15:0]
//   --翻转检测--> act[15:0]
// act 在顶层接遥测 flags 的 bit7 和 led[15]，有真实消费者。
//
// level：0 = 关；非 0 = 64 条链全开（本负载只当"恒定热源"用，不做连续调级）。
//======================================================================
`include "ego1_thermal_pkg.vh"

(* dont_touch = "yes" *)
module heat_load_gen (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,
    input  wire [3:0]  level,
    output reg  [15:0] act
);

    localparam integer NCHAIN = 64;   // 临时：f–T 测量需要更大信号，测完改回 16      // 64 条会把 WNS 压到 -0.019 ns，16 条足够且余量健康
    reg [31:0] l [0:NCHAIN-1];
    reg [NCHAIN-1:0] par_r;
    reg [NCHAIN-1:0] par_d;

    integer i;

    wire all_on = (level != 4'd0);
    wire run    = enable & all_on;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NCHAIN; i = i + 1)
                l[i] <= 32'h1234_5678 ^ (i * 32'h0101_0101);
            par_r <= {NCHAIN{1'b0}};
            par_d <= {NCHAIN{1'b0}};
            act   <= 16'd0;
        end else begin
            // 64 条 32 bit LFSR（taps 31/21/1/0）
            for (i = 0; i < NCHAIN; i = i + 1) begin
                if (run)
                    l[i] <= {l[i][30:0], l[i][31] ^ l[i][21] ^ l[i][1] ^ l[i][0]};
            end

            // 每条链的 32 bit 奇偶，打一拍（组合 XOR + 寄存器，无组合环）
            for (i = 0; i < NCHAIN; i = i + 1)
                par_r[i] <= ^l[i];

            // 用"奇偶向量变了没有"来计数。
            // 注意：早先版本把这 64 bit 按 16 折成 XOR 再做翻转检测，
            // 由于各链初值相关，折出来的 acc 恒为 0 → act 永不增长（仿真已复现）。
            // 直接比较整条 64 bit 奇偶向量，才保证每条链都真正参与。
            par_d <= par_r;
            if (par_r != par_d) act <= act + 16'd1;
        end
    end

endmodule
