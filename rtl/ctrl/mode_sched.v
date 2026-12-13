`timescale 1ns/1ps
//======================================================================
// mode_sched.v —— 单目标输入的冷热调度器（2026-12-13）
//
// 目的：对使用者只暴露**一个**目标温度（S=），加热与风扇都由板子自己决定，
//       并且**加热与吹风互斥**——不会出现"电阻通着大功率、风扇同时全速吹"。
//
// 规则（带迟滞，避免在设定点附近反复切换）：
//   err = sp − Tj（Q8.8，正 = 欠温）
//   HOLD  ─(|err| ≤ 0.4 K)→  加热环照常 PI，风扇 0
//   COOL  ─(err < −0.4 K)→  加热强制 0，风扇按过温量成比例出力
//   退出 COOL 需要 err > −0.15 K（回到 HOLD 后才允许加热）
//
// 扇速 = clamp(120 duty/K × 过温量, 200, 1000)；制冷模式下风扇给下限 200 保证起转。
//======================================================================
`include "ego1_thermal_pkg.vh"

module mode_sched #(
    // 单位都是 Q8.8（256 = 1 K）
    parameter integer E_ENTER_Q88 = 102,   // 0.4 K：进入制冷的门限
    parameter integer E_EXIT_Q88  = 38,    // 0.15 K：退出制冷的门限
    parameter integer FAN_K       = 128,   // duty / K（取 128 = 2^7，乘法退化成移位）
    parameter integer FAN_MIN     = 200    // 制冷时的最低占空比（保证风扇起转）
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               update,      // 10 Hz 采样节拍
    input  wire signed [15:0] sp,          // 目标温度 Q8.8
    input  wire signed [15:0] tj,          // 结温 Q8.8
    output reg                cooling,     // 1 = 制冷模式（此时加热必须为 0）
    output reg  [10:0]        fan_cmd      // 0…1000
);

    wire signed [16:0] err  = $signed(sp) - $signed(tj);      // 正 = 欠温
    wire signed [16:0] aerr = err[16] ? (17'sd0 - err) : err; // |err|
    wire               over = err[16];                        // 1 = 过温

    // 打一拍再比较：减法 + 取绝对值 + 比较 + 选择挤在一拍里只剩 0.020 ns 余量，
    // 10 Hz 的控制节拍多一拍（10 ns）毫无影响，但时序余量能拉开。
    reg signed [16:0] aerr_r;
    reg               over_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aerr_r <= 17'sd0;
            over_r <= 1'b0;
        end else begin
            aerr_r <= aerr;
            over_r <= over;
        end
    end

    //------------------------------------------------------------------
    // 模式判决（迟滞）
    //------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cooling <= 1'b0;
        end else if (update) begin
            // 2026-12-13：门限比较用"整数常数的 Q8.8"，两边都按有符号比
            if (cooling)
                cooling <= over_r && (aerr_r > E_EXIT_Q88);
            else
                cooling <= over_r && (aerr_r > E_ENTER_Q88);
        end
    end

    //------------------------------------------------------------------
    // 扇速：只在制冷模式出力，按过温量成比例
    //   乘法放 32 bit 上下文，避免 17×7 位被截断
    //------------------------------------------------------------------
    // 2026-12-13：原来是 aerr(17 bit)×120 的乘法 + 取绝对值 + 比较，一条链太长，
    //   实测 WNS 掉到 −3.818 ns（109 个端点失败）。FAN_K 取 128 后乘法变成
    //   "右移 1 位"（aerr 是 Q8.8：128 duty/K = aerr/2），组合链只剩一个移位和一个比较。
    localparam [10:0] FAN_MIN_W = FAN_MIN;
    wire        [16:0] fan_prop17 = aerr_r[16:1];                      // = aerr × 128 / 256
    wire        [10:0] fan_prop   = (fan_prop17 > 17'd1000) ? 11'd1000 : fan_prop17[10:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fan_cmd <= 11'd0;
        end else if (update) begin
            if (!cooling)
                fan_cmd <= 11'd0;
            else if (fan_prop < FAN_MIN_W)
                fan_cmd <= FAN_MIN_W;
            else
                fan_cmd <= fan_prop;
        end
    end

endmodule
