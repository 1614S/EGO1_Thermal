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

    // 2026-12-15：近自然温度区（设定值 ≤ 42 ℃）——芯片空转平衡约 40 ℃，
    //   这一带散热余量最小，还按 128 duty/K 把风扇衰减到 200、并在 0.15 K
    //   就退出制冷，50→40 的后段会明显拖慢。这里放宽：
    //     扇速增益 128 → 256 duty/K（fan_prop17 直接取 aerr_r）
    //     扇速下限 200 → 400
    //     退出制冷门限 0.15 K → 0.05 K
    //   顶部同时取消该区"制冷时加热强制 0"的硬门控（改由 pi_adj 软回退），
    //   也就是冷热互斥只在自然温度附近放宽，50/60 ℃ 区间仍保持原样。
    localparam [15:0] LOW_ZONE_SP = 16'd10752;   // 42.0 ℃（Q8.8）
    localparam [10:0] FAN_MIN_LOW = 11'd400;
    localparam [16:0] E_EXIT_LOW  = 17'd13;      // 0.05 K
    wire low_zone = ($signed(sp) <= $signed(LOW_ZONE_SP));
    wire [16:0] e_exit_v = low_zone ? E_EXIT_LOW : E_EXIT_Q88;


    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cooling <= 1'b0;
        end else if (update) begin
            // 2026-12-13：门限比较用"整数常数的 Q8.8"，两边都按有符号比
            if (cooling)
                cooling <= over_r && (aerr_r > e_exit_v);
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
    // 低区（≤42 ℃）用 256 duty/K，其他区域保持 128 duty/K
    wire        [16:0] fan_prop17 = low_zone ? aerr_r : aerr_r[16:1];  // 256 vs 128 duty/K
    wire        [10:0] fan_prop   = (fan_prop17 > 17'd1000) ? 11'd1000 : fan_prop17[10:0];
    wire        [10:0] fan_min_v  = low_zone ? FAN_MIN_LOW : FAN_MIN_W;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fan_cmd <= 11'd0;
        end else if (update) begin
            if (!cooling)
                fan_cmd <= 11'd0;
            else if (fan_prop < fan_min_v)
                fan_cmd <= fan_min_v;
            else
                fan_cmd <= fan_prop;
        end
    end

endmodule
