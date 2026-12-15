`timescale 1ns/1ps
//======================================================================
// pi_ctrl.v —— 位置式 PI + 设定值斜坡 + 前馈 + 抗饱和 + 死区
//
//   e      = Tj_filt - sp_eff（偏热为正 → 加大风扇）
//   sp_eff : 以 0.25 ℃/样本 逼近 setpoint（上电从当前温度起步，避免大误差）
//   p      = (e × Kp) >>> 16                  Kp: Q8.8, duty/℃
//   i_acc  : Q16.16 积分器，i += e×Ki          Ki: Q8.8, duty/(℃·样本)
//   duty   = ff_duty + p + (i_acc >>> 16)，限幅 0…1000
//
// 为什么是四级流水：
//   不分流水时"误差 → 两个乘法 → 两次限幅比较"是一条 23 级逻辑的链
//   （实测 WNS −6.6 ns）。PI 每 100 ms 才更新一次，4 个时钟的延迟
//   （40 ns）对控制环完全没有影响。
//     级1 误差 + 设定值斜坡   级2 两个乘法
//     级3 积分累加 + 抗饱和 + 输出限幅   级4 死区
//
// 积分允许取负：有前馈时，前馈的偏置误差只能靠负积分修掉。
//======================================================================
module pi_ctrl #(
    parameter integer INVERT_ERROR = 0,     // 0 = 制冷（风扇：T>sp 加 duty）；1 = 加热（T<sp 加 duty）
    parameter integer SP_RAMP = 64,         // 设定值斜坡，Q8.8 K/样本；64 = 0.25 K
    parameter integer E_ILIM   = 32767      // 积分分离阈值（Q8.8）；32767 等于不分离
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               update,
    input  wire               enable,
    input  wire signed [15:0] tj_filt,
    input  wire        [15:0] setpoint,
    input  wire        [15:0] kp_q8_8,
    input  wire        [15:0] ki_q8_8,
    input  wire        [10:0] ff_duty,      // 前馈占空比（0…1000），PI 只修残差
    output wire        [10:0] duty,
    output wire               saturated,
    // 2026-12-15：前馈自整定 -- 允许外部在下次更新时把积分的一部分搬走
    input  wire               i_sub_en,     // 脉冲：锁存 i_sub（用过即清）
    input  wire signed [20:0] i_sub,        // 要减掉的积分（Q8.8 duty）
    output wire signed [20:0] i_out         // 当前积分（Q8.8 duty），给自整定用
);

    // 积分用 Q8.8（1 LSB = 1/256 占空比，远细于 0.1% 的显示精度），
    // 这样"加法 + 限幅比较"只有 20 位宽，不再是 40 位长的进位链
    localparam signed [20:0] I8_MAX =  21'sd256000;   // 1000 × 256
    localparam signed [20:0] I8_MIN = -21'sd256000;
    // 2026-12-15：设定值变化时不再清零（清零后积分要几十秒才攒回来，温度掉下去
    //   后半天拉不起来），改成"限幅"到 ±500 duty —— 防极端饱和，又不丢已有积分。
    localparam signed [20:0] I_SET_CLAMP = 21'sd128000;   // 500 × 256

    reg signed [15:0] sp_eff;
    reg signed [20:0] i_acc;        // Q8.8 占空比
    reg               first;

    reg signed [16:0] e_c;          // 级1 输出
    reg signed [31:0] p_r;          // 级2：比例项（duty）
    reg signed [20:0] i_r;          // 级2：积分增量（Q8.8 duty，已饱和）
    reg        [10:0] duty_r;
    reg               sat_r;
    reg        [4:0]  upd_d;        // update 的流水标记（5 级）

    assign duty = duty_r;
    // 2026-12-15：修未驱动 —— 原来声明成 output reg 但从未给 saturated 赋值
    //   （Vivado 报 Synth 8-3848 "Net saturated does not have driver"），
    //   仿真里恒为 X、板上 LED7 也永远不亮；前馈自整定的稳态判据要用它。
    assign saturated = sat_r;

    //------------------------------------------------------------------
    // 级1：设定值斜坡 + 误差
    //------------------------------------------------------------------
    reg signed [15:0] sp_c;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sp_eff <= 16'sd0;
            first  <= 1'b1;
            e_c    <= 17'sd0;
            sp_c   <= 16'sd0;
            upd_d  <= 5'd0;
        end else begin
            upd_d <= {upd_d[3:0], (update && enable)};

            if (update && enable) begin
                if (first) begin
                    sp_eff <= tj_filt;
                    first  <= 1'b0;
                    sp_c   <= tj_filt;
                end else if (sp_eff + SP_RAMP < setpoint) begin
                    sp_eff <= sp_eff + SP_RAMP;
                    sp_c   <= sp_eff;
                end else if (sp_eff - SP_RAMP > setpoint) begin
                    sp_eff <= sp_eff - SP_RAMP;
                    sp_c   <= sp_eff;
                end else begin
                    sp_eff <= setpoint;
                    sp_c   <= setpoint;
                end
                e_c <= INVERT_ERROR ? ($signed(sp_c) - $signed(tj_filt))
                                     : ($signed(tj_filt) - $signed(sp_c));
            end
        end
    end

    //------------------------------------------------------------------
    // 2026-12-15：设定值变化 → 清积分（清积分/限幅）
    //   问题：在非稳态时改设定值（烧录后 T=40.8 ℃、S 刚从 50 改 40），
    //   积分会朝一个方向积到饱和，u_c 被钳在 0/1000；抗饱和又把积分冻住，
    //   加热输出长时间为 0，温度一直掉到 37 ℃ 才恢复。
    //   做法：检测到 setpoint 变化的那一拍就清积分；前馈偏置（ff_bias）
    //   不受影响。清完之后从 0 重新积分，避免旧工况的积分残留。
    //------------------------------------------------------------------
    reg [15:0] sp_prev;
    reg        sp_chg_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sp_prev  <= 16'd0;
            sp_chg_q <= 1'b0;
        end else if (update && enable) begin
            sp_chg_q <= (setpoint != sp_prev);
            sp_prev  <= setpoint;
        end
    end

    //------------------------------------------------------------------
    // 级2：乘法（两个 DSP）
    //------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p_r <= 40'sd0;
            i_r <= 40'sd0;
        end else if (upd_d[0]) begin
            p_r <= ($signed(e_c) * $signed({1'b0, kp_q8_8})) >>> 16;
            // 积分分离：|e| > E_ILIM 时冻结积分（过渡过程只靠 P + 前馈），
            // 避免慢对象（加热器 τ 几十秒）把积分积到饱和造成大超调
            if ((e_c > E_ILIM) || (e_c < -E_ILIM)) begin
                i_r <= 40'sd0;
            end else begin
                // e[Q8.8] × Ki[Q8.8] = Q16.16 duty → 右移 8 位得 Q8.8，并按积分范围饱和
                i_r <= (($signed(e_c) * $signed({4'd0, ki_q8_8[11:0]})) >>> 8) > I8_MAX ? I8_MAX :
                   (($signed(e_c) * $signed({4'd0, ki_q8_8[11:0]})) >>> 8) < I8_MIN ? I8_MIN :
                    (($signed(e_c) * $signed({4'd0, ki_q8_8[11:0]})) >>> 8);
            end
        end
    end

    //------------------------------------------------------------------
    // 级3：积分累加 + 抗饱和 + 输出限幅
    //------------------------------------------------------------------
    reg signed [21:0] i_sum;        // 级3：积分累加（只做加法）
    reg signed [20:0] i_c;          // 级4：限幅后的积分值

    // 2026-12-15：前馈自整定用。i_sub_en 来一个脉冲就锁存 i_sub，
    //   在紧接着的那次更新里从积分中减掉（i_sum 那一级），随后清 0。
    //   i_out 把当前积分暴露给 ext_loop，用来算"搬多少"。
    reg  signed [20:0] i_sub_q;
    assign i_out = i_acc;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          i_sub_q <= 21'sd0;
        else if (i_sub_en)   i_sub_q <= i_sub;
        else if (upd_d[3])   i_sub_q <= 21'sd0;      // 用过即清
    end

    // 2026-12-13：u_c 原来是"在时序块里用阻塞赋值写的 reg"，综合会把它推断成
    //   一个没有复位的寄存器，比较用的是上一拍的值 —— 行为与仿真不一致。
    //   板上实测：开环 H= 正常、bang 区(1000)正常，但 PI 区输出恒为 0，
    //   单模块仿真却完全正常。改成纯组合 wire，消除这个推断歧义。
    wire signed [31:0] u_c;
    assign u_c = p_r + {{19{i_c[20]}}, i_c[20:8]} + $signed({21'd0, ff_duty});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            i_sum <= 22'sd0;
        end else if (upd_d[1]) begin
            // 自整定：这一次更新就把要搬走的积分扣掉（和 ff_bias 的增量同一次生效）
            i_sum <= i_acc + i_r - i_sub_q;       // 22 bit 加法，独立一级
        end else if (upd_d[2]) begin
            if (i_sum > I8_MAX)      i_c <= I8_MAX;
            else if (i_sum < I8_MIN) i_c <= I8_MIN;
            else                     i_c <= i_sum[20:0];
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            duty_r  <= 11'd0;
            sat_r   <= 1'b0;
            i_acc   <= 21'sd0;      // i_acc 的唯一驱动源：复位与积分写入都在这里
        end else if (upd_d[3]) begin
            if (u_c > 32'sd1000) begin
                duty_r <= 11'd1000;
                sat_r  <= 1'b1;
            end else if (u_c < 32'sd0) begin
                duty_r <= 11'd0;
                sat_r  <= 1'b1;
            end else begin
                duty_r <= u_c[10:0];
                sat_r  <= 1'b0;
            end

            // 未饱和、且不在 ±0.2 ℃ 死区内，才允许积分（抗饱和 + 死区保持）
            // 2026-12-12 修：原来死区是在级4 另起一个 always 块写 `i_acc <= i_acc;`
            //   来"保持"，导致 i_acc 有三个驱动源，综合后积分写入被自赋值盖掉，
            //   积分器实际不工作（实测：Ki 从 0.25 调到 10，占空比纹丝不动，
            //   50 ℃ 档稳态误差一直卡在 −2.5 K）。现在把死区并入这一个条件。
            // 未饱和、且不在 ±0.2 ℃ 死区内，才允许积分（抗饱和 + 死区保持）
            // 2026-12-15：自整定搬移时，即使误差在死区内也要把 i_c 写回
            //   （否则稳态时死区把 i_acc 冻住，搬走的积分会被丢掉）
            // 2026-12-15：设定值变化只做**限幅**（±500 duty），不再清零 ——
            //   清零后积分要几十秒才攒回来，温度掉下去后半天拉不起来。
            // 2026-12-15：条件积分（抗饱和可恢复）：饱和时只冻结"继续加深饱和"
            //   的方向，反方向允许积分回来。原来只要 u_c 出界就整个冻结，
            //   积分卡在饱和值、输出长时间为 0，要等误差很大才恢复。
            if (sp_chg_q && (i_acc > I_SET_CLAMP))
                i_acc <= I_SET_CLAMP;
            else if (sp_chg_q && (i_acc < -I_SET_CLAMP))
                i_acc <= -I_SET_CLAMP;
            else if (((u_c <= 32'sd1000) || (e_c < 17'sd0)) &&
                     ((u_c >= 32'sd0) || (e_c > 17'sd0)) &&
                     (((e_c >= 17'sd51) || (e_c <= -17'sd51)) || (i_sub_q != 21'sd0)))
                i_acc <= i_c;
        end
    end

    //------------------------------------------------------------------
    // 级4：死区 ±0.2 ℃ 的"冻结"已并入级3 的积分条件（见上）。
    //   这里不再对任何寄存器做自赋值——多驱动源会让综合结果不可预期。
    //------------------------------------------------------------------

endmodule
