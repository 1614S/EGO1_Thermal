`timescale 1ns/1ps
//======================================================================
// ext_loop.v —— 环境温度（AM2302）闭环：**饱和逼近 + PI 精细调控**
//
// 结构（2026-11-22 改进：大误差直接 0/100 %，接近设定值再交给 PI）：
//
//   |e| > HYST(4.0 K)  ┌─ 饱和区：e>0 → 100 %；e<0 → 0 %
//   |e| ≤ BAND(3.0 K)  └─ PI 区 ：前馈(KFF×ΔT) + PI(Kp,Ki) 精细调节
//   两者之间 → 保持原模式（迟滞，避免在边界反复切换）
//
// 无扰切换：输出经过斜率限制（SLEW duty/100 ms），从 1000 降到 PI 目标
//   约 2 s，不会出现"瞬间断电"造成的温度跌落。
//
// 前馈标定（2026-11-22 实测 results/heat_no_mos.csv，5 V/10 Ω 常通 = 2.5 W）：
//   AM2302 从 23.0 ℃ 升到 48.2 ℃（+25.2 K/10 min），指数拟合稳态外推 89.9 ℃
//   → θ_eff = (89.9−23.0)/2.5 W = 26.7 K/W
//   → k_ff = 1000/(θ_eff × Pmax) = 1000/(26.7×2.5) = 15 duty/K
//
// 安全：heater_en=0 时输出**立即**清零（不走斜率限制）。
//======================================================================
module ext_loop #(
    // 前馈增益改成端口 kff_sel（2026-12-13）：
    //   环境环用 22 duty/K（按"电阻+传感器"标定，见下）；
    //   芯片环原来把前馈置 0（t_room 接成 setpoint），稳态占空比全靠积分攒，
    //   实测 50/60 ℃ 阶跃超调 +10.8 %/+12.6 %、调节 75/107 s —— 全卡在积分上。
    //   给芯片环单独一个 ≈10 duty/K 的前馈后，积分只修残差，超调和尾巴都能压下来。
    parameter integer KFF_NUM  = 22,      // 默认值仅作兼容，实际由 kff_sel 端口给
    parameter integer BAND_Q88 = 768,     // 3.0 K：进入 PI 区
    parameter integer HYST_Q88 = 1024,    // 4.0 K：退回饱和区
    parameter integer SLEW     = 40       // 每 100 ms 最多变化 40 duty（0→1000 约 2.5 s）
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               update,        // 100 ms 单拍
    input  wire signed [15:0] t_ext,         // AM2302 环境温度 Q8.8（被加热对象）
    input  wire signed [15:0] t_room,        // 室温参考（未经加热的位置，可给常数）
    input  wire signed [15:0] sp_ext,        // 目标环境温度 Q8.8
    input  wire        [15:0] kp_q8_8,
    input  wire        [15:0] ki_q8_8,
    input  wire               heater_en,     // 0 = 强制关断（告警/超温/数据失效）
    input  wire        [7:0]  kff_sel,       // 前馈增益 duty/K（环境环 22，芯片环 10）
    input  wire signed [15:0] t_self,        // 自热等效偏置（Q8.8）：芯片自热≈把"等效环境"抬高
    input  wire        [10:0] fan_duty,      // 风扇占空比 0…1000：风越大，加热要多出一份功率
    output wire        [10:0] duty,
    output reg                bang,          // 1 = 处于饱和区（便于观测/调试）
    output wire               saturated
);

    //------------------------------------------------------------------
    // 前馈：稳态占空比 = (Tset − T_room) × KFF
    //   必须用**室温**做参考：被加热的传感器到达设定值后 (Tset−T)=0，
    //   用它做前馈会得到 0，稳态只能靠积分硬撑（超调大、易饱和）。
    //------------------------------------------------------------------
    // 2026-12-13：加自热偏置。芯片满速空转时结温平衡在 ≈40 ℃（FPGA 自热约 2.4 W），
    //   所以"电阻要出多少功率"应该按 (设定 − 等效环境) 算，等效环境 = 实测室温 + 16 K。
    //   不加这个偏置时，40 ℃ 档前馈会凭空灌 160 duty（那一档实际只需要 0），
    //   50/60 ℃ 档前馈又偏高 30 %，两头都错。
    wire signed [16:0] dt    = $signed({1'b0, sp_ext}) - $signed({1'b0, t_room}) - $signed(t_self);

    // 两级流水：dt 先打一拍，再做乘法。
    //   原因：KFF_NUM 从 15 加到 25 后，"减法→乘法→移位→限幅"这条组合链
    //   单拍走不完（WNS −0.535 ns，14 个端点失败）。PI 每 100 ms 才更新，
    //   多两拍延迟完全无影响。
    reg signed [16:0] dt_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) dt_r <= 17'sd0;
        else        dt_r <= dt;
    end

    // 乘法结果也寄存一拍：真正的长路径是"乘法 + 移位 + 限幅"，
    //   只把 dt 打拍不够（WNS 仍不收敛）
    reg signed [20:0] ff_m_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ff_m_r <= 21'sd0;
        else        ff_m_r <= dt_r * $signed({1'b0, kff_sel});
    end

    wire signed [16:0] ff_s  = (dt_r > 17'sd0) ? (ff_m_r >>> 8) : 17'sd0;
    wire        [10:0] ff_d  = (ff_s > 17'sd1000) ? 11'd1000 : ff_s[10:0];

    // 2026-12-13：风扇前馈补偿。实测 50 ℃ 稳态：无风 230 duty、全风 574 duty，
    //   差 344 duty ≈ 0.34 duty/(1% 风)。风扇一变，光靠积分去补会拖出极限环
    //   （实测 duty 0↔700、T 抖 ±1.2 K）。这里按 0.40 的比例直接补进去。
    // 2026-12-15：fan_duty 先打一拍。top 的风扇 mux（手动/自动）→ 乘 0.40 →
    //   加法 → 限幅 → ff_base_r 这条链 WNS −0.178 ns（2 个端点失败），
    //   PI 每 100 ms 才用一次前馈，多一拍没有影响。
    reg  [10:0] fan_duty_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) fan_duty_r <= 11'd0;
        else        fan_duty_r <= fan_duty;
    end
    wire [21:0] fan_ff_m = fan_duty_r * 11'd410;            // ×0.400
    wire [10:0] fan_ff   = (fan_ff_m[21:10] > 11'd1000) ? 11'd1000 : fan_ff_m[21:10];
    wire [11:0] ff_sum   = {1'b0, ff_d} + {1'b0, fan_ff};
    wire [10:0] ff_base  = (ff_sum > 12'd1000) ? 11'd1000 : ff_sum[10:0];

    //------------------------------------------------------------------
    // 前馈自整定（2026-12-15）产生的偏置
    //   稳态时把 PI 积分的一半搬到 ff_bias 上（pi_ctrl 的积分同时减去同样多），
    //   输出不变（bumpless），积分逐次回零 —— 稳态占空比就由前馈承担。
    //   这样换供电电压/换电阻/换环境后，前馈自己学会，不必重调 KFF。
    //------------------------------------------------------------------
    reg  signed [12:0] ff_bias;                 // duty，可为负（前馈偏大时）
    reg        [10:0]  ff_base_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ff_base_r <= 11'd0;
        else        ff_base_r <= ff_base;
    end
    wire signed [13:0] ff_bias_sum = $signed({3'b0, ff_base_r}) +
                                     $signed({{1{ff_bias[12]}}, ff_bias});
    wire        [10:0] ff_tot = (ff_bias_sum > 14'sd1000) ? 11'd1000 :
                                (ff_bias_sum < 14'sd0)    ? 11'd0 : ff_bias_sum[10:0];

    // 打一拍：减法 + 限幅 + PI 的 32 位加法原来挤在同一拍里（19 级 / 15 个 CARRY4，
    // WNS −1.19 ns）。PI 每 100 ms 才更新一次，多一拍完全无影响。
    reg [10:0] ff_d_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ff_d_r <= 11'd0;
        else        ff_d_r <= ff_tot;      // 含风扇补偿 + 自整定偏置（时序链不延长）
    end

    //------------------------------------------------------------------
    // PI（复用结温环的模块；积分分离阈值 2 K，避免饱和区积分饱和）
    //------------------------------------------------------------------
    wire [10:0] duty_pi;
    wire signed [20:0] pi_integ;        // pi_ctrl 当前积分（Q8.8 duty）
    // E_ILIM = 3 K：与饱和区边界对齐。原来取 2 K 时，误差 2~3 K 的区间里
    // 积分被冻结、Kp 只能扣 32 duty，前馈偏大就卡住不动（实测卡在 42.2 ℃ / 34 %）。
    // E_ILIM 从 3 K 提到 12 K（2026-12-12）。
    //   3 K 时：误差 3.6 K 的工况下积分被冻结，只剩 P（Kp×3.6），而 P 又把误差
    //   压在 3 K 以上 → 积分永远进不来 → 死锁在 46.4 ℃（设定 50 ℃，ess −3.6 K）。
    //   这颗植物满占空比 14.6 K 增益，P 项在 3 K 误差时只有 ~500 duty，
    //   必须让积分参与才能把 ess 压到 ±1 K 内。
    reg        i_sub_en_q;              // 自整定搬移脉冲（给 pi_ctrl）
    reg signed [20:0] i_sub_r;          // 搬走的积分（Q8.8 duty）
    pi_ctrl #(.INVERT_ERROR(1), .SP_RAMP(64), .E_ILIM(3072)) u_pi_ext (
        .clk      (clk),
        .rst_n    (rst_n),
        .update   (update),
        .enable   (heater_en),
        .tj_filt  (t_ext),
        .setpoint (sp_ext),
        .kp_q8_8  (kp_q8_8),
        .ki_q8_8  (ki_q8_8),
        .ff_duty  (ff_d_r),
        .duty     (duty_pi),
        .saturated(saturated),
        .i_sub_en (i_sub_en_q),
        .i_sub    (i_sub_r),
        .i_out    (pi_integ)
    );

    //------------------------------------------------------------------
    // 误差与模式判定（带迟滞）
    //------------------------------------------------------------------
    wire signed [16:0] err  = $signed({1'b0, sp_ext}) - $signed({1'b0, t_ext});  // 正 = 需要加热
    wire signed [16:0] aerr = err[16] ? (17'sd0 - err) : err;                    // |err|

    //------------------------------------------------------------------
    // 前馈自整定（2026-12-15）
    //   条件：|err| ≤ 0.2 K 连续 100 个 update（10 s），且 PI 未饱和。
    //   动作：把积分的一半搬到 ff_bias，同时从 pi_ctrl 的积分里扣掉同样多。
    //         两条路径同一次更新生效 → 输出不变（bumpless）；积分每 10 s 减半，
    //         约 30 s 退到 1/8，稳态占空比逐步交给前馈。
    //   换供电电压（10 V→8 V 时占空比要 ×1.56）、换电阻、环境变化后，前馈自己适配，
    //   不必人工重调 KFF/KP/KI。
    //------------------------------------------------------------------
    wire steady_now = (aerr < 17'sd77);            // |e| < 0.3 K（实测稳态抖动 ±0.25 K）
    reg  [7:0]  steady_cnt;
    reg  [7:0]  kff_prev;
    wire        kff_chg = (kff_sel != kff_prev);
    wire signed [20:0] half_q88  = pi_integ >>> 1;     // 搬走一半（Q8.8 duty）
    wire signed [12:0] half_duty = half_q88[20:8];     // → duty（向下取整）
    wire signed [13:0] ff_bias_nxt = $signed({{1{ff_bias[12]}}, ff_bias}) +
                                     $signed(half_duty);

    wire trim_ev = update && heater_en && steady_now && !saturated &&
                   (steady_cnt == 8'd100);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            steady_cnt <= 8'd0;
            kff_prev   <= 8'd0;
        end else begin
            kff_prev <= kff_sel;
            if (update) begin
                if (!heater_en || !steady_now || saturated || kff_chg)
                    steady_cnt <= 8'd0;
                else if (steady_cnt == 8'd100)
                    steady_cnt <= 8'd0;             // 触发后重新计时
                else
                    steady_cnt <= steady_cnt + 8'd1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ff_bias    <= 13'sd0;
            i_sub_en_q <= 1'b0;
            i_sub_r    <= 21'sd0;
        end else begin
            i_sub_en_q <= 1'b0;
            if (kff_chg) begin
                ff_bias <= 13'sd0;                  // 换模式（芯片↔环境）→ 偏置作废
            end else if (trim_ev) begin
                i_sub_en_q <= 1'b1;
                i_sub_r    <= half_q88;
                if (ff_bias_nxt > 14'sd1000)       ff_bias <= 13'sd1000;
                else if (ff_bias_nxt < -14'sd1000) ff_bias <= -13'sd1000;
                else                               ff_bias <= ff_bias_nxt[12:0];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)      bang <= 1'b1;                 // 上电先饱和逼近
        else if (update) begin
            // 迟滞的正确方向：误差**缩小**到 BAND(3 K) 才退出饱和；
            // 误差**涨过** HYST(4 K) 才回到饱和。两者都在 [3,4] 之间时保持原模式。
            //   （旧代码把两个阈值写反了：退出阈值 4 K > 回退阈值 3 K，
            //     误差停在 4 K 附近就会 饱和↔PI 反复抖动，上板实测 H 在 960↔1000 跳）
            if (bang) bang <= (aerr > BAND_Q88);       // 饱和区：误差进入 3 K 以内 → 交给 PI
            else      bang <= (aerr > HYST_Q88);       // PI 区：误差涨过 4 K → 回饱和
        end
    end

    //------------------------------------------------------------------
    // 过温快速回调（2026-11-22 第三次整定）
    //   问题：装置热滞后大，PI 在接近设定点时仍输出前馈的 30 % 多，
    //         温度会一路越过 40 ℃ 停在 42 ℃（实测）。
    //   对策：一旦越过设定点就立刻大幅减功率（分级，避免噪声抖动）：
    //        过温 > 1.0 K  → 0 %
    //        0.5~1.0 K    → PI 的 25 %
    //        0~0.5 K      → PI 的 50 %
    //   低于设定点时仍走正常 PI（前馈 + Kp + 积分），保证升温够快。
    //------------------------------------------------------------------
    wire signed [16:0] over   = (err < 17'sd0) ? (17'sd0 - err) : 17'sd0;  // 过温量
    wire        [10:0] pi_adj = (over > 17'sd256) ? 11'd0        :   // >1.0 K
                                (over > 17'sd128) ? (duty_pi >> 2) : // 0.5~1.0 K
                                (over > 17'sd0)   ? (duty_pi >> 1) : // 0~0.5 K
                                                    duty_pi;

    // 目标占空比：饱和区 = 0/1000；PI 区 = 过温回调后的 PI 输出
    // 打一拍再进斜率限制：text_filt → 减法 → 选择 → 斜率比较 → duty_r 这条链
    // 在 100 MHz 下差 0.02 ns 不收敛（2026-11-22 实测 WNS −0.020，3 个违例）；
    // PI 环 100 ms 才更新一次，多一拍没有影响。
    wire [10:0] target_c = (!heater_en) ? 11'd0 :
                           bang ? (err[16] ? 11'd0 : 11'd1000) : pi_adj;
    reg  [10:0] target;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) target <= 11'd0;
        else        target <= target_c;
    end

    //------------------------------------------------------------------
    // 斜率限制：保证饱和区↔PI 区切换时没有阶跃（无扰切换）
    //   安全门控（heater_en=0）时立即清零，不做斜率限制。
    //------------------------------------------------------------------
    reg [10:0] duty_r;
    wire [11:0] tgt12 = {1'b0, target};
    wire [11:0] up12  = {1'b0, duty_r} + SLEW;
    wire [11:0] dn12  = ({1'b0, duty_r} > SLEW) ? ({1'b0, duty_r} - SLEW) : 12'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)              duty_r <= 11'd0;
        else if (!heater_en)     duty_r <= 11'd0;                  // 安全：立即关断
        else if (update) begin
            if      (tgt12 > up12) duty_r <= up12[10:0];
            else if (tgt12 < dn12) duty_r <= dn12[10:0];
            else                   duty_r <= target;
        end
    end

    assign duty = duty_r;

endmodule
