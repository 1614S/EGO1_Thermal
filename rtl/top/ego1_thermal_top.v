`timescale 1ns/1ps
//======================================================================
// ego1_thermal_top.v —— 顶层（只连线，不写算法）
//
// 数据链：XADC/AM2302 -> acq_fsm -> calib -> MA8 -> IIR -> PI -> PWM -> 风扇
// 遥测  ：sample -> frame_pack -> uart_tx
// 执行  ：MMCM DRP 切档 + 自热负载
//======================================================================
`include "ego1_thermal_pkg.vh"
`include "vplant_pkg.vh"

module ego1_thermal_top (
    input  wire        clk,          // 100 MHz
    input  wire        rst_btn,      // 低有效
    input  wire [4:0]  btn,
    input  wire [7:0]  sw,
    output wire [15:0] led,
    output wire [7:0]  seg,          // 左 4 位（第 0 组）段选
    output wire [7:0]  seg2,         // 右 4 位（第 1 组）段选
    output wire [7:0]  an,           // 低 4 位扫描，高 4 位恒灭
    output wire        uart_tx,
    input  wire        uart_rx,
    output wire        fan_pwm,
    output wire        heat_pwm,       // 环境加热电阻 PWM（B18 / J5-7）
    inout  wire        dht_dq,
    output wire        dbg_tx          // 延迟打点（B17 / J5-2），低有效：
                                       //   40 µs 低脉冲 = 采样时刻，20 µs 低脉冲 = 帧字节起始
);

    //------------------------------------------------------------------
    // 虚拟热台与真实器件的选择：sw[6]=1 用虚拟热台，=0 用真实 XADC/AM2302
    //   （上板默认 sw6=0；没有风扇/加热片时手动拨到 1 就能跑完整闭环演示）
    //------------------------------------------------------------------
    wire plant_sel = sw[6];
    wire signed [31:0] vp_tj_uk;      // 虚拟结温
    wire signed [31:0] vp_tc_uk;      // 虚拟壳温
    wire signed [31:0] vp_ta_uk;      // 虚拟环境温度
    wire        [31:0] vp_p_mw;       // 虚拟功耗
    wire        [10:0] vp_duty;       // 送给虚拟风扇的占空比
    // 命令通道的寄存器写（要用在 reg_file 之前，故提前声明）
    wire        cmd_wr_en;
    wire [5:0]  cmd_wr_addr;
    wire [31:0] cmd_wr_data;

    //------------------------------------------------------------------
    // 时钟与复位
    //------------------------------------------------------------------
    wire clk_sys, clk_core, clk_ref, locked, gear_ack, drp_err;
    wire rst_sys_n;
    wire [2:0] gear;

    clk_mgr u_clk_mgr (
        .clk_in  (clk),
        .rst_n   (rst_btn),
        .gear    (gear),
        .clk_sys (clk_sys),
        .clk_core(clk_core),
        .clk_ref (clk_ref),
        .locked  (locked),
        .gear_ack(gear_ack),
        .drp_err (drp_err)
    );

    reset_sync u_rst_sys (
        .clk    (clk_sys),
        .arst_n (locked & rst_btn),
        .rst_n  (rst_sys_n)
    );

    wire tick_ms, tick_us;

    tick_gen #(
        .CLK_HZ (`SYS_CLK_HZ),
        .ACCEL  (`SIM_ACCEL)
    ) u_tick (
        .clk     (clk_sys),
        .rst_n   (rst_sys_n),
        .tick_ms (tick_ms),
        .tick_us (tick_us)
    );

    //------------------------------------------------------------------
    // 感知
    //------------------------------------------------------------------
    wire signed [15:0] tj_raw_x;
    wire               tj_val_x;
    wire [11:0]        xadc_code;

    xadc_frontend u_xadc_fe (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .tick_ms   (tick_ms),
        .plant_sel (plant_sel),
        .vp_tj_uk  (vp_tj_uk),
        .vp_p_mw   (vp_p_mw),
        .tj_q8_8   (tj_raw_x),
        .tj_valid  (tj_val_x),
        .code_raw  (xadc_code)
    );

    wire signed [15:0] t_ext;
    wire [15:0]        rh_ext;
    wire               ext_val, ext_err;
    wire [15:0]        ext_err_cnt, ext_crc_cnt;

`ifdef SIM_MODEL
    localparam integer EXT_PERIOD_US = 1000;       // 仿真 1 ms（事务本身 5.5 ms，忙时自动跳过）
`else
    localparam integer EXT_PERIOD_US = 3_000_000;  // 硬件 3 s（器件 ≥2 s；实测 2.5 s 仍会锁死总线，再放宽）
`endif

    am2301_ctrl #(
        .CLK_HZ     (`SYS_CLK_HZ),
        .PERIOD_US  (EXT_PERIOD_US)
    ) u_am2301 (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .tick_us  (tick_us),
        .dq       (dht_dq),
        .t_q8_8   (t_ext),
        .rh_q8_8  (rh_ext),
        .valid    (ext_val),
        .err      (ext_err),
        .err_cnt  (ext_err_cnt),
        .crc_err_cnt (ext_crc_cnt)
    );

    //------------------------------------------------------------------
    // 采集调度
    //------------------------------------------------------------------
    wire signed [15:0] tj_s, text_s;
    wire [15:0]        rh_s, ext_age;
    wire [31:0]        ts_ms;
    wire               sample_valid;

    acq_fsm u_acq (
        .clk         (clk_sys),
        .rst_n       (rst_sys_n),
        .tick_ms     (tick_ms),
        .tj_in       (tj_raw_x),
        .text_in     (t_ext),
        .rh_in       (rh_ext),
        .text_new    (ext_val),
        .tj_out      (tj_s),
        .text_out    (text_s),
        .rh_out      (rh_s),
        .ext_age     (ext_age),
        .ts_ms       (ts_ms),
        .sample_valid(sample_valid)
    );

    //------------------------------------------------------------------
    // 处理：标定 -> 滑动平均 -> IIR
    //------------------------------------------------------------------
    wire signed [15:0] tj_cal, tj_ma, tj_filt;
    wire               v_cal, v_ma, v_iir;
    wire signed [15:0] text_cal, text_ma, text_filt;
    wire               vt_cal, vt_ma, vt_iir;

    wire [15:0] cal_a;
    wire signed [15:0] cal_b;

    calib u_cal_j (
        .clk        (clk_sys),
        .rst_n      (rst_sys_n),
        .valid      (sample_valid),
        .din        (tj_s),
        .gain_q4_12 (cal_a),
        .offset_q8_8(cal_b),
        .dout       (tj_cal),
        .dout_valid (v_cal)
    );

    calib u_cal_t (
        .clk        (clk_sys),
        .rst_n      (rst_sys_n),
        .valid      (sample_valid),
        .din        (text_s),
        .gain_q4_12 (16'h1000),
        .offset_q8_8(16'sd0),
        .dout       (text_cal),
        .dout_valid (vt_cal)
    );

    moving_avg #(.N(8), .SHIFT(3)) u_ma_j (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .valid     (v_cal),
        .din       (tj_cal),
        .dout      (tj_ma),
        .dout_valid(v_ma)
    );

    iir_lpf #(.K(2)) u_iir_j (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .valid     (v_ma),
        .din       (tj_ma),
        .dout      (tj_filt),
        .dout_valid(v_iir)
    );

    moving_avg #(.N(8), .SHIFT(3)) u_ma_t (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .valid     (vt_cal),
        .din       (text_cal),
        .dout      (text_ma),
        .dout_valid(vt_ma)
    );

    iir_lpf #(.K(2)) u_iir_t (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .valid     (vt_ma),
        .din       (text_ma),
        .dout      (text_filt),
        .dout_valid(vt_iir)
    );

    //------------------------------------------------------------------
    // 寄存器组
    //------------------------------------------------------------------
    wire [15:0] setpoint;
    wire [15:0] kp, ki;
    wire [15:0] th_warn, th_hot, th_crit;
    wire [2:0]  gear_man;
    wire [11:0] duty_man;          // bit11 = 使能（F= 已发过），[10:0] = 占空比
    wire [3:0]  control;
wire [31:0] scratch;
wire [11:0] heat_man;          // H= 命令：{en, duty[10:0]}，开环加热占空比
    wire [10:0] duty;

    reg         rf_we;
    reg  [5:0]  rf_addr;
    reg  [31:0] rf_wdata;
    wire [31:0] rf_rdata;

    reg  [1:0]  sp_idx;
    reg  [3:0]  btn_d;
    wire [3:0]  btn_pressed = ~btn[3:0];          // EGO1 按键按下为低（S0~S3）
    wire [3:0]  btn_pulse   = btn_pressed & ~btn_d;

    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            sp_idx   <= 2'd1;
            btn_d    <= 4'd0;
            rf_we    <= 1'b0;
            rf_addr  <= 6'd0;
            rf_wdata <= 32'd0;
        end else begin
            btn_d <= btn_pressed;
            rf_we <= 1'b0;

            // btn0：设定值 40 / 50 / 60 循环
            if (btn_pulse[0]) begin
                sp_idx <= sp_idx + 2'd1;
                rf_we  <= 1'b1;
                rf_addr<= 6'h04;
                case (sp_idx)
                    2'd0: rf_wdata <= {16'd0, `T_40_Q8_8};
                    2'd1: rf_wdata <= {16'd0, `T_50_Q8_8};
                    default: rf_wdata <= {16'd0, `T_60_Q8_8};
                endcase
            end

            // btn1 / btn2：档位 +1 / -1
            if (btn_pulse[1]) begin
                rf_we   <= 1'b1;
                rf_addr <= 6'h05;
                rf_wdata<= {13'd0, (gear_man == 3'd4) ? 3'd4 : gear_man + 3'd1};
            end
            if (btn_pulse[2]) begin
                rf_we   <= 1'b1;
                rf_addr <= 6'h05;
                rf_wdata<= {13'd0, (gear_man == 3'd0) ? 3'd0 : gear_man - 3'd1};
            end
        end
    end

    wire [15:0] f_meas;
    wire [17:0] f_khz;
    wire        f_valid;
    wire [15:0] p_est;
    wire [15:0] switch_max_us;
    wire [15:0] sample_cnt;
    wire        alarm;
    wire [1:0]  state;
    wire        fan_max, gear_low, load_en;

    reg  [15:0] sw_timer;
    reg  [15:0] sw_max;
    reg  [2:0]  gear_d;

    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            sw_timer <= 16'd0;
            sw_max   <= 16'd0;
            gear_d   <= 3'd0;
        end else begin
            gear_d <= gear;
            if (gear != gear_d)
                sw_timer <= 16'd0;
            else if (sw_timer != 16'hFFFF)
                sw_timer <= sw_timer + 16'd1;

            if (gear_ack && (sw_timer > sw_max))
                sw_max <= sw_timer;
        end
    end

    // 常数除法在 FPGA 里是"乘高位 + 修正"的长进位链，改乘加近似：/100 ≈ ×2621 >> 18
    // 单位仍是 0.1 µs；16 bit 够到 6553 µs
    // sw_max 是 clk_sys 拍数：1 拍 = 10 ns = 0.01 µs。
    // 原来 /100 取整到 1 µs，仿真里 50 拍 → 恒 0，断言形同虚设；
    // 改成 0.1 µs 单位（/10），16 bit 可表示到 6.55 ms，覆盖 1 ms 指标。
    wire [33:0] sw_div10 = sw_max * 18'd205;      // /10 ≈ ×205 >> 11
    assign switch_max_us = sw_div10[26:11];       // 单位 0.1 µs

    reg [15:0] samp_cnt;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n)      samp_cnt <= 16'd0;
        else if (sample_valid) samp_cnt <= samp_cnt + 16'd1;
    end
    assign sample_cnt = samp_cnt;

    wire [35:0] f_mhz = (f_khz * 21'd2098) >> 21;  // /1000 ≈ ×2098 >> 21
    assign p_est = 16'd150 + f_mhz[15:0] * 16'd8;

    reg_file u_regs (
        .clk        (clk_sys),
        .rst_n      (rst_sys_n),
        .wr_en      (cmd_wr_en | rf_we),          // 命令通道优先于按键
        .wr_addr    (cmd_wr_en ? cmd_wr_addr : rf_addr),
        .wr_data    (cmd_wr_en ? cmd_wr_data : rf_wdata),
        .rd_addr    (6'd0),
        .rd_data    (rf_rdata),
        .setpoint   (setpoint),
        .kp         (kp),
        .ki         (ki),
        .th_warn    (th_warn),
        .th_hot     (th_hot),
        .th_crit    (th_crit),
        .cal_a      (cal_a),
        .cal_b      (cal_b),
        .gear_man   (gear_man),
        .duty_man   (duty_man),
        .control    (control),
        .heat_man   (heat_man),
        .scratch    (scratch),
        .tj_f       (tj_filt),
        .tj_raw     (tj_s),
        .text_f     (text_filt),
        .text_raw   (text_s),
        .rh         (rh_s),
        .ext_age    (ext_age),
        .duty_act   (duty),
        .gear_act   (gear),
        .state_act  (state),
        .f_meas     (f_meas),
        .p_est      (p_est),
        .code_raw   (xadc_code),
        .sample_cnt (sample_cnt),
        .err_cnt    (ext_err_cnt),
        .switch_max (switch_max_us)
    );

    //------------------------------------------------------------------
    // 决策：PI + 监督
    //------------------------------------------------------------------
    //------------------------------------------------------------------
    // 前馈：ΔT = Tset − 外部温度（两路模式下都可用：虚拟热台/AM2302）
    //   稳态所需占空比 ≈ FF_A − FF_B·ΔT，把 PI 从"爬山"里解放出来
    //------------------------------------------------------------------
    // AM2302 上电后要 5 ms 才出第一帧（仿真加速下等于几十秒物理时间），
    // 这段时间外部温度是 0，前馈会被算成"环境 0 ℃"而失效 → 先用 25 ℃ 占位
    reg ext_seen;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n)      ext_seen <= 1'b0;
        else if (ext_val)    ext_seen <= 1'b1;
    end
    wire signed [15:0] ta_est = ext_seen ? text_filt : 16'sd6400;   // 25.00 ℃

    // 三级流水：ΔT 一拍 → 乘加一拍 → 限幅一拍。
    // 不分流水时"外部温度 → 前馈 → PI → 占空比"是一条 26 级逻辑的链（−8.7 ns）。
    reg  signed [16:0] ff_dt_r;
    reg  signed [31:0] ff_calc_r;
    reg         [10:0] ff_duty_r;
    wire signed [16:0] ff_dt   = $signed({1'b0, setpoint}) - $signed({1'b0, ta_est});
    wire signed [24:0] ff_mul  = $signed(ff_dt_r) * 8'sd40;    // 17×8，1 个 DSP
    // 2026-12-13：乘法结果再打一拍。原来 "DSP → 减法 → 5 级 CARRY4 → ff_calc_r"
    //   是一条 10.01 ns 的链（WNS −0.111 ns，2 个端点失败）。前馈本来就慢，
    //   多一拍（10 ns）没有影响。
    reg  signed [24:0] ff_mul_r;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) ff_mul_r <= 25'sd0;
        else            ff_mul_r <= ff_mul;
    end
    wire signed [31:0] ff_calc = `VP_FF_A - {{7{ff_mul_r[24]}}, ff_mul_r[24:8]};
    //------------------------------------------------------------------
    // 前馈要跟着实际功耗走。
    // 原来的 u_ff = 1528 − 40·(sp − Ta) 是按 level15/150MHz（≈1.35 W）标定的；
    // 一旦自动调频把档位降下来（例如 750 mW），同样的温升只需要更小的风量，
    // 前馈却仍按 1.35 W 给，积分只能往负里压 —— 上板实测 60→40 ℃ 时停在
    // 38.5 ℃（差 1.54 ℃）。这里按实测功耗对前馈做线性折算。
    //   scale = p_est / 1350，Q8 表示（256 = 1.0），限幅 0.25…1.25
    //------------------------------------------------------------------
    wire [31:0] ff_scale_raw = p_est * 32'd49;            // 49/256 ≈ 1/5.22 → 即 p/1350 的 Q8
    reg  [8:0]  ff_scale_q8;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) ff_scale_q8 <= 9'd256;
        else            ff_scale_q8 <= (ff_scale_raw[16:8] > 9'd320) ? 9'd320
                                      : (ff_scale_raw[16:8] < 9'd64)  ? 9'd64
                                      :  ff_scale_raw[16:8];
    end

    wire        [10:0] ff_base_c = (ff_calc_r >= 32'sd1000) ? 11'd1000 :
                                   (ff_calc_r <= 32'sd0)    ? 11'd0    : ff_calc_r[10:0];
    // 前馈这一条原来是 mux→乘法→移位→限幅 全在一个周期，100 MHz 下余量只够到 -0.155 ns
    // （2026-12-12 实测最差路径 ff_calc_r[7] → ff_duty_r[9]）。前馈本身是慢路径，
    // 在这里插一级寄存器，把组合深度砍半；滞后一拍对 100 ms 的采样周期无影响。
    reg  [10:0] ff_base_r;
    wire        [19:0] ff_sc_mul = ff_base_r * ff_scale_q8;   // 11×9
    wire        [10:0] ff_duty_c = (ff_sc_mul[18:8] > 11'd1000) ? 11'd1000 : ff_sc_mul[18:8];

    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            ff_dt_r   <= 17'sd0;
            ff_calc_r <= 32'sd0;
            ff_base_r <= 11'd0;
            ff_duty_r <= 11'd0;
        end else begin
            ff_dt_r   <= ff_dt;
            ff_calc_r <= (ff_dt_r <= 0) ? 32'sd0 : ff_calc;
            ff_base_r <= ff_base_c;
            ff_duty_r <= ff_duty_c;
        end
    end
    wire [10:0] ff_duty = ff_duty_r;

    wire [10:0] duty_pi;
    wire        pi_sat;

    // 结温环沿用饱和-PI 混合算法：饱和区（|e|>2 K）靠积分分离把积分冻结，
    // 否则 100 % 期间积分会一直累积，切回 PI 时要很久才能退饱和。
    pi_ctrl #(.E_ILIM(512)) u_pi (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .update   (sample_valid),
        .enable   (control[3]),
        .tj_filt  (tj_filt),
        .setpoint (setpoint),
        .kp_q8_8  (kp),
        .ki_q8_8  (ki),
        .ff_duty  (ff_duty),
        .duty     (duty_pi),
        .saturated(pi_sat),
        // 风扇环不做前馈自整定（只有加热环 ext_loop 用）
        .i_sub_en (1'b0),
        .i_sub    (21'sd0),
        .i_out    ()
    );

    supervisor u_sup (
        .clk         (clk_sys),
        .rst_n       (rst_sys_n),
        .eval        (sample_valid),
        .tj          (tj_filt),
        .th_warn_q8_8(th_warn),
        .th_hot_q8_8 (th_hot),
        .th_crit_q8_8(th_crit),
        .clr_alarm   (1'b0),             // 清报警移到串口 R 命令；S4 改为切环境温度设定值
        .state       (state),
        .fan_max     (fan_max),
        .gear_low    (gear_low),
        .load_en     (load_en),
        .alarm       (alarm)
    );

    // 档位仲裁：保护 > 自动 DVFS 外环 > 手动；sw5 打开自动外环
    wire        auto_gear_en = sw[5] | control[2];
    wire [2:0]  gear_auto;
    wire [15:0] n_down, n_up;

    gear_ctrl u_gear (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .tick_ms  (tick_ms),
        .auto_en  (auto_gear_en),
        .prot     (gear_low),
        .duty     (duty),
        .tj       (tj_filt),
        .setpoint (setpoint),
        .gear_man (gear_man),
        .gear     (gear),
        .gear_auto(gear_auto),
        .n_down   (n_down),
        .n_up     (n_up)
    );

    //------------------------------------------------------------------
    // 结温环：饱和逼近 + PI 精细调控（阈值 2 ℃，迟滞 3 ℃）
    //   e = Tj − Tset，e>0 过热 → 100 %；e<0 过冷 → 0 %
    //   与加热环同一套思路：
    //     · |e| ≤ 2 K        → PI 精细调节
    //     · |e| > 3 K        → 饱和
    //     · 2 K < |e| ≤ 3 K  → 保持原模式（迟滞，防止在边界反复切换）
    //   输出经斜率限制（100 duty/100 ms，满量程 1 s），切换时风扇不会突变。
    //------------------------------------------------------------------
    wire signed [16:0] fan_err  = $signed(tj_filt) - $signed({1'b0, setpoint});
    wire signed [16:0] fan_aerr = fan_err[16] ? (17'sd0 - fan_err) : fan_err;

    reg fan_bang;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n)        fan_bang <= 1'b1;                 // 上电先饱和逼近
        else if (sample_valid) begin
            // 迟滞方向：误差**缩小**到 2 K 才退出饱和；涨过 3 K 才回到饱和。
            //   （反过来的话：退出阈值 3 K > 回退阈值 2 K，误差停在 2~3 K 会反复切换）
            if (fan_bang) fan_bang <= (fan_aerr > 17'sd512);     // 进入 2 K → 交给 PI
            else          fan_bang <= (fan_aerr > 17'sd768);     // 涨过 3 K → 回饱和
        end
    end

    wire [10:0] fan_target = fan_bang ? (fan_err[16] ? 11'd0 : 11'd1000) : duty_pi;

    reg [10:0] fan_duty_hy;
    wire [11:0] fan_tgt12 = {1'b0, fan_target};
    wire [11:0] fan_up12  = {1'b0, fan_duty_hy} + 12'd100;
    wire [11:0] fan_dn12  = ({1'b0, fan_duty_hy} > 12'd100) ?
                            ({1'b0, fan_duty_hy} - 12'd100) : 12'd0;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n)        fan_duty_hy <= 11'd0;
        else if (sample_valid) begin
            if      (fan_tgt12 > fan_up12) fan_duty_hy <= fan_up12[10:0];
            else if (fan_tgt12 < fan_dn12) fan_duty_hy <= fan_dn12[10:0];
            else                           fan_duty_hy <= fan_target;
        end
    end

    //------------------------------------------------------------------
    // 加热环的被控对象可选（2026-12-08）：
    //   sw[7]=0（丝印 SW0 关）→ 控 AM2302「环境温度」（原设计，电阻贴在传感器上）
    //   sw[7]=1（丝印 SW0 开）→ 控芯片结温：电阻已改贴在 FPGA 封装上，
    //                          反馈改用片内 XADC，风扇固定基础转速
    // 前馈基准 t_room：芯片模式直接给 sp（使 (sp-room)=0 → 前馈为 0），
    //   因为原来 22 duty/K 是按"电阻+传感器"标定的，套到芯片上会严重过冲；
    //   芯片环交给 PI 自己找稳态。
    //------------------------------------------------------------------
    // 注意：不能用 sw[4]——它是自检图案开关（拨上数码管显示 1.234）
    wire chip_heat_mode = sw[7];
    // 2026-12-15：近自然温度区（设定值 ≤ 42 ℃）——芯片空转平衡约 40 ℃。
    //   这个区里放宽冷热互斥（见 mode_sched 与 duty_heat_final），
    //   并把自热偏置从 16 K 换成实测 11.2 K（否则 40 ℃ 的前馈正好是 0，
    //   稳态占空比全靠积分慢慢攒，下冲后回带要几十秒）。
    wire low_temp_zone = (setpoint <= 16'd10752);
    wire signed [15:0] hl_fb    = chip_heat_mode ? tj_filt : text_filt;
    // 2026-12-13：芯片模式的前馈参考从"设定值（=前馈 0）"改成**实测室温**，
    //   这样前馈能直接把稳态占空比给出来，积分只修残差。
    //   原来是 chip_heat_mode ? setpoint : text_filt —— 芯片环完全没有前馈，
    //   实测 50/60 ℃ 阶跃超调 +10.8 %/+12.6 %、调节 75/107 s，全是积分攒出来的。
    wire signed [15:0] hl_troom = text_filt;
    // 芯片环的前馈增益：由实测稳态反推 —— 50 ℃≈167 duty、60 ℃≈263 duty，
    //   线性化后约 13 duty/K；自热等效环境 ≈ 室温 + 16 K（空转平衡 40 ℃）。
    localparam [7:0]  KFF_CHIP = 8'd13;
    localparam [7:0] KFF_ENV  = 8'd22;
    localparam signed [15:0] T_SELF_CHIP = 16'sd4096;   // 16.0 ℃（Q8.8）
    localparam [10:0] FAN_BASE_DUTY = 11'd500;   // 芯片模式下风扇固定 50 %，提供基础散热

    // 芯片加热模式：2026-12-13 起改成**自动调度**——外界只给目标温度 `S=`，
    //   欠温时加热、过温时吹风，两者互斥（见 `rtl/ctrl/mode_sched.v`），
    //   不会再出现"电阻通着大功率、风扇同时全速吹"。
    //   发过 `F=n`（FAN_MAN 使能）时仍以手动值为准，留给实验/调试。
    //   环境模式仍走原来的"告警强制 100 % / 手动 / PI"三级选择。
    wire        auto_cooling;
    wire [10:0] fan_auto;
    mode_sched u_sched (
        .clk    (clk_sys),
        .rst_n  (rst_sys_n),
        .update (sample_valid),
        .sp     (setpoint),
        .tj     (tj_filt),
        .cooling(auto_cooling),
        .fan_cmd(fan_auto)
    );

    assign duty = chip_heat_mode ? (duty_man[11] ? duty_man[10:0] : fan_auto) :
                  fan_max ? 11'd1000 :
                  (control[1] ? duty_man[10:0] : fan_duty_hy);

    // 执行器线性化：PI 的 0…1000 映射到风扇的 6%…100%，跳过 0–6% 的死区。
    // 不这么做，PI 输出落在 0…60 时风扇不转，闭环会出现一个"不可控空档"。
    // 注意：乘法必须放进 32 bit 上下文，否则 1000×940 会在 12 位里被截断（踩过）
    wire [20:0] duty_fan_mul = duty * 10'd940;                 // 11×10，无 DSP
    wire [10:0] duty_fan_c = (duty == 11'd0) ? 11'd0
                                             : (11'd60 + duty_fan_mul[20:10]);
    // 打一拍：这条 mux→乘法→风扇查表→惯性 的链跨了两个模块，单周期放不下
    reg  [10:0] duty_fan_r;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) duty_fan_r <= 11'd0;
        else            duty_fan_r <= duty_fan_c;
    end
    wire [10:0] duty_fan = duty_fan_r;
    assign vp_duty = duty_fan_r;

    pwm_gen u_pwm (
        .clk   (clk_sys),
        .rst_n (rst_sys_n),
        .duty  (duty_fan),
        .pwm   (fan_pwm)
    );

    //------------------------------------------------------------------
    // 环境温度闭环（AM2302 → 加热电阻 PWM，B18/J5-7）
    //   设定值：命令 SE=xx.x 写入寄存器 0x0E（Q8.8），默认 40.0 ℃
    //   增益：先给一组保守常数（环境对象比结温慢、增益小），需要时再改成命令可调
    //   安全：告警/超温/外部数据失效/时钟未锁定时强制 0，避免"故障反而猛加热"
    //------------------------------------------------------------------
    reg signed [15:0] setpoint_ext;
    reg        [1:0]  se_idx;

    // S4（btn[4]）独立边沿检测：原有 btn_pressed/btn_pulse 只有 4 位（S0~S3），
    // 直接引用 btn_pulse[4] 是越界的（上板表现：按 S4 没反应）。
    reg s4_d, s4_armed;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            s4_d     <= 1'b1;                    // 按键低有效，空闲为高
            s4_armed <= 1'b0;
        end else begin
            s4_d <= btn[4];
            if (btn[4]) s4_armed <= 1'b1;        // 上电保护：先看到松开，才允许计数
        end
    end
    wire s4_press = s4_armed & s4_d & ~btn[4];   // 高→低 = 按下

    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            setpoint_ext <= 16'sd10240;                          // 40.0 ℃
            se_idx       <= 2'd0;
        end else if (s4_press) begin                             // S4：40 → 50 → 60 → 40
            se_idx       <= (se_idx == 2'd2) ? 2'd0 : se_idx + 2'd1;
            setpoint_ext <= (se_idx == 2'd0) ? `T_50_Q8_8 :
                            (se_idx == 2'd1) ? `T_60_Q8_8 : `T_40_Q8_8;
        end else if (cmd_wr_en && cmd_wr_addr == 6'h0E) begin
            setpoint_ext <= cmd_wr_data[15:0];                   // SE= 命令优先
        end
    end

    wire        heater_en = locked && (state != 2'd3) && (ext_age < 16'd100)
                            && (text_filt < 16'sd19200);       // < 75 ℃ 才允许加热
    // 制冷模式下把加热**输出**压到 0（电阻与风扇不同时出力），
    //   但**不关 PI 的使能** —— 让积分在制冷段按负误差照常退饱和
    //   （50→40 ℃ 时误差 −10 K，24 s 就能把 244 duty 退到 0）。
    //   12-13 试过"制冷时禁用 PI + 另加清积分信号"，结果积分冻结在旧工况的
    //   244 duty，到 40 ℃ 后还在加热、和风扇来回切，调节时间拖到 96 s；
    //   而且那条新增的清零通路把 WNS 拉到 −0.175 ns。改成只压输出最简单。
    wire        heat_ok = heater_en;
    wire [10:0] duty_ext;
    wire        ext_bang;        // 1 = 加热环处于饱和区（输出 0/100 %）
    wire        ext_sat;

    ext_loop #(
        // 2026-12-12：饱和区阈值从 3/4 K 放宽到 10/12 K。
        //   原因：电阻贴芯片这颗植物满占空比才 14.6 K 增益，误差 3 K 时 PI 只给
        //   ~50 duty（≈0.7 K），温度往下掉 → 误差涨过 4 K 又回饱和 → 形成 ~30 s
        //   极限环（实测 duty 在 1000↔50 之间以 30 s 周期摆动，Tj 45.8↔47.4）。
        //   放宽后 PI 有足够区间把积分积起来，bang 只在真正需要大功率逼近时用。
        .BAND_Q88 (2560),            // 10 K：进入 PI 区
        .HYST_Q88 (3072)             // 12 K：退回饱和区
    ) u_ext (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .update   (sample_valid),
        .t_ext    (hl_fb),
        .t_room   (hl_troom),        // 实测室温（两种模式都用它做前馈参考）
        .sp_ext   (chip_heat_mode ? setpoint : setpoint_ext),
        // 2026-11-22 二次整定：实测热耦合远差于仿真，原 Kp=2 / Ki=0.02 太软，
        //   SE=40 时占空比长期停在 20 % 多、稳态掉到 36~37 ℃。
        //   改为激进 PI：Kp=16 duty/℃、Ki=2.0 duty/(℃·样本)（≈ 20 duty/s per K），
        //   配合积分分离(2 K)与 3 K 饱和区，既快又不会在饱和区积爆。
        // 2026-12-12：芯片模式下让 KP=/KI= 命令真正生效（原来这里是写死的 4096/512，
        //   命令只写进寄存器、喂给风扇环，加热环根本调不到，整定等于白做）。
        //   环境模式仍用原来的 16/2.0，不动它已标定好的 7 组阶跃。
        .kp_q8_8  (chip_heat_mode ? kp : 16'd4096),
        .ki_q8_8  (chip_heat_mode ? ki : 16'd512),
        .kff_sel  (chip_heat_mode ? KFF_CHIP : KFF_ENV),
        // 2026-12-15：近自然温度区用实测自热偏置 11.2 K（40 ℃ 前馈 ≈52 duty），
        //   其他区保持 16 K 不变（50/60 ℃ 的标定不动）
        .t_self   (chip_heat_mode ? (low_temp_zone ? 16'sd2867 : T_SELF_CHIP) : 16'sd0),
        .fan_duty (chip_heat_mode ? duty : 11'd0),   // 环境模式不做风扇补偿
        .heater_en(heat_ok),
        .duty     (duty_ext),
        .bang     (ext_bang),
        .saturated(ext_sat)
    );

    //------------------------------------------------------------------
    // 加热开环占空比（H= 命令，2026-12-12）
    //   用途：f–T 实验要"固定占空比"当已知功率热源（P = duty × V²/R），
    //   而闭环通道只会追温度、给不出恒定占空比。heat_man[11]=1 时直接接管。
    //   安全：仍受 heater_en 约束（未锁定/超温/传感器失效时强制 0）。
    //------------------------------------------------------------------
    wire        heat_man_en = heat_man[11];
    wire [10:0] heat_man_duty = heat_man[10:0];
    // 2026-12-15：近自然温度区（设定值 ≤ 42 ℃）放宽冷热互斥 ——
    //   风扇仍在吹时加热环也允许出力（ext_loop 的 pi_adj 已按过温量做
    //   1/2、1/4、0 的软回退）；50/60 ℃ 区间仍保持"制冷时加热强制 0"。
    wire [10:0] duty_heat_final = heat_man_en
                                  ? (heater_en ? heat_man_duty : 11'd0)
                                  : ((auto_cooling && !low_temp_zone) ? 11'd0 : duty_ext);

    pwm_gen u_pwm_heat (
        .clk   (clk_sys),
        .rst_n (rst_sys_n),
        .duty  (duty_heat_final),
        .pwm   (heat_pwm)
    );

    //------------------------------------------------------------------
    // 执行：自热负载（core 域）+ 测频
    //------------------------------------------------------------------
    wire [15:0] act_cnt;

    (* dont_touch = "yes" *) heat_load_gen u_load (
        .clk    (clk_core),
        .rst_n  (rst_sys_n),
        .enable (load_en & control[3]),
        .level  (scratch[4] ? scratch[3:0] : sw[3:0]),   // L= 命令可在板上定量设级数
        .act    (act_cnt)
    );

    freq_monitor #(.CLK_HZ(200_000_000)) u_fmon (
        .clk     (clk_ref),
        .rst_n   (rst_sys_n),
        .clk_test(clk_core),
        .f_khz   (f_khz),
        .valid   (f_valid)
    );

    wire [35:0] f_mul = f_khz * 18'd2621;          // /100 ≈ ×2621 >> 18
    assign f_meas = f_mul[35:18];                  // 0.1 MHz

    //------------------------------------------------------------------
    // 虚拟热台（plant_sel=1 时：虚拟风扇 + 虚拟功耗 + 虚拟环境 + 2R2C 芯片）
    //   设计原则：vplant 只在"器件接口层"接管（XADC 的 DRP、AM2302 的单总线），
    //   中间所有算法/控制/遥测 RTL 一行不改 → 真实与虚拟走同一条数据链，
    //   联调时哪一段出问题一望即知。
    //------------------------------------------------------------------
    wire [15:0] vp_rpm;
    wire        vp_tach, vp_stalled;
    wire [15:0] vp_inv_r2;
    wire [7:0]  vp_flow;
    wire [15:0] vp_p_dither;
    wire        vp_ac_on;
    wire signed [31:0] vp_drift;
    wire signed [31:0] vp_q12, vp_q2a;
    wire [39:0] vp_frame;
    wire        vp_frame_ok;
    wire [15:0] vp_conv_cnt, vp_err_inj;


    fan_vplant u_vfan (
        .clk          (clk_sys),
        .rst_n        (rst_sys_n),
        .tick_ms      (tick_ms),
        .duty         (vp_duty),
        .unit_trim_q8 (16'd256),
        .rpm          (vp_rpm),
        .tach         (vp_tach),
        .inv_r2_q12   (vp_inv_r2),
        .flow_q8      (vp_flow),
        .stalled      (vp_stalled)
    );

    power_model u_vpwr (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .tick_ms  (tick_ms),
        .f_khz    (f_khz),
        .level    (sw[3:0]),
        .p_mw     (vp_p_mw),
        .p_dither (vp_p_dither)
    );

    ambient_vplant u_vamb (
        .clk         (clk_sys),
        .rst_n       (rst_sys_n),
        .tick_ms     (tick_ms),
        .ac_toggle   (1'b0),          // 后续接寄存器位做"开空调"实验
        .force_en    (1'b0),
        .ta_force_uk (32'sd0),
        .ta_uk       (vp_ta_uk),
        .ac_on       (vp_ac_on),
        .drift_uk    (vp_drift)
    );

    thermal_core u_vth (
        .clk        (clk_sys),
        .rst_n      (rst_sys_n),
        .tick_ms    (tick_ms),
        .p_mw       ($signed(vp_p_mw)),
        .ta_uk      (vp_ta_uk),
        .inv_r2_q12 (vp_inv_r2),
        .t_init_uk  (vp_ta_uk),
        .tj_uk      (vp_tj_uk),
        .tc_uk      (vp_tc_uk),
        .q12_uw     (vp_q12),
        .q2a_uw     (vp_q2a)
    );

    am2301_vplant u_vsen (
        .clk        (clk_sys),
        .rst_n      (rst_sys_n),
        .tick_us    (tick_us),
        .en         (plant_sel),
        .ta_uk      (vp_ta_uk),
        .rh_pm      (16'd550),
        .dq         (dht_dq),
        .last_frame (vp_frame),
        .frame_ok   (vp_frame_ok),
        .conv_cnt   (vp_conv_cnt),
        .err_inj_cnt(vp_err_inj)
    );

    //------------------------------------------------------------------
    // 遥测
    //------------------------------------------------------------------
    reg  [15:0] seq;
    wire        tx_busy;
    wire        tx_start;
    wire [7:0]  tx_data;
    wire        fb_tx_start, cmd_tx_start;
    wire [7:0]  fb_tx_data, cmd_tx_data;
    wire        fb_busy, cmd_busy;
    reg  [2:0]  send_d;
    wire        cmd_dump_req;

    //------------------------------------------------------------------
    // 自热负载活动指示（遥测 flags 的 bit7）
    //   这个 consumer 是必须的：u_load 的 act 若不接到任何地方，
    //   综合器会把整块 2048 个触发器当死逻辑删掉（2026-12-12 实测，
    //   u_load 只剩 50 个 FF，自热完全消失）。
    //------------------------------------------------------------------
    reg  [15:0] act_d;
    reg         load_run;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            act_d    <= 16'd0;
            load_run <= 1'b0;
        end else if (sample_valid) begin
            act_d    <= act_cnt;
            load_run <= (act_cnt != act_d);   // 这 100 ms 内有没有翻转
        end
    end

    //------------------------------------------------------------------
    // 采样缓冲（赛题内容-1「带时间戳写入采样缓冲」）
    //   写入：每条正常遥测帧真正被 frame_pack 接收的那一拍写一条，
    //         字段与帧同源，回放出来的东西能和当时的帧逐字段对上。
    //   回放：D 命令 → cmd_proc 打一拍 dump_req → 这里按"最旧→最新"发 32 帧。
    //   回放期间屏蔽正常帧（dump_active），否则两路帧会交错。
    //------------------------------------------------------------------
    wire               dump_send, dump_active, dump_done;
    wire        [31:0] d_ts;
    wire signed [15:0] d_tj, d_text;
    wire        [15:0] d_rh;
    wire        [2:0]  d_gear;
    wire        [5:0]  dump_cnt;

    wire frame_norm_send = send_d[2] & ~cmd_busy;
    wire fifo_wr         = frame_norm_send & ~fb_busy & ~dump_active;
    wire frame_send_eff  = dump_active ? dump_send : frame_norm_send;

    sample_fifo u_sfifo (
        .clk         (clk_sys),
        .rst_n       (rst_sys_n),
        .wr_en       (fifo_wr),
        .wr_ts       (ts_ms),
        .wr_tj       (tj_filt),
        .wr_text     (text_filt),
        .wr_rh       (rh_s),
        .wr_gear     (gear),
        .dump_req    (cmd_dump_req),
        .frame_busy  (fb_busy),
        .cmd_busy    (cmd_busy),
        .dump_send   (dump_send),
        .dump_active (dump_active),
        .dump_done   (dump_done),
        .rd_ts       (d_ts),
        .rd_tj       (d_tj),
        .rd_text     (d_text),
        .rd_rh       (d_rh),
        .rd_gear     (d_gear),
        .dump_cnt    (dump_cnt)
    );

    // 命令回复优先占用 UART（人敲命令的频率远低于 10 Hz 遥测）
    //
    // 仲裁要用 busy | tx_start：cmd_proc 在同一拍同时把 busy 和 tx_start 置 1，
    // 只判寄存后的 busy 会漏掉回复的第一个字节（上板实测回复变短/乱码）。
    wire cmd_sel = cmd_busy | cmd_tx_start;
    assign tx_start = cmd_sel ? cmd_tx_start : fb_tx_start;
    assign tx_data  = cmd_sel ? cmd_tx_data  : fb_tx_data;

    //------------------------------------------------------------------
    // 命令通道（ASCII，115200）：标定、改 Kp/Ki、清报警、读状态
    //------------------------------------------------------------------
    wire        rx_valid_cmd;
    wire [7:0]  rx_data_cmd;
    wire        rx_err_cmd;
    wire [15:0] cmd_n_cmd, cmd_n_err, cmd_n_cal;

    uart_rx #(.DIV(`UART_DIV)) u_uart_rx (
        .clk       (clk_sys),
        .rst_n     (rst_sys_n),
        .rx        (uart_rx),
        .data      (rx_data_cmd),
        .valid     (rx_valid_cmd),
        .frame_err (rx_err_cmd)
    );

    cmd_proc u_cmd (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .rx_valid (rx_valid_cmd),
        .rx_byte  (rx_data_cmd),
        .tx_busy  (tx_busy | fb_busy),
        .tx_start (cmd_tx_start),
        .tx_data  (cmd_tx_data),
        .busy     (cmd_busy),
        .dump_req (cmd_dump_req),
        .wr_en    (cmd_wr_en),
        .wr_addr  (cmd_wr_addr),
        .wr_data  (cmd_wr_data),
        .tj_f     (tj_filt),
        .setpoint (setpoint),
        .tset_ext (setpoint_ext),
        .duty     (duty),
        .duty_heat(duty_heat_final),
        .gear     (gear),
        .state    (state),
        .tj_raw   (tj_s),
        .text_f   (text_filt),
        .cal_a    (cal_a),
        .cal_b    (cal_b),
        .switch_max  (switch_max_us),
        .ext_err_cnt (ext_err_cnt),
        .ext_crc_cnt (ext_crc_cnt),
        .n_cmd    (cmd_n_cmd),
        .n_err    (cmd_n_err),
        .n_cal    (cmd_n_cal)
    );


    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            send_d <= 3'd0;
            seq    <= 16'd0;
        end else begin
            send_d <= {send_d[1:0], sample_valid};
            // 回放帧也要占序号，否则主机看到 32 条同 seq 会判成"重复帧"
            if (dump_active ? dump_send : send_d[2]) seq <= seq + 16'd1;
        end
    end

    frame_pack u_frame (
        .clk      (clk_sys),
        .rst_n    (rst_sys_n),
        .send     (frame_send_eff),             // 命令回复期间丢弃这一帧，避免字节交织
        .seq_in   (seq),
        .ts_in    (dump_active ? d_ts   : ts_ms),
        .tj_in    (dump_active ? d_tj   : tj_filt),
        .text_in  (dump_active ? d_text : text_filt),
        .rh_in    (dump_active ? d_rh   : rh_s),
        .tset_in  (setpoint),
        .tset_ext_in (setpoint_ext),            // 环境温度设定值（byte28-29）
        .duty_in  (duty),
        .duty_heat_in(duty_heat_final),         // 加热占空比（byte20/21 高位）
        .gear_in  (dump_active ? d_gear : gear),
        .state_in (state),
        .f_in     (f_meas),
        .p_in     (p_est),
        .age_in   (ext_age[7:0]),
        // bit7 = 自热负载正在翻转（负载是否真的在跑，一眼可见）
        .flags_in ({load_run, 5'd0, drp_err, alarm}),  // bit2(堵转) 已随 TACH 删除，恒 0
        .tx_start (fb_tx_start),
        .tx_data  (fb_tx_data),
        .tx_busy  (tx_busy | cmd_busy),
        .busy     (fb_busy)
    );

    uart_tx #(.DIV(`UART_DIV)) u_uart (
        .clk   (clk_sys),
        .rst_n (rst_sys_n),
        .start (tx_start),
        .data  (tx_data),
        .busy  (tx_busy),
        .tx    (uart_tx)
    );

    //------------------------------------------------------------------
    // 显示
    //   btn[3]（板上 V1）按一下翻一页：0=结温 Tj、1=设定值、2=PWM 占空比、3=外部温度
    //   sw[4]=1 仍显示自检图案 "1.234"
    //
    //   翻页键做 20 ms 去抖 + "必须先见到松开状态才允许翻页"：
    //   上电/重载比特流时 V1 若因按键电容或悬空被读成低电平，
    //   旧写法会当成一次按键把页翻走，默认页就不是结温了（上板遇到过）。
    //------------------------------------------------------------------
    reg [2:0]  pg_sync;
    reg        pg_stable, pg_prev, pg_armed;
    reg [20:0] pg_cnt;                                       // 21 位：20 ms @100 MHz = 2 000 000
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            pg_sync   <= 3'b000;                             // 初值按"低"算，
            pg_stable <= 1'b0;                               // 必须先看到松开（高）
            pg_prev   <= 1'b0;                               // 才 pg_armed=1
            pg_armed  <= 1'b0;
            pg_cnt    <= 21'd0;
        end else begin
            pg_sync <= {pg_sync[1:0], btn[3]};
            if (pg_sync[2] == pg_stable) begin
                pg_cnt <= 21'd0;
            end else if (pg_cnt >= 21'd2_000_000) begin      // 20 ms @100 MHz
                pg_stable <= pg_sync[2];
                pg_cnt    <= 21'd0;
            end else begin
                pg_cnt <= pg_cnt + 21'd1;
            end
            pg_prev <= pg_stable;
            if (pg_stable) pg_armed <= 1'b1;                 // 松开过一次才允许翻页
        end
    end
    wire pg_press = pg_armed & pg_prev & ~pg_stable;         // 按下沿

    reg [1:0] disp_page;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n)                 disp_page <= 2'd0;   // 默认第 1 页
        else if (pg_press)              disp_page <= (disp_page == 2'd2) ? 2'd0 : disp_page + 2'd1;
    end

    //------------------------------------------------------------------
    // 8 位数码管：左 4 位 = 结温/设定值/风扇占空比，右 4 位 = 传感器温度/设定值/加热占空比
    //   第 1 页：实测结温 | 实测环境温度
    //   第 2 页：结温设定值 | 环境温度设定值
    //   第 3 页：风扇 PWM 占空比 | 加热 PWM 占空比
    //
    // 拆位全部用扩位中间量（踩过的坑：16 位上下文截断 → 51.2 ℃ 归零 / 占空比 A~F）
    //------------------------------------------------------------------
    // 温度 Q8.8 → 4 位 BCD（左1 空白、左2 十位、左3 个位、左4 小数），小数点放位 2
    function [15:0] to_tdisp(input signed [15:0] q);
        reg [15:0] a, t10, d10, t100, e0, e1;
        reg [33:0] m;
        begin
            a   = q[15] ? (~q + 16'd1) : q;
            m   = a * 21'd5;            // 21 位中间量
            t10 = m[19:7];              // 0.1 ℃
            m   = t10 * 11'd205;  d10  = m[26:11];
            m   = t10 * 18'd2622; t100 = m[33:18];
            e0  = t10 - d10  * 16'd10;
            e1  = d10 - t100 * 16'd10;
            to_tdisp = { e0[3:0], e1[3:0], t100[3:0], 4'hF };
        end
    endfunction

    // 占空比 0…1000 → 4 位 BCD（左1 千位、左2 百位、左3 十位、左4 个位），无小数点
    function [15:0] to_ddisp(input [10:0] d);
        reg [15:0] r, h, t, t10, o10;
        reg [3:0]  k;
        reg [21:0] m;
        begin
            k  = (d >= 11'd1000) ? 4'd1 : 4'd0;
            r  = {5'd0, d} - (k ? 16'd1000 : 16'd0);
            m  = r * 18'd2622; h   = m[21:18];
            m  = r * 11'd205;  t   = m[21:11];
            t10 = t - h * 16'd10;
            o10 = r - t * 16'd10;
            to_ddisp = { o10[3:0], t10[3:0], h[3:0], k };
        end
    endfunction

    wire [15:0] dig_l, dig_r;       // 左/右 4 位的 BCD
    wire [3:0]  dp_l, dp_r;

    assign dig_l = sw[4] ? 16'h4321 :
                   (disp_page == 2'd0) ? to_tdisp(tj_cal)      :
                   (disp_page == 2'd1) ? to_tdisp(setpoint)    :
                                         to_ddisp(duty);
    assign dig_r = sw[4] ? 16'h4321 :
                   (disp_page == 2'd0) ? to_tdisp(text_cal)    :
                   (disp_page == 2'd1) ? to_tdisp(setpoint_ext):
    to_ddisp(duty_heat_final);
    assign dp_l  = sw[4] ? 4'b0001 : ((disp_page == 2'd2) ? 4'b0000 : 4'b0100);
    assign dp_r  = sw[4] ? 4'b0001 : ((disp_page == 2'd2) ? 4'b0000 : 4'b0100);

    wire [3:0] an_lo, an_hi;

    seg7_scan #(.DIV(100000)) u_seg_lo (
        .clk   (clk_sys),
        .rst_n (rst_sys_n),
        .digits(dig_l),
        .dp    (dp_l),
        .seg   (seg),
        .an4   (an_lo)
    );

    seg7_scan #(.DIV(100000)) u_seg_hi (
        .clk   (clk_sys),
        .rst_n (rst_sys_n),
        .digits(dig_r),
        .dp    (dp_r),
        .seg   (seg2),
        .an4   (an_hi)
    );

    // an[3:0] = 第 0 组（左 4 位），an[7:4] = 第 1 组（右 4 位）
    assign an = {an_hi, an_lo};

    reg [23:0] heart;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) heart <= 24'd0;
        else            heart <= heart + 24'd1;
    end

    //------------------------------------------------------------------
    // LED 语义（state 编码：0=NORMAL 1=WARN 2=HOT 3=CRIT）
    //   led[0]  任意告警（WARN 起亮）
    //   led[1]  HOT 及以上
    //   led[2]  CRIT 及以上（只有 state==3 亮）
    //   led[3]  MMCM 未锁定（正常应灭）
    //   led[6:4] 当前档位（二进制 000~100）
    //   led[7]  风扇堵转/断线（无风扇时常亮；虚拟热台模式下应灭）
    //   led[15:8] 心跳
    // 仿真证据（.work/tb_sup_led.sv）：NORMAL 000 → WARN 100 → HOT 110 → CRIT 111
    //   → 降温+clr 回 000；supervisor 的 alarm 只在 CRIT 锁存，仍在遥测 flags bit0。
    //------------------------------------------------------------------
    assign led[0]    = (state != 2'd0);   // 任意告警：WARN/HOT/CRIT 都亮
    assign led[1]    = (state >= 2'd2);
    assign led[2]    = (state == 2'd3);
    assign led[3]    = ~locked;
    assign led[6:4]  = gear;              // 档位（3 bit）；led[7] 单独给风扇故障
    assign led[7]    = ext_sat;           // 加热输出饱和指示（原 TACH 堵转灯已删）
    // led[15] = 自热负载活动指示：物理引脚锚点。
    // 只挂遥测 flags 时，综合器仍把整块负载删掉（2026-12-12 实测，
    // u_load 只剩 146 个 FF / 应为 2048）。接引脚后这条通路无法被优化掉。
    assign led[15]   = act_cnt[15];       // 负载在跑就会慢速闪烁
    assign led[14:8] = heart[23:17];

    //------------------------------------------------------------------
    // 端到端延迟打点（2026-12-12 夜，v2）
    //   v1 曾把 sample_valid 放到 A15（J5-3），但 A15 是 XADC 的 AD10P 模拟输入对
    //   引脚，板上实测**无输出**（两次互换探头都是恒 0，B17 同接法正常）。
    //   改为全部从 B17（J5-2）输出，用脉宽区分：
    //     平时高；40 µs 低脉冲 = sample_valid（采样时刻）
    //               20 µs 低脉冲 = tx_start（帧字节起始，每帧 32 个）
    //   clk_sys = 100 MHz → 4000 拍 = 40 µs，2000 拍 = 20 µs。
    //------------------------------------------------------------------
    reg [12:0] dbg_sv_cnt, dbg_tx_cnt;
    always @(posedge clk_sys or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            dbg_sv_cnt <= 13'd0;
            dbg_tx_cnt <= 13'd0;
        end else begin
            dbg_sv_cnt <= sample_valid ? 13'd4000 :
                          (dbg_sv_cnt != 13'd0 ? dbg_sv_cnt - 13'd1 : 13'd0);
            dbg_tx_cnt <= tx_start     ? 13'd2000 :
                          (dbg_tx_cnt != 13'd0 ? dbg_tx_cnt - 13'd1 : 13'd0);
        end
    end
    wire dbg_sv_p = sample_valid | (dbg_sv_cnt != 13'd0);
    wire dbg_tx_p = tx_start     | (dbg_tx_cnt != 13'd0);
    assign dbg_tx = ~(dbg_sv_p | dbg_tx_p);

endmodule
