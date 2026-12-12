`timescale 1ns/1ps
//======================================================================
// sample_fifo.v —— 32 深环形采样缓冲 + 回放
//   赛题内容-1 要求"带时间戳写入采样缓冲"，本模块就是那个缓冲。
//
//   写入：每 100 ms 一条，字段与遥测帧同源（ts / Tj / 外部温度 / 湿度 / 档位）
//   回放：dump_req 单拍脉冲 → 把缓冲里 32 条按"最旧 → 最新"依次交给
//         frame_pack，每次只发一帧，等 frame_busy 落下再发下一条。
//
//   为什么用环形而不是普通 FIFO：需求是"最近 32 次采样"，写满后应当覆盖
//   最旧的那条，而不是等主机来读、否则 100 ms 一条很快就会堵住采集通路。
//
//   回放出来的帧仍是标准 32 B 遥测帧（FRAME_TYPE_SAMPLE），上位机不需要
//   新解析器；缺点是没有专门的回放标志，只能靠"ts 不再递增"识别。
//======================================================================
`include "ego1_thermal_pkg.vh"

module sample_fifo (
    input  wire               clk,
    input  wire               rst_n,

    // 写入（与 frame_pack 收到的同一条采样）
    input  wire               wr_en,
    input  wire        [31:0] wr_ts,
    input  wire signed [15:0] wr_tj,
    input  wire signed [15:0] wr_text,
    input  wire        [15:0] wr_rh,
    input  wire        [2:0]  wr_gear,

    // 回放
    input  wire               dump_req,      // 单拍脉冲：开始回放
    input  wire               frame_busy,    // frame_pack.busy
    input  wire               cmd_busy,      // cmd_proc.busy（回包期间不要插帧，否则互等）
    output reg                dump_send,     // 单拍：请 frame_pack 发一帧
    output reg                dump_active,   // 回放进行中（顶层据此屏蔽正常帧）
    output reg                dump_done,     // 单拍：回放结束
    output reg         [31:0] rd_ts,
    output reg  signed [15:0] rd_tj,
    output reg  signed [15:0] rd_text,
    output reg         [15:0] rd_rh,
    output reg         [2:0]  rd_gear,
    output reg         [5:0]  dump_cnt      // 已回放帧数（0…32），供 ? 行/调试
);

    //------------------------------------------------------------------
    // 存储：32 × {ts, tj, text, rh, gear} = 32 × 83 bit
    //   综合成分布式 RAM（32 深太小，块 RAM 反而不划算）
    //------------------------------------------------------------------
    reg [82:0] mem [0:31];
    reg [4:0]  wr_ptr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) wr_ptr <= 5'd0;
        else if (wr_en) wr_ptr <= wr_ptr + 5'd1;
    end

    always @(posedge clk) begin
        if (wr_en) mem[wr_ptr] <= {wr_ts, wr_tj, wr_text, wr_rh, wr_gear};
    end

    //------------------------------------------------------------------
    // 回放状态机
    //------------------------------------------------------------------
    localparam [2:0] S_IDLE3 = 3'd0, S_LOAD3 = 3'd1, S_SEND3 = 3'd2,
                     S_RISE3 = 3'd3,   // 等 frame_pack 拉 busy
                     S_FALL3 = 3'd4;   // 等这一帧发完

    reg [2:0]  st;
    reg [4:0]  base;      // 回放起点 = 当前写指针（最旧那条）
    reg [4:0]  idx;       // 0…31
    reg [3:0]  wcnt;      // 等 busy 上升的兜底计数

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st          <= S_IDLE3;
            base        <= 5'd0;
            idx         <= 5'd0;
            wcnt        <= 4'd0;
            dump_send   <= 1'b0;
            dump_active <= 1'b0;
            dump_done   <= 1'b0;
            dump_cnt    <= 6'd0;
            rd_ts       <= 32'd0;
            rd_tj       <= 16'sd0;
            rd_text     <= 16'sd0;
            rd_rh       <= 16'd0;
            rd_gear     <= 3'd0;
        end else begin
            dump_send <= 1'b0;
            dump_done <= 1'b0;

            case (st)
                S_IDLE3: begin
                    dump_active <= 1'b0;
                    if (dump_req) begin
                        base        <= wr_ptr;      // 最旧的一条
                        idx         <= 5'd0;
                        dump_cnt    <= 6'd0;
                        dump_active <= 1'b1;
                        st          <= S_LOAD3;
                    end
                end

                // 取一条出来（读 + 打拍，避免把 RAM 读接到组合通路）
                S_LOAD3: begin
                    {rd_ts, rd_tj, rd_text, rd_rh, rd_gear} <= mem[(base + idx) & 5'h1F];
                    st <= S_SEND3;
                end

                // 等总线空出来再发，避免与上一条/正常帧/命令回包撞车
                S_SEND3: begin
                    if (!frame_busy && !cmd_busy) begin
                        dump_send <= 1'b1;
                        wcnt      <= 4'd0;
                        st        <= S_RISE3;
                    end
                end

                // frame_pack 要到 send 的下一拍才拉 busy，等它起来（4 拍兜底）
                S_RISE3: begin
                    if (frame_busy) st <= S_FALL3;
                    // 没等到 busy 说明这一帧没被接收（比如正好撞上命令），回去重发，
                    // 不能算作"已回放"——否则会悄悄少一条采样
                    else if (wcnt == 4'd4) st <= S_SEND3;
                    else wcnt <= wcnt + 4'd1;
                end

                S_FALL3: begin
                    if (!frame_busy) begin
                        dump_cnt <= dump_cnt + 6'd1;
                        if (idx == 5'd31) begin
                            dump_active <= 1'b0;
                            dump_done   <= 1'b1;
                            st          <= S_IDLE3;
                        end else begin
                            idx <= idx + 5'd1;
                            st  <= S_LOAD3;
                        end
                    end
                end

                default: st <= S_IDLE3;
            endcase
        end
    end

endmodule
