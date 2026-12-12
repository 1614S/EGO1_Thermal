`timescale 1ns/1ps
//======================================================================
// tb_sample_fifo.sv —— 采样缓冲（32 深环形）+ 回放顺序自检
//   赛题内容-1 要求"带时间戳写入采样缓冲"。这里只证两件事：
//     1. 写 40 条后，缓冲里留下的是**最近 32 条**；
//     2. 回放顺序是**最旧 → 最新**，且每条字段与写入逐条一致。
//   不证：上位机解析（那是 tb_frame / check_frame_compat 的事）。
//======================================================================
`include "tb_common.svh"

module tb_sample_fifo;
    reg        clk = 0, rst_n = 0;
    reg        wr_en = 0;
    reg [31:0] wr_ts;
    reg signed [15:0] wr_tj, wr_text;
    reg [15:0] wr_rh;
    reg [2:0]  wr_gear;

    reg        dump_req = 0;
    reg        cmd_busy = 0;
    wire       dump_send, dump_active, dump_done;
    wire [31:0] rd_ts;
    wire signed [15:0] rd_tj, rd_text;
    wire [15:0] rd_rh;
    wire [2:0]  rd_gear;
    wire [5:0]  dump_cnt;

    // frame_pack 忙模型：收到 send 后忙 3 拍（真实帧 2.8 ms，这里只证握手不死锁）
    reg        frame_busy = 0;
    reg [2:0]  busy_cnt = 3'd0;

    always #5 clk = ~clk;

    always @(posedge clk) begin
        if (dump_send) begin
            busy_cnt   <= 3'd3;
            frame_busy <= 1'b1;
        end else if (busy_cnt != 3'd0) begin
            busy_cnt <= busy_cnt - 3'd1;
            if (busy_cnt == 3'd1) frame_busy <= 1'b0;
        end
    end

    sample_fifo u (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_ts(wr_ts), .wr_tj(wr_tj), .wr_text(wr_text),
        .wr_rh(wr_rh), .wr_gear(wr_gear),
        .dump_req(dump_req), .frame_busy(frame_busy),
        .cmd_busy(cmd_busy),
        .dump_send(dump_send), .dump_active(dump_active), .dump_done(dump_done),
        .rd_ts(rd_ts), .rd_tj(rd_tj), .rd_text(rd_text), .rd_rh(rd_rh),
        .rd_gear(rd_gear), .dump_cnt(dump_cnt)
    );

    // 抓回放出来的帧
    integer n = 0;
    reg [31:0] got_ts [0:31];
    reg signed [15:0] got_tj [0:31];
    reg [15:0] got_rh [0:31];
    reg [2:0]  got_gear [0:31];
    always @(posedge clk) begin
        if (dump_send) begin
            if (n < 32) begin
                got_ts[n]   = rd_ts;
                got_tj[n]   = rd_tj;
                got_rh[n]   = rd_rh;
                got_gear[n] = rd_gear;
            end
            n = n + 1;
        end
    end

    integer i, bad;
    initial begin
        `INIT_TB
        $display("---- tb_sample_fifo ----");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 写 40 条：ts=i，tj=1000+i，rh=14000+i，gear=i%5
        for (i = 0; i < 40; i = i + 1) begin
            @(posedge clk);
            wr_en   <= 1'b1;
            wr_ts   <= i;
            wr_tj   <= 16'sd1000 + i;
            wr_text <= 16'sd6400;
            wr_rh   <= 16'd14000 + i;
            wr_gear <= i % 5;
        end
        @(posedge clk);
        wr_en <= 1'b0;

        // 触发回放
        @(posedge clk);
        dump_req <= 1'b1;
        @(posedge clk);
        dump_req <= 1'b0;

        // 回放中途让命令通道占住 UART（模拟 D 的 OK 回包/新命令插进来）：
        // 回放必须让路，且一条都不能丢
        repeat (30) @(posedge clk);
        cmd_busy <= 1'b1;
        repeat (40) @(posedge clk);
        cmd_busy <= 1'b0;

        // 等 32 帧回放完（每帧 4 拍，留足余量）
        repeat (400) @(posedge clk);

        `CHK(n == 32, "回放帧数应为 32")
        `CHK(dump_cnt == 6'd32, "dump_cnt 应为 32")
        `CHK(dump_done == 1'b0, "回放完成后 dump_done 应回到 0（单拍脉冲）")

        // 最近 32 条 = ts 8..39，顺序必须是最旧→最新
        bad = 0;
        for (i = 0; i < 32; i = i + 1) begin
            if (got_ts[i] !== (i + 8)) begin
                bad = bad + 1;
                if (bad <= 3) $display("  [FAIL] 第 %0d 条 ts=%0d，应为 %0d", i, got_ts[i], i + 8);
            end
            if (got_tj[i] !== (16'sd1000 + i + 8)) begin
                bad = bad + 1;
                if (bad <= 3) $display("  [FAIL] 第 %0d 条 tj=%0d，应为 %0d", i, got_tj[i], 1000 + i + 8);
            end
            if (got_rh[i] !== (16'd14000 + i + 8)) bad = bad + 1;
            if (got_gear[i] !== ((i + 8) % 5)) bad = bad + 1;
        end
        `CHK(bad == 0, "回放数据必须与写入逐条一致（顺序：最旧→最新）")

        $display("  回放 %0d 条：ts %0d…%0d，首条 tj=%0d",
                 n, got_ts[0], got_ts[31], got_tj[0]);
        `DONE("tb_sample_fifo")
    end
endmodule
