`default_nettype none
`timescale 1ps / 1ps

module tb_socket_v2_mem_arb;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #2500 clk = ~clk;

    reg  [1:0]    req_valid = 2'b00;
    reg  [1:0]    req_we    = 2'b00;
    reg  [49:0]   req_addr  = 50'd0;
    reg  [1023:0] req_wdata = 1024'd0;
    wire [1:0]    req_ready;
    wire [1:0]    wr_done;
    wire [1:0]    rd_valid;
    wire [1023:0] rd_data;
    reg  [1:0]    rd_ready  = 2'b11;

    wire         ds_req_valid, ds_req_we;
    wire [24:0]  ds_req_addr;
    wire [511:0] ds_req_wdata;
    reg          ds_req_ready = 1'b1;
    reg          ds_wr_done   = 1'b0;
    reg          ds_rd_valid  = 1'b0;
    reg  [511:0] ds_rd_data   = 512'd0;
    wire         ds_rd_ready;

    socket_v2_mem_arb #(.N_MASTERS(2), .ID_W(1), .FIFO_LOG2(5)) dut (
        .clk(clk), .rst_n(rst_n),
        .i_req_valid(req_valid), .i_req_we(req_we), .i_req_addr(req_addr), .i_req_wdata(req_wdata),
        .o_req_ready(req_ready), .o_wr_done(wr_done), .o_rd_valid(rd_valid), .o_rd_data(rd_data), .i_rd_ready(rd_ready),
        .o_ds_req_valid(ds_req_valid), .o_ds_req_we(ds_req_we), .o_ds_req_addr(ds_req_addr), .o_ds_req_wdata(ds_req_wdata),
        .i_ds_req_ready(ds_req_ready), .i_ds_wr_done(ds_wr_done), .i_ds_rd_valid(ds_rd_valid), .i_ds_rd_data(ds_rd_data), .o_ds_rd_ready(ds_rd_ready)
    );

    // Simple in-order backing store + delayed response queues
    reg [511:0] mem [0:255];
    reg [24:0]  rd_q [0:63];
    integer rd_wp = 0, rd_rp = 0, rd_cnt = 0;
    reg [24:0]  wr_q [0:63];
    integer wr_wp = 0, wr_rp = 0, wr_cnt = 0;
    reg         hold_rd_ret = 1'b0;

    integer m0_sent_r = 0, m1_sent_r = 0, m0_got_r = 0, m1_got_r = 0;
    integer m0_sent_w = 0, m1_sent_w = 0, m0_got_w = 0, m1_got_w = 0;
    integer cyc = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            cyc <= cyc + 1;
            ds_wr_done <= 1'b0;
            // Random backpressure on downstream req_ready and master rd_ready
            ds_req_ready <= ((cyc % 5) != 2);
            rd_ready[0]  <= ((cyc % 3) != 0);
            rd_ready[1]  <= ((cyc % 4) != 1);

            if (ds_req_valid && ds_req_ready) begin
                if (ds_req_we) begin
                    mem[ds_req_addr[7:0]] <= ds_req_wdata;
                    wr_q[wr_wp[5:0]] <= ds_req_addr;
                    wr_wp <= wr_wp + 1;
                    wr_cnt <= wr_cnt + 1;
                end else begin
                    rd_q[rd_wp[5:0]] <= ds_req_addr;
                    rd_wp <= rd_wp + 1;
                    rd_cnt <= rd_cnt + 1;
                end
            end

            // Return write done every other cycle
            if (wr_cnt > 0 && ((cyc % 2) == 0)) begin
                ds_wr_done <= 1'b1;
                wr_rp <= wr_rp + 1;
                wr_cnt <= wr_cnt - 1;
                if (ds_req_valid && ds_req_ready && ds_req_we)
                    wr_cnt <= wr_cnt;
            end else if (ds_req_valid && ds_req_ready && ds_req_we) begin
                wr_cnt <= wr_cnt + 1;
            end

            // Read valid (held when hold_rd_ret=1 to test FIFO-full stall)
            if (ds_rd_valid && ds_rd_ready) begin
                ds_rd_valid <= 1'b0;
            end
            if ((!ds_rd_valid || ds_rd_ready) && !hold_rd_ret && rd_cnt > 0) begin
                ds_rd_valid <= 1'b1;
                ds_rd_data  <= mem[rd_q[rd_rp[5:0]][7:0]];
                rd_rp <= rd_rp + 1;
                if (ds_req_valid && ds_req_ready && !ds_req_we)
                    rd_cnt <= rd_cnt;
                else
                    rd_cnt <= rd_cnt - 1;
            end else if (ds_req_valid && ds_req_ready && !ds_req_we) begin
                rd_cnt <= rd_cnt + 1;
            end
        end
    end

    // Track completions & check exact data order
    always @(posedge clk) begin
        if (rst_n) begin
            if (wr_done[0]) m0_got_w <= m0_got_w + 1;
            if (wr_done[1]) m1_got_w <= m1_got_w + 1;
            if (rd_valid[0] && rd_ready[0]) begin
                if (rd_data[511:0] !== {16{32'hA000_0000 | m0_got_r[31:0]}}) begin
                    $display("FAIL m0 rd idx=%0d got=0x%08h", m0_got_r, rd_data[31:0]);
                    $fatal(1);
                end
                m0_got_r <= m0_got_r + 1;
            end
            if (rd_valid[1] && rd_ready[1]) begin
                if (rd_data[1023:512] !== {16{32'hB100_0000 | m1_got_r[31:0]}}) begin
                    $display("FAIL m1 rd idx=%0d got=0x%08h", m1_got_r, rd_data[543:512]);
                    $fatal(1);
                end
                m1_got_r <= m1_got_r + 1;
            end
        end
    end

    integer i, guard;
    initial begin
        for (i = 0; i < 64; i = i + 1) begin
            mem[i]      = {16{32'hA000_0000 | i[31:0]}};
            mem[64 + i] = {16{32'hB100_0000 | i[31:0]}};
        end
        repeat (8) @(posedge clk);
        rst_n = 1'b1;

        // Phase 1: Simultaneous interleaved reads + writes (48 each per master)
        guard = 0;
        while (m0_sent_r < 48 || m1_sent_r < 48 || m0_sent_w < 16 || m1_sent_w < 16) begin
            @(negedge clk);
            if (m0_sent_r < 48 && ((m0_sent_r < 32) || (m0_sent_w >= 16))) begin
                req_valid[0] = 1'b1; req_we[0] = 1'b0; req_addr[24:0] = m0_sent_r[24:0];
            end else if (m0_sent_w < 16) begin
                req_valid[0] = 1'b1; req_we[0] = 1'b1; req_addr[24:0] = 25'd128 + m0_sent_w[24:0];
                req_wdata[511:0] = {16{32'hC000_0000 | m0_sent_w[31:0]}};
            end else begin
                req_valid[0] = 1'b0;
            end
            if (m1_sent_r < 48 && ((m1_sent_r % 2 == 0) || (m1_sent_w >= 16))) begin
                req_valid[1] = 1'b1; req_we[1] = 1'b0; req_addr[49:25] = 25'd64 + m1_sent_r[24:0];
            end else if (m1_sent_w < 16) begin
                req_valid[1] = 1'b1; req_we[1] = 1'b1; req_addr[49:25] = 25'd192 + m1_sent_w[24:0];
                req_wdata[1023:512] = {16{32'hD100_0000 | m1_sent_w[31:0]}};
            end else begin
                req_valid[1] = 1'b0;
            end
            // Test FIFO-full backpressure while reads 10..42 are pushed
            hold_rd_ret = (m0_sent_r >= 4 && m0_sent_r < 24 && m0_got_r < 4);
            @(posedge clk);
            if (req_valid[0] && req_ready[0]) begin
                if (req_we[0]) m0_sent_w = m0_sent_w + 1; else m0_sent_r = m0_sent_r + 1;
            end
            if (req_valid[1] && req_ready[1]) begin
                if (req_we[1]) m1_sent_w = m1_sent_w + 1; else m1_sent_r = m1_sent_r + 1;
            end
            guard = guard + 1;
            if (guard > 4000) begin $display("FAIL arb timeout send"); $fatal(1); end
        end
        req_valid = 2'b00;
        hold_rd_ret = 1'b0;

        guard = 0;
        while (m0_got_r < 48 || m1_got_r < 48 || m0_got_w < 16 || m1_got_w < 16) begin
            @(posedge clk);
            guard = guard + 1;
            if (guard > 2000) begin
                $display("FAIL drain m0_r=%0d m1_r=%0d m0_w=%0d m1_w=%0d", m0_got_r, m1_got_r, m0_got_w, m1_got_w);
                $fatal(1);
            end
        end

        // Check written backing data landed properly
        for (i = 0; i < 16; i = i + 1) begin
            if (mem[128 + i] !== {16{32'hC000_0000 | i[31:0]}}) $fatal(1);
            if (mem[192 + i] !== {16{32'hD100_0000 | i[31:0]}}) $fatal(1);
        end
        $display("PASS tb_socket_v2_mem_arb (2-master rr, rd=%0d+%0d wr=%0d+%0d, fifo_full_stall=OK, cyc=%0d)",
                 m0_got_r, m1_got_r, m0_got_w, m1_got_w, cyc);
        $finish;
    end
endmodule
`default_nettype wire
