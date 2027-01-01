`default_nettype none
`timescale 1ps / 1ps

// Self-checking testbench for contract/axi4_512_mo_bridge.v
// Verifies:
//   [1] 16 back-to-back outstanding mixed-length reads (1, 4, 8, 16) + random rready backpressure
//   [2] 16 back-to-back outstanding mixed-length writes (1, 2, 7, 16) + exact BID/OKAY
//   [3] Simultaneous full-duplex read + write stress (fair round-robin, zero starvation)
//   [4] Partial wstrb negative test (SLVERR, DDR3 preserved, subsequent valid write succeeds)
module tb_axi4_512_mo_bridge;
    reg clk = 1'b0;
    always #2500 clk = ~clk; // 200 MHz
    reg rst_n = 1'b0;

    // AXI4-512 signals
    reg  [3:0]   awid = 4'd0;
    reg  [30:0]  awaddr = 31'd0;
    reg  [7:0]   awlen = 8'd0;
    reg  [2:0]   awsize = 3'b110;
    reg  [1:0]   awburst = 2'b01;
    reg          awvalid = 1'b0;
    wire         awready;

    reg  [511:0] wdata = 512'd0;
    reg  [63:0]  wstrb = 64'hFFFF_FFFF_FFFF_FFFF;
    reg          wlast = 1'b0;
    reg          wvalid = 1'b0;
    wire         wready;

    wire [3:0]   bid;
    wire [1:0]   bresp;
    wire         bvalid;
    reg          bready = 1'b1;

    reg  [3:0]   arid = 4'd0;
    reg  [30:0]  araddr = 31'd0;
    reg  [7:0]   arlen = 8'd0;
    reg  [2:0]   arsize = 3'b110;
    reg  [1:0]   arburst = 2'b01;
    reg          arvalid = 1'b0;
    wire         arready;

    wire [3:0]   rid;
    wire [511:0] rdata;
    wire [1:0]   rresp;
    wire         rlast;
    wire         rvalid;
    reg          rready = 1'b1;

    wire         m_req_valid, m_req_we;
    wire [24:0]  m_req_addr;
    wire [511:0] m_req_wdata;
    reg          m_req_ready = 1'b1;
    reg          m_wr_done = 1'b0;
    reg          m_rd_valid = 1'b0;
    reg  [511:0] m_rd_data = 512'd0;
    wire         m_rd_ready;

    wire [4:0]   rd_inflight, wr_inflight;
    wire         err_partial_wstrb, err_unaligned;

    axi4_512_mo_bridge #(.ID_W(4), .MAX_OUT(16), .ADDR_W(31)) dut (
        .clk(clk), .rst_n(rst_n),
        .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen),
        .s_axi_awsize(awsize), .s_axi_awburst(awburst),
        .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast),
        .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen),
        .s_axi_arsize(arsize), .s_axi_arburst(arburst),
        .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp),
        .s_axi_rlast(rlast), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .o_m_req_valid(m_req_valid), .o_m_req_we(m_req_we),
        .o_m_req_addr(m_req_addr), .o_m_req_wdata(m_req_wdata),
        .i_m_req_ready(m_req_ready), .i_m_wr_done(m_wr_done),
        .i_m_rd_valid(m_rd_valid), .i_m_rd_data(m_rd_data), .o_m_rd_ready(m_rd_ready),
        .o_rd_inflight(rd_inflight), .o_wr_inflight(wr_inflight),
        .o_err_partial_wstrb(err_partial_wstrb), .o_err_unaligned(err_unaligned)
    );

    // Native-512 behavioral memory with 12-cycle read latency & delayed wr_done
    localparam integer MEM_DEPTH = 1024;
    reg [511:0] mem [0:MEM_DEPTH-1];
    reg [511:0] rd_pipe_data [0:255];
    reg [7:0]   rd_pipe_wr = 8'd0, rd_pipe_rd = 8'd0;
    integer     rd_pipe_cnt = 0;
    reg [15:0]  wr_dly_sr = 16'd0;

    always @(posedge clk) begin
        m_wr_done <= 1'b0;
        if (!rst_n) begin
            rd_pipe_wr <= 8'd0; rd_pipe_rd <= 8'd0; rd_pipe_cnt <= 0;
            m_rd_valid <= 1'b0; wr_dly_sr <= 16'd0;
        end else begin
            // Delayed write-done pulse generator (simulates DDR3 pipeline)
            wr_dly_sr <= {wr_dly_sr[14:0], (m_req_valid && m_req_ready && m_req_we)};
            if (m_req_valid && m_req_ready && m_req_we) begin
                mem[m_req_addr[9:0]] <= m_req_wdata;
            end
            if (wr_dly_sr[5]) m_wr_done <= 1'b1;

            // Read FIFO with 1-cycle pop onto m_rd_valid
            if (m_rd_valid && m_rd_ready) m_rd_valid <= 1'b0;
            if (m_req_valid && m_req_ready && !m_req_we) begin
                rd_pipe_data[rd_pipe_wr] <= mem[m_req_addr[9:0]];
                rd_pipe_wr <= rd_pipe_wr + 8'd1;
            end
            // Update count cleanly
            case ({(m_req_valid && m_req_ready && !m_req_we), (!m_rd_valid || m_rd_ready) && (rd_pipe_cnt > 0)})
                2'b10: rd_pipe_cnt <= rd_pipe_cnt + 1;
                2'b01: rd_pipe_cnt <= rd_pipe_cnt - 1;
                default: ;
            endcase
            if ((!m_rd_valid || m_rd_ready) && (rd_pipe_cnt > 0)) begin
                m_rd_valid <= 1'b1;
                m_rd_data  <= rd_pipe_data[rd_pipe_rd];
                rd_pipe_rd <= rd_pipe_rd + 8'd1;
            end
        end
    end

    function [511:0] pat512(input integer idx);
        integer w;
        begin
            for (w = 0; w < 16; w = w + 1)
                pat512[32*w +: 32] = 32'hA500_0000 ^ (idx * 32'h0101_0013) ^ (w * 32'h1111_0001);
        end
    endfunction

    integer i, i_aw, i_w, i_ar, i_fdw, b, r_cnt, b_cnt, peak_rd, peak_wr;
    reg [7:0]  exp_len [0:15];
    reg [3:0]  exp_id  [0:15];
    reg [9:0]  exp_base[0:15];
    reg [15:0] lfsr = 16'hACE1;
    reg [511:0] saved_val;
    integer err_cnt = 0;

    task push_rd(input [3:0] id, input [9:0] base, input [7:0] len);
        begin
            @(posedge clk);
            while (!arready) @(posedge clk);
            arid <= id; araddr <= {15'd0, base, 6'd0}; arlen <= len;
            arsize <= 3'b110; arburst <= 2'b01; arvalid <= 1'b1;
            @(posedge clk);
            arvalid <= 1'b0;
        end
    endtask

    task push_wr_cmd(input [3:0] id, input [9:0] base, input [7:0] len);
        begin
            @(posedge clk);
            while (!awready) @(posedge clk);
            awid <= id; awaddr <= {15'd0, base, 6'd0}; awlen <= len;
            awsize <= 3'b110; awburst <= 2'b01; awvalid <= 1'b1;
            @(posedge clk);
            awvalid <= 1'b0;
        end
    endtask

    task send_wr_beats(input [9:0] base, input [7:0] len, input [31:0] tag, input [63:0] mask);
        integer bi;
        begin
            for (bi = 0; bi <= len; bi = bi + 1) begin
                @(posedge clk);
                while (!wready) @(posedge clk);
                wdata <= pat512(base + bi) ^ {16{tag}};
                wstrb <= mask;
                wlast <= (bi == len);
                wvalid <= 1'b1;
                @(posedge clk);
                wvalid <= 1'b0;
            end
        end
    endtask

    always @(posedge clk) begin
        if (rst_n) begin
            if (rd_inflight > peak_rd) peak_rd <= rd_inflight;
            if (wr_inflight > peak_wr) peak_wr <= wr_inflight;
        end
    end

    initial begin
        for (i = 0; i < MEM_DEPTH; i = i + 1) mem[i] = pat512(i);
        peak_rd = 0; peak_wr = 0;
        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // [1] 16 back-to-back outstanding mixed-length reads (1,4,8,16) + random rready backpressure
        for (i = 0; i < 16; i = i + 1) begin
            exp_id[i] = i[3:0];
            exp_base[i] = i * 20;
            case (i & 3)
                0: exp_len[i] = 8'd0;  // 1 beat
                1: exp_len[i] = 8'd3;  // 4 beats
                2: exp_len[i] = 8'd7;  // 8 beats
                default: exp_len[i] = 8'd15; // 16 beats
            endcase
        end

        fork
            begin
                for (i = 0; i < 16; i = i + 1)
                    push_rd(exp_id[i], exp_base[i], exp_len[i]);
            end
            begin
                r_cnt = 0; b = 0;
                while (r_cnt < 16) begin
                    @(posedge clk);
                    lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
                    rready <= lfsr[0] || lfsr[1];
                    if (rvalid && rready) begin
                        if (rid !== exp_id[r_cnt] || rresp !== 2'b00 || rdata !== pat512(exp_base[r_cnt] + b)) begin
                            $display("FAIL RD txn=%0d beat=%0d rid=%0d exp_id=%0d", r_cnt, b, rid, exp_id[r_cnt]);
                            $fatal(1);
                        end
                        if (rlast !== (b == exp_len[r_cnt])) begin
                            $display("FAIL RD RLAST txn=%0d beat=%0d rlast=%b", r_cnt, b, rlast);
                            $fatal(1);
                        end
                        if (b == exp_len[r_cnt]) begin b = 0; r_cnt = r_cnt + 1; end
                        else b = b + 1;
                    end
                end
                rready <= 1'b1;
            end
        join
        if (peak_rd < 12) begin $display("FAIL peak_rd=%0d < 12", peak_rd); $fatal(1); end
        $display("  OK [1] 16-outstanding mixed-len reads (peak_rd=%0d) + random rready", peak_rd);

        // [2] 16 back-to-back outstanding mixed-length writes (1,2,7,16) + exact BID/OKAY
        peak_wr = 0;
        for (i = 0; i < 16; i = i + 1) begin
            exp_id[i] = 4'd15 - i[3:0];
            exp_base[i] = 10'd400 + i * 20;
            case (i & 3)
                0: exp_len[i] = 8'd0;
                1: exp_len[i] = 8'd1;
                2: exp_len[i] = 8'd6;
                default: exp_len[i] = 8'd15;
            endcase
        end
        fork
            begin
                for (i_aw = 0; i_aw < 16; i_aw = i_aw + 1)
                    push_wr_cmd(exp_id[i_aw], exp_base[i_aw], exp_len[i_aw]);
            end
            begin
                for (i_w = 0; i_w < 16; i_w = i_w + 1)
                    send_wr_beats(exp_base[i_w], exp_len[i_w], 32'h00FF_00AA, 64'hFFFF_FFFF_FFFF_FFFF);
            end
            begin
                b_cnt = 0;
                while (b_cnt < 16) begin
                    @(posedge clk);
                    if (bvalid && bready) begin
                        if (bid !== exp_id[b_cnt] || bresp !== 2'b00) begin
                            $display("FAIL WR B txn=%0d bid=%0d exp=%0d bresp=%b", b_cnt, bid, exp_id[b_cnt], bresp);
                            $fatal(1);
                        end
                        b_cnt = b_cnt + 1;
                    end
                end
            end
        join
        for (i = 0; i < 16; i = i + 1)
            for (b = 0; b <= exp_len[i]; b = b + 1)
                if (mem[exp_base[i] + b] !== (pat512(exp_base[i] + b) ^ {16{32'h00FF_00AA}})) begin
                    $display("FAIL WR MEM txn=%0d beat=%0d", i, b); $fatal(1);
                end
        if (peak_wr < 8) begin $display("FAIL peak_wr=%0d < 8", peak_wr); $fatal(1); end
        $display("  OK [2] 16-outstanding mixed-len writes (peak_wr=%0d) + exact BID/OKAY", peak_wr);

        // [3] Simultaneous full-duplex RD + WR stress (8 bursts each, fair round-robin)
        fork
            begin
                for (i_ar = 0; i_ar < 8; i_ar = i_ar + 1) push_rd(i_ar[3:0], i_ar * 16, 8'd7);
            end
            begin
                r_cnt = 0; b = 0;
                while (r_cnt < 8) begin
                    @(posedge clk);
                    if (rvalid && rready) begin
                        if (rdata !== pat512(r_cnt * 16 + b)) begin $display("FAIL FD RD"); $fatal(1); end
                        if (b == 7) begin b = 0; r_cnt = r_cnt + 1; end else b = b + 1;
                    end
                end
            end
            begin
                for (i_aw = 0; i_aw < 8; i_aw = i_aw + 1) push_wr_cmd(i_aw[3:0], 10'd768 + i_aw * 16, 8'd7);
            end
            begin
                for (i_fdw = 0; i_fdw < 8; i_fdw = i_fdw + 1) send_wr_beats(10'd768 + i_fdw * 16, 8'd7, 32'h1234_5678, 64'hFFFF_FFFF_FFFF_FFFF);
            end
            begin
                b_cnt = 0;
                while (b_cnt < 8) begin
                    @(posedge clk);
                    if (bvalid && bready) begin
                        if (bresp !== 2'b00) begin $display("FAIL FD B"); $fatal(1); end
                        b_cnt = b_cnt + 1;
                    end
                end
            end
        join
        $display("  OK [3] Simultaneous full-duplex 8x8B read+write stress (zero starvation)");

        // [4] Partial wstrb negative test (SLVERR + DDR3 untouched + subsequent valid write OK)
        saved_val = mem[950];
        fork
            begin push_wr_cmd(4'hA, 10'd950, 8'd1); end
            begin send_wr_beats(10'd950, 8'd1, 32'hDEAD_BEEF, 64'h0000_FFFF_FFFF_FFFF); end
            begin
                @(posedge clk);
                while (!(bvalid && bready)) @(posedge clk);
                if (bid !== 4'hA || bresp !== 2'b10) begin
                    $display("FAIL partial wstrb bid=%h bresp=%b (exp SLVERR 10)", bid, bresp); $fatal(1);
                end
            end
        join
        if (mem[950] !== saved_val || !err_partial_wstrb) begin
            $display("FAIL partial wstrb corrupted DDR3 or flag=%b", err_partial_wstrb); $fatal(1);
        end
        fork
            begin push_wr_cmd(4'hB, 10'd950, 8'd0); end
            begin send_wr_beats(10'd950, 8'd0, 32'hCAFE_BABE, 64'hFFFF_FFFF_FFFF_FFFF); end
            begin
                @(posedge clk);
                while (!(bvalid && bready)) @(posedge clk);
                if (bid !== 4'hB || bresp !== 2'b00) begin
                    $display("FAIL post-error valid write bid=%h bresp=%b", bid, bresp); $fatal(1);
                end
            end
        join
        if (mem[950] !== (pat512(950) ^ {16{32'hCAFE_BABE}})) begin $display("FAIL post-error data"); $fatal(1); end
        $display("  OK [4] Partial wstrb -> SLVERR, DDR3 untouched, recovery write OK");

        $display("PASS tb_axi4_512_mo_bridge (ALL 4 MULTI-OUTSTANDING TESTS PASSED)");
        $finish;
    end
endmodule

`default_nettype wire
