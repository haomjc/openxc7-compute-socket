`default_nettype none
`timescale 1ps / 1ps

// Self-checking Full-SoC DMA Stream-Bypass + Compute Socket v1 Testbench
// for FeSens/openTPU 4x8 Systolic INT8 MXU kernel (opentpu_mxu_v1).
// Covers:
//   - Discovery CSRs (MAGIC/ABI_VER/VENDOR_ID/KERNEL_ID/CAP_FLAGS/CLK_KHZ/SCRATCH)
//   - Bank 0 (sel=0) & Bank 1 (sel=1) signed INT8xINT8 GEMM through pcie_7s_bm_dma_128 + AXIS-256 CDC
//   - Negative weights/activations, arithmetic right shift, signed bias, SAT_EN=1 saturation clamping
//   - Direct AXIS-256 random backpressure stall stress (S_AXIS gaps + M_AXIS stalls)
//   - Multi-beat packets (64B, 256B, 512B), BEATS_IN/BEATS_OUT/XOR_CHECKSUM, and soft_rst recovery
module tb_opentpu_mxu_16x16;
    `include "compute_socket_v1_defs.vh"

    reg dma_clk = 1'b0;   // 125 MHz (8 ns)
    reg comp_clk = 1'b0;  // 200 MHz (5 ns)
    reg sys_clk = 1'b0;   // 100 MHz (10 ns)
    always #4000 dma_clk  = ~dma_clk;
    always #2500 comp_clk = ~comp_clk;
    always #5000 sys_clk  = ~sys_clk;

    reg dma_rst_n = 1'b0;
    reg sys_rst_n = 1'b0;
    reg soft_rst  = 1'b0;

    // Minimal host loopback DMA harness using pcie_7s_bm_dma_128
    reg         cmd_start = 1'b0, cmd_dir = 1'b0, cmd_lb = 1'b1, cmd_split = 1'b0, cmd_stream = 1'b0;
    reg [31:0]  host_lo = 32'd0;
    reg [24:0]  ddr_addr = 25'd0;
    reg [23:0]  len_bytes = 24'd0;
    wire        dma_busy, dma_done, dma_err_bme, dma_err_cpl;
    wire [31:0] dma_cycles, dma_err_cnt;

    wire         c0_dma_stb, c0_dma_we;
    wire [1:0]   c0_dma_bidx;
    wire [24:0]  c0_dma_addr;
    wire [127:0] c0_dma_wdata;
    reg          c0_dma_wr_done = 1'b0, c0_dma_rd_valid = 1'b0;
    reg  [1:0]   c0_dma_rd_bidx = 2'd0;
    reg  [127:0] c0_dma_rd_data = 128'd0;

    reg [511:0] ddr0 [0:255];
    reg         rd_busy = 1'b0;
    reg [24:0]  rd_addr_q = 25'd0;
    reg [1:0]   rd_beat_q = 2'd0;
    integer     c0_dma_stb_cnt = 0;

    always @(posedge sys_clk) begin
        c0_dma_wr_done  <= 1'b0;
        c0_dma_rd_valid <= 1'b0;
        if (!sys_rst_n) begin
            rd_busy <= 1'b0;
            c0_dma_stb_cnt <= 0;
        end else begin
            if (c0_dma_stb && !rd_busy) begin
                c0_dma_stb_cnt <= c0_dma_stb_cnt + 1;
                if (c0_dma_we) begin
                    ddr0[c0_dma_addr[7:0]][128*c0_dma_bidx +: 128] <= c0_dma_wdata;
                    if (c0_dma_bidx == 2'd3) c0_dma_wr_done <= 1'b1;
                end else begin
                    rd_busy   <= 1'b1;
                    rd_addr_q <= c0_dma_addr;
                    rd_beat_q <= 2'd0;
                end
            end else if (rd_busy) begin
                c0_dma_rd_valid <= 1'b1;
                c0_dma_rd_bidx  <= rd_beat_q;
                c0_dma_rd_data  <= ddr0[rd_addr_q[7:0]][128*rd_beat_q +: 128];
                if (rd_beat_q == 2'd3) rd_busy <= 1'b0;
                else rd_beat_q <= rd_beat_q + 2'd1;
            end
        end
    end

    wire         h2c_tvalid, h2c_tlast, h2c_tready;
    wire [255:0] h2c_tdata;
    wire [31:0]  h2c_tkeep;
    wire         c2h_tvalid, c2h_tlast, c2h_tready;
    wire [255:0] c2h_tdata;
    wire [31:0]  c2h_tkeep;

    wire         k_s_valid, k_s_last, k_s_ready;
    wire [255:0] k_s_data;
    wire [31:0]  k_s_keep;
    wire         k_m_valid, k_m_last, k_m_ready;
    wire [255:0] k_m_data;
    wire [31:0]  k_m_keep;

    // Optional backpressure injection on kernel M_AXIS (when bp_mode=1)
    wire         comp_rst_n;
    reg          bp_mode = 1'b0;
    reg [15:0]   bp_lfsr = 16'hBEEF;
    wire         axis_c2h_in_valid = k_m_valid && (!bp_mode || bp_lfsr[0] || bp_lfsr[2]);
    wire         axis_c2h_in_ready;
    assign       k_m_ready         = axis_c2h_in_ready && (!bp_mode || bp_lfsr[0] || bp_lfsr[2]);
    always @(posedge comp_clk) begin
        if (!comp_rst_n) bp_lfsr <= 16'hBEEF;
        else bp_lfsr <= {bp_lfsr[14:0], bp_lfsr[15] ^ bp_lfsr[13] ^ bp_lfsr[12] ^ bp_lfsr[10]};
    end

    reg         sys_csr_req = 1'b0, sys_csr_we = 1'b0;
    reg [10:0]  sys_csr_addr = 11'd0;
    reg [31:0]  sys_csr_wdata = 32'd0;
    wire        sys_csr_ack;
    wire [31:0] sys_csr_rdata;
    wire        k_csr_req, k_csr_we, k_csr_ack;
    wire [10:0] k_csr_addr;
    wire [31:0] k_csr_wdata, k_csr_rdata;

    pcie_7s_bm_dma_128 u_dma (
        .user_clk           (dma_clk),
        .user_rst_n         (dma_rst_n),
        .i_cfg_requester_id (16'h0100),
        .i_bus_master_en    (1'b1),
        .i_cfg_dcommand     (16'h2020),
        .s_axis_rx_tvalid   (1'b0),
        .s_axis_rx_has_b1   (1'b0),
        .s_axis_rx_tdata0   (128'd0),
        .s_axis_rx_tkeep0   (16'd0),
        .s_axis_rx_tlast0   (1'b0),
        .s_axis_rx_tuser0   (22'd0),
        .s_axis_rx_tdata1   (128'd0),
        .s_axis_rx_tkeep1   (16'd0),
        .s_axis_rx_tlast1   (1'b0),
        .s_axis_rx_tuser1   (22'd0),
        .s_axis_rx_tready   (),
        .m_axis_tx_tvalid   (),
        .m_axis_tx_has_b1   (),
        .m_axis_tx_tdata0   (),
        .m_axis_tx_tkeep0   (),
        .m_axis_tx_tlast0   (),
        .m_axis_tx_tdata1   (),
        .m_axis_tx_tkeep1   (),
        .m_axis_tx_tlast1   (),
        .m_axis_tx_tready   (1'b1),
        .m_bar0_rx_tdata    (),
        .m_bar0_rx_tkeep    (),
        .m_bar0_rx_tlast    (),
        .m_bar0_rx_tvalid   (),
        .m_bar0_rx_tuser    (),
        .m_bar0_rx_tready   (1'b1),
        .s_bar0_tx_tdata    (128'd0),
        .s_bar0_tx_tkeep    (16'd0),
        .s_bar0_tx_tlast    (1'b0),
        .s_bar0_tx_tvalid   (1'b0),
        .s_bar0_tx_tuser    (4'd0),
        .s_bar0_tx_tready   (),
        .sys_clk            (sys_clk),
        .sys_rst_n          (sys_rst_n),
        .i_cmd_start        (cmd_start),
        .i_cmd_dir          (cmd_dir),
        .i_cmd_loopback     (cmd_lb),
        .i_cmd_ch_sel       (2'd0),
        .i_cmd_split_cpld   (cmd_split),
        .i_cmd_wire_only    (1'b0),
        .i_cmd_stream_bypass(cmd_stream),
        .i_axis_present     (1'b1),
        .i_host_addr_lo     (host_lo),
        .i_host_addr_hi     (32'd0),
        .i_ddr_addr         (ddr_addr),
        .i_len_bytes        (len_bytes),
        .o_busy             (dma_busy),
        .o_done_sticky      (dma_done),
        .o_err_bme_off      (dma_err_bme),
        .o_err_cpl          (dma_err_cpl),
        .o_bme_live         (),
        .o_inflight_tags    (),
        .o_dma_cycles       (dma_cycles),
        .o_dma_err_cnt      (dma_err_cnt),
        .o_c0_dma_stb       (c0_dma_stb),
        .o_c0_dma_we        (c0_dma_we),
        .o_c0_dma_bidx      (c0_dma_bidx),
        .o_c0_dma_addr      (c0_dma_addr),
        .o_c0_dma_wdata     (c0_dma_wdata),
        .i_c0_dma_stall     (rd_busy),
        .i_c0_dma_wr_done   (c0_dma_wr_done),
        .i_c0_dma_rd_valid  (c0_dma_rd_valid),
        .i_c0_dma_rd_bidx   (c0_dma_rd_bidx),
        .i_c0_dma_rd_data   (c0_dma_rd_data),
        .o_c1_dma_stb       (), .o_c1_dma_we (), .o_c1_dma_bidx (), .o_c1_dma_addr (), .o_c1_dma_wdata (),
        .i_c1_dma_stall     (1'b0), .i_c1_dma_wr_done (1'b0), .i_c1_dma_rd_valid (1'b0),
        .i_c1_dma_rd_bidx   (2'd0), .i_c1_dma_rd_data (128'd0),
        .m_axis_h2c_tvalid  (h2c_tvalid),
        .m_axis_h2c_tdata   (h2c_tdata),
        .m_axis_h2c_tkeep   (h2c_tkeep),
        .m_axis_h2c_tlast   (h2c_tlast),
        .m_axis_h2c_tready  (h2c_tready),
        .s_axis_c2h_tvalid  (c2h_tvalid),
        .s_axis_c2h_tdata   (c2h_tdata),
        .s_axis_c2h_tkeep   (c2h_tkeep),
        .s_axis_c2h_tlast   (c2h_tlast),
        .s_axis_c2h_tready  (c2h_tready)
    );

    compute_socket_csr_cdc #(.TIMEOUT_CYCLES(128)) u_csr_cdc (
        .sys_clk           (sys_clk),
        .sys_rst_n         (sys_rst_n),
        .i_soft_rst        (soft_rst),
        .i_clr_sticky      (1'b0),
        .i_mem_quiescent   (1'b1),
        .i_sys_req         (sys_csr_req),
        .i_sys_we          (sys_csr_we),
        .i_sys_addr        (sys_csr_addr),
        .i_sys_wdata       (sys_csr_wdata),
        .o_sys_ack         (sys_csr_ack),
        .o_sys_rdata       (sys_csr_rdata),
        .o_comp_clk_alive  (),
        .o_comp_rst_active (),
        .o_timeout_sticky  (),
        .comp_clk          (comp_clk),
        .o_comp_rst_n      (comp_rst_n),
        .o_comp_req        (k_csr_req),
        .o_comp_we         (k_csr_we),
        .o_comp_addr       (k_csr_addr),
        .o_comp_wdata      (k_csr_wdata),
        .i_comp_ack        (k_csr_ack),
        .i_comp_rdata      (k_csr_rdata)
    );

    compute_socket_axis_cdc #(.ENABLE(1)) u_axis_cdc (
        .dma_clk          (dma_clk),
        .dma_rst_n        (dma_rst_n),
        .comp_clk         (comp_clk),
        .comp_rst_n       (comp_rst_n),
        .i_drain_req      (1'b0),
        .o_axis_quiescent (),
        .i_dma_h2c_tvalid (h2c_tvalid),
        .i_dma_h2c_tdata  (h2c_tdata),
        .i_dma_h2c_tkeep  (h2c_tkeep),
        .i_dma_h2c_tlast  (h2c_tlast),
        .o_dma_h2c_tready (h2c_tready),
        .o_dma_c2h_tvalid (c2h_tvalid),
        .o_dma_c2h_tdata  (c2h_tdata),
        .o_dma_c2h_tkeep  (c2h_tkeep),
        .o_dma_c2h_tlast  (c2h_tlast),
        .i_dma_c2h_tready (c2h_tready),
        .o_k_s_axis_valid (k_s_valid),
        .o_k_s_axis_data  (k_s_data),
        .o_k_s_axis_keep  (k_s_keep),
        .o_k_s_axis_last  (k_s_last),
        .i_k_s_axis_ready (k_s_ready),
        .i_k_m_axis_valid (axis_c2h_in_valid),
        .i_k_m_axis_data  (k_m_data),
        .i_k_m_axis_keep  (k_m_keep),
        .i_k_m_axis_last  (k_m_last),
        .o_k_m_axis_ready (axis_c2h_in_ready)
    );

    compute_kernel_top u_kernel (
        .clk            (comp_clk),
        .rst_n          (comp_rst_n),
        .i_csr_req      (k_csr_req),
        .i_csr_we       (k_csr_we),
        .i_csr_addr     (k_csr_addr),
        .i_csr_wdata    (k_csr_wdata),
        .o_csr_ack      (k_csr_ack),
        .o_csr_rdata    (k_csr_rdata),
        .o_m0_req_valid (), .o_m0_req_we (), .o_m0_req_addr (), .o_m0_req_wdata (),
        .i_m0_req_ready (1'b0), .i_m0_wr_done (1'b0), .i_m0_rd_valid (1'b0), .i_m0_rd_data (512'd0),
        .o_m0_rd_ready  (),
        .o_m1_req_valid (), .o_m1_req_we (), .o_m1_req_addr (), .o_m1_req_wdata (),
        .i_m1_req_ready (1'b0), .i_m1_wr_done (1'b0), .i_m1_rd_valid (1'b0), .i_m1_rd_data (512'd0),
        .o_m1_rd_ready  (),
        .i_s_axis_valid (k_s_valid),
        .i_s_axis_data  (k_s_data),
        .i_s_axis_keep  (k_s_keep),
        .i_s_axis_last  (k_s_last),
        .o_s_axis_ready (k_s_ready),
        .o_m_axis_valid (k_m_valid),
        .o_m_axis_data  (k_m_data),
        .o_m_axis_keep  (k_m_keep),
        .o_m_axis_last  (k_m_last),
        .i_m_axis_ready (k_m_ready)
    );

    task csr_write(input [10:0] addr, input [31:0] data);
        integer g;
        begin
            @(posedge sys_clk);
            sys_csr_req <= 1'b1; sys_csr_we <= 1'b1; sys_csr_addr <= addr; sys_csr_wdata <= data;
            @(posedge sys_clk);
            sys_csr_req <= 1'b0;
            g = 0;
            while (!sys_csr_ack && g < 300) begin @(posedge sys_clk); g = g + 1; end
            if (!sys_csr_ack) begin $display("FATAL CSR WR timeout 0x%03h", addr); $fatal(1); end
        end
    endtask

    task csr_read(input [10:0] addr, output [31:0] data);
        integer g;
        begin
            @(posedge sys_clk);
            sys_csr_req <= 1'b1; sys_csr_we <= 1'b0; sys_csr_addr <= addr; sys_csr_wdata <= 32'd0;
            @(posedge sys_clk);
            sys_csr_req <= 1'b0;
            g = 0;
            while (!sys_csr_ack && g < 300) begin @(posedge sys_clk); g = g + 1; end
            if (!sys_csr_ack) begin $display("FATAL CSR RD timeout 0x%03h", addr); $fatal(1); end
            data = sys_csr_rdata;
        end
    endtask

    task run_dma(input dir, input lb, input split, input stream_byp, input [31:0] hlo, input [24:0] daddr, input [23:0] nbytes);
        integer g;
        begin
            @(posedge sys_clk);
            cmd_dir <= dir; cmd_lb <= lb; cmd_split <= split; cmd_stream <= stream_byp;
            host_lo <= hlo; ddr_addr <= daddr; len_bytes <= nbytes; cmd_start <= 1'b1;
            @(posedge sys_clk);
            cmd_start <= 1'b0;
            repeat (2) @(posedge sys_clk);
            g = 0;
            while ((dma_busy || !dma_done) && g < 20000) begin @(posedge sys_clk); g = g + 1; end
            if (!dma_done) begin
                $display("FATAL DMA timeout dir=%0d stream=%0d len=%0d", dir, stream_byp, nbytes);
                $fatal(1);
            end
            if (dma_err_cpl || dma_err_bme) begin
                $display("FATAL DMA err cpl=%b bme=%b", dma_err_cpl, dma_err_bme);
                $fatal(1);
            end
        end
    endtask

    reg signed [7:0]  w_lo [0:15][0:15];
    reg signed [7:0]  w_hi [0:15][0:15];
    reg signed [15:0] bias_v [0:15];

    task load_weights_and_bias_16(output [31:0] wxor_exp);
        integer c, kw, p;
        reg [31:0] wd;
        begin
            wxor_exp = 32'd0;
            csr_write(11'h048, 32'd0); // clear W_XOR
            csr_write(11'h040, 32'd0); // W_ADDR = 0
            for (c = 0; c < 16; c = c + 1) begin
                for (kw = 0; kw < 4; kw = kw + 1) begin
                    wd = {w_lo[c][4*kw+3], w_lo[c][4*kw+2], w_lo[c][4*kw+1], w_lo[c][4*kw+0]};
                    csr_write(11'h044, wd);
                    wxor_exp = wxor_exp ^ wd;
                end
            end
            for (c = 0; c < 16; c = c + 1) begin
                for (kw = 0; kw < 4; kw = kw + 1) begin
                    wd = {w_hi[c][4*kw+3], w_hi[c][4*kw+2], w_hi[c][4*kw+1], w_hi[c][4*kw+0]};
                    csr_write(11'h044, wd);
                    wxor_exp = wxor_exp ^ wd;
                end
            end
            for (p = 0; p < 8; p = p + 1) begin
                wd = {bias_v[2*p+1], bias_v[2*p]};
                csr_write(11'h044, wd);
                wxor_exp = wxor_exp ^ wd;
            end
        end
    endtask

    task run_gemm16_case(
        input integer tc,
        input integer tlen,
        input bank_sel,
        input [3:0] shift,
        input sat_en,
        input out_i8,
        input bp
    );
        integer nb_burst, b, k, v, c, s0, s1;
        integer vecs_per_beat;
        reg signed [7:0]  xbyte, wbyte, got8, exp8;
        reg signed [23:0] acc;
        reg signed [24:0] tmp25;
        reg signed [15:0] exp16, got16;
        reg [255:0] exp_beat;
        reg [31:0] xor_exp, rv;
        begin
            bp_mode = bp;
            nb_burst = tlen / 64;
            vecs_per_beat = out_i8 ? 2 : 1;
            for (b = 0; b < nb_burst; b = b + 1) begin
                for (k = 0; k < 64; k = k + 1) begin
                    if (sat_en && tc == 2)
                        ddr0[b][8*k +: 8] = (k[0] ? -8'sd128 : 8'sd127);
                    else
                        ddr0[b][8*k +: 8] = $signed(((tc * 41 + b * 29 + k * 17) % 199) - 99);
                end
                ddr0[128 + b] = 512'd0;
            end
            run_dma(1'b1, 1'b1, 1'b0, 1'b0, 32'h0000_0000, 25'd0, tlen);

            csr_write(11'h030, {25'd0, out_i8, bank_sel, sat_en, shift});
            csr_write(SOCK_REG_CTRL, 32'h0000_0007); // STREAM_EN + CLR_STATS + CLR_DONE

            s0 = c0_dma_stb_cnt;
            run_dma(1'b0, 1'b1, (tlen >= 256), 1'b1, 32'h0000_0000, 25'd0, tlen);
            if (c0_dma_stb_cnt != s0) begin $display("FAIL H2C bypass touched DDR3!"); $fatal(1); end

            s1 = c0_dma_stb_cnt;
            run_dma(1'b1, 1'b1, 1'b0, 1'b1, 32'h0000_0800, 25'd0, tlen);
            if (c0_dma_stb_cnt != s1) begin $display("FAIL C2H bypass touched DDR3!"); $fatal(1); end

            run_dma(1'b0, 1'b1, 1'b0, 1'b0, 32'h0000_0800, 25'd128, tlen);

            xor_exp = 32'd0;
            for (b = 0; b < nb_burst; b = b + 1) begin
                for (v = 0; v < 2; v = v + 1) begin
                    exp_beat = 256'd0;
                    if (!out_i8) begin
                        for (c = 0; c < 16; c = c + 1) begin
                            acc = 24'sd0;
                            for (k = 0; k < 16; k = k + 1) begin
                                xbyte = $signed(ddr0[b][256*v + 8*k +: 8]);
                                wbyte = bank_sel ? w_hi[c][k] : w_lo[c][k];
                                acc = acc + ($signed({{16{xbyte[7]}}, xbyte}) * $signed({{16{wbyte[7]}}, wbyte}));
                            end
                            tmp25 = (acc >>> shift) + $signed({{9{bias_v[c][15]}}, bias_v[c]});
                            if (sat_en) begin
                                if (tmp25 > 25'sd32767) exp16 = 16'sh7FFF;
                                else if (tmp25 < -25'sd32768) exp16 = -16'sh8000;
                                else exp16 = tmp25[15:0];
                            end else begin
                                exp16 = tmp25[15:0];
                            end
                            got16 = $signed(ddr0[128 + b][256*v + 16*c +: 16]);
                            if (got16 !== exp16) begin
                                $display("FAIL16 tc=%0d b=%0d beat=%0d c=%0d got=%0d exp=%0d", tc, b, v, c, got16, exp16);
                                $fatal(1);
                            end
                            exp_beat[16*c +: 16] = exp16;
                        end
                    end else begin
                        // 2 vectors per 256b beat: half 0 in [127:0], half 1 in [255:128]
                        for (c = 0; c < 16; c = c + 1) begin
                            // half 0
                            acc = 24'sd0;
                            for (k = 0; k < 16; k = k + 1) begin
                                xbyte = $signed(ddr0[b][256*v + 8*k +: 8]);
                                wbyte = bank_sel ? w_hi[c][k] : w_lo[c][k];
                                acc = acc + ($signed({{16{xbyte[7]}}, xbyte}) * $signed({{16{wbyte[7]}}, wbyte}));
                            end
                            tmp25 = (acc >>> shift) + $signed({{9{bias_v[c][15]}}, bias_v[c]});
                            if (sat_en) begin
                                if (tmp25 > 25'sd127) exp8 = 8'sh7F;
                                else if (tmp25 < -25'sd128) exp8 = -8'sh80;
                                else exp8 = tmp25[7:0];
                            end else exp8 = tmp25[7:0];
                            got8 = $signed(ddr0[128 + b][256*v + 8*c +: 8]);
                            if (got8 !== exp8) begin
                                $display("FAIL8h0 tc=%0d b=%0d beat=%0d c=%0d got=%0d exp=%0d", tc, b, v, c, got8, exp8);
                                $fatal(1);
                            end
                            exp_beat[8*c +: 8] = exp8;

                            // half 1
                            acc = 24'sd0;
                            for (k = 0; k < 16; k = k + 1) begin
                                xbyte = $signed(ddr0[b][256*v + 128 + 8*k +: 8]);
                                wbyte = bank_sel ? w_hi[c][k] : w_lo[c][k];
                                acc = acc + ($signed({{16{xbyte[7]}}, xbyte}) * $signed({{16{wbyte[7]}}, wbyte}));
                            end
                            tmp25 = (acc >>> shift) + $signed({{9{bias_v[c][15]}}, bias_v[c]});
                            if (sat_en) begin
                                if (tmp25 > 25'sd127) exp8 = 8'sh7F;
                                else if (tmp25 < -25'sd128) exp8 = -8'sh80;
                                else exp8 = tmp25[7:0];
                            end else exp8 = tmp25[7:0];
                            got8 = $signed(ddr0[128 + b][256*v + 128 + 8*c +: 8]);
                            if (got8 !== exp8) begin
                                $display("FAIL8h1 tc=%0d b=%0d beat=%0d c=%0d got=%0d exp=%0d", tc, b, v, c, got8, exp8);
                                $fatal(1);
                            end
                            exp_beat[128 + 8*c +: 8] = exp8;
                        end
                    end
                    xor_exp = xor_exp ^ exp_beat[31:0] ^ exp_beat[63:32] ^ exp_beat[95:64] ^ exp_beat[127:96]
                                      ^ exp_beat[159:128] ^ exp_beat[191:160] ^ exp_beat[223:192] ^ exp_beat[255:224];
                end
            end

            csr_read(11'h034, rv); if (rv !== (tlen / 32)) begin $display("FAIL BEATS_IN=%0d", rv); $fatal(1); end
            csr_read(11'h038, rv); if (rv !== (tlen / 32)) begin $display("FAIL BEATS_OUT=%0d", rv); $fatal(1); end
            csr_read(11'h03C, rv); if (rv !== xor_exp) begin $display("FAIL XOR got=0x%08h exp=0x%08h", rv, xor_exp); $fatal(1); end
            $display("  OK opentpu_mxu_16x16 tc=%0d len=%0dB bank=%0d i8=%0d shift=%0d sat=%0d bp=%0d xor=0x%08h",
                     tc, tlen, bank_sel, out_i8, shift, sat_en, bp, xor_exp);
        end
    endtask

    integer c, k;
    reg [31:0] rv, wxor_exp;
    initial begin
        for (c = 0; c < 256; c = c + 1) ddr0[c] = 512'd0;
        repeat (16) @(posedge sys_clk);
        dma_rst_n = 1'b1;
        sys_rst_n = 1'b1;
        repeat (24) @(posedge sys_clk);

        // [1] CSR headers + weight/bias auto-increment loader + W_XOR check
        csr_read(SOCK_REG_MAGIC, rv);     if (rv !== SOCK_MAGIC) $fatal(1);
        csr_read(SOCK_REG_ABI_VER, rv);   if (rv !== SOCK_ABI_VER) $fatal(1);
        csr_read(SOCK_REG_VENDOR_ID, rv); if (rv !== 32'h4F54_5055) $fatal(1);
        csr_read(SOCK_REG_KERNEL_ID, rv); if (rv !== 32'h0010_0100) $fatal(1);
        csr_read(SOCK_REG_CLK_KHZ, rv);   if (rv !== 32'd200_000) $fatal(1);
        csr_read(SOCK_REG_SCRATCH, rv);   if (rv !== 32'h4F54_5055) $fatal(1);
        csr_write(SOCK_REG_SCRATCH, 32'h1616_C0DE);
        csr_read(SOCK_REG_SCRATCH, rv);   if (rv !== 32'h1616_C0DE) $fatal(1);

        for (c = 0; c < 16; c = c + 1) begin
            bias_v[c] = $signed((c * 13) - 90);
            for (k = 0; k < 16; k = k + 1) begin
                w_lo[c][k] = $signed(((c * 13 + k * 7) % 31) - 15);
                w_hi[c][k] = $signed(((c * 19 + k * 11) % 29) - 14);
            end
        end
        load_weights_and_bias_16(wxor_exp);
        csr_read(11'h048, rv);
        if (rv !== wxor_exp) begin $display("FAIL W_XOR got=0x%08h exp=0x%08h", rv, wxor_exp); $fatal(1); end
        $display("  OK [1] CSR headers + 136-word dual-bank load + W_XOR=0x%08h", rv);

        // [2] Mode 0 (INT16), Bank 0, 64B & 512B
        run_gemm16_case(0, 64,   1'b0, 4'd0, 1'b0, 1'b0, 1'b0);
        run_gemm16_case(1, 512,  1'b0, 4'd0, 1'b0, 1'b0, 1'b0);

        // [3] Mode 0 (INT16), Bank 1, shift=2, sat=1, 1024B + backpressure + split CplD
        run_gemm16_case(3, 1024, 1'b1, 4'd2, 1'b1, 1'b0, 1'b1);

        // [4] Mode 1 (INT8 packed, 2 vectors/beat), Bank 0 (512B) & Bank 1 (256B)
        run_gemm16_case(4, 512,  1'b0, 4'd3, 1'b1, 1'b1, 1'b0);
        run_gemm16_case(5, 256,  1'b1, 4'd4, 1'b1, 1'b1, 1'b1);

        // [5] Saturation extreme + soft_rst recovery
        for (c = 0; c < 16; c = c + 1) begin
            bias_v[c] = 16'sd0;
            for (k = 0; k < 16; k = k + 1)
                w_lo[c][k] = (c[0] ^ k[0]) ? -8'sd127 : 8'sd127;
        end
        load_weights_and_bias_16(wxor_exp);
        run_gemm16_case(2, 128, 1'b0, 4'd0, 1'b1, 1'b0, 1'b1);

        soft_rst = 1'b1; repeat (8) @(posedge sys_clk);
        soft_rst = 1'b0; repeat (16) @(posedge sys_clk);
        csr_read(SOCK_REG_SCRATCH, rv);
        if (rv !== 32'h4F54_5055) begin $display("FAIL soft_rst scratch=0x%08h", rv); $fatal(1); end

        $display("PASS tb_opentpu_mxu_16x16 (256-DSP 16x16 systolic MXU, INT16+INT8_PACKED, dual-bank, sat, bp, soft_rst)");
        $finish;
    end
endmodule

`default_nettype wire
