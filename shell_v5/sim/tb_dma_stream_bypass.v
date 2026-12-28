`default_nettype none
`timescale 1ps / 1ps

// End-to-End Plane 3 AXIS-256 Stream Bypass Simulation
// Wires REAL pcie_7s_bm_dma_128 (internal 8 KiB dual-beat BRAM loopback responder)
//     + REAL compute_socket_csr_cdc
//     + REAL compute_socket_axis_cdc #(.ENABLE(1))
//     + REAL stream_xform_256_v1 (compute_kernel_top)
//     + CH0 128b x 4-beat DDR3 stub
// across 3 asynchronous clock domains (dma_clk=125 MHz, sys_clk=133.333 MHz, comp_clk=200 MHz).
module tb_dma_stream_bypass;
    `include "compute_socket_v1_defs.vh"

    reg dma_clk  = 1'b0;
    reg sys_clk  = 1'b0;
    reg comp_clk = 1'b0;
    always #4000 dma_clk  = ~dma_clk;  // 125.000 MHz
    always #3750 sys_clk  = ~sys_clk;  // 133.333 MHz
    always #2500 comp_clk = ~comp_clk; // 200.000 MHz

    reg dma_rst_n = 1'b0;
    reg sys_rst_n = 1'b0;

    // DMA command interface
    reg         cmd_start = 1'b0, cmd_dir = 1'b0, cmd_lb = 1'b1, cmd_split = 1'b0, cmd_wire = 1'b0, cmd_stream = 1'b0;
    reg         axis_present = 1'b1;
    reg  [1:0]  cmd_ch_sel = 2'd0;
    reg  [31:0] host_lo = 32'd0, host_hi = 32'd0;
    reg  [24:0] ddr_addr = 25'd0;
    reg  [23:0] len_bytes = 24'd0;
    wire        dma_busy, dma_done, dma_err_bme, dma_err_cpl, dma_bme_live;
    wire [7:0]  dma_inflight_tags;
    wire [31:0] dma_cycles, dma_err_cnt;

    // CH0 DDR3 DMA stub interface
    wire         c0_dma_stb, c0_dma_we;
    wire [1:0]   c0_dma_bidx;
    wire [24:0]  c0_dma_addr;
    wire [127:0] c0_dma_wdata;
    reg          c0_dma_wr_done = 1'b0, c0_dma_rd_valid = 1'b0;
    reg  [1:0]   c0_dma_rd_bidx = 2'd0;
    reg  [127:0] c0_dma_rd_data = 128'd0;
    integer      c0_dma_stb_cnt = 0;

    // Simple CH0 512-bit DDR3 burst memory (256 bursts = 16 KiB)
    reg [511:0] ddr0 [0:255];
    reg         rd_busy = 1'b0;
    reg [24:0]  rd_addr_q = 25'd0;
    reg [1:0]   rd_beat_q = 2'd0;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c0_dma_wr_done  <= 1'b0;
            c0_dma_rd_valid <= 1'b0;
            c0_dma_rd_bidx  <= 2'd0;
            rd_busy         <= 1'b0;
            rd_beat_q       <= 2'd0;
            c0_dma_stb_cnt  <= 0;
        end else begin
            c0_dma_wr_done  <= 1'b0;
            c0_dma_rd_valid <= 1'b0;
            if (c0_dma_stb && (!rd_busy || c0_dma_we)) begin
                c0_dma_stb_cnt <= c0_dma_stb_cnt + 1;
                if (c0_dma_we) begin
                    ddr0[c0_dma_addr[7:0]][128*c0_dma_bidx +: 128] <= c0_dma_wdata;
                    if (c0_dma_bidx == 2'd3)
                        c0_dma_wr_done <= 1'b1;
                end else begin
                    // Queue 4-beat read return (wait until idle; simple 1-burst-at-a-time stall)
                    rd_busy   <= 1'b1;
                    rd_addr_q <= c0_dma_addr;
                    rd_beat_q <= 2'd0;
                end
            end else if (rd_busy) begin
                c0_dma_rd_valid <= 1'b1;
                c0_dma_rd_bidx  <= rd_beat_q;
                c0_dma_rd_data  <= ddr0[rd_addr_q[7:0]][128*rd_beat_q +: 128];
                if (rd_beat_q == 2'd3)
                    rd_busy <= 1'b0;
                else
                    rd_beat_q <= rd_beat_q + 2'd1;
            end
        end
    end

    // Plane 3 AXIS-256 wires
    wire         h2c_tvalid, h2c_tlast, h2c_tready;
    wire [255:0] h2c_tdata;
    wire [31:0]  h2c_tkeep;
    wire         c2h_tvalid, c2h_tlast, c2h_tready;
    wire [255:0] c2h_tdata;
    wire [31:0]  c2h_tkeep;

    wire         k_s_axis_valid, k_s_axis_last, k_s_axis_ready;
    wire [255:0] k_s_axis_data;
    wire [31:0]  k_s_axis_keep;
    wire         k_m_axis_valid, k_m_axis_last, k_m_axis_ready;
    wire [255:0] k_m_axis_data;
    wire [31:0]  k_m_axis_keep;
    wire         axis_quiescent;

    // Socket CSR CDC wires
    reg         sys_csr_req = 1'b0, sys_csr_we = 1'b0;
    reg  [10:0] sys_csr_addr = 11'd0;
    reg  [31:0] sys_csr_wdata = 32'd0;
    wire        sys_csr_ack;
    wire [31:0] sys_csr_rdata;
    wire        comp_rst_n;
    wire        k_csr_req, k_csr_we, k_csr_ack;
    wire [10:0] k_csr_addr;
    wire [31:0] k_csr_wdata, k_csr_rdata;

    pcie_7s_bm_dma_128 u_dma (
        .user_clk           (dma_clk),
        .user_rst_n         (dma_rst_n),
        .i_cfg_requester_id (16'h0100),
        .i_bus_master_en    (1'b1),
        .i_cfg_dcommand     (16'h2020), // MPS=256B, MRRS=512B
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
        .i_cmd_ch_sel       (cmd_ch_sel),
        .i_cmd_split_cpld   (cmd_split),
        .i_cmd_wire_only    (cmd_wire),
        .i_cmd_stream_bypass(cmd_stream),
        .i_axis_present     (axis_present),
        .i_host_addr_lo     (host_lo),
        .i_host_addr_hi     (host_hi),
        .i_ddr_addr         (ddr_addr),
        .i_len_bytes        (len_bytes),
        .o_busy             (dma_busy),
        .o_done_sticky      (dma_done),
        .o_err_bme_off      (dma_err_bme),
        .o_err_cpl          (dma_err_cpl),
        .o_bme_live         (dma_bme_live),
        .o_inflight_tags    (dma_inflight_tags),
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
        .o_c1_dma_stb       (),
        .o_c1_dma_we        (),
        .o_c1_dma_bidx      (),
        .o_c1_dma_addr      (),
        .o_c1_dma_wdata     (),
        .i_c1_dma_stall     (1'b0),
        .i_c1_dma_wr_done   (1'b0),
        .i_c1_dma_rd_valid  (1'b0),
        .i_c1_dma_rd_bidx   (2'd0),
        .i_c1_dma_rd_data   (128'd0),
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
        .i_soft_rst        (1'b0),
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
        .o_axis_quiescent (axis_quiescent),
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
        .o_k_s_axis_valid (k_s_axis_valid),
        .o_k_s_axis_data  (k_s_axis_data),
        .o_k_s_axis_keep  (k_s_axis_keep),
        .o_k_s_axis_last  (k_s_axis_last),
        .i_k_s_axis_ready (k_s_axis_ready),
        .i_k_m_axis_valid (k_m_axis_valid),
        .i_k_m_axis_data  (k_m_axis_data),
        .i_k_m_axis_keep  (k_m_axis_keep),
        .i_k_m_axis_last  (k_m_axis_last),
        .o_k_m_axis_ready (k_m_axis_ready)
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
        .i_s_axis_valid (k_s_axis_valid),
        .i_s_axis_data  (k_s_axis_data),
        .i_s_axis_keep  (k_s_axis_keep),
        .i_s_axis_last  (k_s_axis_last),
        .o_s_axis_ready (k_s_axis_ready),
        .o_m_axis_valid (k_m_axis_valid),
        .o_m_axis_data  (k_m_axis_data),
        .o_m_axis_keep  (k_m_axis_keep),
        .o_m_axis_last  (k_m_axis_last),
        .i_m_axis_ready (k_m_axis_ready)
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
            cmd_dir    <= dir;
            cmd_lb     <= lb;
            cmd_ch_sel <= 2'd0;
            cmd_split  <= split;
            cmd_wire   <= 1'b0;
            cmd_stream <= stream_byp;
            host_lo    <= hlo;
            host_hi    <= 32'd0;
            ddr_addr   <= daddr;
            len_bytes  <= nbytes;
            cmd_start  <= 1'b1;
            @(posedge sys_clk);
            cmd_start  <= 1'b0;
            repeat (2) @(posedge sys_clk);
            g = 0;
            while ((dma_busy || !dma_done) && g < 12000) begin @(posedge sys_clk); g = g + 1; end
            if (!dma_done) begin
                $display("FATAL DMA timeout dir=%0d split=%0d stream=%0d len=%0d", dir, split, stream_byp, nbytes);
                $fatal(1);
            end
        end
    endtask

    integer tc, nb_burst, b, lane, s0, s1;
    reg signed [15:0] inv, exp_v, got_v;
    reg signed [31:0] p32;
    reg [31:0] xor_exp, got_bin, got_bout, got_pkts, got_xor, rv;
    integer tlen;
    reg     tsplit;

    initial begin
        for (b = 0; b < 256; b = b + 1) ddr0[b] = 512'd0;
        repeat (16) @(posedge sys_clk);
        dma_rst_n = 1'b1;
        sys_rst_n = 1'b1;
        repeat (24) @(posedge sys_clk);

        // (A) DDR3 mode regression (stream_bypass=0): 256B C2H -> LB 0x0000 -> H2C -> ddr0[0x40]
        for (b = 0; b < 4; b = b + 1)
            for (lane = 0; lane < 32; lane = lane + 1)
                ddr0[b][16*lane +: 16] = $signed(((b * 41 + lane * 13) % 307) - 150);
        run_dma(1'b1, 1'b1, 1'b0, 1'b0, 32'h0000_0000, 25'd0, 24'd256);
        if (dma_err_cpl || dma_err_bme) begin $display("FAIL (A) C2H err"); $fatal(1); end
        run_dma(1'b0, 1'b1, 1'b0, 1'b0, 32'h0000_0000, 25'h40, 24'd256);
        if (dma_err_cpl || dma_err_bme) begin $display("FAIL (A) H2C err"); $fatal(1); end
        for (b = 0; b < 4; b = b + 1) begin
            if (ddr0[64 + b] !== ddr0[b]) begin
                $display("FAIL (A) DDR3 regression mismatch b=%0d", b);
                $fatal(1);
            end
        end
        $display("PASS (A) DDR3 mode regression (stream_bypass=0, 256B round-trip)");

        // (B) Plane 3 AXIS-256 Stream Bypass: 64B (split=0), 256B (split=1), 1024B (split=1)
        for (tc = 0; tc < 3; tc = tc + 1) begin
            if (tc == 0) begin tlen = 64;   tsplit = 1'b0; end
            if (tc == 1) begin tlen = 256;  tsplit = 1'b1; end
            if (tc == 2) begin tlen = 1024; tsplit = 1'b1; end
            nb_burst = tlen / 64;

            // Load source payload into DDR3 stub and copy to Host Loopback BRAM 0x0000 via normal C2H
            for (b = 0; b < nb_burst; b = b + 1) begin
                for (lane = 0; lane < 32; lane = lane + 1)
                    ddr0[b][16*lane +: 16] = $signed(((tc * 71 + b * 53 + lane * 19) % 499) - 249);
                ddr0[128 + b] = 512'd0;
            end
            run_dma(1'b1, 1'b1, 1'b0, 1'b0, 32'h0000_0000, 25'd0, tlen);

            // Configure stream_xform_256_v1: SCALE=5, BIAS=19, SHIFT=2
            csr_write(11'h040, 32'd5);
            csr_write(11'h044, 32'd19);
            csr_write(11'h048, 32'd2);
            csr_write(SOCK_REG_CTRL, 32'h0000_0007);

            // H2C Stream Bypass: Host LB 0x0000 -> AXIS-256 -> kernel
            s0 = c0_dma_stb_cnt;
            run_dma(1'b0, 1'b1, tsplit, 1'b1, 32'h0000_0000, 25'd0, tlen);
            if (c0_dma_stb_cnt != s0 || dma_err_cpl) begin
                $display("FAIL (B) H2C bypass touched DDR3 or err len=%0d ddr_delta=%0d err=%b", tlen, c0_dma_stb_cnt - s0, dma_err_cpl);
                $fatal(1);
            end

            // C2H Stream Bypass: kernel -> AXIS-256 -> Host LB 0x0800
            s1 = c0_dma_stb_cnt;
            run_dma(1'b1, 1'b1, 1'b0, 1'b1, 32'h0000_0800, 25'd0, tlen);
            if (c0_dma_stb_cnt != s1 || dma_err_cpl) begin
                $display("FAIL (B) C2H bypass touched DDR3 or err len=%0d ddr_delta=%0d err=%b", tlen, c0_dma_stb_cnt - s1, dma_err_cpl);
                $fatal(1);
            end

            // Read back Host LB 0x0800 via normal H2C to ddr0[128..] and verify bit-exact transform
            run_dma(1'b0, 1'b1, 1'b0, 1'b0, 32'h0000_0800, 25'd128, tlen);
            xor_exp = 32'd0;
            for (b = 0; b < nb_burst; b = b + 1) begin
                reg [255:0] half0, half1;
                half0 = ddr0[128 + b][255:0];
                half1 = ddr0[128 + b][511:256];
                for (lane = 0; lane < 32; lane = lane + 1) begin
                    inv   = $signed(ddr0[b][16*lane +: 16]);
                    p32   = (($signed(inv) * 32'sd5) >>> 2) + 32'sd19;
                    exp_v = p32[15:0];
                    got_v = $signed(ddr0[128 + b][16*lane +: 16]);
                    if (got_v !== exp_v) begin
                        $display("FAIL (B) data mismatch len=%0d b=%0d lane=%0d got=%0d exp=%0d", tlen, b, lane, got_v, exp_v);
                        $fatal(1);
                    end
                end
                xor_exp = xor_exp ^ half0[31:0] ^ half0[63:32] ^ half0[95:64] ^ half0[127:96]
                                  ^ half0[159:128] ^ half0[191:160] ^ half0[223:192] ^ half0[255:224];
                xor_exp = xor_exp ^ half1[31:0] ^ half1[63:32] ^ half1[95:64] ^ half1[127:96]
                                  ^ half1[159:128] ^ half1[191:160] ^ half1[223:192] ^ half1[255:224];
            end

            csr_read(11'h04C, got_bin);
            csr_read(11'h050, got_bout);
            csr_read(11'h054, got_pkts);
            csr_read(11'h058, got_xor);
            if (got_bin !== (tlen / 32) || got_bout !== (tlen / 32) || got_pkts !== 32'd1 || got_xor !== xor_exp) begin
                $display("FAIL (B) stats len=%0d bin=%0d bout=%0d pkts=%0d xor=0x%08h/0x%08h", tlen, got_bin, got_bout, got_pkts, got_xor, xor_exp);
                $fatal(1);
            end
            $display("  OK (B) AXIS-256 bypass len=%0dB split=%0d ddr_strobes=0 xor=0x%08h", tlen, tsplit, got_xor);
        end

        // (C) Disabled-AXIS guard (i_axis_present=0) must fail fast without hanging
        axis_present = 1'b0;
        repeat (4) @(posedge sys_clk);
        run_dma(1'b0, 1'b1, 1'b0, 1'b1, 32'h0000_0000, 25'd0, 24'd64);
        if (!dma_done || !dma_err_cpl || dma_busy || dma_err_cnt !== 32'd1) begin
            $display("FAIL (C) disabled-AXIS guard done=%b err_cpl=%b busy=%b err_cnt=%0d", dma_done, dma_err_cpl, dma_busy, dma_err_cnt);
            $fatal(1);
        end
        $display("PASS (C) Disabled-AXIS guard rejected cleanly without hanging");

        $display("PASS tb_dma_stream_bypass");
        $finish;
    end
endmodule

`default_nettype wire
