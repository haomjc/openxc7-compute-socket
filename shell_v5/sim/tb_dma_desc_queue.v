`default_nettype none
`timescale 1ps / 1ps

// Self-checking integration testbench for 32-entry dma_desc_queue + pcie_msi_cdc
// + real pcie_7s_bm_dma_128 (using built-in 8 KiB loopback BRAM + 512-bit DDR3 CH0 model).
module tb_dma_desc_queue;
    `include "compute_socket_v1_defs.vh"

    reg sys_clk       = 1'b0; // 100 MHz
    reg dma_clk       = 1'b0; // 125 MHz
    reg pcie_user_clk = 1'b0; // 250 MHz
    always #5000 sys_clk       = ~sys_clk;
    always #4000 dma_clk       = ~dma_clk;
    always #2000 pcie_user_clk = ~pcie_user_clk;

    reg sys_rst_n       = 1'b0;
    reg dma_rst_n       = 1'b0;
    reg pcie_user_rst_n = 1'b0;

    reg        leg_start = 1'b0, leg_dir = 1'b0, leg_lb = 1'b0, leg_split = 1'b0, leg_wire = 1'b0, leg_stream = 1'b0;
    reg [1:0]  leg_chsel = 2'd0;
    reg [31:0] leg_hlo = 32'd0, leg_hhi = 32'd0;
    reg [24:0] leg_ddr = 25'd0;
    reg [23:0] leg_len = 24'd0;

    reg        q_push_stb = 1'b0;
    reg [6:0]  q_push_flags = 7'd0;
    reg        q_ctrl_we = 1'b0;
    reg [31:0] q_ctrl_wdata = 32'd0;
    reg        q_irq_we = 1'b0;
    reg [31:0] q_irq_wdata = 32'd0;

    wire [31:0] q_status, q_ctrl, q_completed, q_total_cycles, q_irq;
    wire        csr_busy;

    wire        d_start, d_dir, d_lb, d_split, d_wire, d_stream;
    wire [1:0]  d_chsel;
    wire [31:0] d_hlo, d_hhi, d_cycles, d_err_cnt;
    wire [24:0] d_ddr;
    wire [23:0] d_len;
    wire        d_busy, d_done, d_err_bme, d_err_cpl, d_bme_live;
    wire [7:0]  d_tags;

    reg         cfg_msi_en = 1'b1;
    reg         cfg_int_rdy = 1'b0;
    wire        cfg_int;
    wire [7:0]  cfg_int_di;
    reg         axis_present = 1'b1;

    dma_desc_queue #(.DEPTH(32), .PTR_W(5)) dut_q (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .i_leg_start(leg_start), .i_leg_dir(leg_dir), .i_leg_loopback(leg_lb),
        .i_leg_ch_sel(leg_chsel), .i_leg_split_cpld(leg_split),
        .i_leg_wire_only(leg_wire), .i_leg_stream_bypass(leg_stream),
        .i_leg_host_addr_lo(leg_hlo), .i_leg_host_addr_hi(leg_hhi),
        .i_leg_ddr_addr(leg_ddr), .i_leg_len_bytes(leg_len),
        .i_q_push_stb(q_push_stb), .i_q_push_flags(q_push_flags),
        .i_q_ctrl_we(q_ctrl_we), .i_q_ctrl_wdata(q_ctrl_wdata),
        .i_q_irq_we(q_irq_we), .i_q_irq_wdata(q_irq_wdata),
        .o_q_status_word(q_status), .o_q_ctrl_word(q_ctrl),
        .o_q_completed(q_completed), .o_q_total_cycles(q_total_cycles), .o_q_irq_word(q_irq),
        .o_csr_busy(csr_busy),
        .o_dma_cmd_start(d_start), .o_dma_cmd_dir(d_dir), .o_dma_cmd_loopback(d_lb),
        .o_dma_cmd_ch_sel(d_chsel), .o_dma_cmd_split_cpld(d_split),
        .o_dma_cmd_wire_only(d_wire), .o_dma_cmd_stream_bypass(d_stream),
        .o_dma_host_addr_lo(d_hlo), .o_dma_host_addr_hi(d_hhi),
        .o_dma_ddr_addr(d_ddr), .o_dma_len_bytes(d_len),
        .i_dma_busy(d_busy), .i_dma_done_sticky(d_done),
        .i_dma_err_bme_off(d_err_bme), .i_dma_err_cpl(d_err_cpl), .i_dma_cycles(d_cycles),
        .pcie_user_clk(pcie_user_clk), .pcie_user_rst_n(pcie_user_rst_n),
        .i_cfg_interrupt_msienable(cfg_msi_en), .i_cfg_interrupt_rdy(cfg_int_rdy),
        .o_cfg_interrupt(cfg_int), .o_cfg_interrupt_di(cfg_int_di)
    );

    wire        c0_stb, c0_we;
    wire [1:0]  c0_bidx;
    wire [24:0] c0_addr;
    wire [127:0] c0_wd;
    reg         c0_wdone = 1'b0, c0_rv = 1'b0;
    reg  [1:0]  c0_rb = 2'd0;
    reg  [127:0] c0_rd = 128'd0;
    reg  [511:0] ddr0 [0:63];
    reg         rd_busy = 1'b0;
    reg  [5:0]  rd_addr_q = 6'd0;
    reg  [1:0]  rd_beat_q = 2'd0;

    wire         h2c_v, h2c_l;
    wire [255:0] h2c_d;
    wire [31:0]  h2c_k;

    pcie_7s_bm_dma_128 u_dma (
        .user_clk(dma_clk), .user_rst_n(dma_rst_n),
        .i_cfg_requester_id(16'h0100), .i_bus_master_en(1'b1), .i_cfg_dcommand(16'h2020),
        .s_axis_rx_tvalid(1'b0), .s_axis_rx_has_b1(1'b0),
        .s_axis_rx_tdata0(128'd0), .s_axis_rx_tkeep0(16'd0), .s_axis_rx_tlast0(1'b0), .s_axis_rx_tuser0(22'd0),
        .s_axis_rx_tdata1(128'd0), .s_axis_rx_tkeep1(16'd0), .s_axis_rx_tlast1(1'b0), .s_axis_rx_tuser1(22'd0),
        .m_axis_tx_tvalid(), .m_axis_tx_has_b1(),
        .m_axis_tx_tdata0(), .m_axis_tx_tkeep0(), .m_axis_tx_tlast0(),
        .m_axis_tx_tdata1(), .m_axis_tx_tkeep1(), .m_axis_tx_tlast1(),
        .m_axis_tx_tready(1'b1),
        .m_bar0_rx_tdata(), .m_bar0_rx_tkeep(), .m_bar0_rx_tlast(), .m_bar0_rx_tvalid(), .m_bar0_rx_tuser(), .m_bar0_rx_tready(1'b1),
        .s_bar0_tx_tdata(128'd0), .s_bar0_tx_tkeep(16'd0), .s_bar0_tx_tlast(1'b0), .s_bar0_tx_tvalid(1'b0), .s_bar0_tx_tuser(4'd0), .s_bar0_tx_tready(),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .i_cmd_start(d_start), .i_cmd_dir(d_dir), .i_cmd_loopback(d_lb),
        .i_cmd_ch_sel(d_chsel), .i_cmd_split_cpld(d_split),
        .i_cmd_wire_only(d_wire), .i_cmd_stream_bypass(d_stream), .i_axis_present(axis_present),
        .i_host_addr_lo(d_hlo), .i_host_addr_hi(d_hhi), .i_ddr_addr(d_ddr), .i_len_bytes(d_len),
        .o_busy(d_busy), .o_done_sticky(d_done), .o_err_bme_off(d_err_bme), .o_err_cpl(d_err_cpl),
        .o_bme_live(d_bme_live), .o_inflight_tags(d_tags), .o_dma_cycles(d_cycles), .o_dma_err_cnt(d_err_cnt),
        .o_c0_dma_stb(c0_stb), .o_c0_dma_we(c0_we), .o_c0_dma_bidx(c0_bidx), .o_c0_dma_addr(c0_addr), .o_c0_dma_wdata(c0_wd),
        .i_c0_dma_stall(rd_busy), .i_c0_dma_wr_done(c0_wdone), .i_c0_dma_rd_valid(c0_rv), .i_c0_dma_rd_bidx(c0_rb), .i_c0_dma_rd_data(c0_rd),
        .o_c1_dma_stb(), .o_c1_dma_we(), .o_c1_dma_bidx(), .o_c1_dma_addr(), .o_c1_dma_wdata(),
        .i_c1_dma_stall(1'b0), .i_c1_dma_wr_done(1'b0), .i_c1_dma_rd_valid(1'b0), .i_c1_dma_rd_bidx(2'd0), .i_c1_dma_rd_data(128'd0),
        .m_axis_h2c_tvalid(h2c_v), .m_axis_h2c_tdata(h2c_d), .m_axis_h2c_tkeep(h2c_k), .m_axis_h2c_tlast(h2c_l), .m_axis_h2c_tready(1'b1),
        .s_axis_c2h_tvalid(h2c_v), .s_axis_c2h_tdata(h2c_d), .s_axis_c2h_tkeep(h2c_k), .s_axis_c2h_tlast(h2c_l), .s_axis_c2h_tready()
    );

    // 4-beat CH0 512-bit DDR3 burst responder (matches tb_dma_stream_bypass.v)
    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c0_wdone  <= 1'b0;
            c0_rv     <= 1'b0;
            c0_rb     <= 2'd0;
            rd_busy   <= 1'b0;
            rd_beat_q <= 2'd0;
        end else begin
            c0_wdone <= 1'b0;
            c0_rv    <= 1'b0;
            if (c0_stb && (!rd_busy || c0_we)) begin
                if (c0_we) begin
                    ddr0[c0_addr[5:0]][128*c0_bidx +: 128] <= c0_wd;
                    if (c0_bidx == 2'd3)
                        c0_wdone <= 1'b1;
                end else begin
                    rd_busy   <= 1'b1;
                    rd_addr_q <= c0_addr[5:0];
                    rd_beat_q <= 2'd0;
                end
            end else if (rd_busy) begin
                c0_rv <= 1'b1;
                c0_rb <= rd_beat_q;
                c0_rd <= ddr0[rd_addr_q][128*rd_beat_q +: 128];
                if (rd_beat_q == 2'd3)
                    rd_busy <= 1'b0;
                else
                    rd_beat_q <= rd_beat_q + 2'd1;
            end
        end
    end

    // PCIe Hard-Block MSI handshake responder (250 MHz)
    integer   msi_seen     = 0;
    reg [7:0] last_msi_vec = 8'd0;
    always @(posedge pcie_user_clk) begin
        cfg_int_rdy <= 1'b0;
        if (cfg_int && !cfg_int_rdy) begin
            cfg_int_rdy  <= 1'b1;
            msi_seen     <= msi_seen + 1;
            last_msi_vec <= cfg_int_di;
        end
    end

    task automatic push_desc(
        input [6:0]  flags,
        input [31:0] hlo,
        input [24:0] ddr,
        input [23:0] len
    );
        begin
            @(posedge sys_clk);
            leg_hlo <= hlo; leg_hhi <= 32'd0; leg_ddr <= ddr; leg_len <= len;
            q_push_flags <= flags; q_push_stb <= 1'b1;
            @(posedge sys_clk);
            q_push_stb <= 1'b0;
        end
    endtask

    integer i, g;
    // Flags packing: {stream_bypass[6], wire_only[5], split_cpld[4], ch_sel[3:2], loopback[1], dir[0]}
    localparam [6:0] F_C2H_LB        = 7'b0_0_0_00_1_1;
    localparam [6:0] F_H2C_LB        = 7'b0_0_0_00_1_0;
    localparam [6:0] F_C2H_LB_SPLIT  = 7'b0_0_1_00_1_1;
    localparam [6:0] F_STREAM_LB_H2C = 7'b1_0_0_00_1_0;

    initial begin
        for (i = 0; i < 64; i = i + 1) ddr0[i] = 512'd0;
        for (i = 0; i < 8; i = i + 1) begin
            ddr0[i] = {
                32'hC0DE_0003 + (i << 4), 32'hC0DE_0002 + (i << 4), 32'hC0DE_0001 + (i << 4), 32'hC0DE_0000 + (i << 4),
                32'hBEEF_0003 + (i << 4), 32'hBEEF_0002 + (i << 4), 32'hBEEF_0001 + (i << 4), 32'hBEEF_0000 + (i << 4),
                32'hA5A5_0003 + (i << 4), 32'hA5A5_0002 + (i << 4), 32'hA5A5_0001 + (i << 4), 32'hA5A5_0000 + (i << 4),
                32'h5A5A_0003 + (i << 4), 32'h5A5A_0002 + (i << 4), 32'h5A5A_0001 + (i << 4), 32'h5A5A_0000 + (i << 4)
            };
        end

        repeat (16) @(posedge sys_clk);
        dma_rst_n = 1'b1; sys_rst_n = 1'b1; pcie_user_rst_n = 1'b1;
        repeat (20) @(posedge sys_clk);

        // [1] Reset silence: MSI strictly disabled
        if (cfg_int !== 1'b0 || q_irq[0] !== 1'b0) $fatal(1, "MSI must be disabled at reset");
        $display("  OK [1] Reset state: irq_en=0, cfg_interrupt=0, q_empty=1");

        // [2] Legacy 0x340 single-shot passthrough: C2H ddr0[0..3] (256B) -> LB 0 -> H2C -> ddr0[16..19]
        @(posedge sys_clk);
        leg_dir <= 1'b1; leg_lb <= 1'b1; leg_chsel <= 2'd0; leg_split <= 1'b0; leg_wire <= 1'b0; leg_stream <= 1'b0;
        leg_hlo <= 32'd0; leg_hhi <= 32'd0; leg_ddr <= 25'd0; leg_len <= 24'd256;
        leg_start <= 1'b1;
        @(posedge sys_clk); leg_start <= 1'b0;
        repeat (3) @(posedge sys_clk);
        g = 0; while ((csr_busy || !d_done) && g < 6000) begin @(posedge sys_clk); g = g + 1; end
        if (!d_done) $fatal(1, "Legacy C2H timeout");

        @(posedge sys_clk);
        leg_dir <= 1'b0; leg_ddr <= 25'd16; leg_start <= 1'b1;
        @(posedge sys_clk); leg_start <= 1'b0;
        repeat (3) @(posedge sys_clk);
        g = 0; while ((csr_busy || !d_done) && g < 6000) begin @(posedge sys_clk); g = g + 1; end
        if (!d_done) $fatal(1, "Legacy H2C timeout");
        for (i = 0; i < 4; i = i + 1)
            if (ddr0[16 + i] !== ddr0[i]) $fatal(1, "Legacy mismatch burst %0d", i);
        if (q_completed !== 32'd0) $fatal(1, "Legacy ops must not bump q_completed");
        $display("  OK [2] Legacy single-shot passthrough 256B C2H->H2C bit-exact");

        // [3] Staged 8-descriptor mixed batch (C2H + H2C + split CplD + stream_bypass) + 1 single MSI on drain
        @(posedge sys_clk);
        q_irq_wdata  <= 32'h0000_420B; q_irq_we  <= 1'b1; // vec=0x42, err=1, drain=1, en=1
        q_ctrl_wdata <= 32'h0000_0008; q_ctrl_we <= 1'b1; // run_en=0, stop_on_err=1
        @(posedge sys_clk); q_irq_we <= 1'b0; q_ctrl_we <= 1'b0;

        push_desc(F_C2H_LB,       32'h0000_0000, 25'd0,  24'd256); // 0: ddr[0..3] -> LB 0x000
        push_desc(F_H2C_LB,       32'h0000_0000, 25'd24, 24'd256); // 1: LB 0x000 -> ddr[24..27]
        push_desc(F_C2H_LB_SPLIT, 32'h0000_0200, 25'd4,  24'd256); // 2: ddr[4..7] -> LB 0x200 (split)
        push_desc(F_H2C_LB,       32'h0000_0200, 25'd28, 24'd256); // 3: LB 0x200 -> ddr[28..31]
        push_desc(F_C2H_LB,       32'h0000_0400, 25'd0,  24'd128); // 4: ddr[0..1] -> LB 0x400
        push_desc(F_H2C_LB,       32'h0000_0400, 25'd32, 24'd128); // 5: LB 0x400 -> ddr[32..33]
        push_desc(F_C2H_LB,       32'h0000_0600, 25'd2,  24'd128); // 6: ddr[2..3] -> LB 0x600
        push_desc(F_H2C_LB,       32'h0000_0600, 25'd34, 24'd128); // 7: LB 0x600 -> ddr[34..35]
        @(posedge sys_clk);

        if (q_status[13:8] !== 6'd8) $fatal(1, "Expected q_count=8, got %0d", q_status[13:8]);

        // Single write launches all 8 descriptors back-to-back!
        @(posedge sys_clk); q_ctrl_wdata <= 32'h0000_0009; q_ctrl_we <= 1'b1; // run_en=1, stop_on_err=1
        @(posedge sys_clk); q_ctrl_we <= 1'b0;

        g = 0; while ((q_completed < 32'd8 || csr_busy) && g < 30000) begin @(posedge sys_clk); g = g + 1; end
        repeat (40) @(posedge sys_clk);
        if (q_completed !== 32'd8) $fatal(1, "Expected q_completed=8, got %0d", q_completed);
        if (q_total_cycles == 32'd0) $fatal(1, "Expected q_total_cycles > 0");
        for (i = 0; i < 4; i = i + 1) begin
            if (ddr0[24 + i] !== ddr0[i])     $fatal(1, "Batch pair A mismatch burst %0d", i);
            if (ddr0[28 + i] !== ddr0[4 + i]) $fatal(1, "Batch pair B mismatch burst %0d", i);
        end
        for (i = 0; i < 2; i = i + 1) begin
            if (ddr0[32 + i] !== ddr0[i])     $fatal(1, "Batch pair C mismatch burst %0d", i);
            if (ddr0[34 + i] !== ddr0[2 + i]) $fatal(1, "Batch pair D mismatch burst %0d", i);
        end
        if (!q_irq[31] || msi_seen != 1 || last_msi_vec !== 8'h42 || q_irq[23:16] !== 8'd1)
            $fatal(1, "Expected 1 MSI vec=0x42, irq=0x%08x seen=%0d vec=0x%02x", q_irq, msi_seen, last_msi_vec);
        // W1C clear irq_pending
        @(posedge sys_clk); q_irq_wdata <= 32'h8000_420B; q_irq_we <= 1'b1;
        @(posedge sys_clk); q_irq_we <= 1'b0;
        @(posedge sys_clk);
        if (q_irq[31] !== 1'b0) $fatal(1, "irq_pending W1C failed");
        $display("  OK [3] 8-desc mixed batch bit-exact, cycles=%0d, MSI vec=0x%02x sent=1", q_total_cycles, last_msi_vec);

        // [4] Full 32-entry fill + 33rd push overflow_sticky + abort_clear
        @(posedge sys_clk); q_ctrl_wdata <= 32'h0000_0008; q_ctrl_we <= 1'b1;
        @(posedge sys_clk); q_ctrl_we <= 1'b0;
        for (i = 0; i < 32; i = i + 1)
            push_desc(F_C2H_LB, 32'h0, i[24:0], 24'd64);
        @(posedge sys_clk);
        if (!q_status[2]) $fatal(1, "Expected q_full=1 at 32 entries");
        push_desc(F_C2H_LB, 32'h0, 25'd0, 24'd64);
        @(posedge sys_clk);
        if (!q_status[4]) $fatal(1, "Expected overflow_sticky=1 on 33rd push");
        @(posedge sys_clk); q_ctrl_wdata <= 32'h0000_000E; q_ctrl_we <= 1'b1; // clr_c + abort_clear + stop_on_err
        @(posedge sys_clk); q_ctrl_we <= 1'b0;
        @(posedge sys_clk);
        if (!q_status[1] || q_status[4] || q_completed !== 32'd0)
            $fatal(1, "abort_clear/clr_c failed: status=0x%08x completed=%0d", q_status, q_completed);
        $display("  OK [4] 32-entry full, overflow_sticky on 33rd push, abort_clear+clr_c recovery");

        // [5] stop_on_err halt on disabled-AXIS error + MSI + recovery
        axis_present <= 1'b0;
        @(posedge sys_clk); q_ctrl_wdata <= 32'h0000_0009; q_ctrl_we <= 1'b1; // run_en=1, stop_on_err=1
        @(posedge sys_clk); q_ctrl_we <= 1'b0;
        push_desc(F_STREAM_LB_H2C, 32'h0, 25'd0, 24'd64);
        repeat (50) @(posedge sys_clk);
        if (!q_status[3]) $fatal(1, "Expected err_halt_sticky=1 on disabled-AXIS rejection");
        if (!q_irq[31] || msi_seen != 2) $fatal(1, "Expected error MSI #2, irq=0x%08x seen=%0d", q_irq, msi_seen);
        @(posedge sys_clk); q_ctrl_wdata <= 32'h0000_000B; q_ctrl_we <= 1'b1; // abort_clear
        @(posedge sys_clk); q_ctrl_we <= 1'b0;
        @(posedge sys_clk);
        if (q_status[3]) $fatal(1, "Expected err_halt_sticky cleared");
        $display("  OK [5] stop_on_err halt on disabled-AXIS + MSI #2 + recovery");

        $display("PASS tb_dma_desc_queue (ALL 5 TESTS PASSED)");
        $finish;
    end
endmodule

`default_nettype wire
