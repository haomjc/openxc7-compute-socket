`default_nettype none
`timescale 1ps / 1ps

// Full-SoC Integration Simulation for shell_v5 + Compute Socket v1 + Real Hsiao (72,64) ECC Subsystems
// Verifies:
//   1. Backward-compatible Shell CSRs (0x000 P8D3, 0x044 scratch, 0x364 SOCK, 0x380/0x384 Supervisor)
//      across both PCIe and JTAG transports.
//   2. Compute Socket Discovery Header + vec_mac_512_v1 via BAR0 0x800..0xFFF.
//   3. Concurrent DMA bursts + Compute Socket dual-channel 512b MAC + live 1-bit ECC fault injection
//      -> 0 data mismatches, exact Z[] & DOT_ACC, o_sec_cnt > 0, o_ded_cnt == 0, clean quiescent state.
module tb_soc_v5_socket;
    `include "compute_socket_v1_defs.vh"

    reg sys_clk  = 1'b0;
    reg comp_clk = 1'b0;
    always #3750 sys_clk  = ~sys_clk;  // 133.333 MHz
    always #2500 comp_clk = ~comp_clk; // 200.000 MHz

    reg sys_rst_n = 1'b0;

    // PCIe & JTAG CSR drivers
    reg         pcie_req = 1'b0, pcie_we = 1'b0;
    reg  [11:0] pcie_addr = 12'd0;
    reg  [31:0] pcie_wdata = 32'd0;
    wire        pcie_ack;
    wire [31:0] pcie_rdata;

    reg         jtag_req = 1'b0, jtag_we = 1'b0;
    reg  [11:0] jtag_addr = 12'd0;
    reg  [31:0] jtag_wdata = 32'd0;
    wire        jtag_ack;
    wire [31:0] jtag_rdata;

    // CSR <-> Socket & Supervisor wires
    wire        sock_csr_req, sock_csr_we, sock_csr_ack;
    wire [10:0] sock_csr_addr;
    wire [31:0] sock_csr_wdata, sock_csr_rdata;
    wire        sock_soft_rst, sock_clr_sticky, sock_c0_drain, sock_c1_drain;
    wire        comp_clk_alive, comp_rst_active, sock_timeout_sticky;
    wire        comp_rst_n;
    wire        k_csr_req, k_csr_we, k_csr_ack;
    wire [10:0] k_csr_addr;
    wire [31:0] k_csr_wdata, k_csr_rdata;

    // Compute memory planes
    wire         m0_req_valid, m0_req_we, m0_req_ready, m0_wr_done, m0_rd_valid, m0_rd_ready;
    wire [24:0]  m0_req_addr;
    wire [511:0] m0_req_wdata, m0_rd_data;
    wire         m1_req_valid, m1_req_we, m1_req_ready, m1_wr_done, m1_rd_valid, m1_rd_ready;
    wire [24:0]  m1_req_addr;
    wire [511:0] m1_req_wdata, m1_rd_data;

    // Channel subsystem <-> CDC wires
    wire         c0_sock_en, c0_sock_stb, c0_sock_we, c0_sock_stall, c0_sock_wr_done, c0_sock_rd_valid, c0_sock_quiescent;
    wire [24:0]  c0_sock_addr;
    wire [511:0] c0_sock_wdata, c0_sock_rd_data;
    wire [7:0]   c0_sock_inflight;

    wire         c1_sock_en, c1_sock_stb, c1_sock_we, c1_sock_stall, c1_sock_wr_done, c1_sock_rd_valid, c1_sock_quiescent;
    wire [24:0]  c1_sock_addr;
    wire [511:0] c1_sock_wdata, c1_sock_rd_data;
    wire [7:0]   c1_sock_inflight;

    // DMA test injection signals on CH0 & CH1
    reg          c0_dma_stb = 1'b0, c0_dma_we = 1'b0;
    reg  [1:0]   c0_dma_bidx = 2'd0;
    reg  [24:0]  c0_dma_addr = 25'd0;
    reg  [127:0] c0_dma_wdata = 128'd0;
    wire         c0_dma_stall, c0_dma_wr_done, c0_dma_rd_valid;
    wire [1:0]   c0_dma_rd_bidx;
    wire [127:0] c0_dma_rd_data;

    wire         c0_quiescent, c1_quiescent;
    wire [31:0]  c0_sec_cnt, c1_sec_cnt, c0_ded_cnt, c1_ded_cnt;
    wire [31:0]  c0_buf_rdata, c1_buf_rdata;
    wire         c0_host_done, c1_host_done;
    wire         ecc_en, ecc_clear;
    wire         c0_buf_we, c1_buf_we, ch_buf_rd_sel;
    wire [4:0]   ch_buf_idx;
    wire [31:0]  ch_buf_wdata;
    wire         host_cmd_stb, host_we;
    wire [24:0]  host_addr;
    wire         stress_en;

    // 576-bit DDR3 Wishbone backing models
    wire         c0_wb_cyc, c0_wb_stb, c0_wb_we;
    wire [24:0]  c0_wb_addr;
    wire [575:0] c0_wb_wdata;
    wire [71:0]  c0_wb_sel;
    wire [3:0]   c0_wb_iaux;
    reg          c0_wb_stall = 1'b0, c0_wb_ack = 1'b0;
    reg  [575:0] c0_wb_rdata = 576'd0;
    reg  [3:0]   c0_wb_oaux  = 4'd0;

    wire         c1_wb_cyc, c1_wb_stb, c1_wb_we;
    wire [24:0]  c1_wb_addr;
    wire [575:0] c1_wb_wdata;
    wire [71:0]  c1_wb_sel;
    wire [3:0]   c1_wb_iaux;
    reg          c1_wb_stall = 1'b0, c1_wb_ack = 1'b0;
    reg  [575:0] c1_wb_rdata = 576'd0;
    reg  [3:0]   c1_wb_oaux  = 4'd0;

    wire [31:0] sock_status_word = {
        24'd0, 1'b0, 1'b1, 1'b1,
        c1_sock_quiescent, c0_sock_quiescent,
        sock_timeout_sticky, comp_rst_active, comp_clk_alive
    };

    joint_soc_csr #(
        .ENABLE_CH1 (1),
        .CAPS_WORD  (32'h0803_F26A)
    ) u_csr (
        .clk(sys_clk), .rst_n(sys_rst_n),
        .jtag_req(jtag_req), .jtag_we(jtag_we), .jtag_addr(jtag_addr), .jtag_wdata(jtag_wdata),
        .jtag_ack(jtag_ack), .jtag_rdata(jtag_rdata),
        .pcie_req(pcie_req), .pcie_we(pcie_we), .pcie_addr(pcie_addr), .pcie_wdata(pcie_wdata),
        .pcie_ack(pcie_ack), .pcie_rdata(pcie_rdata),
        .i_pcie_status_word(32'hCAFE_0001), .i_pcie_lanes_word(32'hFFFF_FFFF), .i_pcie_tlp_bdf_word(32'h0000_0200),
        .i_ddr_pll_locked(1'b1), .i_c0_idly(1'b1), .i_c1_idly(1'b1), .i_c0_cal(1'b1), .i_c1_cal(1'b1),
        .i_c0_bist_ever(1'b1), .i_c1_bist_ever(1'b1),
        .i_c0_stress_active(1'b0), .i_c1_stress_active(1'b0),
        .i_c0_quiescent(c0_quiescent), .i_c1_quiescent(c1_quiescent),
        .i_c0_subphase(3'd0), .i_c1_subphase(3'd0), .i_c0_loop_cnt(16'd0), .i_c1_loop_cnt(16'd0),
        .i_c0_verified_bursts(48'd0), .i_c1_verified_bursts(48'd0),
        .i_c0_err_cnt(24'd0), .i_c1_err_cnt(24'd0), .i_c0_err_lane_mask(8'd0), .i_c1_err_lane_mask(8'd0),
        .i_stress_cyc_div256(32'd0),
        .i_c0_sec_cnt(c0_sec_cnt), .i_c1_sec_cnt(c1_sec_cnt),
        .i_c0_ded_cnt(c0_ded_cnt), .i_c1_ded_cnt(c1_ded_cnt),
        .i_c0_ecc_chip_mask(9'd0), .i_c1_ecc_chip_mask(9'd0),
        .i_c0_last_err_info(32'd0), .i_c1_last_err_info(32'd0),
        .i_c0_last_err_addr(25'd0), .i_c1_last_err_addr(25'd0),
        .i_lm73_ack_ok(1'b1), .i_lm73_alert_pin(1'b1), .i_lm73_found_addr(7'h4A),
        .i_lm73_chip_id(16'h0190), .i_lm73_temp_raw(16'h1000),
        .i_diff_gate_seq(16'd1), .i_diff_alive_mask(3'b111), .i_diff_glitch_mask(2'd0),
        .i_diff0_cyc_100ms(32'd20_000_000), .i_diff1_cyc_100ms(32'd20_000_000), .i_pcie250_cyc_100ms(32'd25_000_000),
        .i_smb_busy(1'b0), .i_smb_done(1'b0), .i_smb_ack_ok(1'b0), .i_smb_bus_free(1'b1),
        .i_smb_scl_pin(1'b1), .i_smb_sda_pin(1'b1), .i_smb_err_arb(1'b0), .i_smb_err_to(1'b0),
        .i_smb_last_sniff(8'd0), .i_smb_start_cnt(16'd0), .i_smb_rdata16(16'd0),
        .o_smb_cmd_stb(), .o_smb_cmd_word(),
        .o_stress_en(stress_en), .o_soft_pcie_perst(), .o_soft_ddr_rst(),
        .i_c0_debug1(32'd23), .i_c0_debug2(32'd0), .i_c0_debug3(32'd0),
        .i_c1_debug1(32'd23), .i_c1_debug2(32'd0), .i_c1_debug3(32'd0),
        .o_ecc_en(ecc_en), .o_c0_ecc_inj_en(), .o_c1_ecc_inj_en(),
        .o_ecc_inj_beat(), .o_ecc_inj_xor72(), .o_ecc_stress_scrub_inj(), .o_ecc_clear(ecc_clear),
        .o_st_trig_tog(), .o_st_seed(), .i_st_done_tog(1'b0),
        .i_st_cpld0_dw0(32'd0), .i_st_cpld0_dw1(32'd0), .i_st_cpld0_dw2(32'd0), .i_st_cpld0_dw3(32'd0), .i_st_cpld1_dw3(32'd0),
        .o_c0_buf_we(c0_buf_we), .o_c1_buf_we(c1_buf_we),
        .o_ch_buf_rd_sel(ch_buf_rd_sel), .o_ch_buf_idx(ch_buf_idx), .o_ch_buf_wdata(ch_buf_wdata),
        .i_c0_buf_rdata(c0_buf_rdata), .i_c1_buf_rdata(c1_buf_rdata),
        .o_host_cmd_stb(host_cmd_stb), .o_host_we(host_we), .o_host_addr(host_addr),
        .i_c0_host_done_pulse(c0_host_done), .i_c1_host_done_pulse(c1_host_done),
        .o_bpi_cmd(), .o_bpi_start(), .o_bpi_addr(), .o_bpi_wdata(),
        .i_bpi_rdata(16'd0), .i_bpi_status_reg(16'd0), .i_bpi_busy(1'b0), .i_bpi_done(1'b0), .i_bpi_err(1'b0),
        .o_icap_bootaddr(), .o_icap_armed(), .o_icap_trig_tog(), .i_icap_busy_sync(1'b0), .i_icap_done_tog_sync(1'b0),
        .o_icap_fw_en(), .o_icap_tx_clr(), .o_icap_tx_wr_en(), .o_icap_tx_wr_data(),
        .i_icap_tx_full(1'b0), .i_icap_tx_count(9'd0),
        .o_icap_rx_clr(), .o_icap_rx_rd_en(), .i_icap_rx_rd_data(32'd0), .i_icap_rx_empty(1'b1), .i_icap_rx_count(7'd0),
        .o_icap_rd_start(), .o_icap_rd_count(),
        .i_icap_dpr_busy(1'b0), .i_icap_fw_blocked_sticky(1'b0), .i_icap_last_rd_word(32'd0), .i_icap_dpr_win_word(32'h0100_982D),
        .o_dma_cmd_start(), .o_dma_cmd_dir(), .o_dma_cmd_loopback(), .o_dma_cmd_ch_sel(),
        .o_dma_cmd_split_cpld(), .o_dma_cmd_wire_only(), .o_dma_cmd_stream_bypass(),
        .o_dma_host_addr_lo(), .o_dma_host_addr_hi(), .o_dma_ddr_addr(), .o_dma_len_bytes(),
        .i_dma_busy(1'b0), .i_dma_done_sticky(1'b0), .i_dma_err_bme_off(1'b0), .i_dma_err_cpl(1'b0),
        .i_dma_bme_live(1'b1), .i_dma_inflight_tags(8'd0), .i_dma_cycles(32'd0), .i_dma_err_cnt(32'd0),
        .i_compute_id(SOCK_MAGIC),
        .o_dmaq_push_stb(), .o_dmaq_push_flags(), .o_dmaq_ctrl_we(), .o_dmaq_ctrl_wdata(),
        .o_dmaq_irq_we(), .o_dmaq_irq_wdata(),
        .i_dmaq_status_word(32'd2), .i_dmaq_ctrl_word(32'd9), .i_dmaq_completed(32'd0),
        .i_dmaq_total_cycles(32'd0), .i_dmaq_irq_word(32'd10),
        .o_sock_csr_req(sock_csr_req), .o_sock_csr_we(sock_csr_we),
        .o_sock_csr_addr(sock_csr_addr), .o_sock_csr_wdata(sock_csr_wdata),
        .i_sock_csr_ack(sock_csr_ack), .i_sock_csr_rdata(sock_csr_rdata),
        .o_sock_soft_rst(sock_soft_rst), .o_sock_clr_sticky(sock_clr_sticky),
        .o_sock_c0_drain(sock_c0_drain), .o_sock_c1_drain(sock_c1_drain),
        .o_sock_pr_decouple(),
        .i_sock_status_word(sock_status_word),
        .o_dcmd_rst_val(), .o_dcmd_rst_tog(),
        .i_dcmd_rst_busy_sync(1'b0), .i_dcmd_rst_done_tog_sync(1'b0), .i_dcmd_rst_to_tog_sync(1'b0)
    );

    compute_socket_csr_cdc #(.TIMEOUT_CYCLES(256)) u_sock_csr_cdc (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .i_soft_rst(sock_soft_rst), .i_clr_sticky(sock_clr_sticky),
        .i_mem_quiescent(c0_sock_quiescent && c1_sock_quiescent),
        .i_sys_req(sock_csr_req), .i_sys_we(sock_csr_we),
        .i_sys_addr(sock_csr_addr), .i_sys_wdata(sock_csr_wdata),
        .o_sys_ack(sock_csr_ack), .o_sys_rdata(sock_csr_rdata),
        .o_comp_clk_alive(comp_clk_alive), .o_comp_rst_active(comp_rst_active), .o_timeout_sticky(sock_timeout_sticky),
        .comp_clk(comp_clk), .o_comp_rst_n(comp_rst_n),
        .o_comp_req(k_csr_req), .o_comp_we(k_csr_we),
        .o_comp_addr(k_csr_addr), .o_comp_wdata(k_csr_wdata),
        .i_comp_ack(k_csr_ack), .i_comp_rdata(k_csr_rdata)
    );

    compute_socket_mem_cdc #(.ENABLE(1)) u_sock_c0_cdc (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .comp_clk(comp_clk), .comp_rst_n(comp_rst_n),
        .i_drain_req(sock_soft_rst || sock_c0_drain), .o_sys_quiescent(),
        .i_req_valid(m0_req_valid), .i_req_we(m0_req_we), .i_req_addr(m0_req_addr), .i_req_wdata(m0_req_wdata),
        .o_req_ready(m0_req_ready), .o_wr_done(m0_wr_done), .o_rd_valid(m0_rd_valid), .o_rd_data(m0_rd_data), .i_rd_ready(m0_rd_ready),
        .o_sys_en(c0_sock_en), .o_sys_stb(c0_sock_stb), .o_sys_we(c0_sock_we), .o_sys_addr(c0_sock_addr), .o_sys_wdata(c0_sock_wdata),
        .i_sys_stall(c0_sock_stall), .i_sys_wr_done(c0_sock_wr_done), .i_sys_rd_valid(c0_sock_rd_valid), .i_sys_rd_data(c0_sock_rd_data),
        .i_sys_inflight(c0_sock_inflight)
    );

    compute_socket_mem_cdc #(.ENABLE(1)) u_sock_c1_cdc (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .comp_clk(comp_clk), .comp_rst_n(comp_rst_n),
        .i_drain_req(sock_soft_rst || sock_c1_drain), .o_sys_quiescent(),
        .i_req_valid(m1_req_valid), .i_req_we(m1_req_we), .i_req_addr(m1_req_addr), .i_req_wdata(m1_req_wdata),
        .o_req_ready(m1_req_ready), .o_wr_done(m1_wr_done), .o_rd_valid(m1_rd_valid), .o_rd_data(m1_rd_data), .i_rd_ready(m1_rd_ready),
        .o_sys_en(c1_sock_en), .o_sys_stb(c1_sock_stb), .o_sys_we(c1_sock_we), .o_sys_addr(c1_sock_addr), .o_sys_wdata(c1_sock_wdata),
        .i_sys_stall(c1_sock_stall), .i_sys_wr_done(c1_sock_wr_done), .i_sys_rd_valid(c1_sock_rd_valid), .i_sys_rd_data(c1_sock_rd_data),
        .i_sys_inflight(c1_sock_inflight)
    );

    compute_kernel_top u_compute_zone (
        .clk(comp_clk), .rst_n(comp_rst_n),
        .i_csr_req(k_csr_req), .i_csr_we(k_csr_we), .i_csr_addr(k_csr_addr), .i_csr_wdata(k_csr_wdata),
        .o_csr_ack(k_csr_ack), .o_csr_rdata(k_csr_rdata),
        .o_m0_req_valid(m0_req_valid), .o_m0_req_we(m0_req_we), .o_m0_req_addr(m0_req_addr), .o_m0_req_wdata(m0_req_wdata),
        .i_m0_req_ready(m0_req_ready), .i_m0_wr_done(m0_wr_done), .i_m0_rd_valid(m0_rd_valid), .i_m0_rd_data(m0_rd_data), .o_m0_rd_ready(m0_rd_ready),
        .o_m1_req_valid(m1_req_valid), .o_m1_req_we(m1_req_we), .o_m1_req_addr(m1_req_addr), .o_m1_req_wdata(m1_req_wdata),
        .i_m1_req_ready(m1_req_ready), .i_m1_wr_done(m1_wr_done), .i_m1_rd_valid(m1_rd_valid), .i_m1_rd_data(m1_rd_data), .o_m1_rd_ready(m1_rd_ready),
        .i_s_axis_valid(1'b0), .i_s_axis_data(256'd0), .i_s_axis_keep(32'd0), .i_s_axis_last(1'b0),
        .o_s_axis_ready(), .o_m_axis_valid(), .o_m_axis_data(), .o_m_axis_keep(), .o_m_axis_last(), .i_m_axis_ready(1'b1)
    );

    ddr3_ch_ecc_subsystem #(.CH_SALT(1'b0)) u_ch0 (
        .clk(sys_clk), .rst_n(sys_rst_n), .i_calib_ready(1'b1), .i_bist_ever(1'b1), .i_stress_en(stress_en),
        .i_ecc_en(ecc_en), .i_ecc_inj_en(1'b0), .i_ecc_inj_beat(3'd0), .i_ecc_inj_xor72(72'd0),
        .i_ecc_stress_scrub_inj(1'b0), .i_ecc_clear(ecc_clear),
        .i_buf_we(c0_buf_we), .i_buf_rd_sel(ch_buf_rd_sel), .i_buf_idx(ch_buf_idx), .i_buf_wdata(ch_buf_wdata), .o_buf_rdata(c0_buf_rdata),
        .i_host_cmd_stb(host_cmd_stb), .i_host_we(host_we), .i_host_addr(host_addr), .o_host_done_pulse(c0_host_done),
        .o_quiescent(c0_quiescent),
        .i_dma_stb(c0_dma_stb), .i_dma_we(c0_dma_we), .i_dma_bidx(c0_dma_bidx), .i_dma_addr(c0_dma_addr), .i_dma_wdata(c0_dma_wdata),
        .o_dma_stall(c0_dma_stall), .o_dma_wr_done(c0_dma_wr_done), .o_dma_rd_valid(c0_dma_rd_valid), .o_dma_rd_bidx(c0_dma_rd_bidx), .o_dma_rd_data(c0_dma_rd_data),
        .i_sock_en(c0_sock_en), .i_sock_stb(c0_sock_stb), .i_sock_we(c0_sock_we), .i_sock_addr(c0_sock_addr), .i_sock_wdata(c0_sock_wdata),
        .o_sock_stall(c0_sock_stall), .o_sock_wr_done(c0_sock_wr_done), .o_sock_rd_valid(c0_sock_rd_valid), .o_sock_rd_data(c0_sock_rd_data),
        .o_sock_quiescent(c0_sock_quiescent), .o_sock_inflight(c0_sock_inflight),
        .o_ddr_wb_cyc(c0_wb_cyc), .o_ddr_wb_stb(c0_wb_stb), .o_ddr_wb_we(c0_wb_we), .o_ddr_wb_addr(c0_wb_addr),
        .o_ddr_wb_data(c0_wb_wdata), .o_ddr_wb_sel(c0_wb_sel), .o_ddr_wb_aux(c0_wb_iaux),
        .i_ddr_wb_stall(c0_wb_stall), .i_ddr_wb_ack(c0_wb_ack), .i_ddr_wb_rdata(c0_wb_rdata), .i_ddr_wb_oaux(c0_wb_oaux),
        .o_stress_active(), .o_stress_paused(), .o_subphase(), .o_loop_cnt(), .o_verified_bursts(), .o_err_cnt(), .o_err_lane_mask(),
        .o_sec_cnt(c0_sec_cnt), .o_ded_cnt(c0_ded_cnt), .o_ecc_chip_mask(), .o_last_err_info(), .o_last_err_addr()
    );

    ddr3_ch_ecc_subsystem #(.CH_SALT(1'b1)) u_ch1 (
        .clk(sys_clk), .rst_n(sys_rst_n), .i_calib_ready(1'b1), .i_bist_ever(1'b1), .i_stress_en(stress_en),
        .i_ecc_en(ecc_en), .i_ecc_inj_en(1'b0), .i_ecc_inj_beat(3'd0), .i_ecc_inj_xor72(72'd0),
        .i_ecc_stress_scrub_inj(1'b0), .i_ecc_clear(ecc_clear),
        .i_buf_we(c1_buf_we), .i_buf_rd_sel(ch_buf_rd_sel), .i_buf_idx(ch_buf_idx), .i_buf_wdata(ch_buf_wdata), .o_buf_rdata(c1_buf_rdata),
        .i_host_cmd_stb(host_cmd_stb), .i_host_we(host_we), .i_host_addr(host_addr), .o_host_done_pulse(c1_host_done),
        .o_quiescent(c1_quiescent),
        .i_dma_stb(1'b0), .i_dma_we(1'b0), .i_dma_bidx(2'd0), .i_dma_addr(25'd0), .i_dma_wdata(128'd0),
        .o_dma_stall(), .o_dma_wr_done(), .o_dma_rd_valid(), .o_dma_rd_bidx(), .o_dma_rd_data(),
        .i_sock_en(c1_sock_en), .i_sock_stb(c1_sock_stb), .i_sock_we(c1_sock_we), .i_sock_addr(c1_sock_addr), .i_sock_wdata(c1_sock_wdata),
        .o_sock_stall(c1_sock_stall), .o_sock_wr_done(c1_sock_wr_done), .o_sock_rd_valid(c1_sock_rd_valid), .o_sock_rd_data(c1_sock_rd_data),
        .o_sock_quiescent(c1_sock_quiescent), .o_sock_inflight(c1_sock_inflight),
        .o_ddr_wb_cyc(c1_wb_cyc), .o_ddr_wb_stb(c1_wb_stb), .o_ddr_wb_we(c1_wb_we), .o_ddr_wb_addr(c1_wb_addr),
        .o_ddr_wb_data(c1_wb_wdata), .o_ddr_wb_sel(c1_wb_sel), .o_ddr_wb_aux(c1_wb_iaux),
        .i_ddr_wb_stall(c1_wb_stall), .i_ddr_wb_ack(c1_wb_ack), .i_ddr_wb_rdata(c1_wb_rdata), .i_ddr_wb_oaux(c1_wb_oaux),
        .o_stress_active(), .o_stress_paused(), .o_subphase(), .o_loop_cnt(), .o_verified_bursts(), .o_err_cnt(), .o_err_lane_mask(),
        .o_sec_cnt(c1_sec_cnt), .o_ded_cnt(c1_ded_cnt), .o_ecc_chip_mask(), .o_last_err_info(), .o_last_err_addr()
    );

    // 576-bit DDR3 memory models with optional single-bit SEC flip on CH0 read addr 18
    reg [575:0] ddr0 [0:511];
    reg [575:0] ddr1 [0:511];
    reg [575:0] c0_p_d [0:4];
    reg [3:0]   c0_p_a [0:4];
    reg         c0_p_v [0:4];
    reg [575:0] c1_p_d [0:6];
    reg [3:0]   c1_p_a [0:6];
    reg         c1_p_v [0:6];
    integer ii, jj;
    reg sec_injected = 1'b0;

    initial begin
        for (ii = 0; ii < 512; ii = ii + 1) begin ddr0[ii] = 576'd0; ddr1[ii] = 576'd0; end
        for (ii = 0; ii < 5; ii = ii + 1) begin c0_p_v[ii] = 0; c0_p_a[ii] = 0; c0_p_d[ii] = 0; end
        for (ii = 0; ii < 7; ii = ii + 1) begin c1_p_v[ii] = 0; c1_p_a[ii] = 0; c1_p_d[ii] = 0; end
    end

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c0_wb_ack <= 0; c1_wb_ack <= 0;
        end else begin
            for (ii = 4; ii > 0; ii = ii - 1) begin
                c0_p_v[ii] <= c0_p_v[ii-1]; c0_p_a[ii] <= c0_p_a[ii-1]; c0_p_d[ii] <= c0_p_d[ii-1];
            end
            c0_p_v[0] <= 1'b0;
            if (c0_wb_stb && !c0_wb_stall) begin
                c0_p_v[0] <= 1'b1; c0_p_a[0] <= c0_wb_iaux;
                if (c0_wb_we) begin
                    ddr0[c0_wb_addr[8:0]] <= c0_wb_wdata;
                    c0_p_d[0] <= 576'd0;
                end else begin
                    if (c0_wb_iaux == 4'd7 && c0_wb_addr[8:0] == 9'd18 && !sec_injected) begin
                        c0_p_d[0] <= ddr0[c0_wb_addr[8:0]] ^ (576'd1 << 7); // 1-bit SEC flip in beat 0!
                        sec_injected <= 1'b1;
                    end else begin
                        c0_p_d[0] <= ddr0[c0_wb_addr[8:0]];
                    end
                end
            end
            c0_wb_ack <= c0_p_v[4]; c0_wb_oaux <= c0_p_a[4]; c0_wb_rdata <= c0_p_d[4];

            for (jj = 6; jj > 0; jj = jj - 1) begin
                c1_p_v[jj] <= c1_p_v[jj-1]; c1_p_a[jj] <= c1_p_a[jj-1]; c1_p_d[jj] <= c1_p_d[jj-1];
            end
            c1_p_v[0] <= 1'b0;
            if (c1_wb_stb && !c1_wb_stall) begin
                c1_p_v[0] <= 1'b1; c1_p_a[0] <= c1_wb_iaux;
                if (c1_wb_we) begin
                    ddr1[c1_wb_addr[8:0]] <= c1_wb_wdata;
                    c1_p_d[0] <= 576'd0;
                end else begin
                    c1_p_d[0] <= ddr1[c1_wb_addr[8:0]];
                end
            end
            c1_wb_ack <= c1_p_v[6]; c1_wb_oaux <= c1_p_a[6]; c1_wb_rdata <= c1_p_d[6];
        end
    end

    task pcie_wr(input [11:0] ad, input [31:0] wd);
        integer g;
        begin
            @(posedge sys_clk); pcie_req <= 1'b1; pcie_we <= 1'b1; pcie_addr <= ad; pcie_wdata <= wd;
            @(posedge sys_clk); pcie_req <= 1'b0;
            g = 0;
            while (!pcie_ack && g < 400) begin @(posedge sys_clk); g = g + 1; end
            if (!pcie_ack) begin $display("FATAL pcie_wr(0x%03h) timeout", ad); $fatal(1); end
        end
    endtask

    task pcie_rd(input [11:0] ad, output [31:0] rd);
        integer g;
        begin
            @(posedge sys_clk); pcie_req <= 1'b1; pcie_we <= 1'b0; pcie_addr <= ad;
            @(posedge sys_clk); pcie_req <= 1'b0;
            g = 0;
            while (!pcie_ack && g < 400) begin @(posedge sys_clk); g = g + 1; end
            if (!pcie_ack) begin $display("FATAL pcie_rd(0x%03h) timeout", ad); $fatal(1); end
            rd = pcie_rdata;
        end
    endtask

    task jtag_rd(input [11:0] ad, output [31:0] rd);
        integer g;
        begin
            @(posedge sys_clk); jtag_req <= 1'b1; jtag_we <= 1'b0; jtag_addr <= ad;
            @(posedge sys_clk); jtag_req <= 1'b0;
            g = 0;
            while (!jtag_ack && g < 400) begin @(posedge sys_clk); g = g + 1; end
            if (!jtag_ack) begin $display("FATAL jtag_rd(0x%03h) timeout", ad); $fatal(1); end
            rd = jtag_rdata;
        end
    endtask

    task dma_wr_burst_ch0(input [24:0] addr, input [511:0] data);
        integer b;
        begin
            for (b = 0; b < 4; b = b + 1) begin
                c0_dma_stb   <= 1'b1;
                c0_dma_we    <= 1'b1;
                c0_dma_bidx  <= b[1:0];
                c0_dma_addr  <= addr;
                c0_dma_wdata <= data[128*b +: 128];
                @(posedge sys_clk);
                while (c0_dma_stall) @(posedge sys_clk);
            end
            c0_dma_stb <= 1'b0;
        end
    endtask

    // Write X via Host DMA (gets real Hsiao ECC!) and Y via direct encoded burst using host portal on CH1
    reg [31:0] r;
    reg [511:0] bx, by, exp_z;
    reg signed [15:0] xv, yv, zv_got, zv_exp;
    reg signed [63:0] dot_exp, dot_got;
    reg [31:0] dlo, dhi;
    integer k, lane, w, p, dma_done_cnt;

    task host_wr_ch1(input [24:0] addr, input [511:0] data);
        begin
            for (w = 0; w < 16; w = w + 1)
                pcie_wr(12'h180 + (w << 2), data[32*w +: 32]);
            pcie_wr(12'h040, {7'd0, addr});
            pcie_wr(12'h048, 32'h1);
            repeat (30) @(posedge sys_clk);
        end
    endtask

    initial begin
        sys_rst_n = 1'b0;
        repeat (16) @(posedge sys_clk);
        sys_rst_n = 1'b1;
        repeat (40) @(posedge sys_clk);

        // 1. Verify backward-compatible Shell CSRs on BOTH PCIe & JTAG
        pcie_rd(12'h000, r); if (r !== 32'h5038_4433) begin $display("FAIL P8D3 0x%08h", r); $fatal(1); end
        jtag_rd(12'h044, r); if (r !== 32'hCAFE_1066) begin $display("FAIL JTAG scratch 0x%08h", r); $fatal(1); end
        pcie_rd(12'h364, r); if (r !== SOCK_MAGIC)    begin $display("FAIL 0x364 SOCK 0x%08h", r); $fatal(1); end
        pcie_rd(12'h384, r); if ((r & 32'hF8) !== 32'h78) begin $display("FAIL 0x384 supervisor 0x%08h", r); $fatal(1); end

        // 2. Verify Compute Socket Discovery Header over BAR0 0x800..0x824
        pcie_rd(12'h800, r); if (r !== SOCK_MAGIC)   begin $display("FAIL 0x800 magic 0x%08h", r); $fatal(1); end
        pcie_rd(12'h804, r); if (r !== SOCK_ABI_VER) begin $display("FAIL 0x804 abi 0x%08h", r); $fatal(1); end
        pcie_rd(12'h80C, r); if (r !== 32'h0001_0100) begin $display("FAIL 0x80C kid 0x%08h", r); $fatal(1); end

        // 3. Populate 8 bursts of X (CH0 via real DMA+ECC) and Y (CH1 via host portal+ECC)
        dot_exp = 64'sd0;
        for (k = 0; k < 8; k = k + 1) begin
            for (lane = 0; lane < 32; lane = lane + 1) begin
                xv = $signed(((k * 17 + lane * 11) % 201) - 100);
                yv = $signed(((k * 23 + lane * 7)  % 199) - 99);
                bx[16*lane +: 16] = xv;
                by[16*lane +: 16] = yv;
                dot_exp = dot_exp + ($signed(xv) * $signed(yv));
            end
            dma_wr_burst_ch0(25'd16 + k, bx);
            host_wr_ch1(25'd32 + k, by);
        end
        repeat (40) @(posedge sys_clk);

        // 4. Launch vec_mac_512_v1 (ALPHA=2, BETA=-3, Z_ON_CH1=0 -> base_z=64)
        pcie_wr(12'h840, 16);
        pcie_wr(12'h844, 32);
        pcie_wr(12'h848, 64);
        pcie_wr(12'h84C, 8);
        pcie_wr(12'h850, 32'd2);
        pcie_wr(12'h854, 32'hFFFF_FFFD); // -3
        pcie_wr(12'h858, 32'd0);
        pcie_wr(12'h818, 32'd1);

        // Inject concurrent DMA write bursts on unrelated CH0 address while Compute runs!
        dma_done_cnt = 0;
        dma_wr_burst_ch0(25'd200, {16{32'hDEAD_C0DE}});
        dma_wr_burst_ch0(25'd201, {16{32'hBEEF_F00D}});

        // Poll kernel DONE
        for (p = 0; p < 400; p = p + 1) begin
            pcie_rd(12'h81C, r);
            if (r[1]) p = 400;
            else repeat (10) @(posedge sys_clk);
        end
        if (!r[1] || r[2]) begin $display("FAIL SoC vec_mac status=0x%08h", r); $fatal(1); end

        pcie_rd(12'h85C, dlo);
        pcie_rd(12'h860, dhi);
        dot_got = {dhi, dlo};
        if (dot_got !== dot_exp) begin
            $display("FAIL SoC DOT got=%0d exp=%0d", dot_got, dot_exp);
            $fatal(1);
        end

        // Verify live Hsiao SECDED repaired the injected 1-bit flip cleanly!
        if (!sec_injected) begin $display("FAIL SEC flip never triggered"); $fatal(1); end
        if (c0_sec_cnt == 32'd0) begin $display("FAIL c0_sec_cnt==0 after injected flip"); $fatal(1); end
        if (c0_ded_cnt != 32'd0 || c1_ded_cnt != 32'd0) begin $display("FAIL unexpected DED c0=%0d c1=%0d", c0_ded_cnt, c1_ded_cnt); $fatal(1); end

        // Verify all 8 output bursts Z[k] in ddr0 (user data bits [72*gb +: 64])
        for (k = 0; k < 8; k = k + 1) begin
            for (lane = 0; lane < 32; lane = lane + 1) begin
                xv = $signed(((k * 17 + lane * 11) % 201) - 100);
                yv = $signed(((k * 23 + lane * 7)  % 199) - 99);
                zv_exp = ($signed(xv) * 2) + ($signed(yv) * -3);
                zv_got = $signed(ddr0[64 + k][(72*(lane>>2)) + 16*(lane&3) +: 16]);
                if (zv_got !== zv_exp) begin
                    $display("FAIL SoC Z k=%0d lane=%0d got=%0d exp=%0d", k, lane, zv_got, zv_exp);
                    $fatal(1);
                end
            end
        end

        // Verify unrelated concurrent DMA burst landed intact
        if (ddr0[200][63:0] !== 64'hDEAD_C0DE_DEAD_C0DE || ddr0[201][63:0] !== 64'hBEEF_F00D_BEEF_F00D) begin
            $display("FAIL concurrent DMA burst corrupted! ddr0[200]=0x%016h ddr0[201]=0x%016h", ddr0[200][63:0], ddr0[201][63:0]);
            $fatal(1);
        end

        // Verify quiescent state
        repeat (16) @(posedge sys_clk);
        pcie_rd(12'h384, r);
        if (!r[3] || !r[4]) begin $display("FAIL not quiescent: 0x384=0x%08h", r); $fatal(1); end

        $display("PASS tb_soc_v5_socket: DOT=%0d c0_sec_cnt=%0d c0_ded_cnt=%0d status384=0x%08h", dot_got, c0_sec_cnt, c0_ded_cnt, r);
        $finish;
    end
endmodule

`default_nettype wire
