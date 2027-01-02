`default_nettype none
`timescale 1ns / 1ps

// Unified 12-bit (4 KiB BAR0) Joint SoC CSR + Channel-Local Pipelined Buffer Access
// + Hardware Hsiao (72, 64) SECDED ECC Control/Fault-Injection/Telemetry + Dual-Transport Arbiter.
module joint_soc_csr #(
    parameter integer ENABLE_CH1 = 0,
    parameter [31:0]  CAPS_WORD  = 32'h0401_F14A
) (
    input  wire         clk,
    input  wire         rst_n,

    // Transport 0: JTAG BSCANE2 USER1 CSR port
    input  wire         jtag_req,
    input  wire         jtag_we,
    input  wire [11:0]  jtag_addr,
    input  wire [31:0]  jtag_wdata,
    output reg          jtag_ack,
    output reg  [31:0]  jtag_rdata,

    // Transport 1: PCIe Gen2 x8 128-bit BAR0 CSR port (via axil_cdc_bridge)
    input  wire         pcie_req,
    input  wire         pcie_we,
    input  wire [11:0]  pcie_addr,
    input  wire [31:0]  pcie_wdata,
    output reg          pcie_ack,
    output reg  [31:0]  pcie_rdata,

    // Live PCIe Gen2 x8 telemetry inputs
    input  wire [31:0]  i_pcie_status_word,
    input  wire [31:0]  i_pcie_lanes_word,
    input  wire [31:0]  i_pcie_tlp_bdf_word,

    // Live Dual-Channel 18-Chip SECDED ECC DDR3-1066 & Stress Engine telemetry
    input  wire         i_ddr_pll_locked,
    input  wire         i_c0_idly,
    input  wire         i_c1_idly,
    input  wire         i_c0_cal,
    input  wire         i_c1_cal,
    input  wire         i_c0_bist_ever,
    input  wire         i_c1_bist_ever,
    input  wire         i_c0_stress_active,
    input  wire         i_c1_stress_active,
    input  wire         i_c0_quiescent,
    input  wire         i_c1_quiescent,
    input  wire [2:0]   i_c0_subphase,
    input  wire [2:0]   i_c1_subphase,
    input  wire [15:0]  i_c0_loop_cnt,
    input  wire [15:0]  i_c1_loop_cnt,
    input  wire [47:0]  i_c0_verified_bursts,
    input  wire [47:0]  i_c1_verified_bursts,
    input  wire [23:0]  i_c0_err_cnt,
    input  wire [23:0]  i_c1_err_cnt,
    input  wire [7:0]   i_c0_err_lane_mask,
    input  wire [7:0]   i_c1_err_lane_mask,
    input  wire [31:0]  i_stress_cyc_div256,

    // Hardware Hsiao (72, 64) SECDED ECC telemetry from CH0 & CH1
    input  wire [31:0]  i_c0_sec_cnt,
    input  wire [31:0]  i_c1_sec_cnt,
    input  wire [31:0]  i_c0_ded_cnt,
    input  wire [31:0]  i_c1_ded_cnt,
    input  wire [8:0]   i_c0_ecc_chip_mask,
    input  wire [8:0]   i_c1_ecc_chip_mask,
    input  wire [31:0]  i_c0_last_err_info,
    input  wire [31:0]  i_c1_last_err_info,
    input  wire [24:0]  i_c0_last_err_addr,
    input  wire [24:0]  i_c1_last_err_addr,

    // LM73 onboard PCB temperature sensor telemetry
    input  wire         i_lm73_ack_ok,
    input  wire         i_lm73_alert_pin,
    input  wire [6:0]   i_lm73_found_addr,
    input  wire [15:0]  i_lm73_chip_id,
    input  wire [15:0]  i_lm73_temp_raw,

    // Dual Onboard 200 MHz Differential Oscillator + PCIe 250 MHz Precision Telemetry
    input  wire [15:0]  i_diff_gate_seq,
    input  wire [2:0]   i_diff_alive_mask,
    input  wire [1:0]   i_diff_glitch_mask,
    input  wire [31:0]  i_diff0_cyc_100ms,
    input  wire [31:0]  i_diff1_cyc_100ms,
    input  wire [31:0]  i_pcie250_cyc_100ms,

    // PCIe Edge SMBus / I2C (R26/R27) telemetry & host command port
    input  wire         i_smb_busy,
    input  wire         i_smb_done,
    input  wire         i_smb_ack_ok,
    input  wire         i_smb_bus_free,
    input  wire         i_smb_scl_pin,
    input  wire         i_smb_sda_pin,
    input  wire         i_smb_err_arb,
    input  wire         i_smb_err_to,
    input  wire [7:0]   i_smb_last_sniff,
    input  wire [15:0]  i_smb_start_cnt,
    input  wire [15:0]  i_smb_rdata16,
    output reg          o_smb_cmd_stb,
    output reg  [31:0]  o_smb_cmd_word,

    // General control outputs
    output reg          o_stress_en,
    output reg          o_soft_pcie_perst,
    output reg          o_soft_ddr_rst,

    // DDR3 controller live debug words (0x0C4..0x0D8)
    input  wire [31:0]  i_c0_debug1,
    input  wire [31:0]  i_c0_debug2,
    input  wire [31:0]  i_c0_debug3,
    input  wire [31:0]  i_c1_debug1,
    input  wire [31:0]  i_c1_debug2,
    input  wire [31:0]  i_c1_debug3,

    // Hardware Hsiao (72, 64) SECDED ECC control & fault-injection outputs
    output reg          o_ecc_en,
    output wire         o_c0_ecc_inj_en,
    output wire         o_c1_ecc_inj_en,
    output reg  [2:0]   o_ecc_inj_beat,
    output wire [71:0]  o_ecc_inj_xor72,
    output reg          o_ecc_stress_scrub_inj,
    output reg          o_ecc_clear,

    // Built-in 250 MHz TLP self-test CDC bridge
    output reg          o_st_trig_tog,
    output reg  [31:0]  o_st_seed,
    input  wire         i_st_done_tog,
    input  wire [31:0]  i_st_cpld0_dw0,
    input  wire [31:0]  i_st_cpld0_dw1,
    input  wire [31:0]  i_st_cpld0_dw2,
    input  wire [31:0]  i_st_cpld0_dw3,
    input  wire [31:0]  i_st_cpld1_dw3,

    // Narrow registered 32-bit CSR access to channel-local host buffers (breaks cross-die 576-bit paths)
    output reg          o_c0_buf_we,
    output reg          o_c1_buf_we,
    output reg          o_ch_buf_rd_sel,
    output reg  [4:0]   o_ch_buf_idx,
    output reg  [31:0]  o_ch_buf_wdata,
    input  wire [31:0]  i_c0_buf_rdata,
    input  wire [31:0]  i_c1_buf_rdata,

    // Host single-burst portal trigger to CH0 & CH1 subsystems
    output reg          o_host_cmd_stb,
    output reg          o_host_we,
    output reg  [24:0]  o_host_addr,
    input  wire         i_c0_host_done_pulse,
    input  wire         i_c1_host_done_pulse,

    // BPI x16 NOR Flash controller (0x300..0x30C, Golden write-protect hardwired in top)
    output reg  [3:0]   o_bpi_cmd,
    output reg          o_bpi_start,
    output reg  [24:0]  o_bpi_addr,
    output reg  [15:0]  o_bpi_wdata,
    input  wire [15:0]  i_bpi_rdata,
    input  wire [15:0]  i_bpi_status_reg,
    input  wire         i_bpi_busy,
    input  wire         i_bpi_done,
    input  wire         i_bpi_err,

    // ICAPE2 MultiBoot + DPR streaming/readback controller (0x320..0x33C, 19.531 MHz ICAP clock)
    output reg  [31:0]  o_icap_bootaddr,
    output reg          o_icap_armed,
    output reg          o_icap_trig_tog,
    input  wire         i_icap_busy_sync,
    input  wire         i_icap_done_tog_sync,
    output reg          o_icap_fw_en,
    output reg          o_icap_tx_clr,
    output reg          o_icap_tx_wr_en,
    output reg  [31:0]  o_icap_tx_wr_data,
    input  wire         i_icap_tx_full,
    input  wire [8:0]   i_icap_tx_count,
    output reg          o_icap_rx_clr,
    output reg          o_icap_rx_rd_en,
    input  wire [31:0]  i_icap_rx_rd_data,
    input  wire         i_icap_rx_empty,
    input  wire [6:0]   i_icap_rx_count,
    output reg          o_icap_rd_start,
    output reg  [7:0]   o_icap_rd_count,
    input  wire         i_icap_dpr_busy,
    input  wire         i_icap_fw_blocked_sticky,
    input  wire [31:0]  i_icap_last_rd_word,
    input  wire [31:0]  i_icap_dpr_win_word,

    // 128-bit PCIe Bus-Master DMA CSRs (0x340..0x360) + Isolated Compute Zone ID (0x364)
    output reg          o_dma_cmd_start,
    output reg          o_dma_cmd_dir,
    output reg          o_dma_cmd_loopback,
    output reg  [1:0]   o_dma_cmd_ch_sel,
    output reg          o_dma_cmd_split_cpld,
    output reg          o_dma_cmd_wire_only,
    output reg          o_dma_cmd_stream_bypass,
    output reg  [31:0]  o_dma_host_addr_lo,
    output reg  [31:0]  o_dma_host_addr_hi,
    output reg  [24:0]  o_dma_ddr_addr,
    output reg  [23:0]  o_dma_len_bytes,
    input  wire         i_dma_busy,
    input  wire         i_dma_done_sticky,
    input  wire         i_dma_err_bme_off,
    input  wire         i_dma_err_cpl,
    input  wire         i_dma_bme_live,
    input  wire [7:0]   i_dma_inflight_tags,
    input  wire [31:0]  i_dma_cycles,
    input  wire [31:0]  i_dma_err_cnt,
    input  wire [31:0]  i_compute_id,

    // 32-Entry Hardware DMA Descriptor Queue & Optional MSI CSRs (0x368..0x37C)
    output reg          o_dmaq_push_stb,
    output reg  [6:0]   o_dmaq_push_flags,
    output reg          o_dmaq_ctrl_we,
    output reg  [31:0]  o_dmaq_ctrl_wdata,
    output reg          o_dmaq_irq_we,
    output reg  [31:0]  o_dmaq_irq_wdata,
    input  wire [31:0]  i_dmaq_status_word,
    input  wire [31:0]  i_dmaq_ctrl_word,
    input  wire [31:0]  i_dmaq_completed,
    input  wire [31:0]  i_dmaq_total_cycles,
    input  wire [31:0]  i_dmaq_irq_word,

    // External Compute Socket v1 CSR Portal (BAR0 0x800..0xFFF -> local 0x000..0x7FC)
    output reg          o_sock_csr_req,
    output reg          o_sock_csr_we,
    output reg  [10:0]  o_sock_csr_addr,
    output reg  [31:0]  o_sock_csr_wdata,
    input  wire         i_sock_csr_ack,
    input  wire [31:0]  i_sock_csr_rdata,

    // Compute Socket Supervisor (0x380 REG_SOCK_CTRL, 0x384 REG_SOCK_STATUS)
    output reg          o_sock_soft_rst,
    output reg          o_sock_clr_sticky,
    output reg          o_sock_c0_drain,
    output reg          o_sock_c1_drain,
    output reg          o_sock_pr_decouple,
    input  wire [31:0]  i_sock_status_word,

    // PCIe Endpoint Device Control restore portal (0x388 REG_PCIE_DCMD_RESTORE)
    output reg  [15:0]  o_dcmd_rst_val,
    output reg          o_dcmd_rst_tog,
    input  wire         i_dcmd_rst_busy_sync,
    input  wire         i_dcmd_rst_done_tog_sync,
    input  wire         i_dcmd_rst_to_tog_sync
);
    localparam [31:0] MAGIC_P8D3 = 32'h5038_4433; // "P8D3"
    wire c1_ready_eff = (ENABLE_CH1 != 0) ? (i_c1_quiescent && i_c1_bist_ever) : 1'b1;

    reg [31:0] scratch_q;
    reg        ecc_inj_en_q;
    reg        ecc_inj_ch0_q;
    reg        ecc_inj_ch1_q;
    reg [31:0] ecc_inj_xor_lo_q;
    reg [31:0] ecc_inj_xor_hi_q;
    reg [7:0]  ecc_inj_xor_ecc_q;

    assign o_c0_ecc_inj_en = ecc_inj_en_q && ecc_inj_ch0_q;
    assign o_c1_ecc_inj_en = ecc_inj_en_q && ecc_inj_ch1_q;
    assign o_ecc_inj_xor72 = {ecc_inj_xor_ecc_q, ecc_inj_xor_hi_q, ecc_inj_xor_lo_q};

    // Host single-burst portal tracker
    reg        host_busy_q;
    reg        host_done_sticky_q;
    reg        host_c0_done_q;
    reg        host_c1_done_q;
    wire c1_done_eff  = (ENABLE_CH1 != 0) ? (host_c1_done_q || i_c1_host_done_pulse) : 1'b1;
    reg [15:0] host_lat_cnt_q;
    reg [15:0] host_lat_last_q;

    // 250 MHz TLP self-test completion CDC sync
    (* ASYNC_REG = "TRUE" *) reg st_done_s1, st_done_s2;
    reg st_done_prev;
    reg st_busy_q;
    reg st_done_sticky_q;

    // BPI Flash & ICAPE2 sticky status tracking
    reg bpi_done_sticky_q;
    reg bpi_err_sticky_q;
    reg icap_done_tog_prev_q;
    reg icap_done_sticky_q;
    reg dcmd_rst_done_prev_q;
    reg dcmd_rst_to_prev_q;
    reg dcmd_rst_pending_q;
    reg dcmd_rst_done_sticky_q;
    reg dcmd_rst_to_sticky_q;

    // 8-state pipelined CSR arbiter (+ CSR_SOCK_WAIT for external Compute Socket 0x800..0xFFF)
    localparam [3:0] CSR_IDLE      = 4'd0;
    localparam [3:0] CSR_WAIT1     = 4'd1;
    localparam [3:0] CSR_WAIT2     = 4'd2;
    localparam [3:0] CSR_WAIT3     = 4'd3;
    localparam [3:0] CSR_WAIT4     = 4'd4;
    localparam [3:0] CSR_WAIT5     = 4'd5;
    localparam [3:0] CSR_ACK       = 4'd6;
    localparam [3:0] CSR_WAIT6     = 4'd7;
    localparam [3:0] CSR_SOCK_WAIT = 4'd8;

    reg [3:0]  csr_state_q;
    reg        txn_is_pcie_q;
    reg        txn_we_q;
    (* keep = "true", KEEP = "TRUE" *) reg [3:0]  txn_ad_top_q0_q;
    (* keep = "true", KEEP = "TRUE" *) reg [3:0]  txn_ad_top_q1_q;
    (* keep = "true", KEEP = "TRUE" *) reg [3:0]  txn_ad_top_q2_q;
    (* keep = "true", KEEP = "TRUE" *) reg [3:0]  txn_ad_top_q3_q;
    (* keep = "true", KEEP = "TRUE" *) reg [11:0] txn_ad_b3_q;
    (* keep = "true", KEEP = "TRUE" *) reg [11:0] txn_ad_top_q;
    (* keep = "true", KEEP = "TRUE" *) reg [31:0] txn_wd_main_q;
    (* keep = "true", KEEP = "TRUE" *) reg [31:0] txn_wd_b3_q;
    reg [31:0] ddr3_status_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [31:0] c0_buf_rdata_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [31:0] c1_buf_rdata_q;
    reg [31:0] rdata_q0_q = 32'd0;
    reg [31:0] rdata_q1_q = 32'd0;
    reg [31:0] rdata_q2_q = 32'd0;
    reg [31:0] rdata_q3_q = 32'd0;
    reg [31:0] rdata_b3_q = 32'd0;
    reg [31:0] rdata_nonbuf_q = 32'd0;

    wire       sel_pcie = pcie_req && !pcie_ack;
    wire       sel_jtag = !sel_pcie && jtag_req && !jtag_ack;
    wire       any_req  = sel_pcie || sel_jtag;
    wire       req_we   = sel_pcie ? pcie_we    : jtag_we;
    wire [11:0] req_ad  = sel_pcie ? pcie_addr  : jtag_addr;
    wire [31:0] req_wd  = sel_pcie ? pcie_wdata : jtag_wdata;

    wire c0_any_err = (i_c0_err_cnt != 24'd0) || (i_c0_ded_cnt != 32'd0);
    wire c1_any_err = (i_c1_err_cnt != 24'd0) || (i_c1_ded_cnt != 32'd0);

    wire [31:0] ddr3_status_word = {
        i_ddr_pll_locked,
        i_c0_idly,
        i_c1_idly,
        i_c0_cal,
        i_c1_cal,
        i_c0_bist_ever,
        i_c1_bist_ever,
        o_stress_en,
        i_c0_stress_active,
        i_c1_stress_active,
        i_c0_quiescent,
        i_c1_quiescent,
        c0_any_err,
        c1_any_err,
        host_busy_q,
        o_ecc_en,
        8'd0,
        1'b0, i_c0_subphase,
        1'b0, i_c1_subphase
    };

    wire [31:0] lm73_status_word = {
        i_lm73_ack_ok,
        i_lm73_alert_pin,
        7'd0,
        i_lm73_found_addr,
        i_lm73_chip_id
    };

    wire [31:0] ecc_ctrl_word = {
        19'd0,
        o_ecc_stress_scrub_inj,
        1'b0,
        o_ecc_inj_beat,
        3'd0,
        1'b0,
        ecc_inj_ch1_q,
        ecc_inj_ch0_q,
        ecc_inj_en_q,
        o_ecc_en
    };

    // Split 60-way readback into 5 small registered sub-muxes (max 2 LUT6 levels per stage)
    reg [31:0] rmux_b0_q0, rmux_b0_q1, rmux_b0_q2, rmux_b0_q3, rmux_b3;
    always @* begin
        case (txn_ad_top_q0_q)
            4'h0: rmux_b0_q0 = MAGIC_P8D3;                                 // 0x000
            4'h1: rmux_b0_q0 = CAPS_WORD;                                  // 0x004
            4'h2: rmux_b0_q0 = i_pcie_status_word;                         // 0x008
            4'h3: rmux_b0_q0 = i_pcie_lanes_word;                          // 0x00C
            4'h4: rmux_b0_q0 = i_pcie_tlp_bdf_word;                        // 0x010
            4'h5: rmux_b0_q0 = ddr3_status_q;                              // 0x014
            4'h6: rmux_b0_q0 = {29'd0, o_soft_ddr_rst, o_soft_pcie_perst, o_stress_en}; // 0x018
            4'h8: rmux_b0_q0 = {i_c1_loop_cnt, i_c0_loop_cnt};             // 0x020
            4'h9: rmux_b0_q0 = i_c0_verified_bursts[31:0];                 // 0x024
            4'hA: rmux_b0_q0 = i_c1_verified_bursts[31:0];                 // 0x028
            4'hB: rmux_b0_q0 = {i_c1_verified_bursts[47:32], i_c0_verified_bursts[47:32]}; // 0x02C
            4'hC: rmux_b0_q0 = {i_c0_err_lane_mask, i_c0_err_cnt};         // 0x030
            4'hD: rmux_b0_q0 = {i_c1_err_lane_mask, i_c1_err_cnt};         // 0x034
            4'hE: rmux_b0_q0 = i_stress_cyc_div256;                        // 0x038
            default: rmux_b0_q0 = 32'hDEAD_BEEF;
        endcase

        case (txn_ad_top_q1_q)
            4'h0: rmux_b0_q1 = {7'd0, o_host_addr};                        // 0x040
            4'h1: rmux_b0_q1 = scratch_q;                                  // 0x044
            4'h3: rmux_b0_q1 = {host_busy_q, host_done_sticky_q, 14'd0, host_lat_last_q}; // 0x04C
            4'h4: rmux_b0_q1 = o_st_seed;                                  // 0x050
            4'h5: rmux_b0_q1 = {30'd0, st_busy_q, st_done_sticky_q};       // 0x054
            4'h6: rmux_b0_q1 = i_st_cpld0_dw0;                             // 0x058
            4'h7: rmux_b0_q1 = i_st_cpld0_dw1;                             // 0x05C
            4'h8: rmux_b0_q1 = i_st_cpld0_dw2;                             // 0x060
            4'h9: rmux_b0_q1 = i_st_cpld0_dw3;                             // 0x064
            4'hA: rmux_b0_q1 = i_st_cpld1_dw3;                             // 0x068
            4'hB: rmux_b0_q1 = lm73_status_word;                           // 0x06C
            4'hC: rmux_b0_q1 = {16'd0, i_lm73_temp_raw};                   // 0x070
            4'hD: rmux_b0_q1 = ecc_ctrl_word;                              // 0x074
            4'hE: rmux_b0_q1 = ecc_inj_xor_lo_q;                           // 0x078
            4'hF: rmux_b0_q1 = ecc_inj_xor_hi_q;                           // 0x07C
            default: rmux_b0_q1 = 32'hDEAD_BEEF;
        endcase

        case (txn_ad_top_q2_q)
            4'h0: rmux_b0_q2 = {24'd0, ecc_inj_xor_ecc_q};                 // 0x080
            4'h1: rmux_b0_q2 = i_c0_sec_cnt;                               // 0x084
            4'h2: rmux_b0_q2 = i_c1_sec_cnt;                               // 0x088
            4'h3: rmux_b0_q2 = i_c0_ded_cnt;                               // 0x08C
            4'h4: rmux_b0_q2 = i_c1_ded_cnt;                               // 0x090
            4'h5: rmux_b0_q2 = i_c0_last_err_info;                         // 0x094
            4'h6: rmux_b0_q2 = i_c1_last_err_info;                         // 0x098
            4'h7: rmux_b0_q2 = {7'd0, i_c0_last_err_addr};                 // 0x09C
            4'h8: rmux_b0_q2 = {7'd0, i_c1_last_err_addr};                 // 0x0A0
            4'h9: rmux_b0_q2 = {7'd0, i_c1_ecc_chip_mask, 7'd0, i_c0_ecc_chip_mask}; // 0x0A4
            4'hA: rmux_b0_q2 = {8'd0, i_diff_glitch_mask, 1'b0, i_diff_alive_mask, 2'd0, i_diff_gate_seq}; // 0x0A8
            4'hB: rmux_b0_q2 = i_diff0_cyc_100ms;                          // 0x0AC
            4'hC: rmux_b0_q2 = i_diff1_cyc_100ms;                          // 0x0B0
            4'hD: rmux_b0_q2 = i_pcie250_cyc_100ms;                        // 0x0B4
            4'hE: rmux_b0_q2 = {i_smb_busy, i_smb_done, i_smb_ack_ok, i_smb_bus_free,
                                i_smb_scl_pin, i_smb_sda_pin, i_smb_err_arb, i_smb_err_to,
                                i_smb_last_sniff, i_smb_start_cnt};        // 0x0B8
            4'hF: rmux_b0_q2 = o_smb_cmd_word;                             // 0x0BC
        endcase

        case (txn_ad_top_q3_q)
            4'h0: rmux_b0_q3 = {16'd0, i_smb_rdata16};                     // 0x0C0
            4'h1: rmux_b0_q3 = i_c0_debug1;                                // 0x0C4
            4'h2: rmux_b0_q3 = i_c0_debug2;                                // 0x0C8
            4'h3: rmux_b0_q3 = i_c0_debug3;                                // 0x0CC
            4'h4: rmux_b0_q3 = i_c1_debug1;                                // 0x0D0
            4'h5: rmux_b0_q3 = i_c1_debug2;                                // 0x0D4
            4'h6: rmux_b0_q3 = i_c1_debug3;                                // 0x0D8
            default: rmux_b0_q3 = 32'hDEAD_BEEF;
        endcase

        case (txn_ad_b3_q[7:2])
            6'h00: rmux_b3 = {7'd0, o_bpi_addr};                           // 0x300
            6'h01: rmux_b3 = {16'd0, o_bpi_wdata};                         // 0x304
            6'h02: rmux_b3 = {i_bpi_status_reg, i_bpi_rdata};              // 0x308
            6'h03: rmux_b3 = {27'd0, 1'b1, 1'b0, bpi_err_sticky_q, bpi_done_sticky_q, i_bpi_busy}; // 0x30C
            6'h08: rmux_b3 = o_icap_bootaddr;                              // 0x320
            6'h09: rmux_b3 = {31'd0, o_icap_armed};                        // 0x324
            6'h0A: rmux_b3 = {30'd0, icap_done_sticky_q, i_icap_busy_sync}; // 0x328
            6'h0B: rmux_b3 = i_icap_rx_rd_data;                            // 0x32C REG_ICAP_DATA (RO pops RX FIFO)
            6'h0C: rmux_b3 = {15'd0, o_icap_fw_en, o_icap_rd_count, 8'd0}; // 0x330 REG_ICAP_DPR_CTRL
            6'h0D: rmux_b3 = {8'd0, i_icap_rx_count, i_icap_tx_count, 2'd0,
                              i_icap_busy_sync, 1'b1, i_icap_fw_blocked_sticky,
                              i_icap_dpr_busy, i_icap_rx_empty, i_icap_tx_full}; // 0x334 REG_ICAP_DPR_STATUS
            6'h0E: rmux_b3 = i_icap_dpr_win_word;                          // 0x338 REG_ICAP_DPR_WIN
            6'h0F: rmux_b3 = i_icap_last_rd_word;                          // 0x33C REG_ICAP_DPR_LAST_RD
            6'h10: rmux_b3 = {24'd0, o_dma_cmd_stream_bypass, o_dma_cmd_wire_only, o_dma_cmd_split_cpld, o_dma_cmd_ch_sel, o_dma_cmd_loopback, o_dma_cmd_dir, 1'b0}; // 0x340
            6'h11: rmux_b3 = {16'd0, i_dma_inflight_tags, 3'd0, i_dma_bme_live, i_dma_err_cpl, i_dma_err_bme_off, i_dma_done_sticky, i_dma_busy}; // 0x344
            6'h12: rmux_b3 = o_dma_host_addr_lo;                           // 0x348
            6'h13: rmux_b3 = o_dma_host_addr_hi;                           // 0x34C
            6'h14: rmux_b3 = {7'd0, o_dma_ddr_addr};                       // 0x350
            6'h15: rmux_b3 = {8'd0, o_dma_len_bytes};                      // 0x354
            6'h16: rmux_b3 = i_dma_cycles;                                 // 0x358
            6'h17: rmux_b3 = i_dma_err_cnt;                                // 0x35C
            6'h18: rmux_b3 = 32'h444D_4138;                                // 0x360 ("DMA8")
            6'h19: rmux_b3 = i_compute_id;                                 // 0x364 ("CMP1"/"SOCK")
            6'h1A: rmux_b3 = 32'd0;                                        // 0x368 REG_DMAQ_PUSH (WO)
            6'h1B: rmux_b3 = i_dmaq_status_word;                           // 0x36C REG_DMAQ_STATUS
            6'h1C: rmux_b3 = i_dmaq_ctrl_word;                             // 0x370 REG_DMAQ_CTRL
            6'h1D: rmux_b3 = i_dmaq_completed;                             // 0x374 REG_DMAQ_COMPLETED
            6'h1E: rmux_b3 = i_dmaq_total_cycles;                          // 0x378 REG_DMAQ_TOTAL_CYCLES
            6'h1F: rmux_b3 = i_dmaq_irq_word;                              // 0x37C REG_DMAQ_IRQ_CTRL
            6'h20: rmux_b3 = {27'd0, o_sock_pr_decouple, o_sock_c1_drain, o_sock_c0_drain, o_sock_clr_sticky, o_sock_soft_rst}; // 0x380
            6'h21: rmux_b3 = i_sock_status_word;                           // 0x384
            6'h22: rmux_b3 = {16'h5A3C, 12'd0, dcmd_rst_to_sticky_q,
                              dcmd_rst_done_sticky_q, (dcmd_rst_pending_q || i_dcmd_rst_busy_sync), 1'b1}; // 0x388 REG_PCIE_DCMD_RESTORE
            default: rmux_b3 = 32'hDEAD_BEEF;
        endcase
    end

    wire        is_c0_buf_ad = (txn_ad_top_q[11:7] == 5'b00010 || txn_ad_top_q[11:7] == 5'b00100);
    wire        is_c1_buf_ad = (txn_ad_top_q[11:7] == 5'b00011 || txn_ad_top_q[11:7] == 5'b00101);
    wire [31:0] rdata_final  = is_c0_buf_ad ? c0_buf_rdata_q
                             : is_c1_buf_ad ? c1_buf_rdata_q
                             : rdata_nonbuf_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            jtag_ack               <= 1'b0;
            jtag_rdata             <= 32'd0;
            pcie_ack               <= 1'b0;
            pcie_rdata             <= 32'd0;
            csr_state_q            <= CSR_IDLE;
            txn_is_pcie_q          <= 1'b0;
            txn_we_q               <= 1'b0;
            txn_ad_top_q0_q            <= 4'd0;
            txn_ad_top_q1_q            <= 4'd0;
            txn_ad_top_q2_q            <= 4'd0;
            txn_ad_top_q3_q            <= 4'd0;
            txn_ad_b3_q            <= 12'd0;
            txn_ad_top_q           <= 12'd0;
            txn_wd_main_q          <= 32'd0;
            txn_wd_b3_q            <= 32'd0;
            ddr3_status_q          <= 32'd0;
            c0_buf_rdata_q         <= 32'd0;
            c1_buf_rdata_q         <= 32'd0;
            o_c0_buf_we            <= 1'b0;
            o_c1_buf_we            <= 1'b0;
            o_ch_buf_rd_sel        <= 1'b0;
            o_ch_buf_idx           <= 5'd0;
            o_ch_buf_wdata         <= 32'd0;
            o_stress_en            <= 1'b0;
            o_soft_pcie_perst      <= 1'b0;
            o_soft_ddr_rst         <= 1'b0;
            o_ecc_en               <= 1'b1; // Active Hsiao (72,64) SECDED ECC enabled by default!
            ecc_inj_en_q           <= 1'b0;
            ecc_inj_ch0_q          <= 1'b0;
            ecc_inj_ch1_q          <= 1'b0;
            o_ecc_inj_beat         <= 3'd0;
            ecc_inj_xor_lo_q       <= 32'd0;
            ecc_inj_xor_hi_q       <= 32'd0;
            ecc_inj_xor_ecc_q      <= 8'd0;
            o_ecc_stress_scrub_inj <= 1'b0;
            o_ecc_clear            <= 1'b0;
            o_smb_cmd_stb          <= 1'b0;
            o_smb_cmd_word         <= 32'd0;
            o_st_trig_tog          <= 1'b0;
            o_st_seed              <= 32'd0;
            scratch_q              <= 32'hCAFE_1066;
            o_host_cmd_stb         <= 1'b0;
            o_host_we              <= 1'b0;
            o_host_addr            <= 25'd0;
            host_busy_q            <= 1'b0;
            host_done_sticky_q     <= 1'b0;
            host_c0_done_q         <= 1'b0;
            host_c1_done_q         <= 1'b0;
            host_lat_cnt_q         <= 16'd0;
            host_lat_last_q        <= 16'd0;
            st_done_s1             <= 1'b0;
            st_done_s2             <= 1'b0;
            st_done_prev           <= 1'b0;
            st_busy_q              <= 1'b0;
            st_done_sticky_q       <= 1'b0;
            o_bpi_cmd              <= 4'd0;
            o_bpi_start            <= 1'b0;
            o_bpi_addr             <= 25'd0;
            o_bpi_wdata            <= 16'd0;
            bpi_done_sticky_q      <= 1'b0;
            bpi_err_sticky_q       <= 1'b0;
            o_icap_bootaddr        <= 32'h00C0_0000; // byte 0x0180_0000 >> 1 (Update Slot)
            o_icap_armed           <= 1'b0;
            o_icap_trig_tog        <= 1'b0;
            icap_done_tog_prev_q   <= 1'b0;
            icap_done_sticky_q     <= 1'b0;
            o_icap_fw_en           <= 1'b1;
            o_icap_tx_clr          <= 1'b0;
            o_icap_tx_wr_en        <= 1'b0;
            o_icap_tx_wr_data      <= 32'd0;
            o_icap_rx_clr          <= 1'b0;
            o_icap_rx_rd_en        <= 1'b0;
            o_icap_rd_start        <= 1'b0;
            o_icap_rd_count        <= 8'd1;
            o_dcmd_rst_val         <= 16'd0;
            o_dcmd_rst_tog         <= 1'b0;
            dcmd_rst_done_prev_q   <= 1'b0;
            dcmd_rst_to_prev_q     <= 1'b0;
            dcmd_rst_pending_q     <= 1'b0;
            dcmd_rst_done_sticky_q <= 1'b0;
            dcmd_rst_to_sticky_q   <= 1'b0;
            o_dma_cmd_start        <= 1'b0;
            o_dma_cmd_dir          <= 1'b0;
            o_dma_cmd_loopback     <= 1'b0;
            o_dma_cmd_ch_sel       <= 2'd0;
            o_dma_cmd_split_cpld   <= 1'b0;
            o_dma_cmd_wire_only    <= 1'b0;
            o_dma_cmd_stream_bypass <= 1'b0;
            o_dma_host_addr_lo     <= 32'd0;
            o_dma_host_addr_hi     <= 32'd0;
            o_dma_ddr_addr         <= 25'd0;
            o_dma_len_bytes        <= 24'd0;
            o_dmaq_push_stb        <= 1'b0;
            o_dmaq_push_flags      <= 7'd0;
            o_dmaq_ctrl_we         <= 1'b0;
            o_dmaq_ctrl_wdata      <= 32'd0;
            o_dmaq_irq_we          <= 1'b0;
            o_dmaq_irq_wdata       <= 32'd0;
            o_sock_csr_req         <= 1'b0;
            o_sock_csr_we          <= 1'b0;
            o_sock_csr_addr        <= 11'd0;
            o_sock_csr_wdata       <= 32'd0;
            o_sock_soft_rst        <= 1'b0;
            o_sock_clr_sticky      <= 1'b0;
            o_sock_c0_drain        <= 1'b0;
            o_sock_c1_drain        <= 1'b0;
            o_sock_pr_decouple     <= 1'b0;
        end else begin
            // 1-cycle registered DDR3 status telemetry (breaks wide err_cnt/ded_cnt zero-compare cone)
            ddr3_status_q  <= ddr3_status_word;

            // Clear 1-cycle pulses
            jtag_ack       <= 1'b0;
            pcie_ack       <= 1'b0;
            o_c0_buf_we    <= 1'b0;
            o_c1_buf_we    <= 1'b0;
            o_host_cmd_stb <= 1'b0;
            o_ecc_clear    <= 1'b0;
            o_smb_cmd_stb  <= 1'b0;
            o_bpi_start       <= 1'b0;
            o_dma_cmd_start   <= 1'b0;
            o_dmaq_push_stb   <= 1'b0;
            o_dmaq_ctrl_we    <= 1'b0;
            o_dmaq_irq_we     <= 1'b0;
            o_sock_csr_req    <= 1'b0;
            o_sock_clr_sticky <= 1'b0;
            o_icap_tx_clr     <= 1'b0;
            o_icap_tx_wr_en   <= 1'b0;
            o_icap_rx_clr     <= 1'b0;
            o_icap_rx_rd_en   <= 1'b0;
            o_icap_rd_start   <= 1'b0;

            // Latch BPI Flash completion/error and ICAPE2 completion toggle
            if (i_bpi_done) begin
                bpi_done_sticky_q <= 1'b1;
                bpi_err_sticky_q  <= i_bpi_err;
            end
            if (i_icap_done_tog_sync != icap_done_tog_prev_q) begin
                icap_done_tog_prev_q <= i_icap_done_tog_sync;
                icap_done_sticky_q   <= 1'b1;
            end
            if (i_dcmd_rst_done_tog_sync != dcmd_rst_done_prev_q) begin
                dcmd_rst_done_prev_q   <= i_dcmd_rst_done_tog_sync;
                dcmd_rst_pending_q     <= 1'b0;
                dcmd_rst_done_sticky_q <= 1'b1;
            end
            if (i_dcmd_rst_to_tog_sync != dcmd_rst_to_prev_q) begin
                dcmd_rst_to_prev_q   <= i_dcmd_rst_to_tog_sync;
                dcmd_rst_to_sticky_q <= 1'b1;
            end

            // Sync 250 MHz TLP self-test completion
            st_done_s1 <= i_st_done_tog;
            st_done_s2 <= st_done_s1;
            if (st_done_s2 != st_done_prev) begin
                st_done_prev     <= st_done_s2;
                st_busy_q        <= 1'b0;
                st_done_sticky_q <= 1'b1;
            end

            // Host dual-channel burst completion tracking
            if (host_busy_q) begin
                if (host_lat_cnt_q != 16'hFFFF)
                    host_lat_cnt_q <= host_lat_cnt_q + 16'd1;
                if (i_c0_host_done_pulse) host_c0_done_q <= 1'b1;
                if (i_c1_host_done_pulse) host_c1_done_q <= 1'b1;
                if ((host_c0_done_q || i_c0_host_done_pulse) && c1_done_eff) begin
                    host_busy_q        <= 1'b0;
                    host_done_sticky_q <= 1'b1;
                    host_lat_last_q    <= host_lat_cnt_q;
                end
            end

            // 3-state pipelined CSR arbiter
            case (csr_state_q)
                CSR_IDLE: begin
                    if (any_req) begin
                        txn_is_pcie_q   <= sel_pcie;
                        txn_we_q        <= req_we;
                        if (req_ad[11]) begin
                            o_sock_csr_req   <= 1'b1;
                            o_sock_csr_we    <= req_we;
                            o_sock_csr_addr  <= req_ad[10:0];
                            o_sock_csr_wdata <= req_wd;
                            csr_state_q      <= CSR_SOCK_WAIT;
                        end else begin
                            txn_ad_top_q0_q     <= req_ad[5:2];
                            txn_ad_top_q1_q     <= req_ad[5:2];
                            txn_ad_top_q2_q     <= req_ad[5:2];
                            txn_ad_top_q3_q     <= req_ad[5:2];
                            txn_ad_b3_q     <= req_ad;
                            txn_ad_top_q    <= req_ad;
                            txn_wd_main_q   <= req_wd;
                            txn_wd_b3_q     <= req_wd;
                            if (req_ad[11:8] == 4'h1 || req_ad[11:8] == 4'h2) begin
                                o_ch_buf_idx    <= req_ad[6:2];
                                o_ch_buf_rd_sel <= req_ad[9];
                            end
                            if (req_we && (req_ad[11:8] == 4'h1)) begin
                                o_ch_buf_wdata  <= req_wd;
                                if (!req_ad[7])
                                    o_c0_buf_we <= 1'b1;
                                else
                                    o_c1_buf_we <= 1'b1;
                            end
                            csr_state_q <= CSR_WAIT1;
                        end
                    end
                end

                CSR_WAIT1: begin
                    // Channel subsystems latch o_buf_rdata on this edge; apply local CSR writes here
                    if (txn_we_q && (txn_ad_top_q[11:8] == 4'h0)) begin
                        case (txn_ad_top_q[7:2])
                            6'h06: begin // 0x018 CTRL
                                o_stress_en       <= txn_wd_main_q[0];
                                o_soft_pcie_perst <= txn_wd_main_q[1];
                                o_soft_ddr_rst    <= txn_wd_main_q[2];
                            end
                            6'h10: begin // 0x040 HOST_DDR_ADDR
                                o_host_addr <= txn_wd_main_q[24:0];
                            end
                            6'h11: begin // 0x044 SCRATCH
                                scratch_q <= txn_wd_main_q;
                            end
                            6'h12: begin // 0x048 HOST_DDR_CMD (bit0=WR, bit1=RD)
                                if (!host_busy_q && !o_stress_en && i_c0_quiescent &&
                                    i_c0_bist_ever && c1_ready_eff && (txn_wd_main_q[0] || txn_wd_main_q[1])) begin
                                    o_host_we          <= txn_wd_main_q[0];
                                    o_host_cmd_stb     <= 1'b1;
                                    host_busy_q        <= 1'b1;
                                    host_done_sticky_q <= 1'b0;
                                    host_c0_done_q     <= 1'b0;
                                    host_c1_done_q     <= 1'b0;
                                    host_lat_cnt_q     <= 16'd0;
                                end
                            end
                            6'h14: begin // 0x050 TLP_SELFTEST_TRIG
                                if (!st_busy_q) begin
                                    o_st_seed        <= txn_wd_main_q;
                                    o_st_trig_tog    <= ~o_st_trig_tog;
                                    st_busy_q        <= 1'b1;
                                    st_done_sticky_q <= 1'b0;
                                end
                            end
                            6'h1D: begin // 0x074 ECC_CTRL
                                o_ecc_en               <= txn_wd_main_q[0];
                                ecc_inj_en_q           <= txn_wd_main_q[1];
                                ecc_inj_ch0_q          <= txn_wd_main_q[2];
                                ecc_inj_ch1_q          <= txn_wd_main_q[3];
                                o_ecc_clear            <= txn_wd_main_q[4];
                                o_ecc_inj_beat         <= txn_wd_main_q[10:8];
                                o_ecc_stress_scrub_inj <= txn_wd_main_q[12];
                            end
                            6'h1E: ecc_inj_xor_lo_q  <= txn_wd_main_q;       // 0x078
                            6'h1F: ecc_inj_xor_hi_q  <= txn_wd_main_q;       // 0x07C
                            6'h20: ecc_inj_xor_ecc_q <= txn_wd_main_q[7:0];  // 0x080
                            6'h2F: begin // 0x0BC SMBUS_CMD
                                if (!i_smb_busy) begin
                                    o_smb_cmd_word <= txn_wd_main_q;
                                    o_smb_cmd_stb  <= 1'b1;
                                end
                            end
                            default: ;
                        endcase
                    end else if (txn_we_q && (txn_ad_b3_q[11:8] == 4'h3)) begin
                        case (txn_ad_b3_q[7:2])
                            6'h00: o_bpi_addr  <= txn_wd_b3_q[24:0];           // 0x300 REG_BPI_ADDR
                            6'h01: o_bpi_wdata <= txn_wd_b3_q[15:0];           // 0x304 REG_BPI_WDATA
                            6'h03: begin                                       // 0x30C REG_BPI_CTRL
                                o_bpi_cmd <= txn_wd_b3_q[3:0];
                                if (txn_wd_b3_q[4] && !i_bpi_busy) begin
                                    o_bpi_start       <= 1'b1;
                                    bpi_done_sticky_q <= 1'b0;
                                    bpi_err_sticky_q  <= 1'b0;
                                end
                            end
                            6'h08: o_icap_bootaddr <= txn_wd_b3_q;             // 0x320 REG_ICAP_BOOTADDR
                            6'h09: o_icap_armed    <= (txn_wd_b3_q == 32'h4950_5247); // 0x324 REG_ICAP_ARM ("IPRG")
                            6'h0A: begin                                       // 0x328 REG_ICAP_CTRL
                                if (txn_wd_b3_q[0] && o_icap_armed && !i_icap_busy_sync) begin
                                    o_icap_trig_tog    <= ~o_icap_trig_tog;
                                    icap_done_sticky_q <= 1'b0;
                                end
                            end
                            6'h0B: begin                                       // 0x32C REG_ICAP_DATA (WO push TX FIFO)
                                o_icap_tx_wr_data <= txn_wd_b3_q;
                                o_icap_tx_wr_en   <= 1'b1;
                            end
                            6'h0C: begin                                       // 0x330 REG_ICAP_DPR_CTRL
                                o_icap_tx_clr   <= txn_wd_b3_q[0];
                                o_icap_rx_clr   <= txn_wd_b3_q[1];
                                o_icap_rd_start <= txn_wd_b3_q[2];
                                o_icap_rd_count <= txn_wd_b3_q[15:8];
                                o_icap_fw_en    <= txn_wd_b3_q[16];
                            end
                            6'h10: begin                                       // 0x340 REG_DMA_CTRL
                                o_dma_cmd_dir        <= txn_wd_b3_q[1];
                                o_dma_cmd_loopback   <= txn_wd_b3_q[2];
                                o_dma_cmd_ch_sel     <= txn_wd_b3_q[4:3];
                                o_dma_cmd_split_cpld <= txn_wd_b3_q[5];
                                o_dma_cmd_wire_only     <= txn_wd_b3_q[6];
                                o_dma_cmd_stream_bypass <= txn_wd_b3_q[7];
                                if (txn_wd_b3_q[0] && !i_dma_busy) begin
                                    o_dma_cmd_start <= 1'b1;
                                end
                            end
                            6'h12: o_dma_host_addr_lo <= txn_wd_b3_q;          // 0x348 REG_DMA_HOST_LO
                            6'h13: o_dma_host_addr_hi <= txn_wd_b3_q;          // 0x34C REG_DMA_HOST_HI
                            6'h14: o_dma_ddr_addr     <= txn_wd_b3_q[24:0];    // 0x350 REG_DMA_DDR_ADDR
                            6'h15: o_dma_len_bytes    <= txn_wd_b3_q[23:0];    // 0x354 REG_DMA_LEN_BYTES
                            6'h1A: begin                                       // 0x368 REG_DMAQ_PUSH
                                o_dmaq_push_stb   <= 1'b1;
                                o_dmaq_push_flags <= txn_wd_b3_q[7:1];
                            end
                            6'h1C: begin                                       // 0x370 REG_DMAQ_CTRL
                                o_dmaq_ctrl_we    <= 1'b1;
                                o_dmaq_ctrl_wdata <= txn_wd_b3_q;
                            end
                            6'h1F: begin                                       // 0x37C REG_DMAQ_IRQ_CTRL
                                o_dmaq_irq_we     <= 1'b1;
                                o_dmaq_irq_wdata  <= txn_wd_b3_q;
                            end
                            6'h20: begin                                       // 0x380 REG_SOCK_CTRL
                                o_sock_soft_rst    <= txn_wd_b3_q[0];
                                o_sock_clr_sticky  <= txn_wd_b3_q[1];
                                o_sock_c0_drain    <= txn_wd_b3_q[2];
                                o_sock_c1_drain    <= txn_wd_b3_q[3];
                                o_sock_pr_decouple <= txn_wd_b3_q[4];
                            end
                            6'h22: begin                                       // 0x388 REG_PCIE_DCMD_RESTORE
                                if ((txn_wd_b3_q[31:16] == 16'h5A3C) && !dcmd_rst_pending_q && !i_dcmd_rst_busy_sync) begin
                                    o_dcmd_rst_val         <= {1'b0, txn_wd_b3_q[14:0]};
                                    o_dcmd_rst_tog         <= ~o_dcmd_rst_tog;
                                    dcmd_rst_pending_q     <= 1'b1;
                                    dcmd_rst_done_sticky_q <= 1'b0;
                                    dcmd_rst_to_sticky_q   <= 1'b0;
                                end
                            end
                            default: ;
                        endcase
                    end
                    csr_state_q <= CSR_WAIT2;
                end

                CSR_WAIT2: begin
                    // Midpoint forward bridge captures CSR->CH signals; channel captures on next edge
                    csr_state_q <= CSR_WAIT3;
                end

                CSR_WAIT3: begin
                    // Channel subsystem updates wbuf / latches o_buf_rdata on this edge
                    csr_state_q <= CSR_WAIT4;
                end

                CSR_WAIT4: begin
                    // Midpoint return bridge captures o_buf_rdata; stage 1 of non-buffer readback mux
                    rdata_q0_q  <= rmux_b0_q0;
                    rdata_q1_q  <= rmux_b0_q1;
                    rdata_q2_q  <= rmux_b0_q2;
                    rdata_q3_q  <= rmux_b0_q3;
                    rdata_b3_q  <= rmux_b3;
                    if (!txn_we_q && (txn_ad_b3_q[11:8] == 4'h3) && (txn_ad_b3_q[7:2] == 6'h0B) && !i_icap_rx_empty)
                        o_icap_rx_rd_en <= 1'b1;
                    csr_state_q <= CSR_WAIT5;
                end

                CSR_WAIT5: begin
                    // Stage 2 of non-buffer readback mux (buffer rdata captured 1 cycle later in CSR_WAIT6)
                    if (txn_ad_top_q[11:8] == 4'h0) begin
                        case (txn_ad_top_q[7:6])
                            2'd0: rdata_nonbuf_q <= rdata_q0_q;
                            2'd1: rdata_nonbuf_q <= rdata_q1_q;
                            2'd2: rdata_nonbuf_q <= rdata_q2_q;
                            2'd3: rdata_nonbuf_q <= rdata_q3_q;
                        endcase
                    end else if (txn_ad_top_q[11:8] == 4'h3) begin
                        rdata_nonbuf_q <= rdata_b3_q;
                    end else begin
                        rdata_nonbuf_q <= 32'hDEAD_BEEF;
                    end
                    csr_state_q <= CSR_WAIT6;
                end

                CSR_WAIT6: begin
                    c0_buf_rdata_q <= i_c0_buf_rdata;
                    c1_buf_rdata_q <= i_c1_buf_rdata;
                    csr_state_q    <= CSR_ACK;
                end

                CSR_ACK: begin
                    if (txn_is_pcie_q) begin
                        pcie_ack   <= 1'b1;
                        pcie_rdata <= rdata_final;
                    end else begin
                        jtag_ack   <= 1'b1;
                        jtag_rdata <= rdata_final;
                    end
                    csr_state_q <= CSR_IDLE;
                end

                CSR_SOCK_WAIT: begin
                    if (i_sock_csr_ack) begin
                        if (txn_is_pcie_q) begin
                            pcie_ack   <= 1'b1;
                            pcie_rdata <= i_sock_csr_rdata;
                        end else begin
                            jtag_ack   <= 1'b1;
                            jtag_rdata <= i_sock_csr_rdata;
                        end
                        csr_state_q <= CSR_IDLE;
                    end
                end

                default: csr_state_q <= CSR_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
