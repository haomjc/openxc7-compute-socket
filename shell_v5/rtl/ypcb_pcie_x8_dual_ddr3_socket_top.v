`default_nettype none
`timescale 1ps / 1ps
`include "socket_config.vh"

// Rung-5 Unified Pure-Open-Source SoC for YPCB-00338-1P1 (XC7K480T-2FFG1156I) + DMA8 128-bit @ 250 MHz:
//   - PCIe Gen2 x8 (10EE:7028, 128-bit @ 250 MHz user_clk_out, Option A 0-LUT toggle bridge,
//     hard RAMB36E1 DOB_REG=1 with Stage-3 REGCLKB fix, full AMI BIOS POST-96 fixes)
//   - Dual-Channel 18-Chip 4.50 GiB DDR3-625 (78.125 MHz ctrl / 312.500 MHz DDR, tCK=3.2 ns DLL-ON,
//     4.00 GiB payload + 0.50 GiB Hardware Hsiao (72,64) SECDED ECC, 10.0 GB/s eff / 11.25 GB/s raw)
//   - BPI x16 NOR Flash (Golden immutable lock), ICAPE2 MultiBoot, LM73, PCIe SMBus,
//     Dual 200 MHz Diff Oscillators, JTAG BSCANE2 USER1
module ypcb_pcie_x8_dual_ddr3_socket_top #(
    parameter integer BYTE_LANES         = 9,
    parameter integer CTRL_CLK_PERIOD_PS = 7_500,
    parameter integer DDR3_CLK_PERIOD_PS = 1_875,
    parameter integer WRITE_DQS_180      = 1
) (
    input  wire                      clk50,
    input  wire                      rst_n,

    // Dual Onboard 200 MHz Differential Oscillators (HR Bank 12 AH27/AH28 & HR Bank 17 G25/G26)
    input  wire                      clk200_p,
    input  wire                      clk200_n,
    input  wire                      clk200_1_p,
    input  wire                      clk200_1_n,

    // PCIe Gen2 x8 (Quad 116 CPLL + Quad 115 QPLL/GTGREFCLK)
    input  wire                      pcie_rst_n,
    input  wire                      sys_clk_p,
    input  wire                      sys_clk_n,
    output wire [7:0]                pci_exp_txp,
    output wire [7:0]                pci_exp_txn,
    input  wire [7:0]                pci_exp_rxp,
    input  wire [7:0]                pci_exp_rxn,

    // Channel 0 DDR3-625 (HR Banks 12/13/14, 9 chips = 72-bit = 2.00 GiB payload + 0.25 GiB SECDED ECC)
    output wire [0:0]                c0_ddr3_ck_p,
    output wire [0:0]                c0_ddr3_ck_n,
    output wire                      c0_ddr3_reset_n,
    output wire [0:0]                c0_ddr3_cke,
    output wire [0:0]                c0_ddr3_cs_n,
    output wire                      c0_ddr3_ras_n,
    output wire                      c0_ddr3_cas_n,
    output wire                      c0_ddr3_we_n,
    output wire [14:0]               c0_ddr3_addr,
    output wire [2:0]                c0_ddr3_ba,
    inout  wire [8*BYTE_LANES-1:0]   c0_ddr3_dq,
    inout  wire [BYTE_LANES-1:0]     c0_ddr3_dqs_p,
    inout  wire [BYTE_LANES-1:0]     c0_ddr3_dqs_n,
    output wire [0:0]                c0_ddr3_odt,

    // Channel 1 DDR3-625 (HR Banks 16/17/18, 9 chips = 72-bit = 2.00 GiB payload + 0.25 GiB SECDED ECC)
    output wire [0:0]                c1_ddr3_ck_p,
    output wire [0:0]                c1_ddr3_ck_n,
    output wire                      c1_ddr3_reset_n,
    output wire [0:0]                c1_ddr3_cke,
    output wire [0:0]                c1_ddr3_cs_n,
    output wire                      c1_ddr3_ras_n,
    output wire                      c1_ddr3_cas_n,
    output wire                      c1_ddr3_we_n,
    output wire [14:0]               c1_ddr3_addr,
    output wire [2:0]                c1_ddr3_ba,
    inout  wire [8*BYTE_LANES-1:0]   c1_ddr3_dq,
    inout  wire [BYTE_LANES-1:0]     c1_ddr3_dqs_p,
    inout  wire [BYTE_LANES-1:0]     c1_ddr3_dqs_n,
    output wire [0:0]                c1_ddr3_odt,

    // Onboard TI LM73 PCB temperature sensor (I2C + ALERT)
    inout  wire                      lm73_scl,
    inout  wire                      lm73_sda,
    input  wire                      lm73_alert,

    // PCIe Edge SMBus / I2C (R26 = SCL, R27 = SDA, HR Bank 15 LVCMOS18)
    inout  wire                      pcie_smb_scl,
    inout  wire                      pcie_smb_sda,

    // Onboard Micron MT28GU512AAA1EGC-0SIT 64 MiB BPI x16 NOR Flash (45 pins, HR Banks 14 & 15 LVCMOS18)
    output wire [25:1]               flash_a,
    inout  wire [15:0]               flash_dq,
    output wire                      flash_wen,
    output wire                      flash_oen,
    output wire                      flash_ce_n,
    output wire                      flash_adv,

    output wire [2:0]                led
);
    // -------------------------------------------------------------------------
    // 1. Dedicated DDR3-625 PLL (clk50 AA28 -> 78.125 / 312.5 / 208.333 / 312.5@90)
    // -------------------------------------------------------------------------
    wire controller_clk;
    wire ddr3_clk;
    wire ref_clk;
    wire ddr3_clk_90;
    wire ddr_pll_locked;

    clk_wiz clk_wiz_inst (
        .clk_in1  (clk50),
        .clk_out1 (controller_clk),
        .clk_out2 (ddr3_clk),
        .clk_out3 (ref_clk),
        .clk_out4 (ddr3_clk_90),
        .reset    (!rst_n),
        .locked   (ddr_pll_locked)
    );

    wire sys_rst_n_raw = rst_n && ddr_pll_locked;
    wire soft_ddr_rst;

    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg csr_rst_n_q1 = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg csr_rst_n_q2 = 1'b0;
    always @(posedge controller_clk) begin
        csr_rst_n_q1 <= sys_rst_n_raw;
        csr_rst_n_q2 <= csr_rst_n_q1;
    end
    wire sys_rst_n     = csr_rst_n_q2;
    wire ddr_rst_n_raw = sys_rst_n_raw && !soft_ddr_rst;

    reg [15:0] por_cnt = 16'd0;
    always @(posedge controller_clk) begin
        if (!sys_rst_n)
            por_cnt <= 16'd0;
        else if (!(&por_cnt))
            por_cnt <= por_cnt + 16'd1;
    end
    wire por_done = &por_cnt;

    // Dual Onboard 200 MHz Differential Oscillators
    wire clk200_0_ibuf, clk200_0_bufg;
    wire clk200_1_ibuf, clk200_1_bufg;

    IBUFDS u_ibufds_clk200_0 (.I(clk200_p),   .IB(clk200_n),   .O(clk200_0_ibuf));
    BUFG   u_bufg_clk200_0   (.I(clk200_0_ibuf), .O(clk200_0_bufg));
    IBUFDS u_ibufds_clk200_1 (.I(clk200_1_p), .IB(clk200_1_n), .O(clk200_1_ibuf));
    BUFG   u_bufg_clk200_1   (.I(clk200_1_ibuf), .O(clk200_1_bufg));

    // Manifest-driven Compute Socket clock (`comp_clk`):
    // - `SOCK_TARGET_CLK_KHZ == 200000: zero-overhead direct passthrough from clk200_0_bufg
    // - Otherwise: dedicated MMCME2_ADV divider from 200 MHz clk200_0_bufg (e.g. 200*5/6 = 166.667 MHz),
    //   leaving clk200_0_bufg untouched at 200 MHz for u_diff_clks frequency telemetry.
    wire comp_clk;
    wire comp_clk_locked_sys;
    generate
        if (`SOCK_TARGET_CLK_KHZ == 200000) begin : g_comp_clk_direct
            assign comp_clk            = clk200_0_bufg;
            assign comp_clk_locked_sys = 1'b1;
        end else begin : g_comp_mmcm
            localparam real COMP_MMCM_MULT = (`SOCK_TARGET_CLK_KHZ == 150000) ? 6.000 : 5.000;
            localparam real COMP_MMCM_DIV0 =
                (`SOCK_TARGET_CLK_KHZ == 166667) ? 6.000 :
                (`SOCK_TARGET_CLK_KHZ == 150000) ? 8.000 :
                (`SOCK_TARGET_CLK_KHZ == 142857) ? 7.000 :
                (`SOCK_TARGET_CLK_KHZ == 125000) ? 8.000 :
                (`SOCK_TARGET_CLK_KHZ == 100000) ? 10.000 : 5.000;
            wire comp_mmcm_fb;
            wire comp_clk_raw;
            wire comp_mmcm_locked;
            MMCME2_ADV #(
                .BANDWIDTH            ("OPTIMIZED"),
                .CLKOUT4_CASCADE      ("FALSE"),
                .COMPENSATION         ("ZHOLD"),
                .STARTUP_WAIT         ("FALSE"),
                .DIVCLK_DIVIDE        (1),
                .CLKFBOUT_MULT_F      (COMP_MMCM_MULT),
                .CLKFBOUT_PHASE       (0.000),
                .CLKFBOUT_USE_FINE_PS ("FALSE"),
                .CLKOUT0_DIVIDE_F     (COMP_MMCM_DIV0),
                .CLKOUT0_PHASE        (0.000),
                .CLKOUT0_DUTY_CYCLE   (0.500),
                .CLKOUT0_USE_FINE_PS  ("FALSE"),
                .CLKIN1_PERIOD        (5.000),
                .CLKIN2_PERIOD        (5.000),
                .REF_JITTER1          (0.010)
            ) u_comp_mmcm (
                .CLKIN1       (clk200_0_bufg),
                .CLKIN2       (clk200_0_bufg),
                .CLKINSEL     (1'b1),
                .CLKFBIN      (comp_mmcm_fb),
                .RST          (!rst_n),
                .PWRDWN       (1'b0),
                .CLKFBOUT     (comp_mmcm_fb),
                .CLKFBOUTB    (),
                .CLKOUT0      (comp_clk_raw),
                .CLKOUT0B     (),
                .CLKOUT1      (),
                .CLKOUT1B     (),
                .CLKOUT2      (),
                .CLKOUT2B     (),
                .CLKOUT3      (),
                .CLKOUT3B     (),
                .CLKOUT4      (),
                .CLKOUT5      (),
                .CLKOUT6      (),
                .LOCKED       (comp_mmcm_locked),
                .DCLK         (1'b0),
                .DADDR        (7'd0),
                .DEN          (1'b0),
                .DWE          (1'b0),
                .DI           (16'h0000),
                .DO           (),
                .DRDY         (),
                .PSCLK        (1'b0),
                .PSEN         (1'b0),
                .PSINCDEC     (1'b0),
                .PSDONE       (),
                .CLKINSTOPPED (),
                .CLKFBSTOPPED ()
            );
            BUFG u_bufg_comp_clk (.I(comp_clk_raw), .O(comp_clk));

            (* ASYNC_REG = "TRUE" *) reg comp_lock_s1 = 1'b0;
            (* ASYNC_REG = "TRUE" *) reg comp_lock_s2 = 1'b0;
            always @(posedge controller_clk) begin
                if (!sys_rst_n) begin
                    comp_lock_s1 <= 1'b0;
                    comp_lock_s2 <= 1'b0;
                end else begin
                    comp_lock_s1 <= comp_mmcm_locked;
                    comp_lock_s2 <= comp_lock_s1;
                end
            end
            assign comp_clk_locked_sys = comp_lock_s2;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Compute Socket v1 (4-Plane Plug-and-Play Role @ manifest comp_clk)
    // -------------------------------------------------------------------------
    wire [31:0]  compute_id_w = 32'h534F_434B; // "SOCK"
    wire         sock_csr_req, sock_csr_we, sock_csr_ack;
    wire [10:0]  sock_csr_addr;
    wire [31:0]  sock_csr_wdata, sock_csr_rdata;
    wire         sock_soft_rst, sock_clr_sticky, sock_c0_drain, sock_c1_drain, sock_pr_decouple;
    wire         comp_clk_alive, comp_rst_active, sock_timeout_sticky;
    wire         pr_decoupled_sys;
    wire         sock_axis_quiescent_unused;
    (* ASYNC_REG = "TRUE" *) reg axis_quiescent_s1 = 1'b0, axis_quiescent_s2 = 1'b0;
    always @(posedge controller_clk) begin
        if (!sys_rst_n) begin
            axis_quiescent_s1 <= 1'b0;
            axis_quiescent_s2 <= 1'b0;
        end else begin
            axis_quiescent_s1 <= sock_axis_quiescent_unused;
            axis_quiescent_s2 <= axis_quiescent_s1;
        end
    end

    wire         comp_rst_n;
    wire         k_csr_req, k_csr_we, k_csr_ack;
    wire [10:0]  k_csr_addr;
    wire [31:0]  k_csr_wdata, k_csr_rdata;

    wire         m0_req_valid, m0_req_we, m0_req_ready, m0_wr_done, m0_rd_valid, m0_rd_ready;
    wire [24:0]  m0_req_addr;
    wire [511:0] m0_req_wdata, m0_rd_data;
    wire         m1_req_valid, m1_req_we, m1_req_ready, m1_wr_done, m1_rd_valid, m1_rd_ready;
    wire [24:0]  m1_req_addr;
    wire [511:0] m1_req_wdata, m1_rd_data;

    // Plane 3 kernel-side AXIS-256 wires (comp_clk domain)
    wire         k_s_axis_valid, k_s_axis_last, k_s_axis_ready;
    wire [255:0] k_s_axis_data;
    wire [31:0]  k_s_axis_keep;
    wire         k_m_axis_valid, k_m_axis_last, k_m_axis_ready;
    wire [255:0] k_m_axis_data;
    wire [31:0]  k_m_axis_keep;

    wire         c0_sock_en, c0_sock_stb, c0_sock_we, c0_sock_stall, c0_sock_wr_done, c0_sock_rd_valid, c0_sock_quiescent;
    wire [24:0]  c0_sock_addr;
    wire [511:0] c0_sock_wdata, c0_sock_rd_data;
    wire [7:0]   c0_sock_inflight;
    wire         c0_cdc_quiescent_unused;

    wire         c1_sock_en, c1_sock_stb, c1_sock_we, c1_sock_stall, c1_sock_wr_done, c1_sock_rd_valid, c1_sock_quiescent;
    wire [24:0]  c1_sock_addr;
    wire [511:0] c1_sock_wdata, c1_sock_rd_data;
    wire [7:0]   c1_sock_inflight;
    wire         c1_cdc_quiescent_unused;

    wire sock_mem_quiescent = c0_sock_quiescent && c1_sock_quiescent;
    wire [31:0] sock_status_word = {
        20'd0,
        pr_decoupled_sys,
        axis_quiescent_s2,
        c1_cdc_quiescent_unused,
        c0_cdc_quiescent_unused,
        (`SOCK_ENABLE_AXIS != 0),
        (`SOCK_ENABLE_CH1  != 0),
        (`SOCK_ENABLE_CH0  != 0),
        c1_sock_quiescent,
        c0_sock_quiescent,
        sock_timeout_sticky,
        comp_rst_active,
        comp_clk_alive
    };

    (* keep_hierarchy = "yes" *)
    compute_socket_csr_cdc #(
        .TIMEOUT_CYCLES (1024)
    ) u_sock_csr_cdc (
        .sys_clk           (controller_clk),
        .sys_rst_n         (sys_rst_n),
        .i_soft_rst        (sock_soft_rst || !comp_clk_locked_sys),
        .i_clr_sticky      (sock_clr_sticky),
        .i_mem_quiescent   (sock_mem_quiescent && comp_clk_locked_sys),
        .i_sys_req         (sock_csr_req),
        .i_sys_we          (sock_csr_we),
        .i_sys_addr        (sock_csr_addr),
        .i_sys_wdata       (sock_csr_wdata),
        .o_sys_ack         (sock_csr_ack),
        .o_sys_rdata       (sock_csr_rdata),
        .o_comp_clk_alive  (comp_clk_alive),
        .o_comp_rst_active (comp_rst_active),
        .o_timeout_sticky  (sock_timeout_sticky),
        .comp_clk          (comp_clk),
        .o_comp_rst_n      (comp_rst_n),
        .o_comp_req        (k_csr_req),
        .o_comp_we         (k_csr_we),
        .o_comp_addr       (k_csr_addr),
        .o_comp_wdata      (k_csr_wdata),
        .i_comp_ack        (k_csr_ack),
        .i_comp_rdata      (k_csr_rdata)
    );

    (* keep_hierarchy = "yes" *)
    compute_socket_mem_cdc #(.ENABLE(`SOCK_ENABLE_CH0)) u_sock_c0_cdc (
        .sys_clk         (controller_clk),
        .sys_rst_n       (sys_rst_n),
        .comp_clk        (comp_clk),
        .comp_rst_n      (comp_rst_n),
        .i_drain_req     (sock_soft_rst || sock_c0_drain),
        .o_sys_quiescent (c0_cdc_quiescent_unused),
        .i_req_valid     (m0_req_valid),
        .i_req_we        (m0_req_we),
        .i_req_addr      (m0_req_addr),
        .i_req_wdata     (m0_req_wdata),
        .o_req_ready     (m0_req_ready),
        .o_wr_done       (m0_wr_done),
        .o_rd_valid      (m0_rd_valid),
        .o_rd_data       (m0_rd_data),
        .i_rd_ready      (m0_rd_ready),
        .o_sys_en        (c0_sock_en),
        .o_sys_stb       (c0_sock_stb),
        .o_sys_we        (c0_sock_we),
        .o_sys_addr      (c0_sock_addr),
        .o_sys_wdata     (c0_sock_wdata),
        .i_sys_stall     (c0_sock_stall),
        .i_sys_wr_done   (c0_sock_wr_done),
        .i_sys_rd_valid  (c0_sock_rd_valid),
        .i_sys_rd_data   (c0_sock_rd_data),
        .i_sys_inflight  (c0_sock_inflight)
    );

    (* keep_hierarchy = "yes" *)
    compute_socket_mem_cdc #(.ENABLE(`SOCK_ENABLE_CH1)) u_sock_c1_cdc (
        .sys_clk         (controller_clk),
        .sys_rst_n       (sys_rst_n),
        .comp_clk        (comp_clk),
        .comp_rst_n      (comp_rst_n),
        .i_drain_req     (sock_soft_rst || sock_c1_drain),
        .o_sys_quiescent (c1_cdc_quiescent_unused),
        .i_req_valid     (m1_req_valid),
        .i_req_we        (m1_req_we),
        .i_req_addr      (m1_req_addr),
        .i_req_wdata     (m1_req_wdata),
        .o_req_ready     (m1_req_ready),
        .o_wr_done       (m1_wr_done),
        .o_rd_valid      (m1_rd_valid),
        .o_rd_data       (m1_rd_data),
        .i_rd_ready      (m1_rd_ready),
        .o_sys_en        (c1_sock_en),
        .o_sys_stb       (c1_sock_stb),
        .o_sys_we        (c1_sock_we),
        .o_sys_addr      (c1_sock_addr),
        .o_sys_wdata     (c1_sock_wdata),
        .i_sys_stall     (c1_sock_stall),
        .i_sys_wr_done   (c1_sock_wr_done),
        .i_sys_rd_valid  (c1_sock_rd_valid),
        .i_sys_rd_data   (c1_sock_rd_data),
        .i_sys_inflight  (c1_sock_inflight)
    );

`ifdef SOCK_DPR_MODE
    wire         kd_rst_n;
    wire         kd_csr_req, kd_csr_we, kd_csr_ack;
    wire [10:0]  kd_csr_addr;
    wire [31:0]  kd_csr_wdata, kd_csr_rdata;
    wire         kd_m0_req_valid, kd_m0_req_we, kd_m0_req_ready, kd_m0_wr_done, kd_m0_rd_valid, kd_m0_rd_ready;
    wire [24:0]  kd_m0_req_addr;
    wire [511:0] kd_m0_req_wdata, kd_m0_rd_data;
    wire         kd_m1_req_valid, kd_m1_req_we, kd_m1_req_ready, kd_m1_wr_done, kd_m1_rd_valid, kd_m1_rd_ready;
    wire [24:0]  kd_m1_req_addr;
    wire [511:0] kd_m1_req_wdata, kd_m1_rd_data;
    wire         kd_s_axis_valid, kd_s_axis_last, kd_s_axis_ready;
    wire [255:0] kd_s_axis_data;
    wire [31:0]  kd_s_axis_keep;
    wire         kd_m_axis_valid, kd_m_axis_last, kd_m_axis_ready;
    wire [255:0] kd_m_axis_data;
    wire [31:0]  kd_m_axis_keep;

`ifdef SOCK_PR_DEC_MODE
    localparam integer PR_DEC_DATA_PLANE_MODE = `SOCK_PR_DEC_MODE;
`else
    localparam integer PR_DEC_DATA_PLANE_MODE = 0;
`endif
    (* keep_hierarchy = "yes" *)
    pr_decoupler #(
        .DATA_PLANE_MODE (PR_DEC_DATA_PLANE_MODE),
        .ENABLE_CH0      (`SOCK_ENABLE_CH0),
        .ENABLE_CH1      (`SOCK_ENABLE_CH1),
        .ENABLE_AXIS     (`SOCK_ENABLE_AXIS)
    ) u_pr_decoupler (
        .sys_clk           (controller_clk),
        .sys_rst_n         (sys_rst_n),
        .comp_clk          (comp_clk),
        .i_pr_decouple_sys (sock_pr_decouple),
        .o_decoupled_sys   (pr_decoupled_sys),
        .i_s_rst_n         (comp_rst_n),
        .o_k_rst_n         (kd_rst_n),
        .i_s_csr_req       (k_csr_req),
        .i_s_csr_we        (k_csr_we),
        .i_s_csr_addr      (k_csr_addr),
        .i_s_csr_wdata     (k_csr_wdata),
        .o_k_csr_req       (kd_csr_req),
        .o_k_csr_we        (kd_csr_we),
        .o_k_csr_addr      (kd_csr_addr),
        .o_k_csr_wdata     (kd_csr_wdata),
        .i_k_csr_ack       (kd_csr_ack),
        .i_k_csr_rdata     (kd_csr_rdata),
        .o_s_csr_ack       (k_csr_ack),
        .o_s_csr_rdata     (k_csr_rdata),
        .i_k_m0_req_valid  (kd_m0_req_valid),
        .i_k_m0_req_we     (kd_m0_req_we),
        .i_k_m0_req_addr   (kd_m0_req_addr),
        .i_k_m0_req_wdata  (kd_m0_req_wdata),
        .i_k_m0_rd_ready   (kd_m0_rd_ready),
        .o_s_m0_req_valid  (m0_req_valid),
        .o_s_m0_req_we     (m0_req_we),
        .o_s_m0_req_addr   (m0_req_addr),
        .o_s_m0_req_wdata  (m0_req_wdata),
        .o_s_m0_rd_ready   (m0_rd_ready),
        .i_s_m0_req_ready  (m0_req_ready),
        .i_s_m0_wr_done    (m0_wr_done),
        .i_s_m0_rd_valid   (m0_rd_valid),
        .i_s_m0_rd_data    (m0_rd_data),
        .o_k_m0_req_ready  (kd_m0_req_ready),
        .o_k_m0_wr_done    (kd_m0_wr_done),
        .o_k_m0_rd_valid   (kd_m0_rd_valid),
        .o_k_m0_rd_data    (kd_m0_rd_data),
        .i_k_m1_req_valid  (kd_m1_req_valid),
        .i_k_m1_req_we     (kd_m1_req_we),
        .i_k_m1_req_addr   (kd_m1_req_addr),
        .i_k_m1_req_wdata  (kd_m1_req_wdata),
        .i_k_m1_rd_ready   (kd_m1_rd_ready),
        .o_s_m1_req_valid  (m1_req_valid),
        .o_s_m1_req_we     (m1_req_we),
        .o_s_m1_req_addr   (m1_req_addr),
        .o_s_m1_req_wdata  (m1_req_wdata),
        .o_s_m1_rd_ready   (m1_rd_ready),
        .i_s_m1_req_ready  (m1_req_ready),
        .i_s_m1_wr_done    (m1_wr_done),
        .i_s_m1_rd_valid   (m1_rd_valid),
        .i_s_m1_rd_data    (m1_rd_data),
        .o_k_m1_req_ready  (kd_m1_req_ready),
        .o_k_m1_wr_done    (kd_m1_wr_done),
        .o_k_m1_rd_valid   (kd_m1_rd_valid),
        .o_k_m1_rd_data    (kd_m1_rd_data),
        .i_s_s_axis_valid  (k_s_axis_valid),
        .i_s_s_axis_data   (k_s_axis_data),
        .i_s_s_axis_keep   (k_s_axis_keep),
        .i_s_s_axis_last   (k_s_axis_last),
        .i_s_m_axis_ready  (k_m_axis_ready),
        .o_k_s_axis_valid  (kd_s_axis_valid),
        .o_k_s_axis_data   (kd_s_axis_data),
        .o_k_s_axis_keep   (kd_s_axis_keep),
        .o_k_s_axis_last   (kd_s_axis_last),
        .o_k_m_axis_ready  (kd_m_axis_ready),
        .i_k_s_axis_ready  (kd_s_axis_ready),
        .i_k_m_axis_valid  (kd_m_axis_valid),
        .i_k_m_axis_data   (kd_m_axis_data),
        .i_k_m_axis_keep   (kd_m_axis_keep),
        .i_k_m_axis_last   (kd_m_axis_last),
        .o_s_s_axis_ready  (k_s_axis_ready),
        .o_s_m_axis_valid  (k_m_axis_valid),
        .o_s_m_axis_data   (k_m_axis_data),
        .o_s_m_axis_keep   (k_m_axis_keep),
        .o_s_m_axis_last   (k_m_axis_last)
    );
`else
    // Direct zero-latency pass-through for non-DPR high-throughput builds;
    // still surface synchronized decouple status bit for CSR inspection.
    (* ASYNC_REG = "TRUE" *) reg dec_fb_s1 = 1'b0, dec_fb_s2 = 1'b0;
    always @(posedge controller_clk) begin
        if (!sys_rst_n) begin
            dec_fb_s1 <= 1'b0;
            dec_fb_s2 <= 1'b0;
        end else begin
            dec_fb_s1 <= sock_pr_decouple;
            dec_fb_s2 <= dec_fb_s1;
        end
    end
    assign pr_decoupled_sys = dec_fb_s2;

    wire         kd_rst_n        = comp_rst_n;
    wire         kd_csr_req      = k_csr_req;
    wire         kd_csr_we       = k_csr_we;
    wire [10:0]  kd_csr_addr     = k_csr_addr;
    wire [31:0]  kd_csr_wdata    = k_csr_wdata;
    wire         kd_csr_ack;
    wire [31:0]  kd_csr_rdata;
    assign       k_csr_ack       = kd_csr_ack;
    assign       k_csr_rdata     = kd_csr_rdata;
    wire         kd_m0_req_valid, kd_m0_req_we, kd_m0_rd_ready;
    wire [24:0]  kd_m0_req_addr;
    wire [511:0] kd_m0_req_wdata;
    assign       m0_req_valid    = kd_m0_req_valid;
    assign       m0_req_we       = kd_m0_req_we;
    assign       m0_req_addr     = kd_m0_req_addr;
    assign       m0_req_wdata    = kd_m0_req_wdata;
    assign       m0_rd_ready     = kd_m0_rd_ready;
    wire         kd_m0_req_ready = m0_req_ready;
    wire         kd_m0_wr_done   = m0_wr_done;
    wire         kd_m0_rd_valid  = m0_rd_valid;
    wire [511:0] kd_m0_rd_data   = m0_rd_data;
    wire         kd_m1_req_valid, kd_m1_req_we, kd_m1_rd_ready;
    wire [24:0]  kd_m1_req_addr;
    wire [511:0] kd_m1_req_wdata;
    assign       m1_req_valid    = kd_m1_req_valid;
    assign       m1_req_we       = kd_m1_req_we;
    assign       m1_req_addr     = kd_m1_req_addr;
    assign       m1_req_wdata    = kd_m1_req_wdata;
    assign       m1_rd_ready     = kd_m1_rd_ready;
    wire         kd_m1_req_ready = m1_req_ready;
    wire         kd_m1_wr_done   = m1_wr_done;
    wire         kd_m1_rd_valid  = m1_rd_valid;
    wire [511:0] kd_m1_rd_data   = m1_rd_data;
    wire         kd_s_axis_valid = k_s_axis_valid;
    wire [255:0] kd_s_axis_data  = k_s_axis_data;
    wire [31:0]  kd_s_axis_keep  = k_s_axis_keep;
    wire         kd_s_axis_last  = k_s_axis_last;
    wire         kd_s_axis_ready;
    assign       k_s_axis_ready  = kd_s_axis_ready;
    wire         kd_m_axis_valid, kd_m_axis_last;
    wire [255:0] kd_m_axis_data;
    wire [31:0]  kd_m_axis_keep;
    assign       k_m_axis_valid  = kd_m_axis_valid;
    assign       k_m_axis_data   = kd_m_axis_data;
    assign       k_m_axis_keep   = kd_m_axis_keep;
    assign       k_m_axis_last   = kd_m_axis_last;
    wire         kd_m_axis_ready = k_m_axis_ready;
`endif

    (* keep_hierarchy = "yes" *)
    compute_kernel_top u_compute_zone (
        .clk            (comp_clk),
        .rst_n          (kd_rst_n),
        .i_csr_req      (kd_csr_req),
        .i_csr_we       (kd_csr_we),
        .i_csr_addr     (kd_csr_addr),
        .i_csr_wdata    (kd_csr_wdata),
        .o_csr_ack      (kd_csr_ack),
        .o_csr_rdata    (kd_csr_rdata),
        .o_m0_req_valid (kd_m0_req_valid),
        .o_m0_req_we    (kd_m0_req_we),
        .o_m0_req_addr  (kd_m0_req_addr),
        .o_m0_req_wdata (kd_m0_req_wdata),
        .i_m0_req_ready (kd_m0_req_ready),
        .i_m0_wr_done   (kd_m0_wr_done),
        .i_m0_rd_valid  (kd_m0_rd_valid),
        .i_m0_rd_data   (kd_m0_rd_data),
        .o_m0_rd_ready  (kd_m0_rd_ready),
        .o_m1_req_valid (kd_m1_req_valid),
        .o_m1_req_we    (kd_m1_req_we),
        .o_m1_req_addr  (kd_m1_req_addr),
        .o_m1_req_wdata (kd_m1_req_wdata),
        .i_m1_req_ready (kd_m1_req_ready),
        .i_m1_wr_done   (kd_m1_wr_done),
        .i_m1_rd_valid  (kd_m1_rd_valid),
        .i_m1_rd_data   (kd_m1_rd_data),
        .o_m1_rd_ready  (kd_m1_rd_ready),
        // Plane 3 AXIS-256 Stream Bypass (via u_sock_axis_cdc)
        .i_s_axis_valid (kd_s_axis_valid),
        .i_s_axis_data  (kd_s_axis_data),
        .i_s_axis_keep  (kd_s_axis_keep),
        .i_s_axis_last  (kd_s_axis_last),
        .o_s_axis_ready (kd_s_axis_ready),
        .o_m_axis_valid (kd_m_axis_valid),
        .o_m_axis_data  (kd_m_axis_data),
        .o_m_axis_keep  (kd_m_axis_keep),
        .o_m_axis_last  (kd_m_axis_last),
        .i_m_axis_ready (kd_m_axis_ready)
    );

    // -------------------------------------------------------------------------
    // 2. PCIe Gen2 x8 Hard Block (Q116 CPLL + Q115 QPLL/GTGREFCLK, 128b @ 250M)
    // -------------------------------------------------------------------------
    wire pcie_rst_n_ibuf;
    IBUF u_perst_ibuf (.I(pcie_rst_n), .O(pcie_rst_n_ibuf));

    wire soft_pcie_perst;
    wire pcie_rst_n_eff = pcie_rst_n_ibuf && por_done && !soft_pcie_perst;

    wire sys_clk_gt;
    IBUFDS_GTE2 u_refclk_ibuf (
        .O     (sys_clk_gt),
        .ODIV2 (),
        .CEB   (1'b0),
        .I     (sys_clk_p),
        .IB    (sys_clk_n)
    );

    (* keep = "true" *) wire user_clk_out;
    wire         user_reset_out;
    wire         user_lnk_up;
    wire         pipe_mmcm_lock;
    wire [127:0] m_axis_rx_tdata, s_axis_tx_tdata;
    wire         m_axis_rx_tvalid, m_axis_rx_tready, m_axis_rx_tlast;
    wire [15:0]  m_axis_rx_tkeep, s_axis_tx_tkeep;
    wire [21:0]  m_axis_rx_tuser;
    wire         s_axis_tx_tvalid, s_axis_tx_tready, s_axis_tx_tlast;
    wire [3:0]   s_axis_tx_tuser;

    wire [4:0]  gt_reset_fsm;
    wire [5:0]  pl_ltssm_state;
    wire        pl_sel_lnk_rate;
    wire [1:0]  pl_sel_lnk_width;
    wire        phy_rdy_n;
    wire [7:0]  dbg_cpll_lock;
    wire [1:0]  dbg_qpll_lock;
    wire [7:0]  dbg_txresetdone;
    wire [7:0]  dbg_rxresetdone;
    wire [7:0]  dbg_rxdetect_found;
    wire [7:0]  dbg_rxchanisaligned;
    wire [7:0]  cfg_bus_number;
    wire [4:0]  cfg_device_number;
    wire [2:0]  cfg_function_number;
    wire [15:0] cfg_command;
    wire [15:0] cfg_dcommand;
    wire [15:0] cfg_lstatus;
    wire [15:0] cfg_lcommand;
    wire        cfg_to_turnoff;
    wire [31:0] cfg_mgmt_di;
    wire [3:0]  cfg_mgmt_byte_en;
    wire [9:0]  cfg_mgmt_dwaddr;
    wire        cfg_mgmt_wr_en, cfg_mgmt_rd_en, cfg_mgmt_rd_wr_done;
    wire [31:0] cfg_mgmt_do_unused;
    wire [15:0] dcmd_rst_val;
    wire        dcmd_rst_tog;
    wire        dcmd_rst_busy_u, dcmd_rst_done_tog_u, dcmd_rst_to_tog_u;
    (* ASYNC_REG = "TRUE" *) reg dcmd_rst_busy_s1 = 1'b0, dcmd_rst_busy_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg dcmd_rst_done_s1 = 1'b0, dcmd_rst_done_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg dcmd_rst_to_s1   = 1'b0, dcmd_rst_to_s2   = 1'b0;
    always @(posedge controller_clk) begin
        if (!sys_rst_n) begin
            dcmd_rst_busy_s1 <= 1'b0; dcmd_rst_busy_s2 <= 1'b0;
            dcmd_rst_done_s1 <= 1'b0; dcmd_rst_done_s2 <= 1'b0;
            dcmd_rst_to_s1   <= 1'b0; dcmd_rst_to_s2   <= 1'b0;
        end else begin
            dcmd_rst_busy_s1 <= dcmd_rst_busy_u;     dcmd_rst_busy_s2 <= dcmd_rst_busy_s1;
            dcmd_rst_done_s1 <= dcmd_rst_done_tog_u; dcmd_rst_done_s2 <= dcmd_rst_done_s1;
            dcmd_rst_to_s1   <= dcmd_rst_to_tog_u;   dcmd_rst_to_s2   <= dcmd_rst_to_s1;
        end
    end

    pcie_7x_x8 #(
        .ALLOW_X8_GEN2                  ("TRUE"),
        .C_DATA_WIDTH                   (128),
        .TRN_DW                         ("TRUE"),
        .USER_CLK_FREQ                  (4),        // 500 MHz user_clk
        .USER_CLK2_DIV2                 ("TRUE"),   // 250 MHz user_clk2 (user_clk_out)
        .PL_FAST_TRAIN                  ("FALSE"),  // Full LTSSM timers
        .LINK_CAP_MAX_LINK_SPEED        (4'h2),     // Gen2 5.0 GT/s
        .LINK_CTRL2_TARGET_LINK_SPEED   (4'h2),
        .LINK_CAP_MAX_LINK_WIDTH        (6'h08),    // x8
        .LTSSM_MAX_LINK_WIDTH           (6'h08),
        .UPCONFIG_CAPABLE               ("TRUE"),
        .LINK_STATUS_SLOT_CLOCK_CONFIG  ("TRUE"),
        .EXTERNAL_MMCM                  ("FALSE"),
        .PCIE_GT_DEVICE                 ("GTX"),
        .PCIE_TXBUF_EN                  ("TRUE"),
        .PCIE_CHAN_BOND                 (1),
        .CFG_VEND_ID                    (16'h10EE),
        .CFG_DEV_ID                     (16'h7028), // Default PCI Device ID
        .BAR0                           (32'hFFFFF000),
        // Upstream-validated BRAM depth & credit tuple
        .DEV_CAP_MAX_PAYLOAD_SUPPORTED  (1),
        .VC0_RX_RAM_LIMIT               (13'h3FF),
        .VC0_TOTAL_CREDITS_CD           (370),
        .VC0_TOTAL_CREDITS_CH           (72),
        .VC0_TOTAL_CREDITS_NPH          (4),
        .VC0_TOTAL_CREDITS_NPD          (8),
        .VC0_TOTAL_CREDITS_PD           (32),
        .VC0_TOTAL_CREDITS_PH           (4),
        .VC0_TX_LASTPACKET              (28)
    ) u_pcie_x8 (
        .pci_exp_txn                    (pci_exp_txn),
        .pci_exp_txp                    (pci_exp_txp),
        .pci_exp_rxn                    (pci_exp_rxn),
        .pci_exp_rxp                    (pci_exp_rxp),
        .pipe_mmcm_rst_n                (1'b1),             // Keep PIPE MMCM alive across warm PERST#
        .pipe_mmcm_lock                 (pipe_mmcm_lock),
        .user_clk_out                   (user_clk_out),
        .dma_clk_125m_out               (dma_clk_125m),
        .user_reset_out                 (user_reset_out),
        .user_lnk_up                    (user_lnk_up),
        .tx_cfg_gnt                     (1'b1),
        .rx_np_ok                       (1'b1),
        .rx_np_req                      (1'b1),
        .cfg_turnoff_ok                 (cfg_to_turnoff),   // CFGPMTURNOFFOKN = ~cfg_to_turnoff = 1'b1 idle
        .cfg_trn_pending                (1'b0),
        .cfg_pm_halt_aspm_l0s           (1'b0),
        .cfg_pm_halt_aspm_l1            (1'b0),
        .cfg_pm_force_state_en          (1'b0),
        .cfg_pm_force_state             (2'b00),
        .cfg_dsn                        (64'h0000_0001_0100_0A35),
        .cfg_pm_wake                    (1'b0),
        .s_axis_tx_tdata                (s_axis_tx_tdata),
        .s_axis_tx_tvalid               (s_axis_tx_tvalid),
        .s_axis_tx_tready               (s_axis_tx_tready),
        .s_axis_tx_tkeep                (s_axis_tx_tkeep),
        .s_axis_tx_tlast                (s_axis_tx_tlast),
        .s_axis_tx_tuser                (s_axis_tx_tuser),
        .m_axis_rx_tdata                (m_axis_rx_tdata),
        .m_axis_rx_tvalid               (m_axis_rx_tvalid),
        .m_axis_rx_tready               (m_axis_rx_tready),
        .m_axis_rx_tkeep                (m_axis_rx_tkeep),
        .m_axis_rx_tlast                (m_axis_rx_tlast),
        .m_axis_rx_tuser                (m_axis_rx_tuser),
        .tx_err_drop                    (),
        .tx_cfg_req                     (),
        .tx_buf_av                      (),
        .cfg_status                     (),
        .cfg_command                    (cfg_command),
        .cfg_dstatus                    (),
        .cfg_dcommand                   (cfg_dcommand),
        .cfg_lstatus                    (cfg_lstatus),
        .cfg_lcommand                   (cfg_lcommand),
        .cfg_dcommand2                  (),
        .cfg_pcie_link_state            (),
        .cfg_to_turnoff                 (cfg_to_turnoff),
        .cfg_bus_number                 (cfg_bus_number),
        .cfg_device_number              (cfg_device_number),
        .cfg_function_number            (cfg_function_number),
        .cfg_pmcsr_pme_en               (),
        .cfg_pmcsr_powerstate           (),
        .cfg_pmcsr_pme_status           (),
        .cfg_received_func_lvl_rst      (),
        .cfg_interrupt                  (pcie_cfg_interrupt),
        .cfg_interrupt_rdy              (pcie_cfg_interrupt_rdy),
        .cfg_interrupt_assert           (1'b0),
        .cfg_interrupt_di               (pcie_cfg_interrupt_di),
        .cfg_interrupt_do               (),
        .cfg_interrupt_mmenable         (),
        .cfg_interrupt_msienable        (pcie_cfg_interrupt_msienable),
        .cfg_interrupt_msixenable       (),
        .cfg_interrupt_msixfm           (),
        .cfg_interrupt_stat             (1'b0),
        .cfg_pciecap_interrupt_msgnum   (5'd0),
        .cfg_mgmt_di                    (cfg_mgmt_di),
        .cfg_mgmt_byte_en               (cfg_mgmt_byte_en),
        .cfg_mgmt_dwaddr                (cfg_mgmt_dwaddr),
        .cfg_mgmt_wr_en                 (cfg_mgmt_wr_en),
        .cfg_mgmt_rd_en                 (cfg_mgmt_rd_en),
        .cfg_mgmt_do                    (cfg_mgmt_do_unused),
        .cfg_mgmt_rd_wr_done            (cfg_mgmt_rd_wr_done),
        .sys_clk                        (sys_clk_gt),
        .sys_rst_n                      (pcie_rst_n_eff),
        .gt_reset_fsm                   (gt_reset_fsm),
        .pl_ltssm_state                 (pl_ltssm_state),
        .pipe_pclk_in                   (1'b0),
        .pipe_dclk_in                   (1'b0),
        .pipe_oobclk_in                 (1'b0),
        .pipe_userclk1_in               (1'b0),
        .pipe_userclk2_in               (1'b0),
        .pipe_mmcm_lock_in              (1'b0),
        .pipe_rxusrclk_in               (1'b0),
        .pipe_rxoutclk_in               (1'b0),
        .pipe_pclk_sel_out              (),
        .pipe_txoutclk_out              (),
        .pl_sel_lnk_rate                (pl_sel_lnk_rate),
        .pl_sel_lnk_width               (pl_sel_lnk_width),
        .pl_initial_link_width          (),
        .pl_lane_reversal_mode          (),
        .phy_rdy_n_out                  (phy_rdy_n),
        .dbg_cpll_lock                  (dbg_cpll_lock),
        .dbg_qpll_lock                  (dbg_qpll_lock),
        .dbg_txresetdone                (dbg_txresetdone),
        .dbg_rxresetdone                (dbg_rxresetdone),
        .dbg_rxdetect_found             (dbg_rxdetect_found),
        .dbg_rxelecidle_low_ever        (),
        .dbg_rxchanisaligned            (dbg_rxchanisaligned)
    );

    // -------------------------------------------------------------------------
    // 3. 250<->125 MHz AXI-Stream Bridge + 128-bit DMA (DMA8 @ 125 MHz) + BAR0 Completer
    // -------------------------------------------------------------------------
    wire dma_clk_125m;

    reg u250_rst_q = 1'b1;
    pcie_cfg_dcmd_restore u_pcie_dcmd_restore (
        .user_clk              (user_clk_out),
        .user_rst_n            (!u250_rst_q),
        .i_req_tog             (dcmd_rst_tog),
        .i_req_dcmd            (dcmd_rst_val),
        .i_cfg_mgmt_rd_wr_done (cfg_mgmt_rd_wr_done),
        .o_busy                (dcmd_rst_busy_u),
        .o_done_tog            (dcmd_rst_done_tog_u),
        .o_timeout_tog         (dcmd_rst_to_tog_u),
        .o_cfg_mgmt_di         (cfg_mgmt_di),
        .o_cfg_mgmt_byte_en    (cfg_mgmt_byte_en),
        .o_cfg_mgmt_dwaddr     (cfg_mgmt_dwaddr),
        .o_cfg_mgmt_wr_en      (cfg_mgmt_wr_en),
        .o_cfg_mgmt_rd_en      (cfg_mgmt_rd_en)
    );

    always @(posedge user_clk_out) begin
        u250_rst_q <= user_reset_out;
    end

    (* ASYNC_REG = "TRUE" *) reg dma125_rst_s1 = 1'b1, dma125_rst_s2 = 1'b1;
    (* ASYNC_REG = "TRUE" *) reg [15:0] cfg_req_id_125_q = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg cfg_bme_125_q = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] cfg_dcmd_125_q = 16'd0;
    always @(posedge dma_clk_125m) begin
        dma125_rst_s1    <= user_reset_out;
        dma125_rst_s2    <= dma125_rst_s1;
        cfg_req_id_125_q <= {cfg_bus_number, cfg_device_number, cfg_function_number};
        cfg_bme_125_q    <= cfg_command[2];
        cfg_dcmd_125_q   <= cfg_dcommand;
    end

    wire         dma_rx_tvalid, dma_rx_has_b1, dma_rx_tready;
    wire [127:0] dma_rx_tdata0, dma_rx_tdata1;
    wire [15:0]  dma_rx_tkeep0, dma_rx_tkeep1;
    wire         dma_rx_tlast0, dma_rx_tlast1;
    wire [21:0]  dma_rx_tuser0, dma_rx_tuser1;

    wire         dma_tx_tvalid, dma_tx_has_b1, dma_tx_tready;
    wire [127:0] dma_tx_tdata0, dma_tx_tdata1;
    wire [15:0]  dma_tx_tkeep0, dma_tx_tkeep1;
    wire         dma_tx_tlast0, dma_tx_tlast1;

    axis128_250_to_256_125_bridge u_axis_bridge (
        .clk_250        (user_clk_out),
        .rst_250_n      (!u250_rst_q),
        .clk_125        (dma_clk_125m),
        .rst_125_n      (!dma125_rst_s2),
        .pcie_rx_tdata  (m_axis_rx_tdata),
        .pcie_rx_tkeep  (m_axis_rx_tkeep),
        .pcie_rx_tlast  (m_axis_rx_tlast),
        .pcie_rx_tvalid (m_axis_rx_tvalid),
        .pcie_rx_tuser  (m_axis_rx_tuser),
        .pcie_rx_tready (m_axis_rx_tready),
        .dma_rx_tvalid  (dma_rx_tvalid),
        .dma_rx_has_b1  (dma_rx_has_b1),
        .dma_rx_tdata0  (dma_rx_tdata0),
        .dma_rx_tkeep0  (dma_rx_tkeep0),
        .dma_rx_tlast0  (dma_rx_tlast0),
        .dma_rx_tuser0  (dma_rx_tuser0),
        .dma_rx_tdata1  (dma_rx_tdata1),
        .dma_rx_tkeep1  (dma_rx_tkeep1),
        .dma_rx_tlast1  (dma_rx_tlast1),
        .dma_rx_tuser1  (dma_rx_tuser1),
        .dma_rx_tready  (dma_rx_tready),
        .dma_tx_tvalid  (dma_tx_tvalid),
        .dma_tx_has_b1  (dma_tx_has_b1),
        .dma_tx_tdata0  (dma_tx_tdata0),
        .dma_tx_tkeep0  (dma_tx_tkeep0),
        .dma_tx_tlast0  (dma_tx_tlast0),
        .dma_tx_tdata1  (dma_tx_tdata1),
        .dma_tx_tkeep1  (dma_tx_tkeep1),
        .dma_tx_tlast1  (dma_tx_tlast1),
        .dma_tx_tready  (dma_tx_tready),
        .pcie_tx_tdata  (s_axis_tx_tdata),
        .pcie_tx_tkeep  (s_axis_tx_tkeep),
        .pcie_tx_tlast  (s_axis_tx_tlast),
        .pcie_tx_tvalid (s_axis_tx_tvalid),
        .pcie_tx_tuser  (s_axis_tx_tuser),
        .pcie_tx_tready (s_axis_tx_tready)
    );

    wire [127:0] bar0_rx_tdata, bar0_tx_tdata;
    wire [15:0]  bar0_rx_tkeep, bar0_tx_tkeep;
    wire         bar0_rx_tlast, bar0_rx_tvalid, bar0_rx_tready;
    wire [21:0]  bar0_rx_tuser;
    wire         bar0_tx_tlast, bar0_tx_tvalid, bar0_tx_tready;
    wire [3:0]   bar0_tx_tuser;

    wire         pcie_cfg_interrupt, pcie_cfg_interrupt_rdy, pcie_cfg_interrupt_msienable;
    wire [7:0]   pcie_cfg_interrupt_di;
    wire         leg_dma_start, leg_dma_dir, leg_dma_loopback, leg_dma_split_cpld, leg_dma_wire_only, leg_dma_stream_bypass;
    wire [1:0]   leg_dma_ch_sel;
    wire [31:0]  leg_dma_host_addr_lo, leg_dma_host_addr_hi;
    wire [24:0]  leg_dma_ddr_addr;
    wire [23:0]  leg_dma_len_bytes;
    wire         dmaq_push_stb, dmaq_ctrl_we, dmaq_irq_we, dmaq_csr_busy;
    wire [6:0]   dmaq_push_flags;
    wire [31:0]  dmaq_ctrl_wdata, dmaq_irq_wdata;
    wire [31:0]  dmaq_status_word, dmaq_ctrl_word, dmaq_completed, dmaq_total_cycles, dmaq_irq_word;
    wire         dma_cmd_start, dma_cmd_dir, dma_cmd_loopback, dma_cmd_split_cpld, dma_cmd_wire_only, dma_cmd_stream_bypass;
    wire         dma_h2c_axis_tvalid, dma_h2c_axis_tlast, dma_h2c_axis_tready;
    wire [255:0] dma_h2c_axis_tdata;
    wire [31:0]  dma_h2c_axis_tkeep;
    wire         dma_c2h_axis_tvalid, dma_c2h_axis_tlast, dma_c2h_axis_tready;
    wire [255:0] dma_c2h_axis_tdata;
    wire [31:0]  dma_c2h_axis_tkeep;
    wire [1:0]   dma_cmd_ch_sel;
    wire [31:0]  dma_host_addr_lo, dma_host_addr_hi;
    wire [24:0]  dma_ddr_addr;
    wire [23:0]  dma_len_bytes;
    wire         dma_busy, dma_done_sticky, dma_err_bme_off, dma_err_cpl, dma_bme_live;
    wire [7:0]   dma_inflight_tags;
    wire [31:0]  dma_cycles, dma_err_cnt;

    wire         c0_dma_stb, c0_dma_we, c0_f_dma_stb, c0_f_dma_we;
    wire [1:0]   c0_dma_bidx, c0_f_dma_bidx, c0_dma_rd_bidx, c0_t_dma_rd_bidx;
    wire [24:0]  c0_dma_addr, c0_f_dma_addr;
    wire [127:0] c0_dma_wdata, c0_f_dma_wdata;
    wire         c0_dma_stall, c0_dma_wr_done, c0_dma_rd_valid;
    wire [127:0] c0_dma_rd_data;
    wire         c0_t_dma_stall, c0_t_dma_wr_done, c0_t_dma_rd_valid;
    wire [127:0] c0_t_dma_rd_data;

    wire         c1_dma_stb, c1_dma_we, c1_f_dma_stb, c1_f_dma_we;
    wire [1:0]   c1_dma_bidx, c1_f_dma_bidx, c1_dma_rd_bidx, c1_t_dma_rd_bidx;
    wire [24:0]  c1_dma_addr, c1_f_dma_addr;
    wire [127:0] c1_dma_wdata, c1_f_dma_wdata;
    wire         c1_dma_stall, c1_dma_wr_done, c1_dma_rd_valid;
    wire [127:0] c1_dma_rd_data;
    wire         c1_t_dma_stall, c1_t_dma_wr_done, c1_t_dma_rd_valid;
    wire [127:0] c1_t_dma_rd_data;

    dma_desc_queue #(.DEPTH(32), .PTR_W(5)) u_dmaq (
        .sys_clk                   (controller_clk),
        .sys_rst_n                 (sys_rst_n),
        .i_leg_start               (leg_dma_start),
        .i_leg_dir                 (leg_dma_dir),
        .i_leg_loopback            (leg_dma_loopback),
        .i_leg_ch_sel              (leg_dma_ch_sel),
        .i_leg_split_cpld          (leg_dma_split_cpld),
        .i_leg_wire_only           (leg_dma_wire_only),
        .i_leg_stream_bypass       (leg_dma_stream_bypass),
        .i_leg_host_addr_lo        (leg_dma_host_addr_lo),
        .i_leg_host_addr_hi        (leg_dma_host_addr_hi),
        .i_leg_ddr_addr            (leg_dma_ddr_addr),
        .i_leg_len_bytes           (leg_dma_len_bytes),
        .i_q_push_stb              (dmaq_push_stb),
        .i_q_push_flags            (dmaq_push_flags),
        .i_q_ctrl_we               (dmaq_ctrl_we),
        .i_q_ctrl_wdata            (dmaq_ctrl_wdata),
        .i_q_irq_we                (dmaq_irq_we),
        .i_q_irq_wdata             (dmaq_irq_wdata),
        .o_q_status_word           (dmaq_status_word),
        .o_q_ctrl_word             (dmaq_ctrl_word),
        .o_q_completed             (dmaq_completed),
        .o_q_total_cycles          (dmaq_total_cycles),
        .o_q_irq_word              (dmaq_irq_word),
        .o_csr_busy                (dmaq_csr_busy),
        .o_dma_cmd_start           (dma_cmd_start),
        .o_dma_cmd_dir             (dma_cmd_dir),
        .o_dma_cmd_loopback        (dma_cmd_loopback),
        .o_dma_cmd_ch_sel          (dma_cmd_ch_sel),
        .o_dma_cmd_split_cpld      (dma_cmd_split_cpld),
        .o_dma_cmd_wire_only       (dma_cmd_wire_only),
        .o_dma_cmd_stream_bypass   (dma_cmd_stream_bypass),
        .o_dma_host_addr_lo        (dma_host_addr_lo),
        .o_dma_host_addr_hi        (dma_host_addr_hi),
        .o_dma_ddr_addr            (dma_ddr_addr),
        .o_dma_len_bytes           (dma_len_bytes),
        .i_dma_busy                (dma_busy),
        .i_dma_done_sticky         (dma_done_sticky),
        .i_dma_err_bme_off         (dma_err_bme_off),
        .i_dma_err_cpl             (dma_err_cpl),
        .i_dma_cycles              (dma_cycles),
        .pcie_user_clk             (user_clk_out),
        .pcie_user_rst_n           (!u250_rst_q),
        .i_cfg_interrupt_msienable (pcie_cfg_interrupt_msienable),
        .i_cfg_interrupt_rdy       (pcie_cfg_interrupt_rdy),
        .o_cfg_interrupt           (pcie_cfg_interrupt),
        .o_cfg_interrupt_di        (pcie_cfg_interrupt_di)
    );

    pcie_7s_bm_dma_128 u_dma (
        .user_clk           (dma_clk_125m),
        .user_rst_n         (!dma125_rst_s2),
        .i_cfg_requester_id (cfg_req_id_125_q),
        .i_bus_master_en    (cfg_bme_125_q),
        .i_cfg_dcommand     (cfg_dcmd_125_q),
        .s_axis_rx_tvalid   (dma_rx_tvalid),
        .s_axis_rx_has_b1   (dma_rx_has_b1),
        .s_axis_rx_tdata0   (dma_rx_tdata0),
        .s_axis_rx_tkeep0   (dma_rx_tkeep0),
        .s_axis_rx_tlast0   (dma_rx_tlast0),
        .s_axis_rx_tuser0   (dma_rx_tuser0),
        .s_axis_rx_tdata1   (dma_rx_tdata1),
        .s_axis_rx_tkeep1   (dma_rx_tkeep1),
        .s_axis_rx_tlast1   (dma_rx_tlast1),
        .s_axis_rx_tuser1   (dma_rx_tuser1),
        .s_axis_rx_tready   (dma_rx_tready),
        .m_axis_tx_tvalid   (dma_tx_tvalid),
        .m_axis_tx_has_b1   (dma_tx_has_b1),
        .m_axis_tx_tdata0   (dma_tx_tdata0),
        .m_axis_tx_tkeep0   (dma_tx_tkeep0),
        .m_axis_tx_tlast0   (dma_tx_tlast0),
        .m_axis_tx_tdata1   (dma_tx_tdata1),
        .m_axis_tx_tkeep1   (dma_tx_tkeep1),
        .m_axis_tx_tlast1   (dma_tx_tlast1),
        .m_axis_tx_tready   (dma_tx_tready),
        .m_bar0_rx_tdata    (bar0_rx_tdata),
        .m_bar0_rx_tkeep    (bar0_rx_tkeep),
        .m_bar0_rx_tlast    (bar0_rx_tlast),
        .m_bar0_rx_tvalid   (bar0_rx_tvalid),
        .m_bar0_rx_tuser    (bar0_rx_tuser),
        .m_bar0_rx_tready   (bar0_rx_tready),
        .s_bar0_tx_tdata    (bar0_tx_tdata),
        .s_bar0_tx_tkeep    (bar0_tx_tkeep),
        .s_bar0_tx_tlast    (bar0_tx_tlast),
        .s_bar0_tx_tvalid   (bar0_tx_tvalid),
        .s_bar0_tx_tuser    (bar0_tx_tuser),
        .s_bar0_tx_tready   (bar0_tx_tready),
        .sys_clk            (controller_clk),
        .sys_rst_n          (sys_rst_n),
        .i_cmd_start        (dma_cmd_start),
        .i_cmd_dir          (dma_cmd_dir),
        .i_cmd_loopback     (dma_cmd_loopback),
        .i_cmd_ch_sel       (dma_cmd_ch_sel),
        .i_cmd_split_cpld   (dma_cmd_split_cpld),
        .i_cmd_wire_only    (dma_cmd_wire_only),
        .i_cmd_stream_bypass(dma_cmd_stream_bypass),
        .i_axis_present     ((`SOCK_ENABLE_AXIS != 0) ? 1'b1 : 1'b0),
        .i_host_addr_lo     (dma_host_addr_lo),
        .i_host_addr_hi     (dma_host_addr_hi),
        .i_ddr_addr         (dma_ddr_addr),
        .i_len_bytes        (dma_len_bytes),
        .o_busy             (dma_busy),
        .o_done_sticky      (dma_done_sticky),
        .o_err_bme_off      (dma_err_bme_off),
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
        .i_c0_dma_stall     (c0_t_dma_stall),
        .i_c0_dma_wr_done   (c0_t_dma_wr_done),
        .i_c0_dma_rd_valid  (c0_t_dma_rd_valid),
        .i_c0_dma_rd_bidx   (c0_t_dma_rd_bidx),
        .i_c0_dma_rd_data   (c0_t_dma_rd_data),
        .o_c1_dma_stb       (c1_dma_stb),
        .o_c1_dma_we        (c1_dma_we),
        .o_c1_dma_bidx      (c1_dma_bidx),
        .o_c1_dma_addr      (c1_dma_addr),
        .o_c1_dma_wdata     (c1_dma_wdata),
        .i_c1_dma_stall     (c1_t_dma_stall),
        .i_c1_dma_wr_done   (c1_t_dma_wr_done),
        .i_c1_dma_rd_valid  (c1_t_dma_rd_valid),
        .i_c1_dma_rd_bidx   (c1_t_dma_rd_bidx),
        .i_c1_dma_rd_data   (c1_t_dma_rd_data),
        .m_axis_h2c_tvalid  (dma_h2c_axis_tvalid),
        .m_axis_h2c_tdata   (dma_h2c_axis_tdata),
        .m_axis_h2c_tkeep   (dma_h2c_axis_tkeep),
        .m_axis_h2c_tlast   (dma_h2c_axis_tlast),
        .m_axis_h2c_tready  (dma_h2c_axis_tready),
        .s_axis_c2h_tvalid  (dma_c2h_axis_tvalid),
        .s_axis_c2h_tdata   (dma_c2h_axis_tdata),
        .s_axis_c2h_tkeep   (dma_c2h_axis_tkeep),
        .s_axis_c2h_tlast   (dma_c2h_axis_tlast),
        .s_axis_c2h_tready  (dma_c2h_axis_tready)
    );

    (* keep_hierarchy = "yes" *)
    compute_socket_axis_cdc #(.ENABLE(`SOCK_ENABLE_AXIS)) u_sock_axis_cdc (
        .dma_clk          (dma_clk_125m),
        .dma_rst_n        (!dma125_rst_s2),
        .comp_clk         (comp_clk),
        .comp_rst_n       (comp_rst_n),
        .i_drain_req      (sock_soft_rst),
        .o_axis_quiescent (sock_axis_quiescent_unused),
        .i_dma_h2c_tvalid (dma_h2c_axis_tvalid),
        .i_dma_h2c_tdata  (dma_h2c_axis_tdata),
        .i_dma_h2c_tkeep  (dma_h2c_axis_tkeep),
        .i_dma_h2c_tlast  (dma_h2c_axis_tlast),
        .o_dma_h2c_tready (dma_h2c_axis_tready),
        .o_dma_c2h_tvalid (dma_c2h_axis_tvalid),
        .o_dma_c2h_tdata  (dma_c2h_axis_tdata),
        .o_dma_c2h_tkeep  (dma_c2h_axis_tkeep),
        .o_dma_c2h_tlast  (dma_c2h_axis_tlast),
        .i_dma_c2h_tready (dma_c2h_axis_tready),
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

    wire        pcie_req, pcie_we, pcie_ack;
    wire [11:0] pcie_addr;
    wire [31:0] pcie_wdata, pcie_rdata;

    axis128_pcie_to_csr u_pcie_csr (
        .user_clk         (dma_clk_125m),
        .user_rst_n       (!dma125_rst_s2),
        .cfg_completer_id (cfg_req_id_125_q),
        .s_axis_rx_tdata  (bar0_rx_tdata),
        .s_axis_rx_tkeep  (bar0_rx_tkeep),
        .s_axis_rx_tlast  (bar0_rx_tlast),
        .s_axis_rx_tvalid (bar0_rx_tvalid),
        .s_axis_rx_tuser  (bar0_rx_tuser),
        .s_axis_rx_tready (bar0_rx_tready),
        .m_axis_tx_tdata  (bar0_tx_tdata),
        .m_axis_tx_tkeep  (bar0_tx_tkeep),
        .m_axis_tx_tlast  (bar0_tx_tlast),
        .m_axis_tx_tvalid (bar0_tx_tvalid),
        .m_axis_tx_tuser  (bar0_tx_tuser),
        .m_axis_tx_tready (bar0_tx_tready),
        .sys_clk          (controller_clk),
        .sys_rst_n        (sys_rst_n),
        .csr_req          (pcie_req),
        .csr_we           (pcie_we),
        .csr_addr         (pcie_addr),
        .csr_wdata        (pcie_wdata),
        .csr_ack          (pcie_ack),
        .csr_rdata        (pcie_rdata)
    );

    // Gray-coded TLP packet counters on user_clk_out -> controller_clk
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg user_rst_cnt_q = 1'b1;
    reg       tx_pkt_fire_u = 1'b0;
    reg       rx_pkt_fire_u = 1'b0;
    reg [7:0] tx_pkt_cnt_u  = 8'd0;
    reg [7:0] rx_pkt_cnt_u  = 8'd0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] tx_pkt_gray_u = 8'd0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] rx_pkt_gray_u = 8'd0;
    always @(posedge user_clk_out) begin
        user_rst_cnt_q <= user_reset_out;
        if (user_rst_cnt_q) begin
            tx_pkt_fire_u <= 1'b0;
            rx_pkt_fire_u <= 1'b0;
            tx_pkt_cnt_u  <= 8'd0;
            rx_pkt_cnt_u  <= 8'd0;
            tx_pkt_gray_u <= 8'd0;
            rx_pkt_gray_u <= 8'd0;
        end else begin
            tx_pkt_fire_u <= (s_axis_tx_tvalid && s_axis_tx_tready && s_axis_tx_tlast);
            rx_pkt_fire_u <= (m_axis_rx_tvalid && m_axis_rx_tready && m_axis_rx_tlast);
            if (tx_pkt_fire_u)
                tx_pkt_cnt_u <= tx_pkt_cnt_u + 8'd1;
            if (rx_pkt_fire_u)
                rx_pkt_cnt_u <= rx_pkt_cnt_u + 8'd1;
            tx_pkt_gray_u <= tx_pkt_cnt_u ^ {1'b0, tx_pkt_cnt_u[7:1]};
            rx_pkt_gray_u <= rx_pkt_cnt_u ^ {1'b0, rx_pkt_cnt_u[7:1]};
        end
    end

    function [7:0] gray2bin8;
        input [7:0] g;
        begin
            gray2bin8[7] = g[7];
            gray2bin8[6] = g[7] ^ g[6];
            gray2bin8[5] = g[7] ^ g[6] ^ g[5];
            gray2bin8[4] = g[7] ^ g[6] ^ g[5] ^ g[4];
            gray2bin8[3] = g[7] ^ g[6] ^ g[5] ^ g[4] ^ g[3];
            gray2bin8[2] = g[7] ^ g[6] ^ g[5] ^ g[4] ^ g[3] ^ g[2];
            gray2bin8[1] = g[7] ^ g[6] ^ g[5] ^ g[4] ^ g[3] ^ g[2] ^ g[1];
            gray2bin8[0] = g[7] ^ g[6] ^ g[5] ^ g[4] ^ g[3] ^ g[2] ^ g[1] ^ g[0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // 4. JTAG BSCANE2 + LM73 + Dual 200MHz Freq Meter + SMBus + BPI + ICAP
    // -------------------------------------------------------------------------
    wire        jtag_req, jtag_we, jtag_ack;
    wire [11:0] jtag_addr;
    wire [31:0] jtag_wdata, jtag_rdata;

    jtag_bscan_axil_bridge u_jtag (
        .sys_clk   (controller_clk),
        .sys_rst_n (sys_rst_n),
        .csr_req   (jtag_req),
        .csr_we    (jtag_we),
        .csr_addr  (jtag_addr),
        .csr_wdata (jtag_wdata),
        .csr_ack   (jtag_ack),
        .csr_rdata (jtag_rdata)
    );

    wire        lm73_ack_ok, lm73_alert_pin;
    wire [6:0]  lm73_found_addr;
    wire [15:0] lm73_chip_id, lm73_temp_raw;

    lm73_i2c_poller #(.QTR_DIV(333)) u_lm73 (
        .clk          (controller_clk),
        .rst_n        (sys_rst_n),
        .lm73_scl     (lm73_scl),
        .lm73_sda     (lm73_sda),
        .lm73_alert   (lm73_alert),
        .o_ack_ok     (lm73_ack_ok),
        .o_found_addr (lm73_found_addr),
        .o_chip_id    (lm73_chip_id),
        .o_temp_raw   (lm73_temp_raw),
        .o_alert_pin  (lm73_alert_pin)
    );

    wire        ecc_clear;
    wire [15:0] diff_gate_seq;
    wire [2:0]  diff_alive_mask;
    wire [1:0]  diff_glitch_mask;
    wire [31:0] diff0_cyc_100ms, diff1_cyc_100ms, pcie_uclk_100ms;

    diff_clk_freq_meter #(.GATE_CYCLES(13_333_333)) u_diff_clks (
        .ref_clk             (controller_clk),
        .rst_n               (sys_rst_n),
        .clk_diff0           (clk200_0_bufg),
        .clk_diff1           (clk200_1_bufg),
        .clk_pcie250         (user_clk_out),
        .i_clear_glitch      (ecc_clear),
        .o_gate_seq          (diff_gate_seq),
        .o_alive_mask        (diff_alive_mask),
        .o_glitch_mask       (diff_glitch_mask),
        .o_diff0_cyc_100ms   (diff0_cyc_100ms),
        .o_diff1_cyc_100ms   (diff1_cyc_100ms),
        .o_pcie250_cyc_100ms (pcie_uclk_100ms)
    );

    wire        smb_cmd_stb, smb_busy, smb_done, smb_ack_ok, smb_bus_free;
    wire        smb_scl_pin, smb_sda_pin, smb_err_arb, smb_err_to;
    wire [7:0]  smb_last_sniff;
    wire [15:0] smb_start_cnt, smb_rdata16;
    wire [31:0] smb_cmd_word;

    pcie_smbus_controller #(.QTR_DIV(333)) u_pcie_smbus (
        .clk            (controller_clk),
        .rst_n          (sys_rst_n),
        .pcie_smb_scl   (pcie_smb_scl),
        .pcie_smb_sda   (pcie_smb_sda),
        .i_cmd_stb      (smb_cmd_stb),
        .i_cmd_word     (smb_cmd_word),
        .o_busy         (smb_busy),
        .o_done_sticky  (smb_done),
        .o_ack_ok       (smb_ack_ok),
        .o_bus_free     (smb_bus_free),
        .o_scl_pin      (smb_scl_pin),
        .o_sda_pin      (smb_sda_pin),
        .o_err_arb_lost (smb_err_arb),
        .o_err_timeout  (smb_err_to),
        .o_last_sniff   (smb_last_sniff),
        .o_start_cnt    (smb_start_cnt),
        .o_rdata16      (smb_rdata16)
    );

    wire [3:0]  bpi_cmd;
    wire        bpi_start, bpi_busy, bpi_done, bpi_err;
    wire [24:0] bpi_addr;
    wire [15:0] bpi_wdata, bpi_rdata, bpi_status_reg;

    bpi_nor_writer #(.USE_IOBUF(1)) u_bpi (
        .clk              (controller_clk),
        .rst_n            (sys_rst_n),
        .cmd              (bpi_cmd),
        .start            (bpi_start),
        .addr             (bpi_addr),
        .wdata            (bpi_wdata),
        .golden_unlock_ok (1'b0), // Hardware locked: Golden 0x0000_0000..0x017F_FFFF is immutable
        .rdata            (bpi_rdata),
        .status_reg       (bpi_status_reg),
        .busy             (bpi_busy),
        .done             (bpi_done),
        .err              (bpi_err),
        .f_a              (flash_a),
        .f_dq             (flash_dq),
        .f_wen            (flash_wen),
        .f_oen            (flash_oen),
        .f_ce_n           (flash_ce_n),
        .f_adv            (flash_adv)
    );

    // Divide controller_clk (78.125 MHz) by 4 -> 19.531 MHz BUFG for ICAPE2
    reg [1:0] icap_div_q = 2'd0;
    always @(posedge controller_clk) icap_div_q <= icap_div_q + 2'd1;
    wire icap_clk_20m;
    BUFG u_bufg_icap (.I(icap_div_q[1]), .O(icap_clk_20m));

`ifdef SOCK_ICAP_HALF
    localparam integer ICAP_ALLOWED_HALF    = `SOCK_ICAP_HALF;
`else
    localparam integer ICAP_ALLOWED_HALF    = 1;
`endif
`ifdef SOCK_ICAP_ROW
    localparam integer ICAP_ALLOWED_ROW     = `SOCK_ICAP_ROW;
`else
    localparam integer ICAP_ALLOWED_ROW     = 0;
`endif
`ifdef SOCK_ICAP_COL_MIN
    localparam integer ICAP_ALLOWED_COL_MIN = `SOCK_ICAP_COL_MIN;
`else
    localparam integer ICAP_ALLOWED_COL_MIN = 38;
`endif
`ifdef SOCK_ICAP_COL_MAX
    localparam integer ICAP_ALLOWED_COL_MAX = `SOCK_ICAP_COL_MAX;
`else
    localparam integer ICAP_ALLOWED_COL_MAX = 45;
`endif
`ifdef SOCK_ICAP_ALLOW_BT1
    localparam integer ICAP_ALLOW_BT1       = `SOCK_ICAP_ALLOW_BT1;
`else
    localparam integer ICAP_ALLOW_BT1       = 0;
`endif
`ifdef SOCK_ICAP_BT1_COL_MIN
    localparam integer ICAP_BT1_COL_MIN     = `SOCK_ICAP_BT1_COL_MIN;
`else
    localparam integer ICAP_BT1_COL_MIN     = 0;
`endif
`ifdef SOCK_ICAP_BT1_COL_MAX
    localparam integer ICAP_BT1_COL_MAX     = `SOCK_ICAP_BT1_COL_MAX;
`else
    localparam integer ICAP_BT1_COL_MAX     = 0;
`endif
    wire [31:0] icap_dpr_win_word = {
        ICAP_ALLOW_BT1[0],
        5'd0,
        ICAP_ALLOWED_HALF[0],
        ICAP_ALLOWED_ROW[4:0],
        ICAP_ALLOWED_COL_MIN[9:0],
        ICAP_ALLOWED_COL_MAX[9:0]
    };

    wire [31:0] icap_bootaddr;
    wire        icap_armed, icap_trig_tog;
    wire        icap_busy_20m, icap_done_20m, icap_dbg_en_unused;
    wire [31:0] icap_dbg_word_unused;
    wire        icap_fw_en, icap_tx_clr, icap_tx_wr_en, icap_tx_full;
    wire [31:0] icap_tx_wr_data;
    wire [8:0]  icap_tx_count;
    wire        icap_rx_clr, icap_rx_rd_en, icap_rx_empty;
    wire [31:0] icap_rx_rd_data, icap_last_rd_word;
    wire [6:0]  icap_rx_count;
    wire        icap_rd_start, icap_dpr_busy, icap_fw_blocked_sticky;
    wire [7:0]  icap_rd_count;

    (* ASYNC_REG = "TRUE" *) reg icap_rst_s1 = 1'b0, icap_rst_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg icap_trig_s1 = 1'b0, icap_trig_s2 = 1'b0;
    reg icap_trig_prev = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg icap_arm_s1 = 1'b0, icap_arm_s2 = 1'b0;
    reg icap_done_tog_20m = 1'b0;

    always @(posedge icap_clk_20m) begin
        icap_rst_s1 <= sys_rst_n;
        icap_rst_s2 <= icap_rst_s1;
    end

    wire icap_start_20m = (icap_trig_s2 != icap_trig_prev);
    always @(posedge icap_clk_20m) begin
        if (!icap_rst_s2) begin
            icap_trig_s1      <= 1'b0;
            icap_trig_s2      <= 1'b0;
            icap_trig_prev    <= 1'b0;
            icap_arm_s1       <= 1'b0;
            icap_arm_s2       <= 1'b0;
            icap_done_tog_20m <= 1'b0;
        end else begin
            icap_trig_s1   <= icap_trig_tog;
            icap_trig_s2   <= icap_trig_s1;
            icap_trig_prev <= icap_trig_s2;
            icap_arm_s1    <= icap_armed;
            icap_arm_s2    <= icap_arm_s1;
            if (icap_done_20m)
                icap_done_tog_20m <= ~icap_done_tog_20m;
        end
    end

    icap_dpr_ctrl #(
        .USE_ICAPE2          (1),
        .ALLOWED_HALF        (ICAP_ALLOWED_HALF),
        .ALLOWED_ROW         (ICAP_ALLOWED_ROW),
        .ALLOWED_ROW_MIN     (ICAP_ALLOWED_ROW),
        .ALLOWED_ROW_MAX     (ICAP_ALLOWED_ROW),
        .ALLOWED_COL_MIN     (ICAP_ALLOWED_COL_MIN),
        .ALLOWED_COL_MAX     (ICAP_ALLOWED_COL_MAX),
        .ALLOWED_BT0_ONLY    ((ICAP_ALLOW_BT1 == 0) ? 1 : 0),
        .ALLOW_BT1           (ICAP_ALLOW_BT1),
        .ALLOWED_BT1_COL_MIN (ICAP_BT1_COL_MIN),
        .ALLOWED_BT1_COL_MAX (ICAP_BT1_COL_MAX)
    ) u_icap (
        .sys_clk             (controller_clk),
        .sys_rst_n           (sys_rst_n),
        .icap_clk            (icap_clk_20m),
        .icap_rst_n          (icap_rst_s2),
        .start               (icap_start_20m),
        .armed               (icap_arm_s2),
        .bootaddr            (icap_bootaddr),
        .busy                (icap_busy_20m),
        .done                (icap_done_20m),
        .dbg_last_word       (icap_dbg_word_unused),
        .dbg_icap_en         (icap_dbg_en_unused),
        .i_fw_en             (icap_fw_en),
        .i_tx_fifo_clr       (icap_tx_clr),
        .i_tx_wr_en          (icap_tx_wr_en),
        .i_tx_wr_data        (icap_tx_wr_data),
        .o_tx_full           (icap_tx_full),
        .o_tx_count          (icap_tx_count),
        .i_rx_fifo_clr       (icap_rx_clr),
        .i_rx_rd_en          (icap_rx_rd_en),
        .o_rx_rd_data        (icap_rx_rd_data),
        .o_rx_empty          (icap_rx_empty),
        .o_rx_count          (icap_rx_count),
        .i_rd_start          (icap_rd_start),
        .i_rd_count          (icap_rd_count),
        .o_dpr_busy          (icap_dpr_busy),
        .o_fw_blocked_sticky (icap_fw_blocked_sticky),
        .o_last_rd_word      (icap_last_rd_word)
    );

    (* ASYNC_REG = "TRUE" *) reg icap_busy_s1 = 1'b0, icap_busy_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg icap_done_tog_s1 = 1'b0, icap_done_tog_s2 = 1'b0;
    always @(posedge controller_clk) begin
        if (!sys_rst_n) begin
            icap_busy_s1     <= 1'b0;
            icap_busy_s2     <= 1'b0;
            icap_done_tog_s1 <= 1'b0;
            icap_done_tog_s2 <= 1'b0;
        end else begin
            icap_busy_s1     <= icap_busy_20m;
            icap_busy_s2     <= icap_busy_s1;
            icap_done_tog_s1 <= icap_done_tog_20m;
            icap_done_tog_s2 <= icap_done_tog_s1;
        end
    end

    // -------------------------------------------------------------------------
    // 5. Dual-Channel 18-Chip (4.50 GiB) Hsiao (72,64) SECDED ECC DDR3-625
    // -------------------------------------------------------------------------
    wire        stress_en;
    wire        ecc_en, c0_ecc_inj_en, c1_ecc_inj_en, ecc_stress_scrub_inj;
    wire [2:0]  ecc_inj_beat;
    wire [71:0] ecc_inj_xor72;

    wire        c0_buf_we, c1_buf_we, ch_buf_rd_sel;
    wire [4:0]  ch_buf_idx;
    wire [31:0] ch_buf_wdata;
    wire        host_cmd_stb, host_we;
    wire [24:0] host_addr;

    // CH0 <-> mid bridge <-> CSR signals
    wire        c0_ddr_rst_n, c0_sub_rst_n;
    wire        c0_f_calib_ready, c0_f_bist_ever, c0_f_stress_en, c0_f_ecc_en;
    wire        c0_f_ecc_inj_en, c0_f_ecc_scrub, c0_f_ecc_clear;
    wire [2:0]  c0_f_ecc_inj_beat;
    wire [71:0] c0_f_ecc_inj_xor72;
    wire        c0_f_buf_we, c0_f_buf_rd_sel, c0_f_host_cmd_stb, c0_f_host_we;
    wire [4:0]  c0_f_buf_idx;
    wire [31:0] c0_f_buf_wdata;
    wire [24:0] c0_f_host_addr;

    wire        c0_calib_complete, c0_host_done_pulse, c0_stress_active, c0_quiescent;
    wire [31:0] c0_debug1, c0_debug2, c0_debug3, c0_buf_rdata;
    wire [2:0]  c0_subphase;
    wire [15:0] c0_loop_cnt;
    wire [47:0] c0_verified_bursts;
    wire [23:0] c0_err_cnt;
    wire [7:0]  c0_err_lane_mask;
    wire [31:0] c0_sec_cnt, c0_ded_cnt, c0_last_err_info;
    wire [8:0]  c0_ecc_chip_mask;
    wire [24:0] c0_last_err_addr;

    wire        c0_t_cal, c0_t_idly, c0_t_bist_ever, c0_t_host_done;
    wire        c0_t_stress_active, c0_t_quiescent;
    wire [31:0] c0_t_dbg1, c0_t_dbg2, c0_t_dbg3, c0_t_buf_rdata;
    wire [2:0]  c0_t_subphase;
    wire [15:0] c0_t_loop_cnt;
    wire [47:0] c0_t_verified_bursts;
    wire [23:0] c0_t_err_cnt;
    wire [7:0]  c0_t_err_lane_mask;
    wire [31:0] c0_t_sec_cnt, c0_t_ded_cnt, c0_t_last_err_info;
    wire [8:0]  c0_t_ecc_chip_mask;
    wire [24:0] c0_t_last_err_addr;

    // CH1 <-> mid bridge <-> CSR signals
    wire        c1_ddr_rst_n, c1_sub_rst_n;
    wire        c1_f_calib_ready, c1_f_bist_ever, c1_f_stress_en, c1_f_ecc_en;
    wire        c1_f_ecc_inj_en, c1_f_ecc_scrub, c1_f_ecc_clear;
    wire [2:0]  c1_f_ecc_inj_beat;
    wire [71:0] c1_f_ecc_inj_xor72;
    wire        c1_f_buf_we, c1_f_buf_rd_sel, c1_f_host_cmd_stb, c1_f_host_we;
    wire [4:0]  c1_f_buf_idx;
    wire [31:0] c1_f_buf_wdata;
    wire [24:0] c1_f_host_addr;

    wire        c1_calib_complete, c1_host_done_pulse, c1_stress_active, c1_quiescent;
    wire [31:0] c1_debug1, c1_debug2, c1_debug3, c1_buf_rdata;
    wire [2:0]  c1_subphase;
    wire [15:0] c1_loop_cnt;
    wire [47:0] c1_verified_bursts;
    wire [23:0] c1_err_cnt;
    wire [7:0]  c1_err_lane_mask;
    wire [31:0] c1_sec_cnt, c1_ded_cnt, c1_last_err_info;
    wire [8:0]  c1_ecc_chip_mask;
    wire [24:0] c1_last_err_addr;

    wire        c1_t_cal, c1_t_idly, c1_t_bist_ever, c1_t_host_done;
    wire        c1_t_stress_active, c1_t_quiescent;
    wire [31:0] c1_t_dbg1, c1_t_dbg2, c1_t_dbg3, c1_t_buf_rdata;
    wire [2:0]  c1_t_subphase;
    wire [15:0] c1_t_loop_cnt;
    wire [47:0] c1_t_verified_bursts;
    wire [23:0] c1_t_err_cnt;
    wire [7:0]  c1_t_err_lane_mask;
    wire [31:0] c1_t_sec_cnt, c1_t_ded_cnt, c1_t_last_err_info;
    wire [8:0]  c1_t_ecc_chip_mask;
    wire [24:0] c1_t_last_err_addr;

    wire dual_bist_ready = c0_t_bist_ever && c1_t_bist_ever;

    (* keep_hierarchy = "yes" *)
    ddr3_ch_mid_bridge u_ch0_bridge (
        .clk               (controller_clk),
        .i_sys_rst_n       (sys_rst_n),
        .i_ddr_rst_n_raw   (ddr_rst_n_raw),
        .o_ddr_rst_n       (c0_ddr_rst_n),
        .o_sub_rst_n       (c0_sub_rst_n),
        .i_dual_calib_rdy  (dual_bist_ready),
        .i_stress_en       (stress_en),
        .i_ecc_en          (ecc_en),
        .i_ecc_inj_en      (c0_ecc_inj_en),
        .i_ecc_inj_beat    (ecc_inj_beat),
        .i_ecc_inj_xor72   (ecc_inj_xor72),
        .i_ecc_scrub       (ecc_stress_scrub_inj),
        .i_ecc_clear       (ecc_clear),
        .i_buf_we          (c0_buf_we),
        .i_buf_rd_sel      (ch_buf_rd_sel),
        .i_buf_idx         (ch_buf_idx),
        .i_buf_wdata       (ch_buf_wdata),
        .i_host_cmd_stb    (host_cmd_stb),
        .i_host_we         (host_we),
        .i_host_addr       (host_addr),
        .i_dma_stb         (c0_dma_stb),
        .i_dma_we          (c0_dma_we),
        .i_dma_bidx        (c0_dma_bidx),
        .i_dma_addr        (c0_dma_addr),
        .i_dma_wdata       (c0_dma_wdata),
        .o_f_calib_ready   (c0_f_calib_ready),
        .o_f_bist_ever     (c0_f_bist_ever),
        .o_f_stress_en     (c0_f_stress_en),
        .o_f_ecc_en        (c0_f_ecc_en),
        .o_f_ecc_inj_en    (c0_f_ecc_inj_en),
        .o_f_ecc_inj_beat  (c0_f_ecc_inj_beat),
        .o_f_ecc_inj_xor72 (c0_f_ecc_inj_xor72),
        .o_f_ecc_scrub     (c0_f_ecc_scrub),
        .o_f_ecc_clear     (c0_f_ecc_clear),
        .o_f_buf_we        (c0_f_buf_we),
        .o_f_buf_rd_sel    (c0_f_buf_rd_sel),
        .o_f_buf_idx       (c0_f_buf_idx),
        .o_f_buf_wdata     (c0_f_buf_wdata),
        .o_f_host_cmd_stb  (c0_f_host_cmd_stb),
        .o_f_host_we       (c0_f_host_we),
        .o_f_host_addr     (c0_f_host_addr),
        .o_f_dma_stb       (c0_f_dma_stb),
        .o_f_dma_we        (c0_f_dma_we),
        .o_f_dma_bidx      (c0_f_dma_bidx),
        .o_f_dma_addr      (c0_f_dma_addr),
        .o_f_dma_wdata     (c0_f_dma_wdata),
        .i_ch_cal          (c0_calib_complete),
        .i_ch_dbg1         (c0_debug1),
        .i_ch_dbg2         (c0_debug2),
        .i_ch_dbg3         (c0_debug3),
        .i_ch_buf_rdata    (c0_buf_rdata),
        .i_ch_host_done    (c0_host_done_pulse),
        .i_ch_stress_act   (c0_stress_active),
        .i_ch_quiescent    (c0_quiescent),
        .i_ch_subphase     (c0_subphase),
        .i_ch_loop_cnt     (c0_loop_cnt),
        .i_ch_ver_bursts   (c0_verified_bursts),
        .i_ch_err_cnt      (c0_err_cnt),
        .i_ch_err_lane     (c0_err_lane_mask),
        .i_ch_sec_cnt      (c0_sec_cnt),
        .i_ch_ded_cnt      (c0_ded_cnt),
        .i_ch_chip_mask    (c0_ecc_chip_mask),
        .i_ch_last_info    (c0_last_err_info),
        .i_ch_last_addr    (c0_last_err_addr),
        .i_ch_dma_stall    (c0_dma_stall),
        .i_ch_dma_wr_done  (c0_dma_wr_done),
        .i_ch_dma_rd_valid (c0_dma_rd_valid),
        .i_ch_dma_rd_bidx  (c0_dma_rd_bidx),
        .i_ch_dma_rd_data  (c0_dma_rd_data),
        .o_t_cal           (c0_t_cal),
        .o_t_idly          (c0_t_idly),
        .o_t_bist_ever     (c0_t_bist_ever),
        .o_t_dbg1          (c0_t_dbg1),
        .o_t_dbg2          (c0_t_dbg2),
        .o_t_dbg3          (c0_t_dbg3),
        .o_t_buf_rdata     (c0_t_buf_rdata),
        .o_t_host_done     (c0_t_host_done),
        .o_t_stress_act    (c0_t_stress_active),
        .o_t_quiescent     (c0_t_quiescent),
        .o_t_subphase      (c0_t_subphase),
        .o_t_loop_cnt      (c0_t_loop_cnt),
        .o_t_ver_bursts    (c0_t_verified_bursts),
        .o_t_err_cnt       (c0_t_err_cnt),
        .o_t_err_lane      (c0_t_err_lane_mask),
        .o_t_sec_cnt       (c0_t_sec_cnt),
        .o_t_ded_cnt       (c0_t_ded_cnt),
        .o_t_chip_mask     (c0_t_ecc_chip_mask),
        .o_t_last_info     (c0_t_last_err_info),
        .o_t_last_addr     (c0_t_last_err_addr),
        .o_t_dma_stall     (c0_t_dma_stall),
        .o_t_dma_wr_done   (c0_t_dma_wr_done),
        .o_t_dma_rd_valid  (c0_t_dma_rd_valid),
        .o_t_dma_rd_bidx   (c0_t_dma_rd_bidx),
        .o_t_dma_rd_data   (c0_t_dma_rd_data)
    );

    (* keep_hierarchy = "yes" *)
    ddr3_ch_mid_bridge u_ch1_bridge (
        .clk               (controller_clk),
        .i_sys_rst_n       (sys_rst_n),
        .i_ddr_rst_n_raw   (ddr_rst_n_raw),
        .o_ddr_rst_n       (c1_ddr_rst_n),
        .o_sub_rst_n       (c1_sub_rst_n),
        .i_dual_calib_rdy  (dual_bist_ready),
        .i_stress_en       (stress_en),
        .i_ecc_en          (ecc_en),
        .i_ecc_inj_en      (c1_ecc_inj_en),
        .i_ecc_inj_beat    (ecc_inj_beat),
        .i_ecc_inj_xor72   (ecc_inj_xor72),
        .i_ecc_scrub       (ecc_stress_scrub_inj),
        .i_ecc_clear       (ecc_clear),
        .i_buf_we          (c1_buf_we),
        .i_buf_rd_sel      (ch_buf_rd_sel),
        .i_buf_idx         (ch_buf_idx),
        .i_buf_wdata       (ch_buf_wdata),
        .i_host_cmd_stb    (host_cmd_stb),
        .i_host_we         (host_we),
        .i_host_addr       (host_addr),
        .i_dma_stb         (c1_dma_stb),
        .i_dma_we          (c1_dma_we),
        .i_dma_bidx        (c1_dma_bidx),
        .i_dma_addr        (c1_dma_addr),
        .i_dma_wdata       (c1_dma_wdata),
        .o_f_calib_ready   (c1_f_calib_ready),
        .o_f_bist_ever     (c1_f_bist_ever),
        .o_f_stress_en     (c1_f_stress_en),
        .o_f_ecc_en        (c1_f_ecc_en),
        .o_f_ecc_inj_en    (c1_f_ecc_inj_en),
        .o_f_ecc_inj_beat  (c1_f_ecc_inj_beat),
        .o_f_ecc_inj_xor72 (c1_f_ecc_inj_xor72),
        .o_f_ecc_scrub     (c1_f_ecc_scrub),
        .o_f_ecc_clear     (c1_f_ecc_clear),
        .o_f_buf_we        (c1_f_buf_we),
        .o_f_buf_rd_sel    (c1_f_buf_rd_sel),
        .o_f_buf_idx       (c1_f_buf_idx),
        .o_f_buf_wdata     (c1_f_buf_wdata),
        .o_f_host_cmd_stb  (c1_f_host_cmd_stb),
        .o_f_host_we       (c1_f_host_we),
        .o_f_host_addr     (c1_f_host_addr),
        .o_f_dma_stb       (c1_f_dma_stb),
        .o_f_dma_we        (c1_f_dma_we),
        .o_f_dma_bidx      (c1_f_dma_bidx),
        .o_f_dma_addr      (c1_f_dma_addr),
        .o_f_dma_wdata     (c1_f_dma_wdata),
        .i_ch_cal          (c1_calib_complete),
        .i_ch_dbg1         (c1_debug1),
        .i_ch_dbg2         (c1_debug2),
        .i_ch_dbg3         (c1_debug3),
        .i_ch_buf_rdata    (c1_buf_rdata),
        .i_ch_host_done    (c1_host_done_pulse),
        .i_ch_stress_act   (c1_stress_active),
        .i_ch_quiescent    (c1_quiescent),
        .i_ch_subphase     (c1_subphase),
        .i_ch_loop_cnt     (c1_loop_cnt),
        .i_ch_ver_bursts   (c1_verified_bursts),
        .i_ch_err_cnt      (c1_err_cnt),
        .i_ch_err_lane     (c1_err_lane_mask),
        .i_ch_sec_cnt      (c1_sec_cnt),
        .i_ch_ded_cnt      (c1_ded_cnt),
        .i_ch_chip_mask    (c1_ecc_chip_mask),
        .i_ch_last_info    (c1_last_err_info),
        .i_ch_last_addr    (c1_last_err_addr),
        .i_ch_dma_stall    (c1_dma_stall),
        .i_ch_dma_wr_done  (c1_dma_wr_done),
        .i_ch_dma_rd_valid (c1_dma_rd_valid),
        .i_ch_dma_rd_bidx  (c1_dma_rd_bidx),
        .i_ch_dma_rd_data  (c1_dma_rd_data),
        .o_t_cal           (c1_t_cal),
        .o_t_idly          (c1_t_idly),
        .o_t_bist_ever     (c1_t_bist_ever),
        .o_t_dbg1          (c1_t_dbg1),
        .o_t_dbg2          (c1_t_dbg2),
        .o_t_dbg3          (c1_t_dbg3),
        .o_t_buf_rdata     (c1_t_buf_rdata),
        .o_t_host_done     (c1_t_host_done),
        .o_t_stress_act    (c1_t_stress_active),
        .o_t_quiescent     (c1_t_quiescent),
        .o_t_subphase      (c1_t_subphase),
        .o_t_loop_cnt      (c1_t_loop_cnt),
        .o_t_ver_bursts    (c1_t_verified_bursts),
        .o_t_err_cnt       (c1_t_err_cnt),
        .o_t_err_lane      (c1_t_err_lane_mask),
        .o_t_sec_cnt       (c1_t_sec_cnt),
        .o_t_ded_cnt       (c1_t_ded_cnt),
        .o_t_chip_mask     (c1_t_ecc_chip_mask),
        .o_t_last_info     (c1_t_last_err_info),
        .o_t_last_addr     (c1_t_last_err_addr),
        .o_t_dma_stall     (c1_t_dma_stall),
        .o_t_dma_wr_done   (c1_t_dma_wr_done),
        .o_t_dma_rd_valid  (c1_t_dma_rd_valid),
        .o_t_dma_rd_bidx   (c1_t_dma_rd_bidx),
        .o_t_dma_rd_data   (c1_t_dma_rd_data)
    );

    (* keep_hierarchy = "yes" *)
    ddr3_ch_core_wrap #(
        .BYTE_LANES         (BYTE_LANES),
        .CTRL_CLK_PERIOD_PS (CTRL_CLK_PERIOD_PS),
        .DDR3_CLK_PERIOD_PS (DDR3_CLK_PERIOD_PS),
        .WRITE_DQS_180      (WRITE_DQS_180),
        .CH_SALT            (1'b0),
        .IODELAY_GRP        ("DDR3-CH0"),
        .ENABLE_SOCK_PORT   (`SOCK_ENABLE_CH0)
    ) u_ddr3_ch0_wrap (
        .i_controller_clk       (controller_clk),
        .i_ddr3_clk             (ddr3_clk),
        .i_ref_clk              (ref_clk),
        .i_ddr3_clk_90          (ddr3_clk_90),
        .i_ddr_rst_n            (c0_ddr_rst_n),
        .i_sub_rst_n            (c0_sub_rst_n),
        .i_calib_ready          (c0_f_calib_ready),
        .i_bist_ever            (c0_f_bist_ever),
        .i_stress_en            (c0_f_stress_en),
        .i_ecc_en               (c0_f_ecc_en),
        .i_ecc_inj_en           (c0_f_ecc_inj_en),
        .i_ecc_inj_beat         (c0_f_ecc_inj_beat),
        .i_ecc_inj_xor72        (c0_f_ecc_inj_xor72),
        .i_ecc_stress_scrub_inj (c0_f_ecc_scrub),
        .i_ecc_clear            (c0_f_ecc_clear),
        .i_buf_we               (c0_f_buf_we),
        .i_buf_rd_sel           (c0_f_buf_rd_sel),
        .i_buf_idx              (c0_f_buf_idx),
        .i_buf_wdata            (c0_f_buf_wdata),
        .o_buf_rdata            (c0_buf_rdata),
        .i_host_cmd_stb         (c0_f_host_cmd_stb),
        .i_host_we              (c0_f_host_we),
        .i_host_addr            (c0_f_host_addr),
        .o_host_done_pulse      (c0_host_done_pulse),
        .i_dma_stb              (c0_f_dma_stb),
        .i_dma_we               (c0_f_dma_we),
        .i_dma_bidx             (c0_f_dma_bidx),
        .i_dma_addr             (c0_f_dma_addr),
        .i_dma_wdata            (c0_f_dma_wdata),
        .o_dma_stall            (c0_dma_stall),
        .o_dma_wr_done          (c0_dma_wr_done),
        .o_dma_rd_valid         (c0_dma_rd_valid),
        .o_dma_rd_bidx          (c0_dma_rd_bidx),
        .o_dma_rd_data          (c0_dma_rd_data),
        .i_sock_en              (c0_sock_en),
        .i_sock_stb             (c0_sock_stb),
        .i_sock_we              (c0_sock_we),
        .i_sock_addr            (c0_sock_addr),
        .i_sock_wdata           (c0_sock_wdata),
        .o_sock_stall           (c0_sock_stall),
        .o_sock_wr_done         (c0_sock_wr_done),
        .o_sock_rd_valid        (c0_sock_rd_valid),
        .o_sock_rd_data         (c0_sock_rd_data),
        .o_sock_quiescent       (c0_sock_quiescent),
        .o_sock_inflight        (c0_sock_inflight),
        .o_quiescent            (c0_quiescent),
        .o_stress_active        (c0_stress_active),
        .o_subphase             (c0_subphase),
        .o_loop_cnt             (c0_loop_cnt),
        .o_verified_bursts      (c0_verified_bursts),
        .o_err_cnt              (c0_err_cnt),
        .o_err_lane_mask        (c0_err_lane_mask),
        .o_sec_cnt              (c0_sec_cnt),
        .o_ded_cnt              (c0_ded_cnt),
        .o_ecc_chip_mask        (c0_ecc_chip_mask),
        .o_last_err_info        (c0_last_err_info),
        .o_last_err_addr        (c0_last_err_addr),
        .o_ddr3_ck_p            (c0_ddr3_ck_p),
        .o_ddr3_ck_n            (c0_ddr3_ck_n),
        .o_ddr3_reset_n         (c0_ddr3_reset_n),
        .o_ddr3_cke             (c0_ddr3_cke),
        .o_ddr3_cs_n            (c0_ddr3_cs_n),
        .o_ddr3_ras_n           (c0_ddr3_ras_n),
        .o_ddr3_cas_n           (c0_ddr3_cas_n),
        .o_ddr3_we_n            (c0_ddr3_we_n),
        .o_ddr3_addr            (c0_ddr3_addr),
        .o_ddr3_ba              (c0_ddr3_ba),
        .io_ddr3_dq             (c0_ddr3_dq),
        .io_ddr3_dqs_p          (c0_ddr3_dqs_p),
        .io_ddr3_dqs_n          (c0_ddr3_dqs_n),
        .o_ddr3_odt             (c0_ddr3_odt),
        .o_calib_complete       (c0_calib_complete),
        .o_debug1               (c0_debug1),
        .o_debug2               (c0_debug2),
        .o_debug3               (c0_debug3)
    );

    (* keep_hierarchy = "yes" *)
    ddr3_ch_core_wrap #(
        .BYTE_LANES         (BYTE_LANES),
        .CTRL_CLK_PERIOD_PS (CTRL_CLK_PERIOD_PS),
        .DDR3_CLK_PERIOD_PS (DDR3_CLK_PERIOD_PS),
        .WRITE_DQS_180      (WRITE_DQS_180),
        .CH_SALT            (1'b1),
        .IODELAY_GRP        ("DDR3-CH1"),
        .ENABLE_SOCK_PORT   (`SOCK_ENABLE_CH1)
    ) u_ddr3_ch1_wrap (
        .i_controller_clk       (controller_clk),
        .i_ddr3_clk             (ddr3_clk),
        .i_ref_clk              (ref_clk),
        .i_ddr3_clk_90          (ddr3_clk_90),
        .i_ddr_rst_n            (c1_ddr_rst_n),
        .i_sub_rst_n            (c1_sub_rst_n),
        .i_calib_ready          (c1_f_calib_ready),
        .i_bist_ever            (c1_f_bist_ever),
        .i_stress_en            (c1_f_stress_en),
        .i_ecc_en               (c1_f_ecc_en),
        .i_ecc_inj_en           (c1_f_ecc_inj_en),
        .i_ecc_inj_beat         (c1_f_ecc_inj_beat),
        .i_ecc_inj_xor72        (c1_f_ecc_inj_xor72),
        .i_ecc_stress_scrub_inj (c1_f_ecc_scrub),
        .i_ecc_clear            (c1_f_ecc_clear),
        .i_buf_we               (c1_f_buf_we),
        .i_buf_rd_sel           (c1_f_buf_rd_sel),
        .i_buf_idx              (c1_f_buf_idx),
        .i_buf_wdata            (c1_f_buf_wdata),
        .o_buf_rdata            (c1_buf_rdata),
        .i_host_cmd_stb         (c1_f_host_cmd_stb),
        .i_host_we              (c1_f_host_we),
        .i_host_addr            (c1_f_host_addr),
        .o_host_done_pulse      (c1_host_done_pulse),
        .i_dma_stb              (c1_f_dma_stb),
        .i_dma_we               (c1_f_dma_we),
        .i_dma_bidx             (c1_f_dma_bidx),
        .i_dma_addr             (c1_f_dma_addr),
        .i_dma_wdata            (c1_f_dma_wdata),
        .o_dma_stall            (c1_dma_stall),
        .o_dma_wr_done          (c1_dma_wr_done),
        .o_dma_rd_valid         (c1_dma_rd_valid),
        .o_dma_rd_bidx          (c1_dma_rd_bidx),
        .o_dma_rd_data          (c1_dma_rd_data),
        .i_sock_en              (c1_sock_en),
        .i_sock_stb             (c1_sock_stb),
        .i_sock_we              (c1_sock_we),
        .i_sock_addr            (c1_sock_addr),
        .i_sock_wdata           (c1_sock_wdata),
        .o_sock_stall           (c1_sock_stall),
        .o_sock_wr_done         (c1_sock_wr_done),
        .o_sock_rd_valid        (c1_sock_rd_valid),
        .o_sock_rd_data         (c1_sock_rd_data),
        .o_sock_quiescent       (c1_sock_quiescent),
        .o_sock_inflight        (c1_sock_inflight),
        .o_quiescent            (c1_quiescent),
        .o_stress_active        (c1_stress_active),
        .o_subphase             (c1_subphase),
        .o_loop_cnt             (c1_loop_cnt),
        .o_verified_bursts      (c1_verified_bursts),
        .o_err_cnt              (c1_err_cnt),
        .o_err_lane_mask        (c1_err_lane_mask),
        .o_sec_cnt              (c1_sec_cnt),
        .o_ded_cnt              (c1_ded_cnt),
        .o_ecc_chip_mask        (c1_ecc_chip_mask),
        .o_last_err_info        (c1_last_err_info),
        .o_last_err_addr        (c1_last_err_addr),
        .o_ddr3_ck_p            (c1_ddr3_ck_p),
        .o_ddr3_ck_n            (c1_ddr3_ck_n),
        .o_ddr3_reset_n         (c1_ddr3_reset_n),
        .o_ddr3_cke             (c1_ddr3_cke),
        .o_ddr3_cs_n            (c1_ddr3_cs_n),
        .o_ddr3_ras_n           (c1_ddr3_ras_n),
        .o_ddr3_cas_n           (c1_ddr3_cas_n),
        .o_ddr3_we_n            (c1_ddr3_we_n),
        .o_ddr3_addr            (c1_ddr3_addr),
        .o_ddr3_ba              (c1_ddr3_ba),
        .io_ddr3_dq             (c1_ddr3_dq),
        .io_ddr3_dqs_p          (c1_ddr3_dqs_p),
        .io_ddr3_dqs_n          (c1_ddr3_dqs_n),
        .o_ddr3_odt             (c1_ddr3_odt),
        .o_calib_complete       (c1_calib_complete),
        .o_debug1               (c1_debug1),
        .o_debug2               (c1_debug2),
        .o_debug3               (c1_debug3)
    );

    // -------------------------------------------------------------------------
    // 6. Unified Joint CSR (CH0 + CH1 active, glitch-filtered LTSSM & link regs)
    // -------------------------------------------------------------------------
    reg [39:0] stress_active_cycles = 40'd0;

    (* ASYNC_REG = "TRUE" *) reg [5:0]  ltssm_s1 = 6'd0, ltssm_s2 = 6'd0, ltssm_s3 = 6'd0;
    reg [5:0] max_ltssm_state = 6'd0;

    (* ASYNC_REG = "TRUE" *) reg        mmcm_lock_s1 = 1'b0, mmcm_lock_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg        lnk_up_s1    = 1'b0, lnk_up_s2    = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg        urst_s1      = 1'b1, urst_s2      = 1'b1;
    (* ASYNC_REG = "TRUE" *) reg        phyrdy_s1    = 1'b1, phyrdy_s2    = 1'b1;
    (* ASYNC_REG = "TRUE" *) reg        perst_s1     = 1'b0, perst_s2     = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg        rate_s1      = 1'b0, rate_s2      = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [1:0]  width_s1     = 2'd0, width_s2     = 2'd0;
    (* ASYNC_REG = "TRUE" *) reg [1:0]  qpll_s1      = 2'd0, qpll_s2      = 2'd0;
    (* ASYNC_REG = "TRUE" *) reg [4:0]  gtfsm_s1     = 5'd0, gtfsm_s2     = 5'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  cpll_s1      = 8'd0, cpll_s2      = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  txrst_s1     = 8'd0, txrst_s2     = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  rxrst_s1     = 8'd0, rxrst_s2     = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  rxdet_s1     = 8'd0, rxdet_s2     = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  chanalign_s1 = 8'd0, chanalign_s2 = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  bus_s1       = 8'd0, bus_s2       = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [4:0]  dev_s1       = 5'd0, dev_s2       = 5'd0;
    (* ASYNC_REG = "TRUE" *) reg [2:0]  fn_s1        = 3'd0, fn_s2        = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] cmd_s1       = 16'd0, cmd_s2      = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] dcmd_s1      = 16'd0, dcmd_s2     = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] lstatus_s1   = 16'd0, lstatus_s2  = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] lcmd_s1      = 16'd0, lcmd_s2     = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  txg_s1       = 8'd0, txg_s2       = 8'd0;
    (* ASYNC_REG = "TRUE" *) reg [7:0]  rxg_s1       = 8'd0, rxg_s2       = 8'd0;

    always @(posedge controller_clk) begin
        ltssm_s1     <= pl_ltssm_state;      ltssm_s2     <= ltssm_s1; ltssm_s3 <= ltssm_s2;
        mmcm_lock_s1 <= pipe_mmcm_lock;      mmcm_lock_s2 <= mmcm_lock_s1;
        lnk_up_s1    <= user_lnk_up;         lnk_up_s2    <= lnk_up_s1;
        urst_s1      <= user_rst_cnt_q;      urst_s2      <= urst_s1;
        phyrdy_s1    <= phy_rdy_n;           phyrdy_s2    <= phyrdy_s1;
        perst_s1     <= pcie_rst_n_ibuf;     perst_s2     <= perst_s1;
        rate_s1      <= pl_sel_lnk_rate;     rate_s2      <= rate_s1;
        width_s1     <= pl_sel_lnk_width;    width_s2     <= width_s1;
        qpll_s1      <= dbg_qpll_lock;       qpll_s2      <= qpll_s1;
        gtfsm_s1     <= gt_reset_fsm;        gtfsm_s2     <= gtfsm_s1;
        cpll_s1      <= dbg_cpll_lock;       cpll_s2      <= cpll_s1;
        txrst_s1     <= dbg_txresetdone;     txrst_s2     <= txrst_s1;
        rxrst_s1     <= dbg_rxresetdone;     rxrst_s2     <= rxrst_s1;
        rxdet_s1     <= dbg_rxdetect_found;  rxdet_s2     <= rxdet_s1;
        chanalign_s1 <= dbg_rxchanisaligned; chanalign_s2 <= chanalign_s1;
        bus_s1       <= cfg_bus_number;      bus_s2       <= bus_s1;
        dev_s1       <= cfg_device_number;   dev_s2       <= dev_s1;
        fn_s1        <= cfg_function_number; fn_s2        <= fn_s1;
        cmd_s1       <= cfg_command;         cmd_s2       <= cmd_s1;
        dcmd_s1      <= cfg_dcommand;        dcmd_s2      <= dcmd_s1;
        lstatus_s1   <= cfg_lstatus;         lstatus_s2   <= lstatus_s1;
        lcmd_s1      <= cfg_lcommand;        lcmd_s2      <= lcmd_s1;
        txg_s1       <= tx_pkt_gray_u;       txg_s2       <= txg_s1;
        rxg_s1       <= rx_pkt_gray_u;       rxg_s2       <= rxg_s1;

        if (!sys_rst_n) begin
            stress_active_cycles <= 40'd0;
            max_ltssm_state      <= 6'd0;
        end else begin
            if (c0_t_stress_active && c1_t_stress_active)
                stress_active_cycles <= stress_active_cycles + 40'd1;
            if ((ltssm_s2 == ltssm_s3) && (ltssm_s2 <= 6'h25) && (ltssm_s2 > max_ltssm_state))
                max_ltssm_state <= ltssm_s2;
        end
    end

    wire [7:0] tx_tlp_cnt_ctrl = gray2bin8(txg_s2);
    wire [7:0] rx_tlp_cnt_ctrl = gray2bin8(rxg_s2);

    wire [31:0] pcie_status_word_s2 = {
        mmcm_lock_s2, lnk_up_s2, urst_s2, phyrdy_s2, perst_s2,
        rate_s2, width_s2, qpll_s2,
        5'd0,
        gtfsm_s2, max_ltssm_state, ltssm_s2
    };
    wire [31:0] pcie_lanes_word_s2 = {cpll_s2, txrst_s2, rxrst_s2, rxdet_s2};
    wire [31:0] pcie_tlp_bdf_word_s2 = {tx_tlp_cnt_ctrl, rx_tlp_cnt_ctrl, bus_s2, dev_s2, fn_s2};

    wire st_trig_tog;
    wire [31:0] st_seed_unused;

    joint_soc_csr #(
        .ENABLE_CH1 (1),
        .CAPS_WORD  (32'h0803_F26A)
    ) u_csr (
        .clk                    (controller_clk),
        .rst_n                  (sys_rst_n),
        .jtag_req               (jtag_req),
        .jtag_we                (jtag_we),
        .jtag_addr              (jtag_addr),
        .jtag_wdata             (jtag_wdata),
        .jtag_ack               (jtag_ack),
        .jtag_rdata             (jtag_rdata),
        .pcie_req               (pcie_req),
        .pcie_we                (pcie_we),
        .pcie_addr              (pcie_addr),
        .pcie_wdata             (pcie_wdata),
        .pcie_ack               (pcie_ack),
        .pcie_rdata             (pcie_rdata),
        .i_pcie_status_word     (pcie_status_word_s2),
        .i_pcie_lanes_word      (pcie_lanes_word_s2),
        .i_pcie_tlp_bdf_word    (pcie_tlp_bdf_word_s2),
        .i_ddr_pll_locked       (ddr_pll_locked),
        .i_c0_idly              (c0_t_idly),
        .i_c1_idly              (c1_t_idly),
        .i_c0_cal               (c0_t_cal),
        .i_c1_cal               (c1_t_cal),
        .i_c0_bist_ever         (c0_t_bist_ever),
        .i_c1_bist_ever         (c1_t_bist_ever),
        .i_c0_stress_active     (c0_t_stress_active),
        .i_c1_stress_active     (c1_t_stress_active),
        .i_c0_quiescent         (c0_t_quiescent),
        .i_c1_quiescent         (c1_t_quiescent),
        .i_c0_subphase          (c0_t_subphase),
        .i_c1_subphase          (c1_t_subphase),
        .i_c0_loop_cnt          (c0_t_loop_cnt),
        .i_c1_loop_cnt          (c1_t_loop_cnt),
        .i_c0_verified_bursts   (c0_t_verified_bursts),
        .i_c1_verified_bursts   (c1_t_verified_bursts),
        .i_c0_err_cnt           (c0_t_err_cnt),
        .i_c1_err_cnt           (c1_t_err_cnt),
        .i_c0_err_lane_mask     (c0_t_err_lane_mask),
        .i_c1_err_lane_mask     (c1_t_err_lane_mask),
        .i_stress_cyc_div256    (stress_active_cycles[39:8]),
        .i_c0_sec_cnt           (c0_t_sec_cnt),
        .i_c1_sec_cnt           (c1_t_sec_cnt),
        .i_c0_ded_cnt           (c0_t_ded_cnt),
        .i_c1_ded_cnt           (c1_t_ded_cnt),
        .i_c0_ecc_chip_mask     (c0_t_ecc_chip_mask),
        .i_c1_ecc_chip_mask     (c1_t_ecc_chip_mask),
        .i_c0_last_err_info     (c0_t_last_err_info),
        .i_c1_last_err_info     (c1_t_last_err_info),
        .i_c0_last_err_addr     (c0_t_last_err_addr),
        .i_c1_last_err_addr     (c1_t_last_err_addr),
        .i_lm73_ack_ok          (lm73_ack_ok),
        .i_lm73_alert_pin       (lm73_alert_pin),
        .i_lm73_found_addr      (lm73_found_addr),
        .i_lm73_chip_id         (lm73_chip_id),
        .i_lm73_temp_raw        (lm73_temp_raw),
        .i_diff_gate_seq        (diff_gate_seq),
        .i_diff_alive_mask      (diff_alive_mask),
        .i_diff_glitch_mask     (diff_glitch_mask),
        .i_diff0_cyc_100ms      (diff0_cyc_100ms),
        .i_diff1_cyc_100ms      (diff1_cyc_100ms),
        .i_pcie250_cyc_100ms    (pcie_uclk_100ms),
        .i_smb_busy             (smb_busy),
        .i_smb_done             (smb_done),
        .i_smb_ack_ok           (smb_ack_ok),
        .i_smb_bus_free         (smb_bus_free),
        .i_smb_scl_pin          (smb_scl_pin),
        .i_smb_sda_pin          (smb_sda_pin),
        .i_smb_err_arb          (smb_err_arb),
        .i_smb_err_to           (smb_err_to),
        .i_smb_last_sniff       (smb_last_sniff),
        .i_smb_start_cnt        (smb_start_cnt),
        .i_smb_rdata16          (smb_rdata16),
        .o_smb_cmd_stb          (smb_cmd_stb),
        .o_smb_cmd_word         (smb_cmd_word),
        .o_stress_en            (stress_en),
        .o_soft_pcie_perst      (soft_pcie_perst),
        .o_soft_ddr_rst         (soft_ddr_rst),
        .i_c0_debug1            (c0_t_dbg1),
        .i_c0_debug2            (c0_t_dbg2),
        .i_c0_debug3            (c0_t_dbg3),
        .i_c1_debug1            (c1_t_dbg1),
        .i_c1_debug2            (c1_t_dbg2),
        .i_c1_debug3            (c1_t_dbg3),
        .o_ecc_en               (ecc_en),
        .o_c0_ecc_inj_en        (c0_ecc_inj_en),
        .o_c1_ecc_inj_en        (c1_ecc_inj_en),
        .o_ecc_inj_beat         (ecc_inj_beat),
        .o_ecc_inj_xor72        (ecc_inj_xor72),
        .o_ecc_stress_scrub_inj (ecc_stress_scrub_inj),
        .o_ecc_clear            (ecc_clear),
        .o_st_trig_tog          (st_trig_tog),
        .o_st_seed              (st_seed_unused),
        .i_st_done_tog          (st_trig_tog),
        // Expose live PCIe Link Status / Cmd (0x058), rxchanisaligned / Link Cmd (0x05C), and Device Ctrl (0x060)
        .i_st_cpld0_dw0         ({lstatus_s2, cmd_s2}),
        .i_st_cpld0_dw1         ({8'd0, chanalign_s2, lcmd_s2}),
        .i_st_cpld0_dw2         ({16'd0, dcmd_s2}),
        .i_st_cpld0_dw3         (32'd0),
        .i_st_cpld1_dw3         (32'd0),
        .o_c0_buf_we            (c0_buf_we),
        .o_c1_buf_we            (c1_buf_we),
        .o_ch_buf_rd_sel        (ch_buf_rd_sel),
        .o_ch_buf_idx           (ch_buf_idx),
        .o_ch_buf_wdata         (ch_buf_wdata),
        .i_c0_buf_rdata         (c0_t_buf_rdata),
        .i_c1_buf_rdata         (c1_t_buf_rdata),
        .o_host_cmd_stb         (host_cmd_stb),
        .o_host_we              (host_we),
        .o_host_addr            (host_addr),
        .i_c0_host_done_pulse   (c0_t_host_done),
        .i_c1_host_done_pulse   (c1_t_host_done),
        .o_bpi_cmd              (bpi_cmd),
        .o_bpi_start            (bpi_start),
        .o_bpi_addr             (bpi_addr),
        .o_bpi_wdata            (bpi_wdata),
        .i_bpi_rdata            (bpi_rdata),
        .i_bpi_status_reg       (bpi_status_reg),
        .i_bpi_busy             (bpi_busy),
        .i_bpi_done             (bpi_done),
        .i_bpi_err              (bpi_err),
        .o_icap_bootaddr        (icap_bootaddr),
        .o_icap_armed           (icap_armed),
        .o_icap_trig_tog        (icap_trig_tog),
        .i_icap_busy_sync       (icap_busy_s2),
        .i_icap_done_tog_sync   (icap_done_tog_s2),
        .o_icap_fw_en           (icap_fw_en),
        .o_icap_tx_clr          (icap_tx_clr),
        .o_icap_tx_wr_en        (icap_tx_wr_en),
        .o_icap_tx_wr_data      (icap_tx_wr_data),
        .i_icap_tx_full         (icap_tx_full),
        .i_icap_tx_count        (icap_tx_count),
        .o_icap_rx_clr          (icap_rx_clr),
        .o_icap_rx_rd_en        (icap_rx_rd_en),
        .i_icap_rx_rd_data      (icap_rx_rd_data),
        .i_icap_rx_empty        (icap_rx_empty),
        .i_icap_rx_count        (icap_rx_count),
        .o_icap_rd_start        (icap_rd_start),
        .o_icap_rd_count        (icap_rd_count),
        .i_icap_dpr_busy        (icap_dpr_busy),
        .i_icap_fw_blocked_sticky(icap_fw_blocked_sticky),
        .i_icap_last_rd_word    (icap_last_rd_word),
        .i_icap_dpr_win_word    (icap_dpr_win_word),
        .o_dma_cmd_start        (leg_dma_start),
        .o_dma_cmd_dir          (leg_dma_dir),
        .o_dma_cmd_loopback     (leg_dma_loopback),
        .o_dma_cmd_ch_sel       (leg_dma_ch_sel),
        .o_dma_cmd_split_cpld   (leg_dma_split_cpld),
        .o_dma_cmd_wire_only    (leg_dma_wire_only),
        .o_dma_cmd_stream_bypass(leg_dma_stream_bypass),
        .o_dma_host_addr_lo     (leg_dma_host_addr_lo),
        .o_dma_host_addr_hi     (leg_dma_host_addr_hi),
        .o_dma_ddr_addr         (leg_dma_ddr_addr),
        .o_dma_len_bytes        (leg_dma_len_bytes),
        .i_dma_busy             (dmaq_csr_busy),
        .i_dma_done_sticky      (dma_done_sticky),
        .i_dma_err_bme_off      (dma_err_bme_off),
        .i_dma_err_cpl          (dma_err_cpl),
        .i_dma_bme_live         (dma_bme_live),
        .i_dma_inflight_tags    (dma_inflight_tags),
        .i_dma_cycles           (dma_cycles),
        .i_dma_err_cnt          (dma_err_cnt),
        .i_compute_id           (compute_id_w),
        .o_dmaq_push_stb        (dmaq_push_stb),
        .o_dmaq_push_flags      (dmaq_push_flags),
        .o_dmaq_ctrl_we         (dmaq_ctrl_we),
        .o_dmaq_ctrl_wdata      (dmaq_ctrl_wdata),
        .o_dmaq_irq_we          (dmaq_irq_we),
        .o_dmaq_irq_wdata       (dmaq_irq_wdata),
        .i_dmaq_status_word     (dmaq_status_word),
        .i_dmaq_ctrl_word       (dmaq_ctrl_word),
        .i_dmaq_completed       (dmaq_completed),
        .i_dmaq_total_cycles    (dmaq_total_cycles),
        .i_dmaq_irq_word        (dmaq_irq_word),
        .o_sock_csr_req         (sock_csr_req),
        .o_sock_csr_we          (sock_csr_we),
        .o_sock_csr_addr        (sock_csr_addr),
        .o_sock_csr_wdata       (sock_csr_wdata),
        .i_sock_csr_ack         (sock_csr_ack),
        .i_sock_csr_rdata       (sock_csr_rdata),
        .o_sock_soft_rst        (sock_soft_rst),
        .o_sock_clr_sticky      (sock_clr_sticky),
        .o_sock_c0_drain        (sock_c0_drain),
        .o_sock_c1_drain        (sock_c1_drain),
        .o_sock_pr_decouple     (sock_pr_decouple),
        .i_sock_status_word     (sock_status_word),
        .o_dcmd_rst_val         (dcmd_rst_val),
        .o_dcmd_rst_tog         (dcmd_rst_tog),
        .i_dcmd_rst_busy_sync   (dcmd_rst_busy_s2),
        .i_dcmd_rst_done_tog_sync(dcmd_rst_done_s2),
        .i_dcmd_rst_to_tog_sync (dcmd_rst_to_s2)
    );

    // Status LEDs (active-low): [0]=Dual 18-chip DDR3-625 ready, [1]=PCIe x8 MMCM+QPLL lock, [2]=Zero uncorrectable errors
    assign led[0] = ~dual_bist_ready;
    assign led[1] = ~(pipe_mmcm_lock && (&dbg_qpll_lock));
    assign led[2] = ~((c0_t_err_cnt == 24'd0) && (c1_t_err_cnt == 24'd0) && (c0_t_ded_cnt == 32'd0) && (c1_t_ded_cnt == 32'd0));
endmodule
`default_nettype wire
