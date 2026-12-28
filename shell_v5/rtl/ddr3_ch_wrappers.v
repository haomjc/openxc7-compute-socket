`default_nettype none
`timescale 1ps / 1ps

module ddr3_ch_mid_bridge (
    input  wire        clk,
    input  wire        i_sys_rst_n,
    input  wire        i_ddr_rst_n_raw,
    output reg         o_ddr_rst_n,
    output reg         o_sub_rst_n,

    // Forward CSR -> Channel inputs
    input  wire        i_dual_calib_rdy,
    input  wire        i_stress_en,
    input  wire        i_ecc_en,
    input  wire        i_ecc_inj_en,
    input  wire [2:0]  i_ecc_inj_beat,
    input  wire [71:0] i_ecc_inj_xor72,
    input  wire        i_ecc_scrub,
    input  wire        i_ecc_clear,
    input  wire        i_buf_we,
    input  wire        i_buf_rd_sel,
    input  wire [4:0]  i_buf_idx,
    input  wire [31:0] i_buf_wdata,
    input  wire        i_host_cmd_stb,
    input  wire        i_host_we,
    input  wire [24:0] i_host_addr,
    input  wire         i_dma_stb,
    input  wire         i_dma_we,
    input  wire [1:0]   i_dma_bidx,
    input  wire [24:0]  i_dma_addr,
    input  wire [127:0] i_dma_wdata,

    // Forward Channel-local outputs
    output reg         o_f_calib_ready,
    output reg         o_f_bist_ever,
    output reg         o_f_stress_en,
    output reg         o_f_ecc_en,
    output reg         o_f_ecc_inj_en,
    output reg  [2:0]  o_f_ecc_inj_beat,
    output reg  [71:0] o_f_ecc_inj_xor72,
    output reg         o_f_ecc_scrub,
    output reg         o_f_ecc_clear,
    output reg         o_f_buf_we,
    output reg         o_f_buf_rd_sel,
    output reg  [4:0]  o_f_buf_idx,
    output reg  [31:0] o_f_buf_wdata,
    output reg         o_f_host_cmd_stb,
    output reg         o_f_host_we,
    output reg  [24:0] o_f_host_addr,
    output reg          o_f_dma_stb,
    output reg          o_f_dma_we,
    output reg  [1:0]   o_f_dma_bidx,
    output reg  [24:0]  o_f_dma_addr,
    output reg  [127:0] o_f_dma_wdata,

    // Return Channel -> CSR inputs
    input  wire        i_ch_cal,
    input  wire [31:0] i_ch_dbg1,
    input  wire [31:0] i_ch_dbg2,
    input  wire [31:0] i_ch_dbg3,
    input  wire [31:0] i_ch_buf_rdata,
    input  wire        i_ch_host_done,
    input  wire        i_ch_stress_act,
    input  wire        i_ch_quiescent,
    input  wire [2:0]  i_ch_subphase,
    input  wire [15:0] i_ch_loop_cnt,
    input  wire [47:0] i_ch_ver_bursts,
    input  wire [23:0] i_ch_err_cnt,
    input  wire [7:0]  i_ch_err_lane,
    input  wire [31:0] i_ch_sec_cnt,
    input  wire [31:0] i_ch_ded_cnt,
    input  wire [8:0]  i_ch_chip_mask,
    input  wire [31:0] i_ch_last_info,
    input  wire [24:0] i_ch_last_addr,
    input  wire         i_ch_dma_stall,
    input  wire         i_ch_dma_wr_done,
    input  wire         i_ch_dma_rd_valid,
    input  wire [1:0]   i_ch_dma_rd_bidx,
    input  wire [127:0] i_ch_dma_rd_data,

    // Return CSR-local outputs
    output reg         o_t_cal,
    output reg         o_t_idly,
    output reg         o_t_bist_ever,
    output reg  [31:0] o_t_dbg1,
    output reg  [31:0] o_t_dbg2,
    output reg  [31:0] o_t_dbg3,
    output reg  [31:0] o_t_buf_rdata,
    output reg         o_t_host_done,
    output reg         o_t_stress_act,
    output reg         o_t_quiescent,
    output reg  [2:0]  o_t_subphase,
    output reg  [15:0] o_t_loop_cnt,
    output reg  [47:0] o_t_ver_bursts,
    output reg  [23:0] o_t_err_cnt,
    output reg  [7:0]  o_t_err_lane,
    output reg  [31:0] o_t_sec_cnt,
    output reg  [31:0] o_t_ded_cnt,
    output reg  [8:0]  o_t_chip_mask,
    output reg  [31:0] o_t_last_info,
    output reg  [24:0] o_t_last_addr,
    output wire         o_t_dma_stall,
    output reg          o_t_dma_wr_done,
    output reg          o_t_dma_rd_valid,
    output reg  [1:0]   o_t_dma_rd_bidx,
    output reg  [127:0] o_t_dma_rd_data
);
    // 2-entry registered-ready forward DMA skid slice: 0-bubble 1 beat/cycle (1.60 GB/s/ch, 3.20 GB/s dual)
    // and 0-LUT registered o_t_dma_stall output to break cross-die stall feedback paths.
    reg         skid_dma_valid_q = 1'b0;
    reg         skid_dma_we_q    = 1'b0;
    reg [1:0]   skid_dma_bidx_q  = 2'd0;
    reg [24:0]  skid_dma_addr_q  = 25'd0;
    reg [127:0] skid_dma_wdata_q = 128'd0;

    assign o_t_dma_stall = skid_dma_valid_q;
    wire f_in_fire = i_dma_stb && !skid_dma_valid_q;

    // Dedicated 3-stage reset synchronizer per channel; staggered latencies prevent merging o_ddr_rst_n & o_sub_rst_n
    reg ddr_rst_q1 = 1'b0;
    reg sys_rst_q  = 1'b0;
    reg bist_ever_q = 1'b0;

    wire bist_done_w = i_ch_cal && (i_ch_dbg1[4:0] == 5'd23);

    always @(posedge clk) begin
        ddr_rst_q1  <= i_ddr_rst_n_raw;
        o_ddr_rst_n <= ddr_rst_q1;
        o_sub_rst_n <= o_ddr_rst_n;
        sys_rst_q   <= i_sys_rst_n;

        if (!o_ddr_rst_n)
            bist_ever_q <= 1'b0;
        else if (bist_done_w)
            bist_ever_q <= 1'b1;

        o_f_bist_ever <= bist_ever_q;
        o_t_bist_ever <= bist_ever_q;
    end

    // Strobe/control outputs reset cleanly via local sys_rst_q
    always @(posedge clk) begin
        if (!sys_rst_q) begin
            o_f_calib_ready  <= 1'b0;
            o_f_stress_en    <= 1'b0;
            o_f_ecc_en       <= 1'b1;
            o_f_ecc_inj_en   <= 1'b0;
            o_f_ecc_scrub    <= 1'b0;
            o_f_ecc_clear    <= 1'b0;
            o_f_buf_we       <= 1'b0;
            o_f_host_cmd_stb <= 1'b0;
            o_f_dma_stb      <= 1'b0;
            skid_dma_valid_q <= 1'b0;
            o_t_host_done    <= 1'b0;
            o_t_dma_wr_done  <= 1'b0;
            o_t_dma_rd_valid <= 1'b0;
            o_t_cal          <= 1'b0;
            o_t_idly         <= 1'b0;
            o_t_stress_act   <= 1'b0;
            o_t_quiescent    <= 1'b1;
        end else begin
            o_f_calib_ready  <= i_dual_calib_rdy;
            o_f_stress_en    <= i_stress_en;
            o_f_ecc_en       <= i_ecc_en;
            o_f_ecc_inj_en   <= i_ecc_inj_en;
            o_f_ecc_scrub    <= i_ecc_scrub;
            o_f_ecc_clear    <= i_ecc_clear;
            o_f_buf_we       <= i_buf_we;
            o_f_host_cmd_stb <= i_host_cmd_stb;
            if (skid_dma_valid_q) begin
                if (!i_ch_dma_stall) begin
                    o_f_dma_stb      <= 1'b1;
                    skid_dma_valid_q <= 1'b0;
                end
            end else if (o_f_dma_stb && i_ch_dma_stall) begin
                if (f_in_fire) begin
                    skid_dma_valid_q <= 1'b1;
                end
            end else begin
                o_f_dma_stb <= f_in_fire;
            end
            o_t_host_done    <= i_ch_host_done;
            o_t_dma_wr_done  <= i_ch_dma_wr_done;
            o_t_dma_rd_valid <= i_ch_dma_rd_valid;
            o_t_cal          <= i_ch_cal;
            o_t_idly         <= i_ch_dbg1[11];
            o_t_stress_act   <= i_ch_stress_act;
            o_t_quiescent    <= i_ch_quiescent;
        end
    end

    // Wide data & telemetry midpoint registers (no SR reset needed; zero reset-tree overhead)
    always @(posedge clk) begin
        o_f_ecc_inj_beat  <= i_ecc_inj_beat;
        o_f_ecc_inj_xor72 <= i_ecc_inj_xor72;
        o_f_buf_rd_sel    <= i_buf_rd_sel;
        o_f_buf_idx       <= i_buf_idx;
        o_f_buf_wdata     <= i_buf_wdata;
        o_f_host_we       <= i_host_we;
        o_f_host_addr     <= i_host_addr;
        if (!skid_dma_valid_q) begin
            skid_dma_we_q    <= i_dma_we;
            skid_dma_bidx_q  <= i_dma_bidx;
            skid_dma_addr_q  <= i_dma_addr;
            skid_dma_wdata_q <= i_dma_wdata;
        end
        if (skid_dma_valid_q) begin
            if (!i_ch_dma_stall) begin
                o_f_dma_we    <= skid_dma_we_q;
                o_f_dma_bidx  <= skid_dma_bidx_q;
                o_f_dma_addr  <= skid_dma_addr_q;
                o_f_dma_wdata <= skid_dma_wdata_q;
            end
        end else if (f_in_fire && (!o_f_dma_stb || !i_ch_dma_stall)) begin
            o_f_dma_we    <= i_dma_we;
            o_f_dma_bidx  <= i_dma_bidx;
            o_f_dma_addr  <= i_dma_addr;
            o_f_dma_wdata <= i_dma_wdata;
        end

        o_t_dbg1          <= i_ch_dbg1;
        o_t_dbg2          <= i_ch_dbg2;
        o_t_dbg3          <= i_ch_dbg3;
        o_t_buf_rdata     <= i_ch_buf_rdata;
        o_t_subphase      <= i_ch_subphase;
        o_t_loop_cnt      <= i_ch_loop_cnt;
        o_t_ver_bursts    <= i_ch_ver_bursts;
        o_t_err_cnt       <= i_ch_err_cnt;
        o_t_err_lane      <= i_ch_err_lane;
        o_t_sec_cnt       <= i_ch_sec_cnt;
        o_t_ded_cnt       <= i_ch_ded_cnt;
        o_t_chip_mask     <= i_ch_chip_mask;
        o_t_last_info     <= i_ch_last_info;
        o_t_last_addr     <= i_ch_last_addr;
        o_t_dma_rd_bidx <= i_ch_dma_rd_bidx;
        if (i_ch_dma_rd_valid) begin
            o_t_dma_rd_data <= i_ch_dma_rd_data;
        end
    end
endmodule


module ddr3_ch_core_wrap #(
    parameter integer BYTE_LANES         = 9,
    parameter integer CTRL_CLK_PERIOD_PS = 10_000,
    parameter integer DDR3_CLK_PERIOD_PS = 2_500,
    parameter integer WRITE_DQS_180      = 1,
    parameter [0:0]   CH_SALT            = 1'b0,
    parameter         IODELAY_GRP        = "DDR3-CH0",
    parameter integer ENABLE_SOCK_PORT   = 1
) (
    input  wire                      i_controller_clk,
    input  wire                      i_ddr3_clk,
    input  wire                      i_ref_clk,
    input  wire                      i_ddr3_clk_90,
    input  wire                      i_ddr_rst_n,
    input  wire                      i_sub_rst_n,

    input  wire                      i_calib_ready,
    input  wire                      i_bist_ever,
    input  wire                      i_stress_en,
    input  wire                      i_ecc_en,
    input  wire                      i_ecc_inj_en,
    input  wire [2:0]                i_ecc_inj_beat,
    input  wire [71:0]               i_ecc_inj_xor72,
    input  wire                      i_ecc_stress_scrub_inj,
    input  wire                      i_ecc_clear,
    input  wire                      i_buf_we,
    input  wire                      i_buf_rd_sel,
    input  wire [4:0]                i_buf_idx,
    input  wire [31:0]               i_buf_wdata,
    output wire [31:0]               o_buf_rdata,
    input  wire                      i_host_cmd_stb,
    input  wire                      i_host_we,
    input  wire [24:0]               i_host_addr,
    output wire                      o_host_done_pulse,
    input  wire                      i_dma_stb,
    input  wire                      i_dma_we,
    input  wire [1:0]                i_dma_bidx,
    input  wire [24:0]               i_dma_addr,
    input  wire [127:0]              i_dma_wdata,
    output wire                      o_dma_stall,
    output wire                      o_dma_wr_done,
    output wire                      o_dma_rd_valid,
    output wire [1:0]                o_dma_rd_bidx,
    output wire [127:0]              o_dma_rd_data,
    input  wire                      i_sock_en,
    input  wire                      i_sock_stb,
    input  wire                      i_sock_we,
    input  wire [24:0]               i_sock_addr,
    input  wire [511:0]              i_sock_wdata,
    output wire                      o_sock_stall,
    output wire                      o_sock_wr_done,
    output wire                      o_sock_rd_valid,
    output wire [511:0]              o_sock_rd_data,
    output wire                      o_sock_quiescent,
    output wire [7:0]                o_sock_inflight,
    output wire                      o_quiescent,
    output wire                      o_stress_active,
    output wire [2:0]                o_subphase,
    output wire [15:0]               o_loop_cnt,
    output wire [47:0]               o_verified_bursts,
    output wire [23:0]               o_err_cnt,
    output wire [7:0]                o_err_lane_mask,
    output wire [31:0]               o_sec_cnt,
    output wire [31:0]               o_ded_cnt,
    output wire [8:0]                o_ecc_chip_mask,
    output wire [31:0]               o_last_err_info,
    output wire [24:0]               o_last_err_addr,

    output wire [0:0]                o_ddr3_ck_p,
    output wire [0:0]                o_ddr3_ck_n,
    output wire                      o_ddr3_reset_n,
    output wire [0:0]                o_ddr3_cke,
    output wire [0:0]                o_ddr3_cs_n,
    output wire                      o_ddr3_ras_n,
    output wire                      o_ddr3_cas_n,
    output wire                      o_ddr3_we_n,
    output wire [14:0]               o_ddr3_addr,
    output wire [2:0]                o_ddr3_ba,
    inout  wire [8*BYTE_LANES-1:0]   io_ddr3_dq,
    inout  wire [BYTE_LANES-1:0]     io_ddr3_dqs_p,
    inout  wire [BYTE_LANES-1:0]     io_ddr3_dqs_n,
    output wire [0:0]                o_ddr3_odt,

    output wire                      o_calib_complete,
    output wire [31:0]               o_debug1,
    output wire [31:0]               o_debug2,
    output wire [31:0]               o_debug3
);
    localparam integer WB_ADDR_BITS = 25;
    localparam integer WB_DATA_BITS = 8 * BYTE_LANES * 8;
    localparam integer WB_SEL_BITS  = 8 * BYTE_LANES;

    wire                      wb_cyc, wb_stb, wb_we, wb_stall, wb_ack;
    wire [WB_ADDR_BITS-1:0]   wb_addr;
    wire [WB_DATA_BITS-1:0]   wb_wdata, wb_rdata;
    wire [WB_SEL_BITS-1:0]    wb_sel;
    wire [3:0]                wb_iaux, wb_oaux;
    wire [BYTE_LANES-1:0]     dm_unused;
    wire                      uart_unused;

    ddr3_ch_ecc_subsystem #(
        .CH_SALT          (CH_SALT),
        .ENABLE_SOCK_PORT (ENABLE_SOCK_PORT)
    ) u_subsys (
        .clk                    (i_controller_clk),
        .rst_n                  (i_sub_rst_n),
        .i_calib_ready          (i_calib_ready),
        .i_bist_ever            (i_bist_ever),
        .i_stress_en            (i_stress_en),
        .i_ecc_en               (i_ecc_en),
        .i_ecc_inj_en           (i_ecc_inj_en),
        .i_ecc_inj_beat         (i_ecc_inj_beat),
        .i_ecc_inj_xor72        (i_ecc_inj_xor72),
        .i_ecc_stress_scrub_inj (i_ecc_stress_scrub_inj),
        .i_ecc_clear            (i_ecc_clear),
        .i_buf_we               (i_buf_we),
        .i_buf_rd_sel           (i_buf_rd_sel),
        .i_buf_idx              (i_buf_idx),
        .i_buf_wdata            (i_buf_wdata),
        .o_buf_rdata            (o_buf_rdata),
        .i_host_cmd_stb         (i_host_cmd_stb),
        .i_host_we              (i_host_we),
        .i_host_addr            (i_host_addr),
        .o_host_done_pulse      (o_host_done_pulse),
        .i_dma_stb              (i_dma_stb),
        .i_dma_we               (i_dma_we),
        .i_dma_bidx             (i_dma_bidx),
        .i_dma_addr             (i_dma_addr),
        .i_dma_wdata            (i_dma_wdata),
        .o_dma_stall            (o_dma_stall),
        .o_dma_wr_done          (o_dma_wr_done),
        .o_dma_rd_valid         (o_dma_rd_valid),
        .o_dma_rd_bidx          (o_dma_rd_bidx),
        .o_dma_rd_data          (o_dma_rd_data),
        .i_sock_en              (i_sock_en),
        .i_sock_stb             (i_sock_stb),
        .i_sock_we              (i_sock_we),
        .i_sock_addr            (i_sock_addr),
        .i_sock_wdata           (i_sock_wdata),
        .o_sock_stall           (o_sock_stall),
        .o_sock_wr_done         (o_sock_wr_done),
        .o_sock_rd_valid        (o_sock_rd_valid),
        .o_sock_rd_data         (o_sock_rd_data),
        .o_sock_quiescent       (o_sock_quiescent),
        .o_sock_inflight        (o_sock_inflight),
        .o_quiescent            (o_quiescent),
        .o_ddr_wb_cyc           (wb_cyc),
        .o_ddr_wb_stb           (wb_stb),
        .o_ddr_wb_we            (wb_we),
        .o_ddr_wb_addr          (wb_addr),
        .o_ddr_wb_data          (wb_wdata),
        .o_ddr_wb_sel           (wb_sel),
        .o_ddr_wb_aux           (wb_iaux),
        .i_ddr_wb_stall         (wb_stall),
        .i_ddr_wb_ack           (wb_ack),
        .i_ddr_wb_rdata         (wb_rdata),
        .i_ddr_wb_oaux          (wb_oaux),
        .o_stress_active        (o_stress_active),
        .o_stress_paused        (),
        .o_subphase             (o_subphase),
        .o_loop_cnt             (o_loop_cnt),
        .o_verified_bursts      (o_verified_bursts),
        .o_err_cnt              (o_err_cnt),
        .o_err_lane_mask        (o_err_lane_mask),
        .o_sec_cnt              (o_sec_cnt),
        .o_ded_cnt              (o_ded_cnt),
        .o_ecc_chip_mask        (o_ecc_chip_mask),
        .o_last_err_info        (o_last_err_info),
        .o_last_err_addr        (o_last_err_addr)
    );

    ddr3_top #(
        .CONTROLLER_CLK_PERIOD (CTRL_CLK_PERIOD_PS),
        .DDR3_CLK_PERIOD       (DDR3_CLK_PERIOD_PS),
        .ROW_BITS              (15),
        .COL_BITS              (10),
        .BA_BITS               (3),
        .BYTE_LANES            (BYTE_LANES),
        .AUX_WIDTH             (4),
        .WB2_ADDR_BITS         (32),
        .WB2_DATA_BITS         (32),
        .DUAL_RANK_DIMM        (0),
        .MICRON_SIM            (0),
        .ODELAY_SUPPORTED      (0),
        .SECOND_WISHBONE       (0),
        .DLL_OFF               (0),
        .WB_ERROR              (0),
        .BIST_MODE             (0),
        .BIST_TEST_DATAMASK    (0),
        .ECC_ENABLE            (0),
        .SPEED_BIN             (1),
        .SDRAM_CAPACITY        (4),
        .IODELAY_GRP           (IODELAY_GRP),
        .WRITE_DQS_180         (WRITE_DQS_180[0])
    ) u_ddr3 (
        .i_controller_clk   (i_controller_clk),
        .i_ddr3_clk         (i_ddr3_clk),
        .i_ref_clk          (i_ref_clk),
        .i_ddr3_clk_90      (i_ddr3_clk_90),
        .i_rst_n            (i_ddr_rst_n),
        .i_wb_cyc           (wb_cyc),
        .i_wb_stb           (wb_stb),
        .i_wb_we            (wb_we),
        .i_wb_addr          (wb_addr),
        .i_wb_data          (wb_wdata),
        .i_wb_sel           (wb_sel),
        .i_aux              (wb_iaux),
        .o_wb_stall         (wb_stall),
        .o_wb_ack           (wb_ack),
        .o_wb_err           (),
        .o_wb_data          (wb_rdata),
        .o_aux              (wb_oaux),
        .i_wb2_cyc          (1'b0),
        .i_wb2_stb          (1'b0),
        .i_wb2_we           (1'b0),
        .i_wb2_addr         (32'b0),
        .i_wb2_data         (32'b0),
        .i_wb2_sel          (4'b0),
        .o_wb2_stall        (),
        .o_wb2_ack          (),
        .o_wb2_data         (),
        .o_ddr3_clk_p       (o_ddr3_ck_p),
        .o_ddr3_clk_n       (o_ddr3_ck_n),
        .o_ddr3_reset_n     (o_ddr3_reset_n),
        .o_ddr3_cke         (o_ddr3_cke),
        .o_ddr3_cs_n        (o_ddr3_cs_n),
        .o_ddr3_ras_n       (o_ddr3_ras_n),
        .o_ddr3_cas_n       (o_ddr3_cas_n),
        .o_ddr3_we_n        (o_ddr3_we_n),
        .o_ddr3_addr        (o_ddr3_addr),
        .o_ddr3_ba_addr     (o_ddr3_ba),
        .io_ddr3_dq         (io_ddr3_dq),
        .io_ddr3_dqs        (io_ddr3_dqs_p),
        .io_ddr3_dqs_n      (io_ddr3_dqs_n),
        .o_ddr3_dm          (dm_unused),
        .o_ddr3_odt         (o_ddr3_odt),
        .o_calib_complete   (o_calib_complete),
        .o_debug1           (o_debug1),
        .o_debug2           (o_debug2),
        .o_debug3           (o_debug3),
        .i_user_self_refresh(1'b0),
        .uart_tx            (uart_unused)
    );
endmodule

`default_nettype wire
