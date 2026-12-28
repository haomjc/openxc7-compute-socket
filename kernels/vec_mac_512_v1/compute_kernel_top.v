`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Native 512-bit Dual-Channel Pipelined Vector MAC Kernel (DSP48E1)
//
// Each 512-bit burst holds 32 signed int16 lanes (little-endian: lane k = burst[16*k +: 16]).
// For n = 0 .. N_BURSTS-1:
//   X = CH0[BASE_X + n],  Y = CH1[BASE_Y + n]
//   Z[k] = signed16((signed32(X[k]) * signed32(ALPHA) + signed32(Y[k]) * signed32(BETA)) >>> SHIFT)
//   DOT_ACC += sum_{k=0..31} signed64(signed32(X[k]) * signed32(Y[k]))
//   Writes Z to (CFG[0] ? CH1 : CH0)[BASE_Z + n]
//
// Datapath processes 16 lanes/cycle (2 cycles per 512-bit burst) using 48 signed 16x16 multipliers
// mapped cleanly to DSP48E1 slices (MREG=1 via reset-less datapath block), with 1 carry-chain per
// pipeline stage (M1 -> M1B -> M2 -> M2B -> M3), pre-incremented request addresses, and a 3-stage
// 4:1-banked CSR read pipeline for >= 200 MHz timing closure on XC7K480T-2.
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    // Plane 1: Control
    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

    // Plane 2: Native 512-bit ECC DDR3 Ports (CH0 & CH1)
    output wire         o_m0_req_valid,
    output wire         o_m0_req_we,
    output wire [24:0]  o_m0_req_addr,
    output wire [511:0] o_m0_req_wdata,
    input  wire         i_m0_req_ready,
    input  wire         i_m0_wr_done,
    input  wire         i_m0_rd_valid,
    input  wire [511:0] i_m0_rd_data,
    output wire         o_m0_rd_ready,

    output wire         o_m1_req_valid,
    output wire         o_m1_req_we,
    output wire [24:0]  o_m1_req_addr,
    output wire [511:0] o_m1_req_wdata,
    input  wire         i_m1_req_ready,
    input  wire         i_m1_wr_done,
    input  wire         i_m1_rd_valid,
    input  wire [511:0] i_m1_rd_data,
    output wire         o_m1_rd_ready,

    // Plane 3: 256-bit AXI-Stream Bypass (unused)
    input  wire         i_s_axis_valid,
    input  wire [255:0] i_s_axis_data,
    input  wire [31:0]  i_s_axis_keep,
    input  wire         i_s_axis_last,
    output wire         o_s_axis_ready,
    output wire         o_m_axis_valid,
    output wire [255:0] o_m_axis_data,
    output wire [31:0]  o_m_axis_keep,
    output wire         o_m_axis_last,
    input  wire         i_m_axis_ready
);
    `include "compute_socket_v1_defs.vh"

    localparam [31:0] K_VENDOR_ID = 32'h4F50_454E; // "OPEN"
    localparam [31:0] K_KERNEL_ID = 32'h0001_0100; // vec_mac_512_v1
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_CH1 | SOCK_CAP_DSP48 | SOCK_CAP_SELFTEST;
`ifdef SOCK_TARGET_CLK_KHZ
    localparam [31:0] K_CLK_KHZ   = `SOCK_TARGET_CLK_KHZ;
`else
    localparam [31:0] K_CLK_KHZ   = 32'd200_000;
`endif

    // Kernel CSR offsets
    localparam [10:0] REG_BASE_X  = 11'h040;
    localparam [10:0] REG_BASE_Y  = 11'h044;
    localparam [10:0] REG_BASE_Z  = 11'h048;
    localparam [10:0] REG_NBURSTS = 11'h04C;
    localparam [10:0] REG_ALPHA   = 11'h050;
    localparam [10:0] REG_BETA    = 11'h054;
    localparam [10:0] REG_CFG     = 11'h058; // [0]=Z_ON_CH1, [7:4]=SHIFT
    localparam [10:0] REG_DOT_LO  = 11'h05C;
    localparam [10:0] REG_DOT_HI  = 11'h060;

    assign o_s_axis_ready = 1'b1;
    assign o_m_axis_valid = 1'b0;
    assign o_m_axis_data  = 256'd0;
    assign o_m_axis_keep  = 32'd0;
    assign o_m_axis_last  = 1'b0;

    // CSR registers
    reg [24:0]        base_x_q   = 25'd0;
    reg [24:0]        base_y_q   = 25'd0;
    reg [24:0]        base_z_q   = 25'd0;
    reg [19:0]        n_bursts_q = 20'd0;
    reg signed [15:0] alpha_q    = 16'sd1;
    reg signed [15:0] beta_q     = 16'sd1;
    reg               z_on_ch1_q = 1'b0;
    reg [3:0]         shift_q    = 4'd0;
    reg [31:0]        scratch_q  = 32'h564D_4143; // "VMAC"

    reg               busy_q        = 1'b0;
    reg               done_sticky_q = 1'b0;
    reg               err_sticky_q  = 1'b0;
    reg [31:0]        cycle_cnt_q   = 32'd0;
    reg signed [63:0] dot_acc_q     = 64'sd0;

    // Pre-incremented address & 4-bit credit counters (no combinational 20b/25b adders on outputs)
    reg [24:0] rd0_addr_q    = 25'd0;
    reg [24:0] rd1_addr_q    = 25'd0;
    reg [24:0] wr_addr_q     = 25'd0;
    reg [19:0] rd0_rem_q     = 20'd0;
    reg [19:0] rd1_rem_q     = 20'd0;
    reg        rd0_more_q    = 1'b0;
    reg        rd1_more_q    = 1'b0;
    reg [3:0]  rd0_outst_q   = 4'd0;
    reg [3:0]  rd1_outst_q   = 4'd0;
    reg [19:0] wr_issued_q   = 20'd0;
    reg [19:0] wr_done_cnt_q = 20'd0;
    reg        wr_all_issued_q = 1'b0;
    reg        wr_all_done_q   = 1'b0;

    // 2-cycle/burst compute pipeline: 16 lanes per half-burst
    reg         half_sel_q  = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg half_sel_x0_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg half_sel_x1_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg half_sel_y0_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg half_sel_y1_q = 1'b0;
    reg [255:0] x_hi_hold_q = 256'd0;
    reg [255:0] y_hi_hold_q = 256'd0;

    // Stage M1: registered products (16 * 3 = 48 DSP48E1 slices, MREG=1)
    reg               m1_valid_q = 1'b0;
    reg               m1_half_q  = 1'b0;
    reg signed [31:0] m1_ax_q [0:15];
    reg signed [31:0] m1_by_q [0:15];
    reg signed [31:0] m1_xy_q [0:15];

    // Stage M1B: lane sum (before shift) + 8-way dot-product pairwise sums
    reg               m1b_valid_q = 1'b0;
    reg               m1b_half_q  = 1'b0;
    reg signed [32:0] m1b_sum_q [0:15];
    reg signed [32:0] m1b_p8_q  [0:7];

    // Stage M2: arithmetic right shift -> int16 Z + 4-way dot-product sums
    reg               m2_valid_q = 1'b0;
    reg               m2_half_q  = 1'b0;
    reg [18:0]        m2_c_q [0:15];
    reg signed [33:0] m2_p4_q [0:3];

    // Stage M2B: Z align + 2-way dot-product sums
    reg               m2b_valid_q = 1'b0;
    reg               m2b_half_q  = 1'b0;
    reg [255:0]       m2b_z256_q  = 256'd0;
    reg signed [34:0] m2b_p2_q [0:1];

    // Stage M3: assemble full 512-bit Z burst + final 16-lane dot sum (free-running 1-cycle drain)
    reg               m3_valid_q   = 1'b0;
    reg signed [35:0] m3_p16_q     = 36'sd0;
    reg               z_lo_ready_q = 1'b0;
    reg [255:0]       z_lo_hold_q  = 256'd0;
    reg               wr_pend_q    = 1'b0;
    reg               wr0_pend_q   = 1'b0;
    reg               wr1_pend_q   = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg m0_we_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg m1_we_q = 1'b0;
    reg [511:0]       wr_buf512_q  = 512'd0;

    // Credit limit: max 8 outstanding read pairs (well within 512-deep CDC FIFOs).
    // Channel-split wr0/1_pend_q stay local to internal fire logic while m0/1_we_q
    // drive outgoing CDC request/address muxes without U-turn placement pull.
    wire want_rd0 = busy_q && rd0_more_q && !rd0_outst_q[3];
    wire want_rd1 = busy_q && rd1_more_q && !rd1_outst_q[3];

    // Write gets priority over new read on its target channel so the pipeline never stalls on output
    assign o_m0_req_valid = m0_we_q || want_rd0;
    assign o_m0_req_we    = m0_we_q;
    assign o_m0_req_addr  = m0_we_q ? wr_addr_q : rd0_addr_q;
    assign o_m0_req_wdata = wr_buf512_q;

    assign o_m1_req_valid = m1_we_q || want_rd1;
    assign o_m1_req_we    = m1_we_q;
    assign o_m1_req_addr  = m1_we_q ? wr_addr_q : rd1_addr_q;
    assign o_m1_req_wdata = wr_buf512_q;

    wire wr0_fire = wr0_pend_q && i_m0_req_ready;
    wire wr1_fire = wr1_pend_q && i_m1_req_ready;
    wire rd0_fire = !wr0_pend_q && want_rd0 && i_m0_req_ready;
    wire rd1_fire = !wr1_pend_q && want_rd1 && i_m1_req_ready;
    wire wr_fire  = wr0_fire || wr1_fire;

    // Registered single-FF read-pop & CE gate (cuts both c1->compute->c0 ready loop
    // and i_m*_req_ready -> pipeline FF CE timing arc with zero extra data FFs).
    reg pair_pop_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg m0_rd_ready_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "yes" *) reg m1_rd_ready_q = 1'b0;

    wire pipe_can_accept  = !wr_pend_q;
    wire will_set_wr_pend = pipe_can_accept && m2b_valid_q && m2b_half_q;
    wire pair_arm         = busy_q && !half_sel_q && !pair_pop_q &&
                            !wr_pend_q && !will_set_wr_pend &&
                            i_m0_rd_valid && i_m1_rd_valid;
    wire pair_avail       = pair_pop_q;
    wire hi_launch        = busy_q && half_sel_q && pipe_can_accept;

    assign o_m0_rd_ready  = m0_rd_ready_q;
    assign o_m1_rd_ready  = m1_rd_ready_q;

    wire [255:0] lane_x256 = {
        half_sel_x1_q ? x_hi_hold_q[255:128] : i_m0_rd_data[255:128],
        half_sel_x0_q ? x_hi_hold_q[127:0]   : i_m0_rd_data[127:0]
    };
    wire [255:0] lane_y256 = {
        half_sel_y1_q ? y_hi_hold_q[255:128] : i_m1_rd_data[255:128],
        half_sel_y0_q ? y_hi_hold_q[127:0]   : i_m1_rd_data[127:0]
    };

    integer lk;
    integer lj;

    // 3-stage 4:1-banked CSR read pipeline & registered 1-bit write strobes (max 2 LUTs/stage)
    reg        csr_req_s1_q     = 1'b0;
    reg [10:0] csr_addr_s1_q    = 11'd0;
    reg [31:0] csr_wdata_s1_q   = 32'd0;
    reg        csr_req_s2_q     = 1'b0;
    reg        csr_req_s3_q     = 1'b0;
    reg        csr_s2_p0_hi_q   = 1'b0;
    reg        csr_s2_p1_hi_q   = 1'b0;
    reg        csr_s2_p2_hi_q   = 1'b0;
    reg [1:0]  csr_s2_grp_q     = 2'd3;
    reg [1:0]  csr_s3_grp_q     = 2'd3;
    reg [31:0] csr_pair0_q      = 32'd0;
    reg [31:0] csr_pair1_q      = 32'd0;
    reg [31:0] csr_pair2_q      = 32'd0;
    reg [31:0] csr_rd_b0_q      = 32'd0;
    reg [31:0] csr_rd_b1_q      = 32'd0;
    reg [31:0] csr_rd_b2_q      = 32'd0;
    reg [31:0] csr_rd_b3_q      = 32'd0;
    reg [31:0] csr_rd_b4_q      = 32'd0;
    reg [31:0] csr_rd_b5_q      = 32'd0;

    reg        csr_wr_ctrl_q    = 1'b0;
    reg        ctrl_clr_q       = 1'b0;
    reg        ctrl_abort_q     = 1'b0;
    reg        ctrl_start_z_q   = 1'b0;
    reg        ctrl_start_nz_q  = 1'b0;
    reg        csr_wr_scratch_q = 1'b0;
    reg        csr_wr_base_x_q  = 1'b0;
    reg        csr_wr_base_y_q  = 1'b0;
    reg        csr_wr_base_z_q  = 1'b0;
    reg        csr_wr_nbursts_q = 1'b0;
    reg        csr_wr_alpha_q   = 1'b0;
    reg        csr_wr_beta_q    = 1'b0;
    reg        csr_wr_cfg_q     = 1'b0;

    wire wr_done_sel = z_on_ch1_q ? i_m1_wr_done : i_m0_wr_done;

    (* keep = "true", KEEP = "TRUE" *) reg rst_loc_q = 1'b1;
    always @(posedge clk) rst_loc_q <= !rst_n;

    always @(posedge clk) begin
        if (rst_loc_q) begin
            o_csr_ack        <= 1'b0;
            o_csr_rdata      <= 32'd0;
            csr_req_s1_q     <= 1'b0;
            csr_addr_s1_q    <= 11'd0;
            csr_wdata_s1_q   <= 32'd0;
            csr_req_s2_q     <= 1'b0;
            csr_req_s3_q     <= 1'b0;
            csr_s2_p0_hi_q   <= 1'b0;
            csr_s2_p1_hi_q   <= 1'b0;
            csr_s2_p2_hi_q   <= 1'b0;
            csr_s2_grp_q     <= 2'd3;
            csr_wr_ctrl_q    <= 1'b0;
            ctrl_clr_q       <= 1'b0;
            ctrl_abort_q     <= 1'b0;
            ctrl_start_z_q   <= 1'b0;
            ctrl_start_nz_q  <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_base_x_q  <= 1'b0;
            csr_wr_base_y_q  <= 1'b0;
            csr_wr_base_z_q  <= 1'b0;
            csr_wr_nbursts_q <= 1'b0;
            csr_wr_alpha_q   <= 1'b0;
            csr_wr_beta_q    <= 1'b0;
            csr_wr_cfg_q     <= 1'b0;
            base_x_q         <= 25'd0;
            base_y_q         <= 25'd0;
            base_z_q         <= 25'd0;
            n_bursts_q       <= 20'd0;
            alpha_q          <= 16'sd1;
            beta_q           <= 16'sd1;
            z_on_ch1_q       <= 1'b0;
            shift_q          <= 4'd0;
            scratch_q        <= 32'h564D_4143;
            busy_q           <= 1'b0;
            done_sticky_q    <= 1'b0;
            err_sticky_q     <= 1'b0;
            cycle_cnt_q      <= 32'd0;
            dot_acc_q        <= 64'sd0;
            rd0_addr_q       <= 25'd0;
            rd1_addr_q       <= 25'd0;
            wr_addr_q        <= 25'd0;
            rd0_rem_q        <= 20'd0;
            rd1_rem_q        <= 20'd0;
            rd0_more_q       <= 1'b0;
            rd1_more_q       <= 1'b0;
            rd0_outst_q      <= 4'd0;
            rd1_outst_q      <= 4'd0;
            wr_issued_q      <= 20'd0;
            wr_done_cnt_q    <= 20'd0;
            wr_all_issued_q  <= 1'b0;
            wr_all_done_q    <= 1'b0;
            half_sel_q       <= 1'b0;
            half_sel_x0_q    <= 1'b0;
            half_sel_x1_q    <= 1'b0;
            half_sel_y0_q    <= 1'b0;
            half_sel_y1_q    <= 1'b0;
            m1_valid_q       <= 1'b0;
            m1_half_q        <= 1'b0;
            m1b_valid_q      <= 1'b0;
            m1b_half_q       <= 1'b0;
            m2_valid_q       <= 1'b0;
            m2_half_q        <= 1'b0;
            m2b_valid_q      <= 1'b0;
            m2b_half_q       <= 1'b0;
            m3_valid_q       <= 1'b0;
            z_lo_ready_q     <= 1'b0;
            wr_pend_q        <= 1'b0;
            wr0_pend_q       <= 1'b0;
            wr1_pend_q       <= 1'b0;
            m0_we_q          <= 1'b0;
            m1_we_q          <= 1'b0;
            pair_pop_q       <= 1'b0;
            m0_rd_ready_q    <= 1'b0;
            m1_rd_ready_q    <= 1'b0;
        end else begin
            pair_pop_q       <= pair_arm;
            m0_rd_ready_q    <= pair_arm;
            m1_rd_ready_q    <= pair_arm;
            // CSR stage shifts (4-cycle binary-tree readback)
            csr_req_s1_q     <= i_csr_req;
            csr_req_s2_q     <= csr_req_s1_q;
            csr_req_s3_q     <= csr_req_s2_q;
            o_csr_ack        <= csr_req_s3_q;

            csr_wr_ctrl_q    <= 1'b0;
            ctrl_clr_q       <= 1'b0;
            ctrl_abort_q     <= 1'b0;
            ctrl_start_z_q   <= 1'b0;
            ctrl_start_nz_q  <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_base_x_q  <= 1'b0;
            csr_wr_base_y_q  <= 1'b0;
            csr_wr_base_z_q  <= 1'b0;
            csr_wr_nbursts_q <= 1'b0;
            csr_wr_alpha_q   <= 1'b0;
            csr_wr_beta_q    <= 1'b0;
            csr_wr_cfg_q     <= 1'b0;

            if (busy_q)
                cycle_cnt_q <= cycle_cnt_q + 32'd1;

            if (wr_fire) begin
                wr_pend_q   <= 1'b0;
                wr0_pend_q  <= 1'b0;
                wr1_pend_q  <= 1'b0;
                m0_we_q     <= 1'b0;
                m1_we_q     <= 1'b0;
                wr_addr_q   <= wr_addr_q   + 25'd1;
                wr_issued_q <= wr_issued_q + 20'd1;
            end

            if (rd0_fire) begin
                rd0_addr_q <= rd0_addr_q + 25'd1;
                rd0_rem_q  <= rd0_rem_q  - 20'd1;
                rd0_more_q <= (rd0_rem_q != 20'd1);
            end
            if (rd1_fire) begin
                rd1_addr_q <= rd1_addr_q + 25'd1;
                rd1_rem_q  <= rd1_rem_q  - 20'd1;
                rd1_more_q <= (rd1_rem_q != 20'd1);
            end
            if (rd0_fire && !pair_avail)
                rd0_outst_q <= rd0_outst_q + 4'd1;
            else if (!rd0_fire && pair_avail)
                rd0_outst_q <= rd0_outst_q - 4'd1;

            if (rd1_fire && !pair_avail)
                rd1_outst_q <= rd1_outst_q + 4'd1;
            else if (!rd1_fire && pair_avail)
                rd1_outst_q <= rd1_outst_q - 4'd1;

            if (busy_q && wr_done_sel)
                wr_done_cnt_q <= wr_done_cnt_q + 20'd1;

            // Pipeline valid/half advance when output buffer is free
            if (pipe_can_accept) begin
                if (pair_avail) begin
                    half_sel_q    <= 1'b1;
                    half_sel_x0_q <= 1'b1;
                    half_sel_x1_q <= 1'b1;
                    half_sel_y0_q <= 1'b1;
                    half_sel_y1_q <= 1'b1;
                    m1_valid_q <= 1'b1;
                    m1_half_q  <= 1'b0;
                end else if (hi_launch) begin
                    half_sel_q    <= 1'b0;
                    half_sel_x0_q <= 1'b0;
                    half_sel_x1_q <= 1'b0;
                    half_sel_y0_q <= 1'b0;
                    half_sel_y1_q <= 1'b0;
                    m1_valid_q <= 1'b1;
                    m1_half_q  <= 1'b1;
                end else begin
                    m1_valid_q <= 1'b0;
                end

                m1b_valid_q <= m1_valid_q;
                m1b_half_q  <= m1_half_q;

                m2_valid_q  <= m1b_valid_q;
                m2_half_q   <= m1b_half_q;

                m2b_valid_q <= m2_valid_q;
                m2b_half_q  <= m2_half_q;

                if (m2b_valid_q) begin
                    if (!m2b_half_q) begin
                        z_lo_ready_q <= 1'b1;
                    end else begin
                        wr_pend_q    <= 1'b1;
                        wr0_pend_q   <= !z_on_ch1_q;
                        wr1_pend_q   <=  z_on_ch1_q;
                        m0_we_q      <= !z_on_ch1_q;
                        m1_we_q      <=  z_on_ch1_q;
                        z_lo_ready_q <= 1'b0;
                    end
                end
            end

            // Free-running 1-cycle dot-product accumulation drain (never stalls or double-accumulates)
            m3_valid_q <= pipe_can_accept && m2b_valid_q;
            if (m3_valid_q)
                dot_acc_q <= dot_acc_q + $signed({{28{m3_p16_q[35]}}, m3_p16_q});

            // Pre-register 20-bit completion compares (cuts wr_issued_q -> done_sticky_q 6-LUT chain)
            wr_all_issued_q <= (wr_issued_q   == n_bursts_q);
            wr_all_done_q   <= (wr_done_cnt_q == n_bursts_q);

            // Completion check: final dot sum drained, all writes issued & acknowledged
            if (busy_q && !m3_valid_q && wr_all_issued_q && wr_all_done_q) begin
                busy_q        <= 1'b0;
                done_sticky_q <= 1'b1;
            end

            // CSR Stage 0 -> 1: register address/wdata & decode 1-bit write strobes
            if (i_csr_req) begin
                csr_addr_s1_q  <= i_csr_addr;
                csr_wdata_s1_q <= i_csr_wdata;
                if (i_csr_we) begin
                    case (i_csr_addr)
                        SOCK_REG_CTRL:    csr_wr_ctrl_q    <= 1'b1;
                        SOCK_REG_SCRATCH: csr_wr_scratch_q <= 1'b1;
                        REG_BASE_X:       csr_wr_base_x_q  <= 1'b1;
                        REG_BASE_Y:       csr_wr_base_y_q  <= 1'b1;
                        REG_BASE_Z:       csr_wr_base_z_q  <= 1'b1;
                        REG_NBURSTS:      csr_wr_nbursts_q <= 1'b1;
                        REG_ALPHA:        csr_wr_alpha_q   <= 1'b1;
                        REG_BETA:         csr_wr_beta_q    <= 1'b1;
                        REG_CFG:          csr_wr_cfg_q     <= 1'b1;
                        default: ;
                    endcase
                end
            end

            // CSR Stage 1 -> 2: decode 2-bit group + 1-bit pair selects
            if (csr_req_s1_q) begin
                if ((csr_addr_s1_q[10:7] != 4'd0) || (csr_addr_s1_q[1:0] != 2'd0)) begin
                    csr_s2_grp_q <= 2'd3;
                end else begin
                    case (csr_addr_s1_q[6:4])
                        3'd0: begin csr_s2_grp_q <= 2'd0; csr_s2_p0_hi_q <= 1'b0; end // 0x00..0x0C (b0)
                        3'd1: begin csr_s2_grp_q <= 2'd0; csr_s2_p0_hi_q <= 1'b1; end // 0x10..0x1C (b1)
                        3'd2: begin csr_s2_grp_q <= 2'd1; csr_s2_p1_hi_q <= 1'b0; end // 0x20..0x2C (b2)
                        3'd4: begin csr_s2_grp_q <= 2'd1; csr_s2_p1_hi_q <= 1'b1; end // 0x40..0x4C (b3)
                        3'd5: begin csr_s2_grp_q <= 2'd2; csr_s2_p2_hi_q <= 1'b0; end // 0x50..0x5C (b4)
                        3'd6: begin
                            csr_s2_grp_q   <= (csr_addr_s1_q[3:2] == 2'd0) ? 2'd2 : 2'd3; // 0x60 (b5)
                            csr_s2_p2_hi_q <= 1'b1;
                        end
                        default: csr_s2_grp_q <= 2'd3;
                    endcase
                end
            end

            // CSR Stage 3 -> 4: final 4:1 mux (strictly 1 LUT5 per bit)
            if (csr_req_s3_q) begin
                case (csr_s3_grp_q)
                    2'd0: o_csr_rdata <= csr_pair0_q;
                    2'd1: o_csr_rdata <= csr_pair1_q;
                    2'd2: o_csr_rdata <= csr_pair2_q;
                    2'd3: o_csr_rdata <= 32'hDEAD_BEEF;
                endcase
            end

            // Apply registered CSR write strobes
            if (csr_wr_scratch_q) scratch_q  <= csr_wdata_s1_q;
            if (csr_wr_base_x_q)  base_x_q   <= csr_wdata_s1_q[24:0];
            if (csr_wr_base_y_q)  base_y_q   <= csr_wdata_s1_q[24:0];
            if (csr_wr_base_z_q)  base_z_q   <= csr_wdata_s1_q[24:0];
            if (csr_wr_nbursts_q) n_bursts_q <= csr_wdata_s1_q[19:0];
            if (csr_wr_alpha_q)   alpha_q    <= $signed(csr_wdata_s1_q[15:0]);
            if (csr_wr_beta_q)    beta_q     <= $signed(csr_wdata_s1_q[15:0]);
            if (csr_wr_cfg_q) begin
                z_on_ch1_q <= csr_wdata_s1_q[0];
                shift_q    <= csr_wdata_s1_q[7:4];
            end
            // Pre-decode 1-bit CTRL leaf strobes 2 cycles ahead of o_csr_ack (replicable by phys_opt)
            if (csr_wr_ctrl_q) begin
                ctrl_clr_q      <= csr_wdata_s1_q[2];
                ctrl_abort_q    <= csr_wdata_s1_q[1] && !(csr_wdata_s1_q[0] && !busy_q);
                ctrl_start_z_q  <= csr_wdata_s1_q[0] && !busy_q && (n_bursts_q == 20'd0);
                ctrl_start_nz_q <= csr_wdata_s1_q[0] && !busy_q && (n_bursts_q != 20'd0);
            end
            if (ctrl_clr_q) begin
                done_sticky_q <= 1'b0;
                err_sticky_q  <= 1'b0;
            end
            if (ctrl_abort_q) begin
                busy_q          <= 1'b0;
                rd0_more_q      <= 1'b0;
                rd1_more_q      <= 1'b0;
                m1_valid_q      <= 1'b0;
                m1b_valid_q     <= 1'b0;
                m2_valid_q      <= 1'b0;
                m2b_valid_q     <= 1'b0;
                m3_valid_q      <= 1'b0;
                half_sel_q      <= 1'b0;
                half_sel_x0_q   <= 1'b0;
                half_sel_x1_q   <= 1'b0;
                half_sel_y0_q   <= 1'b0;
                half_sel_y1_q   <= 1'b0;
                z_lo_ready_q    <= 1'b0;
                wr_pend_q       <= 1'b0;
                wr0_pend_q      <= 1'b0;
                wr1_pend_q      <= 1'b0;
                m0_we_q         <= 1'b0;
                m1_we_q         <= 1'b0;
                wr_all_issued_q <= 1'b0;
                wr_all_done_q   <= 1'b0;
                pair_pop_q      <= 1'b0;
                m0_rd_ready_q   <= 1'b0;
                m1_rd_ready_q   <= 1'b0;
            end
            if (ctrl_start_z_q || ctrl_start_nz_q) begin
                done_sticky_q   <= ctrl_start_z_q;
                busy_q          <= ctrl_start_nz_q;
                err_sticky_q    <= 1'b0;
                cycle_cnt_q     <= 32'd0;
                dot_acc_q       <= 64'sd0;
                rd0_addr_q      <= base_x_q;
                rd1_addr_q      <= base_y_q;
                wr_addr_q       <= base_z_q;
                rd0_rem_q       <= n_bursts_q;
                rd1_rem_q       <= n_bursts_q;
                rd0_more_q      <= ctrl_start_nz_q;
                rd1_more_q      <= ctrl_start_nz_q;
                rd0_outst_q     <= 4'd0;
                rd1_outst_q     <= 4'd0;
                wr_issued_q     <= 20'd0;
                wr_done_cnt_q   <= 20'd0;
                half_sel_q      <= 1'b0;
                half_sel_x0_q   <= 1'b0;
                half_sel_x1_q   <= 1'b0;
                half_sel_y0_q   <= 1'b0;
                half_sel_y1_q   <= 1'b0;
                m1_valid_q      <= 1'b0;
                m1b_valid_q     <= 1'b0;
                m2_valid_q      <= 1'b0;
                m2b_valid_q     <= 1'b0;
                m3_valid_q      <= 1'b0;
                z_lo_ready_q    <= 1'b0;
                wr_pend_q       <= 1'b0;
                wr0_pend_q      <= 1'b0;
                wr1_pend_q      <= 1'b0;
                m0_we_q         <= 1'b0;
                m1_we_q         <= 1'b0;
                wr_all_issued_q <= 1'b0;
                wr_all_done_q   <= 1'b0;
                pair_pop_q      <= 1'b0;
                m0_rd_ready_q   <= 1'b0;
                m1_rd_ready_q   <= 1'b0;
            end
        end
    end

    // Reset-less CSR 4:1 bank capture (1-2 LUTs/bank, 0 SR fanout)
    always @(posedge clk) begin
        if (csr_req_s1_q) begin
            case (csr_addr_s1_q[3:2])
                2'd0: csr_rd_b0_q <= SOCK_MAGIC;
                2'd1: csr_rd_b0_q <= SOCK_ABI_VER;
                2'd2: csr_rd_b0_q <= K_VENDOR_ID;
                2'd3: csr_rd_b0_q <= K_KERNEL_ID;
            endcase
            case (csr_addr_s1_q[3:2])
                2'd0: csr_rd_b1_q <= K_CAP_FLAGS;
                2'd1: csr_rd_b1_q <= K_CLK_KHZ;
                2'd2: csr_rd_b1_q <= 32'd0;
                2'd3: csr_rd_b1_q <= {29'd0, err_sticky_q, done_sticky_q, busy_q};
            endcase
            case (csr_addr_s1_q[3:2])
                2'd0: csr_rd_b2_q <= cycle_cnt_q;
                2'd1: csr_rd_b2_q <= scratch_q;
                2'd2: csr_rd_b2_q <= 32'hDEAD_BEEF;
                2'd3: csr_rd_b2_q <= 32'hDEAD_BEEF;
            endcase
            case (csr_addr_s1_q[3:2])
                2'd0: csr_rd_b3_q <= {7'd0, base_x_q};
                2'd1: csr_rd_b3_q <= {7'd0, base_y_q};
                2'd2: csr_rd_b3_q <= {7'd0, base_z_q};
                2'd3: csr_rd_b3_q <= {12'd0, n_bursts_q};
            endcase
            case (csr_addr_s1_q[3:2])
                2'd0: csr_rd_b4_q <= {{16{alpha_q[15]}}, alpha_q};
                2'd1: csr_rd_b4_q <= {{16{beta_q[15]}}, beta_q};
                2'd2: csr_rd_b4_q <= {24'd0, shift_q, 3'd0, z_on_ch1_q};
                2'd3: csr_rd_b4_q <= dot_acc_q[31:0];
            endcase
            csr_rd_b5_q <= dot_acc_q[63:32];
        end
        // Stage 2 -> 3 free-running 2:1 pair muxes (strictly 1 LUT3 per bit, 0 CE/SR fanout)
        csr_pair0_q  <= csr_s2_p0_hi_q ? csr_rd_b1_q : csr_rd_b0_q;
        csr_pair1_q  <= csr_s2_p1_hi_q ? csr_rd_b3_q : csr_rd_b2_q;
        csr_pair2_q  <= csr_s2_p2_hi_q ? csr_rd_b5_q : csr_rd_b4_q;
        csr_s3_grp_q <= csr_s2_grp_q;
    end

    // Reset-less wide DSP48E1 datapath registers: enables Yosys MREG=1 packing across all 48 DSPs
    // and enforces at most 1 carry chain per pipeline stage (M1 -> M1B -> M2 -> M2B -> M3).
    always @(posedge clk) begin
        if (pipe_can_accept) begin
            if (pair_avail) begin
                x_hi_hold_q <= i_m0_rd_data[511:256];
                y_hi_hold_q <= i_m1_rd_data[511:256];
            end

            // Stage M1: 48 x signed 16x16 multipliers (packed into DSP48E1 with MREG=1)
            for (lk = 0; lk < 16; lk = lk + 1) begin
                m1_ax_q[lk] <= $signed(lane_x256[16*lk +: 16]) * $signed(alpha_q);
                m1_by_q[lk] <= $signed(lane_y256[16*lk +: 16]) * $signed(beta_q);
                m1_xy_q[lk] <= $signed(lane_x256[16*lk +: 16]) * $signed(lane_y256[16*lk +: 16]);
            end

            // Stage M1B: 33-bit lane add + 8-way pairwise dot sums
            if (m1_valid_q) begin
                for (lk = 0; lk < 16; lk = lk + 1) begin
                    m1b_sum_q[lk] <= $signed({m1_ax_q[lk][31], m1_ax_q[lk]}) + $signed({m1_by_q[lk][31], m1_by_q[lk]});
                end
                for (lj = 0; lj < 8; lj = lj + 1) begin
                    m1b_p8_q[lj] <= $signed({m1_xy_q[2*lj][31], m1_xy_q[2*lj]}) + $signed({m1_xy_q[2*lj+1][31], m1_xy_q[2*lj+1]});
                end
            end

            // Stage M2: coarse arithmetic right shift by {shift_q[3:2], 2'b00} -> 19b + 4-way dot sums
            if (m1b_valid_q) begin
                for (lk = 0; lk < 16; lk = lk + 1) begin
                    case (shift_q[3:2])
                        2'd0: m2_c_q[lk] <= m1b_sum_q[lk][18:0];
                        2'd1: m2_c_q[lk] <= m1b_sum_q[lk][22:4];
                        2'd2: m2_c_q[lk] <= m1b_sum_q[lk][26:8];
                        2'd3: m2_c_q[lk] <= m1b_sum_q[lk][30:12];
                    endcase
                end
                for (lj = 0; lj < 4; lj = lj + 1) begin
                    m2_p4_q[lj] <= $signed({m1b_p8_q[2*lj][32], m1b_p8_q[2*lj]}) + $signed({m1b_p8_q[2*lj+1][32], m1b_p8_q[2*lj+1]});
                end
            end

            // Stage M2B: fine arithmetic right shift by shift_q[1:0] -> int16 Z + 2-way dot sums
            if (m2_valid_q) begin
                for (lk = 0; lk < 16; lk = lk + 1) begin
                    case (shift_q[1:0])
                        2'd0: m2b_z256_q[16*lk +: 16] <= m2_c_q[lk][15:0];
                        2'd1: m2b_z256_q[16*lk +: 16] <= m2_c_q[lk][16:1];
                        2'd2: m2b_z256_q[16*lk +: 16] <= m2_c_q[lk][17:2];
                        2'd3: m2b_z256_q[16*lk +: 16] <= m2_c_q[lk][18:3];
                    endcase
                end
                m2b_p2_q[0] <= $signed({m2_p4_q[0][33], m2_p4_q[0]}) + $signed({m2_p4_q[1][33], m2_p4_q[1]});
                m2b_p2_q[1] <= $signed({m2_p4_q[2][33], m2_p4_q[2]}) + $signed({m2_p4_q[3][33], m2_p4_q[3]});
            end

            // Stage M3: assemble full 512-bit Z burst + final 16-lane dot sum
            if (m2b_valid_q) begin
                if (!m2b_half_q)
                    z_lo_hold_q <= m2b_z256_q;
                else
                    wr_buf512_q <= {m2b_z256_q, z_lo_hold_q};
                m3_p16_q <= $signed({m2b_p2_q[0][34], m2b_p2_q[0]}) + $signed({m2b_p2_q[1][34], m2b_p2_q[1]});
            end
        end
    end
endmodule

`default_nettype wire
