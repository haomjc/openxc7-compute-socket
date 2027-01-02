`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - X1Y2 DPR 48-DSP48E1 Single-Channel (CH0) Vector MAC Accelerator
//
// Each 512-bit DDR3 burst holds 32 signed int16 lanes (little-endian: lane k = burst[16*k +: 16]).
// For n = 0 .. N_BURSTS-1:
//   X = CH0[BASE_X + n],  Y = CH0[BASE_Y + n]
//   Z[k] = signed16((signed32(X[k]) * signed32(ALPHA) + signed32(Y[k]) * signed32(BETA)) >>> SHIFT)
//   DOT_ACC += sum_{k=0..31} signed64(signed32(X[k]) * signed32(Y[k]))
//   CH0[BASE_Z + n] = Z
//
// Processes 16 lanes/cycle (2 cycles per burst) using 48 signed 16x16 multipliers mapped cleanly
// to DSP48E1 slices (MREG=1 via reset-less datapath block), zero BRAMs, and safe abort drain
// (o_m0_rd_ready = 1'b1).
//
// CSR offsets (BAR0 0x800 + offset):
//   0x000..0x024  Standard Compute Socket v1 Discovery Header
//   0x040         BASE_X      (RW): CH0 64B burst address [24:0]
//   0x044         BASE_Y      (RW): CH0 64B burst address [24:0]
//   0x048         BASE_Z      (RW): CH0 64B burst address [24:0]
//   0x04C         N_BURSTS    (RW): burst count [19:0]
//   0x050         ALPHA       (RW): signed 16-bit scalar [15:0]
//   0x054         BETA        (RW): signed 16-bit scalar [15:0]
//   0x058         SHIFT       (RW): arithmetic right shift [3:0]
//   0x05C         DOT_LO      (RO): signed 64-bit DOT_ACC[31:0]
//   0x060         DOT_HI      (RO): signed 64-bit DOT_ACC[63:32]
//   0x064         BEATS_DONE  (RO): completed Z bursts written
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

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
    localparam [31:0] K_KERNEL_ID = 32'hD0C0_0048; // vec_mac_ch0_dsp48_v1
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_DSP48;
`ifdef SOCK_TARGET_CLK_KHZ
    localparam [31:0] K_CLK_KHZ   = `SOCK_TARGET_CLK_KHZ;
`else
    localparam [31:0] K_CLK_KHZ   = 32'd100_000;
`endif

    localparam [10:0] REG_BASE_X     = 11'h040;
    localparam [10:0] REG_BASE_Y     = 11'h044;
    localparam [10:0] REG_BASE_Z     = 11'h048;
    localparam [10:0] REG_N_BURSTS   = 11'h04C;
    localparam [10:0] REG_ALPHA      = 11'h050;
    localparam [10:0] REG_BETA       = 11'h054;
    localparam [10:0] REG_SHIFT      = 11'h058;
    localparam [10:0] REG_DOT_LO     = 11'h05C;
    localparam [10:0] REG_DOT_HI     = 11'h060;
    localparam [10:0] REG_BEATS_DONE = 11'h064;

    // Tie off unused CH1 and AXI-Stream planes cleanly
    assign o_m1_req_valid = 1'b0;
    assign o_m1_req_we    = 1'b0;
    assign o_m1_req_addr  = 25'd0;
    assign o_m1_req_wdata = 512'd0;
    assign o_m1_rd_ready  = 1'b1;

    assign o_s_axis_ready = 1'b1;
    assign o_m_axis_valid = 1'b0;
    assign o_m_axis_data  = 256'd0;
    assign o_m_axis_keep  = 32'd0;
    assign o_m_axis_last  = 1'b0;

    // Keep o_m0_rd_ready asserted for safe abort drain under pr_decoupler
    assign o_m0_rd_ready  = 1'b1;

    localparam [3:0] S_IDLE      = 4'd0;
    localparam [3:0] S_RD_X_REQ  = 4'd1;
    localparam [3:0] S_RD_X_WAIT = 4'd2;
    localparam [3:0] S_RD_Y_REQ  = 4'd3;
    localparam [3:0] S_RD_Y_WAIT = 4'd4;
    localparam [3:0] S_FEED_LO   = 4'd5;
    localparam [3:0] S_FEED_HI   = 4'd6;
    localparam [3:0] S_DRAIN     = 4'd7;
    localparam [3:0] S_WR_Z_REQ  = 4'd8;
    localparam [3:0] S_WR_Z_WAIT = 4'd9;

    // CSR registers
    reg [24:0]        base_x_q   = 25'd0;
    reg [24:0]        base_y_q   = 25'd0;
    reg [24:0]        base_z_q   = 25'd0;
    reg [19:0]        n_bursts_q = 20'd0;
    reg signed [15:0] alpha_q    = 16'sd1;
    reg signed [15:0] beta_q     = 16'sd1;
    reg [3:0]         shift_q    = 4'd0;
    reg [31:0]        scratch_q  = 32'hD0C0_0048;

    reg [3:0]         state_q       = S_IDLE;
    reg               done_sticky_q = 1'b0;
    reg               err_sticky_q  = 1'b0;
    reg [31:0]        cycle_cnt_q   = 32'd0;
    reg [24:0]        x_addr_q      = 25'd0;
    reg [24:0]        y_addr_q      = 25'd0;
    reg [24:0]        z_addr_q      = 25'd0;
    reg [19:0]        rem_q         = 20'd0;
    reg [19:0]        beats_done_q  = 20'd0;
    reg signed [63:0] dot_acc_q     = 64'sd0;

    // Pipeline valid/half controls (reset-protected)
    reg m1_valid_q  = 1'b0, m1_half_q  = 1'b0;
    reg m1b_valid_q = 1'b0, m1b_half_q = 1'b0;
    reg m2_valid_q  = 1'b0, m2_half_q  = 1'b0;
    reg m2b_valid_q = 1'b0, m2b_half_q = 1'b0;
    reg m3_valid_q  = 1'b0, m3_half_q  = 1'b0;

    // Reset-less wide DSP48E1 datapath registers (enables Yosys MREG=1 packing across all 48 DSPs)
    reg [511:0] x_buf_q;
    reg [511:0] y_buf_q;
    reg [255:0] z_lo_hold_q;
    reg [511:0] wr_buf512_q;

    reg signed [31:0] m1_ax_q  [0:15];
    reg signed [31:0] m1_by_q  [0:15];
    reg signed [31:0] m1_xy_q  [0:15];
    reg signed [32:0] m1b_sum_q [0:15];
    reg signed [32:0] m1b_p8_q  [0:7];
    reg signed [18:0] m2_c_q   [0:15];
    reg signed [33:0] m2_p4_q  [0:3];
    reg [255:0]       m2b_z256_q;
    reg signed [34:0] m2b_p2_q [0:1];
    reg signed [35:0] m3_p16_q;

    wire busy_w = (state_q != S_IDLE);
    assign o_m0_req_valid = (state_q == S_RD_X_REQ) || (state_q == S_RD_Y_REQ) || (state_q == S_WR_Z_REQ);
    assign o_m0_req_we    = (state_q == S_WR_Z_REQ);
    assign o_m0_req_addr  = (state_q == S_RD_X_REQ) ? x_addr_q :
                            (state_q == S_RD_Y_REQ) ? y_addr_q : z_addr_q;
    assign o_m0_req_wdata = (state_q == S_WR_Z_REQ) ? wr_buf512_q : 512'd0;

    wire [255:0] lane_x256 = (state_q == S_FEED_LO) ? x_buf_q[255:0] : x_buf_q[511:256];
    wire [255:0] lane_y256 = (state_q == S_FEED_LO) ? y_buf_q[255:0] : y_buf_q[511:256];

    wire csr_fire = i_csr_req && !o_csr_ack;
    wire req_fire = o_m0_req_valid && i_m0_req_ready;

    integer lk, lj;

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack     <= 1'b0;
            o_csr_rdata   <= 32'd0;
            state_q       <= S_IDLE;
            done_sticky_q <= 1'b0;
            err_sticky_q  <= 1'b0;
            cycle_cnt_q   <= 32'd0;
            x_addr_q      <= 25'd0;
            y_addr_q      <= 25'd0;
            z_addr_q      <= 25'd0;
            rem_q         <= 20'd0;
            beats_done_q  <= 20'd0;
            dot_acc_q     <= 64'sd0;
            m1_valid_q    <= 1'b0; m1_half_q  <= 1'b0;
            m1b_valid_q   <= 1'b0; m1b_half_q <= 1'b0;
            m2_valid_q    <= 1'b0; m2_half_q  <= 1'b0;
            m2b_valid_q   <= 1'b0; m2b_half_q <= 1'b0;
            m3_valid_q    <= 1'b0; m3_half_q  <= 1'b0;
        end else begin
            o_csr_ack <= 1'b0;

            if (busy_w) begin
                cycle_cnt_q <= cycle_cnt_q + 32'd1;
            end

            // Advance pipeline valid flags every cycle
            m1_valid_q  <= (state_q == S_FEED_LO) || (state_q == S_FEED_HI);
            m1_half_q   <= (state_q == S_FEED_HI);
            m1b_valid_q <= m1_valid_q;  m1b_half_q <= m1_half_q;
            m2_valid_q  <= m1b_valid_q; m2_half_q  <= m1b_half_q;
            m2b_valid_q <= m2_valid_q;  m2b_half_q <= m2_half_q;
            m3_valid_q  <= m2b_valid_q; m3_half_q  <= m2b_half_q;

            if (m3_valid_q) begin
                dot_acc_q <= dot_acc_q + {{28{m3_p16_q[35]}}, m3_p16_q};
            end

            // Main FSM
            case (state_q)
                S_IDLE: begin
                end
                S_RD_X_REQ: begin
                    if (req_fire) state_q <= S_RD_X_WAIT;
                end
                S_RD_X_WAIT: begin
                    if (i_m0_rd_valid) state_q <= S_RD_Y_REQ;
                end
                S_RD_Y_REQ: begin
                    if (req_fire) state_q <= S_RD_Y_WAIT;
                end
                S_RD_Y_WAIT: begin
                    if (i_m0_rd_valid) state_q <= S_FEED_LO;
                end
                S_FEED_LO: begin
                    state_q <= S_FEED_HI;
                end
                S_FEED_HI: begin
                    state_q <= S_DRAIN;
                end
                S_DRAIN: begin
                    if (m3_valid_q && m3_half_q) state_q <= S_WR_Z_REQ;
                end
                S_WR_Z_REQ: begin
                    if (req_fire) state_q <= S_WR_Z_WAIT;
                end
                S_WR_Z_WAIT: begin
                    if (i_m0_wr_done) begin
                        beats_done_q <= beats_done_q + 20'd1;
                        x_addr_q     <= x_addr_q + 25'd1;
                        y_addr_q     <= y_addr_q + 25'd1;
                        z_addr_q     <= z_addr_q + 25'd1;
                        if (rem_q <= 20'd1) begin
                            rem_q         <= 20'd0;
                            done_sticky_q <= 1'b1;
                            state_q       <= S_IDLE;
                        end else begin
                            rem_q   <= rem_q - 20'd1;
                            state_q <= S_RD_X_REQ;
                        end
                    end
                end
                default: begin
                    state_q      <= S_IDLE;
                    err_sticky_q <= 1'b1;
                end
            endcase

            // CSR handling (strictly single-cycle ack)
            if (csr_fire) begin
                o_csr_ack <= 1'b1;
                if (i_csr_we) begin
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            if (i_csr_wdata[2]) begin
                                done_sticky_q <= 1'b0;
                                err_sticky_q  <= 1'b0;
                            end
                            if (i_csr_wdata[1]) begin
                                state_q       <= S_IDLE;
                                rem_q         <= 20'd0;
                                m1_valid_q    <= 1'b0;
                                m1b_valid_q   <= 1'b0;
                                m2_valid_q    <= 1'b0;
                                m2b_valid_q   <= 1'b0;
                                m3_valid_q    <= 1'b0;
                            end
                            if (i_csr_wdata[0] && !busy_w && !i_csr_wdata[1]) begin
                                cycle_cnt_q  <= 32'd0;
                                beats_done_q <= 20'd0;
                                dot_acc_q    <= 64'sd0;
                                x_addr_q     <= base_x_q;
                                y_addr_q     <= base_y_q;
                                z_addr_q     <= base_z_q;
                                if (n_bursts_q == 20'd0) begin
                                    rem_q         <= 20'd0;
                                    done_sticky_q <= 1'b1;
                                    state_q       <= S_IDLE;
                                end else begin
                                    rem_q   <= n_bursts_q;
                                    state_q <= S_RD_X_REQ;
                                end
                            end
                        end
                        SOCK_REG_SCRATCH: scratch_q  <= i_csr_wdata;
                        REG_BASE_X:       base_x_q   <= i_csr_wdata[24:0];
                        REG_BASE_Y:       base_y_q   <= i_csr_wdata[24:0];
                        REG_BASE_Z:       base_z_q   <= i_csr_wdata[24:0];
                        REG_N_BURSTS:     n_bursts_q <= i_csr_wdata[19:0];
                        REG_ALPHA:        alpha_q    <= $signed(i_csr_wdata[15:0]);
                        REG_BETA:         beta_q     <= $signed(i_csr_wdata[15:0]);
                        REG_SHIFT:        shift_q    <= i_csr_wdata[3:0];
                        default: begin end
                    endcase
                end else begin
                    case (i_csr_addr)
                        SOCK_REG_MAGIC:     o_csr_rdata <= SOCK_MAGIC;
                        SOCK_REG_ABI_VER:   o_csr_rdata <= SOCK_ABI_VER;
                        SOCK_REG_VENDOR_ID: o_csr_rdata <= K_VENDOR_ID;
                        SOCK_REG_KERNEL_ID: o_csr_rdata <= K_KERNEL_ID;
                        SOCK_REG_CAP_FLAGS: o_csr_rdata <= K_CAP_FLAGS;
                        SOCK_REG_CLK_KHZ:   o_csr_rdata <= K_CLK_KHZ;
                        SOCK_REG_CTRL:      o_csr_rdata <= {31'd0, busy_w};
                        SOCK_REG_STATUS:    o_csr_rdata <= {29'd0, err_sticky_q, done_sticky_q, busy_w};
                        SOCK_REG_CYCLE_CNT: o_csr_rdata <= cycle_cnt_q;
                        SOCK_REG_SCRATCH:   o_csr_rdata <= scratch_q;
                        REG_BASE_X:         o_csr_rdata <= {7'd0, base_x_q};
                        REG_BASE_Y:         o_csr_rdata <= {7'd0, base_y_q};
                        REG_BASE_Z:         o_csr_rdata <= {7'd0, base_z_q};
                        REG_N_BURSTS:       o_csr_rdata <= {12'd0, n_bursts_q};
                        REG_ALPHA:          o_csr_rdata <= {{16{alpha_q[15]}}, alpha_q};
                        REG_BETA:           o_csr_rdata <= {{16{beta_q[15]}}, beta_q};
                        REG_SHIFT:          o_csr_rdata <= {28'd0, shift_q};
                        REG_DOT_LO:         o_csr_rdata <= dot_acc_q[31:0];
                        REG_DOT_HI:         o_csr_rdata <= dot_acc_q[63:32];
                        REG_BEATS_DONE:     o_csr_rdata <= {12'd0, beats_done_q};
                        default:            o_csr_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end

    // Reset-less wide DSP48E1 datapath block (MREG=1 packing across all 48 DSPs)
    always @(posedge clk) begin
        if (state_q == S_RD_X_WAIT && i_m0_rd_valid) begin
            x_buf_q <= i_m0_rd_data;
        end
        if (state_q == S_RD_Y_WAIT && i_m0_rd_valid) begin
            y_buf_q <= i_m0_rd_data;
        end

        // Stage M1: 48 x signed 16x16 multipliers -> 48 DSP48E1 slices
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

        // Stage M2: coarse arithmetic right shift by {shift_q[3:2], 2'b00} + 4-way dot sums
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

        // Stage M2B: fine arithmetic right shift by shift_q[1:0] + 2-way dot sums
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

        // Stage M3: assemble 512-bit Z burst + final 16-lane dot sum
        if (m2b_valid_q) begin
            if (!m2b_half_q)
                z_lo_hold_q <= m2b_z256_q;
            else
                wr_buf512_q <= {m2b_z256_q, z_lo_hold_q};
            m3_p16_q <= $signed({m2b_p2_q[0][34], m2b_p2_q[0]}) + $signed({m2b_p2_q[1][34], m2b_p2_q[1]});
        end
    end
endmodule

`default_nettype wire
