`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Open-Source FeSens/openTPU 4x8 Systolic INT8 MXU Kernel (32 x otpu_pe DSP48E1)
// Upstream PE primitive: https://github.com/FeSens/openTPU (Apache-2.0, commit d84db557)
//
// Dataflow (exact 1:1 256-bit beat ratio, compatible with pcie_7s_bm_dma_128 stream_bypass=1):
//   - Input beat (S_AXIS-256): 4 consecutive 8-element signed INT8 vectors X[v][0..7], v=0..3
//     where X[v][k] = i_s_axis_data[64*v + 8*k +: 8].
//   - 4-column x 8-PE vertical-cascade systolic array using genuine otpu_pe (WREG=1, PK=0, LAST=0):
//     dot[c] = sum_{k=0..7} signed24(X[v][k]) * signed24(W_sel[c][k]), c=0..3
//     where W_sel = bank_sel_q ? W_HI : W_LO (switched in DSP48E1 INMODE).
//   - Post-PE epilogue (registered): y[c] = ((dot[c] >>> shift_q) + bias_q[c]), optionally saturated
//     to signed INT16 [-32768, 32767] when sat_en_q == 1 (else low 16 bits).
//   - Output beat (M_AXIS-256): 4 consecutive 4-element signed INT16 vectors Y[v][0..3], v=0..3
//     where Y[v][c] = o_m_axis_data[64*v + 16*c +: 16], preserving tlast on the final beat.
//   - Throughput: 1 vector (32 MACs) / cycle @ 200 MHz = 12.8 GOPS, 4 cycles / 256b beat.
//
// CSR Map (local 0x000..0x7FC -> BAR0 0x800..0xFFC):
//   0x000 MAGIC         RO  "SOCK" (0x534F_434B)
//   0x004 ABI_VER       RO  0x0001_0000
//   0x008 VENDOR_ID     RO  "OTPU" (0x4F54_5055)
//   0x00C KERNEL_ID     RO  0x0004_0100
//   0x010 CAP_FLAGS     RO  SOCK_CAP_AXIS256 | SOCK_CAP_DSP48
//   0x014 CLK_KHZ       RO  200_000
//   0x018 CTRL          RW  [0]=STREAM_EN (rst=1), [1]=CLR_STATS (W1P), [2]=CLR_DONE (W1P)
//   0x01C STATUS        RO  {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w}
//   0x020 CYCLE_CNT     RO  active processing cycles (cleared by CLR_STATS)
//   0x024 SCRATCH       RW  rst=0x4F54_5055 ("OTPU")
//   0x030 MXU_CFG       RW  [3:0]=SHIFT, [4]=SAT_EN, [5]=BANK_SEL (otpu_pe.sel)
//   0x034 BEATS_IN      RO  accepted input 256-bit beats (cleared by CLR_STATS)
//   0x038 BEATS_OUT     RO  handshaken output 256-bit beats (cleared by CLR_STATS)
//   0x03C XOR_CHECKSUM  RO  running 32-bit folded XOR across 8x32b lanes of output beats
//   0x040..0x05C W_LO   RW  Bank 0 weights: col c in [0..3], word 0 = k[0..3], word 1 = k[4..7]
//   0x060..0x07C W_HI   RW  Bank 1 weights: col c in [0..3], word 0 = k[0..3], word 1 = k[4..7]
//   0x080..0x08C BIAS   RW  signed 16-bit output bias per column c in [0..3]
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    // Plane 0: CSR Target (2 KiB window)
    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

    // Plane 1: CH0 Native 512-bit ECC DDR3 Burst Master (unused, tied off)
    output wire         o_m0_req_valid,
    output wire         o_m0_req_we,
    output wire [24:0]  o_m0_req_addr,
    output wire [511:0] o_m0_req_wdata,
    input  wire         i_m0_req_ready,
    input  wire         i_m0_wr_done,
    input  wire         i_m0_rd_valid,
    input  wire [511:0] i_m0_rd_data,
    output wire         o_m0_rd_ready,

    // Plane 2: CH1 Native 512-bit ECC DDR3 Burst Master (unused, tied off)
    output wire         o_m1_req_valid,
    output wire         o_m1_req_we,
    output wire [24:0]  o_m1_req_addr,
    output wire [511:0] o_m1_req_wdata,
    input  wire         i_m1_req_ready,
    input  wire         i_m1_wr_done,
    input  wire         i_m1_rd_valid,
    input  wire [511:0] i_m1_rd_data,
    output wire         o_m1_rd_ready,

    // Plane 3: AXIS-256 Stream Bypass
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

    localparam [31:0] VENDOR_ID = 32'h4F54_5055; // "OTPU"
    localparam [31:0] KERNEL_ID = 32'h0004_0100;
    localparam [31:0] CAP_FLAGS = SOCK_CAP_AXIS256 | SOCK_CAP_DSP48;
    localparam [31:0] CLK_KHZ   = 32'd200_000;

    // Tie off unused DDR3 memory ports cleanly
    assign o_m0_req_valid = 1'b0;
    assign o_m0_req_we    = 1'b0;
    assign o_m0_req_addr  = 25'd0;
    assign o_m0_req_wdata = 512'd0;
    assign o_m0_rd_ready  = 1'b0;
    assign o_m1_req_valid = 1'b0;
    assign o_m1_req_we    = 1'b0;
    assign o_m1_req_addr  = 25'd0;
    assign o_m1_req_wdata = 512'd0;
    assign o_m1_rd_ready  = 1'b0;

    // -------------------------------------------------------------------------
    // CSR & configuration registers (2-stage handshake + 1-bit write strobes)
    // -------------------------------------------------------------------------
    reg         stream_en_q   = 1'b1;
    reg         done_sticky_q = 1'b0;
    reg [31:0]  scratch_q     = 32'h4F54_5055;
    reg [3:0]   shift_q       = 4'd0;
    reg         sat_en_q      = 1'b0;
    reg         bank_sel_q    = 1'b0;

    reg [31:0]  w_lo_q [0:7]; // index = {col[1:0], half[0]}
    reg [31:0]  w_hi_q [0:7];
    reg signed [15:0] bias_q [0:3];

    reg [31:0]  cycle_cnt_q   = 32'd0;
    reg [31:0]  beats_in_q    = 32'd0;
    reg [31:0]  beats_out_q   = 32'd0;
    reg [31:0]  xor_csum_q    = 32'd0;

    reg         csr_req_s1_q     = 1'b0;
    reg         csr_req_s2_q     = 1'b0;
    reg         csr_we_s1_q      = 1'b0;
    reg [10:0]  csr_addr_s1_q    = 11'd0;
    reg [1:0]   csr_page_q       = 2'd0; // 0=0x00..0x3F, 1=0x40..0x7F, 2=0x80..0xBF, 3=invalid
    reg [31:0]  p0_b0_q          = 32'd0;
    reg [31:0]  p0_b1_q          = 32'd0;
    reg [31:0]  p0_b2_q          = 32'd0;
    reg [31:0]  p0_b3_q          = 32'd0;
    reg [31:0]  p1_b0_q          = 32'd0;
    reg [31:0]  p1_b1_q          = 32'd0;
    reg [31:0]  p1_b2_q          = 32'd0;
    reg [31:0]  p1_b3_q          = 32'd0;
    reg [31:0]  p2_b0_q          = 32'd0;
    reg [31:0]  csr_rd_p0_q      = 32'd0;
    reg [31:0]  csr_rd_p1_q      = 32'd0;
    reg [31:0]  csr_rd_p2_q      = 32'd0;
    reg [31:0]  csr_wdata_d1_q   = 32'd0;
    reg         csr_wr_ctrl_q    = 1'b0;
    reg         csr_wr_scratch_q = 1'b0;
    reg         csr_wr_cfg_q     = 1'b0;
    reg [7:0]   csr_wr_wlo_q     = 8'd0;
    reg [7:0]   csr_wr_whi_q     = 8'd0;
    reg [3:0]   csr_wr_bias_q    = 4'd0;
    reg         clr_stats_q      = 1'b0;
    reg         clr_done_q       = 1'b0;

    // -------------------------------------------------------------------------
    // Input serializer (1x256b beat -> 4x64b vectors) with registered ready
    // -------------------------------------------------------------------------
    reg         in_buf_valid_q = 1'b0;
    reg [255:0] in_buf_data_q  = 256'd0;
    reg         in_buf_last_q  = 1'b0;
    reg [1:0]   in_vec_idx_q   = 2'd0;
    reg         s_axis_ready_q = 1'b0;

    // Triangular systolic input skew registers: k=0 has 0 delay, k=1..7 delayed k cycles
    reg [7:0]   skew1_q [0:0];
    reg [7:0]   skew2_q [0:1];
    reg [7:0]   skew3_q [0:2];
    reg [7:0]   skew4_q [0:3];
    reg [7:0]   skew5_q [0:4];
    reg [7:0]   skew6_q [0:5];
    reg [7:0]   skew7_q [0:6];

    // Valid/last/vec_idx pipeline tracking the 10-cycle WREG=1, MREG=1, PREG=1 cascade
    reg [9:0]   pipe_vld_q  = 10'd0;
    reg [9:0]   pipe_last_q = 10'd0;
    reg [1:0]   pipe_idx_q  [0:9];

    // Post-PE epilogue stage 0: arithmetic shift (breaks 6.6ns shift+add+sat path for >250 MHz)
    reg                epi0_vld_q  = 1'b0;
    reg                epi0_last_q = 1'b0;
    reg [1:0]          epi0_idx_q  = 2'd0;
    reg signed [23:0]  epi0_sh_q   [0:3];

    // Post-PE epilogue stage 1: bias add + optional int16 saturation
    reg         epi_vld_q   = 1'b0;
    reg         epi_last_q  = 1'b0;
    reg [1:0]   epi_idx_q   = 2'd0;
    reg [63:0]  epi_vec_q   = 64'd0;

    // Output beat packer + single-beat registered M_AXIS stage
    reg [191:0] out_lo_pack_q = 192'd0; // vectors 0,1,2
    reg         out_valid_q   = 1'b0;
    reg [255:0] out_data_q    = 256'd0;
    reg         out_last_q    = 1'b0;

    wire pipe_en   = !out_valid_q || i_m_axis_ready;
    wire in_fire   = i_s_axis_valid && s_axis_ready_q;
    wire out_fire  = out_valid_q && i_m_axis_ready;
    wire busy_w    = in_buf_valid_q || (|pipe_vld_q) || epi0_vld_q || epi_vld_q || out_valid_q;

    assign o_s_axis_ready = s_axis_ready_q;
    assign o_m_axis_valid = out_valid_q;
    assign o_m_axis_data  = out_data_q;
    assign o_m_axis_keep  = 32'hFFFF_FFFF;
    assign o_m_axis_last  = out_last_q;

    wire [31:0] out_xor_fold = out_data_q[31:0]    ^ out_data_q[63:32]
                             ^ out_data_q[95:64]   ^ out_data_q[127:96]
                             ^ out_data_q[159:128] ^ out_data_q[191:160]
                             ^ out_data_q[223:192] ^ out_data_q[255:224];

    // Current 64-bit vector fed into PE row k=0..7
    wire [63:0] cur_vec = in_buf_data_q[64*in_vec_idx_q +: 64];
    wire        cur_vld = in_buf_valid_q;
    wire        cur_lst = in_buf_valid_q && in_buf_last_q && (in_vec_idx_q == 2'd3);

    wire [7:0]  pe_act [0:7];
    assign pe_act[0] = cur_vec[7:0];
    assign pe_act[1] = skew1_q[0];
    assign pe_act[2] = skew2_q[1];
    assign pe_act[3] = skew3_q[2];
    assign pe_act[4] = skew4_q[3];
    assign pe_act[5] = skew5_q[4];
    assign pe_act[6] = skew6_q[5];
    assign pe_act[7] = skew7_q[6];

    // -------------------------------------------------------------------------
    // 4-column x 8-PE genuine FeSens/openTPU systolic array (32 x DSP48E1)
    // -------------------------------------------------------------------------
    wire signed [23:0] col_dot [0:3];
    genvar gc, gk;
    generate
        for (gc = 0; gc < 4; gc = gc + 1) begin : g_col
            wire [47:0] p_chain [0:7];
            for (gk = 0; gk < 8; gk = gk + 1) begin : g_pe
                wire [7:0] wlo_byte = (gk < 4) ? w_lo_q[2*gc][8*gk +: 8]       : w_lo_q[2*gc + 1][8*(gk-4) +: 8];
                wire [7:0] whi_byte = (gk < 4) ? w_hi_q[2*gc][8*gk +: 8]       : w_hi_q[2*gc + 1][8*(gk-4) +: 8];
                wire [47:0] pcin_w;
                if (gk == 0) begin : g_pc0
                    assign pcin_w = 48'd0;
                end else begin : g_pcn
                    assign pcin_w = p_chain[gk - 1];
                end
                wire signed [23:0] p_out;

                otpu_pe #(
                    .FIRST (gk == 0 ? 1'b1 : 1'b0),
                    .LAST  (1'b0),
                    .WREG  (1'b1),
                    .PK    (1'b0)
                ) u_pe (
                    .clk   (clk),
                    .en    (pipe_en),
                    .act   (pe_act[gk]),
                    .wlo   (wlo_byte),
                    .whi   (whi_byte),
                    .sel   (bank_sel_q),
                    .pcin  (pcin_w),
                    .pcout (p_chain[gk]),
                    .p     (p_out)
                );

                if (gk == 7) begin : g_tap
                    assign col_dot[gc] = p_out;
                end
            end
        end
    endgenerate

    // Combinational post-PE epilogue helper (stage 1: bias add + exact sign-bit int16 saturation)
    function [15:0] epilogue_sat_lane;
        input signed [23:0] sh_val;
        input signed [15:0] bi;
        input               sat_en;
        reg signed [24:0]   acc;
        begin
            acc = $signed({sh_val[23], sh_val}) + $signed({{9{bi[15]}}, bi});
            if (sat_en) begin
                if (!acc[24] && (|acc[23:15]))
                    epilogue_sat_lane = 16'h7FFF;
                else if (acc[24] && !(&acc[23:15]))
                    epilogue_sat_lane = 16'h8000;
                else
                    epilogue_sat_lane = acc[15:0];
            end else begin
                epilogue_sat_lane = acc[15:0];
            end
        end
    endfunction

    // 3-stage 4:1-banked CSR read muxes (1 LUT6 stage per register hop for >200 MHz closure)
    reg [31:0] p0_b0_mux, p0_b1_mux, p0_b2_mux, p0_b3_mux;
    reg [31:0] p1_b0_mux, p1_b1_mux, p1_b2_mux, p1_b3_mux;
    reg [31:0] p2_b0_mux;
    always @* begin
        case (i_csr_addr[3:2])
            2'd0: begin
                p0_b0_mux = SOCK_MAGIC;
                p0_b1_mux = CAP_FLAGS;
                p0_b2_mux = cycle_cnt_q;
                p0_b3_mux = {26'd0, bank_sel_q, sat_en_q, shift_q};
                p1_b0_mux = w_lo_q[0];
                p1_b1_mux = w_lo_q[4];
                p1_b2_mux = w_hi_q[0];
                p1_b3_mux = w_hi_q[4];
                p2_b0_mux = {{16{bias_q[0][15]}}, bias_q[0]};
            end
            2'd1: begin
                p0_b0_mux = SOCK_ABI_VER;
                p0_b1_mux = CLK_KHZ;
                p0_b2_mux = scratch_q;
                p0_b3_mux = beats_in_q;
                p1_b0_mux = w_lo_q[1];
                p1_b1_mux = w_lo_q[5];
                p1_b2_mux = w_hi_q[1];
                p1_b3_mux = w_hi_q[5];
                p2_b0_mux = {{16{bias_q[1][15]}}, bias_q[1]};
            end
            2'd2: begin
                p0_b0_mux = VENDOR_ID;
                p0_b1_mux = {31'd0, stream_en_q};
                p0_b2_mux = 32'hDEAD_BEEF;
                p0_b3_mux = beats_out_q;
                p1_b0_mux = w_lo_q[2];
                p1_b1_mux = w_lo_q[6];
                p1_b2_mux = w_hi_q[2];
                p1_b3_mux = w_hi_q[6];
                p2_b0_mux = {{16{bias_q[2][15]}}, bias_q[2]};
            end
            default: begin
                p0_b0_mux = KERNEL_ID;
                p0_b1_mux = {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w};
                p0_b2_mux = 32'hDEAD_BEEF;
                p0_b3_mux = xor_csum_q;
                p1_b0_mux = w_lo_q[3];
                p1_b1_mux = w_lo_q[7];
                p1_b2_mux = w_hi_q[3];
                p1_b3_mux = w_hi_q[7];
                p2_b0_mux = {{16{bias_q[3][15]}}, bias_q[3]};
            end
        endcase
    end

    integer i;
    initial begin
        for (i = 0; i < 8; i = i + 1) begin
            w_lo_q[i] = 32'd0;
            w_hi_q[i] = 32'd0;
        end
        for (i = 0; i < 4; i = i + 1) bias_q[i] = 16'sd0;
        for (i = 0; i < 10; i = i + 1) pipe_idx_q[i] = 2'd0;
        skew1_q[0] = 8'd0;
        for (i = 0; i < 2; i = i + 1) skew2_q[i] = 8'd0;
        for (i = 0; i < 3; i = i + 1) skew3_q[i] = 8'd0;
        for (i = 0; i < 4; i = i + 1) skew4_q[i] = 8'd0;
        for (i = 0; i < 5; i = i + 1) skew5_q[i] = 8'd0;
        for (i = 0; i < 6; i = i + 1) skew6_q[i] = 8'd0;
        for (i = 0; i < 7; i = i + 1) skew7_q[i] = 8'd0;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack        <= 1'b0;
            o_csr_rdata      <= 32'd0;
            csr_req_s1_q     <= 1'b0;
            csr_req_s2_q     <= 1'b0;
            csr_we_s1_q      <= 1'b0;
            csr_page_q       <= 2'd0;
            csr_wr_ctrl_q    <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_cfg_q     <= 1'b0;
            csr_wr_wlo_q     <= 8'd0;
            csr_wr_whi_q     <= 8'd0;
            csr_wr_bias_q    <= 4'd0;
            clr_stats_q      <= 1'b0;
            clr_done_q       <= 1'b0;
            stream_en_q      <= 1'b1;
            done_sticky_q    <= 1'b0;
            scratch_q        <= 32'h4F54_5055;
            shift_q          <= 4'd0;
            sat_en_q         <= 1'b0;
            bank_sel_q       <= 1'b0;
            for (i = 0; i < 8; i = i + 1) begin
                w_lo_q[i] <= 32'd0;
                w_hi_q[i] <= 32'd0;
            end
            for (i = 0; i < 4; i = i + 1) bias_q[i] <= 16'sd0;
            cycle_cnt_q      <= 32'd0;
            beats_in_q       <= 32'd0;
            beats_out_q      <= 32'd0;
            xor_csum_q       <= 32'd0;
            in_buf_valid_q   <= 1'b0;
            in_buf_data_q    <= 256'd0;
            in_buf_last_q    <= 1'b0;
            in_vec_idx_q     <= 2'd0;
            s_axis_ready_q   <= 1'b0;
            pipe_vld_q       <= 10'd0;
            pipe_last_q      <= 10'd0;
            for (i = 0; i < 10; i = i + 1) pipe_idx_q[i] <= 2'd0;
            epi0_vld_q       <= 1'b0;
            epi0_last_q      <= 1'b0;
            epi0_idx_q       <= 2'd0;
            for (i = 0; i < 4; i = i + 1) epi0_sh_q[i] <= 24'sd0;
            epi_vld_q        <= 1'b0;
            epi_last_q       <= 1'b0;
            epi_idx_q        <= 2'd0;
            epi_vec_q        <= 64'd0;
            out_lo_pack_q    <= 192'd0;
            out_valid_q      <= 1'b0;
            out_data_q       <= 256'd0;
            out_last_q       <= 1'b0;
            skew1_q[0]       <= 8'd0;
            for (i = 0; i < 2; i = i + 1) skew2_q[i] <= 8'd0;
            for (i = 0; i < 3; i = i + 1) skew3_q[i] <= 8'd0;
            for (i = 0; i < 4; i = i + 1) skew4_q[i] <= 8'd0;
            for (i = 0; i < 5; i = i + 1) skew5_q[i] <= 8'd0;
            for (i = 0; i < 6; i = i + 1) skew6_q[i] <= 8'd0;
            for (i = 0; i < 7; i = i + 1) skew7_q[i] <= 8'd0;
        end else begin
            // 3-stage 4:1-banked CSR handshake (stage 0->1: 4:1 by addr[3:2]; 1->2: 4:1 by addr[5:4] + wr decode; 2->3: page select)
            csr_req_s1_q     <= i_csr_req;
            csr_req_s2_q     <= csr_req_s1_q;
            o_csr_ack        <= csr_req_s2_q;
            csr_we_s1_q      <= i_csr_req && i_csr_we;
            csr_wr_ctrl_q    <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_cfg_q     <= 1'b0;
            csr_wr_wlo_q     <= 8'd0;
            csr_wr_whi_q     <= 8'd0;
            csr_wr_bias_q    <= 4'd0;
            clr_stats_q      <= 1'b0;
            clr_done_q       <= 1'b0;

            if (i_csr_req) begin
                csr_addr_s1_q <= i_csr_addr;
                p0_b0_q       <= p0_b0_mux;
                p0_b1_q       <= p0_b1_mux;
                p0_b2_q       <= p0_b2_mux;
                p0_b3_q       <= p0_b3_mux;
                p1_b0_q       <= p1_b0_mux;
                p1_b1_q       <= p1_b1_mux;
                p1_b2_q       <= p1_b2_mux;
                p1_b3_q       <= p1_b3_mux;
                p2_b0_q       <= p2_b0_mux;
                if (i_csr_we)
                    csr_wdata_d1_q <= i_csr_wdata;
            end

            if (csr_req_s1_q) begin
                case (csr_addr_s1_q[5:4])
                    2'd0: begin csr_rd_p0_q <= p0_b0_q; csr_rd_p1_q <= p1_b0_q; end
                    2'd1: begin csr_rd_p0_q <= p0_b1_q; csr_rd_p1_q <= p1_b1_q; end
                    2'd2: begin csr_rd_p0_q <= p0_b2_q; csr_rd_p1_q <= p1_b2_q; end
                    default: begin csr_rd_p0_q <= p0_b3_q; csr_rd_p1_q <= p1_b3_q; end
                endcase
                csr_rd_p2_q <= (csr_addr_s1_q[5:4] == 2'd0) ? p2_b0_q : 32'hDEAD_BEEF;

                if (csr_addr_s1_q[1:0] != 2'b00)        csr_page_q <= 2'd3;
                else if (csr_addr_s1_q[10:6] == 5'd0)   csr_page_q <= 2'd0;
                else if (csr_addr_s1_q[10:6] == 5'd1)   csr_page_q <= 2'd1;
                else if (csr_addr_s1_q[10:6] == 5'd2)   csr_page_q <= 2'd2;
                else                                    csr_page_q <= 2'd3;

                if (csr_we_s1_q && (csr_addr_s1_q[1:0] == 2'b00)) begin
                    if (csr_addr_s1_q == SOCK_REG_CTRL)          csr_wr_ctrl_q    <= 1'b1;
                    else if (csr_addr_s1_q == SOCK_REG_SCRATCH)  csr_wr_scratch_q <= 1'b1;
                    else if (csr_addr_s1_q == 11'h030)           csr_wr_cfg_q     <= 1'b1;
                    else if (csr_addr_s1_q[10:5] == 6'b000010)   csr_wr_wlo_q[csr_addr_s1_q[4:2]] <= 1'b1; // 0x040..0x05C
                    else if (csr_addr_s1_q[10:5] == 6'b000011)   csr_wr_whi_q[csr_addr_s1_q[4:2]] <= 1'b1; // 0x060..0x07C
                    else if (csr_addr_s1_q[10:4] == 7'b0001000)  csr_wr_bias_q[csr_addr_s1_q[3:2]] <= 1'b1; // 0x080..0x08C
                end
            end

            if (csr_req_s2_q) begin
                case (csr_page_q)
                    2'd0:    o_csr_rdata <= csr_rd_p0_q;
                    2'd1:    o_csr_rdata <= csr_rd_p1_q;
                    2'd2:    o_csr_rdata <= csr_rd_p2_q;
                    default: o_csr_rdata <= 32'hDEAD_BEEF;
                endcase
            end

            if (csr_wr_ctrl_q) begin
                stream_en_q <= csr_wdata_d1_q[0];
                clr_stats_q <= csr_wdata_d1_q[1];
                clr_done_q  <= csr_wdata_d1_q[2];
            end
            if (csr_wr_scratch_q) scratch_q <= csr_wdata_d1_q;
            if (csr_wr_cfg_q) begin
                shift_q    <= csr_wdata_d1_q[3:0];
                sat_en_q   <= csr_wdata_d1_q[4];
                bank_sel_q <= csr_wdata_d1_q[5];
            end
            for (i = 0; i < 8; i = i + 1) begin
                if (csr_wr_wlo_q[i]) w_lo_q[i] <= csr_wdata_d1_q;
                if (csr_wr_whi_q[i]) w_hi_q[i] <= csr_wdata_d1_q;
            end
            for (i = 0; i < 4; i = i + 1) begin
                if (csr_wr_bias_q[i]) bias_q[i] <= $signed(csr_wdata_d1_q[15:0]);
            end

            // Statistics & done flag
            if (clr_done_q)
                done_sticky_q <= 1'b0;
            else if (out_fire && out_last_q)
                done_sticky_q <= 1'b1;

            if (clr_stats_q) begin
                cycle_cnt_q <= 32'd0;
                beats_in_q  <= 32'd0;
                beats_out_q <= 32'd0;
                xor_csum_q  <= 32'd0;
            end else begin
                if (busy_w || in_fire)
                    cycle_cnt_q <= cycle_cnt_q + 32'd1;
                if (in_fire)
                    beats_in_q <= beats_in_q + 32'd1;
                if (out_fire) begin
                    beats_out_q <= beats_out_q + 32'd1;
                    xor_csum_q  <= xor_csum_q ^ out_xor_fold;
                end
            end

            // Registered input accept (guaranteed !(s_axis_ready_q && in_buf_valid_q))
            if (in_fire) begin
                in_buf_valid_q <= 1'b1;
                in_buf_data_q  <= i_s_axis_data;
                in_buf_last_q  <= i_s_axis_last;
                in_vec_idx_q   <= 2'd0;
                s_axis_ready_q <= 1'b0;
            end else if (!in_buf_valid_q) begin
                s_axis_ready_q <= stream_en_q && pipe_en;
            end

            // Advance output register on handshake when not refilled below
            if (out_fire)
                out_valid_q <= 1'b0;

            // Lockstep systolic array advancement (gated cleanly by pipe_en)
            if (pipe_en) begin
                // Advance input beat serializer
                if (in_buf_valid_q) begin
                    if (in_vec_idx_q == 2'd3) begin
                        in_buf_valid_q <= 1'b0;
                        in_vec_idx_q   <= 2'd0;
                        s_axis_ready_q <= stream_en_q;
                    end else begin
                        in_vec_idx_q   <= in_vec_idx_q + 2'd1;
                    end
                end

                // Triangular input skew delay lines
                skew1_q[0] <= cur_vec[15:8];
                skew2_q[0] <= cur_vec[23:16];
                skew2_q[1] <= skew2_q[0];
                skew3_q[0] <= cur_vec[31:24];
                skew3_q[1] <= skew3_q[0];
                skew3_q[2] <= skew3_q[1];
                skew4_q[0] <= cur_vec[39:32];
                skew4_q[1] <= skew4_q[0];
                skew4_q[2] <= skew4_q[1];
                skew4_q[3] <= skew4_q[2];
                skew5_q[0] <= cur_vec[47:40];
                skew5_q[1] <= skew5_q[0];
                skew5_q[2] <= skew5_q[1];
                skew5_q[3] <= skew5_q[2];
                skew5_q[4] <= skew5_q[3];
                skew6_q[0] <= cur_vec[55:48];
                skew6_q[1] <= skew6_q[0];
                skew6_q[2] <= skew6_q[1];
                skew6_q[3] <= skew6_q[2];
                skew6_q[4] <= skew6_q[3];
                skew6_q[5] <= skew6_q[4];
                skew7_q[0] <= cur_vec[63:56];
                skew7_q[1] <= skew7_q[0];
                skew7_q[2] <= skew7_q[1];
                skew7_q[3] <= skew7_q[2];
                skew7_q[4] <= skew7_q[3];
                skew7_q[5] <= skew7_q[4];
                skew7_q[6] <= skew7_q[5];

                // Valid/last/vec_idx tracking (10 stages matching WREG=1+MREG=1+PREG=1 + 7 skew)
                pipe_vld_q  <= {pipe_vld_q[8:0], cur_vld};
                pipe_last_q <= {pipe_last_q[8:0], cur_lst};
                pipe_idx_q[0] <= in_vec_idx_q;
                for (i = 1; i < 10; i = i + 1)
                    pipe_idx_q[i] <= pipe_idx_q[i - 1];

                // Post-PE epilogue stage 0: arithmetic shift (breaks 6.6ns shift+add+sat path for >250 MHz)
                epi0_vld_q  <= pipe_vld_q[9];
                epi0_last_q <= pipe_last_q[9];
                epi0_idx_q  <= pipe_idx_q[9];
                if (pipe_vld_q[9]) begin
                    epi0_sh_q[0] <= $signed(col_dot[0]) >>> shift_q;
                    epi0_sh_q[1] <= $signed(col_dot[1]) >>> shift_q;
                    epi0_sh_q[2] <= $signed(col_dot[2]) >>> shift_q;
                    epi0_sh_q[3] <= $signed(col_dot[3]) >>> shift_q;
                end

                // Post-PE epilogue stage 1: bias add + optional int16 saturation
                epi_vld_q  <= epi0_vld_q;
                epi_last_q <= epi0_last_q;
                epi_idx_q  <= epi0_idx_q;
                if (epi0_vld_q) begin
                    epi_vec_q[15:0]  <= epilogue_sat_lane(epi0_sh_q[0], bias_q[0], sat_en_q);
                    epi_vec_q[31:16] <= epilogue_sat_lane(epi0_sh_q[1], bias_q[1], sat_en_q);
                    epi_vec_q[47:32] <= epilogue_sat_lane(epi0_sh_q[2], bias_q[2], sat_en_q);
                    epi_vec_q[63:48] <= epilogue_sat_lane(epi0_sh_q[3], bias_q[3], sat_en_q);
                end

                // Output packer: 4x64b vectors -> 1x256b M_AXIS beat
                if (epi_vld_q) begin
                    case (epi_idx_q)
                        2'd0: out_lo_pack_q[63:0]    <= epi_vec_q;
                        2'd1: out_lo_pack_q[127:64]  <= epi_vec_q;
                        2'd2: out_lo_pack_q[191:128] <= epi_vec_q;
                        2'd3: begin
                            out_valid_q <= 1'b1;
                            out_data_q  <= {epi_vec_q, out_lo_pack_q};
                            out_last_q  <= epi_last_q;
                        end
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
