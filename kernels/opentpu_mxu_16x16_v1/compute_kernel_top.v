`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Open-Source FeSens/openTPU 16x16 Systolic INT8 MXU Kernel (256 x otpu_pe DSP48E1)
// Upstream PE primitive: https://github.com/FeSens/openTPU (Apache-2.0, commit d84db557)
//
// Throughput: 1 vector (256 MACs) / cycle @ 200 MHz = 102.4 GOPS (zero inter-beat bubbles).
// Dataflow (exact 1:1 256-bit beat ratio, compatible with pcie_7s_bm_dma_128 stream_bypass=1):
//   - Mode 0 (OUT_I8_PACKED=0, INT16 output, 1 beat/cycle):
//       Input  beat: X[0..15] = i_s_axis_data[127:0] (16 x signed INT8; upper 128b unused)
//       Output beat: Y[0..15] = o_m_axis_data[255:0] (16 x signed INT16)
//   - Mode 1 (OUT_I8_PACKED=1, INT8 packed output, 2 vectors/beat, 2 cycles/beat):
//       Input  beat: v0 = [127:0], v1 = [255:128] (each 16 x signed INT8)
//       Output beat: v0 = [127:0], v1 = [255:128] (each 16 x signed INT8)
//
// Timing closure architecture (200 MHz on XC7K480T-2):
//   - 1-hot registered weight-write pipe (wlo_we_q/whi_we_q/bias_we_q) + 4-way replicated write data
//   - No synchronous reset on w_lo_q/w_hi_q/bias_q (initial zero-init, eliminates 4k+ SR loads)
//   - Per-column replicated bank_sel_col_q[15:0] and pipe_en_col_q[15:0], 3-band shift_b0..2_q
//   - Registered lockstep pipe_en_q/pipe_en_skew_q/pipe_en_col_q fed by 4-entry discrete-FF output ring
//   - 3-band registered activation fanout buffer (act_b0..2_q) matching dsp_pin_grid dy_bases=[40,20,0]
//
// CSR Map (local 0x000..0x7FC -> BAR0 0x800..0xFFC):
//   0x000 MAGIC         RO  "SOCK" (0x534F_434B)
//   0x004 ABI_VER       RO  0x0001_0000
//   0x008 VENDOR_ID     RO  "OTPU" (0x4F54_5055)
//   0x00C KERNEL_ID     RO  0x0010_0100
//   0x010 CAP_FLAGS     RO  SOCK_CAP_AXIS256 | SOCK_CAP_DSP48
//   0x014 CLK_KHZ       RO  200_000
//   0x018 CTRL          RW  [0]=STREAM_EN (rst=1), [1]=CLR_STATS (W1P), [2]=CLR_DONE (W1P)
//   0x01C STATUS        RO  {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w}
//   0x020 CYCLE_CNT     RO  active processing cycles (cleared by CLR_STATS)
//   0x024 SCRATCH       RW  rst=0x4F54_5055 ("OTPU")
//   0x030 MXU_CFG       RW  [3:0]=SHIFT, [4]=SAT_EN, [5]=BANK_SEL, [6]=OUT_I8_PACKED
//   0x034 BEATS_IN      RO  accepted input 256-bit beats (cleared by CLR_STATS)
//   0x038 BEATS_OUT     RO  handshaken output 256-bit beats (cleared by CLR_STATS)
//   0x03C XOR_CHECKSUM  RO  running 32-bit folded XOR across 8x32b lanes of output beats
//   0x040 W_ADDR        RW  [7:0] auto-incrementing index:
//                             0..63   = Bank 0 W_LO[col=idx/4][kw=idx%4] (4x INT8 LE)
//                             64..127 = Bank 1 W_HI[col=(idx-64)/4][kw=idx%4]
//                             128..135 = BIAS[{idx[2:0],0}, {idx[2:0],1}] (2x signed INT16 LE)
//   0x044 W_DATA        WO  writes word at W_ADDR, folds into W_XOR, increments W_ADDR
//   0x048 W_XOR         RO  running XOR of words written to W_DATA (write clears, CLR_STATS clears)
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

    // Plane 3: 256-bit AXI-Stream (125 MHz DMA <-> 200 MHz Kernel via async CDC)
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
    localparam [31:0] KERNEL_ID = 32'h0010_0100; // 16x16 systolic MXU v1.0
    localparam [31:0] CAP_FLAGS = SOCK_CAP_AXIS256 | SOCK_CAP_DSP48;
    localparam [31:0] CLK_KHZ   = 32'd200_000;

    // Tie off unused DDR3 master planes
    assign o_m0_req_valid = 1'b0;
    assign o_m0_req_we    = 1'b0;
    assign o_m0_req_addr  = 25'd0;
    assign o_m0_req_wdata = 512'd0;
    assign o_m0_rd_ready  = 1'b1;

    assign o_m1_req_valid = 1'b0;
    assign o_m1_req_we    = 1'b0;
    assign o_m1_req_addr  = 25'd0;
    assign o_m1_req_wdata = 512'd0;
    assign o_m1_rd_ready  = 1'b1;

    // Control & status registers
    reg        stream_en_q   = 1'b1;
    reg        done_sticky_q = 1'b0;
    reg [31:0] scratch_q     = 32'h4F54_5055;
    reg [3:0]  shift_q       = 4'd0;
    reg        sat_en_q      = 1'b0;
    reg        bank_sel_q    = 1'b0;
    reg        out_i8_q      = 1'b0;
    reg [7:0]  w_addr_q      = 8'd0;
    reg [31:0] w_xor_q       = 32'd0;
    reg [31:0] cycle_cnt_q   = 32'd0;
    reg [31:0] beats_in_q    = 32'd0;
    reg [31:0] beats_out_q   = 32'd0;
    reg [31:0] xor_csum_q    = 32'd0;

    // Fanout-isolated control replicas
    (* keep = "true" *) reg [15:0] bank_sel_col_q = 16'd0;
    (* keep = "true" *) reg [3:0]  shift_b0_q     = 4'd0;
    (* keep = "true" *) reg [3:0]  shift_b1_q     = 4'd0;
    (* keep = "true" *) reg [3:0]  shift_b2_q     = 4'd0;

    // Weight banks (64 x 32b each = 16 cols x 16 INT8) + 16 x signed INT16 bias
    // No synchronous reset (initial zero-init removes 4,096+ SR pin loads).
    reg [31:0]        w_lo_q [0:63];
    reg [31:0]        w_hi_q [0:63];
    reg signed [15:0] bias_q [0:15];

    // 2-stage zero-CARRY4 2D weight-write pre-decoder + registered write data
    reg [15:0] w_row_oh_q     = 16'd0;
    reg [3:0]  w_grp_lo_q     = 4'd0;
    reg [3:0]  w_grp_hi_q     = 4'd0;
    reg        w_grp_bias_q   = 1'b0;
    reg [31:0] w_wr_data_s1_q = 32'd0;
    reg [31:0] w_wr_data_q    = 32'd0;
    reg [63:0] wlo_we_q       = 64'd0;
    reg [63:0] whi_we_q       = 64'd0;
    reg [7:0]  bias_we_q      = 8'd0;

    // 2-stage registered CSR handshake
    reg        csr_req_s1_q = 1'b0;
    reg        csr_we_s1_q  = 1'b0;
    reg [5:0]  csr_waddr_q  = 6'd0;
    reg [31:0] csr_wdata_q  = 32'd0;
    reg [31:0] csr_rmux_q   = 32'd0;
    reg        clr_stats_q  = 1'b0;
    reg        clr_done_q   = 1'b0;

    // Registered zero-bubble input serializer (1 vector/cycle)
    reg         hi_pend_q  = 1'b0;
    reg [127:0] hi_vec_q   = 128'd0;
    reg         hi_lst_q   = 1'b0;
    reg         cur_vld_q  = 1'b0;
    reg         cur_lst_q  = 1'b0;
    reg         cur_half_q = 1'b0;
    reg [127:0] cur_vec_q  = 128'd0;

    // 3-band registered activation fanout buffer matching dsp_pin_grid dy_bases=[40,20,0]
    (* keep = "true" *) reg [127:0] act_b0_q = 128'd0;
    (* keep = "true" *) reg [127:0] act_b1_q = 128'd0;
    (* keep = "true" *) reg [127:0] act_b2_q = 128'd0;

    // Pipeline tracking: 19 cycles from cur_vec_q -> act_b*_q -> PE[15].PREG
    reg [18:0] pipe_vld_q  = 19'd0;
    reg [18:0] pipe_last_q = 19'd0;
    reg [18:0] pipe_half_q = 19'd0;

    // Post-PE epilogue stage 0a: 1-LUT6 coarse arithmetic shift (0/4/8/12)
    reg               epi0a_vld_q  = 1'b0;
    reg               epi0a_last_q = 1'b0;
    reg               epi0a_half_q = 1'b0;
    reg signed [23:0] epi0a_q [0:15];

    // Post-PE epilogue stage 0b: 1-LUT6 fine arithmetic shift (0/1/2/3)
    reg               epi0_vld_q  = 1'b0;
    reg               epi0_last_q = 1'b0;
    reg               epi0_half_q = 1'b0;
    reg signed [23:0] epi0_sh_q [0:15];

    // Post-PE epilogue stage 1: registered 25-bit bias addition (zero CARRY4 in stage 2)
    reg               epi1_vld_q  = 1'b0;
    reg               epi1_last_q = 1'b0;
    reg               epi1_half_q = 1'b0;
    reg signed [24:0] epi1_sum_q [0:15];

    // Output packer + 4-entry discrete-FF output ring buffer (0 RAM32M)
    reg [127:0] pack_lo_q       = 128'd0;
    reg [255:0] out_fifo_d0_q   = 256'd0;
    reg [255:0] out_fifo_d1_q   = 256'd0;
    reg [255:0] out_fifo_d2_q   = 256'd0;
    reg [255:0] out_fifo_d3_q   = 256'd0;
    reg [3:0]   out_fifo_last_q = 4'd0;
    reg [1:0]   out_rd_ptr_q    = 2'd0;
    reg [1:0]   out_wr_ptr_q    = 2'd0;
    reg [2:0]   out_cnt_q       = 3'd0;

    // Registered lockstep pipeline enables (zero combinational path from i_m_axis_ready)
    (* keep = "true" *) reg        pipe_en_q      = 1'b0;
    (* keep = "true" *) reg        pipe_en_skew_q = 1'b0;
    (* keep = "true" *) reg [15:0] pipe_en_col_q  = 16'd0;

    wire pipe_en_next = (out_cnt_q < 3'd2);

    reg [255:0] out_head_data;
    always @(*) begin
        case (out_rd_ptr_q)
            2'd0: out_head_data = out_fifo_d0_q;
            2'd1: out_head_data = out_fifo_d1_q;
            2'd2: out_head_data = out_fifo_d2_q;
            default: out_head_data = out_fifo_d3_q;
        endcase
    end
    wire out_head_last = out_fifo_last_q[out_rd_ptr_q];
    wire out_valid_w   = (out_cnt_q != 3'd0);

    wire s_ready  = stream_en_q && pipe_en_q && (!out_i8_q || !hi_pend_q);
    wire in_fire  = i_s_axis_valid && s_ready;
    wire out_fire = out_valid_w && i_m_axis_ready;
    wire out_push = pipe_en_q && epi1_vld_q && (!out_i8_q || epi1_half_q);
    wire busy_w   = hi_pend_q || cur_vld_q || (|pipe_vld_q) || epi0a_vld_q || epi0_vld_q || epi1_vld_q || out_valid_w;

    assign o_s_axis_ready = s_ready;
    assign o_m_axis_valid = out_valid_w;
    assign o_m_axis_data  = out_head_data;
    assign o_m_axis_keep  = 32'hFFFF_FFFF;
    assign o_m_axis_last  = out_head_last;

    wire [31:0] out_xor_fold = out_head_data[31:0]    ^ out_head_data[63:32]
                             ^ out_head_data[95:64]   ^ out_head_data[127:96]
                             ^ out_head_data[159:128] ^ out_head_data[191:160]
                             ^ out_head_data[223:192] ^ out_head_data[255:224];

    // -------------------------------------------------------------------------
    // Triangular input skew delay lines (1..15 cycles, pure FDRE, zero SRL)
    // -------------------------------------------------------------------------
    wire [7:0]   pe_act [0:15];
    wire [127:0] pe_act_bus;
    assign pe_act[0] = cur_vec_q[7:0];

    genvar gr;
    generate
        for (gr = 1; gr < 16; gr = gr + 1) begin : g_skew
            integer si;
            reg [7:0] stg [0:gr-1];
            initial begin
                for (si = 0; si < gr; si = si + 1)
                    stg[si] = 8'd0;
            end
            always @(posedge clk) begin
                if (!rst_n) begin
                    for (si = 0; si < gr; si = si + 1)
                        stg[si] <= 8'd0;
                end else if (pipe_en_skew_q) begin
                    stg[0] <= cur_vec_q[8*gr +: 8];
                    for (si = 1; si < gr; si = si + 1)
                        stg[si] <= stg[si - 1];
                end
            end
            assign pe_act[gr] = stg[gr - 1];
        end
        for (gr = 0; gr < 16; gr = gr + 1) begin : g_act_pack
            assign pe_act_bus[8*gr +: 8] = pe_act[gr];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 16-column x 16-PE genuine FeSens/openTPU systolic array (256 x DSP48E1)
    // -------------------------------------------------------------------------
    wire signed [23:0] col_dot [0:15];
    genvar gc, gk;
    generate
        for (gc = 0; gc < 16; gc = gc + 1) begin : g_col
            wire [47:0] p_chain [0:15];
            for (gk = 0; gk < 16; gk = gk + 1) begin : g_pe
                wire [7:0] wlo_byte = w_lo_q[4*gc + (gk >> 2)][8*(gk & 3) +: 8];
                wire [7:0] whi_byte = w_hi_q[4*gc + (gk >> 2)][8*(gk & 3) +: 8];
                wire [7:0] pe_act_sel = (gc < 6) ? act_b0_q[8*gk +: 8] :
                                        ((gc < 12) ? act_b1_q[8*gk +: 8] :
                                                     act_b2_q[8*gk +: 8]);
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
                    .en    (pipe_en_col_q[gc]),
                    .act   (pe_act_sel),
                    .wlo   (wlo_byte),
                    .whi   (whi_byte),
                    .sel   (bank_sel_col_q[gc]),
                    .pcin  (pcin_w),
                    .pcout (p_chain[gk]),
                    .p     (p_out)
                );

                if (gk == 15) begin : g_tap
                    assign col_dot[gc] = p_out;
                end
            end
        end
    endgenerate

    // Zero-CARRY4 1-LUT6 arithmetic right shift helpers
    function signed [23:0] rshift4_24;
        input signed [23:0] x;
        input [1:0]         sh_hi;
        begin
            case (sh_hi)
                2'd0:    rshift4_24 = x;
                2'd1:    rshift4_24 = {{4{x[23]}},  x[23:4]};
                2'd2:    rshift4_24 = {{8{x[23]}},  x[23:8]};
                default: rshift4_24 = {{12{x[23]}}, x[23:12]};
            endcase
        end
    endfunction

    function signed [23:0] rshift1_24;
        input signed [23:0] x;
        input [1:0]         sh_lo;
        begin
            case (sh_lo)
                2'd0:    rshift1_24 = x;
                2'd1:    rshift1_24 = {x[23],      x[23:1]};
                2'd2:    rshift1_24 = {{2{x[23]}}, x[23:2]};
                default: rshift1_24 = {{3{x[23]}}, x[23:3]};
            endcase
        end
    endfunction

    // Zero-CARRY4 explicit 1-hot pre-decode helpers for weight-write address
    // Continuous assigns avoid iverilog always@(*) cold-start miss at w_addr_q=0.
    wire [15:0] row_oh_comb;
    wire [3:0]  grp_oh_comb;
    generate
        for (gk = 0; gk < 16; gk = gk + 1) begin : g_row_oh
            assign row_oh_comb[gk] = (w_addr_q[3:0] == gk[3:0]);
        end
        for (gc = 0; gc < 4; gc = gc + 1) begin : g_grp_oh
            assign grp_oh_comb[gc] = (w_addr_q[5:4] == gc[1:0]);
        end
    endgenerate

    // Post-PE epilogue stage 2: zero-CARRY4 sign-extension saturation clamp
    wire [255:0] epi2_i16_beat;
    wire [127:0] epi2_i8_half;
    generate
        for (gc = 0; gc < 16; gc = gc + 1) begin : g_epi_wire
            wire signed [24:0] s25 = epi1_sum_q[gc];
            wire ovf_i16 = (s25[24:15] != {10{s25[15]}});
            wire ovf_i8  = (s25[24:7]  != {18{s25[7]}});
            assign epi2_i16_beat[16*gc +: 16] = (sat_en_q && ovf_i16) ? (s25[24] ? 16'h8000 : 16'h7FFF) : s25[15:0];
            assign epi2_i8_half[8*gc +: 8]    = (sat_en_q && ovf_i8)  ? (s25[24] ? 8'h80    : 8'h7F)    : s25[7:0];
        end
    endgenerate

    wire [255:0] out_push_data = out_i8_q ? {epi2_i8_half, pack_lo_q} : epi2_i16_beat;

    // Compact CSR read mux (only header + control/telemetry + W_ADDR/W_XOR)
    reg [31:0] rmux_comb;
    always @(*) begin
        case (i_csr_addr[7:2])
            6'h00: rmux_comb = SOCK_MAGIC;
            6'h01: rmux_comb = SOCK_ABI_VER;
            6'h02: rmux_comb = VENDOR_ID;
            6'h03: rmux_comb = KERNEL_ID;
            6'h04: rmux_comb = CAP_FLAGS;
            6'h05: rmux_comb = CLK_KHZ;
            6'h06: rmux_comb = {31'd0, stream_en_q};
            6'h07: rmux_comb = {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w};
            6'h08: rmux_comb = cycle_cnt_q;
            6'h09: rmux_comb = scratch_q;
            6'h0C: rmux_comb = {25'd0, out_i8_q, bank_sel_q, sat_en_q, shift_q};
            6'h0D: rmux_comb = beats_in_q;
            6'h0E: rmux_comb = beats_out_q;
            6'h0F: rmux_comb = xor_csum_q;
            6'h10: rmux_comb = {24'd0, w_addr_q};
            6'h12: rmux_comb = w_xor_q;
            default: rmux_comb = 32'hDEAD_BEEF;
        endcase
    end

    integer i;
    initial begin
        for (i = 0; i < 64; i = i + 1) begin
            w_lo_q[i] = 32'd0;
            w_hi_q[i] = 32'd0;
        end
        for (i = 0; i < 16; i = i + 1) begin
            bias_q[i]     = 16'sd0;
            epi0a_q[i]    = 24'sd0;
            epi0_sh_q[i]  = 24'sd0;
            epi1_sum_q[i] = 25'sd0;
        end
    end

    // Separate resetless weight/bias storage update driven by 2-stage zero-CARRY4 1-hot enables
    integer wi, wg, wk, wp;
    always @(posedge clk) begin
        for (wi = 0; wi < 64; wi = wi + 1) begin
            if (wlo_we_q[wi]) w_lo_q[wi] <= w_wr_data_q;
            if (whi_we_q[wi]) w_hi_q[wi] <= w_wr_data_q;
        end
        for (wi = 0; wi < 8; wi = wi + 1) begin
            if (bias_we_q[wi]) begin
                bias_q[2*wi]     <= w_wr_data_q[15:0];
                bias_q[2*wi + 1] <= w_wr_data_q[31:16];
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack       <= 1'b0;
            o_csr_rdata     <= 32'd0;
            csr_req_s1_q    <= 1'b0;
            csr_we_s1_q     <= 1'b0;
            csr_waddr_q     <= 6'd0;
            csr_wdata_q     <= 32'd0;
            csr_rmux_q      <= 32'd0;
            clr_stats_q     <= 1'b0;
            clr_done_q      <= 1'b0;
            stream_en_q     <= 1'b1;
            done_sticky_q   <= 1'b0;
            scratch_q       <= 32'h4F54_5055;
            shift_q         <= 4'd0;
            sat_en_q        <= 1'b0;
            bank_sel_q      <= 1'b0;
            out_i8_q        <= 1'b0;
            bank_sel_col_q  <= 16'd0;
            shift_b0_q      <= 4'd0;
            shift_b1_q      <= 4'd0;
            shift_b2_q      <= 4'd0;
            w_addr_q        <= 8'd0;
            w_xor_q         <= 32'd0;
            w_row_oh_q      <= 16'd0;
            w_grp_lo_q      <= 4'd0;
            w_grp_hi_q      <= 4'd0;
            w_grp_bias_q    <= 1'b0;
            w_wr_data_s1_q  <= 32'd0;
            w_wr_data_q     <= 32'd0;
            wlo_we_q        <= 64'd0;
            whi_we_q        <= 64'd0;
            bias_we_q       <= 8'd0;
            for (i = 0; i < 16; i = i + 1) begin
                epi0a_q[i]    <= 24'sd0;
                epi0_sh_q[i]  <= 24'sd0;
                epi1_sum_q[i] <= 25'sd0;
            end
            cycle_cnt_q     <= 32'd0;
            beats_in_q      <= 32'd0;
            beats_out_q     <= 32'd0;
            xor_csum_q      <= 32'd0;
            hi_pend_q       <= 1'b0;
            hi_vec_q        <= 128'd0;
            hi_lst_q        <= 1'b0;
            cur_vld_q       <= 1'b0;
            cur_lst_q       <= 1'b0;
            cur_half_q      <= 1'b0;
            cur_vec_q       <= 128'd0;
            act_b0_q        <= 128'd0;
            act_b1_q        <= 128'd0;
            act_b2_q        <= 128'd0;
            pipe_vld_q      <= 19'd0;
            pipe_last_q     <= 19'd0;
            pipe_half_q     <= 19'd0;
            epi0a_vld_q     <= 1'b0;
            epi0a_last_q    <= 1'b0;
            epi0a_half_q    <= 1'b0;
            epi0_vld_q      <= 1'b0;
            epi0_last_q     <= 1'b0;
            epi0_half_q     <= 1'b0;
            epi1_vld_q      <= 1'b0;
            epi1_last_q     <= 1'b0;
            epi1_half_q     <= 1'b0;
            pack_lo_q       <= 128'd0;
            out_fifo_d0_q   <= 256'd0;
            out_fifo_d1_q   <= 256'd0;
            out_fifo_d2_q   <= 256'd0;
            out_fifo_d3_q   <= 256'd0;
            out_fifo_last_q <= 4'd0;
            out_rd_ptr_q    <= 2'd0;
            out_wr_ptr_q    <= 2'd0;
            out_cnt_q       <= 3'd0;
            pipe_en_q       <= 1'b0;
            pipe_en_skew_q  <= 1'b0;
            pipe_en_col_q   <= 16'd0;
        end else begin
            // Registered lockstep pipeline enables & fanout-isolated control replicas
            pipe_en_q      <= pipe_en_next;
            pipe_en_skew_q <= pipe_en_next;
            pipe_en_col_q  <= {16{pipe_en_next}};
            bank_sel_col_q <= {16{bank_sel_q}};
            shift_b0_q     <= shift_q;
            shift_b1_q     <= shift_q;
            shift_b2_q     <= shift_q;

            // 2-stage registered CSR handshake
            csr_req_s1_q <= i_csr_req;
            csr_we_s1_q  <= i_csr_req && i_csr_we;
            csr_waddr_q  <= i_csr_addr[7:2];
            csr_wdata_q  <= i_csr_wdata;
            csr_rmux_q   <= rmux_comb;
            o_csr_ack    <= csr_req_s1_q;
            o_csr_rdata  <= csr_rmux_q;

            clr_stats_q  <= 1'b0;
            clr_done_q   <= 1'b0;
            w_grp_lo_q   <= 4'd0;
            w_grp_hi_q   <= 4'd0;
            w_grp_bias_q <= 1'b0;

            // Stage B of 2D zero-CARRY4 weight-write pre-decoder (1 LUT2/bit)
            w_wr_data_q <= w_wr_data_s1_q;
            for (wg = 0; wg < 4; wg = wg + 1) begin
                for (wk = 0; wk < 16; wk = wk + 1) begin
                    wlo_we_q[16*wg + wk] <= w_grp_lo_q[wg] && w_row_oh_q[wk];
                    whi_we_q[16*wg + wk] <= w_grp_hi_q[wg] && w_row_oh_q[wk];
                end
            end
            for (wp = 0; wp < 8; wp = wp + 1)
                bias_we_q[wp] <= w_grp_bias_q && w_row_oh_q[wp];

            if (csr_req_s1_q && csr_we_s1_q) begin
                case (csr_waddr_q)
                    6'h06: begin // 0x018 CTRL
                        stream_en_q <= csr_wdata_q[0];
                        if (csr_wdata_q[1]) clr_stats_q <= 1'b1;
                        if (csr_wdata_q[2]) clr_done_q  <= 1'b1;
                    end
                    6'h09: scratch_q <= csr_wdata_q; // 0x024 SCRATCH
                    6'h0C: begin // 0x030 MXU_CFG
                        shift_q    <= csr_wdata_q[3:0];
                        sat_en_q   <= csr_wdata_q[4];
                        bank_sel_q <= csr_wdata_q[5];
                        out_i8_q   <= csr_wdata_q[6];
                    end
                    6'h10: w_addr_q <= csr_wdata_q[7:0]; // 0x040 W_ADDR
                    6'h11: begin // 0x044 W_DATA (stage-A 2D pre-decode + immediate W_XOR)
                        w_row_oh_q     <= row_oh_comb;
                        w_grp_lo_q     <= (!w_addr_q[7] && !w_addr_q[6]) ? grp_oh_comb : 4'd0;
                        w_grp_hi_q     <= (!w_addr_q[7] &&  w_addr_q[6]) ? grp_oh_comb : 4'd0;
                        w_grp_bias_q   <= (w_addr_q[7] && (w_addr_q[6:3] == 4'b0000));
                        w_wr_data_s1_q <= csr_wdata_q;
                        w_xor_q        <= w_xor_q ^ csr_wdata_q;
                        w_addr_q       <= w_addr_q + 8'd1;
                    end
                    6'h12: w_xor_q <= 32'd0; // 0x048 W_XOR write clears
                    default: ;
                endcase
            end

            // Stats & done tracking
            if (clr_done_q)
                done_sticky_q <= 1'b0;
            else if (out_fire && out_head_last)
                done_sticky_q <= 1'b1;

            if (clr_stats_q) begin
                cycle_cnt_q <= 32'd0;
                beats_in_q  <= 32'd0;
                beats_out_q <= 32'd0;
                xor_csum_q  <= 32'd0;
                w_xor_q     <= 32'd0;
            end else begin
                if (busy_w)
                    cycle_cnt_q <= cycle_cnt_q + 32'd1;
                if (in_fire)
                    beats_in_q <= beats_in_q + 32'd1;
                if (out_fire) begin
                    beats_out_q <= beats_out_q + 32'd1;
                    xor_csum_q  <= xor_csum_q ^ out_xor_fold;
                end
            end

            // 4-entry discrete-FF output ring buffer
            if (out_push) begin
                case (out_wr_ptr_q)
                    2'd0: out_fifo_d0_q <= out_push_data;
                    2'd1: out_fifo_d1_q <= out_push_data;
                    2'd2: out_fifo_d2_q <= out_push_data;
                    default: out_fifo_d3_q <= out_push_data;
                endcase
                out_fifo_last_q[out_wr_ptr_q] <= epi1_last_q;
                out_wr_ptr_q                  <= out_wr_ptr_q + 2'd1;
            end
            if (out_fire)
                out_rd_ptr_q <= out_rd_ptr_q + 2'd1;
            case ({out_push, out_fire})
                2'b10: out_cnt_q <= out_cnt_q + 3'd1;
                2'b01: out_cnt_q <= out_cnt_q - 3'd1;
                default: ;
            endcase

            // 3-band activation fanout buffer (matches skew chains' pipe_en_skew_q)
            if (pipe_en_skew_q) begin
                act_b0_q <= pe_act_bus;
                act_b1_q <= pe_act_bus;
                act_b2_q <= pe_act_bus;
            end

            // Lockstep systolic pipeline advance
            if (pipe_en_q) begin
                // Stage -1: zero-bubble input beat -> 16xINT8 vector register
                if (!out_i8_q) begin
                    hi_pend_q <= 1'b0;
                    if (in_fire) begin
                        cur_vec_q  <= i_s_axis_data[127:0];
                        cur_vld_q  <= 1'b1;
                        cur_lst_q  <= i_s_axis_last;
                        cur_half_q <= 1'b0;
                    end else begin
                        cur_vld_q  <= 1'b0;
                        cur_lst_q  <= 1'b0;
                        cur_half_q <= 1'b0;
                    end
                end else if (hi_pend_q) begin
                    cur_vec_q  <= hi_vec_q;
                    cur_vld_q  <= 1'b1;
                    cur_lst_q  <= hi_lst_q;
                    cur_half_q <= 1'b1;
                    hi_pend_q  <= 1'b0;
                end else if (in_fire) begin
                    cur_vec_q  <= i_s_axis_data[127:0];
                    cur_vld_q  <= 1'b1;
                    cur_lst_q  <= 1'b0;
                    cur_half_q <= 1'b0;
                    hi_pend_q  <= 1'b1;
                    hi_vec_q   <= i_s_axis_data[255:128];
                    hi_lst_q   <= i_s_axis_last;
                end else begin
                    cur_vld_q  <= 1'b0;
                    cur_lst_q  <= 1'b0;
                    cur_half_q <= 1'b0;
                end

                // Valid/last/half tracking (19 stages: cur_vec_q -> act_b*_q -> PE[15].PREG)
                pipe_vld_q  <= {pipe_vld_q[17:0], cur_vld_q};
                pipe_last_q <= {pipe_last_q[17:0], cur_lst_q};
                pipe_half_q <= {pipe_half_q[17:0], cur_half_q};

                // Post-PE epilogue stage 0a: 1-LUT6 coarse shift (0/4/8/12)
                epi0a_vld_q  <= pipe_vld_q[18];
                epi0a_last_q <= pipe_last_q[18];
                epi0a_half_q <= pipe_half_q[18];
                if (pipe_vld_q[18]) begin
                    for (i = 0; i < 6; i = i + 1)
                        epi0a_q[i] <= rshift4_24(col_dot[i], shift_b0_q[3:2]);
                    for (i = 6; i < 12; i = i + 1)
                        epi0a_q[i] <= rshift4_24(col_dot[i], shift_b1_q[3:2]);
                    for (i = 12; i < 16; i = i + 1)
                        epi0a_q[i] <= rshift4_24(col_dot[i], shift_b2_q[3:2]);
                end

                // Post-PE epilogue stage 0b: 1-LUT6 fine shift (0/1/2/3)
                epi0_vld_q  <= epi0a_vld_q;
                epi0_last_q <= epi0a_last_q;
                epi0_half_q <= epi0a_half_q;
                if (epi0a_vld_q) begin
                    for (i = 0; i < 6; i = i + 1)
                        epi0_sh_q[i] <= rshift1_24(epi0a_q[i], shift_b0_q[1:0]);
                    for (i = 6; i < 12; i = i + 1)
                        epi0_sh_q[i] <= rshift1_24(epi0a_q[i], shift_b1_q[1:0]);
                    for (i = 12; i < 16; i = i + 1)
                        epi0_sh_q[i] <= rshift1_24(epi0a_q[i], shift_b2_q[1:0]);
                end

                // Post-PE epilogue stage 1: registered 25-bit bias addition
                epi1_vld_q  <= epi0_vld_q;
                epi1_last_q <= epi0_last_q;
                epi1_half_q <= epi0_half_q;
                if (epi0_vld_q) begin
                    for (i = 0; i < 16; i = i + 1)
                        epi1_sum_q[i] <= $signed({epi0_sh_q[i][23], epi0_sh_q[i]})
                                       + $signed({{9{bias_q[i][15]}}, bias_q[i]});
                end

                // INT8 lower-half pack register (upper half pushed via out_push)
                if (epi1_vld_q && out_i8_q && !epi1_half_q)
                    pack_lo_q <= epi2_i8_half;
            end
        end
    end
endmodule

`default_nettype wire
