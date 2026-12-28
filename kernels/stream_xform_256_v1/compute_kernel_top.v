`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Plane 3 AXIS-256 Streaming Transform Kernel (16 x int16 DSP48E1 @ 200 MHz)
// Computes per-lane affine transform: out[i] = ((in[i] * SCALE) >>> SHIFT) + BIAS
// (or raw passthrough when SHIFT_CFG[4] == 1), achieving 6.4 GB/s line rate (>> 3.55 GB/s PCIe Gen2 x8).
//
// CSR Map (local 0x000..0x7FC -> BAR0 0x800..0xFFC):
//   0x000 MAGIC         RO  "SOCK" (0x534F_434B)
//   0x004 ABI_VER       RO  0x0001_0000
//   0x008 VENDOR_ID     RO  0x4F50_454E ("OPEN")
//   0x00C KERNEL_ID     RO  0x0003_0100
//   0x010 CAP_FLAGS     RO  SOCK_CAP_AXIS256 | SOCK_CAP_DSP48
//   0x014 CLK_KHZ       RO  200_000
//   0x018 CTRL          RW  [0]=STREAM_EN (rst=1), [1]=CLR_STATS (W1P), [2]=CLR_DONE (W1P)
//   0x01C STATUS        RO  {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w}
//   0x020 CYCLE_CNT     RO  active processing cycles (cleared by CLR_STATS)
//   0x024 SCRATCH       RW  rst=0x5354_524D ("STRM")
//   0x040 SCALE         RW  signed 16-bit multiplier (rst=1)
//   0x044 BIAS          RW  signed 16-bit offset (rst=0)
//   0x048 SHIFT_CFG     RW  [3:0]=arith right shift (rst=0), [4]=bypass_raw (rst=0)
//   0x04C BEATS_IN      RO  accepted input 256-bit beats (cleared by CLR_STATS)
//   0x050 BEATS_OUT     RO  handshaken output 256-bit beats (cleared by CLR_STATS)
//   0x054 PKTS_OUT      RO  handshaken output tlast packets (cleared by CLR_STATS)
//   0x058 XOR_CHECKSUM  RO  running 32-bit folded XOR across 8x32b lanes of output beats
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

    localparam [31:0] VENDOR_ID = 32'h4F50_454E; // "OPEN"
    localparam [31:0] KERNEL_ID = 32'h0003_0100;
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

    // Control & config registers
    reg        stream_en_q   = 1'b1;
    reg        done_sticky_q = 1'b0;
    reg [31:0] scratch_q     = 32'h5354_524D;
    reg signed [15:0] scale_q = 16'sd1;
    reg signed [15:0] bias_q  = 16'sd0;
    reg [3:0]  shift_q       = 4'd0;
    reg        bypass_raw_q  = 1'b0;

    // Telemetry counters
    reg [31:0] cycle_cnt_q = 32'd0;
    reg [31:0] beats_in_q  = 32'd0;
    reg [31:0] beats_out_q = 32'd0;
    reg [31:0] pkts_out_q  = 32'd0;
    reg [31:0] xor_csum_q  = 32'd0;

    // 0-bubble 1-beat input skid buffer: keeps o_s_axis_ready purely registered (cuts i_m_axis_ready -> o_s_axis_ready combo chain)
    reg         in_skid_valid_q = 1'b0;
    reg         s_axis_ready_q  = 1'b0;
    reg [255:0] in_skid_data_q  = 256'd0;
    reg [31:0]  in_skid_keep_q  = 32'd0;
    reg         in_skid_last_q  = 1'b0;

    // 3-stage pipelined 16 x int16 DSP48E1 datapath (mul -> shift -> add/bypass for >250 MHz @ clk200_0)
    reg         s1_valid_q = 1'b0;
    reg [31:0]  s1_keep_q  = 32'd0;
    reg         s1_last_q  = 1'b0;
    reg [255:0] s1_raw_q   = 256'd0;
    (* use_dsp = "yes" *) reg signed [31:0] s1_prod_q [0:15];

    reg         s2_valid_q   = 1'b0;
    reg [31:0]  s2_keep_q    = 32'd0;
    reg         s2_last_q    = 1'b0;
    reg [255:0] s2_raw_q     = 256'd0;
    reg [255:0] s2_shifted_q = 256'd0;

    reg         out_valid_q = 1'b0;
    reg [31:0]  out_keep_q  = 32'd0;
    reg         out_last_q  = 1'b0;
    reg [255:0] out_data_q  = 256'd0;

    // 2-stage registered CSR readback pipeline (keeps clk200_0 well above 250 MHz)
    reg         csr_req_d1_q   = 1'b0;
    reg         csr_addr_hi_q  = 1'b0;
    reg         clr_stats_q    = 1'b0;
    reg         clr_done_q       = 1'b0;
    reg         csr_wr_scratch_q = 1'b0;
    reg         csr_wr_scale_q   = 1'b0;
    reg         csr_wr_bias_q    = 1'b0;
    reg         csr_wr_shift_q   = 1'b0;
    reg [31:0]  csr_wdata_d1_q   = 32'd0;
    reg [31:0]  csr_rdata_lo_q = 32'd0;
    reg [31:0]  csr_rdata_hi_q = 32'd0;

    wire pipe_adv         = !out_valid_q || i_m_axis_ready;
    assign o_s_axis_ready = s_axis_ready_q;
    wire in_fire          = i_s_axis_valid && o_s_axis_ready;
    wire out_fire         = out_valid_q && i_m_axis_ready;
    wire busy_w           = in_skid_valid_q || s1_valid_q || s2_valid_q || out_valid_q;

    wire         s1_src_valid = in_skid_valid_q ? 1'b1           : in_fire;
    wire [255:0] s1_src_data  = in_skid_valid_q ? in_skid_data_q : i_s_axis_data;
    wire [31:0]  s1_src_keep  = in_skid_valid_q ? in_skid_keep_q : i_s_axis_keep;
    wire         s1_src_last  = in_skid_valid_q ? in_skid_last_q : i_s_axis_last;

    assign o_m_axis_valid = out_valid_q;
    assign o_m_axis_data  = out_data_q;
    assign o_m_axis_keep  = out_keep_q;
    assign o_m_axis_last  = out_last_q;

    wire [31:0] out_xor_fold = out_data_q[31:0]    ^ out_data_q[63:32]
                             ^ out_data_q[95:64]   ^ out_data_q[127:96]
                             ^ out_data_q[159:128] ^ out_data_q[191:160]
                             ^ out_data_q[223:192] ^ out_data_q[255:224];

    reg [31:0] csr_rdata_lo_mux;
    reg [31:0] csr_rdata_hi_mux;
    always @* begin
        case (i_csr_addr[5:0])
            6'h00:   csr_rdata_lo_mux = SOCK_MAGIC;
            6'h04:   csr_rdata_lo_mux = SOCK_ABI_VER;
            6'h08:   csr_rdata_lo_mux = VENDOR_ID;
            6'h0C:   csr_rdata_lo_mux = KERNEL_ID;
            6'h10:   csr_rdata_lo_mux = CAP_FLAGS;
            6'h14:   csr_rdata_lo_mux = CLK_KHZ;
            6'h18:   csr_rdata_lo_mux = {31'd0, stream_en_q};
            6'h1C:   csr_rdata_lo_mux = {28'd0, stream_en_q, 1'b0, done_sticky_q, busy_w};
            6'h20:   csr_rdata_lo_mux = cycle_cnt_q;
            6'h24:   csr_rdata_lo_mux = scratch_q;
            default: csr_rdata_lo_mux = 32'd0;
        endcase
        case (i_csr_addr[5:0])
            6'h00:   csr_rdata_hi_mux = {{16{scale_q[15]}}, scale_q};
            6'h04:   csr_rdata_hi_mux = {{16{bias_q[15]}}, bias_q};
            6'h08:   csr_rdata_hi_mux = {27'd0, bypass_raw_q, shift_q};
            6'h0C:   csr_rdata_hi_mux = beats_in_q;
            6'h10:   csr_rdata_hi_mux = beats_out_q;
            6'h14:   csr_rdata_hi_mux = pkts_out_q;
            6'h18:   csr_rdata_hi_mux = xor_csum_q;
            default: csr_rdata_hi_mux = 32'd0;
        endcase
    end

    integer l;
    reg signed [31:0] shifted_tmp;

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack      <= 1'b0;
            o_csr_rdata    <= 32'd0;
            csr_req_d1_q   <= 1'b0;
            csr_addr_hi_q  <= 1'b0;
            clr_stats_q    <= 1'b0;
            clr_done_q       <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_scale_q   <= 1'b0;
            csr_wr_bias_q    <= 1'b0;
            csr_wr_shift_q   <= 1'b0;
            csr_rdata_lo_q <= 32'd0;
            csr_rdata_hi_q <= 32'd0;
            stream_en_q    <= 1'b1;
            done_sticky_q  <= 1'b0;
            scratch_q      <= 32'h5354_524D;
            scale_q        <= 16'sd1;
            bias_q         <= 16'sd0;
            shift_q        <= 4'd0;
            bypass_raw_q   <= 1'b0;
            cycle_cnt_q    <= 32'd0;
            beats_in_q     <= 32'd0;
            beats_out_q    <= 32'd0;
            pkts_out_q     <= 32'd0;
            xor_csum_q     <= 32'd0;
            in_skid_valid_q <= 1'b0;
            s_axis_ready_q  <= 1'b0;
            in_skid_keep_q  <= 32'd0;
            in_skid_last_q  <= 1'b0;
            s1_valid_q     <= 1'b0;
            s1_keep_q      <= 32'd0;
            s1_last_q      <= 1'b0;
            s2_valid_q     <= 1'b0;
            s2_keep_q      <= 32'd0;
            s2_last_q      <= 1'b0;
            out_valid_q    <= 1'b0;
            out_keep_q     <= 32'd0;
            out_last_q     <= 1'b0;
        end else begin
            // 2-stage registered CSR handshake (registers W1P clear strobes to cut 160-FF SR cone)
            csr_req_d1_q <= i_csr_req;
            o_csr_ack    <= csr_req_d1_q;
            clr_stats_q      <= 1'b0;
            clr_done_q       <= 1'b0;
            csr_wr_scratch_q <= 1'b0;
            csr_wr_scale_q   <= 1'b0;
            csr_wr_bias_q    <= 1'b0;
            csr_wr_shift_q   <= 1'b0;
            if (i_csr_req) begin
                csr_addr_hi_q  <= i_csr_addr[6] && (i_csr_addr[10:7] == 4'd0);
                csr_rdata_lo_q <= (i_csr_addr[10:6] == 5'd0) ? csr_rdata_lo_mux : 32'd0;
                csr_rdata_hi_q <= csr_rdata_hi_mux;
                if (i_csr_we) begin
                    csr_wdata_d1_q <= i_csr_wdata;
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            stream_en_q <= i_csr_wdata[0];
                            clr_stats_q <= i_csr_wdata[1];
                            clr_done_q  <= i_csr_wdata[2];
                        end
                        SOCK_REG_SCRATCH: csr_wr_scratch_q <= 1'b1;
                        11'h040:          csr_wr_scale_q   <= 1'b1;
                        11'h044:          csr_wr_bias_q    <= 1'b1;
                        11'h048:          csr_wr_shift_q   <= 1'b1;
                        default: ;
                    endcase
                end
            end
            if (csr_req_d1_q)
                o_csr_rdata <= csr_addr_hi_q ? csr_rdata_hi_q : csr_rdata_lo_q;
            if (csr_wr_scratch_q) scratch_q <= csr_wdata_d1_q;
            if (csr_wr_scale_q)   scale_q   <= $signed(csr_wdata_d1_q[15:0]);
            if (csr_wr_bias_q)    bias_q    <= $signed(csr_wdata_d1_q[15:0]);
            if (csr_wr_shift_q) begin
                shift_q      <= csr_wdata_d1_q[3:0];
                bypass_raw_q <= csr_wdata_d1_q[4];
            end

            // Stats & done management
            if (clr_done_q)
                done_sticky_q <= 1'b0;
            else if (out_fire && out_last_q)
                done_sticky_q <= 1'b1;

            if (clr_stats_q) begin
                cycle_cnt_q <= 32'd0;
                beats_in_q  <= 32'd0;
                beats_out_q <= 32'd0;
                pkts_out_q  <= 32'd0;
                xor_csum_q  <= 32'd0;
            end else begin
                if (busy_w || in_fire)
                    cycle_cnt_q <= cycle_cnt_q + 32'd1;
                if (in_fire)
                    beats_in_q <= beats_in_q + 32'd1;
                if (out_fire) begin
                    beats_out_q <= beats_out_q + 32'd1;
                    xor_csum_q  <= xor_csum_q ^ out_xor_fold;
                    if (out_last_q)
                        pkts_out_q <= pkts_out_q + 32'd1;
                end
            end

            // Input skid buffer + pipeline control advancement (s_axis_ready_q preserves !(ready && skid_valid))
            if (pipe_adv) begin
                if (in_skid_valid_q)
                    in_skid_valid_q <= 1'b0;
                s_axis_ready_q <= stream_en_q;
                s1_valid_q     <= s1_src_valid;
                s1_keep_q      <= s1_src_keep;
                s1_last_q      <= s1_src_last;
                s2_valid_q     <= s1_valid_q;
                s2_keep_q      <= s1_keep_q;
                s2_last_q      <= s1_last_q;
                out_valid_q    <= s2_valid_q;
                out_keep_q     <= s2_keep_q;
                out_last_q     <= s2_last_q;
            end else if (in_fire) begin
                in_skid_valid_q <= 1'b1;
                s_axis_ready_q  <= 1'b0;
                in_skid_keep_q  <= i_s_axis_keep;
                in_skid_last_q  <= i_s_axis_last;
            end else begin
                s_axis_ready_q  <= stream_en_q && !in_skid_valid_q;
            end
        end
    end

    // Reset-less wide DSP48E1 datapath registers for clean timing & packing
    always @(posedge clk) begin
        if (!pipe_adv && in_fire)
            in_skid_data_q <= i_s_axis_data;
        if (pipe_adv) begin
            s1_raw_q <= s1_src_data;
            s2_raw_q <= s1_raw_q;
            for (l = 0; l < 16; l = l + 1) begin
                s1_prod_q[l] <= $signed(s1_src_data[16*l +: 16]) * $signed(scale_q);
                shifted_tmp = s1_prod_q[l] >>> shift_q;
                s2_shifted_q[16*l +: 16] <= shifted_tmp[15:0];
                out_data_q[16*l +: 16] <= bypass_raw_q ? s2_raw_q[16*l +: 16] : (s2_shifted_q[16*l +: 16] + bias_q);
            end
        end
    end
endmodule

`default_nettype wire
