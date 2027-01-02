`default_nettype none
`timescale 1ps / 1ps

// Pure-Block-RAM Gray-Coded Dual-Clock 256-bit x 256 Async FIFO (4 x RAMB36E1 SDP, 8 KiB = 128 bursts).
// Zero RAM32M inference; 0-cycle-lag conservative wr_room / rd_avail counters; 2-stage FWFT skid pipeline
// isolating BRAM Tcko with zero combinational LUTs before dout_q for clean >180 MHz timing closure.
module dma_async_fifo_256x256 (
    input  wire         wr_clk,
    input  wire         wr_rst_n,
    input  wire         i_wr_en,
    input  wire [255:0] i_wr_data,
    output wire         o_full,
    output wire         o_wr_room_ge16,
    output wire         o_wr_room_ge64,

    input  wire         rd_clk,
    input  wire         rd_rst_n,
    input  wire         i_rd_en,
    output wire         o_rd_valid,
    output wire         o_rd_ge2,
    output wire         o_rd_ge4,
    output wire         o_rd_ge8,
    output wire [255:0] o_rd_data
);
    // Write clock domain
    reg [8:0] wptr_bin_q      = 9'd0;
    reg [8:0] wptr_gray_q     = 9'd0;
    reg [8:0] wptr_bin_p1_q   = 9'd1;
    reg [8:0] wptr_gray_p1_q  = 9'd1;
    reg [8:0] rptr_bin_q      = 9'd0;
    reg [8:0] rptr_gray_q     = 9'd0;
    reg [8:0] rptr_bin_p1_q   = 9'd1;
    reg [8:0] rptr_gray_p1_q  = 9'd1;
    (* ASYNC_REG = "TRUE" *) reg [8:0] rptr_gray_w1 = 9'd0;
    (* ASYNC_REG = "TRUE" *) reg [8:0] rptr_gray_w2 = 9'd0;
    reg [5:0] rbin_w_hi_s1_q  = 6'd0; // bits [8:3]
    reg [2:0] rgray_w_lo_s1_q = 3'd0; // bits [2:0]
    reg [8:0] rptr_bin_w_q    = 9'd0;
    reg       full_q          = 1'b1;
    reg       wr_room_ge16_q  = 1'b0;
    reg       wr_room_ge64_q  = 1'b0;

    wire [8:0] wptr_bin_p2   = wptr_bin_p1_q + 9'd1;
    wire       wr_fire       = i_wr_en && !full_q;
    wire [8:0] wptr_bin_next = wr_fire ? wptr_bin_p1_q : wptr_bin_q;
    wire [8:0] wr_used_next  = wptr_bin_next - rptr_bin_w_q;
    (* keep = "true", KEEP = "TRUE" *) wire rg_hi3  = rptr_gray_w2[8] ^ rptr_gray_w2[7] ^ rptr_gray_w2[6];
    (* keep = "true", KEEP = "TRUE" *) wire rg_mid3 = rptr_gray_w2[5] ^ rptr_gray_w2[4] ^ rptr_gray_w2[3];

    assign o_full         = full_q;
    assign o_wr_room_ge16 = wr_room_ge16_q;
    assign o_wr_room_ge64 = wr_room_ge64_q;

    always @(posedge wr_clk) begin
        if (!wr_rst_n) begin
            wptr_bin_q      <= 9'd0;
            wptr_gray_q     <= 9'd0;
            wptr_bin_p1_q   <= 9'd1;
            wptr_gray_p1_q  <= 9'd1;
            rptr_gray_w1    <= 9'd0;
            rptr_gray_w2    <= 9'd0;
            rbin_w_hi_s1_q  <= 6'd0;
            rgray_w_lo_s1_q <= 3'd0;
            rptr_bin_w_q    <= 9'd0;
            full_q          <= 1'b1;
            wr_room_ge16_q  <= 1'b0;
            wr_room_ge64_q  <= 1'b0;
        end else begin
            rptr_gray_w1    <= rptr_gray_q;
            rptr_gray_w2    <= rptr_gray_w1;

            rbin_w_hi_s1_q[5] <= rptr_gray_w2[8];
            rbin_w_hi_s1_q[4] <= rptr_gray_w2[8] ^ rptr_gray_w2[7];
            rbin_w_hi_s1_q[3] <= rg_hi3;
            rbin_w_hi_s1_q[2] <= rg_hi3 ^ rptr_gray_w2[5];
            rbin_w_hi_s1_q[1] <= rg_hi3 ^ rptr_gray_w2[5] ^ rptr_gray_w2[4];
            rbin_w_hi_s1_q[0] <= rg_hi3 ^ rg_mid3;
            rgray_w_lo_s1_q   <= rptr_gray_w2[2:0];

            rptr_bin_w_q[8:3] <= rbin_w_hi_s1_q;
            rptr_bin_w_q[2]   <= rbin_w_hi_s1_q[0] ^ rgray_w_lo_s1_q[2];
            rptr_bin_w_q[1]   <= rbin_w_hi_s1_q[0] ^ (^rgray_w_lo_s1_q[2:1]);
            rptr_bin_w_q[0]   <= rbin_w_hi_s1_q[0] ^ (^rgray_w_lo_s1_q[2:0]);

            full_q         <= (wr_used_next >= 9'd248);
            wr_room_ge16_q <= (wr_used_next <= 9'd204); // >= 52 entries free (covers 2 x 512B slots + CDC lag)
            wr_room_ge64_q <= (wr_used_next <= 9'd180); // >= 76 entries free (38 bursts >> 16 in-flight)

            if (wr_fire) begin
                wptr_bin_q     <= wptr_bin_p1_q;
                wptr_gray_q    <= wptr_gray_p1_q;
                wptr_bin_p1_q  <= wptr_bin_p2;
                wptr_gray_p1_q <= wptr_bin_p2 ^ (wptr_bin_p2 >> 1);
            end
        end
    end

    // Read clock domain
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r1 = 9'd0;
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r2 = 9'd0;
    reg [5:0]   wbin_r_hi_s1_q  = 6'd0;
    reg [2:0]   wgray_r_lo_s1_q = 3'd0;
    reg [8:0]   wptr_bin_r_q    = 9'd0;
    reg [8:0]   cons_bin_q      = 9'd0;
    reg         s0_valid_q      = 1'b0;
    reg         s1_valid_q      = 1'b0;
    reg         skid_valid_q    = 1'b0;
    reg         s1_ready_q      = 1'b1;
    reg         out_valid_q     = 1'b0;
    reg         rd_ge2_q        = 1'b0;
    reg         rd_ge4_q        = 1'b0;
    reg         rd_ge8_q        = 1'b0;
    reg [255:0] skid_data_q     = 256'd0;
    reg [255:0] out_data_q      = 256'd0;

    wire [8:0] rptr_bin_p2 = rptr_bin_p1_q + 9'd1;
    (* keep = "true", KEEP = "TRUE" *) wire wg_hi3  = wptr_gray_r2[8] ^ wptr_gray_r2[7] ^ wptr_gray_r2[6];
    (* keep = "true", KEEP = "TRUE" *) wire wg_mid3 = wptr_gray_r2[5] ^ wptr_gray_r2[4] ^ wptr_gray_r2[3];
    (* keep = "true", KEEP = "TRUE" *) wire eq_lo   = (rptr_gray_q[2:0] == wptr_gray_r2[2:0]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_mid  = (rptr_gray_q[5:3] == wptr_gray_r2[5:3]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_hi   = (rptr_gray_q[8:6] == wptr_gray_r2[8:6]);
    wire       s0_ready    = !s1_valid_q || s1_ready_q;
    wire       s0_load     = !(eq_lo && eq_mid && eq_hi) && (!s0_valid_q || !s1_valid_q || s1_ready_q);
    wire       s0_fire     = s0_valid_q && s0_ready;
    wire       s1_fire     = s1_valid_q && s1_ready_q;

    wire       rd_consume    = out_valid_q && i_rd_en;
    wire [8:0] cons_bin_next = rd_consume ? (cons_bin_q + 9'd1) : cons_bin_q;
    wire [8:0] rd_avail_next = wptr_bin_r_q - cons_bin_next;
    wire       next_out_vld  = skid_valid_q ? 1'b1
                             : (out_valid_q && !i_rd_en) ? 1'b1
                             : s1_fire;

    always @(posedge rd_clk) begin
        if (!rd_rst_n) begin
            rptr_bin_q      <= 9'd0;
            rptr_gray_q     <= 9'd0;
            rptr_bin_p1_q   <= 9'd1;
            rptr_gray_p1_q  <= 9'd1;
            wptr_gray_r1    <= 9'd0;
            wptr_gray_r2    <= 9'd0;
            wbin_r_hi_s1_q  <= 6'd0;
            wgray_r_lo_s1_q <= 3'd0;
            wptr_bin_r_q    <= 9'd0;
            cons_bin_q      <= 9'd0;
            s0_valid_q      <= 1'b0;
            s1_valid_q      <= 1'b0;
            skid_valid_q    <= 1'b0;
            s1_ready_q      <= 1'b1;
            out_valid_q     <= 1'b0;
            rd_ge2_q        <= 1'b0;
            rd_ge4_q        <= 1'b0;
            rd_ge8_q        <= 1'b0;
        end else begin
            wptr_gray_r1    <= wptr_gray_q;
            wptr_gray_r2    <= wptr_gray_r1;

            wbin_r_hi_s1_q[5] <= wptr_gray_r2[8];
            wbin_r_hi_s1_q[4] <= wptr_gray_r2[8] ^ wptr_gray_r2[7];
            wbin_r_hi_s1_q[3] <= wg_hi3;
            wbin_r_hi_s1_q[2] <= wg_hi3 ^ wptr_gray_r2[5];
            wbin_r_hi_s1_q[1] <= wg_hi3 ^ wptr_gray_r2[5] ^ wptr_gray_r2[4];
            wbin_r_hi_s1_q[0] <= wg_hi3 ^ wg_mid3;
            wgray_r_lo_s1_q   <= wptr_gray_r2[2:0];

            wptr_bin_r_q[8:3] <= wbin_r_hi_s1_q;
            wptr_bin_r_q[2]   <= wbin_r_hi_s1_q[0] ^ wgray_r_lo_s1_q[2];
            wptr_bin_r_q[1]   <= wbin_r_hi_s1_q[0] ^ (^wgray_r_lo_s1_q[2:1]);
            wptr_bin_r_q[0]   <= wbin_r_hi_s1_q[0] ^ (^wgray_r_lo_s1_q[2:0]);

            cons_bin_q <= cons_bin_next;
            rd_ge2_q   <= next_out_vld && (|rd_avail_next[8:1]);
            rd_ge4_q   <= next_out_vld && (|rd_avail_next[8:2]);
            rd_ge8_q   <= next_out_vld && (|rd_avail_next[8:3]);

            if (s0_load) begin
                rptr_bin_q     <= rptr_bin_p1_q;
                rptr_gray_q    <= rptr_gray_p1_q;
                rptr_bin_p1_q  <= rptr_bin_p2;
                rptr_gray_p1_q <= rptr_bin_p2 ^ (rptr_bin_p2 >> 1);
                s0_valid_q     <= 1'b1;
            end else if (s0_ready) begin
                s0_valid_q     <= 1'b0;
            end

            if (s0_fire) begin
                s1_valid_q     <= 1'b1;
            end else if (s1_ready_q) begin
                s1_valid_q     <= 1'b0;
            end

            if (skid_valid_q) begin
                if (i_rd_en) begin
                    skid_valid_q <= 1'b0;
                    s1_ready_q   <= 1'b1;
                end
            end else if (out_valid_q && !i_rd_en) begin
                if (s1_fire) begin
                    skid_valid_q <= 1'b1;
                    s1_ready_q   <= 1'b0;
                end
            end else begin
                out_valid_q <= s1_fire;
            end
        end
    end

    wire [255:0] dout256_w;
    always @(posedge rd_clk) begin
        if (!skid_valid_q)
            skid_data_q <= dout256_w;
        if (skid_valid_q) begin
            if (i_rd_en)
                out_data_q <= skid_data_q;
        end else if (s1_fire && (!out_valid_q || i_rd_en)) begin
            out_data_q <= dout256_w;
        end
    end

    assign o_rd_valid = out_valid_q;
    assign o_rd_ge2   = rd_ge2_q;
    assign o_rd_ge4   = rd_ge4_q;
    assign o_rd_ge8   = rd_ge8_q;
    assign o_rd_data  = out_data_q;

    genvar gs;
    generate
        for (gs = 0; gs < 4; gs = gs + 1) begin : g_slice
            (* ram_style = "block" *) reg [63:0] mem [0:255];
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] b_wptr_q = 8'd0;
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] b_rptr_q = 8'd0;
            reg [63:0] dout_q;

            always @(posedge wr_clk) begin
                if (!wr_rst_n)
                    b_wptr_q <= 8'd0;
                else if (wr_fire)
                    b_wptr_q <= b_wptr_q + 8'd1;
            end

            always @(posedge wr_clk) begin
                if (wr_fire)
                    mem[b_wptr_q] <= i_wr_data[64*gs +: 64];
            end

            always @(posedge rd_clk) begin
                if (!rd_rst_n)
                    b_rptr_q <= 8'd0;
                else if (s0_load)
                    b_rptr_q <= b_rptr_q + 8'd1;
            end

            always @(posedge rd_clk) begin
                if (s0_load)
                    dout_q <= mem[b_rptr_q];
            end

            (* keep = "true", KEEP = "TRUE" *) wire [63:0] br_raw_w = dout_q;
            (* keep = "true", KEEP = "TRUE" *) reg  [63:0] s1_dout_q = 64'd0;
            always @(posedge rd_clk) begin
                if (s0_fire)
                    s1_dout_q <= br_raw_w;
            end

            assign dout256_w[64*gs +: 64] = s1_dout_q;
        end
    endgenerate
endmodule


// High-Bandwidth 7-Series Dual-Beat 256-bit @ 125 MHz (4.0 GB/s wire) PCIe Gen2 x8 Bus-Master DMA Engine (DMA8 v3)
// Paired with axis128_250_to_256_125_bridge and decoupled dual-channel pipelined DDR3-800 ECC channels.
//
// Features:
//   - Strict PCIe Base Spec 3-DW (MWr32/MRd32) & 4-DW (MWr64/MRd64) with automatic 4 KiB boundary clamping.
//   - H2C: Up to 16 standard 4-bit tags (0x00..0x0F, legal even with ExtTag=0) x up to 512B MRd = 8 KiB in flight!
//     8-Bank Block-RAM (8 x RAMB18E1, full 256-deep utilization) split-CplD out-of-order reassembly accepting
//     up to 8 DWs/cycle (4.0 GB/s) with exact Lower_Address / Tag / Length / SC checks & completion timeout watchdog.
//   - C2H: Dynamic 128B / 256B MWr honoring live cfg_dcommand[7:5] MPS with zero inter-TLP bubbles (3.20-3.56 GB/s).
//   - Independent per-channel 256-bit CDC FIFOs (u_h2c_fifo_c0/c1, u_c2h_fifo_c0/c1 = 16 x RAMB36E1) and
//     up to 16 pipelined DDR3 reads per channel simultaneously (zero CH0/CH1 head-of-line blocking, 3.20 GB/s dual DDR3).
//   - Optional wire-only benchmark mode (i_cmd_wire_only=1) bypassing DDR3 to measure raw PCIe Gen2 x8 wire ceiling.
module pcie_7s_bm_dma_128 #(
    parameter integer CPL_WDOG_BITS = 24
) (
    // 125 MHz PCIe DMA clock domain (256-bit dual-beat = 4.00 GB/s line rate)
    input  wire         user_clk,
    input  wire         user_rst_n,
    input  wire [15:0]  i_cfg_requester_id,
    input  wire         i_bus_master_en,
    input  wire [15:0]  i_cfg_dcommand,

    // Upstream dual-beat AXI-Stream to/from axis128_250_to_256_125_bridge
    input  wire         s_axis_rx_tvalid,
    input  wire         s_axis_rx_has_b1,
    input  wire [127:0] s_axis_rx_tdata0,
    input  wire [15:0]  s_axis_rx_tkeep0,
    input  wire         s_axis_rx_tlast0,
    input  wire [21:0]  s_axis_rx_tuser0,
    input  wire [127:0] s_axis_rx_tdata1,
    input  wire [15:0]  s_axis_rx_tkeep1,
    input  wire         s_axis_rx_tlast1,
    input  wire [21:0]  s_axis_rx_tuser1,
    output wire         s_axis_rx_tready,

    output wire         m_axis_tx_tvalid,
    output wire         m_axis_tx_has_b1,
    output wire [127:0] m_axis_tx_tdata0,
    output wire [15:0]  m_axis_tx_tkeep0,
    output wire         m_axis_tx_tlast0,
    output wire [127:0] m_axis_tx_tdata1,
    output wire [15:0]  m_axis_tx_tkeep1,
    output wire         m_axis_tx_tlast1,
    input  wire         m_axis_tx_tready,

    // Passthrough single-beat 128-bit AXI-Stream to/from axis128_pcie_to_csr
    output wire [127:0] m_bar0_rx_tdata,
    output wire [15:0]  m_bar0_rx_tkeep,
    output wire         m_bar0_rx_tlast,
    output wire         m_bar0_rx_tvalid,
    output wire [21:0]  m_bar0_rx_tuser,
    input  wire         m_bar0_rx_tready,

    input  wire [127:0] s_bar0_tx_tdata,
    input  wire [15:0]  s_bar0_tx_tkeep,
    input  wire         s_bar0_tx_tlast,
    input  wire         s_bar0_tx_tvalid,
    input  wire [3:0]   s_bar0_tx_tuser,
    output wire         s_bar0_tx_tready,

    // 100 MHz controller_clk CSR & DDR3 streaming domain
    input  wire         sys_clk,
    input  wire         sys_rst_n,

    input  wire         i_cmd_start,
    input  wire         i_cmd_dir,         // 0 = H2C (Host->DDR3), 1 = C2H (DDR3->Host)
    input  wire         i_cmd_loopback,    // 1 = internal 8 KiB dual-beat BRAM loopback
    input  wire [1:0]   i_cmd_ch_sel,      // 0 = CH0, 1 = CH1, 2 = DUAL_STRIPED (even->CH0, odd->CH1)
    input  wire         i_cmd_split_cpld,  // 1 = split loopback CplDs into 32B chunks
    input  wire         i_cmd_wire_only,   // 1 = bypass DDR3 (pure PCIe wire benchmark)
    input  wire         i_cmd_stream_bypass, // 1 = bypass DDR3 via Plane 3 AXIS-256 (user_clk 125 MHz)
    input  wire         i_axis_present,      // 1 = Compute Socket AXIS-256 CDC bridge enabled
    input  wire [31:0]  i_host_addr_lo,
    input  wire [31:0]  i_host_addr_hi,
    input  wire [24:0]  i_ddr_addr,
    input  wire [23:0]  i_len_bytes,

    output wire         o_busy,
    output reg          o_done_sticky,
    output reg          o_err_bme_off,
    output reg          o_err_cpl,
    output wire         o_bme_live,
    output wire [7:0]   o_inflight_tags,
    output reg  [31:0]  o_dma_cycles,
    output reg  [31:0]  o_dma_err_cnt,

    // Channel 0 DDR3 DMA 128-bit 4-beat streaming port (controller_clk)
    output reg          o_c0_dma_stb,
    output reg          o_c0_dma_we,
    output reg  [1:0]   o_c0_dma_bidx,
    output reg  [24:0]  o_c0_dma_addr,
    output reg  [127:0] o_c0_dma_wdata,
    input  wire         i_c0_dma_stall,
    input  wire         i_c0_dma_wr_done,
    input  wire         i_c0_dma_rd_valid,
    input  wire [1:0]   i_c0_dma_rd_bidx,
    input  wire [127:0] i_c0_dma_rd_data,

    // Channel 1 DDR3 DMA 128-bit 4-beat streaming port (controller_clk)
    output reg          o_c1_dma_stb,
    output reg          o_c1_dma_we,
    output reg  [1:0]   o_c1_dma_bidx,
    output reg  [24:0]  o_c1_dma_addr,
    output reg  [127:0] o_c1_dma_wdata,
    input  wire         i_c1_dma_stall,
    input  wire         i_c1_dma_wr_done,
    input  wire         i_c1_dma_rd_valid,
    input  wire [1:0]   i_c1_dma_rd_bidx,
    input  wire [127:0] i_c1_dma_rd_data,

    // Plane 3 Compute Socket AXIS-256 Stream Bypass (user_clk 125 MHz domain)
    output wire         m_axis_h2c_tvalid,
    output wire [255:0] m_axis_h2c_tdata,
    output wire [31:0]  m_axis_h2c_tkeep,
    output wire         m_axis_h2c_tlast,
    input  wire         m_axis_h2c_tready,

    input  wire         s_axis_c2h_tvalid,
    input  wire [255:0] s_axis_c2h_tdata,
    input  wire [31:0]  s_axis_c2h_tkeep,
    input  wire         s_axis_c2h_tlast,
    output wire         s_axis_c2h_tready
);
    function [31:0] bswap32;
        input [31:0] x;
        begin
            bswap32 = {x[7:0], x[15:8], x[23:16], x[31:24]};
        end
    endfunction

    function [2:0] min3_b;
        input [2:0] a;
        input [2:0] b;
        input [2:0] c;
        reg [2:0] ab;
        begin
            ab     = (a < b) ? a : b;
            min3_b = (ab < c) ? ab : c;
        end
    endfunction

    function [3:0] min3_b4;
        input [3:0] a;
        input [3:0] b;
        input [3:0] c;
        reg [3:0] ab;
        begin
            ab      = (a < b) ? a : b;
            min3_b4 = (ab < c) ? ab : c;
        end
    endfunction

    localparam [6:0] FT_MRD32 = 7'b00_00000;
    localparam [6:0] FT_MRD64 = 7'b01_00000;
    localparam [6:0] FT_MWR32 = 7'b10_00000;
    localparam [6:0] FT_MWR64 = 7'b11_00000;
    localparam [6:0] FT_CPLD  = 7'b10_01010;

    // =========================================================================
    // 1. Staggered 125 MHz Reset Leaves + Registered PCIe Config + CDC Handshake
    // =========================================================================
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg u_rst_a_n_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg u_rst_b_n_q = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [15:0] u_req_id_s1    = 16'd0;
    (* ASYNC_REG = "TRUE" *) reg        u_mps_256_s1   = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [2:0]  u_mrrs_code_s1 = 3'd2;
    reg [15:0] u_req_id_q    = 16'd0;
    reg        u_mps_256_q   = 1'b0;
    reg [2:0]  u_mrrs_code_q = 3'd2;
    (* ASYNC_REG = "TRUE" *) reg u_bme_s1 = 1'b0, u_bme_q = 1'b0;

    always @(posedge user_clk) begin
        u_rst_a_n_q    <= user_rst_n;
        u_rst_b_n_q    <= u_rst_a_n_q;
        u_req_id_s1    <= i_cfg_requester_id;
        u_req_id_q     <= u_req_id_s1;
        u_mps_256_s1   <= (i_cfg_dcommand[7:5] >= 3'd1);
        u_mps_256_q    <= u_mps_256_s1;
        u_mrrs_code_s1 <= i_cfg_dcommand[14:12];
        u_mrrs_code_q  <= u_mrrs_code_s1;
        if (!u_rst_b_n_q) begin
            u_bme_s1 <= 1'b0;
            u_bme_q  <= 1'b0;
        end else begin
            u_bme_s1 <= i_bus_master_en;
            u_bme_q  <= u_bme_s1;
        end
    end

    reg         sys_busy_q     = 1'b0;
    reg         sys_start_tog  = 1'b0;
    reg         cmd_dir_q      = 1'b0;
    reg         cmd_lb_q       = 1'b0;
    reg [1:0]   cmd_chsel_q    = 2'd0;
    reg         cmd_split_q    = 1'b0;
    reg         cmd_wire_q     = 1'b0;
    reg         cmd_stream_q   = 1'b0;
    reg [63:0]  cmd_host_q     = 64'd0;
    //    reg [24:0]  cmd_ddr_q removed; per-channel c0/c1_ddr_addr_q used directly
    reg [17:0]  cmd_bursts_q   = 18'd0;

    // User-domain status back to sys_clk
    reg         u_done_tog_q   = 1'b0;
    reg         u_err_bme_q    = 1'b0;
    reg         u_err_cpl_q    = 1'b0;
    reg [31:0]  u_cycles_q     = 32'd0;
    reg         u_cycles_sat_q = 1'b0;
    reg [31:0]  u_err_cnt_q    = 32'd0;
    reg [15:0]  u_tag_busy_q   = 16'd0;

    wire [7:0] u_tag_fold8 = u_tag_busy_q[7:0] | u_tag_busy_q[15:8];

    (* ASYNC_REG = "TRUE" *) reg u_done_s1 = 1'b0, u_done_s2 = 1'b0;
    reg u_done_prev = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg bme_s1 = 1'b0, bme_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [7:0] tags_s1 = 8'd0, tags_s2 = 8'd0;

    assign o_busy          = sys_busy_q;
    assign o_bme_live      = bme_s2;
    assign o_inflight_tags = tags_s2;

    // =========================================================================
    // 2. Decoupled Dual-Channel 256-bit x 256 CDC FIFOs (16 x RAMB36E1 total)
    //    CH0 & CH1 run 100% independently in parallel (3.20 GB/s @ 100 MHz!)
    // =========================================================================
    wire         h2c_c0_wr_en, h2c_c0_full, h2c_c0_wr_room_ge16, h2c_c0_wr_room_ge64_u;
    wire         h2c_c0_rd_en, h2c_c0_rd_valid, h2c_c0_ge2_u, h2c_c0_ge4_u, h2c_c0_ge8_u;
    wire [255:0] h2c_wr_data, h2c_c0_rd_data;

    dma_async_fifo_256x256 u_h2c_fifo_c0 (
        .wr_clk         (user_clk),
        .wr_rst_n       (u_rst_a_n_q),
        .i_wr_en        (h2c_c0_wr_en),
        .i_wr_data      (h2c_wr_data),
        .o_full         (h2c_c0_full),
        .o_wr_room_ge16 (h2c_c0_wr_room_ge16),
        .o_wr_room_ge64 (h2c_c0_wr_room_ge64_u),
        .rd_clk         (sys_clk),
        .rd_rst_n       (sys_rst_n),
        .i_rd_en        (h2c_c0_rd_en),
        .o_rd_valid     (h2c_c0_rd_valid),
        .o_rd_ge2       (h2c_c0_ge2_u),
        .o_rd_ge4       (h2c_c0_ge4_u),
        .o_rd_ge8       (h2c_c0_ge8_u),
        .o_rd_data      (h2c_c0_rd_data)
    );

    wire         h2c_c1_wr_en, h2c_c1_full, h2c_c1_wr_room_ge16, h2c_c1_wr_room_ge64_u;
    wire         h2c_c1_rd_en, h2c_c1_rd_valid, h2c_c1_ge2_u, h2c_c1_ge4_u, h2c_c1_ge8_u;
    wire [255:0] h2c_c1_rd_data;

    dma_async_fifo_256x256 u_h2c_fifo_c1 (
        .wr_clk         (user_clk),
        .wr_rst_n       (u_rst_a_n_q),
        .i_wr_en        (h2c_c1_wr_en),
        .i_wr_data      (h2c_wr_data),
        .o_full         (h2c_c1_full),
        .o_wr_room_ge16 (h2c_c1_wr_room_ge16),
        .o_wr_room_ge64 (h2c_c1_wr_room_ge64_u),
        .rd_clk         (sys_clk),
        .rd_rst_n       (sys_rst_n),
        .i_rd_en        (h2c_c1_rd_en),
        .o_rd_valid     (h2c_c1_rd_valid),
        .o_rd_ge2       (h2c_c1_ge2_u),
        .o_rd_ge4       (h2c_c1_ge4_u),
        .o_rd_ge8       (h2c_c1_ge8_u),
        .o_rd_data      (h2c_c1_rd_data)
    );

    wire         c2h_c0_wr_en, c2h_c0_full, c2h_c0_wr_room_ge16_u, c2h_c0_wr_room_ge64;
    wire         c2h_c0_rd_en, c2h_c0_rd_valid, c2h_c0_rd_ge2, c2h_c0_rd_ge4, c2h_c0_rd_ge8;
    wire [255:0] c2h_c0_wr_data, c2h_c0_rd_data;

    dma_async_fifo_256x256 u_c2h_fifo_c0 (
        .wr_clk         (sys_clk),
        .wr_rst_n       (sys_rst_n),
        .i_wr_en        (c2h_c0_wr_en),
        .i_wr_data      (c2h_c0_wr_data),
        .o_full         (c2h_c0_full),
        .o_wr_room_ge16 (c2h_c0_wr_room_ge16_u),
        .o_wr_room_ge64 (c2h_c0_wr_room_ge64),
        .rd_clk         (user_clk),
        .rd_rst_n       (u_rst_a_n_q),
        .i_rd_en        (c2h_c0_rd_en),
        .o_rd_valid     (c2h_c0_rd_valid),
        .o_rd_ge2       (c2h_c0_rd_ge2),
        .o_rd_ge4       (c2h_c0_rd_ge4),
        .o_rd_ge8       (c2h_c0_rd_ge8),
        .o_rd_data      (c2h_c0_rd_data)
    );

    wire         c2h_c1_wr_en, c2h_c1_full, c2h_c1_wr_room_ge16_u, c2h_c1_wr_room_ge64;
    wire         c2h_c1_rd_en, c2h_c1_rd_valid, c2h_c1_rd_ge2, c2h_c1_rd_ge4, c2h_c1_rd_ge8;
    wire [255:0] c2h_c1_wr_data, c2h_c1_rd_data;

    dma_async_fifo_256x256 u_c2h_fifo_c1 (
        .wr_clk         (sys_clk),
        .wr_rst_n       (sys_rst_n),
        .i_wr_en        (c2h_c1_wr_en),
        .i_wr_data      (c2h_c1_wr_data),
        .o_full         (c2h_c1_full),
        .o_wr_room_ge16 (c2h_c1_wr_room_ge16_u),
        .o_wr_room_ge64 (c2h_c1_wr_room_ge64),
        .rd_clk         (user_clk),
        .rd_rst_n       (u_rst_a_n_q),
        .i_rd_en        (c2h_c1_rd_en),
        .o_rd_valid     (c2h_c1_rd_valid),
        .o_rd_ge2       (c2h_c1_rd_ge2),
        .o_rd_ge4       (c2h_c1_rd_ge4),
        .o_rd_ge8       (c2h_c1_rd_ge8),
        .o_rd_data      (c2h_c1_rd_data)
    );

    // =========================================================================
    // 3. 125 MHz Dual-Beat RX Splitter (DMA Dual-Beat CplD vs BAR0 Unpacker) & TX Arbiter
    // =========================================================================
    // All inbound FT_CPLD TLPs belong exclusively to DMA (BAR0 is completer-only),
    // allowing standard 5-bit tags 0x00..0x1F (100% legal even with ExtTag=0).
    reg          rx_out_tvalid_q   = 1'b0;
    reg          rx_out_has_b1_q   = 1'b0;
    reg  [127:0] rx_out_tdata0_q   = 128'd0;
    reg  [15:0]  rx_out_tkeep0_q   = 16'd0;
    reg          rx_out_tlast0_q   = 1'b0;
    reg  [21:0]  rx_out_tuser0_q   = 22'd0;
    reg  [127:0] rx_out_tdata1_q   = 128'd0;
    reg  [15:0]  rx_out_tkeep1_q   = 16'd0;
    reg          rx_out_tlast1_q   = 1'b0;
    reg  [21:0]  rx_out_tuser1_q   = 22'd0;
    reg          rx_out_is_dma_q   = 1'b0;

    reg          rx_skid_tvalid_q  = 1'b0;
    reg          rx_skid_has_b1_q  = 1'b0;
    reg  [127:0] rx_skid_tdata0_q  = 128'd0;
    reg  [15:0]  rx_skid_tkeep0_q  = 16'd0;
    reg          rx_skid_tlast0_q  = 1'b0;
    reg  [21:0]  rx_skid_tuser0_q  = 22'd0;
    reg  [127:0] rx_skid_tdata1_q  = 128'd0;
    reg  [15:0]  rx_skid_tkeep1_q  = 16'd0;
    reg          rx_skid_tlast1_q  = 1'b0;
    reg  [21:0]  rx_skid_tuser1_q  = 22'd0;
    reg          rx_skid_is_dma_q  = 1'b0;
    reg          rx_s_ready_q      = 1'b1;

    reg          rx_pkt_active_q   = 1'b0;
    reg          rx_pkt_to_dma_q   = 1'b0;
    reg          bar0_phase1_q     = 1'b0; // 0 = presenting b0 to BAR0, 1 = presenting b1 to BAR0

    wire rx_in_is_dma_b0 = (s_axis_rx_tdata0[30:24] == FT_CPLD);
    wire rx_in_fire      = s_axis_rx_tvalid && rx_s_ready_q;
    assign s_axis_rx_tready = rx_s_ready_q;

    wire rx_to_dma          = rx_pkt_active_q ? rx_pkt_to_dma_q : rx_out_is_dma_q;
    wire ext_cpld_rx_tvalid = rx_out_tvalid_q && rx_to_dma;
    wire ext_cpld_rx_tready;

    wire bar0_rx_vld        = rx_out_tvalid_q && !rx_to_dma;
    wire bar0_consume_pair  = m_bar0_rx_tready && (bar0_phase1_q || !rx_out_has_b1_q);
    wire rx_out_tready      = rx_to_dma ? ext_cpld_rx_tready : bar0_consume_pair;
    wire rx_pair_ends_pkt   = rx_out_tlast0_q || (rx_out_has_b1_q && rx_out_tlast1_q);

    assign m_bar0_rx_tvalid = bar0_rx_vld;
    assign m_bar0_rx_tdata  = bar0_phase1_q ? rx_out_tdata1_q : rx_out_tdata0_q;
    assign m_bar0_rx_tkeep  = bar0_phase1_q ? rx_out_tkeep1_q : rx_out_tkeep0_q;
    assign m_bar0_rx_tlast  = bar0_phase1_q ? rx_out_tlast1_q : rx_out_tlast0_q;
    assign m_bar0_rx_tuser  = bar0_phase1_q ? rx_out_tuser1_q : rx_out_tuser0_q;

    always @(posedge user_clk) begin
        if (!u_rst_a_n_q) begin
            rx_out_tvalid_q  <= 1'b0;
            rx_skid_tvalid_q <= 1'b0;
            rx_s_ready_q     <= 1'b1;
            rx_pkt_active_q  <= 1'b0;
            rx_pkt_to_dma_q  <= 1'b0;
            bar0_phase1_q    <= 1'b0;
        end else begin
            if (bar0_rx_vld && m_bar0_rx_tready) begin
                if (!bar0_phase1_q && rx_out_has_b1_q)
                    bar0_phase1_q <= 1'b1;
                else
                    bar0_phase1_q <= 1'b0;
            end

            if (rx_skid_tvalid_q) begin
                if (rx_out_tready) begin
                    rx_skid_tvalid_q <= 1'b0;
                    rx_s_ready_q     <= 1'b1;
                end
            end else if (rx_out_tvalid_q && !rx_out_tready) begin
                if (rx_in_fire) begin
                    rx_skid_tvalid_q <= 1'b1;
                    rx_s_ready_q     <= 1'b0;
                end
            end else begin
                rx_out_tvalid_q <= rx_in_fire;
            end

            if (rx_out_tvalid_q && rx_out_tready) begin
                if (rx_pair_ends_pkt) begin
                    rx_pkt_active_q <= 1'b0;
                end else if (!rx_pkt_active_q) begin
                    rx_pkt_active_q <= 1'b1;
                    rx_pkt_to_dma_q <= rx_out_is_dma_q;
                end
            end
        end
    end

    always @(posedge user_clk) begin
        if (!rx_skid_tvalid_q) begin
            rx_skid_has_b1_q <= s_axis_rx_has_b1;
            rx_skid_tdata0_q <= s_axis_rx_tdata0;
            rx_skid_tkeep0_q <= s_axis_rx_tkeep0;
            rx_skid_tlast0_q <= s_axis_rx_tlast0;
            rx_skid_tuser0_q <= s_axis_rx_tuser0;
            rx_skid_tdata1_q <= s_axis_rx_tdata1;
            rx_skid_tkeep1_q <= s_axis_rx_tkeep1;
            rx_skid_tlast1_q <= s_axis_rx_tlast1;
            rx_skid_tuser1_q <= s_axis_rx_tuser1;
            rx_skid_is_dma_q <= rx_in_is_dma_b0;
        end
        if (rx_skid_tvalid_q) begin
            if (rx_out_tready) begin
                rx_out_has_b1_q <= rx_skid_has_b1_q;
                rx_out_tdata0_q <= rx_skid_tdata0_q;
                rx_out_tkeep0_q <= rx_skid_tkeep0_q;
                rx_out_tlast0_q <= rx_skid_tlast0_q;
                rx_out_tuser0_q <= rx_skid_tuser0_q;
                rx_out_tdata1_q <= rx_skid_tdata1_q;
                rx_out_tkeep1_q <= rx_skid_tkeep1_q;
                rx_out_tlast1_q <= rx_skid_tlast1_q;
                rx_out_tuser1_q <= rx_skid_tuser1_q;
                rx_out_is_dma_q <= rx_skid_is_dma_q;
            end
        end else if (rx_in_fire && (!rx_out_tvalid_q || rx_out_tready)) begin
            rx_out_has_b1_q <= s_axis_rx_has_b1;
            rx_out_tdata0_q <= s_axis_rx_tdata0;
            rx_out_tkeep0_q <= s_axis_rx_tkeep0;
            rx_out_tlast0_q <= s_axis_rx_tlast0;
            rx_out_tuser0_q <= s_axis_rx_tuser0;
            rx_out_tdata1_q <= s_axis_rx_tdata1;
            rx_out_tkeep1_q <= s_axis_rx_tkeep1;
            rx_out_tlast1_q <= s_axis_rx_tlast1;
            rx_out_tuser1_q <= s_axis_rx_tuser1;
            rx_out_is_dma_q <= rx_in_is_dma_b0;
        end
    end

    // Internal DMA Dual-Beat TX TLP registers
    reg          dma_tx_tvalid_q = 1'b0;
    reg          dma_tx_has_b1_q = 1'b0;
    reg  [127:0] dma_tx_tdata0_q = 128'd0;
    reg  [15:0]  dma_tx_tkeep0_q = 16'd0;
    reg          dma_tx_tlast0_q = 1'b0;
    reg  [127:0] dma_tx_tdata1_q = 128'd0;
    reg  [15:0]  dma_tx_tkeep1_q = 16'd0;
    reg          dma_tx_tlast1_q = 1'b0;
    reg          u_lb_mode_q     = 1'b0;
    (* keep = "true", KEEP = "TRUE" *) reg u_ext_rx_en_q = 1'b1;

    // Registered-ready 2-entry dual-beat TX skid slice breaking DMA producer vs arbiter
    reg          out_tx_tvalid_q  = 1'b0;
    reg          out_tx_has_b1_q  = 1'b0;
    reg  [127:0] out_tx_tdata0_q  = 128'd0;
    reg  [15:0]  out_tx_tkeep0_q  = 16'd0;
    reg          out_tx_tlast0_q  = 1'b0;
    reg  [127:0] out_tx_tdata1_q  = 128'd0;
    reg  [15:0]  out_tx_tkeep1_q  = 16'd0;
    reg          out_tx_tlast1_q  = 1'b0;

    reg          skid_tx_tvalid_q = 1'b0;
    reg          skid_tx_has_b1_q = 1'b0;
    reg  [127:0] skid_tx_tdata0_q = 128'd0;
    reg  [15:0]  skid_tx_tkeep0_q = 16'd0;
    reg          skid_tx_tlast0_q = 1'b0;
    reg  [127:0] skid_tx_tdata1_q = 128'd0;
    reg  [15:0]  skid_tx_tkeep1_q = 16'd0;
    reg          skid_tx_tlast1_q = 1'b0;
    reg          tx_s_ready_q     = 1'b1;

    wire dma_ext_tx_tvalid = out_tx_tvalid_q && !u_lb_mode_q;
    wire dma_lb_tx_tvalid  = out_tx_tvalid_q &&  u_lb_mode_q;
    wire dma_lb_tx_tready;

    reg  tx_pkt_active_q = 1'b0;
    reg  tx_grant_dma_q  = 1'b0;
    wire tx_sel_dma      = tx_pkt_active_q ? tx_grant_dma_q : (!s_bar0_tx_tvalid && dma_ext_tx_tvalid);

    wire         arb_tx_tvalid = tx_pkt_active_q ? (tx_grant_dma_q ? dma_ext_tx_tvalid : s_bar0_tx_tvalid)
                                                 : (s_bar0_tx_tvalid || dma_ext_tx_tvalid);
    wire         arb_tx_has_b1 = tx_sel_dma ? out_tx_has_b1_q : 1'b0;
    wire [127:0] arb_tx_tdata0 = tx_sel_dma ? out_tx_tdata0_q : s_bar0_tx_tdata;
    wire [15:0]  arb_tx_tkeep0 = tx_sel_dma ? out_tx_tkeep0_q : s_bar0_tx_tkeep;
    wire         arb_tx_tlast0 = tx_sel_dma ? out_tx_tlast0_q : s_bar0_tx_tlast;
    wire [127:0] arb_tx_tdata1 = out_tx_tdata1_q;
    wire [15:0]  arb_tx_tkeep1 = out_tx_tkeep1_q;
    wire         arb_tx_tlast1 = out_tx_tlast1_q;
    wire         arb_tx_ends   = arb_tx_tlast0 || (arb_tx_has_b1 && arb_tx_tlast1);

    // Output skid slice isolating arbiter from bridge TX FIFO
    reg          pci_tx_out_tvalid_q  = 1'b0;
    reg          pci_tx_out_has_b1_q  = 1'b0;
    reg  [127:0] pci_tx_out_tdata0_q  = 128'd0;
    reg  [15:0]  pci_tx_out_tkeep0_q  = 16'd0;
    reg          pci_tx_out_tlast0_q  = 1'b0;
    reg  [127:0] pci_tx_out_tdata1_q  = 128'd0;
    reg  [15:0]  pci_tx_out_tkeep1_q  = 16'd0;
    reg          pci_tx_out_tlast1_q  = 1'b0;

    reg          pci_tx_skid_tvalid_q = 1'b0;
    reg          pci_tx_skid_has_b1_q = 1'b0;
    reg  [127:0] pci_tx_skid_tdata0_q = 128'd0;
    reg  [15:0]  pci_tx_skid_tkeep0_q = 16'd0;
    reg          pci_tx_skid_tlast0_q = 1'b0;
    reg  [127:0] pci_tx_skid_tdata1_q = 128'd0;
    reg  [15:0]  pci_tx_skid_tkeep1_q = 16'd0;
    reg          pci_tx_skid_tlast1_q = 1'b0;
    reg          pci_tx_s_ready_q     = 1'b1;

    assign m_axis_tx_tvalid = pci_tx_out_tvalid_q;
    assign m_axis_tx_has_b1 = pci_tx_out_has_b1_q;
    assign m_axis_tx_tdata0 = pci_tx_out_tdata0_q;
    assign m_axis_tx_tkeep0 = pci_tx_out_tkeep0_q;
    assign m_axis_tx_tlast0 = pci_tx_out_tlast0_q;
    assign m_axis_tx_tdata1 = pci_tx_out_tdata1_q;
    assign m_axis_tx_tkeep1 = pci_tx_out_tkeep1_q;
    assign m_axis_tx_tlast1 = pci_tx_out_tlast1_q;

    assign s_bar0_tx_tready   = !tx_sel_dma && pci_tx_s_ready_q;
    wire   dma_ext_tx_tready  =  tx_sel_dma && pci_tx_s_ready_q;
    wire   out_tx_tready      = u_lb_mode_q ? dma_lb_tx_tready : dma_ext_tx_tready;
    wire   tx_in_fire         = dma_tx_tvalid_q && tx_s_ready_q;
    wire   arb_tx_fire        = arb_tx_tvalid && pci_tx_s_ready_q;

    always @(posedge user_clk) begin
        if (!u_rst_a_n_q) begin
            pci_tx_out_tvalid_q  <= 1'b0;
            pci_tx_skid_tvalid_q <= 1'b0;
            pci_tx_s_ready_q     <= 1'b1;
        end else if (pci_tx_skid_tvalid_q) begin
            if (m_axis_tx_tready) begin
                pci_tx_skid_tvalid_q <= 1'b0;
                pci_tx_s_ready_q     <= 1'b1;
            end
        end else if (pci_tx_out_tvalid_q && !m_axis_tx_tready) begin
            if (arb_tx_fire) begin
                pci_tx_skid_tvalid_q <= 1'b1;
                pci_tx_s_ready_q     <= 1'b0;
            end
        end else begin
            pci_tx_out_tvalid_q <= arb_tx_fire;
        end
    end

    always @(posedge user_clk) begin
        if (!pci_tx_skid_tvalid_q) begin
            pci_tx_skid_has_b1_q <= arb_tx_has_b1;
            pci_tx_skid_tdata0_q <= arb_tx_tdata0;
            pci_tx_skid_tkeep0_q <= arb_tx_tkeep0;
            pci_tx_skid_tlast0_q <= arb_tx_tlast0;
            pci_tx_skid_tdata1_q <= arb_tx_tdata1;
            pci_tx_skid_tkeep1_q <= arb_tx_tkeep1;
            pci_tx_skid_tlast1_q <= arb_tx_tlast1;
        end
        if (pci_tx_skid_tvalid_q) begin
            if (m_axis_tx_tready) begin
                pci_tx_out_has_b1_q <= pci_tx_skid_has_b1_q;
                pci_tx_out_tdata0_q <= pci_tx_skid_tdata0_q;
                pci_tx_out_tkeep0_q <= pci_tx_skid_tkeep0_q;
                pci_tx_out_tlast0_q <= pci_tx_skid_tlast0_q;
                pci_tx_out_tdata1_q <= pci_tx_skid_tdata1_q;
                pci_tx_out_tkeep1_q <= pci_tx_skid_tkeep1_q;
                pci_tx_out_tlast1_q <= pci_tx_skid_tlast1_q;
            end
        end else if (arb_tx_fire && (!pci_tx_out_tvalid_q || m_axis_tx_tready)) begin
            pci_tx_out_has_b1_q <= arb_tx_has_b1;
            pci_tx_out_tdata0_q <= arb_tx_tdata0;
            pci_tx_out_tkeep0_q <= arb_tx_tkeep0;
            pci_tx_out_tlast0_q <= arb_tx_tlast0;
            pci_tx_out_tdata1_q <= arb_tx_tdata1;
            pci_tx_out_tkeep1_q <= arb_tx_tkeep1;
            pci_tx_out_tlast1_q <= arb_tx_tlast1;
        end
    end

    always @(posedge user_clk) begin
        if (!u_rst_a_n_q) begin
            out_tx_tvalid_q  <= 1'b0;
            skid_tx_tvalid_q <= 1'b0;
            tx_s_ready_q     <= 1'b1;
        end else if (skid_tx_tvalid_q) begin
            if (out_tx_tready) begin
                skid_tx_tvalid_q <= 1'b0;
                tx_s_ready_q     <= 1'b1;
            end
        end else if (out_tx_tvalid_q && !out_tx_tready) begin
            if (tx_in_fire) begin
                skid_tx_tvalid_q <= 1'b1;
                tx_s_ready_q     <= 1'b0;
            end
        end else begin
            out_tx_tvalid_q <= tx_in_fire;
        end
    end

    always @(posedge user_clk) begin
        if (!skid_tx_tvalid_q) begin
            skid_tx_has_b1_q <= dma_tx_has_b1_q;
            skid_tx_tdata0_q <= dma_tx_tdata0_q;
            skid_tx_tkeep0_q <= dma_tx_tkeep0_q;
            skid_tx_tlast0_q <= dma_tx_tlast0_q;
            skid_tx_tdata1_q <= dma_tx_tdata1_q;
            skid_tx_tkeep1_q <= dma_tx_tkeep1_q;
            skid_tx_tlast1_q <= dma_tx_tlast1_q;
        end
        if (skid_tx_tvalid_q) begin
            if (out_tx_tready) begin
                out_tx_has_b1_q <= skid_tx_has_b1_q;
                out_tx_tdata0_q <= skid_tx_tdata0_q;
                out_tx_tkeep0_q <= skid_tx_tkeep0_q;
                out_tx_tlast0_q <= skid_tx_tlast0_q;
                out_tx_tdata1_q <= skid_tx_tdata1_q;
                out_tx_tkeep1_q <= skid_tx_tkeep1_q;
                out_tx_tlast1_q <= skid_tx_tlast1_q;
            end
        end else if (tx_in_fire && (!out_tx_tvalid_q || out_tx_tready)) begin
            out_tx_has_b1_q <= dma_tx_has_b1_q;
            out_tx_tdata0_q <= dma_tx_tdata0_q;
            out_tx_tkeep0_q <= dma_tx_tkeep0_q;
            out_tx_tlast0_q <= dma_tx_tlast0_q;
            out_tx_tdata1_q <= dma_tx_tdata1_q;
            out_tx_tkeep1_q <= dma_tx_tkeep1_q;
            out_tx_tlast1_q <= dma_tx_tlast1_q;
        end
    end

    always @(posedge user_clk) begin
        if (!u_rst_a_n_q) begin
            tx_pkt_active_q <= 1'b0;
            tx_grant_dma_q  <= 1'b0;
        end else if (arb_tx_fire) begin
            if (arb_tx_ends) begin
                tx_pkt_active_q <= 1'b0;
            end else if (!tx_pkt_active_q) begin
                tx_pkt_active_q <= 1'b1;
                tx_grant_dma_q  <= tx_sel_dma;
            end
        end
    end

    // =========================================================================
    // 4. Built-in 125 MHz 8 KiB Dual-Beat Block-RAM Loopback Responder (4 x RAMB36E1)
    //    Supports 64B/128B/192B/256B MWr32/MWr64 & MRd32/MRd64 (+ 32B split-CplD stress!)
    // =========================================================================
    reg          u_split_q       = 1'b0;
    reg          lb_rx_active_q  = 1'b0;
    reg          lb_rx_is64_q    = 1'b0;
    reg  [7:0]   lb_rx_waddr_q   = 8'd0;
    reg  [159:0] lb_rx_carry_q   = 160'd0;
    reg          lb_mem_we_q     = 1'b0;
    reg  [7:0]   lb_mem_waddr_q  = 8'd0;
    reg  [255:0] lb_mem_wdata_q  = 256'd0;

    // 32-entry MRd request queue (stores {word_addr[7:0], len_bursts[2:0], tag[4:0]} = 16 bits)
    reg [15:0] lb_q [0:31];
    reg [4:0]  lb_q_wptr_q     = 5'd0;
    reg [4:0]  lb_q_rptr_q     = 5'd0;
    reg [5:0]  lb_q_cnt_q      = 6'd0;
    reg        lb_q_not_full_q = 1'b1;

    wire [6:0] lb_tx_ft   = out_tx_tdata0_q[30:24];
    wire       lb_tx_mwr  = (lb_tx_ft == FT_MWR32) || (lb_tx_ft == FT_MWR64);
    wire       lb_tx_mrd  = (lb_tx_ft == FT_MRD32) || (lb_tx_ft == FT_MRD64);
    wire       lb_tx_is64 = (lb_tx_ft == FT_MWR64) || (lb_tx_ft == FT_MRD64);
    wire [7:0] lb_tx_wad  = lb_tx_is64 ? {out_tx_tdata0_q[108:102], 1'b0} : {out_tx_tdata0_q[76:70], 1'b0};

    assign dma_lb_tx_tready = lb_rx_active_q || lb_q_not_full_q;

    reg          lb_mem_re_q    = 1'b0;
    reg  [7:0]   lb_mem_raddr_q = 8'd0;
    wire [255:0] lb_mem_rdata_w;

    genvar gl;
    generate
        for (gl = 0; gl < 4; gl = gl + 1) begin : g_lb_bram
            (* ram_style = "block" *) reg [63:0] lb_mem [0:255];
            reg [63:0] lb_dout_q;

            always @(posedge user_clk) begin
                if (lb_mem_we_q)
                    lb_mem[lb_mem_waddr_q] <= lb_mem_wdata_q[64*gl +: 64];
                if (lb_mem_re_q)
                    lb_dout_q <= lb_mem[lb_mem_raddr_q];
            end

            assign lb_mem_rdata_w[64*gl +: 64] = lb_dout_q;
        end
    endgenerate

    localparam [2:0] LB_IDLE  = 3'd0;
    localparam [2:0] LB_FETCH = 3'd1;
    localparam [2:0] LB_HDR   = 3'd2;
    localparam [2:0] LB_BODY  = 3'd3;
    localparam [2:0] LB_LAST  = 3'd4;

    reg [2:0]   lb_state_q     = LB_IDLE;
    reg [7:0]   lb_cpl_waddr_q = 8'd0;
    reg [3:0]   lb_rem_words_q = 4'd0;  // total 256-bit words remaining for this MRd (2..8)
    reg [3:0]   lb_pkt_words_q = 4'd0;  // 256-bit words remaining in current CplD (1 for 32B split, or full)
    reg [4:0]   lb_cpl_tag_q   = 5'd0;
    reg [95:0]  lb_carry96_q   = 96'd0;

    reg          lb_cpld_tvalid_q = 1'b0;
    reg          lb_cpld_has_b1_q = 1'b0;
    reg  [127:0] lb_cpld_tdata0_q = 128'd0;
    reg          lb_cpld_tlast0_q = 1'b0;
    reg  [127:0] lb_cpld_tdata1_q = 128'd0;
    reg          lb_cpld_tlast1_q = 1'b0;

    wire       lb_q_push     = dma_lb_tx_tvalid && !lb_rx_active_q && lb_q_not_full_q && lb_tx_mrd;
    wire       lb_q_pop      = (lb_state_q == LB_IDLE) && (lb_q_cnt_q != 6'd0);
    wire [5:0] lb_q_cnt_next = lb_q_cnt_q + (lb_q_push ? 6'd1 : 6'd0) - (lb_q_pop ? 6'd1 : 6'd0);

    wire [15:0] lb_q_head = lb_q[lb_q_rptr_q];
    wire [3:0]  lb_chunk_words = u_split_q ? 4'd1 : lb_rem_words_q;
    wire [11:0] lb_rem_bytes   = {lb_rem_words_q, 5'd0};
    wire [6:0]  lb_lower_addr  = {lb_cpl_waddr_q[1:0], 5'd0};

    always @(posedge user_clk) begin
        if (!u_rst_a_n_q) begin
            lb_rx_active_q   <= 1'b0;
            lb_rx_is64_q     <= 1'b0;
            lb_mem_we_q      <= 1'b0;
            lb_mem_re_q      <= 1'b0;
            lb_q_wptr_q      <= 5'd0;
            lb_q_rptr_q      <= 5'd0;
            lb_q_cnt_q       <= 6'd0;
            lb_q_not_full_q  <= 1'b1;
            lb_state_q       <= LB_IDLE;
            lb_cpld_tvalid_q <= 1'b0;
            lb_cpld_has_b1_q <= 1'b0;
            lb_cpld_tlast0_q <= 1'b0;
            lb_cpld_tlast1_q <= 1'b0;
        end else begin
            lb_mem_we_q      <= 1'b0;
            lb_mem_re_q      <= 1'b0;
            lb_cpld_tvalid_q <= 1'b0;

            // Loopback MWr/MRd receiver (256 bits/cycle!)
            if (dma_lb_tx_tvalid && !lb_rx_active_q && lb_q_not_full_q) begin
                if (lb_tx_mwr) begin
                    lb_rx_active_q <= !out_tx_tlast0_q;
                    lb_rx_is64_q   <= lb_tx_is64;
                    lb_rx_waddr_q  <= lb_tx_wad;
                    if (lb_tx_is64)
                        lb_rx_carry_q <= {32'd0, out_tx_tdata1_q};
                    else
                        lb_rx_carry_q <= {out_tx_tdata1_q, out_tx_tdata0_q[127:96]};
                end else if (lb_tx_mrd) begin
                    lb_q_wptr_q <= lb_q_wptr_q + 5'd1;
                end
            end else if (dma_lb_tx_tvalid && lb_rx_active_q) begin
                lb_mem_we_q    <= 1'b1;
                lb_mem_waddr_q <= lb_rx_waddr_q;
                lb_rx_waddr_q  <= lb_rx_waddr_q + 8'd1;
                if (lb_rx_is64_q) begin
                    lb_mem_wdata_q <= {out_tx_tdata0_q, lb_rx_carry_q[127:0]};
                    lb_rx_carry_q  <= {32'd0, out_tx_tdata1_q};
                end else begin
                    lb_mem_wdata_q <= {out_tx_tdata0_q[95:0], lb_rx_carry_q};
                    lb_rx_carry_q  <= {out_tx_tdata1_q, out_tx_tdata0_q[127:96]};
                end
                if (out_tx_tlast0_q)
                    lb_rx_active_q <= 1'b0;
            end

            lb_q_cnt_q      <= lb_q_cnt_next;
            lb_q_not_full_q <= (lb_q_cnt_next < 6'd30);

            if (lb_q_push) begin
                lb_q[lb_q_wptr_q] <= {lb_tx_wad, out_tx_tdata0_q[6:4], out_tx_tdata0_q[44:40]};
            end

            // Loopback CplD generator (supports full-length or 32B split CplDs at 256 bits/cycle!)
            case (lb_state_q)
                LB_IDLE: begin
                    if (lb_q_cnt_q != 6'd0) begin
                        lb_cpl_waddr_q <= lb_q_head[15:8];
                        lb_rem_words_q <= {lb_q_head[7:5], 1'b0}; // bursts * 2 words
                        lb_cpl_tag_q   <= lb_q_head[4:0];
                        lb_q_rptr_q    <= lb_q_rptr_q + 5'd1;
                        lb_mem_re_q    <= 1'b1;
                        lb_mem_raddr_q <= lb_q_head[15:8];
                        lb_state_q     <= LB_FETCH;
                    end
                end
                LB_FETCH: begin
                    // BRAM output valid on next cycle (LB_HDR); pre-issue word 1 if chunk > 1 word
                    lb_pkt_words_q <= lb_chunk_words;
                    if (lb_chunk_words > 4'd1) begin
                        lb_mem_re_q    <= 1'b1;
                        lb_mem_raddr_q <= lb_cpl_waddr_q + 8'd1;
                    end
                    lb_state_q <= LB_HDR;
                end
                LB_HDR: begin
                    lb_cpld_tvalid_q <= 1'b1;
                    lb_cpld_has_b1_q <= 1'b1;
                    lb_cpld_tdata0_q <= {
                        lb_mem_rdata_w[31:0],
                        {u_req_id_q, 3'b000, lb_cpl_tag_q, 1'b0, lb_lower_addr},
                        {16'h0000, 3'b000, 1'b0, lb_rem_bytes},
                        {1'b0, FT_CPLD, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, {3'b000, lb_pkt_words_q, 3'b000}}
                    };
                    lb_cpld_tlast0_q <= 1'b0;
                    lb_cpld_tdata1_q <= lb_mem_rdata_w[159:32];
                    lb_cpld_tlast1_q <= 1'b0;
                    lb_carry96_q     <= lb_mem_rdata_w[255:160];
                    lb_cpl_waddr_q   <= lb_cpl_waddr_q + 8'd1;
                    lb_rem_words_q   <= lb_rem_words_q - 4'd1;
                    lb_pkt_words_q   <= lb_pkt_words_q - 4'd1;
                    if (lb_pkt_words_q == 4'd1) begin
                        lb_state_q <= LB_LAST;
                    end else begin
                        if (lb_pkt_words_q > 4'd2) begin
                            lb_mem_re_q    <= 1'b1;
                            lb_mem_raddr_q <= lb_cpl_waddr_q + 8'd2;
                        end
                        lb_state_q <= LB_BODY;
                    end
                end
                LB_BODY: begin
                    lb_cpld_tvalid_q <= 1'b1;
                    lb_cpld_has_b1_q <= 1'b1;
                    lb_cpld_tdata0_q <= {lb_mem_rdata_w[31:0], lb_carry96_q};
                    lb_cpld_tlast0_q <= 1'b0;
                    lb_cpld_tdata1_q <= lb_mem_rdata_w[159:32];
                    lb_cpld_tlast1_q <= 1'b0;
                    lb_carry96_q     <= lb_mem_rdata_w[255:160];
                    lb_cpl_waddr_q   <= lb_cpl_waddr_q + 8'd1;
                    lb_rem_words_q   <= lb_rem_words_q - 4'd1;
                    lb_pkt_words_q   <= lb_pkt_words_q - 4'd1;
                    if (lb_pkt_words_q == 4'd1) begin
                        lb_state_q <= LB_LAST;
                    end else if (lb_pkt_words_q > 4'd2) begin
                        lb_mem_re_q    <= 1'b1;
                        lb_mem_raddr_q <= lb_cpl_waddr_q + 8'd2;
                    end
                end
                LB_LAST: begin
                    lb_cpld_tvalid_q <= 1'b1;
                    lb_cpld_has_b1_q <= 1'b0;
                    lb_cpld_tdata0_q <= {32'd0, lb_carry96_q};
                    lb_cpld_tlast0_q <= 1'b1;
                    lb_cpld_tdata1_q <= 128'd0;
                    lb_cpld_tlast1_q <= 1'b0;
                    if (lb_rem_words_q != 4'd0) begin
                        lb_mem_re_q    <= 1'b1;
                        lb_mem_raddr_q <= lb_cpl_waddr_q;
                        lb_state_q     <= LB_FETCH;
                    end else begin
                        lb_state_q <= LB_IDLE;
                    end
                end
                default: lb_state_q <= LB_IDLE;
            endcase
        end
    end

    wire         cpl_rx_vld    = u_lb_mode_q ? lb_cpld_tvalid_q : ext_cpld_rx_tvalid;
    wire         cpl_rx_has_b1 = u_lb_mode_q ? lb_cpld_has_b1_q : rx_out_has_b1_q;
    wire [127:0] cpl_rx_tdata0 = u_lb_mode_q ? lb_cpld_tdata0_q : rx_out_tdata0_q;
    wire         cpl_rx_tlast0 = u_lb_mode_q ? lb_cpld_tlast0_q : rx_out_tlast0_q;
    wire [127:0] cpl_rx_tdata1 = u_lb_mode_q ? lb_cpld_tdata1_q : rx_out_tdata1_q;
    wire         cpl_rx_tlast1 = u_lb_mode_q ? lb_cpld_tlast1_q : rx_out_tlast1_q;
    wire         cpl_rx_ends   = cpl_rx_tlast0 || (cpl_rx_has_b1 && cpl_rx_tlast1);
    assign       ext_cpld_rx_tready = u_ext_rx_en_q;

    // =========================================================================
    // 5. 125 MHz 8-Bank Block-RAM Split-CplD Reorder Buffer (8 x RAMB18E1, 8 KiB)
    //    16 standard tags (0x00..0x0F) x up to 512B = 8 KiB in flight (full 256-deep BRAMs).
    //    2-stage pipelined P1 (16:1 tag lookup + SC/Tag/Len/LowerAddr checks) -> P2 (8-bank rotator) -> RAMB18E1.
    // =========================================================================
    reg         cpl_in_pkt_in_q = 1'b0;
    reg         cpl_p1_vld_q    = 1'b0;
    reg         cpl_p1_is_b0_q  = 1'b0;
    reg         cpl_p1_has_b1_q = 1'b0;
    reg         cpl_p1_last_q   = 1'b0;
    reg [127:0] cpl_p1_t0_q     = 128'd0;
    reg [127:0] cpl_p1_t1_q     = 128'd0;

    reg [3:0]   cpl_slot_q      = 4'd0;
    reg [6:0]   cpl_dw_idx_q    = 7'd0;
    reg [9:0]   cpl_rem_dw_q    = 10'd0;
    reg         cpl_pkt_bad_q   = 1'b0;
    reg         u_h2c_abort_q   = 1'b0;
    reg [CPL_WDOG_BITS-1:0] u_cpl_wdog_q = {CPL_WDOG_BITS{1'b0}};

    reg [7:0]   slot_rcvd_dw_q    [0:15]; // 0..128 DWs received per tag
    reg [3:0]   slot_exp_bursts_q [0:15]; // 1..8 bursts (16..128 DWs) expected per tag
    reg [15:0]  slot_addr_b6_q    = 16'd0;
    reg [15:0]  u_slot_done_q     = 16'd0;

    // Stage P1: 16:1 slot lookup, protocol checks & count update
    wire [3:0]  p1_b0_slot     = cpl_p1_t0_q[75:72];
    wire [9:0]  p1_b0_len_dw   = cpl_p1_t0_q[9:0];
    wire [3:0]  p1_slot        = cpl_p1_is_b0_q ? p1_b0_slot : cpl_slot_q;
    wire [7:0]  p1_slot_rcvd   = slot_rcvd_dw_q[p1_slot];
    wire [7:0]  p1_b0_rcvd     = slot_rcvd_dw_q[p1_b0_slot];
    wire [7:0]  p1_b0_exp_dw   = {slot_exp_bursts_q[p1_b0_slot], 4'b0000};
    wire [6:0]  p1_base_dw     = cpl_p1_is_b0_q ? p1_slot_rcvd[6:0] : cpl_dw_idx_q;
    wire [3:0]  p1_b0_ntot     = !cpl_p1_has_b1_q ? 4'd1
                               : ((|p1_b0_len_dw[9:3]) || (p1_b0_len_dw[2:0] >= 3'd5)) ? 4'd5
                               : ((p1_b0_len_dw[2:0] == 3'd0) ? 4'd1 : {1'b0, p1_b0_len_dw[2:0]});
    wire [3:0]  p1_bn_ntot     = cpl_p1_has_b1_q
                               ? ((|cpl_rem_dw_q[9:3]) ? 4'd8 : {1'b0, cpl_rem_dw_q[2:0]})
                               : ((|cpl_rem_dw_q[9:2]) ? 4'd4 : {2'b00, cpl_rem_dw_q[1:0]});
    wire [3:0]  p1_n_tot       = cpl_p1_is_b0_q ? p1_b0_ntot : p1_bn_ntot;
    wire [9:0]  p1_rem_next    = (cpl_p1_is_b0_q ? p1_b0_len_dw : cpl_rem_dw_q) - {6'd0, p1_n_tot};
    wire [7:0]  p1_new_rcvd    = p1_slot_rcvd + {4'd0, p1_n_tot};
    wire [7:0]  p1_exp_dw      = {slot_exp_bursts_q[p1_slot], 4'b0000};

    wire        p1_sc_ok       = (cpl_p1_t0_q[47:45] == 3'b000);
    wire        p1_tag_ok      = (cpl_p1_t0_q[79:76] == 4'd0) && u_tag_busy_q[p1_b0_slot] && !u_slot_done_q[p1_b0_slot];
    wire        p1_len_ok      = (p1_b0_len_dw != 10'd0)
                              && (({3'd0, p1_b0_rcvd} + {1'b0, p1_b0_len_dw}) <= {3'd0, p1_b0_exp_dw});
    wire [4:0]  p1_la_exp      = {slot_addr_b6_q[p1_b0_slot], 4'b0000} + p1_b0_rcvd[4:0];
    wire        p1_la_ok       = u_lb_mode_q || ((cpl_p1_t0_q[70:66] == p1_la_exp) && (cpl_p1_t0_q[65:64] == 2'b00));
    wire        p1_b0_ok       = p1_sc_ok && p1_tag_ok && p1_len_ok && p1_la_ok;
    wire        p1_err_b0      = cpl_p1_vld_q && cpl_p1_is_b0_q && !p1_b0_ok;
    wire        p1_beat_drop   = cpl_p1_is_b0_q ? !p1_b0_ok : cpl_pkt_bad_q;
    wire        p1_wr_ok       = cpl_p1_vld_q && !p1_beat_drop && !u_h2c_abort_q;
    wire        p1_slot_fin    = p1_wr_ok && (p1_new_rcvd == p1_exp_dw);

    wire [31:0] p1_dw [0:7];
    assign p1_dw[0] = cpl_p1_is_b0_q ? bswap32(cpl_p1_t0_q[127:96]) : bswap32(cpl_p1_t0_q[31:0]);
    assign p1_dw[1] = cpl_p1_is_b0_q ? bswap32(cpl_p1_t1_q[31:0])   : bswap32(cpl_p1_t0_q[63:32]);
    assign p1_dw[2] = cpl_p1_is_b0_q ? bswap32(cpl_p1_t1_q[63:32])  : bswap32(cpl_p1_t0_q[95:64]);
    assign p1_dw[3] = cpl_p1_is_b0_q ? bswap32(cpl_p1_t1_q[95:64])  : bswap32(cpl_p1_t0_q[127:96]);
    assign p1_dw[4] = cpl_p1_is_b0_q ? bswap32(cpl_p1_t1_q[127:96]) : bswap32(cpl_p1_t1_q[31:0]);
    assign p1_dw[5] = bswap32(cpl_p1_t1_q[63:32]);
    assign p1_dw[6] = bswap32(cpl_p1_t1_q[95:64]);
    assign p1_dw[7] = bswap32(cpl_p1_t1_q[127:96]);

    // Pipeline cut P1 -> P2 (isolates 16:1 slot lookup from 8-bank 256-bit rotator!)
    reg        p2_vld_q        = 1'b0;
    reg [3:0]  p2_slot_q       = 4'd0;
    reg [6:0]  p2_base_dw_q    = 7'd0;
    reg [3:0]  p2_n_tot_q      = 4'd0;
    reg [31:0] p2_dw_q [0:7];
    reg        p2_done_pulse_q = 1'b0;
    reg [3:0]  p2_done_slot_q  = 4'd0;
    reg        p3_done_pulse_q = 1'b0;
    reg [3:0]  p3_done_slot_q  = 4'd0;

    // Stage P2: 8-bank rotator ONLY (2 LUT6 levels -> rb_we_q/rb_waddr_q/rb_wdata_q -> RAMB18E1!)
    reg  [7:0]  rb_we;
    reg  [7:0]  rb_waddr [0:7];
    reg  [31:0] rb_wdata [0:7];
    integer bm;
    reg [2:0] j_rot;
    reg [6:0] idx_rot;
    always @* begin
        for (bm = 0; bm < 8; bm = bm + 1) begin
            j_rot        = bm[2:0] - p2_base_dw_q[2:0];
            idx_rot      = p2_base_dw_q + {4'b0000, j_rot};
            rb_we[bm]    = p2_vld_q && ({1'b0, j_rot} < p2_n_tot_q);
            rb_waddr[bm] = {p2_slot_q, idx_rot[6:3]};
            rb_wdata[bm] = p2_dw_q[j_rot];
        end
    end

    reg  [7:0]  rb_we_q = 8'd0;
    reg  [7:0]  rb_waddr_q [0:7];
    reg  [31:0] rb_wdata_q [0:7];

    // 256-bit In-Order Retire FSM (2-state zero-bubble slot chaining) -> u_h2c_fifo_c0 / u_h2c_fifo_c1
    localparam RET_IDLE = 1'b0;
    localparam RET_READ = 1'b1;

    reg         ret_state_q     = RET_IDLE;
    reg [3:0]   ret_ptr_q       = 4'd0;
    reg [3:0]   ret_row_q       = 4'd0;
    reg [4:0]   ret_rows_rem_q  = 5'd0;
    reg         ret_burst_par_q = 1'b0;
    reg         ret_s1_val_q    = 1'b0;
    reg         ret_s1_ch1_q    = 1'b0;
    reg         ret_s1_last_q   = 1'b0;
    reg         ret_is_final_slot_q = 1'b0;
    reg         ret_pipe_val_q  = 1'b0;
    reg         ret_pipe_ch1_q  = 1'b0;
    reg         ret_pipe_last_q = 1'b0;
    reg [255:0] ret_pipe_q      = 256'd0;
    reg         u_stream_q      = 1'b0;

    wire ret_adv       = !u_stream_q || !ret_pipe_val_q || m_axis_h2c_tready;
    wire ret_slot_last = (ret_state_q == RET_READ) && (ret_rows_rem_q == 5'd1);

    wire [7:0]   rb_raddr = {ret_ptr_q, ret_row_q};
    wire [255:0] rb_rdata256;

    genvar gb;
    generate
        for (gb = 0; gb < 8; gb = gb + 1) begin : g_rb_bank
            (* ram_style = "block" *) reg [31:0] bank_mem [0:255];
            reg [31:0] bank_dout_q;

            always @(posedge user_clk) begin
                if (rb_we_q[gb])
                    bank_mem[rb_waddr_q[gb]] <= rb_wdata_q[gb];
                if (ret_adv)
                    bank_dout_q <= bank_mem[rb_raddr];
            end

            assign rb_rdata256[32*gb +: 32] = bank_dout_q;
        end
    endgenerate

    assign h2c_c0_wr_en      = ret_pipe_val_q && !u_stream_q && !ret_pipe_ch1_q;
    assign h2c_c1_wr_en      = ret_pipe_val_q && !u_stream_q &&  ret_pipe_ch1_q;
    assign h2c_wr_data       = ret_pipe_q;
    assign m_axis_h2c_tvalid = ret_pipe_val_q &&  u_stream_q;
    assign m_axis_h2c_tdata  = ret_pipe_q;
    assign m_axis_h2c_tkeep  = 32'hFFFF_FFFF;
    assign m_axis_h2c_tlast  = ret_pipe_last_q;

    // =========================================================================
    // 6. 125 MHz Dual-Beat 256-bit DMA Master Engine (32x256B H2C + Dynamic 128/256B C2H)
    // =========================================================================
    (* ASYNC_REG = "TRUE" *) reg start_u1 = 1'b0, start_u2 = 1'b0;
    reg start_u_prev        = 1'b0;
    reg u_start_fire_q      = 1'b0;
    reg u_start_bme_abort_q = 1'b0;
    reg u_start_dir_q       = 1'b0;
    reg u_cmd_lb_q          = 1'b0;
    reg u_cmd_addr_is64_q   = 1'b0;
    reg [1:0] u_chsel_q     = 2'd0;

    localparam [5:0] U_IDLE_OH     = 6'b00_0001;
    localparam [5:0] U_H2C_RUN_OH  = 6'b00_0010;
    localparam [5:0] U_C2H_RUN_OH  = 6'b00_0100;
    localparam [5:0] U_C2H_HDR_OH  = 6'b00_1000;
    localparam [5:0] U_C2H_BODY_OH = 6'b01_0000;
    localparam [5:0] U_C2H_LAST_OH = 6'b10_0000;

    (* fsm_encoding = "none" *) reg [5:0] u_state_q = U_IDLE_OH;
    reg [25:0] u_host_addr_lo_q    = 26'd0;
    reg [31:0] u_host_addr_hi_q    = 32'd0;
    reg        u_addr_is64_q       = 1'b0;
    reg [17:0] u_bursts_rem_q      = 18'd0;
    reg [17:0] u_bursts_ret_q      = 18'd0;
    reg        u_bursts_rem_zero_q = 1'b1;
    reg        u_bursts_rem_ge4_q  = 1'b0;
    reg        u_bursts_rem_ge8_q  = 1'b0;
    reg        u_bursts_ret_zero_q = 1'b1;
    reg [3:0]  u_issue_tag_q       = 4'd0;
    reg        u_tx_idle_q         = 1'b1;

    // C2H MWr packet state
    reg        u_c2h_is64_q        = 1'b0;
    reg [2:0]  u_c2h_pkt_bursts_q  = 3'd2;
    reg [3:0]  u_c2h_words_rem_q   = 4'd0;
    reg        u_c2h_cur_ch1_q     = 1'b0;
    reg        u_c2h_word_half_q   = 1'b0;
    reg [127:0] u_c2h_carry128_q   = 128'd0;

    wire st_idle     = u_state_q[0];
    wire st_h2c_run  = u_state_q[1];
    wire st_c2h_run  = u_state_q[2];
    wire st_c2h_hdr  = u_state_q[3];
    wire st_c2h_body = u_state_q[4];
    wire st_c2h_last = u_state_q[5];

    // Strict 4 KiB page boundary & dynamic MPS / MRRS burst clamp (H2C 1..8 x 64B = up to 512B; C2H 1..4)
    wire [3:0]  dist_cap_b8    = (u_host_addr_lo_q[5:3] == 3'b111 && u_host_addr_lo_q[2:0] != 3'b000)
                               ? (4'd8 - {1'b0, u_host_addr_lo_q[2:0]})
                               : 4'd8;
    wire [3:0]  rem_cap_b8     = u_bursts_rem_ge8_q ? 4'd8 : {1'b0, u_bursts_rem_q[2:0]};
    wire [3:0]  max_mrd_b      = u_lb_mode_q ? 4'd4
                               : (!u_mps_256_q || u_mrrs_code_q == 3'd0) ? 4'd2
                               : (u_mrrs_code_q == 3'd1) ? 4'd4
                               : 4'd8;
    wire [3:0]  h2c_req_b      = min3_b4(max_mrd_b, rem_cap_b8, dist_cap_b8);

    wire [2:0]  dist_cap_b     = (u_host_addr_lo_q[5:2] == 4'b1111 && u_host_addr_lo_q[1:0] != 2'b00)
                               ? (3'd4 - {1'b0, u_host_addr_lo_q[1:0]})
                               : 3'd4;
    wire [2:0]  rem_cap_b      = u_bursts_rem_ge4_q ? 3'd4 : {1'b0, u_bursts_rem_q[1:0]};
    wire [2:0]  max_mwr_b      = (u_lb_mode_q || u_mps_256_q) ? 3'd4 : 3'd2;
    wire [2:0]  c2h_pkt_raw_b  = min3_b(max_mwr_b, rem_cap_b, dist_cap_b);
    // Decompose 3-burst (192B) C2H MWr into 2+1 so single-channel never waits for ge8 (8 words vs 6!)
    wire [2:0]  c2h_pkt_b      = (c2h_pkt_raw_b == 3'd3) ? 3'd2 : c2h_pkt_raw_b;

    // Check C2H FIFO readiness for full c2h_pkt_b packet (zero mid-TLP bubbles!)
    wire c2h_dual_mode  = (u_chsel_q == 2'd2);
    wire c2h_active_ge2 = u_c2h_cur_ch1_q ? c2h_c1_rd_ge2 : c2h_c0_rd_ge2;
    wire c2h_active_ge4 = u_c2h_cur_ch1_q ? c2h_c1_rd_ge4 : c2h_c0_rd_ge4;
    wire c2h_active_ge8 = u_c2h_cur_ch1_q ? c2h_c1_rd_ge8 : c2h_c0_rd_ge8;
    reg  c2h_pkt_ready;
    always @* begin
        case (c2h_pkt_b)
            3'd1:    c2h_pkt_ready = c2h_active_ge2;
            3'd2:    c2h_pkt_ready = c2h_dual_mode ? (c2h_c0_rd_ge2 && c2h_c1_rd_ge2) : c2h_active_ge4;
            default: c2h_pkt_ready = c2h_dual_mode ? (c2h_c0_rd_ge4 && c2h_c1_rd_ge4) : c2h_active_ge8;
        endcase
    end

    wire u_tx_free        = tx_s_ready_q;
    wire h2c_tag_free     = !u_tag_busy_q[u_issue_tag_q];
    wire h2c_can_issue    = !u_h2c_abort_q && !u_bursts_rem_zero_q && h2c_tag_free && u_tx_free;
    wire h2c_all_done     = (u_h2c_abort_q || (u_bursts_rem_zero_q && u_bursts_ret_zero_q))
                         && !ret_s1_val_q && !ret_pipe_val_q && !dma_tx_tvalid_q && u_tx_idle_q;
    wire c2h_all_done     = u_bursts_rem_zero_q && !dma_tx_tvalid_q && u_tx_idle_q;
    wire c2h_beat_ok      = !u_stream_q || s_axis_c2h_tvalid;
    wire c2h_step         = u_tx_free && c2h_beat_ok;
    wire c2h_ready_eff    = u_stream_q ? s_axis_c2h_tvalid : c2h_pkt_ready;
    wire c2h_go_hdr       = !u_bursts_rem_zero_q && c2h_ready_eff;
    wire c2h_chain_hdr    = st_c2h_last && u_tx_free && !u_bursts_rem_zero_q && c2h_ready_eff;

    wire c2h_pop_now      = c2h_step && (st_c2h_hdr || st_c2h_body);
    assign c2h_c0_rd_en   = c2h_pop_now && !u_stream_q && !u_c2h_cur_ch1_q;
    assign c2h_c1_rd_en   = c2h_pop_now && !u_stream_q &&  u_c2h_cur_ch1_q;
    assign s_axis_c2h_tready = u_tx_free && u_stream_q && (st_c2h_hdr || st_c2h_body);

    wire [255:0] c2h_raw256 = u_stream_q ? s_axis_c2h_tdata : (u_c2h_cur_ch1_q ? c2h_c1_rd_data : c2h_c0_rd_data);
    wire [31:0] c2h_d0 = bswap32(c2h_raw256[31:0]);
    wire [31:0] c2h_d1 = bswap32(c2h_raw256[63:32]);
    wire [31:0] c2h_d2 = bswap32(c2h_raw256[95:64]);
    wire [31:0] c2h_d3 = bswap32(c2h_raw256[127:96]);
    wire [31:0] c2h_d4 = bswap32(c2h_raw256[159:128]);
    wire [31:0] c2h_d5 = bswap32(c2h_raw256[191:160]);
    wire [31:0] c2h_d6 = bswap32(c2h_raw256[223:192]);
    wire [31:0] c2h_d7 = bswap32(c2h_raw256[255:224]);

    wire [3:0]  addr_step_b  = st_h2c_run ? h2c_req_b : {1'b0, u_c2h_pkt_bursts_q};
    wire        u_addr_step  = u_tx_free && ((st_h2c_run && !u_h2c_abort_q && !u_bursts_rem_zero_q && h2c_tag_free) || (st_c2h_hdr && c2h_beat_ok));
    wire [26:0] addr_lo_sum  = {1'b0, u_host_addr_lo_q} + {23'd0, addr_step_b};
    wire [17:0] bursts_sub   = u_bursts_rem_q - {14'd0, addr_step_b};

    wire [3:0]  ret_ptr_p1   = ret_ptr_q + 4'd1;
    wire        ret_room_ok  = u_stream_q ? 1'b1 : (h2c_c0_wr_room_ge16 && h2c_c1_wr_room_ge16);
    wire        ret_cur_ch1  = (u_chsel_q == 2'd1) || ((u_chsel_q == 2'd2) && ret_burst_par_q);
    wire [17:0] u_bursts_ret_after = u_bursts_ret_q - {14'd0, slot_exp_bursts_q[ret_ptr_q]};

    wire [5:0] u_state_next;
    assign u_state_next[0] = (st_idle && !(u_start_fire_q && !u_start_bme_abort_q))
                          || (st_h2c_run && h2c_all_done)
                          || (st_c2h_run && c2h_all_done);
    assign u_state_next[1] = (st_idle && u_start_fire_q && !u_start_bme_abort_q && !u_start_dir_q)
                          || (st_h2c_run && !h2c_all_done);
    assign u_state_next[2] = (st_idle && u_start_fire_q && !u_start_bme_abort_q && u_start_dir_q)
                          || (st_c2h_run && !c2h_all_done && !c2h_go_hdr)
                          || (st_c2h_last && u_tx_free && !c2h_chain_hdr);
    assign u_state_next[3] = (st_c2h_run && c2h_go_hdr)
                          || c2h_chain_hdr
                          || (st_c2h_hdr && !c2h_step);
    assign u_state_next[4] = (st_c2h_hdr && c2h_step)
                          || (st_c2h_body && !(c2h_step && (u_c2h_words_rem_q == 4'd1)));
    assign u_state_next[5] = (st_c2h_body && c2h_step && (u_c2h_words_rem_q == 4'd1))
                          || (st_c2h_last && !u_tx_free);

    wire [15:0] h2c_tag_set_mask = (st_h2c_run && h2c_can_issue) ? (16'd1 << u_issue_tag_q) : 16'd0;
    wire [15:0] ret_tag_clr_mask = (ret_slot_last && ret_adv) ? (16'd1 << ret_ptr_q) : 16'd0;
    wire [15:0] cpl_done_set_m   = p3_done_pulse_q ? (16'd1 << p3_done_slot_q) : 16'd0;

    integer si, rbi;

    always @(posedge user_clk) begin
        if (!u_rst_b_n_q) begin
            start_u1            <= 1'b0;
            start_u2            <= 1'b0;
            start_u_prev        <= 1'b0;
            u_start_fire_q      <= 1'b0;
            u_start_bme_abort_q <= 1'b0;
            u_start_dir_q       <= 1'b0;
            u_cmd_lb_q          <= 1'b0;
            u_cmd_addr_is64_q   <= 1'b0;
            u_chsel_q           <= 2'd0;
            u_state_q           <= U_IDLE_OH;
            u_lb_mode_q         <= 1'b0;
            u_ext_rx_en_q       <= 1'b1;
            u_split_q           <= 1'b0;
            u_addr_is64_q       <= 1'b0;
            u_bursts_rem_q      <= 18'd0;
            u_bursts_ret_q      <= 18'd0;
            u_bursts_rem_zero_q <= 1'b1;
            u_bursts_rem_ge4_q  <= 1'b0;
            u_bursts_rem_ge8_q  <= 1'b0;
            u_bursts_ret_zero_q <= 1'b1;
            u_issue_tag_q       <= 4'd0;
            u_tx_idle_q         <= 1'b1;
            u_c2h_is64_q        <= 1'b0;
            u_c2h_pkt_bursts_q  <= 3'd2;
            u_c2h_words_rem_q   <= 4'd0;
            u_c2h_cur_ch1_q     <= 1'b0;
            u_c2h_word_half_q   <= 1'b0;
            u_tag_busy_q        <= 16'd0;
            u_slot_done_q       <= 16'd0;
            slot_addr_b6_q      <= 16'd0;
            cpl_pkt_bad_q       <= 1'b0;
            u_h2c_abort_q       <= 1'b0;
            u_cpl_wdog_q        <= {CPL_WDOG_BITS{1'b0}};
            p2_vld_q            <= 1'b0;
            p2_done_pulse_q     <= 1'b0;
            p2_done_slot_q      <= 4'd0;
            p3_done_pulse_q     <= 1'b0;
            p3_done_slot_q      <= 4'd0;
            dma_tx_tvalid_q     <= 1'b0;
            u_done_tog_q        <= 1'b0;
            u_err_bme_q         <= 1'b0;
            u_err_cpl_q         <= 1'b0;
            u_cycles_q          <= 32'd0;
            u_cycles_sat_q      <= 1'b0;
            u_err_cnt_q         <= 32'd0;
            cpl_in_pkt_in_q     <= 1'b0;
            cpl_p1_vld_q        <= 1'b0;
            cpl_p1_is_b0_q      <= 1'b0;
            cpl_p1_has_b1_q     <= 1'b0;
            cpl_p1_last_q       <= 1'b0;
            rb_we_q             <= 8'd0;
            ret_state_q         <= RET_IDLE;
            ret_ptr_q           <= 4'd0;
            ret_row_q           <= 4'd0;
            ret_rows_rem_q      <= 5'd0;
            ret_burst_par_q     <= 1'b0;
            ret_s1_val_q        <= 1'b0;
            ret_s1_ch1_q        <= 1'b0;
            ret_s1_last_q       <= 1'b0;
            ret_is_final_slot_q <= 1'b0;
            ret_pipe_val_q      <= 1'b0;
            ret_pipe_ch1_q      <= 1'b0;
            ret_pipe_last_q     <= 1'b0;
            u_stream_q          <= 1'b0;
            for (si = 0; si < 16; si = si + 1) begin
                slot_rcvd_dw_q[si]    <= 8'd0;
                slot_exp_bursts_q[si] <= 4'd1;
            end
        end else begin
            start_u1  <= sys_start_tog;
            start_u2  <= start_u1;
            u_state_q <= u_state_next;

            if (st_idle && !u_start_fire_q && (start_u2 != start_u_prev)) begin
                start_u_prev        <= start_u2;
                u_start_fire_q      <= 1'b1;
                u_start_bme_abort_q <= !cmd_lb_q && !u_bme_q;
                u_start_dir_q       <= cmd_dir_q;
                u_cmd_lb_q          <= cmd_lb_q;
                u_cmd_addr_is64_q   <= (cmd_host_q[63:32] != 32'd0);
            end else begin
                u_start_fire_q <= 1'b0;
            end

            // RX CplD P0 -> P1 capture
            if (st_idle && u_start_fire_q) begin
                cpl_in_pkt_in_q <= 1'b0;
                cpl_p1_vld_q    <= 1'b0;
                cpl_p1_is_b0_q  <= 1'b0;
                cpl_p1_has_b1_q <= 1'b0;
                cpl_p1_last_q   <= 1'b0;
            end else begin
                cpl_p1_vld_q    <= cpl_rx_vld;
                cpl_p1_is_b0_q  <= !cpl_in_pkt_in_q;
                cpl_p1_has_b1_q <= cpl_rx_has_b1;
                cpl_p1_last_q   <= cpl_rx_ends;
                if (cpl_rx_vld)
                    cpl_in_pkt_in_q <= !cpl_rx_ends;
            end

            p2_vld_q        <= p1_wr_ok;
            p2_done_pulse_q <= p1_slot_fin;
            p2_done_slot_q  <= p1_slot;
            rb_we_q         <= rb_we;
            p3_done_pulse_q <= p2_done_pulse_q;
            p3_done_slot_q  <= p2_done_slot_q;

            if (cpl_p1_vld_q) begin
                if (cpl_p1_is_b0_q)
                    cpl_pkt_bad_q <= !p1_b0_ok && !cpl_p1_last_q;
                else if (cpl_p1_last_q)
                    cpl_pkt_bad_q <= 1'b0;
            end

            if (p1_err_b0) begin
                u_err_cpl_q <= 1'b1;
                u_err_cnt_q <= u_err_cnt_q + 32'd1;
                if (st_h2c_run)
                    u_h2c_abort_q <= 1'b1;
            end

            // Completion timeout watchdog (active while waiting on outstanding H2C tags)
            if (!st_h2c_run || (u_tag_busy_q == 16'd0) || cpl_p1_vld_q || u_h2c_abort_q) begin
                u_cpl_wdog_q <= {CPL_WDOG_BITS{1'b0}};
            end else if (&u_cpl_wdog_q) begin
                u_cpl_wdog_q  <= {CPL_WDOG_BITS{1'b0}};
                u_err_cpl_q   <= 1'b1;
                u_err_cnt_q   <= u_err_cnt_q + 32'd1;
                u_h2c_abort_q <= 1'b1;
            end else begin
                u_cpl_wdog_q <= u_cpl_wdog_q + {{(CPL_WDOG_BITS-1){1'b0}}, 1'b1};
            end

            if (u_start_fire_q) begin
                for (si = 0; si < 16; si = si + 1)
                    slot_rcvd_dw_q[si] <= 8'd0;
                u_tag_busy_q   <= 16'd0;
                u_slot_done_q  <= 16'd0;
                slot_addr_b6_q <= 16'd0;
                cpl_pkt_bad_q  <= 1'b0;
                u_h2c_abort_q  <= 1'b0;
                u_cpl_wdog_q   <= {CPL_WDOG_BITS{1'b0}};
            end else begin
                if (p1_wr_ok)
                    slot_rcvd_dw_q[p1_slot] <= p1_new_rcvd;
                if (ret_slot_last && ret_adv)
                    slot_rcvd_dw_q[ret_ptr_q] <= 8'd0;

                if (st_h2c_run && h2c_can_issue) begin
                    slot_exp_bursts_q[u_issue_tag_q] <= h2c_req_b;
                    slot_addr_b6_q[u_issue_tag_q]    <= u_host_addr_lo_q[0];
                end

                u_tag_busy_q  <= (u_tag_busy_q  & ~ret_tag_clr_mask) | h2c_tag_set_mask;
                u_slot_done_q <= (u_slot_done_q & ~ret_tag_clr_mask) | cpl_done_set_m;
            end

            u_tx_idle_q <= !dma_tx_tvalid_q && !out_tx_tvalid_q && !skid_tx_tvalid_q
                        && (u_lb_mode_q || (!pci_tx_out_tvalid_q && !pci_tx_skid_tvalid_q));

            if (tx_s_ready_q)
                dma_tx_tvalid_q <= (st_h2c_run && !u_h2c_abort_q && !u_bursts_rem_zero_q && h2c_tag_free) || ((st_c2h_hdr || st_c2h_body) && c2h_beat_ok) || st_c2h_last;

            if (u_start_fire_q) begin
                u_bursts_rem_q      <= cmd_bursts_q;
                u_bursts_rem_zero_q <= (cmd_bursts_q == 18'd0);
                u_bursts_rem_ge4_q  <= (|cmd_bursts_q[17:2]);
                u_bursts_rem_ge8_q  <= (|cmd_bursts_q[17:3]);
            end else if (u_addr_step) begin
                u_bursts_rem_q      <= bursts_sub;
                u_bursts_rem_zero_q <= (u_bursts_rem_q[17:4] == 14'd0) && (u_bursts_rem_q[3:0] == addr_step_b);
                u_bursts_rem_ge4_q  <= (|u_bursts_rem_q[17:4]) || ({1'b0, u_bursts_rem_q[3:0]} >= (5'd4 + {1'b0, addr_step_b}));
                u_bursts_rem_ge8_q  <= (|u_bursts_rem_q[17:4]) || ({1'b0, u_bursts_rem_q[3:0]} >= (5'd8 + {1'b0, addr_step_b}));
            end

            u_cycles_sat_q <= (&u_cycles_q[31:4]);
            if (!st_idle && !u_cycles_sat_q)
                u_cycles_q <= u_cycles_q + 32'd1;

            // 256-bit Retire pipeline (2-state zero-bubble slot chaining -> h2c_c0/c1 FIFOs or AXIS-256)
            if (ret_adv) begin
                ret_pipe_val_q  <= ret_s1_val_q;
                ret_pipe_ch1_q  <= ret_s1_ch1_q;
                ret_pipe_last_q <= ret_s1_last_q;

                if (u_h2c_abort_q) begin
                    ret_s1_val_q  <= 1'b0;
                    ret_s1_last_q <= 1'b0;
                    ret_state_q   <= RET_IDLE;
                end else case (ret_state_q)
                    RET_IDLE: begin
                        ret_s1_val_q  <= 1'b0;
                        ret_s1_last_q <= 1'b0;
                        if (u_slot_done_q[ret_ptr_q] && ret_room_ok) begin
                            ret_row_q           <= 4'd0;
                            ret_rows_rem_q      <= {slot_exp_bursts_q[ret_ptr_q], 1'b0};
                            ret_is_final_slot_q <= (u_bursts_ret_q == {14'd0, slot_exp_bursts_q[ret_ptr_q]});
                            ret_state_q         <= RET_READ;
                        end
                    end
                    RET_READ: begin
                        ret_s1_val_q   <= 1'b1;
                        ret_s1_ch1_q   <= ret_cur_ch1;
                        ret_s1_last_q  <= ret_is_final_slot_q && (ret_rows_rem_q == 5'd1);
                        if (ret_row_q[0])
                            ret_burst_par_q <= ~ret_burst_par_q;
                        if (ret_rows_rem_q == 5'd1) begin
                            ret_ptr_q           <= ret_ptr_p1;
                            u_bursts_ret_q      <= u_bursts_ret_after;
                            u_bursts_ret_zero_q <= (u_bursts_ret_q == {14'd0, slot_exp_bursts_q[ret_ptr_q]});
                            if (u_slot_done_q[ret_ptr_p1] && ret_room_ok) begin
                                ret_row_q           <= 4'd0;
                                ret_rows_rem_q      <= {slot_exp_bursts_q[ret_ptr_p1], 1'b0};
                                ret_is_final_slot_q <= (u_bursts_ret_after == {14'd0, slot_exp_bursts_q[ret_ptr_p1]});
                                ret_state_q         <= RET_READ;
                            end else begin
                                ret_state_q <= RET_IDLE;
                            end
                        end else begin
                            ret_row_q      <= ret_row_q + 4'd1;
                            ret_rows_rem_q <= ret_rows_rem_q - 5'd1;
                        end
                    end
                endcase
            end

            if (st_idle && u_start_fire_q) begin
                u_lb_mode_q         <= u_cmd_lb_q;
                u_ext_rx_en_q       <= !u_cmd_lb_q;
                u_split_q           <= cmd_split_q;
                u_chsel_q           <= cmd_chsel_q;
                u_stream_q          <= cmd_stream_q;
                u_addr_is64_q       <= u_cmd_addr_is64_q;
                u_bursts_ret_q      <= cmd_bursts_q;
                u_bursts_ret_zero_q <= (cmd_bursts_q == 18'd0);
                u_issue_tag_q       <= 4'd0;
                ret_ptr_q           <= 4'd0;
                ret_burst_par_q     <= 1'b0;
                u_c2h_cur_ch1_q     <= (cmd_chsel_q == 2'd1);
                u_c2h_word_half_q   <= 1'b0;
                u_cycles_q          <= 32'd0;
                u_cycles_sat_q      <= 1'b0;
                u_err_bme_q         <= 1'b0;
                u_err_cpl_q         <= 1'b0;
                u_err_cnt_q         <= 32'd0;

                if (u_start_bme_abort_q) begin
                    u_err_bme_q  <= 1'b1;
                    u_err_cnt_q  <= 32'd1;
                    u_done_tog_q <= ~u_done_tog_q;
                end
            end

            if (st_h2c_run) begin
                if (h2c_can_issue)
                    u_issue_tag_q <= u_issue_tag_q + 4'd1;
                if (h2c_all_done)
                    u_done_tog_q <= ~u_done_tog_q;
            end

            if (st_c2h_run) begin
                if (c2h_all_done) begin
                    u_done_tog_q <= ~u_done_tog_q;
                end else if (c2h_go_hdr) begin
                    u_c2h_is64_q       <= u_addr_is64_q;
                    u_c2h_pkt_bursts_q <= c2h_pkt_b;
                    u_c2h_words_rem_q  <= {c2h_pkt_b, 1'b0} - 4'd1;
                end
            end

            if (st_c2h_hdr && c2h_step) begin
                u_c2h_word_half_q <= 1'b1;
            end

            if (st_c2h_body && c2h_step) begin
                u_c2h_words_rem_q <= u_c2h_words_rem_q - 4'd1;
                if (u_c2h_word_half_q) begin
                    u_c2h_word_half_q <= 1'b0;
                    if (c2h_dual_mode)
                        u_c2h_cur_ch1_q <= ~u_c2h_cur_ch1_q;
                end else begin
                    u_c2h_word_half_q <= 1'b1;
                end
            end

            if (c2h_chain_hdr) begin
                u_c2h_is64_q       <= u_addr_is64_q;
                u_c2h_pkt_bursts_q <= c2h_pkt_b;
                u_c2h_words_rem_q  <= {c2h_pkt_b, 1'b0} - 4'd1;
            end

            if (u_addr_step && addr_lo_sum[26]) begin
                u_addr_is64_q <= 1'b1;
            end
        end
    end

    // Reset-less wide datapath block (0 LUTs from bank_mem -> ret_pipe_q; clean dual-beat TX packing)
    always @(posedge user_clk) begin
        cpl_p1_t0_q <= cpl_rx_tdata0;
        cpl_p1_t1_q <= cpl_rx_tdata1;
        if (ret_adv)
            ret_pipe_q <= rb_rdata256;

        p2_slot_q    <= p1_slot;
        p2_base_dw_q <= p1_base_dw;
        p2_n_tot_q   <= p1_n_tot;
        for (rbi = 0; rbi < 8; rbi = rbi + 1) begin
            p2_dw_q[rbi]    <= p1_dw[rbi];
            rb_waddr_q[rbi] <= rb_waddr[rbi];
            rb_wdata_q[rbi] <= rb_wdata[rbi];
        end

        if (cpl_p1_vld_q && !cpl_p1_last_q) begin
            cpl_slot_q   <= p1_slot;
            cpl_dw_idx_q <= p1_base_dw + {2'b00, p1_n_tot};
            cpl_rem_dw_q <= p1_rem_next;
        end

        if (u_start_fire_q) begin
            u_host_addr_lo_q <= cmd_host_q[31:6];
            u_host_addr_hi_q <= cmd_host_q[63:32];
        end else if (u_addr_step) begin
            u_host_addr_lo_q <= addr_lo_sum[25:0];
            if (addr_lo_sum[26])
                u_host_addr_hi_q <= u_host_addr_hi_q + 32'd1;
        end

        if (tx_s_ready_q) begin
            if (st_h2c_run) begin
                if (!u_addr_is64_q) begin
                    dma_tx_tdata0_q <= {
                        32'd0,
                        {u_host_addr_lo_q, 6'd0},
                        {u_req_id_q, 4'b0000, u_issue_tag_q, 4'hF, 4'hF},
                        {1'b0, FT_MRD32, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, {2'b00, h2c_req_b, 4'b0000}}
                    };
                    dma_tx_tkeep0_q <= 16'h0FFF;
                end else begin
                    dma_tx_tdata0_q <= {
                        {u_host_addr_lo_q, 6'd0},
                        u_host_addr_hi_q,
                        {u_req_id_q, 4'b0000, u_issue_tag_q, 4'hF, 4'hF},
                        {1'b0, FT_MRD64, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, {2'b00, h2c_req_b, 4'b0000}}
                    };
                    dma_tx_tkeep0_q <= 16'hFFFF;
                end
                dma_tx_tlast0_q <= 1'b1;
                dma_tx_has_b1_q <= 1'b0;
                dma_tx_tdata1_q <= 128'd0;
                dma_tx_tkeep1_q <= 16'd0;
                dma_tx_tlast1_q <= 1'b0;
            end else if (st_c2h_hdr && c2h_beat_ok) begin
                u_c2h_carry128_q <= {c2h_d7, c2h_d6, c2h_d5, c2h_d4};
                if (!u_c2h_is64_q) begin
                    dma_tx_tdata0_q <= {
                        c2h_d0,
                        {u_host_addr_lo_q, 6'd0},
                        {u_req_id_q, 8'h00, 4'hF, 4'hF},
                        {1'b0, FT_MWR32, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, {3'b000, u_c2h_pkt_bursts_q, 4'b0000}}
                    };
                    dma_tx_tdata1_q <= {c2h_d4, c2h_d3, c2h_d2, c2h_d1};
                end else begin
                    dma_tx_tdata0_q <= {
                        {u_host_addr_lo_q, 6'd0},
                        u_host_addr_hi_q,
                        {u_req_id_q, 8'h00, 4'hF, 4'hF},
                        {1'b0, FT_MWR64, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, {3'b000, u_c2h_pkt_bursts_q, 4'b0000}}
                    };
                    dma_tx_tdata1_q <= {c2h_d3, c2h_d2, c2h_d1, c2h_d0};
                end
                dma_tx_tkeep0_q <= 16'hFFFF;
                dma_tx_tlast0_q <= 1'b0;
                dma_tx_has_b1_q <= 1'b1;
                dma_tx_tkeep1_q <= 16'hFFFF;
                dma_tx_tlast1_q <= 1'b0;
            end else if (st_c2h_body && c2h_beat_ok) begin
                u_c2h_carry128_q <= {c2h_d7, c2h_d6, c2h_d5, c2h_d4};
                if (!u_c2h_is64_q) begin
                    dma_tx_tdata0_q <= {c2h_d0, u_c2h_carry128_q[127:32]};
                    dma_tx_tdata1_q <= {c2h_d4, c2h_d3, c2h_d2, c2h_d1};
                end else begin
                    dma_tx_tdata0_q <= u_c2h_carry128_q;
                    dma_tx_tdata1_q <= {c2h_d3, c2h_d2, c2h_d1, c2h_d0};
                end
                dma_tx_tkeep0_q <= 16'hFFFF;
                dma_tx_tlast0_q <= 1'b0;
                dma_tx_has_b1_q <= 1'b1;
                dma_tx_tkeep1_q <= 16'hFFFF;
                dma_tx_tlast1_q <= 1'b0;
            end else if (st_c2h_last) begin
                // st_c2h_last: flush final carry beat (tlast0=1, has_b1=0)
                if (!u_c2h_is64_q) begin
                    dma_tx_tdata0_q <= {32'd0, u_c2h_carry128_q[127:32]};
                    dma_tx_tkeep0_q <= 16'h0FFF;
                end else begin
                    dma_tx_tdata0_q <= u_c2h_carry128_q;
                    dma_tx_tkeep0_q <= 16'hFFFF;
                end
                dma_tx_tlast0_q <= 1'b1;
                dma_tx_has_b1_q <= 1'b0;
                dma_tx_tdata1_q <= 128'd0;
                dma_tx_tkeep1_q <= 16'd0;
                dma_tx_tlast1_q <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 7. 100 MHz Decoupled Dual-Channel Pipelined DDR3-800 Streamer (3.20 GB/s!)
    //    CH0 & CH1 run 100% independently in parallel with up to 16 reads in flight/ch.
    // =========================================================================
    localparam [1:0] S_IDLE   = 2'd0;
    localparam [1:0] S_H2C    = 2'd1;
    localparam [1:0] S_C2H    = 2'd2;
    localparam [1:0] S_WAIT_U = 2'd3;

    (* fsm_encoding = "binary" *) reg [1:0] s_state_q = S_IDLE;
    reg [24:0] c0_ddr_addr_q    = 25'd0;
    reg [24:0] c1_ddr_addr_q    = 25'd0;
    reg [17:0] c0_iss_rem_q     = 18'd0;
    reg [17:0] c1_iss_rem_q     = 18'd0;
    reg        c0_iss_is_one_q  = 1'b0;
    reg        c1_iss_is_one_q  = 1'b0;
    reg        c0_iss_zero_q    = 1'b1;
    reg        c1_iss_zero_q    = 1'b1;
    reg [17:0] c0_done_rem_q    = 18'd0;
    reg [17:0] c1_done_rem_q    = 18'd0;
    reg        c0_done_is_one_q = 1'b0;
    reg        c1_done_is_one_q = 1'b0;
    reg        c0_done_zero_q   = 1'b1;
    reg        c1_done_zero_q   = 1'b1;
    reg [17:0] c0_done_q        = 18'd0;
    reg [17:0] c1_done_q        = 18'd0;
    reg [1:0]  c0_h2c_bidx_q    = 2'd0;
    reg [1:0]  c1_h2c_bidx_q    = 2'd0;
    reg        c0_wire_half_q   = 1'b0;
    reg        c1_wire_half_q   = 1'b0;
    reg [4:0]  c0_rd_inflight_q = 5'd0;
    reg [4:0]  c1_rd_inflight_q = 5'd0;
    reg [127:0] c0_rd_lo_q      = 128'd0;
    reg [127:0] c1_rd_lo_q      = 128'd0;
    reg        s_u_done_seen_q  = 1'b0;
    reg [3:0]  abort_drain_cnt_q = 4'd0;

    wire c0_can_accept = !o_c0_dma_stb || !i_c0_dma_stall;
    wire c1_can_accept = !o_c1_dma_stb || !i_c1_dma_stall;
    wire s_h2c_abort_drain = (s_state_q == S_H2C) && s_u_done_seen_q && o_err_cpl;

    // Independent H2C beat pumps (128b/cycle per channel = 3.20 GB/s dual!)
    wire c0_h2c_beat_fire = (s_state_q == S_H2C) && !s_h2c_abort_drain && !cmd_wire_q && !c0_iss_zero_q && h2c_c0_rd_valid && c0_can_accept;
    wire c1_h2c_beat_fire = (s_state_q == S_H2C) && !s_h2c_abort_drain && !cmd_wire_q && !c1_iss_zero_q && h2c_c1_rd_valid && c1_can_accept;
    wire c0_h2c_wire_pop  = (s_state_q == S_H2C) && !s_h2c_abort_drain &&  cmd_wire_q && !c0_done_zero_q && h2c_c0_rd_valid;
    wire c1_h2c_wire_pop  = (s_state_q == S_H2C) && !s_h2c_abort_drain &&  cmd_wire_q && !c1_done_zero_q && h2c_c1_rd_valid;

    assign h2c_c0_rd_en = (c0_h2c_beat_fire && c0_h2c_bidx_q[0]) || c0_h2c_wire_pop || (s_h2c_abort_drain && h2c_c0_rd_valid);
    assign h2c_c1_rd_en = (c1_h2c_beat_fire && c1_h2c_bidx_q[0]) || c1_h2c_wire_pop || (s_h2c_abort_drain && h2c_c1_rd_valid);

    // Independent pipelined C2H readers (up to 16 outstanding reads per channel simultaneously!)
    wire c0_c2h_issue = (s_state_q == S_C2H) && !cmd_wire_q && !c0_iss_zero_q
                     && c0_can_accept && (c0_rd_inflight_q < 5'd16) && c2h_c0_wr_room_ge64;
    wire c1_c2h_issue = (s_state_q == S_C2H) && !cmd_wire_q && !c1_iss_zero_q
                     && c1_can_accept && (c1_rd_inflight_q < 5'd16) && c2h_c1_wr_room_ge64;

    wire c0_c2h_wire_push = (s_state_q == S_C2H) && cmd_wire_q && !c0_done_zero_q && !c2h_c0_full;
    wire c1_c2h_wire_push = (s_state_q == S_C2H) && cmd_wire_q && !c1_done_zero_q && !c2h_c1_full;

    wire c0_rd_push_ddr = (s_state_q == S_C2H) && !cmd_wire_q && i_c0_dma_rd_valid && i_c0_dma_rd_bidx[0];
    wire c1_rd_push_ddr = (s_state_q == S_C2H) && !cmd_wire_q && i_c1_dma_rd_valid && i_c1_dma_rd_bidx[0];
    wire c0_rd_done_ddr = (s_state_q == S_C2H) && !cmd_wire_q && i_c0_dma_rd_valid && (i_c0_dma_rd_bidx == 2'd3);
    wire c1_rd_done_ddr = (s_state_q == S_C2H) && !cmd_wire_q && i_c1_dma_rd_valid && (i_c1_dma_rd_bidx == 2'd3);

    assign c2h_c0_wr_en = c0_rd_push_ddr || c0_c2h_wire_push;
    assign c2h_c1_wr_en = c1_rd_push_ddr || c1_c2h_wire_push;

    wire [31:0] wire_pat_c0 = {14'h2A00, c0_done_q};
    wire [31:0] wire_pat_c1 = {14'h2B00, c1_done_q};
    assign c2h_c0_wr_data = cmd_wire_q ? {8{wire_pat_c0}} : {i_c0_dma_rd_data, c0_rd_lo_q};
    assign c2h_c1_wr_data = cmd_wire_q ? {8{wire_pat_c1}} : {i_c1_dma_rd_data, c1_rd_lo_q};

    // Reset-less pair capture for 128-bit -> 256-bit DDR3 read returns
    always @(posedge sys_clk) begin
        if (i_c0_dma_rd_valid && !i_c0_dma_rd_bidx[0])
            c0_rd_lo_q <= i_c0_dma_rd_data;
        if (i_c1_dma_rd_valid && !i_c1_dma_rd_bidx[0])
            c1_rd_lo_q <= i_c1_dma_rd_data;
    end

    wire [17:0] init_bursts      = (i_len_bytes[23:6] == 18'd0) ? 18'd1 : i_len_bytes[23:6];
    wire [18:0] init_bursts_p1   = {1'b0, init_bursts} + 19'd1;
    wire [17:0] init_c0_tgt      = (i_cmd_ch_sel == 2'd0) ? init_bursts
                                 : (i_cmd_ch_sel == 2'd1) ? 18'd0
                                 : init_bursts_p1[18:1];
    wire [17:0] init_c1_tgt      = (i_cmd_ch_sel == 2'd1) ? init_bursts
                                 : (i_cmd_ch_sel == 2'd0) ? 18'd0
                                 : {1'b0, init_bursts[17:1]};
    wire        len_hi_zero      = (i_len_bytes[23:8] == 16'd0);
    wire        init_is_1        = len_hi_zero && !i_len_bytes[7];
    wire        init_is_2        = len_hi_zero && (i_len_bytes[7:6] == 2'b10);
    wire        init_is_3        = len_hi_zero && (i_len_bytes[7:6] == 2'b11);
    wire        init_c0_zero     = (i_cmd_ch_sel == 2'd1);
    wire        init_c1_zero     = (i_cmd_ch_sel == 2'd0) || ((i_cmd_ch_sel != 2'd1) && init_is_1);
    wire        init_c0_one      = (i_cmd_ch_sel == 2'd0) ? init_is_1
                                 : (i_cmd_ch_sel == 2'd1) ? 1'b0
                                 : (init_is_1 || init_is_2);
    wire        init_c1_one      = (i_cmd_ch_sel == 2'd1) ? init_is_1
                                 : (i_cmd_ch_sel == 2'd0) ? 1'b0
                                 : (init_is_2 || init_is_3);

    wire c0_h2c_done_inc = cmd_wire_q ? (c0_h2c_wire_pop  && c0_wire_half_q) : i_c0_dma_wr_done;
    wire c1_h2c_done_inc = cmd_wire_q ? (c1_h2c_wire_pop  && c1_wire_half_q) : i_c1_dma_wr_done;
    wire c0_c2h_done_inc = cmd_wire_q ? (c0_c2h_wire_push && c0_wire_half_q) : c0_rd_done_ddr;
    wire c1_c2h_done_inc = cmd_wire_q ? (c1_c2h_wire_push && c1_wire_half_q) : c1_rd_done_ddr;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            sys_busy_q       <= 1'b0;
            sys_start_tog    <= 1'b0;
            o_done_sticky    <= 1'b0;
            o_err_bme_off    <= 1'b0;
            o_err_cpl        <= 1'b0;
            o_dma_cycles     <= 32'd0;
            o_dma_err_cnt    <= 32'd0;
            u_done_s1        <= 1'b0;
            u_done_s2        <= 1'b0;
            u_done_prev      <= 1'b0;
            bme_s1           <= 1'b0;
            bme_s2           <= 1'b0;
            tags_s1          <= 8'd0;
            tags_s2          <= 8'd0;
            s_state_q        <= S_IDLE;
            c0_ddr_addr_q    <= 25'd0;
            c1_ddr_addr_q    <= 25'd0;
            c0_iss_rem_q     <= 18'd0;
            c1_iss_rem_q     <= 18'd0;
            c0_iss_is_one_q  <= 1'b0;
            c1_iss_is_one_q  <= 1'b0;
            c0_iss_zero_q    <= 1'b1;
            c1_iss_zero_q    <= 1'b1;
            c0_done_rem_q    <= 18'd0;
            c1_done_rem_q    <= 18'd0;
            c0_done_is_one_q <= 1'b0;
            c1_done_is_one_q <= 1'b0;
            c0_done_zero_q   <= 1'b1;
            c1_done_zero_q   <= 1'b1;
            c0_done_q        <= 18'd0;
            c1_done_q        <= 18'd0;
            c0_h2c_bidx_q    <= 2'd0;
            c1_h2c_bidx_q    <= 2'd0;
            c0_wire_half_q   <= 1'b0;
            c1_wire_half_q   <= 1'b0;
            c0_rd_inflight_q <= 5'd0;
            c1_rd_inflight_q <= 5'd0;
            s_u_done_seen_q  <= 1'b0;
            abort_drain_cnt_q <= 4'd0;
            o_c0_dma_stb     <= 1'b0;
            o_c0_dma_we      <= 1'b0;
            o_c0_dma_bidx    <= 2'd0;
            o_c0_dma_addr    <= 25'd0;
            o_c0_dma_wdata   <= 128'd0;
            o_c1_dma_stb     <= 1'b0;
            o_c1_dma_we      <= 1'b0;
            o_c1_dma_bidx    <= 2'd0;
            o_c1_dma_addr    <= 25'd0;
            o_c1_dma_wdata   <= 128'd0;
        end else begin
            u_done_s1 <= u_done_tog_q;
            u_done_s2 <= u_done_s1;
            bme_s1    <= i_bus_master_en;
            bme_s2    <= bme_s1;
            tags_s1   <= u_tag_fold8;
            tags_s2   <= tags_s1;

            if (o_c0_dma_stb && !i_c0_dma_stall)
                o_c0_dma_stb <= 1'b0;
            if (o_c1_dma_stb && !i_c1_dma_stall)
                o_c1_dma_stb <= 1'b0;

            if (u_done_s2 != u_done_prev) begin
                u_done_prev     <= u_done_s2;
                s_u_done_seen_q <= 1'b1;
                o_err_bme_off   <= u_err_bme_q;
                o_err_cpl       <= u_err_cpl_q;
                o_dma_cycles    <= u_cycles_q;
                o_dma_err_cnt   <= u_err_cnt_q;
            end

            case (s_state_q)
                S_IDLE: begin
                    if (i_cmd_start && !sys_busy_q) begin
                        if (!i_cmd_loopback && !bme_s2) begin
                            o_done_sticky <= 1'b1;
                            o_err_bme_off <= 1'b1;
                            o_err_cpl     <= 1'b0;
                            o_dma_cycles  <= 32'd0;
                            o_dma_err_cnt <= 32'd1;
                        end else if (i_cmd_stream_bypass && !i_axis_present) begin
                            o_done_sticky <= 1'b1;
                            o_err_bme_off <= 1'b0;
                            o_err_cpl     <= 1'b1;
                            o_dma_cycles  <= 32'd0;
                            o_dma_err_cnt <= 32'd1;
                        end else begin
                            cmd_dir_q        <= i_cmd_dir;
                            cmd_lb_q         <= i_cmd_loopback;
                            cmd_chsel_q      <= i_cmd_ch_sel;
                            cmd_split_q      <= i_cmd_split_cpld;
                            cmd_wire_q       <= i_cmd_wire_only;
                            cmd_stream_q     <= i_cmd_stream_bypass;
                            cmd_host_q       <= {i_host_addr_hi, i_host_addr_lo};
                            cmd_bursts_q     <= init_bursts;
                            c0_ddr_addr_q    <= i_ddr_addr;
                            c1_ddr_addr_q    <= i_ddr_addr;
                            c0_iss_rem_q     <= init_c0_tgt;
                            c1_iss_rem_q     <= init_c1_tgt;
                            c0_iss_is_one_q  <= init_c0_one;
                            c1_iss_is_one_q  <= init_c1_one;
                            c0_iss_zero_q    <= init_c0_zero;
                            c1_iss_zero_q    <= init_c1_zero;
                            c0_done_rem_q    <= init_c0_tgt;
                            c1_done_rem_q    <= init_c1_tgt;
                            c0_done_is_one_q <= init_c0_one;
                            c1_done_is_one_q <= init_c1_one;
                            c0_done_zero_q   <= init_c0_zero;
                            c1_done_zero_q   <= init_c1_zero;
                            sys_busy_q       <= 1'b1;
                            o_done_sticky    <= 1'b0;
                            o_err_bme_off    <= 1'b0;
                            o_err_cpl        <= 1'b0;
                            c0_done_q        <= 18'd0;
                            c1_done_q        <= 18'd0;
                            c0_h2c_bidx_q    <= 2'd0;
                            c1_h2c_bidx_q    <= 2'd0;
                            c0_wire_half_q   <= 1'b0;
                            c1_wire_half_q   <= 1'b0;
                            c0_rd_inflight_q  <= 5'd0;
                            c1_rd_inflight_q  <= 5'd0;
                            s_u_done_seen_q   <= 1'b0;
                            abort_drain_cnt_q <= 4'd0;
                            sys_start_tog     <= ~sys_start_tog;
                            s_state_q        <= i_cmd_stream_bypass ? S_WAIT_U : (i_cmd_dir ? S_C2H : S_H2C);
                        end
                    end
                end

                S_H2C: begin
                    if (c0_h2c_beat_fire) begin
                        o_c0_dma_stb   <= 1'b1;
                        o_c0_dma_we    <= 1'b1;
                        o_c0_dma_bidx  <= c0_h2c_bidx_q;
                        o_c0_dma_addr  <= c0_ddr_addr_q;
                        o_c0_dma_wdata <= c0_h2c_bidx_q[0] ? h2c_c0_rd_data[255:128] : h2c_c0_rd_data[127:0];
                        c0_h2c_bidx_q  <= c0_h2c_bidx_q + 2'd1;
                        if (c0_h2c_bidx_q == 2'd3) begin
                            c0_ddr_addr_q   <= c0_ddr_addr_q + 25'd1;
                            c0_iss_rem_q    <= c0_iss_rem_q - 18'd1;
                            c0_iss_is_one_q <= (c0_iss_rem_q == 18'd2);
                            if (c0_iss_is_one_q)
                                c0_iss_zero_q <= 1'b1;
                        end
                    end
                    if (c1_h2c_beat_fire) begin
                        o_c1_dma_stb   <= 1'b1;
                        o_c1_dma_we    <= 1'b1;
                        o_c1_dma_bidx  <= c1_h2c_bidx_q;
                        o_c1_dma_addr  <= c1_ddr_addr_q;
                        o_c1_dma_wdata <= c1_h2c_bidx_q[0] ? h2c_c1_rd_data[255:128] : h2c_c1_rd_data[127:0];
                        c1_h2c_bidx_q  <= c1_h2c_bidx_q + 2'd1;
                        if (c1_h2c_bidx_q == 2'd3) begin
                            c1_ddr_addr_q   <= c1_ddr_addr_q + 25'd1;
                            c1_iss_rem_q    <= c1_iss_rem_q - 18'd1;
                            c1_iss_is_one_q <= (c1_iss_rem_q == 18'd2);
                            if (c1_iss_is_one_q)
                                c1_iss_zero_q <= 1'b1;
                        end
                    end
                    if (c0_h2c_wire_pop)
                        c0_wire_half_q <= ~c0_wire_half_q;
                    if (c1_h2c_wire_pop)
                        c1_wire_half_q <= ~c1_wire_half_q;

                    if (c0_h2c_done_inc && !c0_done_zero_q) begin
                        c0_done_q        <= c0_done_q + 18'd1;
                        c0_done_rem_q    <= c0_done_rem_q - 18'd1;
                        c0_done_is_one_q <= (c0_done_rem_q == 18'd2);
                        if (c0_done_is_one_q)
                            c0_done_zero_q <= 1'b1;
                    end
                    if (c1_h2c_done_inc && !c1_done_zero_q) begin
                        c1_done_q        <= c1_done_q + 18'd1;
                        c1_done_rem_q    <= c1_done_rem_q - 18'd1;
                        c1_done_is_one_q <= (c1_done_rem_q == 18'd2);
                        if (c1_done_is_one_q)
                            c1_done_zero_q <= 1'b1;
                    end

                    if (s_u_done_seen_q && o_err_cpl) begin
                        if (!h2c_c0_rd_valid && !h2c_c1_rd_valid && !o_c0_dma_stb && !o_c1_dma_stb) begin
                            if (abort_drain_cnt_q == 4'd15) begin
                                sys_busy_q        <= 1'b0;
                                o_done_sticky     <= 1'b1;
                                abort_drain_cnt_q <= 4'd0;
                                s_state_q         <= S_IDLE;
                            end else begin
                                abort_drain_cnt_q <= abort_drain_cnt_q + 4'd1;
                            end
                        end else begin
                            abort_drain_cnt_q <= 4'd0;
                        end
                    end else if (s_u_done_seen_q && (o_err_bme_off || (c0_done_zero_q && c1_done_zero_q))) begin
                        sys_busy_q    <= 1'b0;
                        o_done_sticky <= 1'b1;
                        s_state_q     <= S_IDLE;
                    end
                end

                S_C2H: begin
                    if (c0_c2h_issue) begin
                        o_c0_dma_stb    <= 1'b1;
                        o_c0_dma_we     <= 1'b0;
                        o_c0_dma_bidx   <= 2'd0;
                        o_c0_dma_addr   <= c0_ddr_addr_q;
                        c0_ddr_addr_q   <= c0_ddr_addr_q + 25'd1;
                        c0_iss_rem_q    <= c0_iss_rem_q - 18'd1;
                        c0_iss_is_one_q <= (c0_iss_rem_q == 18'd2);
                        if (c0_iss_is_one_q)
                            c0_iss_zero_q <= 1'b1;
                    end
                    if (c1_c2h_issue) begin
                        o_c1_dma_stb    <= 1'b1;
                        o_c1_dma_we     <= 1'b0;
                        o_c1_dma_bidx   <= 2'd0;
                        o_c1_dma_addr   <= c1_ddr_addr_q;
                        c1_ddr_addr_q   <= c1_ddr_addr_q + 25'd1;
                        c1_iss_rem_q    <= c1_iss_rem_q - 18'd1;
                        c1_iss_is_one_q <= (c1_iss_rem_q == 18'd2);
                        if (c1_iss_is_one_q)
                            c1_iss_zero_q <= 1'b1;
                    end

                    case ({c0_c2h_issue, c0_rd_done_ddr})
                        2'b10:   c0_rd_inflight_q <= c0_rd_inflight_q + 5'd1;
                        2'b01:   c0_rd_inflight_q <= c0_rd_inflight_q - 5'd1;
                        default: ;
                    endcase
                    case ({c1_c2h_issue, c1_rd_done_ddr})
                        2'b10:   c1_rd_inflight_q <= c1_rd_inflight_q + 5'd1;
                        2'b01:   c1_rd_inflight_q <= c1_rd_inflight_q - 5'd1;
                        default: ;
                    endcase

                    if (c0_c2h_wire_push)
                        c0_wire_half_q <= ~c0_wire_half_q;
                    if (c1_c2h_wire_push)
                        c1_wire_half_q <= ~c1_wire_half_q;

                    if (c0_c2h_done_inc && !c0_done_zero_q) begin
                        c0_done_q        <= c0_done_q + 18'd1;
                        c0_done_rem_q    <= c0_done_rem_q - 18'd1;
                        c0_done_is_one_q <= (c0_done_rem_q == 18'd2);
                        if (c0_done_is_one_q)
                            c0_done_zero_q <= 1'b1;
                    end
                    if (c1_c2h_done_inc && !c1_done_zero_q) begin
                        c1_done_q        <= c1_done_q + 18'd1;
                        c1_done_rem_q    <= c1_done_rem_q - 18'd1;
                        c1_done_is_one_q <= (c1_done_rem_q == 18'd2);
                        if (c1_done_is_one_q)
                            c1_done_zero_q <= 1'b1;
                    end

                    if (s_u_done_seen_q && o_err_bme_off) begin
                        sys_busy_q    <= 1'b0;
                        o_done_sticky <= 1'b1;
                        s_state_q     <= S_IDLE;
                    end else if (c0_done_zero_q && c1_done_zero_q) begin
                        if (s_u_done_seen_q) begin
                            sys_busy_q    <= 1'b0;
                            o_done_sticky <= 1'b1;
                            s_state_q     <= S_IDLE;
                        end else begin
                            s_state_q <= S_WAIT_U;
                        end
                    end
                end

                S_WAIT_U: begin
                    if (s_u_done_seen_q) begin
                        sys_busy_q    <= 1'b0;
                        o_done_sticky <= 1'b1;
                        s_state_q     <= S_IDLE;
                    end
                end

                default: s_state_q <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
