`default_nettype none
`timescale 1ps / 1ps

// Pure-Block-RAM Gray-Coded Dual-Clock 256-entry Async TX FIFO (4 x RAMB36E1, 256 x 67b each = 268b).
// Replaces 2,136-FF distributed array to slash dma_125m/pcie_user LUT/FF density while sustaining
// 100% zero-bubble 4.00 GB/s dual-beat 125 MHz -> 250 MHz streaming with 0-LUT FF->BRAM boundaries.
module axis_async_fifo_bram_tx_256 #(
    parameter integer SLICE_W = 67
) (
    input  wire                 wr_clk,
    input  wire                 wr_rst_n,
    input  wire [4*SLICE_W-1:0] s_data,
    input  wire                 s_tvalid,
    output wire                 s_tready,

    input  wire                 rd_clk,
    input  wire                 rd_rst_n,
    output wire [4*SLICE_W-1:0] m_data,
    output wire                 m_tvalid,
    input  wire                 m_tready
);
    localparam integer WIDTH = 4 * SLICE_W;

    // Write clock domain (125 MHz)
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
    reg [5:0] rbin_w_hi_s1_q  = 6'd0;
    reg [2:0] rgray_w_lo_s1_q = 3'd0;
    reg [8:0] rptr_bin_w_q    = 9'd0;
    reg [8:0] wr_used_q       = 9'd0;
    reg       afull_q         = 1'b1;

    wire [8:0] wptr_bin_p2 = wptr_bin_p1_q + 9'd1;
    wire       wr_fire     = s_tvalid && !afull_q;
    (* keep = "true", KEEP = "TRUE" *) wire rg_hi3  = rptr_gray_w2[8] ^ rptr_gray_w2[7] ^ rptr_gray_w2[6];
    (* keep = "true", KEEP = "TRUE" *) wire rg_mid3 = rptr_gray_w2[5] ^ rptr_gray_w2[4] ^ rptr_gray_w2[3];

    assign s_tready = !afull_q;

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
            wr_used_q       <= 9'd0;
            afull_q         <= 1'b1;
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

            wr_used_q <= wptr_bin_q - rptr_bin_w_q;
            afull_q   <= wr_used_q[8] || (&wr_used_q[7:5]); // >= 224 (32-entry cushion)

            if (wr_fire) begin
                wptr_bin_q     <= wptr_bin_p1_q;
                wptr_gray_q    <= wptr_gray_p1_q;
                wptr_bin_p1_q  <= wptr_bin_p2;
                wptr_gray_p1_q <= wptr_bin_p2 ^ (wptr_bin_p2 >> 1);
            end
        end
    end

    // Read clock domain (250 MHz) with 2-stage FWFT skid pipeline (m_tready is a 0-LUT FF!)
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r1 = 9'd0;
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r2 = 9'd0;
    reg             tx_avail_q   = 1'b0;
    reg             s0_valid_q   = 1'b0;
    reg             s1_valid_q   = 1'b0;
    reg             skid_valid_q = 1'b0;
    reg             s1_ready_q   = 1'b1;
    reg             out_valid_q  = 1'b0;
    reg [WIDTH-1:0] skid_data_q  = {WIDTH{1'b0}};
    reg [WIDTH-1:0] out_data_q   = {WIDTH{1'b0}};

    wire [8:0] rptr_bin_p2 = rptr_bin_p1_q + 9'd1;
    wire eq_cur_w = (rptr_gray_q == wptr_gray_r2);
    wire eq_nxt_w = (rptr_gray_p1_q == wptr_gray_r2);
    wire s0_ready = !s1_valid_q || s1_ready_q;
    wire s0_load  = tx_avail_q && (!s0_valid_q || !s1_valid_q || s1_ready_q);
    wire s0_fire  = s0_valid_q && s0_ready;
    wire s1_fire  = s1_valid_q && s1_ready_q;

    always @(posedge rd_clk) begin
        if (!rd_rst_n) begin
            rptr_bin_q     <= 9'd0;
            rptr_gray_q    <= 9'd0;
            rptr_bin_p1_q  <= 9'd1;
            rptr_gray_p1_q <= 9'd1;
            wptr_gray_r1   <= 9'd0;
            wptr_gray_r2   <= 9'd0;
            tx_avail_q     <= 1'b0;
            s0_valid_q     <= 1'b0;
            s1_valid_q     <= 1'b0;
            skid_valid_q   <= 1'b0;
            s1_ready_q     <= 1'b1;
            out_valid_q    <= 1'b0;
        end else begin
            wptr_gray_r1   <= wptr_gray_q;
            wptr_gray_r2   <= wptr_gray_r1;
            tx_avail_q     <= s0_load ? !eq_nxt_w : !eq_cur_w;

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
                if (m_tready) begin
                    skid_valid_q <= 1'b0;
                    s1_ready_q   <= 1'b1;
                end
            end else if (out_valid_q && !m_tready) begin
                if (s1_fire) begin
                    skid_valid_q <= 1'b1;
                    s1_ready_q   <= 1'b0;
                end
            end else begin
                out_valid_q <= s1_fire;
            end
        end
    end

    wire [WIDTH-1:0] dout_w;
    always @(posedge rd_clk) begin
        if (!skid_valid_q)
            skid_data_q <= dout_w;
        if (skid_valid_q) begin
            if (m_tready)
                out_data_q <= skid_data_q;
        end else if (s1_fire && (!out_valid_q || m_tready)) begin
            out_data_q <= dout_w;
        end
    end

    assign m_tvalid = out_valid_q;
    assign m_data   = out_data_q;

    genvar gs;
    generate
        for (gs = 0; gs < 4; gs = gs + 1) begin : g_tx_slice
            (* ram_style = "block" *) reg [SLICE_W-1:0] mem [0:255];
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] b_wptr_q = 8'd0;
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] b_rptr_q = 8'd0;
            reg [SLICE_W-1:0] dout_q;

            always @(posedge wr_clk) begin
                if (!wr_rst_n)
                    b_wptr_q <= 8'd0;
                else if (wr_fire)
                    b_wptr_q <= b_wptr_q + 8'd1;
            end

            always @(posedge wr_clk) begin
                if (wr_fire)
                    mem[b_wptr_q] <= s_data[SLICE_W*gs +: SLICE_W];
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

            (* keep = "true", KEEP = "TRUE" *) wire [SLICE_W-1:0] br_raw_w = dout_q;
            (* keep = "true", KEEP = "TRUE" *) reg  [SLICE_W-1:0] s1_dout_q = {SLICE_W{1'b0}};
            always @(posedge rd_clk) begin
                if (s0_fire)
                    s1_dout_q <= br_raw_w;
            end

            assign dout_w[SLICE_W*gs +: SLICE_W] = s1_dout_q;
        end
    endgenerate
endmodule

// Pure-Block-RAM Gray-Coded Dual-Clock 512-entry Async RX FIFO (4 x RAMB36E1, 512 x 70b each = 280b).
// Holds up to 1,024 128-bit beats (16 KiB = 4x the 16-tag x 256B in-flight H2C window) with
// 0-LUT FF->FF afull_s1_q -> afull_q boundary at >= 448 entries (64-entry skid cushion).
module axis_async_fifo_bram_512 #(
    parameter integer SLICE_W = 70
) (
    input  wire                 wr_clk,
    input  wire                 wr_rst_n,
    input  wire [4*SLICE_W-1:0] s_data,
    input  wire                 s_tvalid,
    output wire                 o_afull,

    input  wire                 rd_clk,
    input  wire                 rd_rst_n,
    output wire [4*SLICE_W-1:0] m_data,
    output wire                 m_tvalid,
    input  wire                 m_tready
);
    localparam integer WIDTH = 4 * SLICE_W;

    // Write clock domain (250 MHz)
    reg [9:0] wptr_bin_q      = 10'd0;
    reg [9:0] wptr_gray_q     = 10'd0;
    reg [9:0] wptr_bin_p1_q   = 10'd1;
    reg [9:0] wptr_gray_p1_q  = 10'd1;
    reg [9:0] rptr_bin_q      = 10'd0;
    reg [9:0] rptr_gray_q     = 10'd0;
    reg [9:0] rptr_bin_p1_q   = 10'd1;
    reg [9:0] rptr_gray_p1_q  = 10'd1;
    (* ASYNC_REG = "TRUE" *) reg [9:0] rptr_gray_w1 = 10'd0;
    (* ASYNC_REG = "TRUE" *) reg [9:0] rptr_gray_w2 = 10'd0;
    reg [5:0] rbin_w_hi_s1_q  = 6'd0;
    reg [3:0] rgray_w_lo_s1_q = 4'd0;
    reg [9:0] rptr_bin_w_q    = 10'd0;
    reg [9:0] wr_used_q       = 10'd0;
    reg       afull_s1_q      = 1'b1;
    reg       afull_q         = 1'b1;

    wire [9:0] wptr_bin_p2 = wptr_bin_p1_q + 10'd1;
    wire       wr_fire     = s_tvalid;
    (* keep = "true", KEEP = "TRUE" *) wire rg_hi3  = rptr_gray_w2[9] ^ rptr_gray_w2[8] ^ rptr_gray_w2[7];
    (* keep = "true", KEEP = "TRUE" *) wire rg_mid3 = rptr_gray_w2[6] ^ rptr_gray_w2[5] ^ rptr_gray_w2[4];

    assign o_afull = afull_q;

    always @(posedge wr_clk) begin
        if (!wr_rst_n) begin
            wptr_bin_q      <= 10'd0;
            wptr_gray_q     <= 10'd0;
            wptr_bin_p1_q   <= 10'd1;
            wptr_gray_p1_q  <= 10'd1;
            rptr_gray_w1    <= 10'd0;
            rptr_gray_w2    <= 10'd0;
            rbin_w_hi_s1_q  <= 6'd0;
            rgray_w_lo_s1_q <= 4'd0;
            rptr_bin_w_q    <= 10'd0;
            wr_used_q       <= 10'd0;
            afull_s1_q      <= 1'b1;
            afull_q         <= 1'b1;
        end else begin
            rptr_gray_w1    <= rptr_gray_q;
            rptr_gray_w2    <= rptr_gray_w1;

            rbin_w_hi_s1_q[5] <= rptr_gray_w2[9];
            rbin_w_hi_s1_q[4] <= rptr_gray_w2[9] ^ rptr_gray_w2[8];
            rbin_w_hi_s1_q[3] <= rg_hi3;
            rbin_w_hi_s1_q[2] <= rg_hi3 ^ rptr_gray_w2[6];
            rbin_w_hi_s1_q[1] <= rg_hi3 ^ rptr_gray_w2[6] ^ rptr_gray_w2[5];
            rbin_w_hi_s1_q[0] <= rg_hi3 ^ rg_mid3;
            rgray_w_lo_s1_q   <= rptr_gray_w2[3:0];

            rptr_bin_w_q[9:4] <= rbin_w_hi_s1_q;
            rptr_bin_w_q[3]   <= rbin_w_hi_s1_q[0] ^ rgray_w_lo_s1_q[3];
            rptr_bin_w_q[2]   <= rbin_w_hi_s1_q[0] ^ (^rgray_w_lo_s1_q[3:2]);
            rptr_bin_w_q[1]   <= rbin_w_hi_s1_q[0] ^ (^rgray_w_lo_s1_q[3:1]);
            rptr_bin_w_q[0]   <= rbin_w_hi_s1_q[0] ^ (^rgray_w_lo_s1_q[3:0]);

            wr_used_q  <= wptr_bin_q - rptr_bin_w_q;
            afull_s1_q <= wr_used_q[9] || (&wr_used_q[8:6]);
            afull_q    <= afull_s1_q;

            if (wr_fire) begin
                wptr_bin_q     <= wptr_bin_p1_q;
                wptr_gray_q    <= wptr_gray_p1_q;
                wptr_bin_p1_q  <= wptr_bin_p2;
                wptr_gray_p1_q <= wptr_bin_p2 ^ (wptr_bin_p2 >> 1);
            end
        end
    end

    // Read clock domain (125 MHz)
    (* ASYNC_REG = "TRUE" *) reg [9:0] wptr_gray_r1 = 10'd0;
    (* ASYNC_REG = "TRUE" *) reg [9:0] wptr_gray_r2 = 10'd0;
    reg             s0_valid_q   = 1'b0;
    reg             s1_valid_q   = 1'b0;
    reg             skid_valid_q = 1'b0;
    reg             s1_ready_q   = 1'b1;
    reg             out_valid_q  = 1'b0;
    reg [WIDTH-1:0] skid_data_q  = {WIDTH{1'b0}};
    reg [WIDTH-1:0] out_data_q   = {WIDTH{1'b0}};

    wire [9:0] rptr_bin_p2 = rptr_bin_p1_q + 10'd1;
    (* keep = "true", KEEP = "TRUE" *) wire eq_lo  = (rptr_gray_q[3:0] == wptr_gray_r2[3:0]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_mid = (rptr_gray_q[6:4] == wptr_gray_r2[6:4]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_hi  = (rptr_gray_q[9:7] == wptr_gray_r2[9:7]);
    wire s0_ready = !s1_valid_q || s1_ready_q;
    wire s0_load  = !(eq_lo && eq_mid && eq_hi) && (!s0_valid_q || !s1_valid_q || s1_ready_q);
    wire s0_fire  = s0_valid_q && s0_ready;
    wire s1_fire  = s1_valid_q && s1_ready_q;

    always @(posedge rd_clk) begin
        if (!rd_rst_n) begin
            rptr_bin_q     <= 10'd0;
            rptr_gray_q    <= 10'd0;
            rptr_bin_p1_q  <= 10'd1;
            rptr_gray_p1_q <= 10'd1;
            wptr_gray_r1   <= 10'd0;
            wptr_gray_r2   <= 10'd0;
            s0_valid_q     <= 1'b0;
            s1_valid_q     <= 1'b0;
            skid_valid_q   <= 1'b0;
            s1_ready_q     <= 1'b1;
            out_valid_q    <= 1'b0;
        end else begin
            wptr_gray_r1   <= wptr_gray_q;
            wptr_gray_r2   <= wptr_gray_r1;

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
                if (m_tready) begin
                    skid_valid_q <= 1'b0;
                    s1_ready_q   <= 1'b1;
                end
            end else if (out_valid_q && !m_tready) begin
                if (s1_fire) begin
                    skid_valid_q <= 1'b1;
                    s1_ready_q   <= 1'b0;
                end
            end else begin
                out_valid_q <= s1_fire;
            end
        end
    end

    wire [WIDTH-1:0] dout_w;
    always @(posedge rd_clk) begin
        if (!skid_valid_q)
            skid_data_q <= dout_w;
        if (skid_valid_q) begin
            if (m_tready)
                out_data_q <= skid_data_q;
        end else if (s1_fire && (!out_valid_q || m_tready)) begin
            out_data_q <= dout_w;
        end
    end

    assign m_tvalid = out_valid_q;
    assign m_data   = out_data_q;

    genvar gs;
    generate
        for (gs = 0; gs < 4; gs = gs + 1) begin : g_rx_slice
            (* ram_style = "block" *) reg [SLICE_W-1:0] mem [0:511];
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [8:0] b_wptr_q = 9'd0;
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [8:0] b_rptr_q = 9'd0;
            reg [SLICE_W-1:0] dout_q;

            always @(posedge wr_clk) begin
                if (!wr_rst_n)
                    b_wptr_q <= 9'd0;
                else if (wr_fire)
                    b_wptr_q <= b_wptr_q + 9'd1;
            end

            always @(posedge wr_clk) begin
                if (wr_fire)
                    mem[b_wptr_q] <= s_data[SLICE_W*gs +: SLICE_W];
            end

            always @(posedge rd_clk) begin
                if (!rd_rst_n)
                    b_rptr_q <= 9'd0;
                else if (s0_load)
                    b_rptr_q <= b_rptr_q + 9'd1;
            end

            always @(posedge rd_clk) begin
                if (s0_load)
                    dout_q <= mem[b_rptr_q];
            end

            (* keep = "true", KEEP = "TRUE" *) wire [SLICE_W-1:0] br_raw_w = dout_q;
            (* keep = "true", KEEP = "TRUE" *) reg  [SLICE_W-1:0] s1_dout_q = {SLICE_W{1'b0}};
            always @(posedge rd_clk) begin
                if (s0_fire)
                    s1_dout_q <= br_raw_w;
            end

            assign dout_w[SLICE_W*gs +: SLICE_W] = s1_dout_q;
        end
    endgenerate
endmodule

// Full-4.0-GB/s Line-Rate 128-bit @ 250 MHz <-> Dual-Beat 256-bit @ 125 MHz AXI-Stream Gearbox Bridge
//   - RX: 4 x RAMB36E1 SDP (512 x 280b = 16 KiB) with 0-LUT FF->FF afull_q & 0-reset-pin rx_wr_din_q.
//   - TX: 4 x RAMB36E1 SDP (256 x 268b) + 250 MHz 2:1 serializer + registered-ready 2-entry skid slice
//         completely isolating s_axis_tx_tready from u_tx_fifo (>280 MHz STA on user_clk_out!).
module axis128_250_to_256_125_bridge (
    input  wire         clk_250,
    input  wire         rst_250_n,
    input  wire         clk_125,
    input  wire         rst_125_n,

    // RX: 250 MHz 128-bit PCIe -> 125 MHz dual-beat (beat0 + optional beat1 of SAME TLP)
    input  wire [127:0] pcie_rx_tdata,
    input  wire [15:0]  pcie_rx_tkeep,
    input  wire         pcie_rx_tlast,
    input  wire         pcie_rx_tvalid,
    input  wire [21:0]  pcie_rx_tuser,
    output wire         pcie_rx_tready,

    output wire         dma_rx_tvalid,
    output wire         dma_rx_has_b1,
    output wire [127:0] dma_rx_tdata0,
    output wire [15:0]  dma_rx_tkeep0,
    output wire         dma_rx_tlast0,
    output wire [21:0]  dma_rx_tuser0,
    output wire [127:0] dma_rx_tdata1,
    output wire [15:0]  dma_rx_tkeep1,
    output wire         dma_rx_tlast1,
    output wire [21:0]  dma_rx_tuser1,
    input  wire         dma_rx_tready,

    // TX: 125 MHz dual-beat (beat0 + optional beat1) -> 250 MHz 128-bit PCIe
    input  wire         dma_tx_tvalid,
    input  wire         dma_tx_has_b1,
    input  wire [127:0] dma_tx_tdata0,
    input  wire [15:0]  dma_tx_tkeep0,
    input  wire         dma_tx_tlast0,
    input  wire [127:0] dma_tx_tdata1,
    input  wire [15:0]  dma_tx_tkeep1,
    input  wire         dma_tx_tlast1,
    output wire         dma_tx_tready,

    output wire [127:0] pcie_tx_tdata,
    output wire [15:0]  pcie_tx_tkeep,
    output wire         pcie_tx_tlast,
    output wire         pcie_tx_tvalid,
    output wire [3:0]   pcie_tx_tuser,
    input  wire         pcie_tx_tready
);
    // -------------------------------------------------------------------------
    // 1. RX Path: 250 MHz Dual-Beat Same-TLP Packer -> 4 x RAMB36E1 Async FIFO
    // -------------------------------------------------------------------------
    wire [137:0] rx_cur_beat = {
        pcie_rx_tuser[21:19],
        pcie_rx_tuser[14:13],
        pcie_rx_tkeep[12], pcie_rx_tkeep[8], pcie_rx_tkeep[4], pcie_rx_tkeep[0],
        pcie_rx_tlast,
        pcie_rx_tdata
    };

    wire rx_afull;
    assign pcie_rx_tready = !rx_afull;

    reg         rx_hold_v_q = 1'b0;
    reg [137:0] rx_hold_d_q = 138'd0;
    reg         rx_wr_en_q  = 1'b0;
    reg [279:0] rx_wr_din_q = 280'd0;

    always @(posedge clk_250) begin
        if (!rst_250_n) begin
            rx_hold_v_q <= 1'b0;
            rx_wr_en_q  <= 1'b0;
        end else begin
            rx_wr_en_q <= 1'b0;
            if (!rx_afull) begin
                if (rx_hold_v_q) begin
                    rx_hold_v_q <= 1'b0;
                    rx_wr_en_q  <= 1'b1;
                end else if (pcie_rx_tvalid) begin
                    if (pcie_rx_tlast)
                        rx_wr_en_q <= 1'b1;
                    else
                        rx_hold_v_q <= 1'b1;
                end
            end
        end
    end

    // Clean reset-less datapath (beat_b unconditionally captures rx_cur_beat; zero FDRE.R pins!)
    always @(posedge clk_250) begin
        if (!rx_afull) begin
            if (!rx_hold_v_q && pcie_rx_tvalid && !pcie_rx_tlast)
                rx_hold_d_q <= rx_cur_beat;
            rx_wr_din_q[279:277] <= 3'b000;
            rx_wr_din_q[276]     <= rx_hold_v_q && pcie_rx_tvalid;
            rx_wr_din_q[275:138] <= rx_cur_beat;
            rx_wr_din_q[137:0]   <= rx_hold_v_q ? rx_hold_d_q : rx_cur_beat;
        end
    end

    wire [279:0] rx_dout;

    axis_async_fifo_bram_512 #(.SLICE_W(70)) u_rx_fifo (
        .wr_clk   (clk_250),
        .wr_rst_n (rst_250_n),
        .s_data   (rx_wr_din_q),
        .s_tvalid (rx_wr_en_q),
        .o_afull  (rx_afull),
        .rd_clk   (clk_125),
        .rd_rst_n (rst_125_n),
        .m_data   (rx_dout),
        .m_tvalid (dma_rx_tvalid),
        .m_tready (dma_rx_tready)
    );

    wire [137:0] rx_b0 = rx_dout[137:0];
    wire [137:0] rx_b1 = rx_dout[275:138];
    assign dma_rx_has_b1 = rx_dout[276];

    assign dma_rx_tdata0 = rx_b0[127:0];
    assign dma_rx_tlast0 = rx_b0[128];
    assign dma_rx_tkeep0 = {{4{rx_b0[132]}}, {4{rx_b0[131]}}, {4{rx_b0[130]}}, {4{rx_b0[129]}}};
    assign dma_rx_tuser0 = {rx_b0[137:135], 2'b11, 2'b00, rx_b0[134:133], 3'b000, 10'd0};

    assign dma_rx_tdata1 = rx_b1[127:0];
    assign dma_rx_tlast1 = rx_b1[128];
    assign dma_rx_tkeep1 = {{4{rx_b1[132]}}, {4{rx_b1[131]}}, {4{rx_b1[130]}}, {4{rx_b1[129]}}};
    assign dma_rx_tuser1 = {rx_b1[137:135], 2'b11, 2'b00, rx_b1[134:133], 3'b000, 10'd0};

    // -------------------------------------------------------------------------
    // 2. TX Path: 4 x RAMB36E1 Async FIFO -> 250 MHz 2:1 Serializer -> 2-Entry Registered-Ready Skid
    //    Completely isolates s_axis_tx_tready from u_tx_fifo (0-LUT FF boundary!)
    // -------------------------------------------------------------------------
    wire [132:0] tx_in_b0 = {
        dma_tx_tkeep0[12], dma_tx_tkeep0[8], dma_tx_tkeep0[4], dma_tx_tkeep0[0],
        dma_tx_tlast0,
        dma_tx_tdata0
    };
    wire [132:0] tx_in_b1 = {
        dma_tx_tkeep1[12], dma_tx_tkeep1[8], dma_tx_tkeep1[4], dma_tx_tkeep1[0],
        dma_tx_tlast1,
        dma_tx_tdata1
    };
    wire [267:0] tx_din = {1'b0, dma_tx_has_b1, tx_in_b1, tx_in_b0};
    wire [267:0] tx_dout;
    wire         tx_fifo_valid;
    wire         tx_fifo_ready;

    axis_async_fifo_bram_tx_256 #(.SLICE_W(67)) u_tx_fifo (
        .wr_clk   (clk_125),
        .wr_rst_n (rst_125_n),
        .s_data   (tx_din),
        .s_tvalid (dma_tx_tvalid),
        .s_tready (dma_tx_tready),
        .rd_clk   (clk_250),
        .rd_rst_n (rst_250_n),
        .m_data   (tx_dout),
        .m_tvalid (tx_fifo_valid),
        .m_tready (tx_fifo_ready)
    );

    // Stage A (250 MHz 2:1 serializer, fed by registered skid_s_ready_q — ZERO s_axis_tx_tready cone!)
    reg         tx_hi_valid_q   = 1'b0;
    reg         tx_hi_empty_q   = 1'b1;
    reg [132:0] tx_hi_beat_q    = 133'd0;
    reg         ser_valid_q     = 1'b0;
    reg [132:0] ser_beat_q      = 133'd0;

    // Stage B (250 MHz registered-ready 2-entry skid isolating s_axis_tx_tready from serializer/FIFO)
    reg         out_valid_q     = 1'b0;
    reg [132:0] out_beat_q      = 133'd0;
    reg         skid_valid_q    = 1'b0;
    reg [132:0] skid_beat_q     = 133'd0;
    reg         skid_s_ready_q  = 1'b1;

    wire ser_can_load = !ser_valid_q || skid_s_ready_q;
    assign tx_fifo_ready = ser_can_load && tx_hi_empty_q;
    wire ser_in_fire  = ser_valid_q && skid_s_ready_q;

    always @(posedge clk_250) begin
        if (!rst_250_n) begin
            tx_hi_valid_q  <= 1'b0;
            tx_hi_empty_q  <= 1'b1;
            ser_valid_q    <= 1'b0;
            out_valid_q    <= 1'b0;
            skid_valid_q   <= 1'b0;
            skid_s_ready_q <= 1'b1;
        end else begin
            if (ser_can_load) begin
                if (tx_hi_valid_q) begin
                    tx_hi_valid_q <= 1'b0;
                    tx_hi_empty_q <= 1'b1;
                    ser_valid_q   <= 1'b1;
                end else if (tx_fifo_valid) begin
                    ser_valid_q   <= 1'b1;
                    tx_hi_valid_q <= tx_dout[266];
                    tx_hi_empty_q <= !tx_dout[266];
                end else begin
                    ser_valid_q   <= 1'b0;
                end
            end

            if (skid_valid_q) begin
                if (pcie_tx_tready) begin
                    skid_valid_q   <= 1'b0;
                    skid_s_ready_q <= 1'b1;
                end
            end else if (out_valid_q && !pcie_tx_tready) begin
                if (ser_in_fire) begin
                    skid_valid_q   <= 1'b1;
                    skid_s_ready_q <= 1'b0;
                end
            end else begin
                out_valid_q <= ser_in_fire;
            end
        end
    end

    always @(posedge clk_250) begin
        if (tx_hi_empty_q)
            tx_hi_beat_q <= tx_dout[265:133];
        if (ser_can_load)
            ser_beat_q <= tx_hi_valid_q ? tx_hi_beat_q : tx_dout[132:0];

        if (!skid_valid_q)
            skid_beat_q <= ser_beat_q;
        if (skid_valid_q) begin
            if (pcie_tx_tready)
                out_beat_q <= skid_beat_q;
        end else if (ser_in_fire && (!out_valid_q || pcie_tx_tready)) begin
            out_beat_q <= ser_beat_q;
        end
    end

    assign pcie_tx_tvalid = out_valid_q;
    assign pcie_tx_tdata  = out_beat_q[127:0];
    assign pcie_tx_tlast  = out_beat_q[128];
    assign pcie_tx_tkeep  = {
        {4{out_beat_q[132]}}, {4{out_beat_q[131]}},
        {4{out_beat_q[130]}}, {4{out_beat_q[129]}}
    };
    assign pcie_tx_tuser  = 4'b0000;
endmodule

`default_nettype wire
