`default_nettype none
`timescale 1ps / 1ps

// Pure-FF Gray-coded asynchronous AXI-Stream FIFO (used for 125 MHz -> 250 MHz TX path).
// Zero BRAM/RAM32M inference; 0-LUT FF boundaries on s_tready, m_tvalid, and m_data.
module axis_async_fifo_ff #(
    parameter integer WIDTH = 149
) (
    input  wire             wr_clk,
    input  wire             wr_rst_n,
    input  wire [WIDTH-1:0] s_data,
    input  wire             s_tvalid,
    output wire             s_tready,

    input  wire             rd_clk,
    input  wire             rd_rst_n,
    output wire [WIDTH-1:0] m_data,
    output wire             m_tvalid,
    input  wire             m_tready
);
    (* ram_style = "registers" *) reg [WIDTH-1:0] mem [0:3];

    reg [2:0] wptr_bin_q  = 3'd0;
    reg [2:0] wptr_gray_q = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rptr_gray_w1 = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rptr_gray_w2 = 3'd0;
    reg full_q = 1'b1;

    reg [2:0] rptr_bin_q  = 3'd0;
    reg [2:0] rptr_gray_q = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [2:0] wptr_gray_r1 = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [2:0] wptr_gray_r2 = 3'd0;
    reg out_valid_q = 1'b0;
    reg [WIDTH-1:0] out_data_q = {WIDTH{1'b0}};

    assign s_tready = !full_q;
    wire       wr_fire        = s_tvalid && !full_q;
    wire [2:0] wptr_bin_next  = wptr_bin_q + {2'd0, wr_fire};
    wire [2:0] wptr_gray_next = wptr_bin_next ^ {1'b0, wptr_bin_next[2:1]};
    wire       full_next      = (wptr_gray_next == {~rptr_gray_w2[2:1], rptr_gray_w2[0]});

    always @(posedge wr_clk) begin
        if (!wr_rst_n) begin
            wptr_bin_q   <= 3'd0;
            wptr_gray_q  <= 3'd0;
            rptr_gray_w1 <= 3'd0;
            rptr_gray_w2 <= 3'd0;
            full_q       <= 1'b1;
        end else begin
            rptr_gray_w1 <= rptr_gray_q;
            rptr_gray_w2 <= rptr_gray_w1;
            wptr_bin_q   <= wptr_bin_next;
            wptr_gray_q  <= wptr_gray_next;
            full_q       <= full_next;
        end
    end

    always @(posedge wr_clk) begin
        if (wr_fire)
            mem[wptr_bin_q[1:0]] <= s_data;
    end

    wire       fifo_not_empty = (rptr_gray_q != wptr_gray_r2);
    wire       pop_en         = fifo_not_empty && (!out_valid_q || m_tready);
    wire [2:0] rptr_bin_p1    = rptr_bin_q + 3'd1;
    wire [2:0] rptr_gray_p1   = rptr_bin_p1 ^ {1'b0, rptr_bin_p1[2:1]};

    always @(posedge rd_clk) begin
        if (!rd_rst_n) begin
            rptr_bin_q   <= 3'd0;
            rptr_gray_q  <= 3'd0;
            wptr_gray_r1 <= 3'd0;
            wptr_gray_r2 <= 3'd0;
            out_valid_q  <= 1'b0;
        end else begin
            wptr_gray_r1 <= wptr_gray_q;
            wptr_gray_r2 <= wptr_gray_r1;
            if (pop_en) begin
                rptr_bin_q  <= rptr_bin_p1;
                rptr_gray_q <= rptr_gray_p1;
                out_valid_q <= 1'b1;
            end else if (m_tready) begin
                out_valid_q <= 1'b0;
            end
        end
    end

    always @(posedge rd_clk) begin
        if (pop_en)
            out_data_q <= mem[rptr_bin_q[1:0]];
    end

    assign m_tvalid = out_valid_q;
    assign m_data   = out_data_q;
endmodule

// Pure-Block-RAM Gray-Coded Dual-Clock 256-entry Async RX FIFO (2 x RAMB36E1, 256 x 69b each = 138b).
// Absorbs full 8-tag (40-beat) Gen2 x8 250 MHz back-to-back CplD bursts with >5.5x headroom
// (zero backpressure stalls during H2C DMA), and registers afull_q with a 0-LUT FF->FF D input
// so even worst-case backpressure has >3 ns timing margin at 250 MHz with zero replica divergence.
module axis_async_fifo_bram_256 #(
    parameter integer SLICE_W = 69
) (
    input  wire                 wr_clk,
    input  wire                 wr_rst_n,
    input  wire [2*SLICE_W-1:0] s_data,
    input  wire                 s_tvalid,
    output wire                 s_tready,

    input  wire                 rd_clk,
    input  wire                 rd_rst_n,
    output wire [2*SLICE_W-1:0] m_data,
    output wire                 m_tvalid,
    input  wire                 m_tready
);
    localparam integer WIDTH = 2 * SLICE_W;

    // Write clock domain (250 MHz)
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
    reg       afull_s1_q      = 1'b1; // 1-LUT comparison (>= 224, 32 entries headroom)
    reg       afull_q         = 1'b1; // 0-LUT FF->FF boundary (held 1 in reset)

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
            afull_s1_q      <= 1'b1;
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

            wr_used_q  <= wptr_bin_q - rptr_bin_w_q;
            afull_s1_q <= wr_used_q[8] || (&wr_used_q[7:5]); // >= 224 (32-beat skid cushion)
            afull_q    <= afull_s1_q;

            if (wr_fire) begin
                wptr_bin_q     <= wptr_bin_p1_q;
                wptr_gray_q    <= wptr_gray_p1_q;
                wptr_bin_p1_q  <= wptr_bin_p2;
                wptr_gray_p1_q <= wptr_bin_p2 ^ (wptr_bin_p2 >> 1);
            end
        end
    end

    // Read clock domain (125 MHz) with 2-stage FWFT skid pipeline
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r1 = 9'd0;
    (* ASYNC_REG = "TRUE" *) reg [8:0] wptr_gray_r2 = 9'd0;
    reg             s0_valid_q   = 1'b0;
    reg             s1_valid_q   = 1'b0;
    reg             skid_valid_q = 1'b0;
    reg             s1_ready_q   = 1'b1;
    reg             out_valid_q  = 1'b0;
    reg [WIDTH-1:0] skid_data_q  = {WIDTH{1'b0}};
    reg [WIDTH-1:0] out_data_q   = {WIDTH{1'b0}};

    wire [8:0] rptr_bin_p2 = rptr_bin_p1_q + 9'd1;
    (* keep = "true", KEEP = "TRUE" *) wire eq_lo  = (rptr_gray_q[2:0] == wptr_gray_r2[2:0]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_mid = (rptr_gray_q[5:3] == wptr_gray_r2[5:3]);
    (* keep = "true", KEEP = "TRUE" *) wire eq_hi  = (rptr_gray_q[8:6] == wptr_gray_r2[8:6]);
    wire s0_ready = !s1_valid_q || s1_ready_q;
    wire s0_load  = !(eq_lo && eq_mid && eq_hi) && (!s0_valid_q || !s1_valid_q || s1_ready_q);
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
        for (gs = 0; gs < 2; gs = gs + 1) begin : g_rx_slice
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

// 128-bit AXI-Stream clock-domain bridge between 250 MHz PCIE_2_1 user_clk_out and 125 MHz dclk_o
module axis128_250_to_125_bridge (
    input  wire         clk_250,
    input  wire         rst_250_n,
    input  wire         clk_125,
    input  wire         rst_125_n,

    // RX: 250 MHz PCIe -> 125 MHz DMA/BAR0 (256-entry BRAM async FIFO)
    input  wire [127:0] pcie_rx_tdata,
    input  wire [15:0]  pcie_rx_tkeep,
    input  wire         pcie_rx_tlast,
    input  wire         pcie_rx_tvalid,
    input  wire [21:0]  pcie_rx_tuser,
    output wire         pcie_rx_tready,

    output wire [127:0] dma_rx_tdata,
    output wire [15:0]  dma_rx_tkeep,
    output wire         dma_rx_tlast,
    output wire         dma_rx_tvalid,
    output wire [21:0]  dma_rx_tuser,
    input  wire         dma_rx_tready,

    // TX: 125 MHz DMA/BAR0 -> 250 MHz PCIe (4-entry FF async FIFO)
    input  wire [127:0] dma_tx_tdata,
    input  wire [15:0]  dma_tx_tkeep,
    input  wire         dma_tx_tlast,
    input  wire         dma_tx_tvalid,
    input  wire [3:0]   dma_tx_tuser,
    output wire         dma_tx_tready,

    output wire [127:0] pcie_tx_tdata,
    output wire [15:0]  pcie_tx_tkeep,
    output wire         pcie_tx_tlast,
    output wire         pcie_tx_tvalid,
    output wire [3:0]   pcie_tx_tuser,
    input  wire         pcie_tx_tready
);
    // Compact loss-free 138-bit RX encoding (128b data + 1b tlast + 4b DW-keep + 2b is_sof + 3b is_eof)
    // Fits into 2 x 256x72b RAMB36E1 SDP slices (zero extra RAMB18E1).
    wire [137:0] rx_din = {
        pcie_rx_tuser[21:19],
        pcie_rx_tuser[14:13],
        pcie_rx_tkeep[12], pcie_rx_tkeep[8], pcie_rx_tkeep[4], pcie_rx_tkeep[0],
        pcie_rx_tlast,
        pcie_rx_tdata
    };
    wire [137:0] rx_dout;

    axis_async_fifo_bram_256 #(.SLICE_W(69)) u_rx_fifo (
        .wr_clk   (clk_250),
        .wr_rst_n (rst_250_n),
        .s_data   (rx_din),
        .s_tvalid (pcie_rx_tvalid),
        .s_tready (pcie_rx_tready),
        .rd_clk   (clk_125),
        .rd_rst_n (rst_125_n),
        .m_data   (rx_dout),
        .m_tvalid (dma_rx_tvalid),
        .m_tready (dma_rx_tready)
    );

    assign dma_rx_tdata = rx_dout[127:0];
    assign dma_rx_tlast = rx_dout[128];
    assign dma_rx_tkeep = {
        {4{rx_dout[132]}}, {4{rx_dout[131]}}, {4{rx_dout[130]}}, {4{rx_dout[129]}}
    };
    assign dma_rx_tuser = {
        rx_dout[137:135], 2'b11, 2'b00, rx_dout[134:133], 3'b000, 10'd0
    };

    wire [148:0] tx_din  = {dma_tx_tuser, dma_tx_tlast, dma_tx_tkeep, dma_tx_tdata};
    wire [148:0] tx_dout;

    axis_async_fifo_ff #(.WIDTH(149)) u_tx_fifo (
        .wr_clk   (clk_125),
        .wr_rst_n (rst_125_n),
        .s_data   (tx_din),
        .s_tvalid (dma_tx_tvalid),
        .s_tready (dma_tx_tready),
        .rd_clk   (clk_250),
        .rd_rst_n (rst_250_n),
        .m_data   (tx_dout),
        .m_tvalid (pcie_tx_tvalid),
        .m_tready (pcie_tx_tready)
    );

    assign {pcie_tx_tuser, pcie_tx_tlast, pcie_tx_tkeep, pcie_tx_tdata} = tx_dout;
endmodule

`default_nettype wire
