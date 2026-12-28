`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Plane 3 AXIS-256 Async Stream CDC Bridge (dma_clk 125 MHz <-> comp_clk 200 MHz)
// - ENABLE=0 ties off cleanly with 0 LUTs, 0 FFs, and 0 BRAMs.
// - ENABLE=1 uses 2 x sock_async_fifo_sdp #(.N_SLICES(5), .ADDR_W(9)) = 10 RAMB36E1 SDP slices
//   (0 RAM32M, 0 SRL), carrying {31'd0, tlast, tkeep[31:0], tdata[255:0]} at 4.0 GB/s wire rate.
// - Coordinated i_drain_req flushes both clock domains cleanly during soft reset.
module compute_socket_axis_cdc #(
    parameter integer ENABLE = 1
) (
    input  wire         dma_clk,
    input  wire         dma_rst_n,
    input  wire         comp_clk,
    input  wire         comp_rst_n,

    // Drain / Soft-Reset Coordination (async from sys_clk)
    input  wire         i_drain_req,
    output wire         o_axis_quiescent,

    // DMA-Side AXIS-256 H2C Stream (dma_clk domain -> kernel s_axis)
    input  wire         i_dma_h2c_tvalid,
    input  wire [255:0] i_dma_h2c_tdata,
    input  wire [31:0]  i_dma_h2c_tkeep,
    input  wire         i_dma_h2c_tlast,
    output wire         o_dma_h2c_tready,

    // DMA-Side AXIS-256 C2H Stream (kernel m_axis -> dma_clk domain)
    output wire         o_dma_c2h_tvalid,
    output wire [255:0] o_dma_c2h_tdata,
    output wire [31:0]  o_dma_c2h_tkeep,
    output wire         o_dma_c2h_tlast,
    input  wire         i_dma_c2h_tready,

    // Kernel-Side AXIS-256 Stream (comp_clk domain)
    output wire         o_k_s_axis_valid,
    output wire [255:0] o_k_s_axis_data,
    output wire [31:0]  o_k_s_axis_keep,
    output wire         o_k_s_axis_last,
    input  wire         i_k_s_axis_ready,

    input  wire         i_k_m_axis_valid,
    input  wire [255:0] i_k_m_axis_data,
    input  wire [31:0]  i_k_m_axis_keep,
    input  wire         i_k_m_axis_last,
    output wire         o_k_m_axis_ready
);
    generate
        if (ENABLE == 0) begin : g_disabled
            assign o_axis_quiescent = 1'b1;
            assign o_dma_h2c_tready = 1'b0;
            assign o_dma_c2h_tvalid = 1'b0;
            assign o_dma_c2h_tdata  = 256'd0;
            assign o_dma_c2h_tkeep  = 32'd0;
            assign o_dma_c2h_tlast  = 1'b0;
            assign o_k_s_axis_valid = 1'b0;
            assign o_k_s_axis_data  = 256'd0;
            assign o_k_s_axis_keep  = 32'd0;
            assign o_k_s_axis_last  = 1'b0;
            assign o_k_m_axis_ready = 1'b0;
        end else begin : g_enabled
            // Drain synchronization (sys_clk -> dma_clk)
            (* ASYNC_REG = "TRUE" *) reg drain_d1 = 1'b1;
            (* ASYNC_REG = "TRUE" *) reg drain_d2 = 1'b1;
            always @(posedge dma_clk) begin
                if (!dma_rst_n) begin
                    drain_d1 <= 1'b1;
                    drain_d2 <= 1'b1;
                end else begin
                    drain_d1 <= i_drain_req;
                    drain_d2 <= drain_d1;
                end
            end

            // Coordinated soft-reset clears FIFO pointers cleanly in both domains
            wire fifo_dma_rst_n  = dma_rst_n && !drain_d2;
            wire fifo_comp_rst_n = comp_rst_n;

            // H2C path: dma_clk -> comp_clk (5 x RAMB36E1 SDP)
            wire         h2c_wr_full_unused;
            wire         h2c_wr_not_full;
            wire [9:0]   h2c_wr_used;
            wire         h2c_rd_valid;
            wire [319:0] h2c_rd_data;

            // Direct registered FDRE.Q ready (wr_not_full_q inits/resets to 0; wr_en still gated by fifo_dma_rst_n)
            assign o_dma_h2c_tready = h2c_wr_not_full;
            wire h2c_wr_en = fifo_dma_rst_n && i_dma_h2c_tvalid && h2c_wr_not_full;

            sock_async_fifo_sdp #(.N_SLICES(5), .ADDR_W(9)) u_h2c_axis_fifo (
                .wr_clk        (dma_clk),
                .wr_rst_n      (fifo_dma_rst_n),
                .i_wr_en       (h2c_wr_en),
                .i_wr_data     ({31'd0, i_dma_h2c_tlast, i_dma_h2c_tkeep, i_dma_h2c_tdata}),
                .o_wr_full     (h2c_wr_full_unused),
                .o_wr_not_full (h2c_wr_not_full),
                .o_wr_used  (h2c_wr_used),
                .rd_clk     (comp_clk),
                .rd_rst_n   (fifo_comp_rst_n),
                .i_rd_en    (i_k_s_axis_ready),
                .o_rd_valid (h2c_rd_valid),
                .o_rd_data  (h2c_rd_data)
            );

            assign o_k_s_axis_valid = h2c_rd_valid;
            assign o_k_s_axis_data  = h2c_rd_data[255:0];
            assign o_k_s_axis_keep  = h2c_rd_data[287:256];
            assign o_k_s_axis_last  = h2c_rd_data[288];

            // C2H path: comp_clk -> dma_clk (5 x RAMB36E1 SDP)
            wire         c2h_wr_full_unused;
            wire         c2h_wr_not_full;
            wire [9:0]   c2h_wr_used_unused;
            wire         c2h_rd_valid;
            wire [319:0] c2h_rd_data;

            // Direct registered FDRE.Q ready (wr_not_full_q inits/resets to 0; wr_en still gated by fifo_comp_rst_n)
            assign o_k_m_axis_ready = c2h_wr_not_full;
            wire c2h_wr_en = fifo_comp_rst_n && i_k_m_axis_valid && c2h_wr_not_full;

            sock_async_fifo_sdp #(.N_SLICES(5), .ADDR_W(9)) u_c2h_axis_fifo (
                .wr_clk        (comp_clk),
                .wr_rst_n      (fifo_comp_rst_n),
                .i_wr_en       (c2h_wr_en),
                .i_wr_data     ({31'd0, i_k_m_axis_last, i_k_m_axis_keep, i_k_m_axis_data}),
                .o_wr_full     (c2h_wr_full_unused),
                .o_wr_not_full (c2h_wr_not_full),
                .o_wr_used  (c2h_wr_used_unused),
                .rd_clk     (dma_clk),
                .rd_rst_n   (fifo_dma_rst_n),
                .i_rd_en    (i_dma_c2h_tready),
                .o_rd_valid (c2h_rd_valid),
                .o_rd_data  (c2h_rd_data)
            );

            assign o_dma_c2h_tvalid = c2h_rd_valid;
            assign o_dma_c2h_tdata  = c2h_rd_data[255:0];
            assign o_dma_c2h_tkeep  = c2h_rd_data[287:256];
            assign o_dma_c2h_tlast  = c2h_rd_data[288];

            assign o_axis_quiescent = (h2c_wr_used == 10'd0) && !c2h_rd_valid;
        end
    endgenerate
endmodule

`default_nettype wire
