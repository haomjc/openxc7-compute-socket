`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 Top Wrapper for SV-2023 Multi-Outstanding AXI4-512 Engine
// Connects two IEEE 1800-2023 axi4_512_if interfaces to two axi4_512_mo_bridge instances.
module compute_kernel_top (
  input  logic         clk,
  input  logic         rst_n,

  // Plane 0: CSR Target (2 KiB window)
  input  logic         i_csr_req,
  input  logic         i_csr_we,
  input  logic [10:0]  i_csr_addr,
  input  logic [31:0]  i_csr_wdata,
  output logic         o_csr_ack,
  output logic [31:0]  o_csr_rdata,

  // Plane 1: CH0 Native 512-bit ECC DDR3 Burst Master
  output logic         o_m0_req_valid,
  output logic         o_m0_req_we,
  output logic [24:0]  o_m0_req_addr,
  output logic [511:0] o_m0_req_wdata,
  input  logic         i_m0_req_ready,
  input  logic         i_m0_wr_done,
  input  logic         i_m0_rd_valid,
  input  logic [511:0] i_m0_rd_data,
  output logic         o_m0_rd_ready,

  // Plane 2: CH1 Native 512-bit ECC DDR3 Burst Master
  output logic         o_m1_req_valid,
  output logic         o_m1_req_we,
  output logic [24:0]  o_m1_req_addr,
  output logic [511:0] o_m1_req_wdata,
  input  logic         i_m1_req_ready,
  input  logic         i_m1_wr_done,
  input  logic         i_m1_rd_valid,
  input  logic [511:0] i_m1_rd_data,
  output logic         o_m1_rd_ready,

  // Plane 3: 256-bit AXI-Stream (unused, tied off)
  input  logic         i_s_axis_valid,
  input  logic [255:0] i_s_axis_data,
  input  logic [31:0]  i_s_axis_keep,
  input  logic         i_s_axis_last,
  output logic         o_s_axis_ready,

  output logic         o_m_axis_valid,
  output logic [255:0] o_m_axis_data,
  output logic [31:0]  o_m_axis_keep,
  output logic         o_m_axis_last,
  input  logic         i_m_axis_ready
);
  assign o_s_axis_ready = 1'b1;
  assign o_m_axis_valid = 1'b0;
  assign o_m_axis_data  = 256'd0;
  assign o_m_axis_keep  = 32'd0;
  assign o_m_axis_last  = 1'b0;

  axi4_512_if #(.ID_W(4), .ADDR_W(31)) m0_axi();
  axi4_512_if #(.ID_W(4), .ADDR_W(31)) m1_axi();

  logic [4:0] c0_rd_inflight, c0_wr_inflight, c1_rd_inflight, c1_wr_inflight;
  logic       c0_err_partial, c0_err_unaligned, c1_err_partial, c1_err_unaligned;

  axi4_mo_stream_engine #(.ID_W(4), .MAX_OUT(16)) u_eng (
    .clk                (clk),
    .rst_n              (rst_n),
    .i_csr_req          (i_csr_req),
    .i_csr_we           (i_csr_we),
    .i_csr_addr         (i_csr_addr),
    .i_csr_wdata        (i_csr_wdata),
    .o_csr_ack          (o_csr_ack),
    .o_csr_rdata        (o_csr_rdata),
    .m0_axi             (m0_axi.master),
    .m1_axi             (m1_axi.master),
    .i_c0_rd_inflight   (c0_rd_inflight),
    .i_c0_wr_inflight   (c0_wr_inflight),
    .i_c1_rd_inflight   (c1_rd_inflight),
    .i_c1_wr_inflight   (c1_wr_inflight),
    .i_c0_err_partial   (c0_err_partial),
    .i_c0_err_unaligned (c0_err_unaligned),
    .i_c1_err_partial   (c1_err_partial),
    .i_c1_err_unaligned (c1_err_unaligned)
  );

  axi4_512_mo_bridge #(.ID_W(4), .MAX_OUT(16), .CMD_DEPTH(4), .ADDR_W(31)) u_brg_ch0 (
    .clk                 (clk),
    .rst_n               (rst_n),
    .s_axi_awid          (m0_axi.awid),
    .s_axi_awaddr        (m0_axi.awaddr),
    .s_axi_awlen         (m0_axi.awlen),
    .s_axi_awsize        (m0_axi.awsize),
    .s_axi_awburst       (m0_axi.awburst),
    .s_axi_awvalid       (m0_axi.awvalid),
    .s_axi_awready       (m0_axi.awready),
    .s_axi_wdata         (m0_axi.wdata),
    .s_axi_wstrb         (m0_axi.wstrb),
    .s_axi_wlast         (m0_axi.wlast),
    .s_axi_wvalid        (m0_axi.wvalid),
    .s_axi_wready        (m0_axi.wready),
    .s_axi_bid           (m0_axi.bid),
    .s_axi_bresp         (m0_axi.bresp),
    .s_axi_bvalid        (m0_axi.bvalid),
    .s_axi_bready        (m0_axi.bready),
    .s_axi_arid          (m0_axi.arid),
    .s_axi_araddr        (m0_axi.araddr),
    .s_axi_arlen         (m0_axi.arlen),
    .s_axi_arsize        (m0_axi.arsize),
    .s_axi_arburst       (m0_axi.arburst),
    .s_axi_arvalid       (m0_axi.arvalid),
    .s_axi_arready       (m0_axi.arready),
    .s_axi_rid           (m0_axi.rid),
    .s_axi_rdata         (m0_axi.rdata),
    .s_axi_rresp         (m0_axi.rresp),
    .s_axi_rlast         (m0_axi.rlast),
    .s_axi_rvalid        (m0_axi.rvalid),
    .s_axi_rready        (m0_axi.rready),
    .o_m_req_valid       (o_m0_req_valid),
    .o_m_req_we          (o_m0_req_we),
    .o_m_req_addr        (o_m0_req_addr),
    .o_m_req_wdata       (o_m0_req_wdata),
    .i_m_req_ready       (i_m0_req_ready),
    .i_m_wr_done         (i_m0_wr_done),
    .i_m_rd_valid        (i_m0_rd_valid),
    .i_m_rd_data         (i_m0_rd_data),
    .o_m_rd_ready        (o_m0_rd_ready),
    .o_rd_inflight       (c0_rd_inflight),
    .o_wr_inflight       (c0_wr_inflight),
    .o_err_partial_wstrb (c0_err_partial),
    .o_err_unaligned     (c0_err_unaligned)
  );

  axi4_512_mo_bridge #(.ID_W(4), .MAX_OUT(16), .CMD_DEPTH(4), .ADDR_W(31)) u_brg_ch1 (
    .clk                 (clk),
    .rst_n               (rst_n),
    .s_axi_awid          (m1_axi.awid),
    .s_axi_awaddr        (m1_axi.awaddr),
    .s_axi_awlen         (m1_axi.awlen),
    .s_axi_awsize        (m1_axi.awsize),
    .s_axi_awburst       (m1_axi.awburst),
    .s_axi_awvalid       (m1_axi.awvalid),
    .s_axi_awready       (m1_axi.awready),
    .s_axi_wdata         (m1_axi.wdata),
    .s_axi_wstrb         (m1_axi.wstrb),
    .s_axi_wlast         (m1_axi.wlast),
    .s_axi_wvalid        (m1_axi.wvalid),
    .s_axi_wready        (m1_axi.wready),
    .s_axi_bid           (m1_axi.bid),
    .s_axi_bresp         (m1_axi.bresp),
    .s_axi_bvalid        (m1_axi.bvalid),
    .s_axi_bready        (m1_axi.bready),
    .s_axi_arid          (m1_axi.arid),
    .s_axi_araddr        (m1_axi.araddr),
    .s_axi_arlen         (m1_axi.arlen),
    .s_axi_arsize        (m1_axi.arsize),
    .s_axi_arburst       (m1_axi.arburst),
    .s_axi_arvalid       (m1_axi.arvalid),
    .s_axi_arready       (m1_axi.arready),
    .s_axi_rid           (m1_axi.rid),
    .s_axi_rdata         (m1_axi.rdata),
    .s_axi_rresp         (m1_axi.rresp),
    .s_axi_rlast         (m1_axi.rlast),
    .s_axi_rvalid        (m1_axi.rvalid),
    .s_axi_rready        (m1_axi.rready),
    .o_m_req_valid       (o_m1_req_valid),
    .o_m_req_we          (o_m1_req_we),
    .o_m_req_addr        (o_m1_req_addr),
    .o_m_req_wdata       (o_m1_req_wdata),
    .i_m_req_ready       (i_m1_req_ready),
    .i_m_wr_done         (i_m1_wr_done),
    .i_m_rd_valid        (i_m1_rd_valid),
    .i_m_rd_data         (i_m1_rd_data),
    .o_m_rd_ready        (o_m1_rd_ready),
    .o_rd_inflight       (c1_rd_inflight),
    .o_wr_inflight       (c1_wr_inflight),
    .o_err_partial_wstrb (c1_err_partial),
    .o_err_unaligned     (c1_err_unaligned)
  );
endmodule

`default_nettype wire
