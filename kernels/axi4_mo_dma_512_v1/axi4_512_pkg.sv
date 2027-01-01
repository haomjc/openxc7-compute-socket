// IEEE 1800-2023 SystemVerilog package & AXI4-512 interface for Compute Socket v1
package axi4_mo_pkg;
  typedef enum logic [1:0] {
    MODE_CH0_TO_CH1 = 2'd0,
    MODE_CH0_TO_CH0 = 2'd1,
    MODE_PAR_RD_SUM = 2'd2,
    MODE_RSVD       = 2'd3
  } engine_mode_e;

  typedef enum logic [1:0] {
    FSM_IDLE  = 2'd0,
    FSM_RUN   = 2'd1,
    FSM_DRAIN = 2'd2
  } engine_fsm_e;

  typedef struct packed {
    logic        xor_en;
    engine_mode_e mode;
    logic [4:0]  max_out;
    logic [7:0]  axi_len;
  } axi_cfg_t;

  typedef struct packed {
    logic [4:0] c1_wr;
    logic [4:0] c1_rd;
    logic [4:0] c0_wr;
    logic [4:0] c0_rd;
  } peak_inflight_t;
endpackage : axi4_mo_pkg

interface axi4_512_if #(
  parameter int ID_W   = 4,
  parameter int ADDR_W = 31
);
  logic [ID_W-1:0]   awid;
  logic [ADDR_W-1:0] awaddr;
  logic [7:0]        awlen;
  logic [2:0]        awsize;
  logic [1:0]        awburst;
  logic              awvalid;
  logic              awready;

  logic [511:0]      wdata;
  logic [63:0]       wstrb;
  logic              wlast;
  logic              wvalid;
  logic              wready;

  logic [ID_W-1:0]   bid;
  logic [1:0]        bresp;
  logic              bvalid;
  logic              bready;

  logic [ID_W-1:0]   arid;
  logic [ADDR_W-1:0] araddr;
  logic [7:0]        arlen;
  logic [2:0]        arsize;
  logic [1:0]        arburst;
  logic              arvalid;
  logic              arready;

  logic [ID_W-1:0]   rid;
  logic [511:0]      rdata;
  logic [1:0]        rresp;
  logic              rlast;
  logic              rvalid;
  logic              rready;

  modport master (
    output awid, awaddr, awlen, awsize, awburst, awvalid,
    input  awready,
    output wdata, wstrb, wlast, wvalid,
    input  wready,
    input  bid, bresp, bvalid,
    output bready,
    output arid, araddr, arlen, arsize, arburst, arvalid,
    input  arready,
    input  rid, rdata, rresp, rlast, rvalid,
    output rready
  );

  modport slave (
    input  awid, awaddr, awlen, awsize, awburst, awvalid,
    output awready,
    input  wdata, wstrb, wlast, wvalid,
    output wready,
    output bid, bresp, bvalid,
    input  bready,
    input  arid, araddr, arlen, arsize, arburst, arvalid,
    output arready,
    output rid, rdata, rresp, rlast, rvalid,
    input  rready
  );
endinterface : axi4_512_if
