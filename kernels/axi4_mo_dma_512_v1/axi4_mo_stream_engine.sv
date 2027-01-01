`default_nettype none
`timescale 1ps / 1ps

// Pure IEEE 1800-2023 SystemVerilog dual-channel multi-outstanding AXI4-512 engine
// Demonstrates packages, packed structs, enums, interfaces/modports, always_ff, always_comb
// compiled through Yosys read_slang and simulated with Verilator 5.055.
// Timing-pipelined for 200+ MHz XC7K480T closure:
// - *_rem_m1_q + *_rem_nz_q eliminates chained comparator-subtractor CARRY4 paths
// - Registered mode/max_out/mask512 flags eliminate cfg_q fanout cones
// - 1-entry registered wlen head cache + 2-slot 512-bit skid breaks CH1 wready -> CH0 rready
module axi4_mo_stream_engine #(
  parameter int ID_W    = 4,
  parameter int MAX_OUT = 16
) (
  input  logic        clk,
  input  logic        rst_n,

  // CSR Target (2 KiB window)
  input  logic        i_csr_req,
  input  logic        i_csr_we,
  input  logic [10:0] i_csr_addr,
  input  logic [31:0] i_csr_wdata,
  output logic        o_csr_ack,
  output logic [31:0] o_csr_rdata,

  // Dual AXI4-512 master interfaces
  axi4_512_if.master  m0_axi,
  axi4_512_if.master  m1_axi,

  // Telemetry from bridges
  input  logic [4:0]  i_c0_rd_inflight,
  input  logic [4:0]  i_c0_wr_inflight,
  input  logic [4:0]  i_c1_rd_inflight,
  input  logic [4:0]  i_c1_wr_inflight,
  input  logic        i_c0_err_partial,
  input  logic        i_c0_err_unaligned,
  input  logic        i_c1_err_partial,
  input  logic        i_c1_err_unaligned
);
  import axi4_mo_pkg::*;
  `include "compute_socket_v1_defs.vh"

  localparam logic [31:0] VENDOR_ID = 32'h4F50_454E; // "OPEN"
  localparam logic [31:0] KERNEL_ID = 32'h0005_0100; // axi4_mo_dma_512_v1
  localparam logic [31:0] CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_CH1;
  localparam logic [31:0] CLK_KHZ   = 32'd200_000;

  // Kernel-specific CSRs
  localparam logic [10:0] REG_SRC_ADDR      = 11'h040;
  localparam logic [10:0] REG_DST_ADDR      = 11'h044;
  localparam logic [10:0] REG_TOTAL_BURSTS  = 11'h048;
  localparam logic [10:0] REG_CFG           = 11'h04C;
  localparam logic [10:0] REG_XOR_MASK      = 11'h050;
  localparam logic [10:0] REG_XOR_CSUM      = 11'h054;
  localparam logic [10:0] REG_TXN_STATS     = 11'h058;
  localparam logic [10:0] REG_PEAK_INFLIGHT = 11'h05C;
  localparam logic [10:0] REG_ERR_FLAGS     = 11'h060;

  // Control/config state
  engine_fsm_e    fsm_q            = FSM_IDLE;
  (* keep = "true" *) logic m1_rready_q  = 1'b0;
  (* keep = "true" *) logic run_q        = 1'b0;
  (* keep = "true" *) logic run_ch0_wr_q = 1'b0;
  (* keep = "true" *) logic run_ch1_wr_q = 1'b0;
  (* keep = "true" *) logic run_par_rd_q = 1'b0;
  (* keep = "true" *) logic run_wr_q     = 1'b0;
  logic [24:0]    src_addr_q       = 25'd0;
  logic [24:0]    dst_addr_q       = 25'd0;
  logic [24:0]    total_bursts_q    = 25'd0;
  logic [24:0]    total_bursts_m1_q = 25'd0;
  logic           total_bursts_nz_q = 1'b0;
  logic           start_pulse_q     = 1'b0;
  axi_cfg_t       cfg_q            = '{xor_en: 1'b0, mode: MODE_CH0_TO_CH1, max_out: 5'd16, axi_len: 8'd15};
  logic [31:0]    xor_mask_q       = 32'd0;
  logic [31:0]    scratch_q        = 32'h4158_4934; // "AXI4"
  logic           done_sticky_q    = 1'b0;
  logic           err_resp_q       = 1'b0;
  logic [31:0]    cycle_cnt_q      = 32'd0;
  logic [31:0]    xor_csum_q       = 32'd0;
  logic [15:0]    rd_txns_q        = 16'd0;
  logic [15:0]    wr_txns_q        = 16'd0;
  peak_inflight_t peak_q           = '0;

  // Pre-registered decoded config flags (cuts cfg_q fanout cones)
  logic           is_mode_ch1_wr_q = 1'b1;
  logic           is_mode_ch0_wr_q = 1'b0;
  logic           is_mode_par_rd_q = 1'b0;
  logic [4:0]     eff_max_out_q    = 5'd16;
  logic [8:0]     burst_beats_q    = 9'd16;
  logic [9:0]     burst_beats_x2_q = 10'd32;
  logic [31:0]    eff_mask32_q     = 32'd0;

  // Pre-registered AXI4 burst lengths (eliminates 7-stage CARRY4 -> m*_axi.*len paths)
  logic [7:0]     c0_ar_cur_len_q  = 8'd0;
  logic [7:0]     c1_ar_cur_len_q  = 8'd0;
  logic [7:0]     aw_cur_len_q     = 8'd0;

  // Active run registers: *_rem_m1_q = (remaining_beats - 1) when *_rem_nz_q == 1
  logic [24:0] c0_ar_addr_q   = 25'd0;
  logic [24:0] c0_ar_rem_m1_q = 25'd0;
  logic        c0_ar_rem_nz_q = 1'b0;

  logic [24:0] c1_ar_addr_q   = 25'd0;
  logic [24:0] c1_ar_rem_m1_q = 25'd0;
  logic        c1_ar_rem_nz_q = 1'b0;

  logic [24:0] aw_addr_q      = 25'd0;
  logic [24:0] aw_rem_m1_q    = 25'd0;
  logic        aw_rem_nz_q    = 1'b0;

  logic [24:0] c0_r_rem_q     = 25'd0;
  logic        c0_r_rem_nz_q  = 1'b0;
  logic [24:0] c1_r_rem_q     = 25'd0;
  logic        c1_r_rem_nz_q  = 1'b0;
  logic [24:0] w_rem_q        = 25'd0;
  logic        w_rem_nz_q     = 1'b0;

  logic [3:0]  c0_arid_q      = 4'd0;
  logic [3:0]  c1_arid_q      = 4'd0;
  logic [3:0]  awid_q         = 4'd0;

  // 16-entry W burst-length ring + registered empty/full flags + 1-entry head cache
  logic [7:0]         wlen_q [0:MAX_OUT-1];
  logic [MAX_OUT-1:0] wlen_wr_oh_q  = {{(MAX_OUT-1){1'b0}}, 1'b1};
  logic [3:0]         wlen_rd_ptr_q = 4'd0;
  logic [4:0]  wlen_cnt_q    = 5'd0;
  logic        wlen_empty_q  = 1'b1;
  logic        wlen_full_q   = 1'b0;

  logic        wlen_hd_v_q   = 1'b0;
  logic [7:0]  w_beat_rem_q  = 8'd0;
  logic        w_beat_last_q = 1'b0;

  // 2-entry registered 512-bit copy+XOR skid buffer (breaks CH1 wready -> CH0 rready)
  logic         out_v_q  = 1'b0;
  logic [511:0] out_d_q  = 512'd0;
  logic         skid_v_q = 1'b0;
  (* keep = "true" *) logic skid_v_rready_q = 1'b0;
  logic [511:0] skid_d_q = 512'd0;

  // 2-stage registered XOR checksum trees (512 -> 128 -> 32 -> xor_csum_q)
  logic         c0_x1_v_q = 1'b0;
  logic [127:0] c0_x1_d_q = 128'd0;
  logic         c0_x2_v_q = 1'b0;
  logic [31:0]  c0_x2_d_q = 32'd0;

  logic         c1_x1_v_q = 1'b0;
  logic [127:0] c1_x1_d_q = 128'd0;
  logic         c1_x2_v_q = 1'b0;
  logic [31:0]  c1_x2_d_q = 32'd0;

  // 2-stage registered CSR handshake
  logic        csr_req_s1_q   = 1'b0;
  logic        csr_we_s1_q    = 1'b0;
  logic [10:0] csr_addr_s1_q  = 11'd0;
  logic [31:0] csr_wdata_s1_q = 32'd0;
  logic [31:0] csr_rmux_q     = 32'd0;

  // Single CARRY4 subtraction per issuer (runs in parallel with *_next_full compare)
  logic [25:0] c0_ar_sub, c1_ar_sub, aw_sub;
  logic        init_full_comb, c0_ar_next_full, c1_ar_next_full, aw_next_full;
  always_comb begin
    c0_ar_sub       = {1'b0, c0_ar_rem_m1_q} - {17'd0, burst_beats_q};
    c1_ar_sub       = {1'b0, c1_ar_rem_m1_q} - {17'd0, burst_beats_q};
    aw_sub          = {1'b0, aw_rem_m1_q}    - {17'd0, burst_beats_q};

    init_full_comb  = (|total_bursts_m1_q[24:9]) || (total_bursts_m1_q[8:0] >= burst_beats_q);
    c0_ar_next_full = (|c0_ar_rem_m1_q[24:10])   || (c0_ar_rem_m1_q[9:0]    >= burst_beats_x2_q);
    c1_ar_next_full = (|c1_ar_rem_m1_q[24:10])   || (c1_ar_rem_m1_q[9:0]    >= burst_beats_x2_q);
    aw_next_full    = (|aw_rem_m1_q[24:10])      || (aw_rem_m1_q[9:0]       >= burst_beats_x2_q);
  end

  logic running;
  assign running = run_q;

  // AXI4 AR channel drives
  logic c0_ar_want, c1_ar_want;
  assign c0_ar_want = run_q && c0_ar_rem_nz_q && (i_c0_rd_inflight < eff_max_out_q);
  assign c1_ar_want = run_par_rd_q && c1_ar_rem_nz_q && (i_c1_rd_inflight < eff_max_out_q);

  assign m0_axi.arid    = c0_arid_q;
  assign m0_axi.araddr  = {c0_ar_addr_q, 6'd0};
  assign m0_axi.arlen   = c0_ar_cur_len_q;
  assign m0_axi.arsize  = 3'b110; // 64B
  assign m0_axi.arburst = 2'b01;  // INCR
  assign m0_axi.arvalid = c0_ar_want;

  assign m1_axi.arid    = c1_arid_q;
  assign m1_axi.araddr  = {c1_ar_addr_q, 6'd0};
  assign m1_axi.arlen   = c1_ar_cur_len_q;
  assign m1_axi.arsize  = 3'b110;
  assign m1_axi.arburst = 2'b01;
  assign m1_axi.arvalid = c1_ar_want;

  // Split AW channel drives (zero cross-channel cfg mux)
  logic c0_aw_want, c1_aw_want, aw_fire_c0, aw_fire_c1, aw_fire;
  assign c0_aw_want = run_ch0_wr_q && aw_rem_nz_q
                    && (i_c0_wr_inflight < eff_max_out_q) && !wlen_full_q;
  assign c1_aw_want = run_ch1_wr_q && aw_rem_nz_q
                    && (i_c1_wr_inflight < eff_max_out_q) && !wlen_full_q;

  assign m0_axi.awid    = awid_q;
  assign m0_axi.awaddr  = {aw_addr_q, 6'd0};
  assign m0_axi.awlen   = aw_cur_len_q;
  assign m0_axi.awsize  = 3'b110;
  assign m0_axi.awburst = 2'b01;
  assign m0_axi.awvalid = c0_aw_want;

  assign m1_axi.awid    = awid_q;
  assign m1_axi.awaddr  = {aw_addr_q, 6'd0};
  assign m1_axi.awlen   = aw_cur_len_q;
  assign m1_axi.awsize  = 3'b110;
  assign m1_axi.awburst = 2'b01;
  assign m1_axi.awvalid = c1_aw_want;

  assign aw_fire_c0 = m0_axi.awvalid && m0_axi.awready;
  assign aw_fire_c1 = m1_axi.awvalid && m1_axi.awready;
  assign aw_fire    = aw_fire_c0 || aw_fire_c1;

  // W burst-length ring head pop (decoupled from w_fire)
  logic wlen_pop;
  assign wlen_pop = !wlen_hd_v_q && !wlen_empty_q;

  // AXI4 W channel drives (from registered 2-slot 512-bit skid out_d_q)
  logic w_fire, w_last_beat;
  assign w_last_beat = w_beat_last_q;

  assign m0_axi.wdata  = out_d_q;
  assign m0_axi.wstrb  = 64'hFFFF_FFFF_FFFF_FFFF;
  assign m0_axi.wlast  = w_last_beat;
  assign m0_axi.wvalid = run_ch0_wr_q && out_v_q && wlen_hd_v_q;

  assign m1_axi.wdata  = out_d_q;
  assign m1_axi.wstrb  = 64'hFFFF_FFFF_FFFF_FFFF;
  assign m1_axi.wlast  = w_last_beat;
  assign m1_axi.wvalid = run_ch1_wr_q && out_v_q && wlen_hd_v_q;

  assign w_fire = (m0_axi.wvalid && m0_axi.wready) || (m1_axi.wvalid && m1_axi.wready);

  assign m0_axi.bready = 1'b1;
  assign m1_axi.bready = 1'b1;

  // AXI4 R channel drives (0 dependency on CH1 wready / w_fire!)
  assign m0_axi.rready = run_par_rd_q || (run_wr_q && !skid_v_rready_q);
  assign m1_axi.rready = m1_rready_q;

  logic c0_r_fire, c1_r_fire;
  assign c0_r_fire = m0_axi.rvalid && m0_axi.rready;
  assign c1_r_fire = m1_axi.rvalid && m1_axi.rready;

  logic c0_ar_fire, c1_ar_fire;
  assign c0_ar_fire = m0_axi.arvalid && m0_axi.arready;
  assign c1_ar_fire = m1_axi.arvalid && m1_axi.arready;

  logic b_fire_any;
  assign b_fire_any = (m0_axi.bvalid && m0_axi.bready) || (m1_axi.bvalid && m1_axi.bready);

  logic err_any;
  assign err_any = err_resp_q | i_c0_err_partial | i_c0_err_unaligned | i_c1_err_partial | i_c1_err_unaligned;

  logic [4:0] wr_inflight_sel;
  assign wr_inflight_sel = is_mode_ch0_wr_q ? i_c0_wr_inflight : i_c1_wr_inflight;

  logic all_drained;
  always_comb begin
    if (is_mode_par_rd_q) begin
      all_drained = !c0_ar_rem_nz_q && !c1_ar_rem_nz_q
                 && !c0_r_rem_nz_q  && !c1_r_rem_nz_q
                 && !c0_x1_v_q && !c0_x2_v_q && !c1_x1_v_q && !c1_x2_v_q
                 && (i_c0_rd_inflight == 5'd0) && (i_c1_rd_inflight == 5'd0);
    end else begin
      all_drained = !c0_ar_rem_nz_q && !aw_rem_nz_q
                 && !c0_r_rem_nz_q  && !w_rem_nz_q
                 && !out_v_q && !skid_v_q && !wlen_hd_v_q && wlen_empty_q
                 && !c0_x1_v_q && !c0_x2_v_q
                 && (i_c0_rd_inflight == 5'd0) && (wr_inflight_sel == 5'd0);
    end
  end

  // CSR read mux (narrow 5-bit word decode on i_csr_addr[6:2])
  logic [31:0] rmux_comb;
  always_comb begin
    if (i_csr_addr[10:7] != 4'd0) begin
      rmux_comb = 32'hDEAD_BEEF;
    end else begin
      unique case (i_csr_addr[6:2])
        5'h00:   rmux_comb = SOCK_MAGIC;
        5'h01:   rmux_comb = SOCK_ABI_VER;
        5'h02:   rmux_comb = VENDOR_ID;
        5'h03:   rmux_comb = KERNEL_ID;
        5'h04:   rmux_comb = CAP_FLAGS;
        5'h05:   rmux_comb = CLK_KHZ;
        5'h06:   rmux_comb = 32'd0;
        5'h07:   rmux_comb = {29'd0, err_any, done_sticky_q, (running || start_pulse_q)};
        5'h08:   rmux_comb = cycle_cnt_q;
        5'h09:   rmux_comb = scratch_q;
        5'h10:   rmux_comb = {7'd0, src_addr_q};
        5'h11:   rmux_comb = {7'd0, dst_addr_q};
        5'h12:   rmux_comb = {7'd0, total_bursts_q};
        5'h13:   rmux_comb = {16'd0, cfg_q};
        5'h14:   rmux_comb = xor_mask_q;
        5'h15:   rmux_comb = xor_csum_q;
        5'h16:   rmux_comb = {rd_txns_q, wr_txns_q};
        5'h17:   rmux_comb = {12'd0, peak_q};
        5'h18:   rmux_comb = {27'd0, err_resp_q, i_c1_err_unaligned, i_c1_err_partial, i_c0_err_unaligned, i_c0_err_partial};
        default: rmux_comb = 32'hDEAD_BEEF;
      endcase
    end
  end

  // Combinational 512 -> 128 XOR fold (stage 1: 4:1 XOR = 1 LUT6 per bit)
  logic [511:0] mask512;
  assign mask512 = {16{eff_mask32_q}};

  logic [511:0] c0_beat_x, c1_beat_x;
  assign c0_beat_x = m0_axi.rdata ^ mask512;
  assign c1_beat_x = m1_axi.rdata ^ mask512;

  logic [127:0] c0_fold128, c1_fold128;
  logic [31:0]  c0_fold32, c1_fold32;
  always_comb begin
    c0_fold128 = c0_beat_x[127:0] ^ c0_beat_x[255:128] ^ c0_beat_x[383:256] ^ c0_beat_x[511:384];
    c1_fold128 = c1_beat_x[127:0] ^ c1_beat_x[255:128] ^ c1_beat_x[383:256] ^ c1_beat_x[511:384];
    c0_fold32  = c0_x1_d_q[31:0] ^ c0_x1_d_q[63:32] ^ c0_x1_d_q[95:64] ^ c0_x1_d_q[127:96];
    c1_fold32  = c1_x1_d_q[31:0] ^ c1_x1_d_q[63:32] ^ c1_x1_d_q[95:64] ^ c1_x1_d_q[127:96];
  end

  int idx;
  initial begin
    for (idx = 0; idx < MAX_OUT; idx = idx + 1)
      wlen_q[idx] = 8'd0;
  end

  axi_cfg_t next_cfg_w;
  assign next_cfg_w = axi_cfg_t'(csr_wdata_s1_q[15:0]);

  // Reset-free datapath/payload registers (all reads are gated by reset-cleared valid/empty flags;
  // one-hot write pointer guarantees pure FF inference with zero RAM32M usage).
  always_ff @(posedge clk) begin
    if (run_wr_q) begin
      if (!out_v_q) begin
        if (c0_r_fire)
          out_d_q <= c0_beat_x;
      end else if (!w_fire) begin
        if (c0_r_fire)
          skid_d_q <= c0_beat_x;
      end else begin
        if (skid_v_q)
          out_d_q <= skid_d_q;
        else if (c0_r_fire)
          out_d_q <= c0_beat_x;
      end
    end

    if (running) begin
      if (aw_fire) begin
        for (int i = 0; i < MAX_OUT; i = i + 1) begin
          if (wlen_wr_oh_q[i])
            wlen_q[i] <= aw_cur_len_q;
        end
      end

      if (c0_r_fire) c0_x1_d_q <= c0_fold128;
      if (c0_x1_v_q) c0_x2_d_q <= c0_fold32;
      if (c1_r_fire) c1_x1_d_q <= c1_fold128;
      if (c1_x1_v_q) c1_x2_d_q <= c1_fold32;
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      fsm_q            <= FSM_IDLE;
      m1_rready_q      <= 1'b0;
      run_q            <= 1'b0;
      run_ch0_wr_q     <= 1'b0;
      run_ch1_wr_q     <= 1'b0;
      run_par_rd_q     <= 1'b0;
      run_wr_q         <= 1'b0;
      src_addr_q       <= 25'd0;
      dst_addr_q       <= 25'd0;
      total_bursts_q    <= 25'd0;
      total_bursts_m1_q <= 25'd0;
      total_bursts_nz_q <= 1'b0;
      start_pulse_q     <= 1'b0;
      cfg_q            <= '{xor_en: 1'b0, mode: MODE_CH0_TO_CH1, max_out: 5'd16, axi_len: 8'd15};
      is_mode_ch1_wr_q <= 1'b1;
      is_mode_ch0_wr_q <= 1'b0;
      is_mode_par_rd_q <= 1'b0;
      eff_max_out_q    <= 5'd16;
      burst_beats_q    <= 9'd16;
      burst_beats_x2_q <= 10'd32;
      c0_ar_cur_len_q  <= 8'd0;
      c1_ar_cur_len_q  <= 8'd0;
      aw_cur_len_q     <= 8'd0;
      eff_mask32_q     <= 32'd0;
      xor_mask_q       <= 32'd0;
      scratch_q        <= 32'h4158_4934;
      done_sticky_q    <= 1'b0;
      err_resp_q       <= 1'b0;
      cycle_cnt_q      <= 32'd0;
      xor_csum_q       <= 32'd0;
      rd_txns_q        <= 16'd0;
      wr_txns_q        <= 16'd0;
      peak_q           <= '0;
      c0_ar_addr_q     <= 25'd0;
      c0_ar_rem_m1_q   <= 25'd0;
      c0_ar_rem_nz_q   <= 1'b0;
      c1_ar_addr_q     <= 25'd0;
      c1_ar_rem_m1_q   <= 25'd0;
      c1_ar_rem_nz_q   <= 1'b0;
      aw_addr_q        <= 25'd0;
      aw_rem_m1_q      <= 25'd0;
      aw_rem_nz_q      <= 1'b0;
      c0_r_rem_q       <= 25'd0;
      c0_r_rem_nz_q    <= 1'b0;
      c1_r_rem_q       <= 25'd0;
      c1_r_rem_nz_q    <= 1'b0;
      w_rem_q          <= 25'd0;
      w_rem_nz_q       <= 1'b0;
      c0_arid_q        <= 4'd0;
      c1_arid_q        <= 4'd0;
      awid_q           <= 4'd0;
      wlen_wr_oh_q     <= {{(MAX_OUT-1){1'b0}}, 1'b1};
      wlen_rd_ptr_q    <= 4'd0;
      wlen_cnt_q       <= 5'd0;
      wlen_empty_q     <= 1'b1;
      wlen_full_q      <= 1'b0;
      wlen_hd_v_q      <= 1'b0;
      w_beat_rem_q     <= 8'd0;
      w_beat_last_q    <= 1'b0;
      out_v_q          <= 1'b0;
      skid_v_q         <= 1'b0;
      skid_v_rready_q  <= 1'b0;
      c0_x1_v_q        <= 1'b0;
      c0_x2_v_q        <= 1'b0;
      c1_x1_v_q        <= 1'b0;
      c1_x2_v_q        <= 1'b0;
      csr_req_s1_q     <= 1'b0;
      csr_we_s1_q      <= 1'b0;
      csr_addr_s1_q    <= 11'd0;
      csr_wdata_s1_q   <= 32'd0;
      csr_rmux_q       <= 32'd0;
      o_csr_ack        <= 1'b0;
      o_csr_rdata      <= 32'd0;
    end else begin
      // 2-stage registered CSR handshake
      csr_req_s1_q   <= i_csr_req;
      csr_we_s1_q    <= i_csr_req && i_csr_we;
      csr_addr_s1_q  <= i_csr_addr;
      csr_wdata_s1_q <= i_csr_wdata;
      csr_rmux_q     <= rmux_comb;
      o_csr_ack      <= csr_req_s1_q;
      o_csr_rdata    <= csr_rmux_q;
      start_pulse_q  <= 1'b0;

      // Latch B error responses
      if ((m0_axi.bvalid && m0_axi.bready && (m0_axi.bresp != 2'b00)) ||
          (m1_axi.bvalid && m1_axi.bready && (m1_axi.bresp != 2'b00)))
        err_resp_q <= 1'b1;

      // CSR writes
      if (csr_req_s1_q && csr_we_s1_q) begin
        unique case (csr_addr_s1_q)
          SOCK_REG_SCRATCH: scratch_q      <= csr_wdata_s1_q;
          REG_SRC_ADDR:     src_addr_q     <= csr_wdata_s1_q[24:0];
          REG_DST_ADDR:     dst_addr_q     <= csr_wdata_s1_q[24:0];
          REG_TOTAL_BURSTS: begin
            total_bursts_q    <= csr_wdata_s1_q[24:0];
            total_bursts_m1_q <= csr_wdata_s1_q[24:0] - 25'd1;
            total_bursts_nz_q <= (csr_wdata_s1_q[24:0] != 25'd0);
          end
          REG_CFG: begin
            cfg_q            <= next_cfg_w;
            is_mode_ch1_wr_q <= (next_cfg_w.mode == MODE_CH0_TO_CH1);
            is_mode_ch0_wr_q <= (next_cfg_w.mode == MODE_CH0_TO_CH0);
            is_mode_par_rd_q <= (next_cfg_w.mode == MODE_PAR_RD_SUM);
            eff_max_out_q    <= (next_cfg_w.max_out == 5'd0) ? 5'd1 :
                                ((next_cfg_w.max_out > 5'd16) ? 5'd16 : next_cfg_w.max_out);
            burst_beats_q    <= {1'b0, next_cfg_w.axi_len} + 9'd1;
            burst_beats_x2_q <= {1'b0, next_cfg_w.axi_len, 1'b0} + 10'd2;
            eff_mask32_q     <= next_cfg_w.xor_en ? xor_mask_q : 32'd0;
          end
          REG_XOR_MASK: begin
            xor_mask_q   <= csr_wdata_s1_q;
            eff_mask32_q <= cfg_q.xor_en ? csr_wdata_s1_q : 32'd0;
          end
          SOCK_REG_CTRL: begin
            if (csr_wdata_s1_q[2])
              done_sticky_q <= 1'b0;
            if (csr_wdata_s1_q[1]) begin
              fsm_q        <= FSM_IDLE;
              m1_rready_q  <= 1'b0;
              run_q        <= 1'b0;
              run_ch0_wr_q <= 1'b0;
              run_ch1_wr_q <= 1'b0;
              run_par_rd_q <= 1'b0;
              run_wr_q     <= 1'b0;
            end
            if (csr_wdata_s1_q[0] && !csr_wdata_s1_q[1] && (fsm_q == FSM_IDLE) && !start_pulse_q && total_bursts_nz_q) begin
              start_pulse_q <= 1'b1;
              done_sticky_q <= 1'b0;
            end
          end
          default: ;
        endcase
      end

      // Registered 1-cycle run launch (decouples START from CSR decode & CARRY4)
      if (start_pulse_q) begin
        fsm_q          <= FSM_RUN;
        m1_rready_q    <= is_mode_par_rd_q;
        run_q          <= 1'b1;
        run_ch0_wr_q   <= is_mode_ch0_wr_q;
        run_ch1_wr_q   <= is_mode_ch1_wr_q;
        run_par_rd_q   <= is_mode_par_rd_q;
        run_wr_q       <= !is_mode_par_rd_q;
        done_sticky_q  <= 1'b0;
        err_resp_q     <= 1'b0;
        cycle_cnt_q    <= 32'd0;
        xor_csum_q     <= 32'd0;
        rd_txns_q      <= 16'd0;
        wr_txns_q      <= 16'd0;
        peak_q         <= '0;
        c0_ar_cur_len_q <= init_full_comb ? cfg_q.axi_len : total_bursts_m1_q[7:0];
        c1_ar_cur_len_q <= init_full_comb ? cfg_q.axi_len : total_bursts_m1_q[7:0];
        aw_cur_len_q    <= init_full_comb ? cfg_q.axi_len : total_bursts_m1_q[7:0];
        c0_ar_addr_q   <= src_addr_q;
        c0_ar_rem_m1_q <= total_bursts_m1_q;
        c0_ar_rem_nz_q <= 1'b1;
        c1_ar_addr_q   <= dst_addr_q;
        c1_ar_rem_m1_q <= total_bursts_m1_q;
        c1_ar_rem_nz_q <= is_mode_par_rd_q;
        aw_addr_q      <= dst_addr_q;
        aw_rem_m1_q    <= total_bursts_m1_q;
        aw_rem_nz_q    <= !is_mode_par_rd_q;
        c0_r_rem_q     <= total_bursts_q;
        c0_r_rem_nz_q  <= 1'b1;
        c1_r_rem_q     <= is_mode_par_rd_q ? total_bursts_q : 25'd0;
        c1_r_rem_nz_q  <= is_mode_par_rd_q;
        w_rem_q        <= is_mode_par_rd_q ? 25'd0 : total_bursts_q;
        w_rem_nz_q     <= !is_mode_par_rd_q;
        c0_arid_q      <= 4'd0;
        c1_arid_q      <= 4'd0;
        awid_q         <= 4'd0;
        eff_mask32_q   <= cfg_q.xor_en ? xor_mask_q : 32'd0;
        wlen_wr_oh_q   <= {{(MAX_OUT-1){1'b0}}, 1'b1};
        wlen_rd_ptr_q  <= 4'd0;
        wlen_cnt_q     <= 5'd0;
        wlen_empty_q   <= 1'b1;
        wlen_full_q    <= 1'b0;
        wlen_hd_v_q    <= 1'b0;
        w_beat_rem_q   <= 8'd0;
        w_beat_last_q  <= 1'b0;
        out_v_q        <= 1'b0;
        skid_v_q        <= 1'b0;
        skid_v_rready_q <= 1'b0;
        c0_x1_v_q       <= 1'b0;
        c0_x2_v_q      <= 1'b0;
        c1_x1_v_q      <= 1'b0;
        c1_x2_v_q      <= 1'b0;
      end

      // Active run progression
      if (running) begin
        cycle_cnt_q <= cycle_cnt_q + 32'd1;

        // Track peak outstanding watermarks across both channels
        if (i_c0_rd_inflight > peak_q.c0_rd) peak_q.c0_rd <= i_c0_rd_inflight;
        if (i_c0_wr_inflight > peak_q.c0_wr) peak_q.c0_wr <= i_c0_wr_inflight;
        if (i_c1_rd_inflight > peak_q.c1_rd) peak_q.c1_rd <= i_c1_rd_inflight;
        if (i_c1_wr_inflight > peak_q.c1_wr) peak_q.c1_wr <= i_c1_wr_inflight;

        // AR issue tracking (single CARRY4 chain, pre-registered cur_len)
        if (c0_ar_fire) begin
          c0_ar_addr_q    <= c0_ar_addr_q + {16'd0, burst_beats_q};
          c0_arid_q       <= c0_arid_q + 4'd1;
          rd_txns_q       <= rd_txns_q + 16'd1;
          c0_ar_cur_len_q <= c0_ar_next_full ? cfg_q.axi_len : c0_ar_sub[7:0];
          if (c0_ar_sub[25])
            c0_ar_rem_nz_q <= 1'b0;
          else
            c0_ar_rem_m1_q <= c0_ar_sub[24:0];
        end
        if (c1_ar_fire) begin
          c1_ar_addr_q    <= c1_ar_addr_q + {16'd0, burst_beats_q};
          c1_arid_q       <= c1_arid_q + 4'd1;
          rd_txns_q       <= rd_txns_q + 16'd1;
          c1_ar_cur_len_q <= c1_ar_next_full ? cfg_q.axi_len : c1_ar_sub[7:0];
          if (c1_ar_sub[25])
            c1_ar_rem_nz_q <= 1'b0;
          else
            c1_ar_rem_m1_q <= c1_ar_sub[24:0];
        end

        // AW issue & W burst-length ring tracking + 1-entry head cache (one-hot write pointer)
        if (aw_fire) begin
          aw_addr_q    <= aw_addr_q + {16'd0, burst_beats_q};
          awid_q       <= awid_q + 4'd1;
          aw_cur_len_q <= aw_next_full ? cfg_q.axi_len : aw_sub[7:0];
          wlen_wr_oh_q <= {wlen_wr_oh_q[MAX_OUT-2:0], wlen_wr_oh_q[MAX_OUT-1]};
          if (aw_sub[25])
            aw_rem_nz_q <= 1'b0;
          else
            aw_rem_m1_q <= aw_sub[24:0];
        end
        if (b_fire_any)
          wr_txns_q <= wr_txns_q + 16'd1;

        if (wlen_pop) begin
          wlen_hd_v_q   <= 1'b1;
          w_beat_rem_q  <= wlen_q[wlen_rd_ptr_q];
          w_beat_last_q <= (wlen_q[wlen_rd_ptr_q] == 8'd0);
          wlen_rd_ptr_q <= wlen_rd_ptr_q + 4'd1;
        end else if (w_fire) begin
          if (w_beat_last_q) begin
            wlen_hd_v_q   <= 1'b0;
            w_beat_rem_q  <= 8'd0;
            w_beat_last_q <= 1'b0;
          end else begin
            w_beat_rem_q  <= w_beat_rem_q - 8'd1;
            w_beat_last_q <= (w_beat_rem_q == 8'd1);
          end
        end

        unique case ({aw_fire, wlen_pop})
          2'b10: begin
            wlen_cnt_q   <= wlen_cnt_q + 5'd1;
            wlen_empty_q <= 1'b0;
            wlen_full_q  <= (wlen_cnt_q == 5'd15);
          end
          2'b01: begin
            wlen_cnt_q   <= wlen_cnt_q - 5'd1;
            wlen_full_q  <= 1'b0;
            wlen_empty_q <= (wlen_cnt_q == 5'd1);
          end
          default: ;
        endcase

        if (w_fire) begin
          w_rem_q <= w_rem_q - 25'd1;
          if (w_rem_q == 25'd1)
            w_rem_nz_q <= 1'b0;
        end

        // R beat counters
        if (c0_r_fire) begin
          c0_r_rem_q <= c0_r_rem_q - 25'd1;
          if (c0_r_rem_q == 25'd1)
            c0_r_rem_nz_q <= 1'b0;
        end
        if (c1_r_fire) begin
          c1_r_rem_q <= c1_r_rem_q - 25'd1;
          if (c1_r_rem_q == 25'd1)
            c1_r_rem_nz_q <= 1'b0;
        end

        // 2-entry registered 512-bit copy+XOR skid buffer valid flags
        if (!is_mode_par_rd_q) begin
          if (!out_v_q) begin
            if (c0_r_fire)
              out_v_q <= 1'b1;
          end else if (!w_fire) begin
            if (c0_r_fire) begin
              skid_v_q        <= 1'b1;
              skid_v_rready_q <= 1'b1;
            end
          end else begin
            if (skid_v_q) begin
              skid_v_q        <= 1'b0;
              skid_v_rready_q <= 1'b0;
            end
            else if (!c0_r_fire)
              out_v_q <= 1'b0;
          end
        end

        // 2-stage registered XOR checksum tree valid flags
        c0_x1_v_q <= c0_r_fire;
        c0_x2_v_q <= c0_x1_v_q;
        c1_x1_v_q <= c1_r_fire;
        c1_x2_v_q <= c1_x1_v_q;

        // Associative XOR fold into xor_csum_q
        unique case ({c0_x2_v_q, c1_x2_v_q})
          2'b10: xor_csum_q <= xor_csum_q ^ c0_x2_d_q;
          2'b01: xor_csum_q <= xor_csum_q ^ c1_x2_d_q;
          2'b11: xor_csum_q <= xor_csum_q ^ c0_x2_d_q ^ c1_x2_d_q;
          default: ;
        endcase

        if (all_drained) begin
          fsm_q         <= FSM_IDLE;
          m1_rready_q   <= 1'b0;
          run_q         <= 1'b0;
          run_ch0_wr_q  <= 1'b0;
          run_ch1_wr_q  <= 1'b0;
          run_par_rd_q  <= 1'b0;
          run_wr_q      <= 1'b0;
          done_sticky_q <= 1'b1;
        end
      end
    end
  end
endmodule

`default_nettype wire
