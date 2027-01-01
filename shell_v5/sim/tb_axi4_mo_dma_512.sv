`default_nettype none
`timescale 1ps / 1ps

// Full SV-2023 testbench (Verilator 5.055) for axi4_mo_dma_512_v1
// Through compute_socket_csr_cdc + dual compute_socket_mem_cdc (CH0 & CH1)
module tb_axi4_mo_dma_512;
  `include "compute_socket_v1_defs.vh"

  logic sys_clk  = 1'b0; // 100 MHz
  logic comp_clk = 1'b0; // 200 MHz
  always #5000 sys_clk  = ~sys_clk;
  always #2500 comp_clk = ~comp_clk;

  logic sys_rst_n = 1'b0;
  logic soft_rst  = 1'b0;
  logic comp_rst_n;

  // CSR portal
  logic        sys_req = 1'b0, sys_we = 1'b0;
  logic [10:0] sys_addr = 11'd0;
  logic [31:0] sys_wdata = 32'd0;
  logic        sys_ack;
  logic [31:0] sys_rdata;
  logic        k_csr_req, k_csr_we, k_csr_ack;
  logic [10:0] k_csr_addr;
  logic [31:0] k_csr_wdata, k_csr_rdata;
  logic        c0_q, c1_q;

  compute_socket_csr_cdc u_csr (
    .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
    .i_soft_rst(soft_rst), .i_clr_sticky(1'b0), .i_mem_quiescent(c0_q && c1_q),
    .i_sys_req(sys_req), .i_sys_we(sys_we), .i_sys_addr(sys_addr), .i_sys_wdata(sys_wdata),
    .o_sys_ack(sys_ack), .o_sys_rdata(sys_rdata),
    .o_comp_clk_alive(), .o_comp_rst_active(), .o_timeout_sticky(),
    .comp_clk(comp_clk), .o_comp_rst_n(comp_rst_n),
    .o_comp_req(k_csr_req), .o_comp_we(k_csr_we), .o_comp_addr(k_csr_addr), .o_comp_wdata(k_csr_wdata),
    .i_comp_ack(k_csr_ack), .i_comp_rdata(k_csr_rdata)
  );

  // CH0 & CH1 Native-512 CDC bridges
  logic         m0_req_v, m0_req_we, m0_req_rdy, m0_wr_done, m0_rd_v, m0_rd_rdy;
  logic [24:0]  m0_req_addr;
  logic [511:0] m0_req_wdata, m0_rd_data;
  logic         c0_stb, c0_we;
  logic [24:0]  c0_addr;
  logic [511:0] c0_wdata, c0_rdata;
  logic         c0_wr_done = 1'b0, c0_rd_v = 1'b0;
  logic [7:0]   c0_inflight = 8'd0;

  logic         m1_req_v, m1_req_we, m1_req_rdy, m1_wr_done, m1_rd_v, m1_rd_rdy;
  logic [24:0]  m1_req_addr;
  logic [511:0] m1_req_wdata, m1_rd_data;
  logic         c1_stb, c1_we;
  logic [24:0]  c1_addr;
  logic [511:0] c1_wdata, c1_rdata;
  logic         c1_wr_done = 1'b0, c1_rd_v = 1'b0;
  logic [7:0]   c1_inflight = 8'd0;

  compute_socket_mem_cdc #(.ENABLE(1)) u_c0 (
    .sys_clk(sys_clk), .sys_rst_n(sys_rst_n), .comp_clk(comp_clk), .comp_rst_n(comp_rst_n),
    .i_drain_req(soft_rst), .o_sys_quiescent(c0_q),
    .i_req_valid(m0_req_v), .i_req_we(m0_req_we), .i_req_addr(m0_req_addr), .i_req_wdata(m0_req_wdata),
    .o_req_ready(m0_req_rdy), .o_wr_done(m0_wr_done), .o_rd_valid(m0_rd_v), .o_rd_data(m0_rd_data), .i_rd_ready(m0_rd_rdy),
    .o_sys_en(), .o_sys_stb(c0_stb), .o_sys_we(c0_we), .o_sys_addr(c0_addr), .o_sys_wdata(c0_wdata),
    .i_sys_stall(1'b0), .i_sys_wr_done(c0_wr_done), .i_sys_rd_valid(c0_rd_v), .i_sys_rd_data(c0_rdata), .i_sys_inflight(c0_inflight)
  );

  compute_socket_mem_cdc #(.ENABLE(1)) u_c1 (
    .sys_clk(sys_clk), .sys_rst_n(sys_rst_n), .comp_clk(comp_clk), .comp_rst_n(comp_rst_n),
    .i_drain_req(soft_rst), .o_sys_quiescent(c1_q),
    .i_req_valid(m1_req_v), .i_req_we(m1_req_we), .i_req_addr(m1_req_addr), .i_req_wdata(m1_req_wdata),
    .o_req_ready(m1_req_rdy), .o_wr_done(m1_wr_done), .o_rd_valid(m1_rd_v), .o_rd_data(m1_rd_data), .i_rd_ready(m1_rd_rdy),
    .o_sys_en(), .o_sys_stb(c1_stb), .o_sys_we(c1_we), .o_sys_addr(c1_addr), .o_sys_wdata(c1_wdata),
    .i_sys_stall(1'b0), .i_sys_wr_done(c1_wr_done), .i_sys_rd_valid(c1_rd_v), .i_sys_rd_data(c1_rdata), .i_sys_inflight(c1_inflight)
  );

  compute_kernel_top u_dut (
    .clk(comp_clk), .rst_n(comp_rst_n),
    .i_csr_req(k_csr_req), .i_csr_we(k_csr_we), .i_csr_addr(k_csr_addr), .i_csr_wdata(k_csr_wdata),
    .o_csr_ack(k_csr_ack), .o_csr_rdata(k_csr_rdata),
    .o_m0_req_valid(m0_req_v), .o_m0_req_we(m0_req_we), .o_m0_req_addr(m0_req_addr), .o_m0_req_wdata(m0_req_wdata),
    .i_m0_req_ready(m0_req_rdy), .i_m0_wr_done(m0_wr_done), .i_m0_rd_valid(m0_rd_v), .i_m0_rd_data(m0_rd_data), .o_m0_rd_ready(m0_rd_rdy),
    .o_m1_req_valid(m1_req_v), .o_m1_req_we(m1_req_we), .o_m1_req_addr(m1_req_addr), .o_m1_req_wdata(m1_req_wdata),
    .i_m1_req_ready(m1_req_rdy), .i_m1_wr_done(m1_wr_done), .i_m1_rd_valid(m1_rd_v), .i_m1_rd_data(m1_rd_data), .o_m1_rd_ready(m1_rd_rdy),
    .i_s_axis_valid(1'b0), .i_s_axis_data(256'd0), .i_s_axis_keep(32'd0), .i_s_axis_last(1'b0),
    .o_s_axis_ready(), .o_m_axis_valid(), .o_m_axis_data(), .o_m_axis_keep(), .o_m_axis_last(), .i_m_axis_ready(1'b1)
  );

  // Dual-channel behavioral ECC DDR3 models with realistic 16-cycle read latency
  logic [511:0] ddr0 [0:255];
  logic [511:0] ddr1 [0:255];
  logic [511:0] c0_rp [0:15];
  logic [15:0]  c0_rv = 16'd0;
  logic [511:0] c1_rp [0:15];
  logic [15:0]  c1_rv = 16'd0;

  always_ff @(posedge sys_clk) begin
    int k;
    c0_wr_done <= 1'b0;
    c1_wr_done <= 1'b0;
    if (!sys_rst_n) begin
      c0_rv <= 16'd0; c0_rd_v <= 1'b0; c0_inflight <= 8'd0;
      c1_rv <= 16'd0; c1_rd_v <= 1'b0; c1_inflight <= 8'd0;
    end else begin
      c0_rv <= {c0_rv[14:0], 1'b0};
      c1_rv <= {c1_rv[14:0], 1'b0};
      for (k = 15; k > 0; k = k - 1) begin
        c0_rp[k] <= c0_rp[k-1];
        c1_rp[k] <= c1_rp[k-1];
      end
      if (c0_stb) begin
        if (c0_we) begin ddr0[c0_addr[7:0]] <= c0_wdata; c0_wr_done <= 1'b1; end
        else begin c0_rp[0] <= ddr0[c0_addr[7:0]]; c0_rv[0] <= 1'b1; end
      end
      if (c1_stb) begin
        if (c1_we) begin ddr1[c1_addr[7:0]] <= c1_wdata; c1_wr_done <= 1'b1; end
        else begin c1_rp[0] <= ddr1[c1_addr[7:0]]; c1_rv[0] <= 1'b1; end
      end
      c0_rd_v  <= c0_rv[15];
      c0_rdata <= c0_rp[15];
      c1_rd_v  <= c1_rv[15];
      c1_rdata <= c1_rp[15];
    end
  end

  function automatic logic [511:0] pat512(input int idx);
    for (int w = 0; w < 16; w++)
      pat512[32*w +: 32] = 32'h3300_0000 ^ (idx * 32'h0103_0007) ^ (w * 32'h1122_3344);
  endfunction

  function automatic logic [31:0] fold32(input logic [511:0] v);
    logic [31:0] acc = 32'd0;
    for (int w = 0; w < 16; w++) acc ^= v[32*w +: 32];
    return acc;
  endfunction

  task automatic csr_write(input logic [10:0] addr, input logic [31:0] data);
    int g;
    @(posedge sys_clk);
    sys_req <= 1'b1; sys_we <= 1'b1; sys_addr <= addr; sys_wdata <= data;
    @(posedge sys_clk);
    sys_req <= 1'b0;
    g = 0;
    while (!sys_ack && g < 300) begin @(posedge sys_clk); g++; end
    if (!sys_ack) begin $display("FATAL CSR WR timeout 0x%03h", addr); $fatal(1); end
  endtask

  task automatic csr_read(input logic [10:0] addr, output logic [31:0] data);
    int g;
    @(posedge sys_clk);
    sys_req <= 1'b1; sys_we <= 1'b0; sys_addr <= addr;
    @(posedge sys_clk);
    sys_req <= 1'b0;
    g = 0;
    while (!sys_ack && g < 300) begin @(posedge sys_clk); g++; end
    if (!sys_ack) begin $display("FATAL CSR RD timeout 0x%03h", addr); $fatal(1); end
    data = sys_rdata;
  endtask

  task automatic run_and_wait(input logic [31:0] src, input logic [31:0] dst, input logic [31:0] n,
                              input logic [7:0] alen, input logic [4:0] mo, input logic [1:0] mode,
                              input logic xoren, input logic [31:0] xmask,
                              output logic [31:0] cyc, output logic [31:0] csum, output logic [31:0] peak, output logic [31:0] errs);
    logic [31:0] st;
    int g;
    csr_write(11'h040, src);
    csr_write(11'h044, dst);
    csr_write(11'h048, n);
    csr_write(11'h04C, {16'd0, xoren, mode, mo, alen});
    csr_write(11'h050, xmask);
    csr_write(SOCK_REG_CTRL, 32'h05); // CLR_DONE + START
    g = 0;
    st = 32'd1;
    while ((st[0] || !st[1]) && g < 4000) begin
      csr_read(SOCK_REG_STATUS, st);
      g++;
    end
    if (!st[1]) begin $display("FATAL engine timeout st=0x%08h", st); $fatal(1); end
    csr_read(SOCK_REG_CYCLE_CNT, cyc);
    csr_read(11'h054, csum);
    csr_read(11'h05C, peak);
    csr_read(11'h060, errs);
  endtask

  initial begin
    logic [31:0] rv, cyc1, cyc8, csum, peak, errs, exp_csum;
    for (int i = 0; i < 256; i++) begin
      ddr0[i] = pat512(i);
      ddr1[i] = 512'd0;
    end
    repeat (16) @(posedge sys_clk);
    sys_rst_n = 1'b1;
    repeat (24) @(posedge sys_clk);

    // [1] Discovery & scratch
    csr_read(SOCK_REG_MAGIC, rv);     if (rv !== SOCK_MAGIC) $fatal(1);
    csr_read(SOCK_REG_VENDOR_ID, rv); if (rv !== 32'h4F50_454E) $fatal(1);
    csr_read(SOCK_REG_KERNEL_ID, rv); if (rv !== 32'h0005_0100) $fatal(1);
    csr_read(SOCK_REG_SCRATCH, rv);   if (rv !== 32'h4158_4934) $fatal(1);
    csr_write(SOCK_REG_SCRATCH, 32'h5356_3233);
    csr_read(SOCK_REG_SCRATCH, rv);   if (rv !== 32'h5356_3233) $fatal(1);
    $display("  OK [1] SV-2023 discovery + scratch verified");

    // [2] Mode 0 (CH0 -> CH1) A/B: MAX_OUT=1 vs MAX_OUT=8 (64 bursts = 4 KiB)
    exp_csum = 32'd0;
    for (int i = 0; i < 64; i++) exp_csum ^= fold32(pat512(i) ^ {16{32'h5A5A_1234}});
    run_and_wait(32'd0, 32'd0, 32'd64, 8'd3, 5'd1, 2'd0, 1'b1, 32'h5A5A_1234, cyc1, csum, peak, errs);
    if (csum !== exp_csum || errs !== 32'd0) begin $display("FAIL MO=1 csum=0x%08h exp=0x%08h errs=0x%08h", csum, exp_csum, errs); $fatal(1); end
    for (int i = 0; i < 64; i++)
      if (ddr1[i] !== (pat512(i) ^ {16{32'h5A5A_1234}})) begin $display("FAIL MO=1 ddr1[%0d]", i); $fatal(1); end

    for (int i = 0; i < 64; i++) ddr1[i] = 512'd0;
    run_and_wait(32'd0, 32'd0, 32'd64, 8'd3, 5'd8, 2'd0, 1'b1, 32'h5A5A_1234, cyc8, csum, peak, errs);
    if (csum !== exp_csum || errs !== 32'd0) begin $display("FAIL MO=8 csum=0x%08h exp=0x%08h errs=0x%08h", csum, exp_csum, errs); $fatal(1); end
    for (int i = 0; i < 64; i++)
      if (ddr1[i] !== (pat512(i) ^ {16{32'h5A5A_1234}})) begin $display("FAIL MO=8 ddr1[%0d]", i); $fatal(1); end
    if ((peak & 5'h1F) < 4 || cyc8 >= cyc1) begin
      $display("FAIL MO speedup: peak_c0_rd=%0d cyc1=%0d cyc8=%0d", peak & 5'h1F, cyc1, cyc8); $fatal(1);
    end
    $display("  OK [2] Mode 0 CH0->CH1 A/B: cyc(MO=1)=%0d vs cyc(MO=8)=%0d peak_rd=%0d peak_wr=%0d", cyc1, cyc8, peak[4:0], peak[9:5]);

    // [3] Mode 1 (CH0 -> CH0 copy+XOR, 32 bursts)
    exp_csum = 32'd0;
    for (int i = 0; i < 32; i++) exp_csum ^= fold32(pat512(i) ^ {16{32'h00FF_AA55}});
    run_and_wait(32'd0, 32'd128, 32'd32, 8'd7, 5'd4, 2'd1, 1'b1, 32'h00FF_AA55, cyc8, csum, peak, errs);
    if (csum !== exp_csum || errs !== 32'd0) begin $display("FAIL Mode1"); $fatal(1); end
    for (int i = 0; i < 32; i++)
      if (ddr0[128+i] !== (pat512(i) ^ {16{32'h00FF_AA55}})) begin $display("FAIL Mode1 ddr0[%0d]", 128+i); $fatal(1); end
    $display("  OK [3] Mode 1 CH0->CH0 copy+XOR bit-exact (cyc=%0d)", cyc8);

    // [4] Mode 2 (CH0 + CH1 parallel read-checksum, 64+64 bursts)
    exp_csum = 32'd0;
    for (int i = 0; i < 64; i++) exp_csum ^= fold32(ddr0[i]) ^ fold32(ddr1[i]);
    run_and_wait(32'd0, 32'd0, 32'd64, 8'd3, 5'd8, 2'd2, 1'b0, 32'd0, cyc8, csum, peak, errs);
    if (csum !== exp_csum || errs !== 32'd0) begin $display("FAIL Mode2 csum=0x%08h exp=0x%08h", csum, exp_csum); $fatal(1); end
    $display("  OK [4] Mode 2 CH0+CH1 parallel read-checksum bit-exact (cyc=%0d peak_c0=%0d peak_c1=%0d)", cyc8, peak[4:0], peak[14:10]);

    // [5] soft_rst recovery
    soft_rst = 1'b1; repeat (8) @(posedge sys_clk);
    soft_rst = 1'b0; repeat (16) @(posedge sys_clk);
    csr_read(SOCK_REG_SCRATCH, rv);
    if (rv !== 32'h4158_4934) begin $display("FAIL soft_rst scratch=0x%08h", rv); $fatal(1); end
    $display("PASS tb_axi4_mo_dma_512 (SV-2023 read_slang + dual-channel 16-MO AXI4-512 ALL 5 TESTS PASSED)");
    $finish;
  end
endmodule

`default_nettype wire
