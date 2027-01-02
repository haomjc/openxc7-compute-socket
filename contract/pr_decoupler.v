`default_nettype none
`timescale 1ns / 1ps

// Lossless 2-entry registered valid/ready skid buffer with synchronous clamp.
// Both forward (m_valid/m_data) and backward (s_ready) paths are pure FFs:
//   - Zero combinational paths across the PR boundary in either direction.
//   - 1 beat/cycle throughput with 0 bubbles when m_ready == 1.
//   - Synchronous clr forces m_valid=0, m_data=0, and s_ready=0.
module pr_skid_slice #(
    parameter integer W = 32
) (
    input  wire         clk,
    input  wire         clr,
    input  wire         s_valid,
    output wire         s_ready,
    input  wire [W-1:0] s_data,
    output wire         m_valid,
    input  wire         m_ready,
    output wire [W-1:0] m_data
);
    reg         main_valid_q;
    reg [W-1:0] main_data_q;
    reg         skid_valid_q;
    reg [W-1:0] skid_data_q;
    reg         s_ready_q;

    assign m_valid = main_valid_q;
    assign m_data  = main_data_q;
    assign s_ready = s_ready_q;

    wire s_fire = s_valid && s_ready_q;
    wire m_fire = main_valid_q && m_ready;

    always @(posedge clk) begin
        if (clr) begin
            main_valid_q <= 1'b0;
            main_data_q  <= {W{1'b0}};
            skid_valid_q <= 1'b0;
            skid_data_q  <= {W{1'b0}};
            s_ready_q    <= 1'b0;
        end else begin
            if (s_fire && m_fire) begin
                if (skid_valid_q) begin
                    main_valid_q <= 1'b1;
                    main_data_q  <= skid_data_q;
                    skid_valid_q <= 1'b1;
                    skid_data_q  <= s_data;
                    s_ready_q    <= 1'b0;
                end else begin
                    main_valid_q <= 1'b1;
                    main_data_q  <= s_data;
                    skid_valid_q <= 1'b0;
                    s_ready_q    <= 1'b1;
                end
            end else if (s_fire) begin
                if (!main_valid_q) begin
                    main_valid_q <= 1'b1;
                    main_data_q  <= s_data;
                    skid_valid_q <= 1'b0;
                    s_ready_q    <= 1'b1;
                end else begin
                    skid_valid_q <= 1'b1;
                    skid_data_q  <= s_data;
                    s_ready_q    <= 1'b0;
                end
            end else if (m_fire) begin
                if (skid_valid_q) begin
                    main_valid_q <= 1'b1;
                    main_data_q  <= skid_data_q;
                    skid_valid_q <= 1'b0;
                    skid_data_q  <= {W{1'b0}};
                    s_ready_q    <= 1'b1;
                end else begin
                    main_valid_q <= 1'b0;
                    main_data_q  <= {W{1'b0}};
                    skid_valid_q <= 1'b0;
                    s_ready_q    <= 1'b1;
                end
            end else begin
                s_ready_q <= !skid_valid_q;
            end
        end
    end
endmodule

// Compute Socket v1 - Multi-Mode PR Boundary Decoupler (static region).
// Sits between static u_sock_*_cdc bridges and the reconfigurable u_compute_zone.
// DATA_PLANE_MODE:
//   0 (default) = MVE legacy registered passthrough on all planes.
//   1           = 0-latency combinational clamp (dec_q || !i_s_rst_n ? 0 : in)
//                 on data/CSR planes; o_k_rst_n and dec_q remain registered.
//   2           = Lossless 2-entry registered skid-buffer slices on all 6
//                 valid/ready streams (m0_req, m0_rd, m1_req, m1_rd, s_axis,
//                 m_axis), with o_k_rst_n, wr_done, and CSR registered.
// ENABLE_CH0 / ENABLE_CH1 / ENABLE_AXIS gate disabled planes to constant 0 in
// Modes 1 and 2 (ignored in Mode 0 to preserve exact MVE legacy behavior).
module pr_decoupler #(
    parameter integer DATA_PLANE_MODE = 0,
    parameter integer ENABLE_CH0      = 1,
    parameter integer ENABLE_CH1      = 1,
    parameter integer ENABLE_AXIS     = 1
) (
    input  wire         sys_clk,
    input  wire         sys_rst_n,
    input  wire         comp_clk,

    input  wire         i_pr_decouple_sys,
    output wire         o_decoupled_sys,

    input  wire         i_s_rst_n,
    output wire         o_k_rst_n,

    // Plane 1: CSR (comp_clk domain)
    input  wire         i_s_csr_req,
    input  wire         i_s_csr_we,
    input  wire [10:0]  i_s_csr_addr,
    input  wire [31:0]  i_s_csr_wdata,
    output wire         o_k_csr_req,
    output wire         o_k_csr_we,
    output wire [10:0]  o_k_csr_addr,
    output wire [31:0]  o_k_csr_wdata,

    input  wire         i_k_csr_ack,
    input  wire [31:0]  i_k_csr_rdata,
    output wire         o_s_csr_ack,
    output wire [31:0]  o_s_csr_rdata,

    // Plane 2: Native 512-bit Memory Channel 0 (comp_clk domain)
    input  wire         i_k_m0_req_valid,
    input  wire         i_k_m0_req_we,
    input  wire [24:0]  i_k_m0_req_addr,
    input  wire [511:0] i_k_m0_req_wdata,
    input  wire         i_k_m0_rd_ready,
    output wire         o_s_m0_req_valid,
    output wire         o_s_m0_req_we,
    output wire [24:0]  o_s_m0_req_addr,
    output wire [511:0] o_s_m0_req_wdata,
    output wire         o_s_m0_rd_ready,

    input  wire         i_s_m0_req_ready,
    input  wire         i_s_m0_wr_done,
    input  wire         i_s_m0_rd_valid,
    input  wire [511:0] i_s_m0_rd_data,
    output wire         o_k_m0_req_ready,
    output wire         o_k_m0_wr_done,
    output wire         o_k_m0_rd_valid,
    output wire [511:0] o_k_m0_rd_data,

    // Plane 2: Native 512-bit Memory Channel 1 (comp_clk domain)
    input  wire         i_k_m1_req_valid,
    input  wire         i_k_m1_req_we,
    input  wire [24:0]  i_k_m1_req_addr,
    input  wire [511:0] i_k_m1_req_wdata,
    input  wire         i_k_m1_rd_ready,
    output wire         o_s_m1_req_valid,
    output wire         o_s_m1_req_we,
    output wire [24:0]  o_s_m1_req_addr,
    output wire [511:0] o_s_m1_req_wdata,
    output wire         o_s_m1_rd_ready,

    input  wire         i_s_m1_req_ready,
    input  wire         i_s_m1_wr_done,
    input  wire         i_s_m1_rd_valid,
    input  wire [511:0] i_s_m1_rd_data,
    output wire         o_k_m1_req_ready,
    output wire         o_k_m1_wr_done,
    output wire         o_k_m1_rd_valid,
    output wire [511:0] o_k_m1_rd_data,

    // Plane 3: 256-bit AXI-Stream Bypass (comp_clk domain)
    input  wire         i_s_s_axis_valid,
    input  wire [255:0] i_s_s_axis_data,
    input  wire [31:0]  i_s_s_axis_keep,
    input  wire         i_s_s_axis_last,
    input  wire         i_s_m_axis_ready,
    output wire         o_k_s_axis_valid,
    output wire [255:0] o_k_s_axis_data,
    output wire [31:0]  o_k_s_axis_keep,
    output wire         o_k_s_axis_last,
    output wire         o_k_m_axis_ready,

    input  wire         i_k_s_axis_ready,
    input  wire         i_k_m_axis_valid,
    input  wire [255:0] i_k_m_axis_data,
    input  wire [31:0]  i_k_m_axis_keep,
    input  wire         i_k_m_axis_last,
    output wire         o_s_s_axis_ready,
    output wire         o_s_m_axis_valid,
    output wire [255:0] o_s_m_axis_data,
    output wire [31:0]  o_s_m_axis_keep,
    output wire         o_s_m_axis_last
);
    // 2-FF CDC of decouple control into comp_clk (never cleared by kernel soft reset i_s_rst_n)
    (* ASYNC_REG = "TRUE" *) reg dec_s1, dec_s2;
    reg dec_q;

    always @(posedge comp_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            dec_s1 <= 1'b0;
            dec_s2 <= 1'b0;
            dec_q  <= 1'b0;
        end else begin
            dec_s1 <= i_pr_decouple_sys;
            dec_s2 <= dec_s1;
            dec_q  <= dec_s2;
        end
    end

    // 2-FF CDC of decoupled status back to sys_clk
    (* ASYNC_REG = "TRUE" *) reg dec_ack_s1, dec_ack_s2;

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            dec_ack_s1 <= 1'b0;
            dec_ack_s2 <= 1'b0;
        end else begin
            dec_ack_s1 <= dec_q;
            dec_ack_s2 <= dec_ack_s1;
        end
    end

    assign o_decoupled_sys = dec_ack_s2;

    wire clamp_w = (!i_s_rst_n || dec_q);

    // Kernel reset is always registered on comp_clk across all modes
    reg k_rst_n_q;
    always @(posedge comp_clk) begin
        if (clamp_w) k_rst_n_q <= 1'b0;
        else         k_rst_n_q <= 1'b1;
    end
    assign o_k_rst_n = k_rst_n_q;

    generate
        if (DATA_PLANE_MODE == 0) begin : g_mode0_reg
            reg         k_csr_req_q, k_csr_we_q, s_csr_ack_q;
            reg [10:0]  k_csr_addr_q;
            reg [31:0]  k_csr_wdata_q, s_csr_rdata_q;
            reg         s_m0_req_valid_q, s_m0_req_we_q, s_m0_rd_ready_q;
            reg [24:0]  s_m0_req_addr_q;
            reg [511:0] s_m0_req_wdata_q, k_m0_rd_data_q;
            reg         k_m0_req_ready_q, k_m0_wr_done_q, k_m0_rd_valid_q;
            reg         s_m1_req_valid_q, s_m1_req_we_q, s_m1_rd_ready_q;
            reg [24:0]  s_m1_req_addr_q;
            reg [511:0] s_m1_req_wdata_q, k_m1_rd_data_q;
            reg         k_m1_req_ready_q, k_m1_wr_done_q, k_m1_rd_valid_q;
            reg         k_s_axis_valid_q, k_s_axis_last_q, k_m_axis_ready_q;
            reg [255:0] k_s_axis_data_q, s_m_axis_data_q;
            reg [31:0]  k_s_axis_keep_q, s_m_axis_keep_q;
            reg         s_s_axis_ready_q, s_m_axis_valid_q, s_m_axis_last_q;

            always @(posedge comp_clk) begin
                if (clamp_w) begin
                    k_csr_req_q      <= 1'b0;   k_csr_we_q       <= 1'b0;
                    k_csr_addr_q     <= 11'd0;  k_csr_wdata_q    <= 32'd0;
                    s_csr_ack_q      <= 1'b0;   s_csr_rdata_q    <= 32'd0;
                    s_m0_req_valid_q <= 1'b0;   s_m0_req_we_q    <= 1'b0;
                    s_m0_req_addr_q  <= 25'd0;  s_m0_req_wdata_q <= 512'd0;
                    s_m0_rd_ready_q  <= 1'b0;   k_m0_req_ready_q <= 1'b0;
                    k_m0_wr_done_q   <= 1'b0;   k_m0_rd_valid_q  <= 1'b0;
                    k_m0_rd_data_q   <= 512'd0;
                    s_m1_req_valid_q <= 1'b0;   s_m1_req_we_q    <= 1'b0;
                    s_m1_req_addr_q  <= 25'd0;  s_m1_req_wdata_q <= 512'd0;
                    s_m1_rd_ready_q  <= 1'b0;   k_m1_req_ready_q <= 1'b0;
                    k_m1_wr_done_q   <= 1'b0;   k_m1_rd_valid_q  <= 1'b0;
                    k_m1_rd_data_q   <= 512'd0;
                    k_s_axis_valid_q <= 1'b0;   k_s_axis_data_q  <= 256'd0;
                    k_s_axis_keep_q  <= 32'd0;  k_s_axis_last_q  <= 1'b0;
                    k_m_axis_ready_q <= 1'b0;   s_s_axis_ready_q <= 1'b0;
                    s_m_axis_valid_q <= 1'b0;   s_m_axis_data_q  <= 256'd0;
                    s_m_axis_keep_q  <= 32'd0;  s_m_axis_last_q  <= 1'b0;
                end else begin
                    k_csr_req_q      <= i_s_csr_req;      k_csr_we_q       <= i_s_csr_we;
                    k_csr_addr_q     <= i_s_csr_addr;     k_csr_wdata_q    <= i_s_csr_wdata;
                    s_csr_ack_q      <= i_k_csr_ack;      s_csr_rdata_q    <= i_k_csr_rdata;
                    s_m0_req_valid_q <= i_k_m0_req_valid; s_m0_req_we_q    <= i_k_m0_req_we;
                    s_m0_req_addr_q  <= i_k_m0_req_addr;  s_m0_req_wdata_q <= i_k_m0_req_wdata;
                    s_m0_rd_ready_q  <= i_k_m0_rd_ready;  k_m0_req_ready_q <= i_s_m0_req_ready;
                    k_m0_wr_done_q   <= i_s_m0_wr_done;   k_m0_rd_valid_q  <= i_s_m0_rd_valid;
                    k_m0_rd_data_q   <= i_s_m0_rd_data;
                    s_m1_req_valid_q <= i_k_m1_req_valid; s_m1_req_we_q    <= i_k_m1_req_we;
                    s_m1_req_addr_q  <= i_k_m1_req_addr;  s_m1_req_wdata_q <= i_k_m1_req_wdata;
                    s_m1_rd_ready_q  <= i_k_m1_rd_ready;  k_m1_req_ready_q <= i_s_m1_req_ready;
                    k_m1_wr_done_q   <= i_s_m1_wr_done;   k_m1_rd_valid_q  <= i_s_m1_rd_valid;
                    k_m1_rd_data_q   <= i_s_m1_rd_data;
                    k_s_axis_valid_q <= i_s_s_axis_valid; k_s_axis_data_q  <= i_s_s_axis_data;
                    k_s_axis_keep_q  <= i_s_s_axis_keep;  k_s_axis_last_q  <= i_s_s_axis_last;
                    k_m_axis_ready_q <= i_s_m_axis_ready; s_s_axis_ready_q <= i_k_s_axis_ready;
                    s_m_axis_valid_q <= i_k_m_axis_valid; s_m_axis_data_q  <= i_k_m_axis_data;
                    s_m_axis_keep_q  <= i_k_m_axis_keep;  s_m_axis_last_q  <= i_k_m_axis_last;
                end
            end

            assign o_k_csr_req      = k_csr_req_q;      assign o_k_csr_we       = k_csr_we_q;
            assign o_k_csr_addr     = k_csr_addr_q;     assign o_k_csr_wdata    = k_csr_wdata_q;
            assign o_s_csr_ack      = s_csr_ack_q;      assign o_s_csr_rdata    = s_csr_rdata_q;
            assign o_s_m0_req_valid = s_m0_req_valid_q; assign o_s_m0_req_we    = s_m0_req_we_q;
            assign o_s_m0_req_addr  = s_m0_req_addr_q;  assign o_s_m0_req_wdata = s_m0_req_wdata_q;
            assign o_s_m0_rd_ready  = s_m0_rd_ready_q;  assign o_k_m0_req_ready = k_m0_req_ready_q;
            assign o_k_m0_wr_done   = k_m0_wr_done_q;   assign o_k_m0_rd_valid  = k_m0_rd_valid_q;
            assign o_k_m0_rd_data   = k_m0_rd_data_q;
            assign o_s_m1_req_valid = s_m1_req_valid_q; assign o_s_m1_req_we    = s_m1_req_we_q;
            assign o_s_m1_req_addr  = s_m1_req_addr_q;  assign o_s_m1_req_wdata = s_m1_req_wdata_q;
            assign o_s_m1_rd_ready  = s_m1_rd_ready_q;  assign o_k_m1_req_ready = k_m1_req_ready_q;
            assign o_k_m1_wr_done   = k_m1_wr_done_q;   assign o_k_m1_rd_valid  = k_m1_rd_valid_q;
            assign o_k_m1_rd_data   = k_m1_rd_data_q;
            assign o_k_s_axis_valid = k_s_axis_valid_q; assign o_k_s_axis_data  = k_s_axis_data_q;
            assign o_k_s_axis_keep  = k_s_axis_keep_q;  assign o_k_s_axis_last  = k_s_axis_last_q;
            assign o_k_m_axis_ready = k_m_axis_ready_q; assign o_s_s_axis_ready = s_s_axis_ready_q;
            assign o_s_m_axis_valid = s_m_axis_valid_q; assign o_s_m_axis_data  = s_m_axis_data_q;
            assign o_s_m_axis_keep  = s_m_axis_keep_q;  assign o_s_m_axis_last  = s_m_axis_last_q;
        end else if (DATA_PLANE_MODE == 1) begin : g_mode1_comb
            assign o_k_csr_req   = clamp_w ? 1'b0  : i_s_csr_req;
            assign o_k_csr_we    = clamp_w ? 1'b0  : i_s_csr_we;
            assign o_k_csr_addr  = clamp_w ? 11'd0 : i_s_csr_addr;
            assign o_k_csr_wdata = clamp_w ? 32'd0 : i_s_csr_wdata;
            assign o_s_csr_ack   = clamp_w ? 1'b0  : i_k_csr_ack;
            assign o_s_csr_rdata = clamp_w ? 32'd0 : i_k_csr_rdata;

            if (ENABLE_CH0 != 0) begin : g_m1_ch0
                assign o_s_m0_req_valid = clamp_w ? 1'b0   : i_k_m0_req_valid;
                assign o_s_m0_req_we    = clamp_w ? 1'b0   : i_k_m0_req_we;
                assign o_s_m0_req_addr  = clamp_w ? 25'd0  : i_k_m0_req_addr;
                assign o_s_m0_req_wdata = clamp_w ? 512'd0 : i_k_m0_req_wdata;
                assign o_s_m0_rd_ready  = clamp_w ? 1'b0   : i_k_m0_rd_ready;
                assign o_k_m0_req_ready = clamp_w ? 1'b0   : i_s_m0_req_ready;
                assign o_k_m0_wr_done   = clamp_w ? 1'b0   : i_s_m0_wr_done;
                assign o_k_m0_rd_valid  = clamp_w ? 1'b0   : i_s_m0_rd_valid;
                assign o_k_m0_rd_data   = clamp_w ? 512'd0 : i_s_m0_rd_data;
            end else begin : g_m1_ch0_off
                assign o_s_m0_req_valid = 1'b0;   assign o_s_m0_req_we    = 1'b0;
                assign o_s_m0_req_addr  = 25'd0;  assign o_s_m0_req_wdata = 512'd0;
                assign o_s_m0_rd_ready  = 1'b0;   assign o_k_m0_req_ready = 1'b0;
                assign o_k_m0_wr_done   = 1'b0;   assign o_k_m0_rd_valid  = 1'b0;
                assign o_k_m0_rd_data   = 512'd0;
            end

            if (ENABLE_CH1 != 0) begin : g_m1_ch1
                assign o_s_m1_req_valid = clamp_w ? 1'b0   : i_k_m1_req_valid;
                assign o_s_m1_req_we    = clamp_w ? 1'b0   : i_k_m1_req_we;
                assign o_s_m1_req_addr  = clamp_w ? 25'd0  : i_k_m1_req_addr;
                assign o_s_m1_req_wdata = clamp_w ? 512'd0 : i_k_m1_req_wdata;
                assign o_s_m1_rd_ready  = clamp_w ? 1'b0   : i_k_m1_rd_ready;
                assign o_k_m1_req_ready = clamp_w ? 1'b0   : i_s_m1_req_ready;
                assign o_k_m1_wr_done   = clamp_w ? 1'b0   : i_s_m1_wr_done;
                assign o_k_m1_rd_valid  = clamp_w ? 1'b0   : i_s_m1_rd_valid;
                assign o_k_m1_rd_data   = clamp_w ? 512'd0 : i_s_m1_rd_data;
            end else begin : g_m1_ch1_off
                assign o_s_m1_req_valid = 1'b0;   assign o_s_m1_req_we    = 1'b0;
                assign o_s_m1_req_addr  = 25'd0;  assign o_s_m1_req_wdata = 512'd0;
                assign o_s_m1_rd_ready  = 1'b0;   assign o_k_m1_req_ready = 1'b0;
                assign o_k_m1_wr_done   = 1'b0;   assign o_k_m1_rd_valid  = 1'b0;
                assign o_k_m1_rd_data   = 512'd0;
            end

            if (ENABLE_AXIS != 0) begin : g_m1_axis
                assign o_k_s_axis_valid = clamp_w ? 1'b0   : i_s_s_axis_valid;
                assign o_k_s_axis_data  = clamp_w ? 256'd0 : i_s_s_axis_data;
                assign o_k_s_axis_keep  = clamp_w ? 32'd0  : i_s_s_axis_keep;
                assign o_k_s_axis_last  = clamp_w ? 1'b0   : i_s_s_axis_last;
                assign o_k_m_axis_ready = clamp_w ? 1'b0   : i_s_m_axis_ready;
                assign o_s_s_axis_ready = clamp_w ? 1'b0   : i_k_s_axis_ready;
                assign o_s_m_axis_valid = clamp_w ? 1'b0   : i_k_m_axis_valid;
                assign o_s_m_axis_data  = clamp_w ? 256'd0 : i_k_m_axis_data;
                assign o_s_m_axis_keep  = clamp_w ? 32'd0  : i_k_m_axis_keep;
                assign o_s_m_axis_last  = clamp_w ? 1'b0   : i_k_m_axis_last;
            end else begin : g_m1_axis_off
                assign o_k_s_axis_valid = 1'b0;   assign o_k_s_axis_data  = 256'd0;
                assign o_k_s_axis_keep  = 32'd0;  assign o_k_s_axis_last  = 1'b0;
                assign o_k_m_axis_ready = 1'b0;   assign o_s_s_axis_ready = 1'b0;
                assign o_s_m_axis_valid = 1'b0;   assign o_s_m_axis_data  = 256'd0;
                assign o_s_m_axis_keep  = 32'd0;  assign o_s_m_axis_last  = 1'b0;
            end
        end else begin : g_mode2_skid
            reg        k_csr_req_q, k_csr_we_q, s_csr_ack_q;
            reg [10:0] k_csr_addr_q;
            reg [31:0] k_csr_wdata_q, s_csr_rdata_q;
            always @(posedge comp_clk) begin
                if (clamp_w) begin
                    k_csr_req_q   <= 1'b0;   k_csr_we_q    <= 1'b0;
                    k_csr_addr_q  <= 11'd0;  k_csr_wdata_q <= 32'd0;
                    s_csr_ack_q   <= 1'b0;   s_csr_rdata_q <= 32'd0;
                end else begin
                    k_csr_req_q   <= i_s_csr_req;   k_csr_we_q    <= i_s_csr_we;
                    k_csr_addr_q  <= i_s_csr_addr;  k_csr_wdata_q <= i_s_csr_wdata;
                    s_csr_ack_q   <= i_k_csr_ack;   s_csr_rdata_q <= i_k_csr_rdata;
                end
            end
            assign o_k_csr_req   = k_csr_req_q;   assign o_k_csr_we    = k_csr_we_q;
            assign o_k_csr_addr  = k_csr_addr_q;  assign o_k_csr_wdata = k_csr_wdata_q;
            assign o_s_csr_ack   = s_csr_ack_q;   assign o_s_csr_rdata = s_csr_rdata_q;

            if (ENABLE_CH0 != 0) begin : g_m2_ch0
                reg k_m0_wr_done_q;
                always @(posedge comp_clk) begin
                    if (clamp_w) k_m0_wr_done_q <= 1'b0;
                    else         k_m0_wr_done_q <= i_s_m0_wr_done;
                end
                assign o_k_m0_wr_done = k_m0_wr_done_q;

                pr_skid_slice #(.W(538)) u_m0_req_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_k_m0_req_valid), .s_ready(o_k_m0_req_ready),
                    .s_data({i_k_m0_req_we, i_k_m0_req_addr, i_k_m0_req_wdata}),
                    .m_valid(o_s_m0_req_valid), .m_ready(i_s_m0_req_ready),
                    .m_data({o_s_m0_req_we, o_s_m0_req_addr, o_s_m0_req_wdata})
                );
                pr_skid_slice #(.W(512)) u_m0_rd_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_s_m0_rd_valid), .s_ready(o_s_m0_rd_ready),
                    .s_data(i_s_m0_rd_data),
                    .m_valid(o_k_m0_rd_valid), .m_ready(i_k_m0_rd_ready),
                    .m_data(o_k_m0_rd_data)
                );
            end else begin : g_m2_ch0_off
                assign o_s_m0_req_valid = 1'b0;   assign o_s_m0_req_we    = 1'b0;
                assign o_s_m0_req_addr  = 25'd0;  assign o_s_m0_req_wdata = 512'd0;
                assign o_s_m0_rd_ready  = 1'b0;   assign o_k_m0_req_ready = 1'b0;
                assign o_k_m0_wr_done   = 1'b0;   assign o_k_m0_rd_valid  = 1'b0;
                assign o_k_m0_rd_data   = 512'd0;
            end

            if (ENABLE_CH1 != 0) begin : g_m2_ch1
                reg k_m1_wr_done_q;
                always @(posedge comp_clk) begin
                    if (clamp_w) k_m1_wr_done_q <= 1'b0;
                    else         k_m1_wr_done_q <= i_s_m1_wr_done;
                end
                assign o_k_m1_wr_done = k_m1_wr_done_q;

                pr_skid_slice #(.W(538)) u_m1_req_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_k_m1_req_valid), .s_ready(o_k_m1_req_ready),
                    .s_data({i_k_m1_req_we, i_k_m1_req_addr, i_k_m1_req_wdata}),
                    .m_valid(o_s_m1_req_valid), .m_ready(i_s_m1_req_ready),
                    .m_data({o_s_m1_req_we, o_s_m1_req_addr, o_s_m1_req_wdata})
                );
                pr_skid_slice #(.W(512)) u_m1_rd_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_s_m1_rd_valid), .s_ready(o_s_m1_rd_ready),
                    .s_data(i_s_m1_rd_data),
                    .m_valid(o_k_m1_rd_valid), .m_ready(i_k_m1_rd_ready),
                    .m_data(o_k_m1_rd_data)
                );
            end else begin : g_m2_ch1_off
                assign o_s_m1_req_valid = 1'b0;   assign o_s_m1_req_we    = 1'b0;
                assign o_s_m1_req_addr  = 25'd0;  assign o_s_m1_req_wdata = 512'd0;
                assign o_s_m1_rd_ready  = 1'b0;   assign o_k_m1_req_ready = 1'b0;
                assign o_k_m1_wr_done   = 1'b0;   assign o_k_m1_rd_valid  = 1'b0;
                assign o_k_m1_rd_data   = 512'd0;
            end

            if (ENABLE_AXIS != 0) begin : g_m2_axis
                pr_skid_slice #(.W(289)) u_s_axis_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_s_s_axis_valid), .s_ready(o_s_s_axis_ready),
                    .s_data({i_s_s_axis_data, i_s_s_axis_keep, i_s_s_axis_last}),
                    .m_valid(o_k_s_axis_valid), .m_ready(i_k_s_axis_ready),
                    .m_data({o_k_s_axis_data, o_k_s_axis_keep, o_k_s_axis_last})
                );
                pr_skid_slice #(.W(289)) u_m_axis_skid (
                    .clk(comp_clk), .clr(clamp_w),
                    .s_valid(i_k_m_axis_valid), .s_ready(o_k_m_axis_ready),
                    .s_data({i_k_m_axis_data, i_k_m_axis_keep, i_k_m_axis_last}),
                    .m_valid(o_s_m_axis_valid), .m_ready(i_s_m_axis_ready),
                    .m_data({o_s_m_axis_data, o_s_m_axis_keep, o_s_m_axis_last})
                );
            end else begin : g_m2_axis_off
                assign o_k_s_axis_valid = 1'b0;   assign o_k_s_axis_data  = 256'd0;
                assign o_k_s_axis_keep  = 32'd0;  assign o_k_s_axis_last  = 1'b0;
                assign o_k_m_axis_ready = 1'b0;   assign o_s_s_axis_ready = 1'b0;
                assign o_s_m_axis_valid = 1'b0;   assign o_s_m_axis_data  = 256'd0;
                assign o_s_m_axis_keep  = 32'd0;  assign o_s_m_axis_last  = 1'b0;
            end
        end
    endgenerate
endmodule

`default_nettype wire
