`default_nettype none
`timescale 1ps / 1ps

// Reusable Compute Socket v1 Multi-Outstanding AXI4-512 <-> Native 512-bit Burst Bridge
// - Supports up to MAX_OUT (default 16) outstanding AR and AW transactions concurrently
// - Pure synchronous-reset FF rings (0 RAM32M, 0 SRL) for clean XC7K480T 200 MHz closure
// - Registered empty/full flags, 1-entry r_trk/b_trk head caches, decoupled b_push_q,
//   0-based remaining counters with pre-registered last flags, and parallel credit arithmetic
// - 1-beat registered W input skid with pre-computed full-64B wstrb check (zero comb loop)
// - Partial wstrb beats are suppressed (ECC DDR3 data preserved) and return SLVERR on B
// - Fair round-robin WR/RD arbitration onto the single Native-512 channel port
module axi4_512_mo_bridge #(
    parameter integer ID_W      = 4,
    parameter integer MAX_OUT   = 16,
    parameter integer CMD_DEPTH = MAX_OUT,
    parameter integer ADDR_W    = 31,
    parameter integer PTR_W     = (MAX_OUT <= 2) ? 1 : $clog2(MAX_OUT),
    parameter integer CNT_W     = PTR_W + 1
) (
    input  wire              clk,
    input  wire              rst_n,

    // AXI4 512-bit Slave Interface
    input  wire [ID_W-1:0]   s_axi_awid,
    input  wire [ADDR_W-1:0] s_axi_awaddr,
    input  wire [7:0]        s_axi_awlen,
    input  wire [2:0]        s_axi_awsize,
    input  wire [1:0]        s_axi_awburst,
    input  wire              s_axi_awvalid,
    output wire              s_axi_awready,

    input  wire [511:0]      s_axi_wdata,
    input  wire [63:0]       s_axi_wstrb,
    input  wire              s_axi_wlast,
    input  wire              s_axi_wvalid,
    output wire              s_axi_wready,

    output reg  [ID_W-1:0]   s_axi_bid,
    output reg  [1:0]        s_axi_bresp,
    output reg               s_axi_bvalid,
    input  wire              s_axi_bready,

    input  wire [ID_W-1:0]   s_axi_arid,
    input  wire [ADDR_W-1:0] s_axi_araddr,
    input  wire [7:0]        s_axi_arlen,
    input  wire [2:0]        s_axi_arsize,
    input  wire [1:0]        s_axi_arburst,
    input  wire              s_axi_arvalid,
    output wire              s_axi_arready,

    output wire [ID_W-1:0]   s_axi_rid,
    output wire [511:0]      s_axi_rdata,
    output wire [1:0]        s_axi_rresp,
    output wire              s_axi_rlast,
    output wire              s_axi_rvalid,
    input  wire              s_axi_rready,

    // Compute Socket v1 Native 512-bit Burst Master Interface
    output wire              o_m_req_valid,
    output wire              o_m_req_we,
    output wire [24:0]       o_m_req_addr,
    output wire [511:0]      o_m_req_wdata,
    input  wire              i_m_req_ready,
    input  wire              i_m_wr_done,
    input  wire              i_m_rd_valid,
    input  wire [511:0]      i_m_rd_data,
    output wire              o_m_rd_ready,

    // Telemetry & sticky protocol guards
    output wire [CNT_W-1:0]  o_rd_inflight,
    output wire [CNT_W-1:0]  o_wr_inflight,
    output wire              o_err_partial_wstrb,
    output wire              o_err_unaligned
);
    localparam [CNT_W-1:0] CNT_ZERO = {CNT_W{1'b0}};
    localparam [CNT_W-1:0] CNT_ONE  = {{(CNT_W-1){1'b0}}, 1'b1};
    localparam [CNT_W-1:0] CNT_MAX  = MAX_OUT[CNT_W-1:0];
    localparam [CNT_W-1:0] CNT_MAX_M1 = MAX_OUT[CNT_W-1:0] - CNT_ONE;

    localparam integer CMD_PTR_W = (CMD_DEPTH <= 2) ? 1 : $clog2(CMD_DEPTH);
    localparam integer CMD_CNT_W = CMD_PTR_W + 1;
    localparam [CMD_CNT_W-1:0] CMD_ZERO   = {CMD_CNT_W{1'b0}};
    localparam [CMD_CNT_W-1:0] CMD_ONE    = {{(CMD_CNT_W-1){1'b0}}, 1'b1};
    localparam [CMD_CNT_W-1:0] CMD_MAX_M1 = CMD_DEPTH[CMD_CNT_W-1:0] - CMD_ONE;

    // -------------------------------------------------------------------------
    // 1. AR command ring (pure FF, synchronous reset, registered flags)
    // -------------------------------------------------------------------------
    reg [ID_W-1:0]      ar_id_q     [0:CMD_DEPTH-1];
    reg [24:0]          ar_addr_q   [0:CMD_DEPTH-1];
    reg [7:0]           ar_len_q    [0:CMD_DEPTH-1];
    reg                 ar_incr_q   [0:CMD_DEPTH-1];
    reg [CMD_DEPTH-1:0] ar_wr_oh_q  = {{(CMD_DEPTH-1){1'b0}}, 1'b1};
    reg [CMD_PTR_W-1:0] ar_rd_ptr_q = {CMD_PTR_W{1'b0}};
    reg [CMD_CNT_W-1:0] ar_cnt_q    = CMD_ZERO;
    reg                 ar_empty_q  = 1'b1;
    reg                 ar_full_q   = 1'b0;

    assign s_axi_arready = !ar_full_q;
    wire ar_fire = s_axi_arvalid && s_axi_arready;

    // -------------------------------------------------------------------------
    // 2. R response tracking ring + 1-entry registered head cache
    // -------------------------------------------------------------------------
    reg [ID_W-1:0]  r_trk_id_q     [0:MAX_OUT-1];
    reg [7:0]       r_trk_len_q    [0:MAX_OUT-1];
    reg [MAX_OUT-1:0] r_trk_wr_oh_q  = {{(MAX_OUT-1){1'b0}}, 1'b1};
    reg [PTR_W-1:0]   r_trk_rd_ptr_q = {PTR_W{1'b0}};
    reg [CNT_W-1:0] r_trk_cnt_q    = CNT_ZERO;
    reg             r_trk_empty_q  = 1'b1;
    reg             r_trk_full_q   = 1'b0;

    reg             r_hd_v_q       = 1'b0;
    reg [ID_W-1:0]  r_hd_id_q      = {ID_W{1'b0}};
    reg [7:0]       r_beat_rem_q   = 8'd0;
    reg             r_beat_last_q  = 1'b0;

    wire r_trk_pop = !r_hd_v_q && !r_trk_empty_q;

    assign o_m_rd_ready = s_axi_rready && r_hd_v_q;
    assign s_axi_rvalid = i_m_rd_valid && r_hd_v_q;
    assign s_axi_rdata  = i_m_rd_data;
    assign s_axi_rid    = r_hd_id_q;
    assign s_axi_rresp  = 2'b00;
    assign s_axi_rlast  = s_axi_rvalid && r_beat_last_q;

    wire r_fire = s_axi_rvalid && s_axi_rready;
    wire r_pop  = r_fire && r_beat_last_q;

    // Active RD burst issuer (0-based rem + pre-registered last flag)
    reg        rd_iss_active_q = 1'b0;
    reg [24:0] rd_iss_addr_q   = 25'd0;
    reg [7:0]  rd_iss_rem_q    = 8'd0;
    reg        rd_iss_last_q   = 1'b0;
    reg        rd_iss_incr_q   = 1'b0;

    // -------------------------------------------------------------------------
    // 3. AW command ring (pure FF, synchronous reset, registered flags)
    // -------------------------------------------------------------------------
    reg [ID_W-1:0]      aw_id_q     [0:CMD_DEPTH-1];
    reg [24:0]          aw_addr_q   [0:CMD_DEPTH-1];
    reg [7:0]           aw_len_q    [0:CMD_DEPTH-1];
    reg                 aw_incr_q   [0:CMD_DEPTH-1];
    reg                 aw_aerr_q   [0:CMD_DEPTH-1];
    reg [CMD_DEPTH-1:0] aw_wr_oh_q  = {{(CMD_DEPTH-1){1'b0}}, 1'b1};
    reg [CMD_PTR_W-1:0] aw_rd_ptr_q = {CMD_PTR_W{1'b0}};
    reg [CMD_CNT_W-1:0] aw_cnt_q    = CMD_ZERO;
    reg                 aw_empty_q  = 1'b1;
    reg                 aw_full_q   = 1'b0;

    assign s_axi_awready = !aw_full_q;
    wire aw_fire = s_axi_awvalid && s_axi_awready;

    // -------------------------------------------------------------------------
    // 4. 1-beat registered W input skid with pre-computed full-64B wstrb flag
    // -------------------------------------------------------------------------
    reg         w_skid_v_q    = 1'b0;
    reg         w_skid_ok_q   = 1'b0;
    reg         w_skid_bad_q  = 1'b0;
    reg [511:0] w_skid_data_q = 512'd0;
    reg         w_skid_full_q = 1'b0;
    reg         w_skid_last_q = 1'b0;

    assign s_axi_wready = !w_skid_v_q;
    wire w_in_fire = s_axi_wvalid && s_axi_wready;

    // -------------------------------------------------------------------------
    // 5. B tracking ring + 1-stage b_push_q + 1-entry head cache + parallel credits
    // -------------------------------------------------------------------------
    reg [ID_W-1:0]  b_trk_id_q     [0:MAX_OUT-1];
    reg [8:0]       b_trk_beats_q  [0:MAX_OUT-1];
    reg             b_trk_err_q    [0:MAX_OUT-1];
    reg [MAX_OUT-1:0] b_trk_wr_oh_q  = {{(MAX_OUT-1){1'b0}}, 1'b1};
    reg [PTR_W-1:0]   b_trk_rd_ptr_q = {PTR_W{1'b0}};
    reg [CNT_W-1:0] b_trk_cnt_q    = CNT_ZERO;
    reg             b_trk_empty_q  = 1'b1;
    reg             b_trk_full_q   = 1'b0;

    reg             b_push_q       = 1'b0;
    reg [ID_W-1:0]  b_push_id_q    = {ID_W{1'b0}};
    reg [8:0]       b_push_beats_q = 9'd0;
    reg             b_push_err_q   = 1'b0;

    reg             b_hd_v_q       = 1'b0;
    reg [ID_W-1:0]  b_hd_id_q      = {ID_W{1'b0}};
    reg [8:0]       b_hd_beats_q   = 9'd0;
    reg             b_hd_err_q     = 1'b0;

    reg [12:0]      wr_done_cred_q  = 13'd0;
    reg             wr_done_defer_q = 1'b0;

    wire b_trk_pop = !b_hd_v_q && !b_trk_empty_q;

    // Two parallel 4-CARRY4 credit units (b_hd_pop and wr_done_defer_q are mutually exclusive:
    // b_hd_pop clears b_hd_v_q and b_trk_pop cannot reload it until the following cycle).
    wire [13:0] cred_diff0 = {1'b0, wr_done_cred_q} - {5'd0, b_hd_beats_q};
    wire [12:0] cred_added = wr_done_cred_q + {11'd0, (wr_done_defer_q && i_m_wr_done), (wr_done_defer_q ^ i_m_wr_done)};

    wire b_out_fire = s_axi_bvalid && s_axi_bready;
    wire b_hd_pop   = b_hd_v_q && (!s_axi_bvalid || s_axi_bready) && !cred_diff0[13];

    // Active WR burst issuer (0-based rem + pre-registered last flag)
    reg            wr_iss_active_q = 1'b0;
    reg            wr_iss_ok_q     = 1'b0;
    reg            wr_iss_bad_q    = 1'b0;
    reg [ID_W-1:0] wr_iss_id_q     = {ID_W{1'b0}};
    reg [24:0]     wr_iss_addr_q   = 25'd0;
    reg [7:0]      wr_iss_rem_q    = 8'd0;
    reg            wr_iss_last_q   = 1'b0;
    reg            wr_iss_incr_q   = 1'b0;
    reg            wr_iss_aerr_q   = 1'b0;
    reg            wr_iss_err_q    = 1'b0;
    reg [8:0]      wr_iss_sent_q   = 9'd0;

    // Fair round-robin arbitration between WR and RD requests onto Native-512.
    // Note: aw_pop waits for !b_push_q && !b_trk_full_q so a free b_trk slot is
    // reserved for the entire active WR burst; wr_req_want/wr_drop_want do NOT
    // depend on b_trk_full at all.
    reg last_was_wr_q = 1'b0;

    wire wr_drop_want = (wr_iss_ok_q && w_skid_bad_q) || (wr_iss_bad_q && (w_skid_ok_q || w_skid_bad_q));
    wire wr_req_want  = wr_iss_ok_q && w_skid_ok_q;
    wire rd_req_want  = rd_iss_active_q;

    wire wr_win_arb   = !rd_req_want || !last_was_wr_q;
    wire wr_grant     = wr_req_want && wr_win_arb;
    wire rd_grant     = rd_req_want && (!wr_req_want || last_was_wr_q);

    assign o_m_req_valid = wr_req_want || rd_req_want;
    assign o_m_req_we    = wr_grant;
    assign o_m_req_addr  = wr_grant ? wr_iss_addr_q : rd_iss_addr_q;
    assign o_m_req_wdata = w_skid_data_q;

    // Keep local wr_arb_fire & w_beat_taken decoupled from o_m_req_we port routing
    (* keep = "true" *) wire wr_arb_fire  = wr_win_arb && i_m_req_ready;
    wire wr_req_fire  = wr_req_want && wr_arb_fire;
    wire rd_req_fire  = rd_grant && i_m_req_ready;
    (* keep = "true" *) wire w_beat_taken = (wr_iss_ok_q && w_skid_ok_q && wr_arb_fire)
                                          || (wr_iss_ok_q && w_skid_bad_q)
                                          || (wr_iss_bad_q && (w_skid_ok_q || w_skid_bad_q));

    wire wr_burst_done = w_beat_taken && (wr_iss_last_q || w_skid_last_q);

    // Decoupled reloads (no dependency on i_m_req_ready or burst_done)
    wire ar_pop = !rd_iss_active_q && !ar_empty_q && !r_trk_full_q;
    wire aw_pop = !wr_iss_active_q && !b_push_q && !aw_empty_q && !b_trk_full_q;

    wire [8:0] wr_next_sent = wr_req_fire ? (wr_iss_sent_q + 9'd1) : wr_iss_sent_q;
    wire       wr_next_err  = wr_iss_err_q || wr_iss_aerr_q || wr_drop_want;

    // Exact outstanding counters & sticky error flags
    reg [CNT_W-1:0] rd_out_q = CNT_ZERO;
    reg [CNT_W-1:0] wr_out_q = CNT_ZERO;
    reg             err_partial_wstrb_q = 1'b0;
    reg             err_unaligned_q     = 1'b0;

    assign o_rd_inflight       = rd_out_q;
    assign o_wr_inflight       = wr_out_q;
    assign o_err_partial_wstrb = err_partial_wstrb_q;
    assign o_err_unaligned     = err_unaligned_q;

    integer i;
    initial begin
        for (i = 0; i < CMD_DEPTH; i = i + 1) begin
            ar_id_q[i]       = {ID_W{1'b0}};
            ar_addr_q[i]     = 25'd0;
            ar_len_q[i]      = 8'd0;
            ar_incr_q[i]     = 1'b0;
            aw_id_q[i]       = {ID_W{1'b0}};
            aw_addr_q[i]     = 25'd0;
            aw_len_q[i]      = 8'd0;
            aw_incr_q[i]     = 1'b0;
            aw_aerr_q[i]     = 1'b0;
        end
        for (i = 0; i < MAX_OUT; i = i + 1) begin
            r_trk_id_q[i]    = {ID_W{1'b0}};
            r_trk_len_q[i]   = 8'd0;
            b_trk_id_q[i]    = {ID_W{1'b0}};
            b_trk_beats_q[i] = 9'd0;
            b_trk_err_q[i]   = 1'b0;
        end
    end

    // Reset-free payload storage (all entries are gated by reset-cleared valid/empty/count flags;
    // one-hot write pointers guarantee pure FF inference with zero RAM32M usage).
    always @(posedge clk) begin
        if (ar_fire) begin
            for (i = 0; i < CMD_DEPTH; i = i + 1) begin
                if (ar_wr_oh_q[i]) begin
                    ar_id_q[i]   <= s_axi_arid;
                    ar_addr_q[i] <= s_axi_araddr[30:6];
                    ar_len_q[i]  <= s_axi_arlen;
                    ar_incr_q[i] <= (s_axi_arburst == 2'b01);
                end
            end
        end
        if (ar_pop) begin
            for (i = 0; i < MAX_OUT; i = i + 1) begin
                if (r_trk_wr_oh_q[i]) begin
                    r_trk_id_q[i]  <= ar_id_q[ar_rd_ptr_q];
                    r_trk_len_q[i] <= ar_len_q[ar_rd_ptr_q];
                end
            end
        end
        if (aw_fire) begin
            for (i = 0; i < CMD_DEPTH; i = i + 1) begin
                if (aw_wr_oh_q[i]) begin
                    aw_id_q[i]   <= s_axi_awid;
                    aw_addr_q[i] <= s_axi_awaddr[30:6];
                    aw_len_q[i]  <= s_axi_awlen;
                    aw_incr_q[i] <= (s_axi_awburst == 2'b01);
                    aw_aerr_q[i] <= ((s_axi_awaddr[5:0] != 6'd0) || (s_axi_awsize != 3'b110));
                end
            end
        end
        // Load skid payload whenever skid slot is empty (!w_skid_v_q == s_axi_wready).
        // Payload registers are only ever observed when w_skid_v_q == 1'b1, so this is
        // cycle-exact with w_in_fire while cutting s_axi_wvalid off the 512-FF CE cone.
        if (!w_skid_v_q) begin
            w_skid_data_q <= s_axi_wdata;
            w_skid_full_q <= (&s_axi_wstrb);
            w_skid_last_q <= s_axi_wlast;
        end
        if (b_push_q) begin
            for (i = 0; i < MAX_OUT; i = i + 1) begin
                if (b_trk_wr_oh_q[i]) begin
                    b_trk_id_q[i]    <= b_push_id_q;
                    b_trk_beats_q[i] <= b_push_beats_q;
                    b_trk_err_q[i]   <= b_push_err_q;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            ar_wr_oh_q          <= {{(CMD_DEPTH-1){1'b0}}, 1'b1};
            ar_rd_ptr_q         <= {CMD_PTR_W{1'b0}};
            ar_cnt_q            <= CMD_ZERO;
            ar_empty_q          <= 1'b1;
            ar_full_q           <= 1'b0;
            r_trk_wr_oh_q       <= {{(MAX_OUT-1){1'b0}}, 1'b1};
            r_trk_rd_ptr_q      <= {PTR_W{1'b0}};
            r_trk_cnt_q         <= CNT_ZERO;
            r_trk_empty_q       <= 1'b1;
            r_trk_full_q        <= 1'b0;
            r_hd_v_q            <= 1'b0;
            r_hd_id_q           <= {ID_W{1'b0}};
            r_beat_rem_q        <= 8'd0;
            r_beat_last_q       <= 1'b0;
            rd_iss_active_q     <= 1'b0;
            rd_iss_addr_q       <= 25'd0;
            rd_iss_rem_q        <= 8'd0;
            rd_iss_last_q       <= 1'b0;
            rd_iss_incr_q       <= 1'b0;
            aw_wr_oh_q          <= {{(CMD_DEPTH-1){1'b0}}, 1'b1};
            aw_rd_ptr_q         <= {CMD_PTR_W{1'b0}};
            aw_cnt_q            <= CMD_ZERO;
            aw_empty_q          <= 1'b1;
            aw_full_q           <= 1'b0;
            w_skid_v_q          <= 1'b0;
            w_skid_ok_q         <= 1'b0;
            w_skid_bad_q        <= 1'b0;
            b_trk_wr_oh_q       <= {{(MAX_OUT-1){1'b0}}, 1'b1};
            b_trk_rd_ptr_q      <= {PTR_W{1'b0}};
            b_trk_cnt_q         <= CNT_ZERO;
            b_trk_empty_q       <= 1'b1;
            b_trk_full_q        <= 1'b0;
            b_push_q            <= 1'b0;
            b_push_id_q         <= {ID_W{1'b0}};
            b_push_beats_q      <= 9'd0;
            b_push_err_q        <= 1'b0;
            b_hd_v_q            <= 1'b0;
            b_hd_id_q           <= {ID_W{1'b0}};
            b_hd_beats_q        <= 9'd0;
            b_hd_err_q          <= 1'b0;
            wr_done_cred_q      <= 13'd0;
            wr_done_defer_q     <= 1'b0;
            s_axi_bid           <= {ID_W{1'b0}};
            s_axi_bresp         <= 2'b00;
            s_axi_bvalid        <= 1'b0;
            wr_iss_active_q     <= 1'b0;
            wr_iss_ok_q         <= 1'b0;
            wr_iss_bad_q        <= 1'b0;
            wr_iss_id_q         <= {ID_W{1'b0}};
            wr_iss_addr_q       <= 25'd0;
            wr_iss_rem_q        <= 8'd0;
            wr_iss_last_q       <= 1'b0;
            wr_iss_incr_q       <= 1'b0;
            wr_iss_aerr_q       <= 1'b0;
            wr_iss_err_q        <= 1'b0;
            wr_iss_sent_q       <= 9'd0;
            last_was_wr_q       <= 1'b0;
            rd_out_q            <= CNT_ZERO;
            wr_out_q            <= CNT_ZERO;
            err_partial_wstrb_q <= 1'b0;
            err_unaligned_q     <= 1'b0;
        end else begin
            // Fair round-robin toggle
            if (wr_req_fire || rd_req_fire)
                last_was_wr_q <= wr_req_fire;

            // AR command ring (one-hot write pointer)
            if (ar_fire) begin
                ar_wr_oh_q <= {ar_wr_oh_q[CMD_DEPTH-2:0], ar_wr_oh_q[CMD_DEPTH-1]};
                if ((s_axi_araddr[5:0] != 6'd0) || (s_axi_arsize != 3'b110))
                    err_unaligned_q <= 1'b1;
            end
            if (ar_pop)
                ar_rd_ptr_q <= ar_rd_ptr_q + {{(CMD_PTR_W-1){1'b0}}, 1'b1};
            case ({ar_fire, ar_pop})
                2'b10: begin
                    ar_cnt_q   <= ar_cnt_q + CMD_ONE;
                    ar_empty_q <= 1'b0;
                    ar_full_q  <= (ar_cnt_q == CMD_MAX_M1);
                end
                2'b01: begin
                    ar_cnt_q   <= ar_cnt_q - CMD_ONE;
                    ar_full_q  <= 1'b0;
                    ar_empty_q <= (ar_cnt_q == CMD_ONE);
                end
                default: ;
            endcase

            // Active RD burst issuer (decoupled reload, 0-based rem + pre-reg last)
            if (ar_pop) begin
                rd_iss_active_q <= 1'b1;
                rd_iss_addr_q   <= ar_addr_q[ar_rd_ptr_q];
                rd_iss_rem_q    <= ar_len_q[ar_rd_ptr_q];
                rd_iss_last_q   <= (ar_len_q[ar_rd_ptr_q] == 8'd0);
                rd_iss_incr_q   <= ar_incr_q[ar_rd_ptr_q];
            end else if (rd_req_fire) begin
                if (rd_iss_last_q) begin
                    rd_iss_active_q <= 1'b0;
                    rd_iss_rem_q    <= 8'd0;
                    rd_iss_last_q   <= 1'b0;
                end else begin
                    rd_iss_rem_q  <= rd_iss_rem_q - 8'd1;
                    rd_iss_last_q <= (rd_iss_rem_q == 8'd1);
                    if (rd_iss_incr_q)
                        rd_iss_addr_q <= rd_iss_addr_q + 25'd1;
                end
            end

            // R tracking ring + 1-entry registered head cache (one-hot write pointer)
            if (ar_pop)
                r_trk_wr_oh_q <= {r_trk_wr_oh_q[MAX_OUT-2:0], r_trk_wr_oh_q[MAX_OUT-1]};
            if (r_trk_pop) begin
                r_hd_v_q       <= 1'b1;
                r_hd_id_q      <= r_trk_id_q[r_trk_rd_ptr_q];
                r_beat_rem_q   <= r_trk_len_q[r_trk_rd_ptr_q];
                r_beat_last_q  <= (r_trk_len_q[r_trk_rd_ptr_q] == 8'd0);
                r_trk_rd_ptr_q <= r_trk_rd_ptr_q + {{(PTR_W-1){1'b0}}, 1'b1};
            end else if (r_fire) begin
                if (r_beat_last_q) begin
                    r_hd_v_q      <= 1'b0;
                    r_beat_rem_q  <= 8'd0;
                    r_beat_last_q <= 1'b0;
                end else begin
                    r_beat_rem_q  <= r_beat_rem_q - 8'd1;
                    r_beat_last_q <= (r_beat_rem_q == 8'd1);
                end
            end
            case ({ar_pop, r_trk_pop})
                2'b10: begin
                    r_trk_cnt_q   <= r_trk_cnt_q + CNT_ONE;
                    r_trk_empty_q <= 1'b0;
                    r_trk_full_q  <= (r_trk_cnt_q == CNT_MAX_M1);
                end
                2'b01: begin
                    r_trk_cnt_q   <= r_trk_cnt_q - CNT_ONE;
                    r_trk_full_q  <= 1'b0;
                    r_trk_empty_q <= (r_trk_cnt_q == CNT_ONE);
                end
                default: ;
            endcase

            // AW command ring (one-hot write pointer)
            if (aw_fire) begin
                aw_wr_oh_q <= {aw_wr_oh_q[CMD_DEPTH-2:0], aw_wr_oh_q[CMD_DEPTH-1]};
                if ((s_axi_awaddr[5:0] != 6'd0) || (s_axi_awsize != 3'b110))
                    err_unaligned_q <= 1'b1;
            end
            if (aw_pop)
                aw_rd_ptr_q <= aw_rd_ptr_q + {{(CMD_PTR_W-1){1'b0}}, 1'b1};
            case ({aw_fire, aw_pop})
                2'b10: begin
                    aw_cnt_q   <= aw_cnt_q + CMD_ONE;
                    aw_empty_q <= 1'b0;
                    aw_full_q  <= (aw_cnt_q == CMD_MAX_M1);
                end
                2'b01: begin
                    aw_cnt_q   <= aw_cnt_q - CMD_ONE;
                    aw_full_q  <= 1'b0;
                    aw_empty_q <= (aw_cnt_q == CMD_ONE);
                end
                default: ;
            endcase

            // 1-beat registered W input skid valid flag
            if (w_in_fire) begin
                w_skid_v_q   <= 1'b1;
                w_skid_ok_q  <= (&s_axi_wstrb);
                w_skid_bad_q <= !(&s_axi_wstrb);
            end else if (w_beat_taken) begin
                w_skid_v_q   <= 1'b0;
                w_skid_ok_q  <= 1'b0;
                w_skid_bad_q <= 1'b0;
            end

            // Sticky partial-wstrb error telemetry
            if (wr_drop_want && !w_skid_full_q)
                err_partial_wstrb_q <= 1'b1;

            // Active WR burst issuer (decoupled reload, 0-based rem + pre-reg last)
            b_push_q <= wr_burst_done;
            if (wr_burst_done) begin
                b_push_id_q    <= wr_iss_id_q;
                b_push_beats_q <= wr_next_sent;
                b_push_err_q   <= wr_next_err;
            end

            if (aw_pop) begin
                wr_iss_active_q <= 1'b1;
                wr_iss_ok_q     <= !aw_aerr_q[aw_rd_ptr_q];
                wr_iss_bad_q    <= aw_aerr_q[aw_rd_ptr_q];
                wr_iss_id_q     <= aw_id_q[aw_rd_ptr_q];
                wr_iss_addr_q   <= aw_addr_q[aw_rd_ptr_q];
                wr_iss_rem_q    <= aw_len_q[aw_rd_ptr_q];
                wr_iss_last_q   <= (aw_len_q[aw_rd_ptr_q] == 8'd0);
                wr_iss_incr_q   <= aw_incr_q[aw_rd_ptr_q];
                wr_iss_aerr_q   <= aw_aerr_q[aw_rd_ptr_q];
                wr_iss_err_q    <= aw_aerr_q[aw_rd_ptr_q];
                wr_iss_sent_q   <= 9'd0;
            end else if (w_beat_taken) begin
                if (wr_burst_done) begin
                    wr_iss_active_q <= 1'b0;
                    wr_iss_ok_q     <= 1'b0;
                    wr_iss_bad_q    <= 1'b0;
                end
                wr_iss_rem_q  <= wr_iss_rem_q - 8'd1;
                wr_iss_last_q <= (wr_iss_rem_q == 8'd1);
                wr_iss_sent_q <= wr_next_sent;
                wr_iss_err_q  <= wr_iss_err_q || wr_iss_aerr_q || !w_skid_full_q;
                if (wr_iss_incr_q)
                    wr_iss_addr_q <= wr_iss_addr_q + 25'd1;
            end

            // B tracking ring + 1-entry registered head cache + registered B output (one-hot write pointer)
            if (b_push_q)
                b_trk_wr_oh_q <= {b_trk_wr_oh_q[MAX_OUT-2:0], b_trk_wr_oh_q[MAX_OUT-1]};
            if (b_trk_pop) begin
                b_hd_v_q       <= 1'b1;
                b_hd_id_q      <= b_trk_id_q[b_trk_rd_ptr_q];
                b_hd_beats_q   <= b_trk_beats_q[b_trk_rd_ptr_q];
                b_hd_err_q     <= b_trk_err_q[b_trk_rd_ptr_q];
                b_trk_rd_ptr_q <= b_trk_rd_ptr_q + {{(PTR_W-1){1'b0}}, 1'b1};
            end else if (b_hd_pop) begin
                b_hd_v_q <= 1'b0;
            end
            case ({b_push_q, b_trk_pop})
                2'b10: begin
                    b_trk_cnt_q   <= b_trk_cnt_q + CNT_ONE;
                    b_trk_empty_q <= 1'b0;
                    b_trk_full_q  <= (b_trk_cnt_q == CNT_MAX_M1);
                end
                2'b01: begin
                    b_trk_cnt_q   <= b_trk_cnt_q - CNT_ONE;
                    b_trk_full_q  <= 1'b0;
                    b_trk_empty_q <= (b_trk_cnt_q == CNT_ONE);
                end
                default: ;
            endcase

            if (b_out_fire)
                s_axi_bvalid <= 1'b0;
            if (b_hd_pop) begin
                s_axi_bvalid <= 1'b1;
                s_axi_bid    <= b_hd_id_q;
                s_axi_bresp  <= b_hd_err_q ? 2'b10 : 2'b00;
            end

            // Deferred single-CARRY4 credit update (mutually exclusive b_hd_pop & wr_done_defer_q)
            if (b_hd_pop) begin
                wr_done_cred_q  <= cred_diff0[12:0];
                wr_done_defer_q <= i_m_wr_done;
            end else begin
                wr_done_cred_q  <= cred_added;
                wr_done_defer_q <= 1'b0;
            end

            // Exact AXI4 outstanding counters
            case ({ar_fire, r_pop})
                2'b10: rd_out_q <= rd_out_q + CNT_ONE;
                2'b01: rd_out_q <= rd_out_q - CNT_ONE;
                default: ;
            endcase
            case ({aw_fire, b_out_fire})
                2'b10: wr_out_q <= wr_out_q + CNT_ONE;
                2'b01: wr_out_q <= wr_out_q - CNT_ONE;
                default: ;
            endcase
        end
    end
endmodule

`default_nettype wire
