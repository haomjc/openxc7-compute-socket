`default_nettype none
`timescale 1ps / 1ps

// Pauseable 512-bit ECC-Protected Wishbone B4 7-Subphase Full-2GiB DDR3-1066 Stress Engine
module ddr3_wb_stress_engine #(
    parameter [0:0]   CH_SALT          = 1'b0,
    parameter integer ENABLE_SOCK_PORT = 1
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         i_calib_ready,
    input  wire         i_enable,

    output wire         o_wb_cyc,
    output reg          o_wb_stb,
    output reg          o_wb_we,
    output reg  [24:0]  o_wb_addr,
    output wire [511:0] o_wb_data,
    output wire [63:0]  o_wb_sel,
    output reg  [3:0]   o_wb_aux,
    input  wire         i_wb_stall,
    input  wire         i_wb_ack,
    input  wire [511:0] i_wb_data,
    input  wire [3:0]   i_wb_aux,

    output wire         o_active,
    output wire         o_paused,
    output wire [2:0]   o_subphase,
    output wire [15:0]  o_loop_cnt,
    output wire [47:0]  o_verified_bursts,
    output wire [23:0]  o_err_cnt,
    output wire [7:0]   o_err_lane_mask
);
    localparam [2:0] ST_PAUSED     = 3'd0;
    localparam [2:0] ST_PREP       = 3'd1;
    localparam [2:0] ST_ISSUE      = 3'd2;
    localparam [2:0] ST_DRAIN      = 3'd3;
    localparam [2:0] ST_PAUSE_WAIT = 3'd4;

    localparam [26:0] N_SEQ  = 27'd33_554_432;
    localparam [26:0] N_ALT  = 27'd67_108_864;
    localparam [26:0] N_LFSR = 27'd33_554_431;

    function [511:0] make_pattern512;
        input [24:0] idx;
        input [15:0] lp;
        input [1:0]  psalt;
        input        csalt;
        reg [31:0] s0, s1, r0, r1, q0, q1, x0, x1;
        begin
            s0 = {lp[7:0], idx[23:0]} ^ {idx[7:0], lp[15:0], idx[24], psalt, csalt, 4'hA};
            s1 = (~s0) ^ 32'h9E37_79B9;
            r0 = {s0[15:0], s0[31:16]};
            r1 = {s1[15:0], s1[31:16]};
            q0 = {s0[23:0], s0[31:24]} ^ 32'h0F0F_0F0F;
            q1 = {s1[23:0], s1[31:24]} ^ 32'hF0F0_F0F0;
            x0 = s0 ^ 32'hA5A5_5A5A;
            x1 = s1 ^ 32'h5A5A_A5A5;
            make_pattern512 = {
                ~x0, ~x1,
                 x0,  x1,
                {s0[7:0], s0[31:8]} ^ 32'hCC33_CC33,
                {s1[7:0], s1[31:8]} ^ 32'h33CC_33CC,
                 q1,  q0,
                ~r0, ~r1,
                 r0,  r1,
                (~s1) ^ 32'h5555_5555, (~s0) ^ 32'hAAAA_AAAA,
                 s1,  s0
            };
        end
    endfunction

    reg [2:0]  state_q;
    reg [2:0]  subphase_q;
    reg [15:0] loop_id_q;
    reg [26:0] req_cnt_q;
    reg [26:0] ack_cnt_q;
    reg [24:0] req_idx_q;
    reg [24:0] req_lfsr_q;
    reg        alt_rd_q;

    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [24:0] req_idx_lo_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [24:0] req_idx_hi_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [24:0] chk_idx_lo_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [24:0] chk_idx_hi_q;

    reg [63:0] rd_byte_eq_q;
    reg [7:0]  rd_lane_ok_q;
    reg        rd_v1_q;
    reg        rd_v2_q;
    reg [47:0] verified_bursts_q;
    reg [23:0] err_cnt_q;
    reg [7:0]  err_lane_mask_q;

    assign o_wb_cyc          = 1'b1;
    assign o_wb_sel          = 64'hFFFF_FFFF_FFFF_FFFF;
    assign o_active          = (state_q != ST_PAUSED);
    assign o_paused          = (state_q == ST_PAUSED);
    assign o_subphase        = subphase_q;
    assign o_loop_cnt        = loop_id_q;
    assign o_verified_bursts = verified_bursts_q;
    assign o_err_cnt         = err_cnt_q;
    assign o_err_lane_mask   = err_lane_mask_q;

    reg [26:0] target_reqs;
    reg [1:0]  phase_salt;
    reg        first_we;
    always @* begin
        case (subphase_q)
            3'd0: begin target_reqs = N_SEQ;  phase_salt = 2'd0; first_we = 1'b1; end
            3'd1: begin target_reqs = N_SEQ;  phase_salt = 2'd0; first_we = 1'b0; end
            3'd2: begin target_reqs = N_SEQ;  phase_salt = 2'd1; first_we = 1'b1; end
            3'd3: begin target_reqs = N_SEQ;  phase_salt = 2'd1; first_we = 1'b0; end
            3'd4: begin target_reqs = N_ALT;  phase_salt = 2'd2; first_we = 1'b1; end
            3'd5: begin target_reqs = N_LFSR; phase_salt = 2'd3; first_we = 1'b1; end
            3'd6: begin target_reqs = N_LFSR; phase_salt = 2'd3; first_we = 1'b0; end
            default: begin target_reqs = N_SEQ; phase_salt = 2'd0; first_we = 1'b1; end
        endcase
    end

    wire [24:0] lfsr_seed = {9'd1, loop_id_q} | 25'd1;
    wire [24:0] next_lfsr = req_lfsr_q[0] ? ((req_lfsr_q >> 1) ^ 25'h120_0000) : (req_lfsr_q >> 1);

    wire [511:0] wr_pat_lo_full = make_pattern512(req_idx_lo_q, loop_id_q, phase_salt, CH_SALT);
    wire [511:0] wr_pat_hi_full = make_pattern512(req_idx_hi_q, loop_id_q, phase_salt, CH_SALT);
    assign o_wb_data = {wr_pat_hi_full[511:256], wr_pat_lo_full[255:0]};

    wire [511:0] rd_exp_lo_full = make_pattern512(chk_idx_lo_q, loop_id_q, phase_salt, CH_SALT);
    wire [511:0] rd_exp_hi_full = make_pattern512(chk_idx_hi_q, loop_id_q, phase_salt, CH_SALT);
    wire [511:0] exp_data = {rd_exp_hi_full[511:256], rd_exp_lo_full[255:0]};

    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) wire req_accept;
    assign req_accept = o_wb_stb && !i_wb_stall;
    wire active_ack = (state_q == ST_ISSUE || state_q == ST_DRAIN || state_q == ST_PAUSE_WAIT) && i_wb_ack;
    wire rd_fire    = active_ack && (i_wb_aux == 4'd3);

    reg [24:0] next_idx;
    reg        next_we;
    reg        next_alt_rd;
    reg [24:0] next_addr;
    always @* begin
        if (subphase_q == 3'd4) begin
            if (!alt_rd_q) begin
                next_alt_rd = 1'b1;
                next_we     = 1'b0;
                next_idx    = req_idx_q;
            end else begin
                next_alt_rd = 1'b0;
                next_we     = 1'b1;
                next_idx    = req_idx_q + 25'd1;
            end
        end else begin
            next_alt_rd = 1'b0;
            next_we     = first_we;
            next_idx    = req_idx_q + 25'd1;
        end

        if (subphase_q == 3'd2 || subphase_q == 3'd3) begin
            next_addr = {next_idx[14:0], next_idx[24:15]};
        end else if (subphase_q == 3'd5 || subphase_q == 3'd6) begin
            next_addr = next_lfsr;
        end else begin
            next_addr = next_idx;
        end
    end

    integer b;
    integer lane_i;

    always @(posedge clk) begin
        if (!rst_n) begin
            state_q           <= ST_PAUSED;
            subphase_q        <= 3'd0;
            loop_id_q         <= 16'd0;
            req_cnt_q         <= 27'd0;
            ack_cnt_q         <= 27'd0;
            req_idx_q         <= 25'd0;
            req_idx_lo_q      <= 25'd0;
            req_idx_hi_q      <= 25'd0;
            req_lfsr_q        <= 25'd1;
            alt_rd_q          <= 1'b0;
            o_wb_stb          <= 1'b0;
            o_wb_we           <= 1'b0;
            o_wb_addr         <= 25'd0;
            o_wb_aux          <= 4'd0;
            chk_idx_lo_q      <= 25'd0;
            chk_idx_hi_q      <= 25'd0;
            rd_byte_eq_q      <= 64'hFFFF_FFFF_FFFF_FFFF;
            rd_lane_ok_q      <= 8'hFF;
            rd_v1_q           <= 1'b0;
            rd_v2_q           <= 1'b0;
            verified_bursts_q <= 48'd0;
            err_cnt_q         <= 24'd0;
            err_lane_mask_q   <= 8'h00;
        end else begin
            for (b = 0; b < 64; b = b + 1) begin
                rd_byte_eq_q[b] <= (i_wb_data[8*b +: 8] == exp_data[8*b +: 8]);
            end
            rd_v1_q <= rd_fire;

            for (lane_i = 0; lane_i < 8; lane_i = lane_i + 1) begin
                rd_lane_ok_q[lane_i] <= &{
                    rd_byte_eq_q[56 + lane_i],
                    rd_byte_eq_q[48 + lane_i],
                    rd_byte_eq_q[40 + lane_i],
                    rd_byte_eq_q[32 + lane_i],
                    rd_byte_eq_q[24 + lane_i],
                    rd_byte_eq_q[16 + lane_i],
                    rd_byte_eq_q[8  + lane_i],
                    rd_byte_eq_q[0  + lane_i]
                };
            end
            rd_v2_q <= rd_v1_q;

            if (rd_v2_q) begin
                if (&rd_lane_ok_q) begin
                    verified_bursts_q <= verified_bursts_q + 48'd1;
                end else begin
                    if (err_cnt_q != 24'hFF_FFFF)
                        err_cnt_q <= err_cnt_q + 24'd1;
                    err_lane_mask_q <= err_lane_mask_q | (~rd_lane_ok_q);
                end
            end

            if (active_ack) begin
                ack_cnt_q <= ack_cnt_q + 27'd1;
            end
            if (rd_fire) begin
                chk_idx_lo_q <= chk_idx_lo_q + 25'd1;
                chk_idx_hi_q <= chk_idx_hi_q + 25'd1;
            end

            case (state_q)
                ST_PAUSED: begin
                    o_wb_stb <= 1'b0;
                    if (i_calib_ready && i_enable) begin
                        subphase_q <= 3'd0;
                        state_q    <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    if (!i_enable) begin
                        o_wb_stb <= 1'b0;
                        state_q  <= ST_PAUSED;
                    end else begin
                        req_cnt_q    <= 27'd0;
                        ack_cnt_q    <= 27'd0;
                        req_idx_q    <= 25'd0;
                        req_idx_lo_q <= 25'd0;
                        req_idx_hi_q <= 25'd0;
                        chk_idx_lo_q <= 25'd0;
                        chk_idx_hi_q <= 25'd0;
                        req_lfsr_q   <= lfsr_seed;
                        alt_rd_q     <= 1'b0;
                        o_wb_stb     <= 1'b1;
                        o_wb_we      <= first_we;
                        o_wb_aux     <= first_we ? 4'd2 : 4'd3;
                        o_wb_addr    <= (subphase_q == 3'd5 || subphase_q == 3'd6) ? lfsr_seed : 25'd0;
                        state_q      <= ST_ISSUE;
                    end
                end

                ST_ISSUE: begin
                    if (req_accept) begin
                        req_cnt_q <= req_cnt_q + 27'd1;
                        if (!i_enable) begin
                            o_wb_stb <= 1'b0;
                            state_q  <= ST_PAUSE_WAIT;
                        end else if (req_cnt_q + 27'd1 == target_reqs) begin
                            o_wb_stb <= 1'b0;
                            state_q  <= ST_DRAIN;
                        end else begin
                            req_idx_q    <= next_idx;
                            req_idx_lo_q <= next_idx;
                            req_idx_hi_q <= next_idx;
                            req_lfsr_q   <= next_lfsr;
                            alt_rd_q     <= next_alt_rd;
                            o_wb_we      <= next_we;
                            o_wb_aux     <= next_we ? 4'd2 : 4'd3;
                            o_wb_addr    <= next_addr;
                        end
                    end
                end

                ST_DRAIN: begin
                    o_wb_stb <= 1'b0;
                    if ((ack_cnt_q == target_reqs) && !i_wb_ack && !rd_v1_q && !rd_v2_q) begin
                        if (!i_enable) begin
                            state_q <= ST_PAUSED;
                        end else begin
                            if (subphase_q == 3'd6) begin
                                subphase_q <= 3'd0;
                                loop_id_q  <= loop_id_q + 16'd1;
                            end else begin
                                subphase_q <= subphase_q + 3'd1;
                            end
                            state_q <= ST_PREP;
                        end
                    end
                end

                ST_PAUSE_WAIT: begin
                    o_wb_stb <= 1'b0;
                    if ((ack_cnt_q == req_cnt_q) && !i_wb_ack && !rd_v1_q && !rd_v2_q) begin
                        state_q <= ST_PAUSED;
                    end
                end

                default: state_q <= ST_PAUSED;
            endcase
        end
    end
endmodule

// Channel-Local Pipelined Hsiao (72, 64) SECDED ECC Subsystem + Local Host Portal Buffers + Stress Engine.
// Eliminates cross-die 576-bit buses by keeping wbuf/stress/ECC co-located next to each 9-chip DDR3 channel.
// Streamlined pipeline: 2-stage registered write path (E0 -> OUT, no 576b skid mux bloat) and
// read-hold R3 stage (retiring duplicate 576b rbuf/recc bank) with quadrant-split CSR buffer index/WE.
module ddr3_ch_ecc_subsystem #(
    parameter [0:0]   CH_SALT          = 1'b0,
    parameter integer ENABLE_SOCK_PORT = 1
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         i_calib_ready,
    input  wire         i_bist_ever,
    input  wire         i_stress_en,

    // Hardware SECDED ECC control & write-path fault injection
    input  wire         i_ecc_en,
    input  wire         i_ecc_inj_en,
    input  wire [2:0]   i_ecc_inj_beat,
    input  wire [71:0]  i_ecc_inj_xor72,
    input  wire         i_ecc_stress_scrub_inj,
    input  wire         i_ecc_clear,

    // Narrow registered 32-bit CSR access to channel-local host buffers
    // idx 0..15 = 512-bit user data; idx 16..17 = 64-bit raw 9th-chip ECC check bytes
    input  wire         i_buf_we,
    input  wire         i_buf_rd_sel, // 0 = WDATA/WECC, 1 = RDATA/RECC_RAW
    input  wire [4:0]   i_buf_idx,
    input  wire [31:0]  i_buf_wdata,
    output reg  [31:0]  o_buf_rdata,

    // Host single-burst portal trigger
    input  wire         i_host_cmd_stb,
    input  wire         i_host_we,
    input  wire [24:0]  i_host_addr,
    output reg          o_host_done_pulse,
    output wire         o_quiescent,

    // 128-bit 4-beat streaming PCIe Bus-Master DMA burst slave port (host_mode_q arb, aux=4 WR / 5 RD)
    input  wire         i_dma_stb,
    input  wire         i_dma_we,
    input  wire [1:0]   i_dma_bidx,
    input  wire [24:0]  i_dma_addr,
    input  wire [127:0] i_dma_wdata,
    output wire         o_dma_stall,
    output wire         o_dma_wr_done,
    output reg          o_dma_rd_valid,
    output reg  [1:0]   o_dma_rd_bidx,
    output reg  [127:0] o_dma_rd_data,

    // Native 512-bit Compute Socket v1 burst slave port (host_mode_q arb, aux=6 WR / 7 RD)
    input  wire         i_sock_en,
    input  wire         i_sock_stb,
    input  wire         i_sock_we,
    input  wire [24:0]  i_sock_addr,
    input  wire [511:0] i_sock_wdata,
    output wire         o_sock_stall,
    output wire         o_sock_wr_done,
    output wire         o_sock_rd_valid,
    output wire [511:0] o_sock_rd_data,
    output wire         o_sock_quiescent,
    output wire [7:0]   o_sock_inflight,

    // 576-bit (9-chip / 72-bit x 8 beats) Wishbone Master -> u_ddr3_chX (registered outputs)
    output wire         o_ddr_wb_cyc,
    output wire         o_ddr_wb_stb,
    output wire         o_ddr_wb_we,
    output wire [24:0]  o_ddr_wb_addr,
    output wire [575:0] o_ddr_wb_data,
    output wire [71:0]  o_ddr_wb_sel,
    output wire [3:0]   o_ddr_wb_aux,
    input  wire         i_ddr_wb_stall,
    input  wire         i_ddr_wb_ack,
    input  wire [575:0] i_ddr_wb_rdata,
    input  wire [3:0]   i_ddr_wb_oaux,

    // Stress engine telemetry
    output wire         o_stress_active,
    output wire         o_stress_paused,
    output wire [2:0]   o_subphase,
    output wire [15:0]  o_loop_cnt,
    output wire [47:0]  o_verified_bursts,
    output wire [23:0]  o_err_cnt,
    output wire [7:0]   o_err_lane_mask,

    // Hardware SECDED ECC telemetry
    output reg  [31:0]  o_sec_cnt,
    output reg  [31:0]  o_ded_cnt,
    output reg  [8:0]   o_ecc_chip_mask,
    output reg  [31:0]  o_last_err_info,
    output reg  [24:0]  o_last_err_addr
);
    // -------------------------------------------------------------------------
    // 0. Per-Channel Local Input Pipeline Registers (breaks cross-die CSR fanout)
    // -------------------------------------------------------------------------
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_calib_ready_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_bist_ever_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_stress_en_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_ecc_en_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_ecc_inj_en_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [2:0]  in_ecc_inj_beat_q;
    // Staggered 3-leaf local reset tree (distinct latencies prevent Yosys opt_merge; cuts reset fanout 7x)
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg rst_ctrl_n_q   = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg rst_stress_n_q = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg rst_buf_n_q    = 1'b0;
    always @(posedge clk) begin
        rst_ctrl_n_q   <= rst_n;
        rst_stress_n_q <= rst_ctrl_n_q;
        rst_buf_n_q    <= rst_stress_n_q;
    end

    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [71:0] in_ecc_inj_xor72_q = 72'd0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_ecc_scrub_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_ecc_clear_q;

    // Quadrant-split write enables & replicated buffer index registers (cuts 516-pin fanout by 4x)
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_we_a_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_we_b_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_we_c_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_we_d_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_we_ecc_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_buf_rd_sel_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [1:0]  in_buf_idx_a_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [1:0]  in_buf_idx_b_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [1:0]  in_buf_idx_c_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [4:0]  in_buf_idx_d_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [31:0] in_buf_wdata_q = 32'd0;

    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_host_cmd_stb_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg        in_host_we_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [24:0] in_host_addr_q = 25'd0;

    // -------------------------------------------------------------------------
    // 1. Channel-Local Host Write Portal Buffer (16 data words + 2 raw ECC words)
    //    Host Read Portal reads directly from read-hold Stage R3 (r3_data512_q / r3_ecc64_raw_q),
    //    eliminating 576 duplicate FFs per channel (1,152 FFs total).
    // -------------------------------------------------------------------------
    reg [31:0] wbuf [0:15];
    reg [31:0] wecc [0:1];

    wire [511:0] wbuf_flat512;
    wire [63:0]  wecc_flat64 = {wecc[1], wecc[0]};
    genvar gi;
    generate
        for (gi = 0; gi < 16; gi = gi + 1) begin : g_pack_wbuf
            assign wbuf_flat512[32*gi +: 32] = wbuf[gi];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2. Ownership FSM & Pipeline Accounting (Host Portal vs Stress Engine)
    // -------------------------------------------------------------------------
    reg        host_mode_q;
    reg        host_active_q;
    reg        host_stb_q;
    reg        host_we_q;
    reg [24:0] host_addr_q;

    // Stage E0: 1-entry write pipeline separating pattern/wbuf mux from 27-input Hsiao XOR
    reg         e0_valid_q;
    reg         e0_we_q = 1'b0;
    reg [24:0]  e0_addr_q = 25'd0;
    reg [3:0]   e0_aux_q = 4'd0;
    reg [511:0] e0_data512_q = 512'd0;
    reg [63:0]  e0_wecc64_q = 64'd0;
    reg         e0_scrub_en_q  = 1'b0;
    reg [6:0]   e0_scrub_pin_q = 7'd0;
    reg         dma_grant_q    = 1'b0;
    reg         sock_grant_q   = 1'b0;
    reg [7:0]   sock_inflight_q = 8'd0;

    // Stage OUT: registered 576-bit Wishbone master output (2-stage write pipeline: e0 -> out)
    reg         out_valid_q;
    reg         out_we_q = 1'b0;
    reg [24:0]  out_addr_q = 25'd0;
    reg [3:0]   out_aux_q = 4'd0;
    reg [575:0] out_wdata576_q = 576'd0;

    reg [5:0]  inflight_cnt_q;

    wire       s_wb_cyc, s_wb_stb, s_wb_we;
    wire [24:0] s_wb_addr;
    wire [511:0] s_wb_data;
    wire [63:0]  s_wb_sel;
    wire [3:0]   s_wb_aux;
    wire         s_paused;

    reg [383:0] dma_wbuf_q    = 384'd0;

    // Pipelined 512-burst pure-BRAM (8 x RAMB36E1 SDP) DMA read-return FIFO state
    localparam [2:0] RDF_IDLE = 3'd0;
    localparam [2:0] RDF_B0   = 3'd1;
    localparam [2:0] RDF_B1   = 3'd2;
    localparam [2:0] RDF_B2   = 3'd3;
    localparam [2:0] RDF_B3   = 3'd4;

    reg [8:0]   rdf_wptr_q    = 9'd0;
    reg [8:0]   rdf_rptr_q    = 9'd0;
    reg [2:0]   rdf_state_q   = RDF_IDLE;
    reg         rdf_pref_q    = 1'b0;
    reg [383:0] rdf_hold384_q = 384'd0;

    wire rdf_empty = (rdf_wptr_q == rdf_rptr_q);
    wire rdf_re    = ((rdf_state_q == RDF_IDLE) && !rdf_empty) || ((rdf_state_q == RDF_B2) && !rdf_empty);
    wire [511:0] rdf_dout512_w;

    wire pipe_empty = !e0_valid_q && !out_valid_q && (inflight_cnt_q == 6'd0);
    assign o_sock_inflight  = sock_inflight_q;
    assign o_sock_quiescent = (sock_inflight_q == 8'd0) &&
                              !(e0_valid_q && (e0_aux_q == 4'd6 || e0_aux_q == 4'd7)) &&
                              !(out_valid_q && (out_aux_q == 4'd6 || out_aux_q == 4'd7));
    assign o_quiescent     = host_mode_q && s_paused && !host_active_q && !host_stb_q && !i_dma_stb && !i_sock_stb && o_sock_quiescent && rdf_empty && (rdf_state_q == RDF_IDLE) && !rdf_pref_q && !o_dma_rd_valid && pipe_empty;
    assign o_stress_paused = o_quiescent;

    // -------------------------------------------------------------------------
    // 3. Stage R1..R3 Declarations (Lean 2-Data-Stage 8 x Hsiao (72,64) SECDED Decoder)
    // -------------------------------------------------------------------------
    wire ddr_ack_eff = in_bist_ever_q && i_ddr_wb_ack;

    reg [24:0] rd_addr_fifo [0:31];
    reg [4:0]  rd_wr_ptr_q;
    reg [4:0]  rd_rd_ptr_q;

    reg         r1_ack_q;
    reg [3:0]   r1_aux_q = 4'd0;
    reg [24:0]  r1_addr_q = 25'd0;
    reg [575:0] r1_raw576_q = 576'd0;

    // Stage R1B: pipeline cut between hsiao_ecc_syn72 and hsiao_ecc_corr72
    reg         r1b_ack_q;
    reg [3:0]   r1b_aux_q = 4'd0;
    reg [24:0]  r1b_addr_q = 25'd0;
    reg [575:0] r1b_raw576_q = 576'd0;
    reg [63:0]  r1b_syn64_q = 64'd0;

    // Stage R2: registered per-beat correction results + Host Read Portal capture
    wire [7:0]  r1_cap_rep_q;   // == ddr_ack_eff && (i_ddr_wb_oaux==3 || 5), one physical FF per beat
    wire [7:0]  r1b_cap_rep_q;  // 1-cycle delayed replica matching r1b_raw576_q / r1b_syn64_q
    reg         r2_ack_q;
    reg [3:0]   r2_aux_q = 4'd0;
    reg [24:0]  r2_addr_q = 25'd0;
    reg [511:0] r2_data512_q = 512'd0;
    reg [63:0]  r2_ecc64_raw_q = 64'd0;
    reg [63:0]  r2_syn64_q = 64'd0;

    wire rdf_wr_en = r2_ack_q && (r2_aux_q == 4'd5);
    genvar gr;
    generate
        for (gr = 0; gr < 8; gr = gr + 1) begin : g_rdf_slice
            (* ram_style = "block" *) reg [63:0] rdf_mem [0:511];
            reg [63:0] rdf_dout_q;

            always @(posedge clk) begin
                if (rdf_wr_en)
                    rdf_mem[rdf_wptr_q] <= r2_data512_q[64*gr +: 64];
                if (rdf_re)
                    rdf_dout_q <= rdf_mem[rdf_rptr_q];
            end

            assign rdf_dout512_w[64*gr +: 64] = rdf_dout_q;
        end
    endgenerate

    // Stage R3: 2-LUT syndrome classification + delayed metadata (breaks R2->R3 priority mux path)
    reg        r3_ack_q;
    reg [3:0]  r3_aux_q = 4'd0;
    reg [24:0] r3_addr_q = 25'd0;
    reg [7:0]  r3_sec_mask_q;
    reg [7:0]  r3_ded_mask_q;
    reg [2:0]  r3_sec_beat_q = 3'd0;
    reg [2:0]  r3_ded_beat_q = 3'd0;
    reg        r3_any_ded_q  = 1'b0;
    reg [63:0] r3_syn64_q = 64'd0;

    // Stage R4: balanced priority encode -> single telemetry counters & status latch
    reg        r4_ack_q;
    reg [3:0]  r4_aux_q = 4'd0;
    reg [24:0] r4_addr_q = 25'd0;
    reg        r4_any_sec_q  = 1'b0;
    reg        r4_any_ded_q  = 1'b0;
    reg [3:0]  r4_sec_pop_q  = 4'd0;
    reg [3:0]  r4_ded_pop_q  = 4'd0;
    reg        r4_first_is_ded_q;
    reg [2:0]  r4_first_beat_q;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [7:0] r4_first_syn_q = 8'd0;

    // Stage R4B: registered 2-LUT6 syndrome decode outputs before CSR telemetry counters/latches
    reg        r4b_tel_vld_q      = 1'b0;
    reg        r4b_any_sec_q      = 1'b0;
    reg        r4b_any_ded_q      = 1'b0;
    reg [3:0]  r4b_sec_pop_q      = 4'd0;
    reg [3:0]  r4b_ded_pop_q      = 4'd0;
    reg        r4b_first_is_ded_q = 1'b0;
    reg [2:0]  r4b_first_beat_q   = 3'd0;
    reg [7:0]  r4b_first_syn_q    = 8'd0;
    reg [24:0] r4b_addr_q         = 25'd0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [6:0] r4b_err_bit_q   = 7'd127;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [8:0] r4b_chip_mask_q = 9'd0;

    // Quadrant-split combinational read muxes + 1-cycle registered stage (2-level 4:1 -> reg -> 4:1)
    reg [31:0] wq0_mux, wq1_mux, wq2_mux, wq3_mux;
    reg [31:0] rq0_mux, rq1_mux, rq2_mux, rq3_mux;
    reg [31:0] wq0_q = 32'd0, wq1_q = 32'd0, wq2_q = 32'd0, wq3_q = 32'd0;
    reg [31:0] rq0_q = 32'd0, rq1_q = 32'd0, rq2_q = 32'd0, rq3_q = 32'd0;
    reg [4:0]  in_buf_idx_d_q2 = 5'd0;
    reg        in_buf_rd_sel_q2 = 1'b0;
    always @* begin
        case (in_buf_idx_a_q)
            2'd0:    begin wq0_mux = wbuf[0];  rq0_mux = r2_data512_q[31:0];    end
            2'd1:    begin wq0_mux = wbuf[1];  rq0_mux = r2_data512_q[63:32];   end
            2'd2:    begin wq0_mux = wbuf[2];  rq0_mux = r2_data512_q[95:64];   end
            default: begin wq0_mux = wbuf[3];  rq0_mux = r2_data512_q[127:96];  end
        endcase
        case (in_buf_idx_b_q)
            2'd0:    begin wq1_mux = wbuf[4];  rq1_mux = r2_data512_q[159:128]; end
            2'd1:    begin wq1_mux = wbuf[5];  rq1_mux = r2_data512_q[191:160]; end
            2'd2:    begin wq1_mux = wbuf[6];  rq1_mux = r2_data512_q[223:192]; end
            default: begin wq1_mux = wbuf[7];  rq1_mux = r2_data512_q[255:224]; end
        endcase
        case (in_buf_idx_c_q)
            2'd0:    begin wq2_mux = wbuf[8];  rq2_mux = r2_data512_q[287:256]; end
            2'd1:    begin wq2_mux = wbuf[9];  rq2_mux = r2_data512_q[319:288]; end
            2'd2:    begin wq2_mux = wbuf[10]; rq2_mux = r2_data512_q[351:320]; end
            default: begin wq2_mux = wbuf[11]; rq2_mux = r2_data512_q[383:352]; end
        endcase
        case (in_buf_idx_d_q[1:0])
            2'd0:    begin wq3_mux = wbuf[12]; rq3_mux = r2_data512_q[415:384]; end
            2'd1:    begin wq3_mux = wbuf[13]; rq3_mux = r2_data512_q[447:416]; end
            2'd2:    begin wq3_mux = wbuf[14]; rq3_mux = r2_data512_q[479:448]; end
            default: begin wq3_mux = wbuf[15]; rq3_mux = r2_data512_q[511:480]; end
        endcase
    end

    // -------------------------------------------------------------------------
    // 4. Stress Engine Instance (512-bit SECDED-Protected User Payload)
    // -------------------------------------------------------------------------
    wire down_ready  = !out_valid_q || !i_ddr_wb_stall;
    wire down_accept = out_valid_q && !i_ddr_wb_stall;
    wire e0_ready    = !e0_valid_q || down_ready;
    wire up_stall    = !e0_ready;

    ddr3_wb_stress_engine #(.CH_SALT(CH_SALT)) u_stress (
        .clk               (clk),
        .rst_n             (rst_stress_n_q),
        .i_calib_ready     (in_calib_ready_q),
        .i_enable          (!host_mode_q && in_stress_en_q),
        .o_wb_cyc          (s_wb_cyc),
        .o_wb_stb          (s_wb_stb),
        .o_wb_we           (s_wb_we),
        .o_wb_addr         (s_wb_addr),
        .o_wb_data         (s_wb_data),
        .o_wb_sel          (s_wb_sel),
        .o_wb_aux          (s_wb_aux),
        .i_wb_stall        (up_stall),
        .i_wb_ack          (host_mode_q ? 1'b0 : r2_ack_q),
        .i_wb_data         (r2_data512_q),
        .i_wb_aux          (r2_aux_q),
        .o_active          (o_stress_active),
        .o_paused          (s_paused),
        .o_subphase        (o_subphase),
        .o_loop_cnt        (o_loop_cnt),
        .o_verified_bursts (o_verified_bursts),
        .o_err_cnt         (o_err_cnt),
        .o_err_lane_mask   (o_err_lane_mask)
    );

    // -------------------------------------------------------------------------
    // 5. Write-Path 8 x Hsiao (72, 64) Parallel Encoders + Fault Injector (from registered Stage E0)
    // -------------------------------------------------------------------------
    wire         host_req_active = host_active_q || host_stb_q || in_host_cmd_stb_q;
    wire         dma_slot_ready  = !(e0_valid_q && out_valid_q);
    wire         dma_wb_cmd      = i_dma_stb && ((!i_dma_we) || (i_dma_bidx == 2'd3));
    assign       o_dma_stall     = !dma_grant_q || !dma_slot_ready;
    wire         dma_fire_req    = !o_dma_stall && dma_wb_cmd;
    wire [511:0] dma_wdata512    = {i_dma_wdata, dma_wbuf_q};

    wire         sock_slot_ready = !(e0_valid_q && out_valid_q);
    assign       o_sock_stall    = (ENABLE_SOCK_PORT == 0) ? 1'b1 : (!sock_grant_q || !sock_slot_ready || i_dma_stb);
    wire         sock_fire_req   = (ENABLE_SOCK_PORT == 0) ? 1'b0 : (i_sock_stb && !o_sock_stall);

    wire         up_stb     = host_mode_q ? (host_stb_q || dma_fire_req || sock_fire_req) : s_wb_stb;
    wire         up_we      = host_mode_q ? (host_stb_q ? host_we_q : (dma_fire_req ? i_dma_we : i_sock_we)) : s_wb_we;
    wire [24:0]  up_addr    = host_mode_q ? (host_stb_q ? host_addr_q : (dma_fire_req ? i_dma_addr : i_sock_addr)) : s_wb_addr;
    wire [3:0]   up_aux     = host_mode_q ? (host_stb_q ? (host_we_q ? 4'd2 : 4'd3) : (dma_fire_req ? (i_dma_we ? 4'd4 : 4'd5) : (i_sock_we ? 4'd6 : 4'd7))) : s_wb_aux;
    wire [511:0] up_data512 = host_mode_q ? (host_stb_q ? wbuf_flat512 : (dma_fire_req ? dma_wdata512 : i_sock_wdata)) : s_wb_data;
    // Capture-path selects (don't-care when !up_stb): select on i_dma_stb, not on deep dma_fire_req
    wire         cap_we      = host_mode_q ? (host_stb_q ? host_we_q : (i_dma_stb ? i_dma_we : i_sock_we)) : s_wb_we;
    wire [24:0]  cap_addr    = host_mode_q ? (host_stb_q ? host_addr_q : (i_dma_stb ? i_dma_addr : i_sock_addr)) : s_wb_addr;
    wire [3:0]   cap_aux     = host_mode_q ? (host_stb_q ? (host_we_q ? 4'd2 : 4'd3) : (i_dma_stb ? (i_dma_we ? 4'd4 : 4'd5) : (i_sock_we ? 4'd6 : 4'd7))) : s_wb_aux;
    wire [511:0] cap_data512 = host_mode_q ? (host_stb_q ? wbuf_flat512 : (i_dma_stb ? dma_wdata512 : i_sock_wdata)) : s_wb_data;
    wire         host_wecc_fire = e0_ready && host_mode_q && host_stb_q;
    wire         up_fire    = up_stb && e0_ready;

    assign o_dma_wr_done   = r4_ack_q && (r4_aux_q == 4'd4);
    assign o_sock_wr_done  = r4_ack_q && (r4_aux_q == 4'd6);
    assign o_sock_rd_valid = r2_ack_q && (r2_aux_q == 4'd7);
    assign o_sock_rd_data  = r2_data512_q;

    reg [15:0] wr_burst_cnt_q;
    reg [6:0]  scrub_pin_q; // 0..71 across all 9 chips (64..71 = 9th ECC chip!)
    wire       stress_scrub_fire = in_ecc_scrub_q && !host_mode_q && (wr_burst_cnt_q == 16'h8000);
    wire [71:0] e0_scrub_mask72_w = e0_scrub_en_q ? (72'd1 << e0_scrub_pin_q) : 72'd0;

    wire [575:0] enc_cw576;
    genvar gb;
    generate
        for (gb = 0; gb < 8; gb = gb + 1) begin : g_enc_beat
            wire [63:0] d_beat = e0_data512_q[64*gb +: 64];
            wire [7:0]  p_hsiao;
            hsiao_ecc_enc64 u_hsiao_enc (
                .d_i (d_beat),
                .p_o (p_hsiao)
            );
            wire [7:0]  p_sel = in_ecc_en_q ? p_hsiao : e0_wecc64_q[8*gb +: 8];
            wire [71:0] cw_clean = {p_sel, d_beat};
            wire [71:0] mask_targ  = (in_ecc_inj_en_q && (gb[2:0] == in_ecc_inj_beat_q)) ? in_ecc_inj_xor72_q : 72'd0;
            wire [71:0] mask_scrub = (gb[2:0] == e0_addr_q[2:0]) ? e0_scrub_mask72_w : 72'd0;
            assign enc_cw576[72*gb +: 72] = e0_we_q ? (cw_clean ^ mask_targ ^ mask_scrub) : cw_clean;
        end
    endgenerate

    assign o_ddr_wb_cyc  = 1'b1;
    assign o_ddr_wb_stb  = out_valid_q;
    assign o_ddr_wb_we   = out_we_q;
    assign o_ddr_wb_addr = out_addr_q;
    assign o_ddr_wb_data = out_wdata576_q;
    assign o_ddr_wb_sel  = {72{1'b1}};
    assign o_ddr_wb_aux  = out_aux_q;

    // -------------------------------------------------------------------------
    // 6. Read-Path 8 x Hsiao (72, 64) Syndrome & Data Correction (R1 -> R2)
    //    and Lightweight Telemetry Classification + Single err_bit Decode (R2 -> R3 / R3)
    // -------------------------------------------------------------------------
    wire [63:0]  r1_syn64_w;
    wire [511:0] r1b_corr_d512_w;

    generate
        for (gb = 0; gb < 8; gb = gb + 1) begin : g_dec_beat
            // Stage R1->R1B: 26-input XOR syndrome calculation
            hsiao_ecc_syn72 u_hsiao_syn (
                .d_i   (r1_raw576_q[72*gb +: 64]),
                .p_i   (r1_raw576_q[72*gb + 64 +: 8]),
                .syn_o (r1_syn64_w[8*gb +: 8])
            );

            // Stage R1B->R2: single-bit data repair from registered syndrome
            hsiao_ecc_corr72 u_hsiao_corr (
                .d_i       (r1b_raw576_q[72*gb +: 64]),
                .p_i       (r1b_raw576_q[72*gb + 64 +: 8]),
                .syn_i     (r1b_syn64_q[8*gb +: 8]),
                .d_corr_o  (r1b_corr_d512_w[64*gb +: 64]),
                .p_corr_o  (),
                .sec_o     (),
                .ded_o     (),
                .err_bit_o ()
            );
        end
    endgenerate

    wire [7:0] r2_sec_mask_w;
    wire [7:0] r2_ded_mask_w;
    generate
        for (gb = 0; gb < 8; gb = gb + 1) begin : g_r2_syn_cls
            wire [7:0] syn_r2     = r2_syn64_q[8*gb +: 8];
            wire       syn_nz_r2  = |syn_r2;
            wire       syn_odd_r2 = ^syn_r2;
            assign r2_sec_mask_w[gb] = syn_nz_r2 && syn_odd_r2;
            assign r2_ded_mask_w[gb] = syn_nz_r2 && !syn_odd_r2;
        end
    endgenerate

    // Balanced parallel priority encoder on REGISTERED R3 masks -> R4 (<= 4 LUT6 levels)
    function [2:0] prio8_lo;
        input [7:0] m;
        begin
            casez (m)
                8'b????_???1: prio8_lo = 3'd0;
                8'b????_??10: prio8_lo = 3'd1;
                8'b????_?100: prio8_lo = 3'd2;
                8'b????_1000: prio8_lo = 3'd3;
                8'b???1_0000: prio8_lo = 3'd4;
                8'b??10_0000: prio8_lo = 3'd5;
                8'b?100_0000: prio8_lo = 3'd6;
                8'b1000_0000: prio8_lo = 3'd7;
                default:      prio8_lo = 3'd0;
            endcase
        end
    endfunction

    wire [2:0] r2_sec_beat_w = prio8_lo(r2_sec_mask_w);
    wire [2:0] r2_ded_beat_w = prio8_lo(r2_ded_mask_w);
    wire       r2_any_ded_w  = |r2_ded_mask_w;

    wire [2:0] r3_win_beat_w = r3_any_ded_q ? r3_ded_beat_q : r3_sec_beat_q;
    wire [7:0] r3_win_syn_w  = r3_syn64_q[8*r3_win_beat_w +: 8];

    // 2-LUT6 Shannon cofactor decoder on registered R4 syndrome -> registered R4B outputs
    wire [6:0] r4_first_bit_dec;
    wire [8:0] r4_chip_mask_dec;
    hsiao_err_bit_chip_2lut u_err_bit_dec (
        .syn_i       (r4_first_syn_q),
        .err_bit_o   (r4_first_bit_dec),
        .chip_mask_o (r4_chip_mask_dec)
    );
    wire [6:0] r4b_first_bit_eff = r4b_first_is_ded_q ? 7'd127 : r4b_err_bit_q;
    wire [8:0] r4b_win_chip_mask = r4b_first_is_ded_q ? 9'd0 : r4b_chip_mask_q;

    wire [3:0] r3_sec_pop_w = {3'd0, r3_sec_mask_q[0]} + {3'd0, r3_sec_mask_q[1]}
                            + {3'd0, r3_sec_mask_q[2]} + {3'd0, r3_sec_mask_q[3]}
                            + {3'd0, r3_sec_mask_q[4]} + {3'd0, r3_sec_mask_q[5]}
                            + {3'd0, r3_sec_mask_q[6]} + {3'd0, r3_sec_mask_q[7]};
    wire [3:0] r3_ded_pop_w = {3'd0, r3_ded_mask_q[0]} + {3'd0, r3_ded_mask_q[1]}
                            + {3'd0, r3_ded_mask_q[2]} + {3'd0, r3_ded_mask_q[3]}
                            + {3'd0, r3_ded_mask_q[4]} + {3'd0, r3_ded_mask_q[5]}
                            + {3'd0, r3_ded_mask_q[6]} + {3'd0, r3_ded_mask_q[7]};

    // -------------------------------------------------------------------------
    // 7. Reset-Split Sequential Logic (Zero SR on wide validity-gated datapath!)
    // -------------------------------------------------------------------------

    // 7A. Validity-gated wide datapath registers (initialized = 0; no synchronous SR net fanout)
    integer kb;
    always @(posedge clk) begin
        in_ecc_inj_xor72_q <= i_ecc_inj_xor72;
        in_buf_wdata_q     <= i_buf_wdata;
        in_host_addr_q     <= i_host_addr;

        if (i_dma_stb && !o_dma_stall && i_dma_we) begin
            case (i_dma_bidx)
                2'd0: dma_wbuf_q[127:0]   <= i_dma_wdata;
                2'd1: dma_wbuf_q[255:128] <= i_dma_wdata;
                2'd2: dma_wbuf_q[383:256] <= i_dma_wdata;
                default: ;
            endcase
        end

        case (rdf_state_q)
            RDF_B0: begin
                rdf_hold384_q <= rdf_dout512_w[511:128];
                o_dma_rd_bidx <= 2'd0;
                o_dma_rd_data <= rdf_dout512_w[127:0];
            end
            RDF_B1: begin
                o_dma_rd_bidx <= 2'd1;
                o_dma_rd_data <= rdf_hold384_q[127:0];
            end
            RDF_B2: begin
                o_dma_rd_bidx <= 2'd2;
                o_dma_rd_data <= rdf_hold384_q[255:128];
            end
            RDF_B3: begin
                o_dma_rd_bidx <= 2'd3;
                o_dma_rd_data <= rdf_hold384_q[383:256];
            end
            default: ;
        endcase

        // Wide capture CE = e0_ready only (3-input local term); data is don't-care unless e0_valid_q
        if (e0_ready) begin
            e0_we_q           <= cap_we;
            e0_addr_q         <= cap_addr;
            e0_aux_q          <= cap_aux;
            e0_data512_q      <= cap_data512;
        end
        if (e0_ready && up_stb) begin
            e0_scrub_en_q     <= stress_scrub_fire;
            e0_scrub_pin_q    <= scrub_pin_q;
        end
        if (host_wecc_fire) begin
            e0_wecc64_q       <= wecc_flat64;
        end

        if (down_ready && e0_valid_q) begin
            out_we_q       <= e0_we_q;
            out_addr_q     <= e0_addr_q;
            out_aux_q      <= e0_aux_q;
            out_wdata576_q <= enc_cw576;
        end

        if (in_bist_ever_q && down_accept && (out_aux_q == 4'd3 || out_aux_q == 4'd5 || out_aux_q == 4'd7)) begin
            rd_addr_fifo[rd_wr_ptr_q] <= out_addr_q;
        end

        r1_aux_q    <= i_ddr_wb_oaux;
        r1_addr_q   <= rd_addr_fifo[rd_rd_ptr_q];
        r1_raw576_q <= i_ddr_wb_rdata;

        // Stage R1B (registered syndrome & raw codeword before repair)
        r1b_aux_q    <= r1_aux_q;
        r1b_addr_q   <= r1_addr_q;
        r1b_raw576_q <= r1_raw576_q;
        r1b_syn64_q  <= r1_syn64_w;

        // Stage R2 (hold-capture on read ack, per-beat replicated CE)
        r2_aux_q   <= r1b_aux_q;
        r2_addr_q  <= r1b_addr_q;
        r2_syn64_q <= r1b_syn64_q;
        for (kb = 0; kb < 8; kb = kb + 1) begin
            if (r1b_cap_rep_q[kb]) begin
                r2_data512_q[64*kb +: 64] <= in_ecc_en_q ? r1b_corr_d512_w[64*kb +: 64] : r1b_raw576_q[72*kb +: 64];
                r2_ecc64_raw_q[8*kb +: 8] <= r1b_raw576_q[72*kb + 64 +: 8];
            end
        end

        // Stage R3 & R4 metadata/syndrome (telemetry pipeline)
        r3_aux_q   <= r2_aux_q;
        r3_addr_q  <= r2_addr_q;
        r3_syn64_q <= r2_syn64_q;
        r4_aux_q        <= r3_aux_q;
        r4_addr_q       <= r3_addr_q;
        r4b_addr_q      <= r4_addr_q;
        r4b_err_bit_q   <= r4_first_bit_dec;
        r4b_chip_mask_q <= r4_chip_mask_dec;

        // Registered portal quadrant muxes (o_buf_rdata captured in CSR_WAIT6)
        wq0_q <= wq0_mux; wq1_q <= wq1_mux; wq2_q <= wq2_mux; wq3_q <= wq3_mux;
        rq0_q <= rq0_mux; rq1_q <= rq1_mux; rq2_q <= rq2_mux; rq3_q <= rq3_mux;
        in_buf_idx_d_q2  <= in_buf_idx_d_q;
        in_buf_rd_sel_q2 <= in_buf_rd_sel_q;
    end

    // 7B. Host Write Portal Buffer (isolated rst_buf_n_q leaf)
    integer wi;
    always @(posedge clk) begin
        if (!rst_buf_n_q) begin
            for (wi = 0; wi < 16; wi = wi + 1) begin
                wbuf[wi] <= 32'd0;
            end
            wecc[0] <= 32'd0;
            wecc[1] <= 32'd0;
        end else begin
            if (in_buf_we_a_q)   wbuf[{2'd0, in_buf_idx_a_q}] <= in_buf_wdata_q;
            if (in_buf_we_b_q)   wbuf[{2'd1, in_buf_idx_b_q}] <= in_buf_wdata_q;
            if (in_buf_we_c_q)   wbuf[{2'd2, in_buf_idx_c_q}] <= in_buf_wdata_q;
            if (in_buf_we_d_q)   wbuf[{2'd3, in_buf_idx_d_q[1:0]}] <= in_buf_wdata_q;
            if (in_buf_we_ecc_q) begin
                if (in_buf_idx_d_q[1:0] == 2'd0)      wecc[0] <= in_buf_wdata_q;
                else if (in_buf_idx_d_q[1:0] == 2'd1) wecc[1] <= in_buf_wdata_q;
            end
        end
    end

    // 7C. Control FSM, Valid Flags, CSR Readback, and ECC Telemetry Counters (isolated rst_ctrl_n_q leaf)
    always @(posedge clk) begin
        if (!rst_ctrl_n_q) begin
            in_calib_ready_q   <= 1'b0;
            in_bist_ever_q     <= 1'b0;
            in_stress_en_q     <= 1'b0;
            in_ecc_en_q        <= 1'b1;
            in_ecc_inj_en_q    <= 1'b0;
            in_ecc_inj_beat_q  <= 3'd0;
            in_ecc_scrub_q     <= 1'b0;
            in_ecc_clear_q     <= 1'b0;
            in_buf_we_a_q      <= 1'b0;
            in_buf_we_b_q      <= 1'b0;
            in_buf_we_c_q      <= 1'b0;
            in_buf_we_d_q      <= 1'b0;
            in_buf_we_ecc_q    <= 1'b0;
            in_buf_rd_sel_q    <= 1'b0;
            in_buf_idx_a_q     <= 2'd0;
            in_buf_idx_b_q     <= 2'd0;
            in_buf_idx_c_q     <= 2'd0;
            in_buf_idx_d_q     <= 5'd0;
            in_host_cmd_stb_q  <= 1'b0;
            in_host_we_q       <= 1'b0;
            o_buf_rdata        <= 32'd0;
            o_host_done_pulse  <= 1'b0;
            host_mode_q        <= 1'b1;
            host_active_q      <= 1'b0;
            host_stb_q         <= 1'b0;
            host_we_q          <= 1'b0;
            host_addr_q        <= 25'd0;
            rdf_wptr_q         <= 9'd0;
            rdf_rptr_q         <= 9'd0;
            rdf_state_q        <= RDF_IDLE;
            rdf_pref_q         <= 1'b0;
            o_dma_rd_valid     <= 1'b0;
            e0_valid_q         <= 1'b0;
            out_valid_q        <= 1'b0;
            dma_grant_q        <= 1'b0;
            sock_grant_q       <= 1'b0;
            sock_inflight_q    <= 8'd0;
            inflight_cnt_q     <= 6'd0;
            rd_wr_ptr_q        <= 5'd0;
            rd_rd_ptr_q        <= 5'd0;
            wr_burst_cnt_q     <= 16'd0;
            scrub_pin_q        <= 7'd0;
            r1_ack_q          <= 1'b0;
            r1b_ack_q         <= 1'b0;
            r2_ack_q          <= 1'b0;
            r3_ack_q          <= 1'b0;
            r3_sec_mask_q     <= 8'd0;
            r3_ded_mask_q     <= 8'd0;
            r3_sec_beat_q     <= 3'd0;
            r3_ded_beat_q     <= 3'd0;
            r3_any_ded_q      <= 1'b0;
            r4_ack_q          <= 1'b0;
            r4_any_sec_q      <= 1'b0;
            r4_any_ded_q      <= 1'b0;
            r4_sec_pop_q      <= 4'd0;
            r4_ded_pop_q      <= 4'd0;
            r4_first_is_ded_q  <= 1'b0;
            r4_first_beat_q    <= 3'd0;
            r4_first_syn_q     <= 8'd0;
            r4b_tel_vld_q      <= 1'b0;
            r4b_any_sec_q      <= 1'b0;
            r4b_any_ded_q      <= 1'b0;
            r4b_sec_pop_q      <= 4'd0;
            r4b_ded_pop_q      <= 4'd0;
            r4b_first_is_ded_q <= 1'b0;
            r4b_first_beat_q   <= 3'd0;
            r4b_first_syn_q    <= 8'd0;
            o_sec_cnt          <= 32'd0;
            o_ded_cnt          <= 32'd0;
            o_ecc_chip_mask    <= 9'd0;
            o_last_err_info    <= 32'd0;
            o_last_err_addr    <= 25'd0;
        end else begin
            in_calib_ready_q   <= i_calib_ready;
            in_bist_ever_q     <= i_bist_ever;
            in_stress_en_q     <= i_stress_en;
            in_ecc_en_q        <= i_ecc_en;
            in_ecc_inj_en_q    <= i_ecc_inj_en;
            in_ecc_inj_beat_q  <= i_ecc_inj_beat;
            in_ecc_scrub_q     <= i_ecc_stress_scrub_inj;
            in_ecc_clear_q     <= i_ecc_clear;

            in_buf_we_a_q      <= i_buf_we && (i_buf_idx[4:2] == 3'd0);
            in_buf_we_b_q      <= i_buf_we && (i_buf_idx[4:2] == 3'd1);
            in_buf_we_c_q      <= i_buf_we && (i_buf_idx[4:2] == 3'd2);
            in_buf_we_d_q      <= i_buf_we && (i_buf_idx[4:2] == 3'd3);
            in_buf_we_ecc_q    <= i_buf_we && (i_buf_idx[4:2] == 3'd4);
            in_buf_rd_sel_q    <= i_buf_rd_sel;
            in_buf_idx_a_q     <= i_buf_idx[1:0];
            in_buf_idx_b_q     <= i_buf_idx[1:0];
            in_buf_idx_c_q     <= i_buf_idx[1:0];
            in_buf_idx_d_q     <= i_buf_idx;

            in_host_cmd_stb_q  <= i_host_cmd_stb;
            in_host_we_q       <= i_host_we;

            o_host_done_pulse  <= 1'b0;

            // Registered 32-bit CSR buffer readback
            if (!in_buf_rd_sel_q2) begin
                case (in_buf_idx_d_q2[4:2])
                    3'd0: o_buf_rdata <= wq0_q;
                    3'd1: o_buf_rdata <= wq1_q;
                    3'd2: o_buf_rdata <= wq2_q;
                    3'd3: o_buf_rdata <= wq3_q;
                    3'd4: o_buf_rdata <= (in_buf_idx_d_q2[1:0] == 2'd0) ? wecc[0]
                                       : (in_buf_idx_d_q2[1:0] == 2'd1) ? wecc[1] : 32'hDEAD_BEEF;
                    default: o_buf_rdata <= 32'hDEAD_BEEF;
                endcase
            end else begin
                case (in_buf_idx_d_q2[4:2])
                    3'd0: o_buf_rdata <= rq0_q;
                    3'd1: o_buf_rdata <= rq1_q;
                    3'd2: o_buf_rdata <= rq2_q;
                    3'd3: o_buf_rdata <= rq3_q;
                    3'd4: o_buf_rdata <= (in_buf_idx_d_q2[1:0] == 2'd0) ? r2_ecc64_raw_q[31:0]
                                       : (in_buf_idx_d_q2[1:0] == 2'd1) ? r2_ecc64_raw_q[63:32] : 32'hDEAD_BEEF;
                    default: o_buf_rdata <= 32'hDEAD_BEEF;
                endcase
            end

            // 0-bubble 4-beat 128-bit DMA read-return BRAM FIFO streamer (exact 4 cycles / 64B = 1.60 GB/s/ch)
            if (rdf_wr_en)
                rdf_wptr_q <= rdf_wptr_q + 9'd1;
            if (rdf_re)
                rdf_rptr_q <= rdf_rptr_q + 9'd1;

            case (rdf_state_q)
                RDF_IDLE: begin
                    o_dma_rd_valid <= 1'b0;
                    rdf_pref_q     <= 1'b0;
                    if (!rdf_empty)
                        rdf_state_q <= RDF_B0;
                end
                RDF_B0: begin
                    o_dma_rd_valid <= 1'b1;
                    rdf_pref_q     <= 1'b0;
                    rdf_state_q    <= RDF_B1;
                end
                RDF_B1: begin
                    o_dma_rd_valid <= 1'b1;
                    rdf_state_q    <= RDF_B2;
                end
                RDF_B2: begin
                    o_dma_rd_valid <= 1'b1;
                    rdf_pref_q     <= !rdf_empty;
                    rdf_state_q    <= RDF_B3;
                end
                RDF_B3: begin
                    o_dma_rd_valid <= 1'b1;
                    if (rdf_pref_q)
                        rdf_state_q <= RDF_B0;
                    else
                        rdf_state_q <= RDF_IDLE;
                end
                default: begin
                    o_dma_rd_valid <= 1'b0;
                    rdf_pref_q     <= 1'b0;
                    rdf_state_q    <= RDF_IDLE;
                end
            endcase

            // Quiescent handoff between Host Portal and Stress Engine
            if (host_mode_q) begin
                if (in_stress_en_q && in_calib_ready_q && !host_active_q && !host_stb_q && !i_dma_stb && !i_sock_stb && o_sock_quiescent && rdf_empty && (rdf_state_q == RDF_IDLE) && !rdf_pref_q && !o_dma_rd_valid && pipe_empty) begin
                    host_mode_q <= 1'b0;
                end
            end else begin
                if (!in_stress_en_q && s_paused && pipe_empty) begin
                    host_mode_q <= 1'b1;
                end
            end

            // Host single-burst request control
            dma_grant_q  <= host_mode_q && !host_active_q && !host_stb_q && !in_host_cmd_stb_q && in_bist_ever_q && in_calib_ready_q;
            sock_grant_q <= host_mode_q && !host_active_q && !host_stb_q && !in_host_cmd_stb_q && in_bist_ever_q && in_calib_ready_q && i_sock_en;
            if (host_mode_q && !host_active_q && in_host_cmd_stb_q && in_calib_ready_q) begin
                host_active_q <= 1'b1;
                host_stb_q    <= 1'b1;
                host_we_q     <= in_host_we_q;
                host_addr_q   <= in_host_addr_q;
            end
            if (host_stb_q && e0_ready) begin
                host_stb_q <= 1'b0;
            end
            if (host_mode_q && host_active_q && r4_ack_q && (r4_aux_q == 4'd2 || r4_aux_q == 4'd3)) begin
                host_active_q     <= 1'b0;
                o_host_done_pulse <= 1'b1;
            end

            // Periodic 72-pin stress fault injector counter
            if (!host_mode_q && e0_ready && s_wb_stb && s_wb_we && in_ecc_scrub_q) begin
                wr_burst_cnt_q <= wr_burst_cnt_q + 16'd1;
                if (wr_burst_cnt_q == 16'h8000) begin
                    scrub_pin_q <= (scrub_pin_q == 7'd71) ? 7'd0 : (scrub_pin_q + 7'd1);
                end
            end

            if (e0_ready)
                e0_valid_q <= up_stb;
            if (down_ready)
                out_valid_q <= e0_valid_q;

            // Track total in-flight bursts across DDR3 controller + R1..R4
            if (!in_bist_ever_q) begin
                inflight_cnt_q  <= 6'd0;
                sock_inflight_q <= 8'd0;
                rd_wr_ptr_q     <= 5'd0;
                rd_rd_ptr_q     <= 5'd0;
            end else begin
                case ({down_accept, r4_ack_q})
                    2'b10:   inflight_cnt_q <= inflight_cnt_q + 6'd1;
                    2'b01:   inflight_cnt_q <= inflight_cnt_q - 6'd1;
                    default: inflight_cnt_q <= inflight_cnt_q;
                endcase
                case ({(e0_ready && host_mode_q && !host_stb_q && sock_fire_req), (r4_ack_q && (r4_aux_q == 4'd6 || r4_aux_q == 4'd7))})
                    2'b10:   sock_inflight_q <= sock_inflight_q + 8'd1;
                    2'b01:   sock_inflight_q <= sock_inflight_q - 8'd1;
                    default: sock_inflight_q <= sock_inflight_q;
                endcase
                if (down_accept && (out_aux_q == 4'd3 || out_aux_q == 4'd5 || out_aux_q == 4'd7))
                    rd_wr_ptr_q <= rd_wr_ptr_q + 5'd1;
                if (ddr_ack_eff && (i_ddr_wb_oaux == 4'd3 || i_ddr_wb_oaux == 4'd5 || i_ddr_wb_oaux == 4'd7))
                    rd_rd_ptr_q <= rd_rd_ptr_q + 5'd1;
            end

            r1_ack_q          <= ddr_ack_eff;
            r1b_ack_q         <= r1_ack_q;
            r2_ack_q          <= r1b_ack_q;
            r3_ack_q          <= r2_ack_q;
            r3_sec_mask_q     <= r2_sec_mask_w;
            r3_ded_mask_q     <= r2_ded_mask_w;
            r3_sec_beat_q     <= r2_sec_beat_w;
            r3_ded_beat_q     <= r2_ded_beat_w;
            r3_any_ded_q      <= r2_any_ded_w;
            r4_ack_q          <= r3_ack_q;
            r4_any_sec_q      <= |r3_sec_mask_q;
            r4_any_ded_q      <= r3_any_ded_q;
            r4_sec_pop_q      <= r3_sec_pop_w;
            r4_ded_pop_q      <= r3_ded_pop_w;
            r4_first_is_ded_q  <= r3_any_ded_q;
            r4_first_beat_q    <= r3_win_beat_w;
            r4_first_syn_q     <= r3_win_syn_w;

            // Stage R4 -> R4B (decouples 2-LUT6 syndrome decode from counter/mask accumulation)
            r4b_tel_vld_q      <= in_bist_ever_q && in_ecc_en_q && r4_ack_q &&
                                  (r4_aux_q == 4'd3 || r4_aux_q == 4'd5 || r4_aux_q == 4'd7);
            r4b_any_sec_q      <= r4_any_sec_q;
            r4b_any_ded_q      <= r4_any_ded_q;
            r4b_sec_pop_q      <= r4_sec_pop_q;
            r4b_ded_pop_q      <= r4_ded_pop_q;
            r4b_first_is_ded_q <= r4_first_is_ded_q;
            r4b_first_beat_q   <= r4_first_beat_q;
            r4b_first_syn_q    <= r4_first_syn_q;

            // ECC Telemetry Counters & Last-Error Latch (from registered R4B, 1 LUT level)
            if (in_ecc_clear_q) begin
                o_sec_cnt       <= 32'd0;
                o_ded_cnt       <= 32'd0;
                o_ecc_chip_mask <= 9'd0;
                o_last_err_info <= 32'd0;
                o_last_err_addr <= 25'd0;
            end else if (r4b_tel_vld_q) begin
                if (r4b_any_sec_q) begin
                    if (!(&o_sec_cnt[31:4]))
                        o_sec_cnt <= o_sec_cnt + {28'd0, r4b_sec_pop_q};
                    else
                        o_sec_cnt <= 32'hFFFF_FFFF;
                    o_ecc_chip_mask <= o_ecc_chip_mask | r4b_win_chip_mask;
                end
                if (r4b_any_ded_q) begin
                    if (!(&o_ded_cnt[31:4]))
                        o_ded_cnt <= o_ded_cnt + {28'd0, r4b_ded_pop_q};
                    else
                        o_ded_cnt <= 32'hFFFF_FFFF;
                end
                if (r4b_any_sec_q || r4b_any_ded_q) begin
                    o_last_err_info <= {
                        r4b_first_is_ded_q,
                        1'b1,
                        3'd0,
                        r4b_first_beat_q,
                        1'b0,
                        r4b_first_bit_eff,
                        8'd0,
                        r4b_first_syn_q
                    };
                    o_last_err_addr <= r4b_addr_q;
                end
            end
        end
    end

    // Per-beat replicated read-capture enables. Explicit FDRE primitives so Yosys opt_merge
    // cannot collapse them (keep on a reg only protects the wire). Icarus uses the behavioral model.
    wire r1_cap_d = ddr_ack_eff && (i_ddr_wb_oaux == 4'd3 || i_ddr_wb_oaux == 4'd5 || i_ddr_wb_oaux == 4'd7);
`ifdef __ICARUS__
    reg [7:0] r1_cap_rep_r  = 8'd0;
    reg [7:0] r1b_cap_rep_r = 8'd0;
    always @(posedge clk) begin
        if (!rst_ctrl_n_q) begin
            r1_cap_rep_r  <= 8'd0;
            r1b_cap_rep_r <= 8'd0;
        end else begin
            r1_cap_rep_r  <= {8{r1_cap_d}};
            r1b_cap_rep_r <= r1_cap_rep_r;
        end
    end
    assign r1_cap_rep_q  = r1_cap_rep_r;
    assign r1b_cap_rep_q = r1b_cap_rep_r;
`else
    genvar kr;
    generate
        for (kr = 0; kr < 8; kr = kr + 1) begin : g_cap_rep
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *)
            FDRE #(.INIT(1'b0)) u_r1_cap_rep (
                .C(clk), .CE(1'b1), .R(!rst_ctrl_n_q), .D(r1_cap_d), .Q(r1_cap_rep_q[kr])
            );
            (* keep = "true", KEEP = "TRUE", dont_touch = "true" *)
            FDRE #(.INIT(1'b0)) u_r1b_cap_rep (
                .C(clk), .CE(1'b1), .R(!rst_ctrl_n_q), .D(r1_cap_rep_q[kr]), .Q(r1b_cap_rep_q[kr])
            );
        end
    endgenerate
`endif
endmodule

`default_nettype wire
