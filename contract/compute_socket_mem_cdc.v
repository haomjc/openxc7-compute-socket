`default_nettype none
`timescale 1ps / 1ps

// Pure Block-RAM Gray-Coded Dual-Clock FWFT Async FIFO (512-deep, 64*N_SLICES wide).
// Uses a single shared pointer/CDC control plane across all 64-bit RAMB36E1 SDP slices
// (0 RAM32M, 0 SRL). Supports 1 word/cycle zero-bubble streaming and exact skid safety.
module sock_async_fifo_sdp #(
    parameter integer N_SLICES      = 1,
    parameter integer ADDR_W        = 9,
    parameter integer EXTRA_OUT_REG = 0
) (
    input  wire                    wr_clk,
    input  wire                    wr_rst_n,
    input  wire                    i_wr_en,
    input  wire [64*N_SLICES-1:0]  i_wr_data,
    output wire                    o_wr_full,
    output wire                    o_wr_not_full,
    output wire [ADDR_W:0]         o_wr_used,

    input  wire                    rd_clk,
    input  wire                    rd_rst_n,
    input  wire                    i_rd_en,
    output reg                     o_rd_valid,
    output wire [64*N_SLICES-1:0]  o_rd_data
);
    localparam integer WIDTH = 64 * N_SLICES;
    localparam integer DEPTH = (1 << ADDR_W);
    localparam integer FULL_THRESH = DEPTH - 8;

    // -------------------------------------------------------------------------
    // Write clock domain pointers + Gray->Binary decode (2-stage pipeline)
    // -------------------------------------------------------------------------
    reg [ADDR_W:0] wptr_bin_q     = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] wptr_gray_q    = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] wptr_bin_p1_q  = {{ADDR_W{1'b0}}, 1'b1};
    reg [ADDR_W:0] wptr_gray_p1_q = {{ADDR_W{1'b0}}, 1'b1};

    reg [ADDR_W:0] rptr_bin_q     = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] rptr_gray_q    = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] rptr_bin_p1_q  = {{ADDR_W{1'b0}}, 1'b1};
    reg [ADDR_W:0] rptr_gray_p1_q = {{ADDR_W{1'b0}}, 1'b1};

    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] rptr_gray_w1 = {(ADDR_W+1){1'b0}};
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] rptr_gray_w2 = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] rptr_g4_w_q  = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] rptr_bin_w_q = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] wr_used_q    = {(ADDR_W+1){1'b0}};
    reg            wr_full_q     = 1'b1;
    reg            wr_not_full_q = 1'b0;

    wire            wr_fire       = i_wr_en && !wr_full_q;
    wire [ADDR_W:0] wptr_bin_p2   = wptr_bin_p1_q + {{ADDR_W{1'b0}}, 1'b1};
    wire [ADDR_W:0] wptr_bin_next = wr_fire ? wptr_bin_p1_q : wptr_bin_q;
    wire [ADDR_W:0] wr_used_next  = wptr_bin_next - rptr_bin_w_q;

    assign o_wr_full     = wr_full_q;
    assign o_wr_not_full = wr_not_full_q;
    assign o_wr_used     = wr_used_q;

    (* keep = "true", KEEP = "TRUE" *) reg wr_rst_loc_q = 1'b1;
    always @(posedge wr_clk) wr_rst_loc_q <= !wr_rst_n;

    always @(posedge wr_clk) begin
        if (wr_rst_loc_q) begin
            wptr_bin_q     <= {(ADDR_W+1){1'b0}};
            wptr_gray_q    <= {(ADDR_W+1){1'b0}};
            wptr_bin_p1_q  <= {{ADDR_W{1'b0}}, 1'b1};
            wptr_gray_p1_q <= {{ADDR_W{1'b0}}, 1'b1};
            rptr_gray_w1   <= {(ADDR_W+1){1'b0}};
            rptr_gray_w2   <= {(ADDR_W+1){1'b0}};
            rptr_g4_w_q    <= {(ADDR_W+1){1'b0}};
            rptr_bin_w_q   <= {(ADDR_W+1){1'b0}};
            wr_used_q      <= {(ADDR_W+1){1'b0}};
            wr_full_q      <= 1'b1;
            wr_not_full_q  <= 1'b0;
        end else begin
            rptr_gray_w1 <= rptr_gray_q;
            rptr_gray_w2 <= rptr_gray_w1;
            rptr_g4_w_q  <= rptr_gray_w2 ^ (rptr_gray_w2 >> 1) ^ (rptr_gray_w2 >> 2) ^ (rptr_gray_w2 >> 3);
            rptr_bin_w_q <= rptr_g4_w_q ^ (rptr_g4_w_q >> 4) ^ (rptr_g4_w_q >> 8);
            wr_used_q    <= wr_used_next;
            wr_full_q     <= (wr_used_next >= FULL_THRESH);
            wr_not_full_q <= (wr_used_next < FULL_THRESH);
            if (wr_fire) begin
                wptr_bin_q     <= wptr_bin_p1_q;
                wptr_gray_q    <= wptr_gray_p1_q;
                wptr_bin_p1_q  <= wptr_bin_p2;
                wptr_gray_p1_q <= wptr_bin_p2 ^ (wptr_bin_p2 >> 1);
            end
        end
    end

    // -------------------------------------------------------------------------
    // Read clock domain: shared 3-slot FWFT skid pipeline (s0 -> skid -> out)
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] wptr_gray_r1 = {(ADDR_W+1){1'b0}};
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] wptr_gray_r2 = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] wptr_g4_r_q  = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] wptr_bin_r_q = {(ADDR_W+1){1'b0}};
    reg [ADDR_W:0] cons_bin_q   = {(ADDR_W+1){1'b0}};
    reg            s0_valid_q   = 1'b0;
    reg            skid_valid_q = 1'b0;

    wire            mem_has_data  = (cons_bin_q != wptr_bin_r_q);
    wire            out_ready     = !o_rd_valid || i_rd_en;
    wire            out_fire      = o_rd_valid && i_rd_en;
    wire [ADDR_W:0] rptr_bin_p2   = rptr_bin_p1_q + {{ADDR_W{1'b0}}, 1'b1};

    (* keep = "true", KEEP = "TRUE" *) reg rd_rst_loc_q = 1'b1;
    always @(posedge rd_clk) rd_rst_loc_q <= !rd_rst_n;

    generate
        if (EXTRA_OUT_REG == 0) begin : g_pipe3
            wire s0_can_accept = !s0_valid_q || !skid_valid_q;
            wire mem_rd_en     = mem_has_data && s0_can_accept;

            genvar gs;
            for (gs = 0; gs < N_SLICES; gs = gs + 1) begin : g_slice
                (* ram_style = "block" *) reg [63:0] mem [0:DEPTH-1];
                reg [63:0] dout_q      = 64'd0;
                reg [63:0] sl_skid_q   = 64'd0;
                reg [63:0] sl_out_q    = 64'd0;

                always @(posedge wr_clk) begin
                    if (wr_fire)
                        mem[wptr_bin_q[ADDR_W-1:0]] <= i_wr_data[64*gs +: 64];
                end
                always @(posedge rd_clk) begin
                    if (mem_rd_en)
                        dout_q <= mem[cons_bin_q[ADDR_W-1:0]];
                    // Load skid payload whenever skid slot is empty (!skid_valid_q).
                    // sl_skid_q is only observed when skid_valid_q == 1'b1, cutting i_rd_en off the 512-FF CE cone.
                    if (!skid_valid_q)
                        sl_skid_q <= dout_q;
                    // Load output payload whenever output is advancing (!o_rd_valid || i_rd_en).
                    // When neither skid_valid_q nor s0_valid_q is set, o_rd_valid <= 1'b0 so sl_out_q is unused.
                    if (out_ready)
                        sl_out_q <= skid_valid_q ? sl_skid_q : dout_q;
                end
                assign o_rd_data[64*gs +: 64] = sl_out_q;
            end

            always @(posedge rd_clk) begin
                if (rd_rst_loc_q) begin
                    wptr_gray_r1   <= {(ADDR_W+1){1'b0}};
                    wptr_gray_r2   <= {(ADDR_W+1){1'b0}};
                    wptr_g4_r_q    <= {(ADDR_W+1){1'b0}};
                    wptr_bin_r_q   <= {(ADDR_W+1){1'b0}};
                    cons_bin_q     <= {(ADDR_W+1){1'b0}};
                    rptr_bin_q     <= {(ADDR_W+1){1'b0}};
                    rptr_gray_q    <= {(ADDR_W+1){1'b0}};
                    rptr_bin_p1_q  <= {{ADDR_W{1'b0}}, 1'b1};
                    rptr_gray_p1_q <= {{ADDR_W{1'b0}}, 1'b1};
                    s0_valid_q     <= 1'b0;
                    skid_valid_q   <= 1'b0;
                    o_rd_valid     <= 1'b0;
                end else begin
                    wptr_gray_r1 <= wptr_gray_q;
                    wptr_gray_r2 <= wptr_gray_r1;
                    wptr_g4_r_q  <= wptr_gray_r2 ^ (wptr_gray_r2 >> 1) ^ (wptr_gray_r2 >> 2) ^ (wptr_gray_r2 >> 3);
                    wptr_bin_r_q <= wptr_g4_r_q ^ (wptr_g4_r_q >> 4) ^ (wptr_g4_r_q >> 8);

                    if (out_fire) begin
                        rptr_bin_q     <= rptr_bin_p1_q;
                        rptr_gray_q    <= rptr_gray_p1_q;
                        rptr_bin_p1_q  <= rptr_bin_p2;
                        rptr_gray_p1_q <= rptr_bin_p2 ^ (rptr_bin_p2 >> 1);
                    end

                    if (mem_rd_en)
                        cons_bin_q <= cons_bin_q + {{ADDR_W{1'b0}}, 1'b1};

                    // Advance 3-slot pipeline cleanly
                    if (out_ready) begin
                        if (skid_valid_q) begin
                            o_rd_valid   <= 1'b1;
                            skid_valid_q <= 1'b0;
                            s0_valid_q   <= mem_rd_en ? 1'b1 : s0_valid_q;
                        end else if (s0_valid_q) begin
                            o_rd_valid <= 1'b1;
                            s0_valid_q <= mem_rd_en;
                        end else begin
                            o_rd_valid <= 1'b0;
                            s0_valid_q <= mem_rd_en;
                        end
                    end else begin
                        if (s0_valid_q && !skid_valid_q) begin
                            skid_valid_q <= 1'b1;
                            s0_valid_q   <= mem_rd_en;
                        end else if (!s0_valid_q) begin
                            s0_valid_q   <= mem_rd_en;
                        end
                    end
                end
            end
        end else begin : g_pipe4
            // 4-slot pipeline (s0 BRAM -> s1 fabric FDRE -> skid -> out) isolates BRAM Tcko (2.45 ns)
            // without enabling DOA_REG on SDP BRAMs.
            reg  s1_valid_q = 1'b0;
            reg  s1_ready_q = 1'b1;
            wire s0_ready   = !s1_valid_q || s1_ready_q;
            wire mem_rd_en  = mem_has_data && (!s0_valid_q || s0_ready);
            wire s0_fire    = s0_valid_q && s0_ready;
            wire s1_fire    = s1_valid_q && s1_ready_q;

            genvar gs;
            for (gs = 0; gs < N_SLICES; gs = gs + 1) begin : g_slice
                (* ram_style = "block" *) reg [63:0] mem [0:DEPTH-1];
                reg [63:0] dout_q = 64'd0;
                (* keep = "true", KEEP = "TRUE" *) reg [63:0] sl_skid_q = 64'd0;
                (* keep = "true", KEEP = "TRUE" *) reg [63:0] sl_out_q  = 64'd0;

                always @(posedge wr_clk) begin
                    if (wr_fire)
                        mem[wptr_bin_q[ADDR_W-1:0]] <= i_wr_data[64*gs +: 64];
                end
                (* keep = "true", KEEP = "TRUE" *) wire [63:0] br_raw_w = dout_q;
                (* keep = "true", KEEP = "TRUE" *) reg  [63:0] s1_dout_q = 64'd0;
                always @(posedge rd_clk) begin
                    if (mem_rd_en)
                        dout_q <= mem[cons_bin_q[ADDR_W-1:0]];
                    if (s0_fire)
                        s1_dout_q <= br_raw_w;
                    if (!skid_valid_q)
                        sl_skid_q <= s1_dout_q;
                    if (out_ready)
                        sl_out_q <= skid_valid_q ? sl_skid_q : s1_dout_q;
                end
                assign o_rd_data[64*gs +: 64] = sl_out_q;
            end

            always @(posedge rd_clk) begin
                if (rd_rst_loc_q) begin
                    wptr_gray_r1   <= {(ADDR_W+1){1'b0}};
                    wptr_gray_r2   <= {(ADDR_W+1){1'b0}};
                    wptr_g4_r_q    <= {(ADDR_W+1){1'b0}};
                    wptr_bin_r_q   <= {(ADDR_W+1){1'b0}};
                    cons_bin_q     <= {(ADDR_W+1){1'b0}};
                    rptr_bin_q     <= {(ADDR_W+1){1'b0}};
                    rptr_gray_q    <= {(ADDR_W+1){1'b0}};
                    rptr_bin_p1_q  <= {{ADDR_W{1'b0}}, 1'b1};
                    rptr_gray_p1_q <= {{ADDR_W{1'b0}}, 1'b1};
                    s0_valid_q     <= 1'b0;
                    s1_valid_q     <= 1'b0;
                    skid_valid_q   <= 1'b0;
                    s1_ready_q     <= 1'b1;
                    o_rd_valid     <= 1'b0;
                end else begin
                    wptr_gray_r1 <= wptr_gray_q;
                    wptr_gray_r2 <= wptr_gray_r1;
                    wptr_g4_r_q  <= wptr_gray_r2 ^ (wptr_gray_r2 >> 1) ^ (wptr_gray_r2 >> 2) ^ (wptr_gray_r2 >> 3);
                    wptr_bin_r_q <= wptr_g4_r_q ^ (wptr_g4_r_q >> 4) ^ (wptr_g4_r_q >> 8);

                    if (out_fire) begin
                        rptr_bin_q     <= rptr_bin_p1_q;
                        rptr_gray_q    <= rptr_gray_p1_q;
                        rptr_bin_p1_q  <= rptr_bin_p2;
                        rptr_gray_p1_q <= rptr_bin_p2 ^ (rptr_bin_p2 >> 1);
                    end

                    if (mem_rd_en)
                        cons_bin_q <= cons_bin_q + {{ADDR_W{1'b0}}, 1'b1};

                    if (mem_rd_en)
                        s0_valid_q <= 1'b1;
                    else if (s0_ready)
                        s0_valid_q <= 1'b0;

                    if (s0_fire)
                        s1_valid_q <= 1'b1;
                    else if (s1_ready_q)
                        s1_valid_q <= 1'b0;

                    if (skid_valid_q) begin
                        if (i_rd_en) begin
                            skid_valid_q <= 1'b0;
                            s1_ready_q   <= 1'b1;
                        end
                    end else if (o_rd_valid && !i_rd_en) begin
                        if (s1_fire) begin
                            skid_valid_q <= 1'b1;
                            s1_ready_q   <= 1'b0;
                        end
                    end else begin
                        o_rd_valid <= s1_fire;
                    end
                end
            end
        end
    endgenerate
endmodule

// Compute Socket v1 - Native 512-bit ECC DDR3 Burst Async CDC Bridge (comp_clk <-> sys_clk)
// - ENABLE=0 ties off cleanly with 0 LUTs and 0 BRAMs.
// - ENABLE=1 uses 17 RAMB36E1 SDP slices (1 CMD + 8 WDATA + 8 RDATA), 0 RAM32M, 0 SRL.
// - Read-return credit guard guarantees zero overflow regardless of kernel stall duration.
// - 8-bit Gray write-done counter guarantees zero lost wr_done pulses on back-to-back writes.
// - Safe drain/quiescent handshake cleanly gates off traffic before soft reset.
module compute_socket_mem_cdc #(
    parameter integer ENABLE = 1
) (
    input  wire         sys_clk,
    input  wire         sys_rst_n,
    input  wire         comp_clk,
    input  wire         comp_rst_n,

    // Drain / Soft-Reset Coordination (sys_clk domain)
    input  wire         i_drain_req,
    output wire         o_sys_quiescent,

    // Compute-Side Native 512-bit Burst Interface (comp_clk domain)
    input  wire         i_req_valid,
    input  wire         i_req_we,
    input  wire [24:0]  i_req_addr,
    input  wire [511:0] i_req_wdata,
    output wire         o_req_ready,
    output reg          o_wr_done,
    output wire         o_rd_valid,
    output wire [511:0] o_rd_data,
    input  wire         i_rd_ready,

    // Shell-Side DDR3 ECC Subsystem Interface (sys_clk domain)
    output wire         o_sys_en,
    output wire         o_sys_stb,
    output wire         o_sys_we,
    output wire [24:0]  o_sys_addr,
    output wire [511:0] o_sys_wdata,
    input  wire         i_sys_stall,
    input  wire         i_sys_wr_done,
    input  wire         i_sys_rd_valid,
    input  wire [511:0] i_sys_rd_data,
    input  wire [7:0]   i_sys_inflight
);
    generate
        if (ENABLE == 0) begin : g_disabled
            assign o_sys_quiescent = 1'b1;
            assign o_req_ready     = 1'b0;
            assign o_rd_valid      = 1'b0;
            assign o_rd_data       = 512'd0;
            assign o_sys_en        = 1'b0;
            assign o_sys_stb       = 1'b0;
            assign o_sys_we        = 1'b0;
            assign o_sys_addr      = 25'd0;
            assign o_sys_wdata     = 512'd0;
            always @(posedge comp_clk) o_wr_done <= 1'b0;
        end else begin : g_enabled
            // Register i_drain_req locally on sys_clk (cuts cross-region csr_region -> ch0/ch1 wire)
            reg drain_req_s_q = 1'b1;
            always @(posedge sys_clk) begin
                if (!sys_rst_n)
                    drain_req_s_q <= 1'b1;
                else
                    drain_req_s_q <= i_drain_req;
            end

            // Drain synchronization (sys -> comp)
            (* ASYNC_REG = "TRUE" *) reg drain_c1 = 1'b1;
            (* ASYNC_REG = "TRUE" *) reg drain_c2 = 1'b1;
            always @(posedge comp_clk) begin
                if (!comp_rst_n) begin
                    drain_c1 <= 1'b1;
                    drain_c2 <= 1'b1;
                end else begin
                    drain_c1 <= drain_req_s_q;
                    drain_c2 <= drain_c1;
                end
            end

            // 1-bit registered head-arming strobe: o_sys_stb/we/addr/wdata are ALL pure 0-LUT FF Q outputs
            // (u_cmd_fifo and u_wdata_fifo FWFT sl_out_q hold the head entry steady until popped).
            reg sys_stb_q = 1'b0;

            // Flush FIFOs when sys_rst_n low or (drain_req_s_q && !sys_stb_q && i_sys_inflight == 0)
            // Compute-side reset clears pointers cleanly during coordinated soft reset.
            wire fifo_sys_rst_n  = sys_rst_n && !(drain_req_s_q && !sys_stb_q && (i_sys_inflight == 8'd0));
            wire fifo_comp_rst_n = comp_rst_n;

            wire        cmd_wr_full, wdata_wr_full;
            wire [9:0]  cmd_wr_used, wdata_wr_used;
            wire        cmd_rd_valid, wdata_rd_valid;
            wire [63:0] cmd_rd_data;
            wire [511:0] wdata_rd_data;

            // Registered 0-LUT request ready (deasserts at 496 < FULL_THRESH=504 so wr_full_q is
            // guaranteed 0 on every accepted push; breaks i_req_we -> o_req_ready combinational loop).
            reg req_ready_q = 1'b0;
            always @(posedge comp_clk) begin
                if (!comp_rst_n)
                    req_ready_q <= 1'b0;
                else
                    req_ready_q <= !drain_c2 && !cmd_wr_full && !wdata_wr_full &&
                                   (cmd_wr_used < 10'd496) && (wdata_wr_used < 10'd496);
            end
            assign o_req_ready = req_ready_q;
            wire req_fire      = i_req_valid && req_ready_q;
            // 1-cycle registered push: only push_q depends on req_fire; payload captured free-running (0 CE, 0 SR)
            reg          push_q       = 1'b0;
            reg          push_we_q    = 1'b0;
            reg  [24:0]  push_addr_q  = 25'd0;
            reg  [511:0] push_wdata_q = 512'd0;
            always @(posedge comp_clk) begin
                if (!comp_rst_n)
                    push_q <= 1'b0;
                else
                    push_q <= req_fire;
            end
            always @(posedge comp_clk) begin
                push_we_q    <= i_req_we;
                push_addr_q  <= i_req_addr;
                push_wdata_q <= i_req_wdata;
            end
            wire cmd_wr_en     = push_q;
            wire wdata_wr_en   = push_q && push_we_q;

            // Shell-side read-return FIFO & registered credit protection (72 slots margin out of 512)
            wire [9:0]  rd_wr_used;
            wire        rd_wr_full_unused;
            wire        cmd_rd_we   = cmd_rd_data[25];
            wire [24:0] cmd_rd_addr = cmd_rd_data[24:0];
            wire [10:0] rd_proj_used = {1'b0, rd_wr_used} + {3'd0, i_sys_inflight};
            reg         rd_credit_ok_q = 1'b0;
            always @(posedge sys_clk) begin
                if (!fifo_sys_rst_n)
                    rd_credit_ok_q <= 1'b0;
                else
                    rd_credit_ok_q <= (rd_proj_used < 11'd440);
            end

            // Command & Write-Data FIFOs (comp_clk -> sys_clk) -> 1-bit registered strobe arming
            wire cmd_pop;
            wire wdata_pop;
            wire sys_head_ready = !drain_req_s_q && fifo_sys_rst_n && cmd_rd_valid &&
                                  (!cmd_rd_we || wdata_rd_valid) &&
                                  (cmd_rd_we || rd_credit_ok_q);
            wire sys_fire       = sys_stb_q && !i_sys_stall;

            assign cmd_pop   = sys_fire;
            assign wdata_pop = sys_fire && cmd_rd_we;

            always @(posedge sys_clk) begin
                if (!fifo_sys_rst_n || drain_req_s_q) begin
                    sys_stb_q <= 1'b0;
                end else if (sys_fire) begin
                    sys_stb_q <= 1'b0;
                end else if (!sys_stb_q && sys_head_ready) begin
                    sys_stb_q <= 1'b1;
                end
            end

            assign o_sys_en        = !drain_req_s_q;
            assign o_sys_stb       = sys_stb_q;
            assign o_sys_we        = cmd_rd_we;
            assign o_sys_addr      = cmd_rd_addr;
            assign o_sys_wdata     = wdata_rd_data;
            assign o_sys_quiescent = !sys_stb_q && (i_sys_inflight == 8'd0);

            // 1 x RAMB36E1 SDP (64b x 512): {38'd0, we, addr[24:0]}
            sock_async_fifo_sdp #(.N_SLICES(1), .ADDR_W(9)) u_cmd_fifo (
                .wr_clk     (comp_clk),
                .wr_rst_n   (fifo_comp_rst_n),
                .i_wr_en    (cmd_wr_en),
                .i_wr_data  ({38'd0, push_we_q, push_addr_q}),
                .o_wr_full     (cmd_wr_full),
                .o_wr_not_full (),
                .o_wr_used  (cmd_wr_used),
                .rd_clk     (sys_clk),
                .rd_rst_n   (fifo_sys_rst_n),
                .i_rd_en    (cmd_pop),
                .o_rd_valid (cmd_rd_valid),
                .o_rd_data  (cmd_rd_data)
            );

            // 8 x RAMB36E1 SDP (512b x 512)
            sock_async_fifo_sdp #(.N_SLICES(8), .ADDR_W(9)) u_wdata_fifo (
                .wr_clk     (comp_clk),
                .wr_rst_n   (fifo_comp_rst_n),
                .i_wr_en    (wdata_wr_en),
                .i_wr_data  (push_wdata_q),
                .o_wr_full     (wdata_wr_full),
                .o_wr_not_full (),
                .o_wr_used  (wdata_wr_used),
                .rd_clk     (sys_clk),
                .rd_rst_n   (fifo_sys_rst_n),
                .i_rd_en    (wdata_pop),
                .o_rd_valid (wdata_rd_valid),
                .o_rd_data  (wdata_rd_data)
            );

            // 8 x RAMB36E1 SDP (512b x 512): Read-Return FIFO (sys_clk -> comp_clk)
            sock_async_fifo_sdp #(.N_SLICES(8), .ADDR_W(9), .EXTRA_OUT_REG(1)) u_rdata_fifo (
                .wr_clk     (sys_clk),
                .wr_rst_n   (fifo_sys_rst_n),
                .i_wr_en    (i_sys_rd_valid),
                .i_wr_data  (i_sys_rd_data),
                .o_wr_full     (rd_wr_full_unused),
                .o_wr_not_full (),
                .o_wr_used  (rd_wr_used),
                .rd_clk     (comp_clk),
                .rd_rst_n   (fifo_comp_rst_n),
                .i_rd_en    (i_rd_ready),
                .o_rd_valid (o_rd_valid),
                .o_rd_data  (o_rd_data)
            );

            // 8-bit Gray Write-Done Counter CDC (sys_clk -> comp_clk, zero lost pulses)
            reg [7:0] wd_bin_s  = 8'd0;
            reg [7:0] wd_gray_s = 8'd0;
            wire [7:0] wd_bin_s_next = wd_bin_s + 8'd1;
            always @(posedge sys_clk) begin
                if (!fifo_sys_rst_n) begin
                    wd_bin_s  <= 8'd0;
                    wd_gray_s <= 8'd0;
                end else if (i_sys_wr_done) begin
                    wd_bin_s  <= wd_bin_s_next;
                    wd_gray_s <= wd_bin_s_next ^ (wd_bin_s_next >> 1);
                end
            end

            function [7:0] gray2bin8;
                input [7:0] g;
                integer k;
                begin
                    gray2bin8[7] = g[7];
                    for (k = 6; k >= 0; k = k - 1)
                        gray2bin8[k] = gray2bin8[k + 1] ^ g[k];
                end
            endfunction

            (* ASYNC_REG = "TRUE" *) reg [7:0] wd_gray_c1 = 8'd0;
            (* ASYNC_REG = "TRUE" *) reg [7:0] wd_gray_c2 = 8'd0;
            reg [7:0] wd_bin_c_seen = 8'd0;
            reg [7:0] wd_bin_c_emit = 8'd0;
            always @(posedge comp_clk) begin
                if (!fifo_comp_rst_n) begin
                    wd_gray_c1    <= 8'd0;
                    wd_gray_c2    <= 8'd0;
                    wd_bin_c_seen <= 8'd0;
                    wd_bin_c_emit <= 8'd0;
                    o_wr_done     <= 1'b0;
                end else begin
                    wd_gray_c1    <= wd_gray_s;
                    wd_gray_c2    <= wd_gray_c1;
                    wd_bin_c_seen <= gray2bin8(wd_gray_c2);
                    if (wd_bin_c_emit != wd_bin_c_seen) begin
                        wd_bin_c_emit <= wd_bin_c_emit + 8'd1;
                        o_wr_done     <= 1'b1;
                    end else begin
                        o_wr_done     <= 1'b0;
                    end
                end
            end
        end
    endgenerate
endmodule

`default_nettype wire
