`timescale 1ns/1ps
`default_nettype none
// -----------------------------------------------------------------------------
// wb32_to_native512_rmw_bridge.v
// Pure-FF single 64B (512-bit) write-back + read line buffer bridging a
// 32-bit Wishbone B3/B4 byte-masked slave (classic + incrementing burst) to
// the Compute Socket v1 native 512-bit ECC DDR3 master port.
//
// Resource target: 0 BRAM, 0 RAM32M (pure fabric flip-flops).
// Zero double-ack rule: new WB requests are accepted only when
//   (state_q == ST_IDLE) && i_wb_cyc && i_wb_stb && !o_wb_ack
//   && !(pend_flush_q || pend_inval_q).
// -----------------------------------------------------------------------------
module wb32_to_native512_rmw_bridge #(
    parameter integer ADDR_W = 30
) (
    input  wire              clk,
    input  wire              rst_n,

    // Wishbone B3/B4 Slave (32-bit, byte-masked, classic + burst)
    input  wire              i_wb_cyc,
    input  wire              i_wb_stb,
    input  wire              i_wb_we,
    input  wire [ADDR_W-1:0] i_wb_adr,   // byte_addr[31:2]; [28:4]=25b 64B line, [3:0]=word_idx
    input  wire [31:0]       i_wb_dat_w,
    input  wire [3:0]        i_wb_sel,
    output reg               o_wb_ack,
    output reg  [31:0]       o_wb_dat_r,
    output wire              o_wb_err,

    // Coherence controls
    input  wire              i_flush_req,      // flush dirty line to DDR3
    input  wire              i_invalidate_req, // flush if dirty, then clear line_valid
    output wire              o_busy,
    output wire              o_dirty,

    // Compute Socket v1 Native 512-bit ECC DDR3 Master Port
    output reg               o_m_req_valid,
    output reg               o_m_req_we,
    output reg  [24:0]       o_m_req_addr,
    output reg  [511:0]      o_m_req_wdata,
    input  wire              i_m_req_ready,
    input  wire              i_m_wr_done,
    input  wire              i_m_rd_valid,
    input  wire [511:0]      i_m_rd_data,
    output wire              o_m_rd_ready
);

    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_WB_REQ     = 3'd1;
    localparam [2:0] ST_WB_WAIT    = 3'd2;
    localparam [2:0] ST_RD_REQ     = 3'd3;
    localparam [2:0] ST_RD_WAIT    = 3'd4;
    localparam [2:0] ST_SERVE      = 3'd5;
    localparam [2:0] ST_MAINT_REQ  = 3'd6;
    localparam [2:0] ST_MAINT_WAIT = 3'd7;

    reg [2:0]   state_q;

    // Single 64B (512-bit) line buffer (pure FFs)
    reg [511:0] line_data_q;
    reg [24:0]  line_tag_q;
    reg         line_valid_q;
    reg         line_dirty_q;

    // Latched miss request
    reg         req_we_q;
    reg [24:0]  req_line_q;
    reg [3:0]   req_word_q;
    reg [31:0]  req_wdata_q;
    reg [3:0]   req_sel_q;

    // Sticky coherence maintenance requests
    reg         pend_flush_q;
    reg         pend_inval_q;

    assign o_wb_err     = 1'b0;
    assign o_m_rd_ready = 1'b1;
    assign o_dirty      = line_valid_q && line_dirty_q;
    assign o_busy       = (state_q != ST_IDLE) || pend_flush_q || pend_inval_q;

    wire [24:0] wb_line_addr = i_wb_adr[28:4];
    wire [3:0]  wb_word_idx  = i_wb_adr[3:0];
    wire        wb_hit       = line_valid_q && (line_tag_q == wb_line_addr);
    wire        maint_pend   = pend_flush_q || pend_inval_q;

    // Shared 16:1 32-bit word read mux and byte-masked write merge
    wire [3:0]  act_word_idx = (state_q == ST_SERVE) ? req_word_q  : wb_word_idx;
    wire [31:0] act_wdata    = (state_q == ST_SERVE) ? req_wdata_q : i_wb_dat_w;
    wire [3:0]  act_sel      = (state_q == ST_SERVE) ? req_sel_q   : i_wb_sel;

    reg  [31:0] act_cur_word;
    integer     ri;
    always @(*) begin
        act_cur_word = line_data_q[31:0];
        for (ri = 0; ri < 16; ri = ri + 1) begin
            if (act_word_idx == ri[3:0]) begin
                act_cur_word = line_data_q[ri*32 +: 32];
            end
        end
    end

    wire [31:0] act_new_word = {
        act_sel[3] ? act_wdata[31:24] : act_cur_word[31:24],
        act_sel[2] ? act_wdata[23:16] : act_cur_word[23:16],
        act_sel[1] ? act_wdata[15:8]  : act_cur_word[15:8],
        act_sel[0] ? act_wdata[7:0]   : act_cur_word[7:0]
    };

    integer wi;
    always @(posedge clk) begin
        if (!rst_n) begin
            state_q       <= ST_IDLE;
            line_data_q   <= 512'd0;
            line_tag_q    <= 25'd0;
            line_valid_q  <= 1'b0;
            line_dirty_q  <= 1'b0;
            req_we_q      <= 1'b0;
            req_line_q    <= 25'd0;
            req_word_q    <= 4'd0;
            req_wdata_q   <= 32'd0;
            req_sel_q     <= 4'd0;
            pend_flush_q  <= 1'b0;
            pend_inval_q  <= 1'b0;
            o_wb_ack      <= 1'b0;
            o_wb_dat_r    <= 32'd0;
            o_m_req_valid <= 1'b0;
            o_m_req_we    <= 1'b0;
            o_m_req_addr  <= 25'd0;
            o_m_req_wdata <= 512'd0;
        end else begin
            // Defaults: single-cycle WB ack pulse, sticky coherence latches
            o_wb_ack     <= 1'b0;
            pend_flush_q <= pend_flush_q || i_flush_req;
            pend_inval_q <= pend_inval_q || i_invalidate_req;

            case (state_q)
                ST_IDLE: begin
                    if (!o_wb_ack) begin
                        if (maint_pend) begin
                            if (line_valid_q && line_dirty_q) begin
                                o_m_req_valid <= 1'b1;
                                o_m_req_we    <= 1'b1;
                                o_m_req_addr  <= line_tag_q;
                                o_m_req_wdata <= line_data_q;
                                state_q       <= ST_MAINT_REQ;
                            end else begin
                                if (pend_inval_q) begin
                                    line_valid_q <= 1'b0;
                                end
                                pend_flush_q <= i_flush_req;
                                pend_inval_q <= i_invalidate_req;
                            end
                        end else if (i_wb_cyc && i_wb_stb) begin
                            if (wb_hit) begin
                                if (i_wb_we) begin
                                    for (wi = 0; wi < 16; wi = wi + 1) begin
                                        if (act_word_idx == wi[3:0]) begin
                                            line_data_q[wi*32 +: 32] <= act_new_word;
                                        end
                                    end
                                    if (|i_wb_sel) begin
                                        line_dirty_q <= 1'b1;
                                    end
                                    o_wb_dat_r <= act_cur_word;
                                end else begin
                                    o_wb_dat_r <= act_cur_word;
                                end
                                o_wb_ack <= 1'b1;
                            end else begin
                                req_we_q    <= i_wb_we;
                                req_line_q  <= wb_line_addr;
                                req_word_q  <= wb_word_idx;
                                req_wdata_q <= i_wb_dat_w;
                                req_sel_q   <= i_wb_sel;
                                if (line_valid_q && line_dirty_q) begin
                                    o_m_req_valid <= 1'b1;
                                    o_m_req_we    <= 1'b1;
                                    o_m_req_addr  <= line_tag_q;
                                    o_m_req_wdata <= line_data_q;
                                    state_q       <= ST_WB_REQ;
                                end else begin
                                    o_m_req_valid <= 1'b1;
                                    o_m_req_we    <= 1'b0;
                                    o_m_req_addr  <= wb_line_addr;
                                    o_m_req_wdata <= 512'd0;
                                    state_q       <= ST_RD_REQ;
                                end
                            end
                        end
                    end
                end

                ST_WB_REQ: begin
                    if (i_m_req_ready) begin
                        o_m_req_valid <= 1'b0;
                        state_q       <= ST_WB_WAIT;
                    end
                end

                ST_WB_WAIT: begin
                    if (i_m_wr_done) begin
                        line_dirty_q  <= 1'b0;
                        o_m_req_valid <= 1'b1;
                        o_m_req_we    <= 1'b0;
                        o_m_req_addr  <= req_line_q;
                        o_m_req_wdata <= 512'd0;
                        state_q       <= ST_RD_REQ;
                    end
                end

                ST_RD_REQ: begin
                    if (i_m_req_ready) begin
                        o_m_req_valid <= 1'b0;
                        state_q       <= ST_RD_WAIT;
                    end
                end

                ST_RD_WAIT: begin
                    if (i_m_rd_valid) begin
                        line_data_q  <= i_m_rd_data;
                        line_tag_q   <= req_line_q;
                        line_valid_q <= 1'b1;
                        line_dirty_q <= 1'b0;
                        state_q      <= ST_SERVE;
                    end
                end

                ST_SERVE: begin
                    if (req_we_q) begin
                        for (wi = 0; wi < 16; wi = wi + 1) begin
                            if (act_word_idx == wi[3:0]) begin
                                line_data_q[wi*32 +: 32] <= act_new_word;
                            end
                        end
                        if (|req_sel_q) begin
                            line_dirty_q <= 1'b1;
                        end
                        o_wb_dat_r <= act_cur_word;
                    end else begin
                        o_wb_dat_r <= act_cur_word;
                    end
                    o_wb_ack <= 1'b1;
                    state_q  <= ST_IDLE;
                end

                ST_MAINT_REQ: begin
                    if (i_m_req_ready) begin
                        o_m_req_valid <= 1'b0;
                        state_q       <= ST_MAINT_WAIT;
                    end
                end

                ST_MAINT_WAIT: begin
                    if (i_m_wr_done) begin
                        line_dirty_q <= 1'b0;
                        if (pend_inval_q) begin
                            line_valid_q <= 1'b0;
                        end
                        pend_flush_q <= i_flush_req;
                        pend_inval_q <= i_invalidate_req;
                        state_q      <= ST_IDLE;
                    end
                end

                default: begin
                    o_m_req_valid <= 1'b0;
                    state_q       <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
`default_nettype wire
