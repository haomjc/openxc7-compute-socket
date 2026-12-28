`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Asynchronous CSR Portal (sys_clk <-> comp_clk)
// - 4-phase toggle handshake with ASYNC_REG 2-FF synchronizers
// - Fast-reject when in soft reset / drain (returns 32'hDEAD_50C1)
// - Hardware timeout watchdog (returns 32'hDEAD_50C0 and latches sticky lock until soft_rst)
// - Generates synchronized comp_rst_n gated on sys_rst_n && !i_soft_rst && i_mem_quiescent
module compute_socket_csr_cdc #(
    parameter integer TIMEOUT_CYCLES = 1024
) (
    input  wire        sys_clk,
    input  wire        sys_rst_n,
    input  wire        i_soft_rst,
    input  wire        i_clr_sticky,
    input  wire        i_mem_quiescent,

    // Shell CSR side (sys_clk)
    input  wire        i_sys_req,
    input  wire        i_sys_we,
    input  wire [10:0] i_sys_addr,
    input  wire [31:0] i_sys_wdata,
    output reg         o_sys_ack,
    output reg  [31:0] o_sys_rdata,

    // Supervisor telemetry (sys_clk)
    output wire        o_comp_clk_alive,
    output wire        o_comp_rst_active,
    output reg         o_timeout_sticky,

    // Compute kernel CSR side (comp_clk)
    input  wire        comp_clk,
    output wire        o_comp_rst_n,
    output reg         o_comp_req,
    output reg         o_comp_we,
    output reg  [10:0] o_comp_addr,
    output reg  [31:0] o_comp_wdata,
    input  wire        i_comp_ack,
    input  wire [31:0] i_comp_rdata
);
    localparam integer TO_W = $clog2(TIMEOUT_CYCLES + 1);

    // -------------------------------------------------------------------------
    // Reset release control (sys_clk -> comp_clk)
    // Hold compute side in reset while sys_rst_n low, soft_rst asserted, or
    // waiting for memory drain on soft_rst request.
    // -------------------------------------------------------------------------
    // Hold compute side in reset while sys_rst_n low or soft_rst asserted, and do
    // not release reset until memory channels are quiescent. Never re-assert reset
    // during normal operation when in-flight memory traffic makes i_mem_quiescent low.
    reg  comp_rst_n_sys_q   = 1'b0;

    always @(posedge sys_clk) begin
        if (!sys_rst_n)
            comp_rst_n_sys_q <= 1'b0;
        else if (i_soft_rst)
            comp_rst_n_sys_q <= 1'b0;
        else if (i_mem_quiescent)
            comp_rst_n_sys_q <= 1'b1;
    end

    (* ASYNC_REG = "TRUE" *) reg comp_rst_sync1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg comp_rst_sync2 = 1'b0;
    always @(posedge comp_clk) begin
        if (!comp_rst_n_sys_q) begin
            comp_rst_sync1 <= 1'b0;
            comp_rst_sync2 <= 1'b0;
        end else begin
            comp_rst_sync1 <= 1'b1;
            comp_rst_sync2 <= comp_rst_sync1;
        end
    end
    assign o_comp_rst_n = comp_rst_sync2;

    // Reflect actual synchronized compute reset back to sys_clk for status reporting
    (* ASYNC_REG = "TRUE" *) reg comp_rst_ack_s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg comp_rst_ack_s2 = 1'b0;
    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            comp_rst_ack_s1 <= 1'b0;
            comp_rst_ack_s2 <= 1'b0;
        end else begin
            comp_rst_ack_s1 <= comp_rst_sync2;
            comp_rst_ack_s2 <= comp_rst_ack_s1;
        end
    end
    assign o_comp_rst_active = !comp_rst_ack_s2;

    // Heartbeat toggle on comp_clk -> edge detector on sys_clk
    reg [7:0] hb_cnt_c = 8'd0;
    reg       hb_tog_c = 1'b0;
    always @(posedge comp_clk) begin
        hb_cnt_c <= hb_cnt_c + 8'd1;
        if (hb_cnt_c == 8'hFF)
            hb_tog_c <= ~hb_tog_c;
    end

    (* ASYNC_REG = "TRUE" *) reg hb_s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg hb_s2 = 1'b0;
    reg hb_prev_s  = 1'b0;
    reg hb_alive_s = 1'b0;
    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            hb_s1      <= 1'b0;
            hb_s2      <= 1'b0;
            hb_prev_s  <= 1'b0;
            hb_alive_s <= 1'b0;
        end else begin
            hb_s1 <= hb_tog_c;
            hb_s2 <= hb_s1;
            if (hb_s2 != hb_prev_s) begin
                hb_prev_s  <= hb_s2;
                hb_alive_s <= 1'b1;
            end
        end
    end
    assign o_comp_clk_alive = hb_alive_s;

    // -------------------------------------------------------------------------
    // Shell-side FSM (sys_clk)
    // -------------------------------------------------------------------------
    localparam [1:0] S_IDLE = 2'd0;
    localparam [1:0] S_WAIT = 2'd1;
    localparam [1:0] S_LOCK = 2'd2;

    reg [1:0]      s_state_q = S_IDLE;
    reg            req_tog_s = 1'b0;
    reg            req_we_s  = 1'b0;
    reg [10:0]     req_ad_s  = 11'd0;
    reg [31:0]     req_wd_s  = 32'd0;
    reg [TO_W-1:0] to_cnt_q  = {TO_W{1'b0}};

    reg            ack_tog_c = 1'b0;
    reg [31:0]     ack_rd_c  = 32'd0;

    (* ASYNC_REG = "TRUE" *) reg ack_tog_s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg ack_tog_s2 = 1'b0;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            s_state_q        <= S_IDLE;
            req_tog_s        <= 1'b0;
            req_we_s         <= 1'b0;
            req_ad_s         <= 11'd0;
            req_wd_s         <= 32'd0;
            to_cnt_q         <= {TO_W{1'b0}};
            ack_tog_s1       <= 1'b0;
            ack_tog_s2       <= 1'b0;
            o_sys_ack        <= 1'b0;
            o_sys_rdata      <= 32'd0;
            o_timeout_sticky <= 1'b0;
        end else begin
            o_sys_ack  <= 1'b0;
            ack_tog_s1 <= ack_tog_c;
            ack_tog_s2 <= ack_tog_s1;

            if (i_clr_sticky)
                o_timeout_sticky <= 1'b0;

            if (i_soft_rst) begin
                // Reset handshake state while compute side resets; fast-reject incoming reqs
                s_state_q  <= S_IDLE;
                req_tog_s  <= 1'b0;
                to_cnt_q   <= {TO_W{1'b0}};
                ack_tog_s1 <= 1'b0;
                ack_tog_s2 <= 1'b0;
                if (i_sys_req) begin
                    o_sys_ack   <= 1'b1;
                    o_sys_rdata <= 32'hDEAD_50C1;
                end
            end else begin
                case (s_state_q)
                    S_IDLE: begin
                        if (i_sys_req) begin
                            if (!comp_rst_n_sys_q || !comp_rst_ack_s2) begin
                                o_sys_ack   <= 1'b1;
                                o_sys_rdata <= 32'hDEAD_50C1;
                            end else begin
                                req_we_s  <= i_sys_we;
                                req_ad_s  <= i_sys_addr;
                                req_wd_s  <= i_sys_wdata;
                                req_tog_s <= ~req_tog_s;
                                to_cnt_q  <= {TO_W{1'b0}};
                                s_state_q <= S_WAIT;
                            end
                        end
                    end

                    S_WAIT: begin
                        if (ack_tog_s2 == req_tog_s) begin
                            o_sys_ack   <= 1'b1;
                            o_sys_rdata <= ack_rd_c;
                            s_state_q   <= S_IDLE;
                        end else if (to_cnt_q == (TIMEOUT_CYCLES - 1)) begin
                            o_sys_ack        <= 1'b1;
                            o_sys_rdata      <= 32'hDEAD_50C0;
                            o_timeout_sticky <= 1'b1;
                            s_state_q        <= S_LOCK;
                        end else begin
                            to_cnt_q <= to_cnt_q + {{(TO_W-1){1'b0}}, 1'b1};
                        end
                    end

                    S_LOCK: begin
                        // Stay locked until soft_rst cleans both clock domains
                        if (i_sys_req) begin
                            o_sys_ack   <= 1'b1;
                            o_sys_rdata <= 32'hDEAD_50C0;
                        end
                    end

                    default: s_state_q <= S_IDLE;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Compute-side FSM (comp_clk)
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg req_tog_c1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg req_tog_c2 = 1'b0;
    reg req_tog_c3 = 1'b0;
    reg c_busy_q   = 1'b0;

    always @(posedge comp_clk) begin
        if (!comp_rst_sync2) begin
            req_tog_c1   <= 1'b0;
            req_tog_c2   <= 1'b0;
            req_tog_c3   <= 1'b0;
            c_busy_q     <= 1'b0;
            ack_tog_c    <= 1'b0;
            ack_rd_c     <= 32'd0;
            o_comp_req   <= 1'b0;
            o_comp_we    <= 1'b0;
            o_comp_addr  <= 11'd0;
            o_comp_wdata <= 32'd0;
        end else begin
            req_tog_c1 <= req_tog_s;
            req_tog_c2 <= req_tog_c1;
            req_tog_c3 <= req_tog_c2;
            o_comp_req <= 1'b0;

            if (!c_busy_q && (req_tog_c2 != req_tog_c3)) begin
                o_comp_req   <= 1'b1;
                o_comp_we    <= req_we_s;
                o_comp_addr  <= req_ad_s;
                o_comp_wdata <= req_wd_s;
                c_busy_q     <= 1'b1;
            end else if (c_busy_q && i_comp_ack) begin
                ack_rd_c  <= i_comp_rdata;
                ack_tog_c <= req_tog_c2;
                c_busy_q  <= 1'b0;
            end
        end
    end
endmodule

`default_nettype wire
