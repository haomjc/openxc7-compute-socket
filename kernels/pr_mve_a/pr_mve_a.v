`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - DPR MVE Kernel A (0 BRAM, 0 DSP48E1, step +1).
// Implements canonical Discovery Header, scratchpad, cycle counter, and +1 accumulator.
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

    output wire         o_m0_req_valid,
    output wire         o_m0_req_we,
    output wire [24:0]  o_m0_req_addr,
    output wire [511:0] o_m0_req_wdata,
    input  wire         i_m0_req_ready,
    input  wire         i_m0_wr_done,
    input  wire         i_m0_rd_valid,
    input  wire [511:0] i_m0_rd_data,
    output wire         o_m0_rd_ready,

    output wire         o_m1_req_valid,
    output wire         o_m1_req_we,
    output wire [24:0]  o_m1_req_addr,
    output wire [511:0] o_m1_req_wdata,
    input  wire         i_m1_req_ready,
    input  wire         i_m1_wr_done,
    input  wire         i_m1_rd_valid,
    input  wire [511:0] i_m1_rd_data,
    output wire         o_m1_rd_ready,

    input  wire         i_s_axis_valid,
    input  wire [255:0] i_s_axis_data,
    input  wire [31:0]  i_s_axis_keep,
    input  wire         i_s_axis_last,
    output wire         o_s_axis_ready,
    output wire         o_m_axis_valid,
    output wire [255:0] o_m_axis_data,
    output wire [31:0]  o_m_axis_keep,
    output wire         o_m_axis_last,
    input  wire         i_m_axis_ready
);
    `include "compute_socket_v1_defs.vh"

    localparam [31:0] K_VENDOR_ID = 32'h4F50_454E; // "OPEN"
    localparam [31:0] K_KERNEL_ID = 32'hD0A0_0001; // PR MVE A
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_SELFTEST;
    localparam [31:0] K_CLK_KHZ   = 32'd200_000;
    localparam [31:0] K_ACC_STEP  = 32'd1;

    assign o_m0_req_valid = 1'b0;
    assign o_m0_req_we    = 1'b0;
    assign o_m0_req_addr  = 25'd0;
    assign o_m0_req_wdata = 512'd0;
    assign o_m0_rd_ready  = 1'b1;

    assign o_m1_req_valid = 1'b0;
    assign o_m1_req_we    = 1'b0;
    assign o_m1_req_addr  = 25'd0;
    assign o_m1_req_wdata = 512'd0;
    assign o_m1_rd_ready  = 1'b1;

    assign o_s_axis_ready = 1'b1;
    assign o_m_axis_valid = 1'b0;
    assign o_m_axis_data  = 256'd0;
    assign o_m_axis_keep  = 32'd0;
    assign o_m_axis_last  = 1'b0;

    reg [31:0] scratch_q     = 32'hA0A0_0001;
    reg [31:0] cycle_cnt_q   = 32'd0;
    reg [31:0] acc_q         = 32'd0;
    reg        done_sticky_q = 1'b0;

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack     <= 1'b0;
            o_csr_rdata   <= 32'd0;
            scratch_q     <= 32'hA0A0_0001;
            cycle_cnt_q   <= 32'd0;
            acc_q         <= 32'd0;
            done_sticky_q <= 1'b0;
        end else begin
            o_csr_ack   <= i_csr_req;
            cycle_cnt_q <= cycle_cnt_q + 32'd1;

            if (i_csr_req) begin
                if (i_csr_we) begin
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            if (i_csr_wdata[2]) done_sticky_q <= 1'b0;
                            if (i_csr_wdata[1]) acc_q         <= 32'd0;
                            if (i_csr_wdata[0]) begin
                                acc_q         <= acc_q + K_ACC_STEP;
                                done_sticky_q <= 1'b1;
                            end
                        end
                        SOCK_REG_SCRATCH: scratch_q <= i_csr_wdata;
                        default: ;
                    endcase
                end else begin
                    case (i_csr_addr)
                        SOCK_REG_MAGIC:     o_csr_rdata <= SOCK_MAGIC;
                        SOCK_REG_ABI_VER:   o_csr_rdata <= SOCK_ABI_VER;
                        SOCK_REG_VENDOR_ID: o_csr_rdata <= K_VENDOR_ID;
                        SOCK_REG_KERNEL_ID: o_csr_rdata <= K_KERNEL_ID;
                        SOCK_REG_CAP_FLAGS: o_csr_rdata <= K_CAP_FLAGS;
                        SOCK_REG_CLK_KHZ:   o_csr_rdata <= K_CLK_KHZ;
                        SOCK_REG_STATUS:    o_csr_rdata <= {30'd0, done_sticky_q, 1'b0};
                        SOCK_REG_CYCLE_CNT: o_csr_rdata <= cycle_cnt_q;
                        SOCK_REG_SCRATCH:   o_csr_rdata <= scratch_q;
                        11'h028:            o_csr_rdata <= acc_q;
                        11'h02C:            o_csr_rdata <= K_ACC_STEP;
                        default:            o_csr_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
