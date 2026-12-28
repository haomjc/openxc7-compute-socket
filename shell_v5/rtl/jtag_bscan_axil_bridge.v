`timescale 1ns / 1ps
module jtag_bscan_axil_bridge (
    input  wire        sys_clk,
    input  wire        sys_rst_n,
    output reg         csr_req,
    output reg         csr_we,
    output reg  [11:0] csr_addr,
    output reg  [31:0] csr_wdata,
    input  wire        csr_ack,
    input  wire [31:0] csr_rdata
);
    wire bscan_capture, bscan_shift, bscan_sel, bscan_drck, bscan_tdi, bscan_reset, bscan_update;
    wire bscan_tdo;

    BSCANE2 #(.JTAG_CHAIN(1)) u_bscan (
        .CAPTURE(bscan_capture),
        .DRCK(bscan_drck),
        .RESET(bscan_reset),
        .RUNTEST(),
        .SEL(bscan_sel),
        .SHIFT(bscan_shift),
        .TCK(),
        .TDI(bscan_tdi),
        .TMS(),
        .UPDATE(bscan_update),
        .TDO(bscan_tdo)
    );

    reg [63:0] dr_sr = 64'd0;
    reg [63:0] cmd_latched = 64'd0;
    reg        jtag_req_tog = 1'b0;
    reg        jtag_ack_sync1 = 1'b0, jtag_ack_sync2 = 1'b0;
    reg        sys_ack_tog = 1'b0;
    reg [31:0] sys_rdata_lat = 32'd0;
    reg [15:0] txn_seq = 16'd0;

    assign bscan_tdo = dr_sr[0];

    always @(posedge bscan_drck) begin
        if (bscan_sel) begin
            jtag_ack_sync1 <= sys_ack_tog;
            jtag_ack_sync2 <= jtag_ack_sync1;
            if (bscan_capture) begin
                dr_sr <= {16'hA55A, txn_seq, sys_rdata_lat};
            end else if (bscan_shift) begin
                dr_sr <= {bscan_tdi, dr_sr[63:1]};
            end
        end
    end

    always @(posedge bscan_update or posedge bscan_reset) begin
        if (bscan_reset) begin
            jtag_req_tog <= 1'b0;
        end else if (bscan_sel) begin
            cmd_latched  <= dr_sr;
            jtag_req_tog <= ~jtag_req_tog;
        end
    end

    reg req_sync1 = 1'b0, req_sync2 = 1'b0, req_prev = 1'b0;
    reg busy = 1'b0;
    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            req_sync1     <= 1'b0;
            req_sync2     <= 1'b0;
            req_prev      <= 1'b0;
            busy          <= 1'b0;
            csr_req       <= 1'b0;
            csr_we        <= 1'b0;
            csr_addr      <= 12'd0;
            csr_wdata     <= 32'd0;
            sys_ack_tog   <= 1'b0;
            sys_rdata_lat <= 32'd0;
            txn_seq       <= 16'd0;
        end else begin
            req_sync1 <= jtag_req_tog;
            req_sync2 <= req_sync1;
            if (!busy && (req_sync2 != req_prev)) begin
                req_prev  <= req_sync2;
                busy      <= 1'b1;
                csr_req   <= 1'b1;
                csr_we    <= cmd_latched[63];
                csr_addr  <= cmd_latched[43:32];
                csr_wdata <= cmd_latched[31:0];
            end else if (busy && csr_ack) begin
                busy          <= 1'b0;
                csr_req       <= 1'b0;
                sys_rdata_lat <= csr_rdata;
                txn_seq       <= txn_seq + 16'd1;
                sys_ack_tog   <= ~sys_ack_tog;
            end
        end
    end
endmodule
