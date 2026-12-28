`default_nettype none
`timescale 1ns / 1ps

// Xilinx 7-Series ICAPE2 (ICAP_X0Y1) IPROG MultiBoot controller.
// Must be clocked <= 100 MHz (DS182 F_ICAPCK); driven by 33.333 MHz BUFG divider in Unified SoC.
module icap_multiboot #(
    parameter integer USE_ICAPE2 = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        armed,
    input  wire [31:0] bootaddr,
    output reg         busy,
    output reg         done,
    output reg  [31:0] dbg_last_word,
    output reg         dbg_icap_en
);
    function [7:0] rev8;
        input [7:0] b;
        begin
            rev8 = {b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]};
        end
    endfunction

    function [31:0] bitrev_bytes;
        input [31:0] w;
        begin
            bitrev_bytes = {rev8(w[31:24]), rev8(w[23:16]), rev8(w[15:8]), rev8(w[7:0])};
        end
    endfunction

    reg [31:0] seq [0:10];
    reg [3:0]  idx;
    reg [31:0] icap_din;
    reg        icap_csib;
    reg        icap_rdwrb;
    wire [31:0] icap_dout;

    generate
        if (USE_ICAPE2) begin : g_icap
            (* LOC = "ICAP_X0Y1", KEEP = "TRUE" *)
            ICAPE2 #(
                .ICAP_WIDTH("X32"),
                .SIM_CFG_FILE_NAME("NONE")
            ) u_icap (
                .CLK(clk),
                .CSIB(icap_csib),
                .RDWRB(icap_rdwrb),
                .I(icap_din),
                .O(icap_dout)
            );
        end else begin : g_sim
            assign icap_dout = 32'd0;
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            idx           <= 4'd0;
            busy          <= 1'b0;
            done          <= 1'b0;
            icap_din      <= 32'hFFFFFFFF;
            icap_csib     <= 1'b1;
            icap_rdwrb    <= 1'b1;
            dbg_last_word <= 32'd0;
            dbg_icap_en   <= 1'b0;
        end else begin
            done        <= 1'b0;
            dbg_icap_en <= 1'b0;
            if (start && armed && !busy) begin
                seq[0]  <= bitrev_bytes(32'hFFFFFFFF); // Dummy
                seq[1]  <= bitrev_bytes(32'hAA995566); // Sync
                seq[2]  <= bitrev_bytes(32'h20000000); // NOOP
                seq[3]  <= bitrev_bytes(32'h30020001); // Type 1 Write WBSTAR (1 word)
                seq[4]  <= bitrev_bytes({3'b000, bootaddr[28:0]}); // Warm boot addr
                seq[5]  <= bitrev_bytes(32'h30008001); // Type 1 Write CMD (1 word)
                seq[6]  <= bitrev_bytes(32'h0000000F); // IPROG
                seq[7]  <= bitrev_bytes(32'h20000000); // NOOP
                seq[8]  <= bitrev_bytes(32'h20000000); // NOOP
                seq[9]  <= bitrev_bytes(32'h20000000); // NOOP
                seq[10] <= bitrev_bytes(32'h20000000); // NOOP
                idx        <= 4'd0;
                busy       <= 1'b1;
                icap_csib  <= 1'b1;
                icap_rdwrb <= 1'b1;
            end else if (busy) begin
                icap_din      <= seq[idx];
                icap_csib     <= 1'b0;
                icap_rdwrb    <= 1'b0;
                dbg_last_word <= seq[idx];
                dbg_icap_en   <= 1'b1;
                if (idx == 4'd10) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end else begin
                    idx <= idx + 4'd1;
                end
            end else begin
                icap_csib  <= 1'b1;
                icap_rdwrb <= 1'b1;
            end
        end
    end
endmodule

`default_nettype wire
