`default_nettype none
`timescale 1ps / 1ps

// =============================================================================
// pcie_cfg_dcmd_restore.v
// Strictly-scoped UG477 cfg_mgmt writer restoring PCIe Capability Device Control
// (PCIE_BASE_PTR=8'h60, +0x08=8'h68 -> DW address 10'h01A, byte_en=4'b0011).
//
// Clock & CDC Contract:
//   - Runs entirely in user_clk (250 MHz user_clk_out) with active-low user_rst_n.
//   - controller_clk MUST drive and hold i_req_dcmd steady BEFORE toggling
//     i_req_tog, and keep i_req_dcmd steady until o_done_tog acknowledges the
//     transaction (so the multi-cycle static bus is safe to sample on req_s2).
//   - o_busy, o_done_tog, and o_timeout_tog are registered in user_clk; callers
//     in controller_clk must synchronize them with 2-FF synchronizers.
//
// Safety Guarantees:
//   - dwaddr  hardwired to 10'h01A (Device Control / Device Status dword).
//   - byte_en hardwired to 4'b0011 (lower 16 bits ONLY; upper 16-bit RW1C
//     Device Status bits are never written).
//   - di[31:16] hardwired to 16'h0000; di[15] (reserved) masked to 1'b0.
//   - rd_en hardwired to 1'b0.
//   - UG477 handshake: asserts o_cfg_mgmt_wr_en continuously HIGH until
//     i_cfg_mgmt_rd_wr_done is sampled HIGH or 64-cycle watchdog expires.
// =============================================================================
module pcie_cfg_dcmd_restore #(
    parameter integer WDOG_CYCLES = 64
) (
    input  wire        user_clk,
    input  wire        user_rst_n,
    input  wire        i_req_tog,
    input  wire [15:0] i_req_dcmd,
    input  wire        i_cfg_mgmt_rd_wr_done,

    output reg         o_busy,
    output reg         o_done_tog,
    output reg         o_timeout_tog,
    output wire [31:0] o_cfg_mgmt_di,
    output wire [3:0]  o_cfg_mgmt_byte_en,
    output wire [9:0]  o_cfg_mgmt_dwaddr,
    output reg         o_cfg_mgmt_wr_en,
    output wire        o_cfg_mgmt_rd_en
);
    localparam [9:0] DEV_CTL_DWADDR = 10'h01A; // (0x60 + 0x08) >> 2
    localparam [5:0] WDOG_LAST      = (WDOG_CYCLES > 1) ? (WDOG_CYCLES - 1) : 6'd0;

    (* ASYNC_REG = "TRUE" *) reg req_s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg req_s2 = 1'b0;
    reg        req_prev       = 1'b0;
    reg [14:0] latched_dcmd_q = 15'd0;
    reg [5:0]  wdog_cnt_q     = 6'd0;

    assign o_cfg_mgmt_dwaddr  = DEV_CTL_DWADDR;
    assign o_cfg_mgmt_byte_en = 4'b0011;
    assign o_cfg_mgmt_di      = {16'h0000, 1'b0, latched_dcmd_q};
    assign o_cfg_mgmt_rd_en   = 1'b0;

    wire req_edge = (req_s2 != req_prev);

    always @(posedge user_clk) begin
        if (!user_rst_n) begin
            req_s1           <= 1'b0;
            req_s2           <= 1'b0;
            req_prev         <= 1'b0;
            o_busy           <= 1'b0;
            o_done_tog       <= 1'b0;
            o_timeout_tog    <= 1'b0;
            o_cfg_mgmt_wr_en <= 1'b0;
            latched_dcmd_q   <= 15'd0;
            wdog_cnt_q       <= 6'd0;
        end else begin
            req_s1 <= i_req_tog;
            req_s2 <= req_s1;

            if (!o_busy) begin
                o_cfg_mgmt_wr_en <= 1'b0;
                wdog_cnt_q       <= 6'd0;
                if (req_edge) begin
                    req_prev         <= req_s2;
                    latched_dcmd_q   <= i_req_dcmd[14:0];
                    o_busy           <= 1'b1;
                    o_cfg_mgmt_wr_en <= 1'b1;
                end
            end else begin
                if (i_cfg_mgmt_rd_wr_done) begin
                    o_cfg_mgmt_wr_en <= 1'b0;
                    o_busy           <= 1'b0;
                    o_done_tog       <= ~o_done_tog;
                    wdog_cnt_q       <= 6'd0;
                end else if (wdog_cnt_q == WDOG_LAST) begin
                    o_cfg_mgmt_wr_en <= 1'b0;
                    o_busy           <= 1'b0;
                    o_timeout_tog    <= ~o_timeout_tog;
                    o_done_tog       <= ~o_done_tog;
                    wdog_cnt_q       <= 6'd0;
                end else begin
                    wdog_cnt_q       <= wdog_cnt_q + 6'd1;
                end
            end
        end
    end
endmodule

`default_nettype wire
