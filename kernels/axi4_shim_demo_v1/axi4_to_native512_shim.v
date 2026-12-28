`default_nettype none
`timescale 1ps / 1ps

// Tier-1 Reusable Protocol Shim: AXI4 128-bit Master <-> Compute Socket v1 Native 512-bit Burst
// Supports 64B-aligned INCR bursts where (len + 1) is a multiple of 4 beats (16B/beat -> 64B/burst).
// Lets third-party open-source AXI4 cores plug into Compute Socket v1 without modifying Shell RTL.
module axi4_to_native512_shim (
    input  wire         clk,
    input  wire         rst_n,

    // AXI4 128-bit Slave Port (connected to AXI4 Master kernel)
    input  wire [30:0]  s_axi_awaddr,
    input  wire [7:0]   s_axi_awlen,
    input  wire [2:0]   s_axi_awsize,
    input  wire [1:0]   s_axi_awburst,
    input  wire         s_axi_awvalid,
    output wire         s_axi_awready,

    input  wire [127:0] s_axi_wdata,
    input  wire [15:0]  s_axi_wstrb,
    input  wire         s_axi_wlast,
    input  wire         s_axi_wvalid,
    output wire         s_axi_wready,

    output reg  [1:0]   s_axi_bresp,
    output reg          s_axi_bvalid,
    input  wire         s_axi_bready,

    input  wire [30:0]  s_axi_araddr,
    input  wire [7:0]   s_axi_arlen,
    input  wire [2:0]   s_axi_arsize,
    input  wire [1:0]   s_axi_arburst,
    input  wire         s_axi_arvalid,
    output wire         s_axi_arready,

    output wire [127:0] s_axi_rdata,
    output wire [1:0]   s_axi_rresp,
    output wire         s_axi_rlast,
    output wire         s_axi_rvalid,
    input  wire         s_axi_rready,

    // Compute Socket v1 Native 512-bit Burst Master Port
    output wire         o_m_req_valid,
    output wire         o_m_req_we,
    output wire [24:0]  o_m_req_addr,
    output wire [511:0] o_m_req_wdata,
    input  wire         i_m_req_ready,
    input  wire         i_m_wr_done,
    input  wire         i_m_rd_valid,
    input  wire [511:0] i_m_rd_data,
    output wire         o_m_rd_ready
);
    // Write channel: pack 4 x 128-bit beats into 1 x 512-bit burst
    reg        wr_active_q  = 1'b0;
    reg [24:0] wr_addr_q    = 25'd0;
    reg [6:0]  wr_bursts_q  = 7'd0; // bursts remaining to issue (1..64)
    reg [6:0]  wr_done_rem_q = 7'd0;
    reg [1:0]  wbeat_idx_q  = 2'd0;
    reg [383:0] wbuf_lo_q   = 384'd0;
    reg        wr_send_q    = 1'b0;
    reg [511:0] wr_data512_q = 512'd0;
    reg        wr_wait_b_q  = 1'b0;

    // Read channel: issue 512-bit burst requests & unpack into 4 x 128-bit R beats
    reg        rd_active_q  = 1'b0;
    reg [24:0] rd_addr_q    = 25'd0;
    reg [6:0]  rd_req_rem_q = 7'd0;
    reg [6:0]  rd_rsp_rem_q = 7'd0;
    reg        rd_hold_v_q  = 1'b0;
    reg [511:0] rd_hold_q   = 512'd0;
    reg [1:0]  rbeat_idx_q  = 2'd0;

    assign s_axi_awready = !wr_active_q && !wr_send_q && !s_axi_bvalid && !wr_wait_b_q;
    assign s_axi_wready  = wr_active_q && !wr_send_q && (wr_bursts_q != 7'd0);

    assign s_axi_arready = !rd_active_q && !rd_hold_v_q;

    // Arbitrate native 512-bit request port (writes take priority over reads)
    wire wr_req_want = wr_send_q;
    wire rd_req_want = rd_active_q && (rd_req_rem_q != 7'd0);

    assign o_m_req_valid = wr_req_want || rd_req_want;
    assign o_m_req_we    = wr_req_want;
    assign o_m_req_addr  = wr_req_want ? wr_addr_q : rd_addr_q;
    assign o_m_req_wdata = wr_data512_q;

    wire wr_req_fire = wr_req_want && i_m_req_ready;
    wire rd_req_fire = !wr_req_want && rd_req_want && i_m_req_ready;

    // Unpack 512-bit read return into 4 x 128-bit AXI R beats
    assign o_m_rd_ready = rd_active_q && !rd_hold_v_q;
    assign s_axi_rvalid = rd_hold_v_q;
    assign s_axi_rresp  = 2'b00;
    assign s_axi_rdata  = rd_hold_q[128*rbeat_idx_q +: 128];
    assign s_axi_rlast  = rd_hold_v_q && (rbeat_idx_q == 2'd3) && (rd_rsp_rem_q == 7'd1);

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_active_q   <= 1'b0;
            wr_addr_q     <= 25'd0;
            wr_bursts_q   <= 7'd0;
            wr_done_rem_q <= 7'd0;
            wbeat_idx_q   <= 2'd0;
            wbuf_lo_q     <= 384'd0;
            wr_send_q     <= 1'b0;
            wr_data512_q  <= 512'd0;
            wr_wait_b_q   <= 1'b0;
            s_axi_bresp   <= 2'b00;
            s_axi_bvalid  <= 1'b0;
            rd_active_q   <= 1'b0;
            rd_addr_q     <= 25'd0;
            rd_req_rem_q  <= 7'd0;
            rd_rsp_rem_q  <= 7'd0;
            rd_hold_v_q   <= 1'b0;
            rd_hold_q     <= 512'd0;
            rbeat_idx_q   <= 2'd0;
        end else begin
            // Write FSM
            if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;

            if (s_axi_awvalid && s_axi_awready) begin
                wr_active_q   <= 1'b1;
                wr_addr_q     <= s_axi_awaddr[30:6];
                wr_bursts_q   <= ({1'b0, s_axi_awlen} >> 2) + 7'd1;
                wr_done_rem_q <= ({1'b0, s_axi_awlen} >> 2) + 7'd1;
                wbeat_idx_q   <= 2'd0;
                wr_wait_b_q   <= 1'b1;
            end

            if (s_axi_wvalid && s_axi_wready) begin
                case (wbeat_idx_q)
                    2'd0: begin wbuf_lo_q[127:0]   <= s_axi_wdata; wbeat_idx_q <= 2'd1; end
                    2'd1: begin wbuf_lo_q[255:128] <= s_axi_wdata; wbeat_idx_q <= 2'd2; end
                    2'd2: begin wbuf_lo_q[383:256] <= s_axi_wdata; wbeat_idx_q <= 2'd3; end
                    2'd3: begin
                        wr_data512_q <= {s_axi_wdata, wbuf_lo_q};
                        wr_send_q    <= 1'b1;
                        wbeat_idx_q  <= 2'd0;
                        wr_bursts_q  <= wr_bursts_q - 7'd1;
                    end
                endcase
            end

            if (wr_req_fire) begin
                wr_send_q <= 1'b0;
                wr_addr_q <= wr_addr_q + 25'd1;
                if (wr_bursts_q == 7'd0)
                    wr_active_q <= 1'b0;
            end

            if (wr_wait_b_q && i_m_wr_done) begin
                if (wr_done_rem_q == 7'd1) begin
                    wr_done_rem_q <= 7'd0;
                    wr_wait_b_q   <= 1'b0;
                    s_axi_bresp   <= 2'b00;
                    s_axi_bvalid  <= 1'b1;
                end else begin
                    wr_done_rem_q <= wr_done_rem_q - 7'd1;
                end
            end

            // Read FSM
            if (s_axi_arvalid && s_axi_arready) begin
                rd_active_q  <= 1'b1;
                rd_addr_q    <= s_axi_araddr[30:6];
                rd_req_rem_q <= ({1'b0, s_axi_arlen} >> 2) + 7'd1;
                rd_rsp_rem_q <= ({1'b0, s_axi_arlen} >> 2) + 7'd1;
                rbeat_idx_q  <= 2'd0;
            end

            if (rd_req_fire) begin
                rd_addr_q    <= rd_addr_q + 25'd1;
                rd_req_rem_q <= rd_req_rem_q - 7'd1;
            end

            if (i_m_rd_valid && o_m_rd_ready) begin
                rd_hold_q   <= i_m_rd_data;
                rd_hold_v_q <= 1'b1;
                rbeat_idx_q <= 2'd0;
            end else if (s_axi_rvalid && s_axi_rready) begin
                if (rbeat_idx_q == 2'd3) begin
                    rd_hold_v_q <= 1'b0;
                    rbeat_idx_q <= 2'd0;
                    if (rd_rsp_rem_q == 7'd1) begin
                        rd_rsp_rem_q <= 7'd0;
                        rd_active_q  <= 1'b0;
                    end else begin
                        rd_rsp_rem_q <= rd_rsp_rem_q - 7'd1;
                    end
                end else begin
                    rbeat_idx_q <= rbeat_idx_q + 2'd1;
                end
            end
        end
    end
endmodule

`default_nettype wire
