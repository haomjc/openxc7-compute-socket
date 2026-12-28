`default_nettype none
`timescale 1ns / 1ps

// Multi-Clock Precision Hardware Frequency Meter (+-0.4 ppm @ 100.000 ms gate)
// & Live 200 MHz Dual-Shadow-LFSR SSO Glitch Detector for YPCB-00338-1P1 Differential Oscillators:
//   - clk_diff0   : AH27 / AH28 (HR Bank 12 SRCC, nominal 200.000 MHz)
//   - clk_diff1   : G25  / G26  (HR Bank 17 SRCC, nominal 200.000 MHz)
//   - clk_pcie250 : J8   / J7   (GTX Quad 116 100 MHz PCIe RefClk -> 250.000 MHz user_clk_out)
// Referenced against ref_clk = 133.333333 MHz controller_clk (from AA28 clk50).
module diff_clk_freq_meter #(
    parameter integer GATE_CYCLES = 13_333_333 // 100.000 ms at 133.333333 MHz -> count * 10 = Hz
) (
    input  wire        ref_clk,
    input  wire        rst_n,
    input  wire        clk_diff0,
    input  wire        clk_diff1,
    input  wire        clk_pcie250,
    input  wire        i_clear_glitch,

    output reg  [15:0] o_gate_seq,
    output reg  [2:0]  o_alive_mask,       // [0]=diff0, [1]=diff1, [2]=pcie250
    output reg  [1:0]  o_glitch_mask,      // [0]=diff0 SSO glitch, [1]=diff1 SSO glitch
    output reg  [31:0] o_diff0_cyc_100ms,
    output reg  [31:0] o_diff1_cyc_100ms,
    output reg  [31:0] o_pcie250_cyc_100ms
);
    // Toggle-CDC clear pulse from ref_clk into differential clock domains
    reg clr_tog_q;
    always @(posedge ref_clk) begin
        if (!rst_n)
            clr_tog_q <= 1'b0;
        else if (i_clear_glitch)
            clr_tog_q <= ~clr_tog_q;
    end

    // -------------------------------------------------------------------------
    // Domain 0: clk_diff0 (AH27 / AH28, HR Bank 12)
    // -------------------------------------------------------------------------
    reg [3:0]  d0_div_q     = 4'd0;
    reg        d0_div_msb_q = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg d0_rst_s1 = 1'b0, d0_rst_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg d0_clr_s1 = 1'b0, d0_clr_s2 = 1'b0;
    reg        d0_clr_prev  = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [15:0] d0_lfsr_a_q = 16'hACE1;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [15:0] d0_lfsr_b_q = 16'hACE1;
    reg        d0_glitch_q  = 1'b0;

    wire [15:0] d0_nxt_a = d0_lfsr_a_q[0] ? ((d0_lfsr_a_q >> 1) ^ 16'hB400) : (d0_lfsr_a_q >> 1);
    wire [15:0] d0_nxt_b = d0_lfsr_b_q[0] ? ((d0_lfsr_b_q >> 1) ^ 16'hB400) : (d0_lfsr_b_q >> 1);

    always @(posedge clk_diff0) begin
        d0_div_q     <= d0_div_q + 4'd1;
        d0_div_msb_q <= d0_div_q[3];

        d0_rst_s1 <= rst_n;
        d0_rst_s2 <= d0_rst_s1;
        d0_clr_s1 <= clr_tog_q;
        d0_clr_s2 <= d0_clr_s1;

        if (!d0_rst_s2 || (d0_clr_s2 != d0_clr_prev)) begin
            d0_clr_prev <= d0_clr_s2;
            d0_lfsr_a_q <= 16'hACE1;
            d0_lfsr_b_q <= 16'hACE1;
            d0_glitch_q <= 1'b0;
        end else begin
            d0_lfsr_a_q <= (d0_lfsr_a_q == 16'd0) ? 16'hACE1 : d0_nxt_a;
            d0_lfsr_b_q <= (d0_lfsr_b_q == 16'd0) ? 16'hACE1 : d0_nxt_b;
            if (d0_lfsr_a_q != d0_lfsr_b_q)
                d0_glitch_q <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Domain 1: clk_diff1 (G25 / G26, HR Bank 17)
    // -------------------------------------------------------------------------
    reg [3:0]  d1_div_q     = 4'd0;
    reg        d1_div_msb_q = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg d1_rst_s1 = 1'b0, d1_rst_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg d1_clr_s1 = 1'b0, d1_clr_s2 = 1'b0;
    reg        d1_clr_prev  = 1'b0;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [15:0] d1_lfsr_a_q = 16'hBEEF;
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) reg [15:0] d1_lfsr_b_q = 16'hBEEF;
    reg        d1_glitch_q  = 1'b0;

    wire [15:0] d1_nxt_a = d1_lfsr_a_q[0] ? ((d1_lfsr_a_q >> 1) ^ 16'hB400) : (d1_lfsr_a_q >> 1);
    wire [15:0] d1_nxt_b = d1_lfsr_b_q[0] ? ((d1_lfsr_b_q >> 1) ^ 16'hB400) : (d1_lfsr_b_q >> 1);

    always @(posedge clk_diff1) begin
        d1_div_q     <= d1_div_q + 4'd1;
        d1_div_msb_q <= d1_div_q[3];

        d1_rst_s1 <= rst_n;
        d1_rst_s2 <= d1_rst_s1;
        d1_clr_s1 <= clr_tog_q;
        d1_clr_s2 <= d1_clr_s1;

        if (!d1_rst_s2 || (d1_clr_s2 != d1_clr_prev)) begin
            d1_clr_prev <= d1_clr_s2;
            d1_lfsr_a_q <= 16'hBEEF;
            d1_lfsr_b_q <= 16'hBEEF;
            d1_glitch_q <= 1'b0;
        end else begin
            d1_lfsr_a_q <= (d1_lfsr_a_q == 16'd0) ? 16'hBEEF : d1_nxt_a;
            d1_lfsr_b_q <= (d1_lfsr_b_q == 16'd0) ? 16'hBEEF : d1_nxt_b;
            if (d1_lfsr_a_q != d1_lfsr_b_q)
                d1_glitch_q <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Domain 2: clk_pcie250 (J8 / J7 -> 250.000 MHz PCIe Gen2 x8 user_clk_out)
    // -------------------------------------------------------------------------
    reg [3:0]  p2_div_q     = 4'd0;
    reg        p2_div_msb_q = 1'b0;
    always @(posedge clk_pcie250) begin
        p2_div_q     <= p2_div_q + 4'd1;
        p2_div_msb_q <= p2_div_q[3];
    end

    // -------------------------------------------------------------------------
    // Reference Domain (133.333333 MHz): 3-FF CDC Sync + 100.000 ms Precision Gate
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg [2:0] m_s1, m_s2;
    reg [2:0]  m_s3;
    (* ASYNC_REG = "TRUE" *) reg [1:0] g_s1, g_s2;

    wire [2:0] edge_hit = m_s2 ^ m_s3; // Each rising or falling edge = exactly 8 source clock cycles

    reg [25:0] gate_cnt_q;
    reg [31:0] acc0_q, acc1_q, acc2_q;

    // Registered gate terminal count: asserted exactly when gate_cnt_q == GATE_CYCLES-1.
    // Four explicit FDRE replicas keep each SR/CE fan-out local (~70 loads each) across Yosys opt_merge.
    wire gate_tc0_q, gate_tc1_q, gate_tc2_q, gate_tcs_q;
    wire gate_tc_d = (gate_cnt_q == (GATE_CYCLES - 2));

    wire [31:0] next_acc0 = acc0_q + (edge_hit[0] ? 32'd8 : 32'd0);
    wire [31:0] next_acc1 = acc1_q + (edge_hit[1] ? 32'd8 : 32'd0);
    wire [31:0] next_acc2 = acc2_q + (edge_hit[2] ? 32'd8 : 32'd0);

    // Block 1: CDC sync and glitch path
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            m_s1          <= 3'd0;
            m_s2          <= 3'd0;
            m_s3          <= 3'd0;
            g_s1          <= 2'd0;
            g_s2          <= 2'd0;
            o_glitch_mask <= 2'd0;
        end else begin
            m_s1          <= {p2_div_msb_q, d1_div_msb_q, d0_div_msb_q};
            m_s2          <= m_s1;
            m_s3          <= m_s2;
            g_s1          <= {d1_glitch_q, d0_glitch_q};
            g_s2          <= g_s1;
            o_glitch_mask <= g_s2;
        end
    end

    // Block 2: gate counter (terminal-count replicas driven by explicit FDREs below)
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            gate_cnt_q <= 26'd0;
        end else begin
            gate_cnt_q <= gate_tcs_q ? 26'd0 : (gate_cnt_q + 26'd1);
        end
    end

`ifdef __ICARUS__
    reg [3:0] gate_tc_r = 4'd0;
    always @(posedge ref_clk) begin
        if (!rst_n) gate_tc_r <= 4'd0;
        else        gate_tc_r <= {4{gate_tc_d}};
    end
    assign {gate_tcs_q, gate_tc2_q, gate_tc1_q, gate_tc0_q} = gate_tc_r;
`else
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_gate_tc0 (.C(ref_clk), .CE(1'b1), .R(!rst_n), .D(gate_tc_d), .Q(gate_tc0_q));
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_gate_tc1 (.C(ref_clk), .CE(1'b1), .R(!rst_n), .D(gate_tc_d), .Q(gate_tc1_q));
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_gate_tc2 (.C(ref_clk), .CE(1'b1), .R(!rst_n), .D(gate_tc_d), .Q(gate_tc2_q));
    (* keep = "true", KEEP = "TRUE", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_gate_tcs (.C(ref_clk), .CE(1'b1), .R(!rst_n), .D(gate_tc_d), .Q(gate_tcs_q));
`endif

    // Block 3a: Channel 0 accumulator and capture register (local gate_tc0_q)
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            acc0_q            <= 32'd0;
            o_diff0_cyc_100ms <= 32'd0;
        end else if (gate_tc0_q) begin
            o_diff0_cyc_100ms <= next_acc0;
            acc0_q            <= 32'd0;
        end else begin
            acc0_q            <= next_acc0;
        end
    end

    // Block 3b: Channel 1 accumulator and capture register (local gate_tc1_q)
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            acc1_q            <= 32'd0;
            o_diff1_cyc_100ms <= 32'd0;
        end else if (gate_tc1_q) begin
            o_diff1_cyc_100ms <= next_acc1;
            acc1_q            <= 32'd0;
        end else begin
            acc1_q            <= next_acc1;
        end
    end

    // Block 3c: Channel 2 (PCIe 250 MHz) accumulator and capture register (local gate_tc2_q)
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            acc2_q              <= 32'd0;
            o_pcie250_cyc_100ms <= 32'd0;
        end else if (gate_tc2_q) begin
            o_pcie250_cyc_100ms <= next_acc2;
            acc2_q              <= 32'd0;
        end else begin
            acc2_q              <= next_acc2;
        end
    end

    // Block 4: gate sequence counter and alive mask (local gate_tcs_q, registered acc*_q)
    always @(posedge ref_clk) begin
        if (!rst_n) begin
            o_gate_seq   <= 16'd0;
            o_alive_mask <= 3'd0;
        end else if (gate_tcs_q) begin
            o_gate_seq   <= o_gate_seq + 16'd1;
            o_alive_mask <= {(acc2_q[31:4] != 28'd0), (acc1_q[31:4] != 28'd0), (acc0_q[31:4] != 28'd0)};
        end
    end
endmodule

`default_nettype wire
