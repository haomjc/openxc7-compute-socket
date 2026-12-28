`default_nettype none
`timescale 1ps / 1ps

// Full 3-kernel concurrent BFM simulation for Compute Socket v2 (combo_3k_v2):
//   Slot 0 (0x100): vec_mac_512_v1       (CH0+CH1 512-bit DDR3, 48 DSP48E1)
//   Slot 1 (0x200): stream_xform_256_v1  (AXIS-256, 16 DSP48E1)
//   Slot 2 (0x300): opentpu_mxu_v1       (AXIS-256, 32 DSP48E1)
module tb_socket_v2_combo;
    `include "compute_socket_v1_defs.vh"
    `include "socket_v2_defs.vh"

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #2500 clk = ~clk; // 200 MHz

    reg         csr_req = 1'b0, csr_we = 1'b0;
    reg  [10:0] csr_addr = 11'd0;
    reg  [31:0] csr_wdata = 32'd0;
    wire        csr_ack;
    wire [31:0] csr_rdata;

    wire         m0_req_valid, m0_req_we, m0_rd_ready;
    wire [24:0]  m0_req_addr;
    wire [511:0] m0_req_wdata;
    reg          m0_req_ready = 1'b1, m0_wr_done = 1'b0, m0_rd_valid = 1'b0;
    reg  [511:0] m0_rd_data = 512'd0;

    wire         m1_req_valid, m1_req_we, m1_rd_ready;
    wire [24:0]  m1_req_addr;
    wire [511:0] m1_req_wdata;
    reg          m1_req_ready = 1'b1, m1_wr_done = 1'b0, m1_rd_valid = 1'b0;
    reg  [511:0] m1_rd_data = 512'd0;

    reg          s_axis_valid = 1'b0, s_axis_last = 1'b0;
    reg  [255:0] s_axis_data = 256'd0;
    reg  [31:0]  s_axis_keep = 32'hFFFF_FFFF;
    wire         s_axis_ready;

    wire         m_axis_valid, m_axis_last;
    wire [255:0] m_axis_data;
    wire [31:0]  m_axis_keep;
    reg          m_axis_ready = 1'b1;

    compute_kernel_top dut (
        .clk(clk), .rst_n(rst_n),
        .i_csr_req(csr_req), .i_csr_we(csr_we), .i_csr_addr(csr_addr), .i_csr_wdata(csr_wdata),
        .o_csr_ack(csr_ack), .o_csr_rdata(csr_rdata),
        .o_m0_req_valid(m0_req_valid), .o_m0_req_we(m0_req_we), .o_m0_req_addr(m0_req_addr), .o_m0_req_wdata(m0_req_wdata),
        .i_m0_req_ready(m0_req_ready), .i_m0_wr_done(m0_wr_done), .i_m0_rd_valid(m0_rd_valid), .i_m0_rd_data(m0_rd_data), .o_m0_rd_ready(m0_rd_ready),
        .o_m1_req_valid(m1_req_valid), .o_m1_req_we(m1_req_we), .o_m1_req_addr(m1_req_addr), .o_m1_req_wdata(m1_req_wdata),
        .i_m1_req_ready(m1_req_ready), .i_m1_wr_done(m1_wr_done), .i_m1_rd_valid(m1_rd_valid), .i_m1_rd_data(m1_rd_data), .o_m1_rd_ready(m1_rd_ready),
        .i_s_axis_valid(s_axis_valid), .i_s_axis_data(s_axis_data), .i_s_axis_keep(s_axis_keep), .i_s_axis_last(s_axis_last), .o_s_axis_ready(s_axis_ready),
        .o_m_axis_valid(m_axis_valid), .o_m_axis_data(m_axis_data), .o_m_axis_keep(m_axis_keep), .o_m_axis_last(m_axis_last), .i_m_axis_ready(m_axis_ready)
    );

    // Lightweight CH0/CH1 DDR3 models (in-order FIFO queues)
    reg [511:0] ddr0 [0:127];
    reg [511:0] ddr1 [0:127];
    reg [24:0]  c0_rq [0:63]; integer c0_wp = 0, c0_rp = 0, c0_cnt = 0;
    reg [24:0]  c1_rq [0:63]; integer c1_wp = 0, c1_rp = 0, c1_cnt = 0;
    reg [1:0]   c0_wr_p = 2'd0, c1_wr_p = 2'd0;
    integer     cyc = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            cyc <= cyc + 1;
            m0_wr_done <= c0_wr_p[0];
            m1_wr_done <= c1_wr_p[0];
            c0_wr_p <= {1'b0, c0_wr_p[1]};
            c1_wr_p <= {1'b0, c1_wr_p[1]};
            begin : b_ddr_model
                reg c0_push, c0_pop, c1_push, c1_pop;
                c0_push = m0_req_valid && m0_req_ready && !m0_req_we;
                c1_push = m1_req_valid && m1_req_ready && !m1_req_we;
                c0_pop  = (!m0_rd_valid || m0_rd_ready) && (c0_cnt > 0);
                c1_pop  = (!m1_rd_valid || m1_rd_ready) && (c1_cnt > 0);
                if (m0_req_valid && m0_req_ready && m0_req_we) begin ddr0[m0_req_addr[6:0]] <= m0_req_wdata; c0_wr_p[1] <= 1'b1; end
                if (m1_req_valid && m1_req_ready && m1_req_we) begin ddr1[m1_req_addr[6:0]] <= m1_req_wdata; c1_wr_p[1] <= 1'b1; end
                if (c0_push) begin c0_rq[c0_wp[5:0]] <= m0_req_addr; c0_wp <= c0_wp + 1; end
                if (c1_push) begin c1_rq[c1_wp[5:0]] <= m1_req_addr; c1_wp <= c1_wp + 1; end
                if (m0_rd_valid && m0_rd_ready) m0_rd_valid <= 1'b0;
                if (c0_pop) begin m0_rd_valid <= 1'b1; m0_rd_data <= ddr0[c0_rq[c0_rp[5:0]][6:0]]; c0_rp <= c0_rp + 1; end
                if (m1_rd_valid && m1_rd_ready) m1_rd_valid <= 1'b0;
                if (c1_pop) begin m1_rd_valid <= 1'b1; m1_rd_data <= ddr1[c1_rq[c1_rp[5:0]][6:0]]; c1_rp <= c1_rp + 1; end
                case ({c0_push, c0_pop}) 2'b10: c0_cnt <= c0_cnt + 1; 2'b01: c0_cnt <= c0_cnt - 1; default: ; endcase
                case ({c1_push, c1_pop}) 2'b10: c1_cnt <= c1_cnt + 1; 2'b01: c1_cnt <= c1_cnt - 1; default: ; endcase
            end
        end
    end

    task csr_wr(input [10:0] addr, input [31:0] data);
        integer t;
        begin
            @(negedge clk);
            csr_req = 1'b1; csr_we = 1'b1; csr_addr = addr; csr_wdata = data;
            @(posedge clk);
            @(negedge clk);
            csr_req = 1'b0;
            t = 0;
            while (!csr_ack && t < 64) begin @(posedge clk); t = t + 1; end
            if (!csr_ack) begin $display("FAIL csr_wr timeout addr=0x%03h", addr); $fatal(1); end
        end
    endtask

    task csr_rd(input [10:0] addr, output [31:0] data);
        integer t;
        begin
            @(negedge clk);
            csr_req = 1'b1; csr_we = 1'b0; csr_addr = addr;
            @(posedge clk);
            @(negedge clk);
            csr_req = 1'b0;
            t = 0;
            while (!csr_ack && t < 64) begin @(posedge clk); t = t + 1; end
            if (!csr_ack) begin $display("FAIL csr_rd timeout addr=0x%03h", addr); $fatal(1); end
            data = csr_rdata;
        end
    endtask

    // AXIS capture buffer
    reg [255:0] rx_buf [0:15];
    reg         rx_last [0:15];
    integer     rx_cnt = 0;
    reg         bp_en = 1'b0;
    always @(posedge clk) begin
        if (rst_n) begin
            m_axis_ready <= bp_en ? ((cyc % 3) != 0) : 1'b1;
            if (m_axis_valid && m_axis_ready) begin
                rx_buf[rx_cnt]  <= m_axis_data;
                rx_last[rx_cnt] <= m_axis_last;
                rx_cnt          <= rx_cnt + 1;
            end
        end
    end

    reg [255:0] tx_buf [0:15];
    task send_axis_pkt(input integer n_beats);
        integer b, t;
        begin
            rx_cnt = 0;
            for (b = 0; b < n_beats; b = b + 1) begin
                @(negedge clk);
                s_axis_valid = 1'b1;
                s_axis_data  = tx_buf[b];
                s_axis_keep  = 32'hFFFF_FFFF;
                s_axis_last  = (b == n_beats - 1);
                t = 0;
                @(posedge clk);
                while (!s_axis_ready && t < 200) begin @(posedge clk); t = t + 1; end
                if (t >= 200) begin $display("FAIL s_axis_ready timeout b=%0d", b); $fatal(1); end
            end
            @(negedge clk);
            s_axis_valid = 1'b0; s_axis_last = 1'b0;
            t = 0;
            while (rx_cnt < n_beats && t < 400) begin @(posedge clk); t = t + 1; end
            if (rx_cnt != n_beats) begin $display("FAIL rx_cnt=%0d exp=%0d", rx_cnt, n_beats); $fatal(1); end
        end
    endtask

    reg signed [7:0]  w_lo [0:3][0:7];
    reg signed [15:0] b_mxu [0:3];
    function [255:0] model_xform_beat(input [255:0] din, input signed [15:0] sc, input signed [15:0] bi, input [3:0] sh);
        integer k;
        reg signed [15:0] xv;
        reg signed [31:0] pr;
        begin
            for (k = 0; k < 16; k = k + 1) begin
                xv = $signed(din[16*k +: 16]);
                pr = ((xv * sc) >>> sh) + bi;
                model_xform_beat[16*k +: 16] = pr[15:0];
            end
        end
    endfunction

    function [255:0] model_mxu_beat(input [255:0] din, input [3:0] sh, input sat_en);
        integer v, c, k;
        reg signed [7:0] xb;
        reg signed [23:0] acc;
        reg signed [24:0] tmp;
        begin
            for (v = 0; v < 4; v = v + 1) begin
                for (c = 0; c < 4; c = c + 1) begin
                    acc = 24'sd0;
                    for (k = 0; k < 8; k = k + 1) begin
                        xb = $signed(din[64*v + 8*k +: 8]);
                        acc = acc + xb * w_lo[c][k];
                    end
                    tmp = (acc >>> sh) + $signed({{9{b_mxu[c][15]}}, b_mxu[c]});
                    if (sat_en) begin
                        if (tmp > 25'sd32767) model_mxu_beat[64*v + 16*c +: 16] = 16'h7FFF;
                        else if (tmp < -25'sd32768) model_mxu_beat[64*v + 16*c +: 16] = 16'h8000;
                        else model_mxu_beat[64*v + 16*c +: 16] = tmp[15:0];
                    end else begin
                        model_mxu_beat[64*v + 16*c +: 16] = tmp[15:0];
                    end
                end
            end
        end
    endfunction

    reg [31:0] rv, rv2;
    reg signed [63:0] dot_exp, dot_got;
    reg signed [15:0] xv, yv, zv_exp, zv_got;
    reg [255:0] exp_b, mid_b;
    integer i, k, c, nb, t;

    initial begin
        for (i = 0; i < 128; i = i + 1) begin ddr0[i] = 512'd0; ddr1[i] = 512'd0; end
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);

        // 1. Fabric directory check
        csr_rd(11'h000, rv); if (rv !== 32'h534F_434B) $fatal(1);
        csr_rd(11'h004, rv); if (rv !== 32'h0002_0000) $fatal(1);
        csr_rd(11'h00C, rv); if (rv !== 32'h0002_FFFF) $fatal(1);
        csr_rd(11'h018, rv); if (rv !== 32'd3) $fatal(1);
        csr_rd(11'h024, rv); if (rv !== 32'h534F_4332) $fatal(1);
        csr_rd(11'h030, rv); if (rv !== 32'h0001_0100) $fatal(1);
        csr_rd(11'h038, rv); if (rv !== 32'h0003_0100) $fatal(1);
        csr_rd(11'h040, rv); if (rv !== 32'h0004_0100) $fatal(1);
        $display("  OK [1] Fabric directory ABI v2.0, SLOT_COUNT=3, KIDs verified");

        // 2. Slot headers & SLOT_RST_MASK isolation
        csr_rd(11'h124, rv); if (rv !== 32'h564D_4143) $fatal(1); // "VMAC"
        csr_rd(11'h224, rv); if (rv !== 32'h5354_524D) $fatal(1); // "STRM"
        csr_rd(11'h324, rv); if (rv !== 32'h4F54_5055) $fatal(1); // "OTPU"
        csr_wr(11'h124, 32'h1111_2222);
        csr_wr(11'h224, 32'h3333_4444);
        csr_wr(11'h324, 32'h5555_6666);
        csr_wr(11'h01C, 32'h0000_0002); // hold slot 1 in reset
        csr_rd(11'h224, rv); if (rv !== 32'hDEAD_50C1) begin $display("FAIL rst sentinel 0x%08h", rv); $fatal(1); end
        csr_rd(11'h124, rv); if (rv !== 32'h1111_2222) $fatal(1);
        csr_rd(11'h324, rv); if (rv !== 32'h5555_6666) $fatal(1);
        csr_wr(11'h01C, 32'h0000_0000); // release slot 1
        repeat (6) @(posedge clk);
        csr_rd(11'h224, rv); if (rv !== 32'h5354_524D) begin $display("FAIL slot1 reset 0x%08h", rv); $fatal(1); end
        $display("  OK [2] All 3 slot headers + per-slot SLOT_RST_MASK isolation");

        // 3. CONCURRENT execution: slot 0 vec_mac (16 bursts DDR3) + slot 1 stream_xform (AXIS)
        dot_exp = 64'sd0;
        for (nb = 0; nb < 16; nb = nb + 1) begin
            for (k = 0; k < 32; k = k + 1) begin
                xv = $signed(((nb * 31 + k * 13) % 251) - 125);
                yv = $signed(((nb * 17 + k * 29) % 251) - 125);
                ddr0[nb][16*k +: 16] = xv;
                ddr1[nb][16*k +: 16] = yv;
                ddr0[32 + nb][16*k +: 16] = 16'd0;
                dot_exp = dot_exp + xv * yv;
            end
        end
        csr_wr(11'h140, 32'd0);    // BASE_X
        csr_wr(11'h144, 32'd0);    // BASE_Y
        csr_wr(11'h148, 32'd32);   // BASE_Z
        csr_wr(11'h14C, 32'd16);   // N_BURSTS
        csr_wr(11'h150, 32'd3);    // ALPHA
        csr_wr(11'h154, -32'd5);   // BETA
        csr_wr(11'h158, 32'h10);   // SHIFT=1, Z_ON_CH0

        // Configure slot 1 stream_xform (single-stage, s0=slot1 idx 2)
        csr_wr(11'h020, 7'd2 << 1); // chain=0, s0=2 (slot 1)
        csr_wr(11'h240, 32'd3);     // SCALE=3
        csr_wr(11'h244, -32'd11);   // BIAS=-11
        csr_wr(11'h248, 32'd1);     // SHIFT=1
        csr_wr(11'h218, 32'd7);

        // Kick slot 0 vec_mac AND immediately blast AXIS-256 into slot 1 concurrently!
        csr_wr(11'h118, 32'd5);     // START | CLR_DONE
        for (i = 0; i < 8; i = i + 1)
            for (k = 0; k < 16; k = k + 1)
                tx_buf[i][16*k +: 16] = $signed(((i * 53 + k * 19) % 401) - 200);
        bp_en = 1'b1;
        send_axis_pkt(8);
        for (i = 0; i < 8; i = i + 1) begin
            exp_b = model_xform_beat(tx_buf[i], 16'sd3, -16'sd11, 4'd1);
            if (rx_buf[i] !== exp_b || rx_last[i] !== (i == 7)) begin
                $display("FAIL concurrent stream_xform beat=%0d", i); $fatal(1);
            end
        end
        t = 0;
        rv = 32'd1;
        while ((rv & 1) && t < 300) begin csr_rd(11'h11C, rv); t = t + 1; end
        if (!(rv & 2)) begin $display("FAIL vec_mac not done status=0x%08h", rv); $fatal(1); end
        repeat (4) @(posedge clk);
        csr_rd(11'h15C, rv); csr_rd(11'h160, rv2);
        dot_got = $signed({rv2, rv});
        if (dot_got !== dot_exp) begin $display("FAIL DOT rv=0x%08h rv2=0x%08h got=%0d exp=%0d z0=0x%04h", rv, rv2, dot_got, dot_exp, ddr0[32][15:0]); $fatal(1); end
        for (nb = 0; nb < 16; nb = nb + 1) begin
            for (k = 0; k < 32; k = k + 1) begin
                xv = $signed(ddr0[nb][16*k +: 16]); yv = $signed(ddr1[nb][16*k +: 16]);
                zv_exp = ((xv * 32'sd3 + yv * -32'sd5) >>> 1);
                zv_got = $signed(ddr0[32 + nb][16*k +: 16]);
                if (zv_got !== zv_exp) begin $display("FAIL vec_mac nb=%0d k=%0d got=%0d exp=%0d", nb, k, zv_got, zv_exp); $fatal(1); end
            end
        end
        $display("  OK [3] CONCURRENT vec_mac_512 (CH0+CH1) + stream_xform_256 (AXIS) bit-exact");

        // 4. Runtime AXIS switch -> slot 2 (opentpu_mxu_v1)
        for (c = 0; c < 4; c = c + 1) begin
            for (k = 0; k < 8; k = k + 1) w_lo[c][k] = $signed(((c * 13 + k * 7 + 3) % 31) - 15);
            b_mxu[c] = $signed((c - 1) * 17);
            csr_wr(11'h340 + c * 8, {w_lo[c][3], w_lo[c][2], w_lo[c][1], w_lo[c][0]});
            csr_wr(11'h344 + c * 8, {w_lo[c][7], w_lo[c][6], w_lo[c][5], w_lo[c][4]});
            csr_wr(11'h380 + c * 4, {{16{b_mxu[c][15]}}, b_mxu[c]});
        end
        csr_wr(11'h330, 32'h0000_0011); // bank=0, sat=1, shift=1
        csr_wr(11'h318, 32'd7);
        csr_wr(11'h020, 7'd3 << 1); // chain=0, s0=3 (slot 2)
        repeat (4) @(posedge clk);
        csr_rd(11'h028, rv);
        if (rv[0] !== 1'b0 || rv[3:1] !== 3'd3) begin $display("FAIL route act 0x%08h", rv); $fatal(1); end
        for (i = 0; i < 4; i = i + 1)
            for (k = 0; k < 32; k = k + 1)
                tx_buf[i][8*k +: 8] = $signed(((i * 23 + k * 11) % 63) - 31);
        bp_en = 1'b0;
        send_axis_pkt(4);
        for (i = 0; i < 4; i = i + 1) begin
            exp_b = model_mxu_beat(tx_buf[i], 4'd1, 1'b1);
            if (rx_buf[i] !== exp_b || rx_last[i] !== (i == 3)) begin $display("FAIL switch mxu beat=%0d", i); $fatal(1); end
        end
        $display("  OK [4] Runtime AXIS switch to slot 2 (opentpu_mxu_v1) bit-exact");

        // 5. 2-Stage Hardware Pipeline Chaining: DMA -> stream_xform -> ch_slice -> opentpu_mxu -> DMA
        csr_wr(11'h240, 32'd2);     // SCALE=2
        csr_wr(11'h244, 32'd1);     // BIAS=1
        csr_wr(11'h248, 32'd1);     // SHIFT=1 -> out_i16 = in_i16 + 1
        csr_wr(11'h218, 32'd7);
        csr_wr(11'h330, 32'h0000_0010); // bank=0, sat=1, shift=0
        csr_wr(11'h318, 32'd7);
        csr_wr(11'h020, (7'd3 << 4) | (7'd2 << 1) | 7'd1); // chain=1, s0=slot1(2), s1=slot2(3)
        repeat (4) @(posedge clk);
        csr_rd(11'h028, rv);
        if (rv[0] !== 1'b1 || rv[3:1] !== 3'd2 || rv[6:4] !== 3'd3) begin $display("FAIL chain act 0x%08h", rv); $fatal(1); end
        for (i = 0; i < 8; i = i + 1)
            for (k = 0; k < 16; k = k + 1)
                tx_buf[i][16*k +: 16] = $signed(((i * 17 + k * 7) % 101) - 50);
        bp_en = 1'b1;
        send_axis_pkt(8);
        for (i = 0; i < 8; i = i + 1) begin
            mid_b = model_xform_beat(tx_buf[i], 16'sd2, 16'sd1, 4'd1);
            exp_b = model_mxu_beat(mid_b, 4'd0, 1'b1);
            if (rx_buf[i] !== exp_b || rx_last[i] !== (i == 7)) begin
                $display("FAIL chain beat=%0d got=0x%016h exp=0x%016h", i, rx_buf[i][63:0], exp_b[63:0]);
                $fatal(1);
            end
        end
        csr_rd(11'h250, rv); if (rv !== 32'd8) $fatal(1);
        csr_rd(11'h334, rv); if (rv !== 32'd8) $fatal(1);
        csr_rd(11'h338, rv); if (rv !== 32'd8) $fatal(1);
        $display("  OK [5] 2-stage HW chain (stream_xform -> slice -> opentpu_mxu) bit-exact w/ backpressure");

        // 6. Same-slot chain fallback safety
        csr_wr(11'h020, (7'd2 << 4) | (7'd2 << 1) | 7'd1); // s0==s1
        repeat (4) @(posedge clk);
        csr_rd(11'h028, rv);
        if (rv[0] !== 1'b0) begin $display("FAIL s0==s1 did not degrade chain_en=0: 0x%08h", rv); $fatal(1); end
        $display("  OK [6] Same-slot chain fallback safety (chain_en_act=0)");

        $display("PASS tb_socket_v2_combo (ALL 6 MULTI-KERNEL TESTS PASSED)");
        $finish;
    end
endmodule
`default_nettype wire
