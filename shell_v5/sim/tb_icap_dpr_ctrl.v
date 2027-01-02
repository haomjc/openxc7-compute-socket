`default_nettype none
`timescale 1ns / 1ps

// Behavioral Xilinx 7-Series ICAPE2 model with byte-level bit reversal,
// UG470 RDWRB/CSIB turnaround checker, packet snooping, and IDCODE/STAT readback.
module ICAPE2 #(
    parameter ICAP_WIDTH        = "X32",
    parameter SIM_CFG_FILE_NAME = "NONE"
) (
    input  wire        CLK,
    input  wire        CSIB,
    input  wire        RDWRB,
    input  wire [31:0] I,
    output reg  [31:0] O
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

    reg        prev_rdwrb;
    integer    csib_hi_streak;
    integer    protocol_errors;
    integer    wr_count;
    reg [31:0] last_wr_word;
    reg [31:0] rb_queue [0:15];
    integer    rb_head, rb_tail;
    reg        synced;
    reg [4:0]  cur_reg;
    reg [26:0] pkt_rem;
    reg [31:0] last_wbstar;
    reg        saw_iprog;
    reg        saw_shutdown;
    reg        saw_grestore;
    reg        saw_ctl0;
    reg [31:0] last_far;
    reg        saw_bad_far;

    initial begin
        O               = 32'd0;
        prev_rdwrb      = 1'b1;
        csib_hi_streak  = 10;
        protocol_errors = 0;
        wr_count        = 0;
        last_wr_word    = 32'd0;
        rb_head         = 0;
        rb_tail         = 0;
        synced          = 1'b0;
        cur_reg         = 5'd0;
        pkt_rem         = 27'd0;
        last_wbstar     = 32'd0;
        saw_iprog       = 1'b0;
        saw_shutdown    = 1'b0;
        saw_grestore    = 1'b0;
        saw_ctl0        = 1'b0;
        last_far        = 32'd0;
        saw_bad_far     = 1'b0;
    end

    task reset_snoop;
        begin
            wr_count     = 0;
            rb_head      = 0;
            rb_tail      = 0;
            synced       = 1'b0;
            cur_reg      = 5'd0;
            pkt_rem      = 27'd0;
            last_wbstar  = 32'd0;
            saw_iprog    = 1'b0;
            saw_shutdown = 1'b0;
            saw_grestore = 1'b0;
            saw_ctl0     = 1'b0;
            last_far     = 32'd0;
            saw_bad_far  = 1'b0;
            O            = 32'd0;
        end
    endtask

    wire [31:0] w_dec = bitrev_bytes(I);

    always @(posedge CLK) begin
        if (RDWRB !== prev_rdwrb) begin
            if (CSIB == 1'b0) begin
                $display("FAIL: ICAPE2 RDWRB changed while CSIB=0 at %0t", $time);
                protocol_errors = protocol_errors + 1;
            end
            prev_rdwrb = RDWRB;
        end

        if (CSIB == 1'b1) begin
            csib_hi_streak = csib_hi_streak + 1;
        end else begin
            if (RDWRB == 1'b0) begin
                wr_count     = wr_count + 1;
                last_wr_word = w_dec;
                if (pkt_rem != 27'd0) begin
                    pkt_rem = pkt_rem - 27'd1;
                    if (cur_reg == 5'h10) last_wbstar = w_dec;
                    if (cur_reg == 5'h01) begin
                        last_far = w_dec;
                        if (w_dec[16:7] < 10'd38 || w_dec[16:7] > 10'd45) saw_bad_far = 1'b1;
                    end
                    if (cur_reg == 5'h04) begin
                        if (w_dec == 32'h0000_000F) saw_iprog    = 1'b1;
                        if (w_dec == 32'h0000_000B) saw_shutdown = 1'b1;
                        if (w_dec == 32'h0000_000A) saw_grestore = 1'b1;
                        if (w_dec == 32'h0000_000D) synced       = 1'b0;
                    end
                end else if (!synced) begin
                    if (w_dec == 32'hAA99_5566) synced = 1'b1;
                end else if (w_dec == 32'h2000_0000) begin
                    // NOOP
                end else if (w_dec[31:29] == 3'b001) begin
                    cur_reg = w_dec[17:13];
                    if (w_dec[28:27] == 2'b10) begin
                        if (cur_reg == 5'h05) saw_ctl0 = 1'b1;
                        pkt_rem = {16'd0, w_dec[10:0]};
                    end else if (w_dec[28:27] == 2'b01) begin
                        if (cur_reg == 5'h0C) begin
                            rb_queue[rb_tail & 15] = 32'h0375_1093; // xc7k480t IDCODE
                            rb_tail = rb_tail + 1;
                        end else if (cur_reg == 5'h07) begin
                            rb_queue[rb_tail & 15] = 32'h4610_7FFC; // sample STAT
                            rb_tail = rb_tail + 1;
                        end
                    end
                end else if (w_dec[31:29] == 3'b010) begin
                    if (w_dec[28:27] == 2'b10) pkt_rem = w_dec[26:0];
                end
            end else begin
                // Readback mode: return queued register word bit-reversed per byte
                if (rb_head != rb_tail) begin
                    O <= bitrev_bytes(rb_queue[rb_head & 15]);
                    rb_head = rb_head + 1;
                end else begin
                    O <= bitrev_bytes(32'hDEAD_0000);
                end
            end
            csib_hi_streak = 0;
        end
    end
endmodule

module tb_icap_dpr_ctrl;
    reg         sys_clk  = 1'b0;
    reg         icap_clk = 1'b0;
    reg         sys_rst_n  = 1'b0;
    reg         icap_rst_n = 1'b0;

    always #2.5 sys_clk  = ~sys_clk;   // 200 MHz
    always #15  icap_clk = ~icap_clk;  // 33.33 MHz

    reg         mb_start   = 1'b0;
    reg         mb_armed   = 1'b0;
    reg  [31:0] mb_addr    = 32'd0;
    wire        mb_busy;
    wire        mb_done;
    wire [31:0] mb_dbg_word;
    wire        mb_dbg_en;

    reg         fw_en      = 1'b1;
    reg         tx_clr     = 1'b0;
    reg         tx_wr_en   = 1'b0;
    reg  [31:0] tx_wr_data = 32'd0;
    wire        tx_full;
    wire [8:0]  tx_count;

    reg         rx_clr     = 1'b0;
    reg         rx_rd_en   = 1'b0;
    wire [31:0] rx_rd_data;
    wire        rx_empty;
    wire [6:0]  rx_count;

    reg         rd_start   = 1'b0;
    reg  [7:0]  rd_count   = 8'd0;
    wire        dpr_busy;
    wire        fw_blocked;
    wire [31:0] last_rd_word;

    icap_dpr_ctrl #(
        .USE_ICAPE2      (1),
        .ALLOWED_HALF    (1),
        .ALLOWED_ROW     (0),
        .ALLOWED_COL_MIN (38),
        .ALLOWED_COL_MAX (45),
        .ALLOWED_BT0_ONLY(1)
    ) dut (
        .sys_clk            (sys_clk),
        .sys_rst_n          (sys_rst_n),
        .icap_clk           (icap_clk),
        .icap_rst_n         (icap_rst_n),
        .start              (mb_start),
        .armed              (mb_armed),
        .bootaddr           (mb_addr),
        .busy               (mb_busy),
        .done               (mb_done),
        .dbg_last_word      (mb_dbg_word),
        .dbg_icap_en        (mb_dbg_en),
        .i_fw_en            (fw_en),
        .i_tx_fifo_clr      (tx_clr),
        .i_tx_wr_en         (tx_wr_en),
        .i_tx_wr_data       (tx_wr_data),
        .o_tx_full          (tx_full),
        .o_tx_count         (tx_count),
        .i_rx_fifo_clr      (rx_clr),
        .i_rx_rd_en         (rx_rd_en),
        .o_rx_rd_data       (rx_rd_data),
        .o_rx_empty         (rx_empty),
        .o_rx_count         (rx_count),
        .i_rd_start         (rd_start),
        .i_rd_count         (rd_count),
        .o_dpr_busy         (dpr_busy),
        .o_fw_blocked_sticky(fw_blocked),
        .o_last_rd_word     (last_rd_word)
    );

    // Second DUT instance: Large BT=0 + BT=1 window (HALF=0, ROW=2, BT0 62..63, BT1 6..7)
    reg         b1_tx_clr = 1'b0, b1_tx_wr_en = 1'b0;
    reg  [31:0] b1_tx_wr_data = 32'd0;
    wire        b1_tx_full, b1_rx_empty, b1_dpr_busy, b1_fw_blocked, b1_mb_busy, b1_mb_done, b1_mb_en;
    wire [8:0]  b1_tx_count;
    wire [31:0] b1_rx_rd_data, b1_last_rd_word, b1_mb_word;
    wire [6:0]  b1_rx_count;

    icap_dpr_ctrl #(
        .USE_ICAPE2         (1),
        .ALLOWED_HALF       (0),
        .ALLOWED_ROW        (2),
        .ALLOWED_ROW_MIN    (2),
        .ALLOWED_ROW_MAX    (2),
        .ALLOWED_COL_MIN    (62),
        .ALLOWED_COL_MAX    (63),
        .ALLOWED_BT0_ONLY   (1),
        .ALLOW_BT1          (1),
        .ALLOWED_BT1_COL_MIN(6),
        .ALLOWED_BT1_COL_MAX(7),
        .BT1_FRAMES_PER_COL (128),
        .BT0_MAX_MINOR      (36)
    ) dut_bt1 (
        .sys_clk            (sys_clk),
        .sys_rst_n          (sys_rst_n),
        .icap_clk           (icap_clk),
        .icap_rst_n         (icap_rst_n),
        .start              (1'b0),
        .armed              (1'b0),
        .bootaddr           (32'd0),
        .busy               (b1_mb_busy),
        .done               (b1_mb_done),
        .dbg_last_word      (b1_mb_word),
        .dbg_icap_en        (b1_mb_en),
        .i_fw_en            (1'b1),
        .i_tx_fifo_clr      (b1_tx_clr),
        .i_tx_wr_en         (b1_tx_wr_en),
        .i_tx_wr_data       (b1_tx_wr_data),
        .o_tx_full          (b1_tx_full),
        .o_tx_count         (b1_tx_count),
        .i_rx_fifo_clr      (1'b0),
        .i_rx_rd_en         (1'b0),
        .o_rx_rd_data       (b1_rx_rd_data),
        .o_rx_empty         (b1_rx_empty),
        .o_rx_count         (b1_rx_count),
        .i_rd_start         (1'b0),
        .i_rd_count         (8'd0),
        .o_dpr_busy         (b1_dpr_busy),
        .o_fw_blocked_sticky(b1_fw_blocked),
        .o_last_rd_word     (b1_last_rd_word)
    );

    task bt1_push;
        input [31:0] w;
        begin
            @(negedge sys_clk);
            while (b1_tx_full) @(negedge sys_clk);
            b1_tx_wr_en   <= 1'b1;
            b1_tx_wr_data <= w;
            @(posedge sys_clk);
            @(negedge sys_clk);
            b1_tx_wr_en   <= 1'b0;
        end
    endtask

    task bt1_clear_tx;
        begin
            @(posedge sys_clk);
            b1_tx_clr <= 1'b1;
            @(posedge sys_clk);
            b1_tx_clr <= 1'b0;
            repeat (12) @(posedge icap_clk);
            repeat (6) @(posedge sys_clk);
            dut_bt1.g_icap.u_icap.reset_snoop();
        end
    endtask

    integer fail_cnt = 0;

    task check_cond;
        input cond;
        input [511:0] msg;
        begin
            if (!cond) begin
                $display("FAIL: %0s (time=%0t)", msg, $time);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    always @(posedge sys_clk) begin
        if (sys_rst_n && tx_wr_en && tx_full) begin
            $display("FAIL: TB pushed while tx_full=1 at %0t", $time);
            fail_cnt = fail_cnt + 1;
        end
    end

    task tx_push;
        input [31:0] w;
        begin
            @(negedge sys_clk);
            while (tx_full) @(negedge sys_clk);
            tx_wr_en   <= 1'b1;
            tx_wr_data <= w;
            @(posedge sys_clk);
            @(negedge sys_clk);
            tx_wr_en   <= 1'b0;
        end
    endtask

    task clear_tx_and_fw;
        begin
            @(posedge sys_clk);
            tx_clr <= 1'b1;
            @(posedge sys_clk);
            tx_clr <= 1'b0;
            repeat (12) @(posedge icap_clk);
            repeat (6) @(posedge sys_clk);
            dut.g_icap.u_icap.reset_snoop();
        end
    endtask

    task wait_drain;
        input integer max_icap_cycles;
        integer k;
        begin
            for (k = 0; k < max_icap_cycles; k = k + 1) begin
                @(posedge icap_clk);
            end
            repeat (6) @(posedge sys_clk);
        end
    endtask

    integer i;
    reg [31:0] rb0, rb1;

    initial begin
        // Check turnaround strictly inside ICAPE2
        repeat (4) @(posedge icap_clk);
        sys_rst_n  = 1'b1;
        icap_rst_n = 1'b1;
        repeat (6) @(posedge icap_clk);

        // -----------------------------------------------------------------
        // Test 1: Legacy IPROG MultiBoot compatibility
        // -----------------------------------------------------------------
        @(posedge icap_clk);
        mb_addr  <= 32'h00C0_0000;
        mb_armed <= 1'b1;
        mb_start <= 1'b1;
        @(posedge icap_clk);
        mb_start <= 1'b0;
        mb_armed <= 1'b0;
        wait (mb_done === 1'b1);
        @(posedge icap_clk);
        check_cond(dut.g_icap.u_icap.saw_iprog == 1'b1, "MB saw IPROG");
        check_cond(dut.g_icap.u_icap.last_wbstar == 32'h00C0_0000, "MB WBSTAR match");
        check_cond(fw_blocked == 1'b0, "MB does not trip DPR firewall");
        $display("PASS Test 1: Legacy IPROG MultiBoot");

        // -----------------------------------------------------------------
        // Test 2: IDCODE + STAT readback with turnaround cycles
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hFFFF_FFFF);
        tx_push(32'hFFFF_FFFF);
        tx_push(32'hAA99_5566);
        tx_push(32'h2000_0000);
        tx_push(32'h2801_8001); // Read IDCODE
        tx_push(32'h2000_0000);
        tx_push(32'h2800_E001); // Read STAT
        tx_push(32'h2000_0000);
        tx_push(32'h2000_0000);
        @(posedge sys_clk);
        rd_count <= 8'd2;
        rd_start <= 1'b1;
        @(posedge sys_clk);
        rd_start <= 1'b0;
        wait_drain(40);

        check_cond(!rx_empty, "RX FIFO non-empty after readback");
        check_cond(rx_count == 7'd2, "RX FIFO has exactly 2 words");
        rb0 = rx_rd_data;
        @(posedge sys_clk);
        rx_rd_en <= 1'b1;
        @(posedge sys_clk);
        rx_rd_en <= 1'b0;
        #1;
        rb1 = rx_rd_data;
        @(posedge sys_clk);
        rx_rd_en <= 1'b1;
        @(posedge sys_clk);
        rx_rd_en <= 1'b0;
        check_cond(rb0 == 32'h0375_1093, "Readback IDCODE mismatch");
        check_cond(rb1 == 32'h4610_7FFC, "Readback STAT mismatch");
        check_cond(last_rd_word == 32'h4610_7FFC, "o_last_rd_word mismatch");
        check_cond(fw_blocked == 1'b0, "Readback did not trip firewall");
        $display("PASS Test 2: Readback IDCODE=0x%08X STAT=0x%08X", rb0, rb1);

        // -----------------------------------------------------------------
        // Test 3: Valid WCFG/FDRI col=38..45 (288 frames + 1 zero flush frame)
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hFFFF_FFFF);
        tx_push(32'hAA99_5566);
        tx_push(32'h2000_0000);
        tx_push(32'h3000_8001); tx_push(32'h0000_0007); // RCRC
        tx_push(32'h3000_8001); tx_push(32'h0000_0001); // WCFG
        tx_push(32'h3000_2001); tx_push(32'h0040_1300); // FAR: (0,1,0,38,0)
        tx_push(32'h3000_4000);                         // FDRI T1 len 0
        tx_push(32'h5000_0000 | (288 * 101 + 101));     // T2: 288 frames + 2 flush frames
        for (i = 0; i < 288 * 101; i = i + 1) begin
            tx_push(32'h1000_0000 + i);
        end
        for (i = 0; i < 101; i = i + 1) begin
            tx_push(32'h0000_0000); // 1-frame zero pipeline flush
        end
        tx_push(32'h3000_8001); tx_push(32'h0000_000D); // DESYNC
        tx_push(32'h2000_0000);
        wait_drain(320);
        check_cond(fw_blocked == 1'b0, "Valid col=38..45 + 1-frame flush wrongly blocked");
        check_cond(dut.g_icap.u_icap.saw_bad_far == 1'b0, "ICAPE2 saw no bad FAR");
        check_cond(dut.g_icap.u_icap.wr_count == 29203, "ICAPE2 received exact 29203 words (0 drops)");
        $display("PASS Test 3: Valid WCFG/FDRI col=38..45 (288 frames + 101 zero flush words)");

        // -----------------------------------------------------------------
        // Test 4a: Firewall blocks IPROG
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_8001); tx_push(32'h0000_000F); // IPROG
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "Firewall blocked IPROG");
        check_cond(dut.g_icap.u_icap.saw_iprog == 1'b0, "ICAPE2 never saw IPROG");
        $display("PASS Test 4a: Firewall blocked IPROG");

        // -----------------------------------------------------------------
        // Test 4b: Firewall blocks GRESTORE
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_8001); tx_push(32'h0000_000A); // GRESTORE
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "Firewall blocked GRESTORE");
        check_cond(dut.g_icap.u_icap.saw_grestore == 1'b0, "ICAPE2 never saw GRESTORE");
        $display("PASS Test 4b: Firewall blocked GRESTORE");

        // -----------------------------------------------------------------
        // Test 4c: Firewall blocks CTL0 write
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_A001); tx_push(32'h0000_0101); // CTL0
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "Firewall blocked CTL0");
        check_cond(dut.g_icap.u_icap.saw_ctl0 == 1'b0, "ICAPE2 never saw CTL0");
        $display("PASS Test 4c: Firewall blocked CTL0");

        // -----------------------------------------------------------------
        // Test 4d: Firewall blocks FAR col=24 (CFG_CENTER_MID)
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_2001); tx_push(32'h0040_0C00); // FAR col=24
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "Firewall blocked FAR col=24");
        check_cond(dut.g_icap.u_icap.saw_bad_far == 1'b0, "ICAPE2 never saw FAR col=24");
        $display("PASS Test 4d: Firewall blocked FAR col=24");

        // -----------------------------------------------------------------
        // Test 4e: Firewall blocks FAR col=46 (out-of-window)
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_2001); tx_push(32'h0040_1700); // FAR col=46
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "Firewall blocked FAR col=46");
        check_cond(dut.g_icap.u_icap.saw_bad_far == 1'b0, "ICAPE2 never saw FAR col=46");
        $display("PASS Test 4e: Firewall blocked FAR col=46");

        // -----------------------------------------------------------------
        // Test 4f: Firewall blocks NON-ZERO word inside col=45+1 flush zone
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_2001); tx_push(32'h0040_1680); // FAR col=45, minor=0
        tx_push(32'h3000_4000);
        tx_push(32'h5000_0000 | (36 * 101 + 1));
        for (i = 0; i < 36 * 101; i = i + 1) begin
            tx_push(32'h0000_0000);
        end
        tx_push(32'h0000_0001); // Non-zero word in flush zone -> MUST BLOCK!
        wait_drain(320);
        check_cond(fw_blocked == 1'b1, "Firewall blocked non-zero flush word");
        check_cond(dut.g_icap.u_icap.wr_count == 3641, "ICAPE2 stopped strictly before non-zero flush word");
        $display("PASS Test 4f: Firewall blocked non-zero flush word");

        // -----------------------------------------------------------------
        // Test 4g: Firewall blocks 2nd flush frame past col=45
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_2001); tx_push(32'h0040_1680); // FAR col=45, minor=0
        tx_push(32'h3000_4000);
        tx_push(32'h5000_0000 | (36 * 101 + 102));
        for (i = 0; i < 36 * 101 + 102; i = i + 1) begin
            tx_push(32'h0000_0000);
        end
        wait_drain(320);
        check_cond(fw_blocked == 1'b1, "Firewall blocked 2nd flush frame");
        check_cond(dut.g_icap.u_icap.wr_count == 3742, "ICAPE2 stopped strictly before 2nd flush frame");
        $display("PASS Test 4g: Firewall blocked 2nd flush frame");

        // -----------------------------------------------------------------
        // Test 4h: Default MVE DUT rejects BT=1 BRAM FAR (ALLOW_BT1=0)
        // -----------------------------------------------------------------
        clear_tx_and_fw();
        tx_push(32'hAA99_5566);
        tx_push(32'h3000_2001); tx_push(32'h00C0_0300); // BT=1, H=1, R=0, col=6, minor=0
        wait_drain(20);
        check_cond(fw_blocked == 1'b1, "MVE DUT blocked BT=1 FAR");
        check_cond(dut.g_icap.u_icap.last_far == 32'd0, "MVE ICAPE2 never saw BT=1 FAR");
        $display("PASS Test 4h: MVE DUT blocked BT=1 FAR");

        // -----------------------------------------------------------------
        // Test 5 (Second DUT: Large BT=0 + BT=1 window)
        //   HALF=0, ROW=2, BT=0 col=62..63 (36f/col), BT=1 col=6..7 (128f/col)
        // -----------------------------------------------------------------
        // 5a: Valid BT=0 (2 cols * 36 = 72 frames + 1 zero flush frame)
        bt1_clear_tx();
        bt1_push(32'hFFFF_FFFF);
        bt1_push(32'hAA99_5566);
        bt1_push(32'h2000_0000);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_0007); // RCRC
        bt1_push(32'h3000_8001); bt1_push(32'h0000_0001); // WCFG
        bt1_push(32'h3000_2001); bt1_push(32'h0004_1F00); // FAR: (bt=0, h=0, r=2, col=62, m=0)
        bt1_push(32'h3000_4000);
        bt1_push(32'h5000_0000 | (72 * 101 + 101));
        for (i = 0; i < 72 * 101; i = i + 1) bt1_push(32'h2000_0000 ^ i);
        for (i = 0; i < 101; i = i + 1) bt1_push(32'h0000_0000);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_000D); // DESYNC
        bt1_push(32'h2000_0000);
        wait_drain(320);
        check_cond(b1_fw_blocked == 1'b0, "BT1-DUT valid BT=0 col=62..63 + flush wrongly blocked");
        $display("PASS Test 5a: BT1-DUT valid BT=0 col=62..63 (72f + 1 zero flush)");

        // 5b: Valid BT=1 (2 cols * 128 = 256 frames + 1 zero flush frame)
        bt1_clear_tx();
        bt1_push(32'hFFFF_FFFF);
        bt1_push(32'hAA99_5566);
        bt1_push(32'h2000_0000);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_0007); // RCRC
        bt1_push(32'h3000_8001); bt1_push(32'h0000_0001); // WCFG
        bt1_push(32'h3000_2001); bt1_push(32'h0084_0300); // FAR: (bt=1, h=0, r=2, col=6, m=0)
        bt1_push(32'h3000_4000);
        bt1_push(32'h5000_0000 | (256 * 101 + 101));
        for (i = 0; i < 256 * 101; i = i + 1) bt1_push(32'h3000_0000 ^ i);
        for (i = 0; i < 101; i = i + 1) bt1_push(32'h0000_0000);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_000D); // DESYNC
        bt1_push(32'h2000_0000);
        wait_drain(320);
        check_cond(b1_fw_blocked == 1'b0, "BT1-DUT valid BT=1 col=6..7 (256f + 1 zero flush) wrongly blocked");
        check_cond(dut_bt1.g_icap.u_icap.last_far == 32'h0084_0300, "BT1-DUT ICAPE2 saw valid BT=1 FAR");
        $display("PASS Test 5b: BT1-DUT valid BT=1 col=6..7 (256f + 1 zero flush)");

        // 5c: Out-of-window BT=1 col=5 and col=8 BLOCKED
        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_2001); bt1_push(32'h0084_0280); // FAR: (bt=1, h=0, r=2, col=5, m=0)
        wait_drain(20);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked BT=1 col=5");
        check_cond(dut_bt1.g_icap.u_icap.last_far == 32'd0, "BT1-DUT ICAPE2 never saw col=5");

        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_2001); bt1_push(32'h0084_0400); // FAR: (bt=1, h=0, r=2, col=8, m=0)
        wait_drain(20);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked BT=1 col=8");
        check_cond(dut_bt1.g_icap.u_icap.last_far == 32'd0, "BT1-DUT ICAPE2 never saw col=8");

        // Out-of-window row=3 BLOCKED
        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_2001); bt1_push(32'h0086_0300); // FAR: (bt=1, h=0, r=3, col=6, m=0)
        wait_drain(20);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked BT=1 row=3");
        $display("PASS Test 5c: BT1-DUT blocked out-of-window BT=1 col=5, col=8, row=3");

        // 5d: Non-zero flush word in BT=1 virtual flush zone (col=8) BLOCKED
        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_2001); bt1_push(32'h0084_0380); // FAR: (bt=1, h=0, r=2, col=7, m=0)
        bt1_push(32'h3000_4000);
        bt1_push(32'h5000_0000 | (128 * 101 + 1));
        for (i = 0; i < 128 * 101; i = i + 1) bt1_push(32'h0000_0000);
        bt1_push(32'h0000_0001); // non-zero word in BT=1 flush zone!
        wait_drain(320);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked non-zero BT=1 flush word");
        check_cond(dut_bt1.g_icap.u_icap.wr_count == (128 * 101 + 5), "BT1-DUT stopped strictly before non-zero flush word");
        $display("PASS Test 5d: BT1-DUT blocked non-zero BT=1 flush word");

        // 5e: 2nd flush frame in BT=1 virtual flush zone BLOCKED
        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_2001); bt1_push(32'h0084_0380); // FAR: (bt=1, h=0, r=2, col=7, m=0)
        bt1_push(32'h3000_4000);
        bt1_push(32'h5000_0000 | (128 * 101 + 102));
        for (i = 0; i < 128 * 101 + 102; i = i + 1) bt1_push(32'h0000_0000);
        wait_drain(320);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked 2nd BT=1 flush frame");
        check_cond(dut_bt1.g_icap.u_icap.wr_count == (128 * 101 + 101 + 5), "BT1-DUT stopped strictly before 2nd BT=1 flush frame");
        $display("PASS Test 5e: BT1-DUT blocked 2nd BT=1 flush frame");

        // 5f: Forbidden commands (IPROG / SHUTDOWN) BLOCKED on BT1-DUT
        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_000F); // IPROG
        wait_drain(20);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked IPROG");
        check_cond(dut_bt1.g_icap.u_icap.saw_iprog == 1'b0, "BT1-DUT ICAPE2 never saw IPROG");

        bt1_clear_tx();
        bt1_push(32'hAA99_5566);
        bt1_push(32'h3000_8001); bt1_push(32'h0000_000B); // SHUTDOWN
        wait_drain(20);
        check_cond(b1_fw_blocked == 1'b1, "BT1-DUT blocked SHUTDOWN");
        check_cond(dut_bt1.g_icap.u_icap.saw_shutdown == 1'b0, "BT1-DUT ICAPE2 never saw SHUTDOWN");
        $display("PASS Test 5f: BT1-DUT blocked IPROG and SHUTDOWN");

        // Protocol assertion across both DUTs
        check_cond(dut.g_icap.u_icap.protocol_errors == 0, "MVE ICAPE2 UG470 protocol errors == 0");
        check_cond(dut_bt1.g_icap.u_icap.protocol_errors == 0, "BT1 ICAPE2 UG470 protocol errors == 0");

        if (fail_cnt == 0) begin
            $display("ALL TESTS PASS: tb_icap_dpr_ctrl (MVE + Large BT=1 DUT)");
            $finish;
        end else begin
            $display("FAILED: %0d error(s) in tb_icap_dpr_ctrl", fail_cnt);
            $fatal(1);
        end
    end
endmodule

`default_nettype wire
