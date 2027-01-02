`default_nettype none
`timescale 1ps / 1ps

// Unit Testbench for pcie_cfg_dcmd_restore (Track 2 Phase A)
// Verifies:
//   0) Reset idle outputs & hardwired dwaddr/byte_en/rd_en/di[31:15] invariants
//   1) Normal 1-cycle & stub-1-cycle rd_wr_done handshake + bit-15 masking
//   2) 5-cycle delayed rd_wr_done (wr_en held continuously HIGH until done)
//   3) Back-to-back writes (0xFFFF -> 0x7FFF, pending 0x5010) with >=1 idle cycle gap
//   4) 64-cycle watchdog timeout recovery (wr_en high exactly 64 cycles)
//   5) Clean post-timeout recovery write
module tb_pcie_cfg_dcmd_restore;
    reg user_clk = 1'b0;
    always #2000 user_clk = ~user_clk; // 250 MHz

    reg        user_rst_n = 1'b0;
    reg        i_req_tog  = 1'b0;
    reg [15:0] i_req_dcmd = 16'd0;
    reg        i_cfg_mgmt_rd_wr_done = 1'b0;

    wire        o_busy;
    wire        o_done_tog;
    wire        o_timeout_tog;
    wire [31:0] o_cfg_mgmt_di;
    wire [3:0]  o_cfg_mgmt_byte_en;
    wire [9:0]  o_cfg_mgmt_dwaddr;
    wire        o_cfg_mgmt_wr_en;
    wire        o_cfg_mgmt_rd_en;

    pcie_cfg_dcmd_restore #(
        .WDOG_CYCLES(64)
    ) dut (
        .user_clk              (user_clk),
        .user_rst_n            (user_rst_n),
        .i_req_tog             (i_req_tog),
        .i_req_dcmd            (i_req_dcmd),
        .i_cfg_mgmt_rd_wr_done (i_cfg_mgmt_rd_wr_done),
        .o_busy                (o_busy),
        .o_done_tog            (o_done_tog),
        .o_timeout_tog         (o_timeout_tog),
        .o_cfg_mgmt_di         (o_cfg_mgmt_di),
        .o_cfg_mgmt_byte_en    (o_cfg_mgmt_byte_en),
        .o_cfg_mgmt_dwaddr     (o_cfg_mgmt_dwaddr),
        .o_cfg_mgmt_wr_en      (o_cfg_mgmt_wr_en),
        .o_cfg_mgmt_rd_en      (o_cfg_mgmt_rd_en)
    );

    // Continuous safety & UG477 protocol monitor
    reg        wr_en_prev = 1'b0;
    integer    cur_wr_high_cyc = 0;
    integer    last_wr_high_cyc = 0;
    integer    total_wr_txns = 0;
    reg [31:0] last_wr_di = 32'd0;

    always @(posedge user_clk) begin
        if (!user_rst_n) begin
            wr_en_prev       <= 1'b0;
            cur_wr_high_cyc  <= 0;
            last_wr_high_cyc <= 0;
            total_wr_txns    <= 0;
            last_wr_di       <= 32'd0;
        end else begin
            if (o_cfg_mgmt_dwaddr !== 10'h01A) begin
                $display("FATAL: dwaddr=0x%03X != 0x01A", o_cfg_mgmt_dwaddr);
                $fatal(1);
            end
            if (o_cfg_mgmt_byte_en !== 4'b0011) begin
                $display("FATAL: byte_en=%b != 0011", o_cfg_mgmt_byte_en);
                $fatal(1);
            end
            if (o_cfg_mgmt_rd_en !== 1'b0) begin
                $display("FATAL: rd_en=%b != 0", o_cfg_mgmt_rd_en);
                $fatal(1);
            end
            if (o_cfg_mgmt_di[31:15] !== 17'd0) begin
                $display("FATAL: upper/rsvd di bits nonzero: 0x%08X", o_cfg_mgmt_di);
                $fatal(1);
            end
            if (o_cfg_mgmt_wr_en) begin
                if (!o_busy) begin
                    $display("FATAL: wr_en HIGH while busy LOW");
                    $fatal(1);
                end
                cur_wr_high_cyc <= cur_wr_high_cyc + 1;
                last_wr_di      <= o_cfg_mgmt_di;
                if (wr_en_prev && (o_cfg_mgmt_di !== last_wr_di)) begin
                    $display("FATAL: di changed mid-write: 0x%08X -> 0x%08X", last_wr_di, o_cfg_mgmt_di);
                    $fatal(1);
                end
            end else if (wr_en_prev) begin
                last_wr_high_cyc <= cur_wr_high_cyc;
                total_wr_txns    <= total_wr_txns + 1;
                cur_wr_high_cyc  <= 0;
            end
            wr_en_prev <= o_cfg_mgmt_wr_en;
        end
    end

    // Programmable PCIE_2_1 cfg_mgmt responder stub
    integer stub_latency = 1; // 0 = never respond (timeout), <0 = manual TB drive
    integer stub_cnt     = 0;
    always @(posedge user_clk) begin
        if (!user_rst_n) begin
            i_cfg_mgmt_rd_wr_done <= 1'b0;
            stub_cnt              <= 0;
        end else if (stub_latency >= 0) begin
            if (!o_cfg_mgmt_wr_en) begin
                i_cfg_mgmt_rd_wr_done <= 1'b0;
                stub_cnt              <= 0;
            end else if (stub_latency > 0) begin
                if (stub_cnt == stub_latency - 1) begin
                    i_cfg_mgmt_rd_wr_done <= 1'b1;
                    stub_cnt              <= stub_cnt + 1;
                end else if (stub_cnt < stub_latency - 1) begin
                    i_cfg_mgmt_rd_wr_done <= 1'b0;
                    stub_cnt              <= stub_cnt + 1;
                end
            end else begin
                i_cfg_mgmt_rd_wr_done <= 1'b0;
            end
        end
    end

    task automatic run_single_write(
        input [15:0]  dcmd_in,
        input integer lat,
        input integer exp_timeout,
        input integer exp_high_cyc,
        input [127:0] label
    );
        reg done_before, to_before;
        integer cyc, high_cnt;
        begin
            done_before  = o_done_tog;
            to_before    = o_timeout_tog;
            stub_latency = lat;
            high_cnt     = 0;

            @(posedge user_clk);
            i_req_dcmd <= dcmd_in;
            i_req_tog  <= ~i_req_tog;

            cyc = 0;
            while (!o_cfg_mgmt_wr_en && cyc < 16) begin
                @(posedge user_clk);
                #1;
                cyc = cyc + 1;
            end
            if (!o_cfg_mgmt_wr_en) begin
                $display("FATAL [%0s]: wr_en never asserted", label);
                $fatal(1);
            end
            #1;
            if (o_cfg_mgmt_di !== {17'd0, dcmd_in[14:0]}) begin
                $display("FATAL [%0s]: di got=0x%08X exp=0x%08X", label, o_cfg_mgmt_di, {17'd0, dcmd_in[14:0]});
                $fatal(1);
            end

            while (o_cfg_mgmt_wr_en) begin
                high_cnt = high_cnt + 1;
                if (high_cnt > 80) begin
                    $display("FATAL [%0s]: wr_en stuck HIGH > 80 cycles", label);
                    $fatal(1);
                end
                @(posedge user_clk);
                #1;
            end

            // Advance one posedge so monitor observes wr_en==0 and latches last_wr_high_cyc
            @(posedge user_clk);
            #1;
            if (high_cnt !== exp_high_cyc || last_wr_high_cyc !== exp_high_cyc) begin
                $display("FATAL [%0s]: wr_en high_cnt=%0d mon_cnt=%0d exp=%0d",
                         label, high_cnt, last_wr_high_cyc, exp_high_cyc);
                $fatal(1);
            end
            if (o_busy !== 1'b0) begin
                $display("FATAL [%0s]: busy stayed HIGH after wr_en dropped", label);
                $fatal(1);
            end
            if (o_done_tog === done_before) begin
                $display("FATAL [%0s]: done_tog did not toggle", label);
                $fatal(1);
            end
            if ((o_timeout_tog !== to_before) !== exp_timeout[0]) begin
                $display("FATAL [%0s]: timeout_tog delta=%0d exp=%0d",
                         label, (o_timeout_tog !== to_before), exp_timeout);
                $fatal(1);
            end
            $display("PASS [%0s]: dcmd_in=0x%04X -> di=0x%08X, wr_en_cyc=%0d, timeout=%0d",
                     label, dcmd_in, last_wr_di, high_cnt, exp_timeout);
        end
    endtask

    reg done_b2b0, done_b2b1, to_b2b;
    integer cyc_b2b;

    initial begin
        repeat (8) @(posedge user_clk);
        #1;
        if (o_busy !== 1'b0 || o_done_tog !== 1'b0 || o_timeout_tog !== 1'b0 ||
            o_cfg_mgmt_wr_en !== 1'b0 || o_cfg_mgmt_rd_en !== 1'b0 ||
            o_cfg_mgmt_dwaddr !== 10'h01A || o_cfg_mgmt_byte_en !== 4'b0011 ||
            o_cfg_mgmt_di !== 32'd0) begin
            $display("FATAL [RESET]: unexpected reset state");
            $fatal(1);
        end
        user_rst_n = 1'b1;
        repeat (4) @(posedge user_clk);
        $display("PASS [0_RESET]: idle outputs and hardwired dwaddr/byte_en/rd_en verified");

        // Test 1a: Strictly 1-cycle wr_en pulse (done asserted on cycle 1) + bit-15 mask
        begin : t1a_strict_1cyc
            reg d0, t0;
            d0 = o_done_tog;
            t0 = o_timeout_tog;
            stub_latency = -1;
            @(posedge user_clk);
            i_req_dcmd <= 16'hA030;
            i_req_tog  <= ~i_req_tog;
            wait (o_cfg_mgmt_wr_en === 1'b1);
            #1;
            if (o_cfg_mgmt_di !== 32'h0000_2030) begin
                $display("FATAL [T1A_1CYC]: di=0x%08X != 0x0000_2030", o_cfg_mgmt_di);
                $fatal(1);
            end
            i_cfg_mgmt_rd_wr_done <= 1'b1;
            @(posedge user_clk);
            #1;
            i_cfg_mgmt_rd_wr_done <= 1'b0;
            if (o_cfg_mgmt_wr_en !== 1'b0 || o_busy !== 1'b0 || o_done_tog === d0 || o_timeout_tog !== t0) begin
                $display("FATAL [T1A_1CYC]: wr_en=%b busy=%b done_chg=%b to_chg=%b",
                         o_cfg_mgmt_wr_en, o_busy, (o_done_tog !== d0), (o_timeout_tog !== t0));
                $fatal(1);
            end
            @(posedge user_clk);
            #1;
            if (last_wr_high_cyc !== 1) begin
                $display("FATAL [T1A_1CYC]: mon_cnt=%0d != 1", last_wr_high_cyc);
                $fatal(1);
            end
            $display("PASS [T1A_1CYC]: dcmd_in=0xA030 -> di=0x0000_2030, wr_en_cyc=%0d, timeout=0", last_wr_high_cyc);
        end
        @(posedge user_clk);

        // Test 1b: Registered 1-cycle stub response (wr_en HIGH for 2 cycles)
        run_single_write(16'hA830, 1, 0, 2, "T1B_STUB_1C");

        // Test 2: 5-cycle delayed rd_wr_done (wr_en held continuously HIGH for 6 cycles)
        run_single_write(16'h2810, 5, 0, 6, "T2_5CYC_DELAY");

        // Test 3: Back-to-back writes (0xFFFF -> 0x7FFF, pending toggle 0x5010 issued while busy)
        done_b2b0    = o_done_tog;
        to_b2b       = o_timeout_tog;
        stub_latency = 2;
        @(posedge user_clk);
        i_req_dcmd <= 16'hFFFF;
        i_req_tog  <= ~i_req_tog;
        wait (o_cfg_mgmt_wr_en === 1'b1);
        #1;
        if (o_cfg_mgmt_di !== 32'h0000_7FFF) begin
            $display("FATAL [T3_B2B_A]: di=0x%08X != 0x0000_7FFF", o_cfg_mgmt_di);
            $fatal(1);
        end
        @(posedge user_clk);
        i_req_dcmd <= 16'h5010;
        i_req_tog  <= ~i_req_tog;

        wait (o_done_tog !== done_b2b0);
        done_b2b1 = o_done_tog;
        #1;
        if (o_cfg_mgmt_wr_en !== 1'b0) begin
            $display("FATAL [T3_B2B]: missing LOW idle cycle between back-to-back writes");
            $fatal(1);
        end
        cyc_b2b = 0;
        while (!o_cfg_mgmt_wr_en && cyc_b2b < 16) begin
            @(posedge user_clk);
            #1;
            cyc_b2b = cyc_b2b + 1;
        end
        if (!o_cfg_mgmt_wr_en || o_cfg_mgmt_di !== 32'h0000_5010) begin
            $display("FATAL [T3_B2B_B]: wr_en=%b di=0x%08X != 0x0000_5010", o_cfg_mgmt_wr_en, o_cfg_mgmt_di);
            $fatal(1);
        end
        wait (o_done_tog !== done_b2b1);
        #1;
        if (o_timeout_tog !== to_b2b || o_busy !== 1'b0) begin
            $display("FATAL [T3_B2B_B]: timeout_chg=%b busy=%b", (o_timeout_tog !== to_b2b), o_busy);
            $fatal(1);
        end
        $display("PASS [T3_B2B]: 0xFFFF->0x7FFF then pending 0x5010, low_gap=1, timeout=0");

        // Test 4: 64-cycle watchdog timeout recovery (wr_en HIGH for exactly 64 cycles)
        run_single_write(16'h2030, 0, 1, 64, "T4_TIMEOUT_64");

        // Test 5: Clean post-timeout recovery write
        run_single_write(16'h2830, 3, 0, 4, "T5_RECOVER");

        $display("PASS tb_pcie_cfg_dcmd_restore (ALL 5 TESTS PASSED)");
        $finish;
    end
endmodule

`default_nettype wire
