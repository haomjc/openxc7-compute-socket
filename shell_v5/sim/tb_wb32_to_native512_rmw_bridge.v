`timescale 1ns/1ps
`default_nettype none

module tb_wb32_to_native512_rmw_bridge;

    localparam integer ADDR_W    = 30;
    localparam integer MEM_LINES = 64; // 64 lines * 64B = 4 KB test window

    reg               clk = 1'b0;
    reg               rst_n = 1'b0;
    always #5 clk = ~clk;

    // Wishbone master signals
    reg               wb_cyc   = 1'b0;
    reg               wb_stb   = 1'b0;
    reg               wb_we    = 1'b0;
    reg  [ADDR_W-1:0] wb_adr   = {ADDR_W{1'b0}};
    reg  [31:0]       wb_dat_w = 32'd0;
    reg  [3:0]        wb_sel   = 4'd0;
    wire              wb_ack;
    wire [31:0]       wb_dat_r;
    wire              wb_err;

    // Coherence controls
    reg               flush_req = 1'b0;
    reg               inval_req = 1'b0;
    wire              busy;
    wire              dirty;

    // Native 512-bit DDR3 signals
    wire              m_req_valid;
    wire              m_req_we;
    wire [24:0]       m_req_addr;
    wire [511:0]      m_req_wdata;
    reg               m_req_ready = 1'b0;
    reg               m_wr_done   = 1'b0;
    reg               m_rd_valid  = 1'b0;
    reg  [511:0]      m_rd_data   = 512'd0;
    wire              m_rd_ready;

    wb32_to_native512_rmw_bridge #(
        .ADDR_W(ADDR_W)
    ) dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .i_wb_cyc         (wb_cyc),
        .i_wb_stb         (wb_stb),
        .i_wb_we          (wb_we),
        .i_wb_adr         (wb_adr),
        .i_wb_dat_w       (wb_dat_w),
        .i_wb_sel         (wb_sel),
        .o_wb_ack         (wb_ack),
        .o_wb_dat_r       (wb_dat_r),
        .o_wb_err         (wb_err),
        .i_flush_req      (flush_req),
        .i_invalidate_req (inval_req),
        .o_busy           (busy),
        .o_dirty          (dirty),
        .o_m_req_valid    (m_req_valid),
        .o_m_req_we       (m_req_we),
        .o_m_req_addr     (m_req_addr),
        .o_m_req_wdata    (m_req_wdata),
        .i_m_req_ready    (m_req_ready),
        .i_m_wr_done      (m_wr_done),
        .i_m_rd_valid     (m_rd_valid),
        .i_m_rd_data      (m_rd_data),
        .o_m_rd_ready     (m_rd_ready)
    );

    // Backing 512b DDR3 model & golden byte scoreboard
    reg [511:0] ddr_mem [0:MEM_LINES-1];
    reg [7:0]   gold_bytes [0:MEM_LINES*64-1];

    integer     rd_cnt;
    integer     wr_cnt;
    integer     err_cnt;

    // DDR3 request tracker with configurable / randomized stall
    reg         rand_stall_en = 1'b0;
    reg [31:0]  lfsr = 32'hACE1_2027;
    reg         wr_pending = 1'b0;
    reg [3:0]   wr_delay   = 4'd0;
    reg         rd_pending = 1'b0;
    reg [3:0]   rd_delay   = 4'd0;
    reg [24:0]  rd_addr_q  = 25'd0;

    function [31:0] next_lfsr;
        input [31:0] s;
        begin
            next_lfsr = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            m_req_ready <= 1'b0;
            m_wr_done   <= 1'b0;
            m_rd_valid  <= 1'b0;
            m_rd_data   <= 512'd0;
            wr_pending  <= 1'b0;
            wr_delay    <= 4'd0;
            rd_pending  <= 1'b0;
            rd_delay    <= 4'd0;
            rd_addr_q   <= 25'd0;
            rd_cnt      <= 0;
            wr_cnt      <= 0;
            lfsr        <= 32'hACE1_2027;
        end else begin
            lfsr       <= next_lfsr(lfsr);
            m_wr_done  <= 1'b0;
            m_rd_valid <= 1'b0;

            if (rand_stall_en) begin
                m_req_ready <= !wr_pending && !rd_pending && (lfsr[1:0] != 2'b00);
            end else begin
                m_req_ready <= !wr_pending && !rd_pending;
            end

            // Accept new request on handshake
            if (m_req_valid && m_req_ready) begin
                if (m_req_addr >= MEM_LINES) begin
                    $display("FAIL: out-of-range DDR3 addr %0d", m_req_addr);
                    err_cnt = err_cnt + 1;
                end else if (m_req_we) begin
                    ddr_mem[m_req_addr] <= m_req_wdata;
                    wr_pending <= 1'b1;
                    wr_delay   <= rand_stall_en ? {2'b00, lfsr[5:4]} : 4'd1;
                    wr_cnt     <= wr_cnt + 1;
                end else begin
                    rd_addr_q  <= m_req_addr;
                    rd_pending <= 1'b1;
                    rd_delay   <= rand_stall_en ? {2'b00, lfsr[7:6]} : 4'd2;
                    rd_cnt     <= rd_cnt + 1;
                end
            end

            // Complete write
            if (wr_pending) begin
                if (wr_delay == 4'd0) begin
                    m_wr_done  <= 1'b1;
                    wr_pending <= 1'b0;
                end else begin
                    wr_delay <= wr_delay - 4'd1;
                end
            end

            // Complete read
            if (rd_pending) begin
                if (rd_delay == 4'd0) begin
                    if (m_rd_ready) begin
                        m_rd_valid <= 1'b1;
                        m_rd_data  <= ddr_mem[rd_addr_q];
                        rd_pending <= 1'b0;
                    end
                end else begin
                    rd_delay <= rd_delay - 4'd1;
                end
            end
        end
    end

    // Track zero-err and double-ack guard
    reg prev_ack = 1'b0;
    always @(posedge clk) begin
        if (!rst_n) begin
            prev_ack <= 1'b0;
        end else begin
            if (wb_err !== 1'b0) begin
                $display("FAIL: o_wb_err asserted at t=%0t", $time);
                err_cnt = err_cnt + 1;
            end
            if (wb_ack && prev_ack) begin
                $display("FAIL: back-to-back double ack detected at t=%0t", $time);
                err_cnt = err_cnt + 1;
            end
            if (wb_ack && !(wb_cyc && wb_stb)) begin
                $display("FAIL: spurious ack when cyc/stb low at t=%0t", $time);
                err_cnt = err_cnt + 1;
            end
            prev_ack <= wb_ack;
        end
    end

    // Helper tasks
    task automatic wb_write;
        input [24:0] line_idx;
        input [3:0]  word_idx;
        input [31:0] data;
        input [3:0]  sel;
        integer      bi;
        integer      base;
        integer      timeout;
        begin
            @(negedge clk);
            wb_cyc   = 1'b1;
            wb_stb   = 1'b1;
            wb_we    = 1'b1;
            wb_adr   = {1'b0, line_idx, word_idx};
            wb_dat_w = data;
            wb_sel   = sel;
            timeout  = 0;
            @(posedge clk);
            while (!wb_ack) begin
                timeout = timeout + 1;
                if (timeout > 100) begin
                    $display("FAIL: wb_write timeout line=%0d word=%0d", line_idx, word_idx);
                    err_cnt = err_cnt + 1;
                    disable wb_write;
                end
                @(posedge clk);
            end
            @(negedge clk);
            wb_cyc = 1'b0;
            wb_stb = 1'b0;
            wb_we  = 1'b0;

            base = line_idx * 64 + word_idx * 4;
            for (bi = 0; bi < 4; bi = bi + 1) begin
                if (sel[bi]) gold_bytes[base + bi] = data[bi*8 +: 8];
            end
        end
    endtask

    task automatic wb_read_check;
        input [24:0] line_idx;
        input [3:0]  word_idx;
        integer      base;
        reg [31:0]   exp;
        integer      timeout;
        begin
            @(negedge clk);
            wb_cyc   = 1'b1;
            wb_stb   = 1'b1;
            wb_we    = 1'b0;
            wb_adr   = {1'b0, line_idx, word_idx};
            wb_dat_w = 32'd0;
            wb_sel   = 4'hF;
            timeout  = 0;
            @(posedge clk);
            while (!wb_ack) begin
                timeout = timeout + 1;
                if (timeout > 100) begin
                    $display("FAIL: wb_read timeout line=%0d word=%0d", line_idx, word_idx);
                    err_cnt = err_cnt + 1;
                    disable wb_read_check;
                end
                @(posedge clk);
            end
            base = line_idx * 64 + word_idx * 4;
            exp  = {gold_bytes[base+3], gold_bytes[base+2], gold_bytes[base+1], gold_bytes[base+0]};
            if (wb_dat_r !== exp) begin
                $display("FAIL: read mismatch line=%0d word=%0d got=%08h exp=%08h",
                         line_idx, word_idx, wb_dat_r, exp);
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            wb_cyc = 1'b0;
            wb_stb = 1'b0;
        end
    endtask

    task automatic wb_burst_read_8_check;
        input [24:0] line_idx;
        input [3:0]  start_word;
        integer      k;
        integer      base;
        reg [31:0]   exp;
        integer      timeout;
        begin
            @(negedge clk);
            wb_cyc = 1'b1;
            wb_stb = 1'b1;
            wb_we  = 1'b0;
            wb_sel = 4'hF;
            for (k = 0; k < 8; k = k + 1) begin
                wb_adr = {1'b0, line_idx, (start_word + k[3:0])};
                timeout = 0;
                @(posedge clk);
                while (!wb_ack) begin
                    timeout = timeout + 1;
                    if (timeout > 100) begin
                        $display("FAIL: burst read timeout k=%0d", k);
                        err_cnt = err_cnt + 1;
                        disable wb_burst_read_8_check;
                    end
                    @(posedge clk);
                end
                base = line_idx * 64 + ((start_word + k) & 15) * 4;
                exp  = {gold_bytes[base+3], gold_bytes[base+2], gold_bytes[base+1], gold_bytes[base+0]};
                if (wb_dat_r !== exp) begin
                    $display("FAIL: burst mismatch line=%0d word=%0d got=%08h exp=%08h",
                             line_idx, (start_word + k) & 15, wb_dat_r, exp);
                    err_cnt = err_cnt + 1;
                end
                // Advance address while keeping cyc/stb high (VexRiscv burst)
                @(negedge clk);
            end
            wb_cyc = 1'b0;
            wb_stb = 1'b0;
        end
    endtask

    task automatic do_flush;
        integer timeout;
        begin
            @(negedge clk);
            flush_req = 1'b1;
            @(posedge clk);
            @(negedge clk);
            flush_req = 1'b0;
            timeout = 0;
            while (busy) begin
                timeout = timeout + 1;
                if (timeout > 100) begin
                    $display("FAIL: flush timeout");
                    err_cnt = err_cnt + 1;
                    disable do_flush;
                end
                @(posedge clk);
            end
        end
    endtask

    task automatic do_invalidate;
        integer timeout;
        begin
            @(negedge clk);
            inval_req = 1'b1;
            @(posedge clk);
            @(negedge clk);
            inval_req = 1'b0;
            timeout = 0;
            while (busy) begin
                timeout = timeout + 1;
                if (timeout > 100) begin
                    $display("FAIL: invalidate timeout");
                    err_cnt = err_cnt + 1;
                    disable do_invalidate;
                end
                @(posedge clk);
            end
        end
    endtask

    task automatic check_ddr_line_matches_gold;
        input [24:0] line_idx;
        integer      bi;
        reg [511:0]  exp;
        begin
            exp = 512'd0;
            for (bi = 0; bi < 64; bi = bi + 1) begin
                exp[bi*8 +: 8] = gold_bytes[line_idx * 64 + bi];
            end
            if (ddr_mem[line_idx] !== exp) begin
                $display("FAIL: DDR line %0d mismatch!\n  got=%h\n  exp=%h",
                         line_idx, ddr_mem[line_idx], exp);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    integer i, j, rd_before, wr_before;
    integer op;
    reg [24:0] r_line;
    reg [3:0]  r_word;
    reg [3:0]  r_sel;
    reg [31:0] r_data;
    reg        r_we;
    reg [511:0] ext_line;

    initial begin
        err_cnt = 0;
        for (i = 0; i < MEM_LINES; i = i + 1) begin
            for (j = 0; j < 64; j = j + 1) begin
                gold_bytes[i*64 + j] = (i * 13 + j * 7 + 8'h5A) & 8'hFF;
                ddr_mem[i][j*8 +: 8] = gold_bytes[i*64 + j];
            end
        end

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // -----------------------------------------------------------------
        // Test 1: SB (all 4 lanes), SH (low/high), SW across all 16 words
        // -----------------------------------------------------------------
        for (i = 0; i < 16; i = i + 1) begin
            // SW baseline
            wb_write(25'd3, i[3:0], 32'h1122_3344 + (i * 32'h0101_0101), 4'b1111);
            // SB lanes 0..3
            wb_write(25'd3, i[3:0], {24'hAA_BB_CC, 8'hD0 + i[7:0]}, 4'b0001);
            wb_write(25'd3, i[3:0], {16'hDE_AD, 8'hE0 + i[7:0], 8'h99}, 4'b0010);
            wb_write(25'd3, i[3:0], {8'hFF, 8'hF0 + i[7:0], 16'h77_66}, 4'b0100);
            wb_write(25'd3, i[3:0], {8'hA0 + i[7:0], 24'h55_44_33}, 4'b1000);
            // SH low and high
            if (i[0] == 1'b0)
                wb_write(25'd3, i[3:0], {16'hBEEF, 16'h1000 + i[15:0]}, 4'b0011);
            else
                wb_write(25'd3, i[3:0], {16'h2000 + i[15:0], 16'hCAFE}, 4'b1100);
            // Zero-mask write must not alter bytes
            wb_write(25'd3, i[3:0], 32'hDEAD_BEEF, 4'b0000);
        end
        if (!dirty) begin
            $display("FAIL: Test 1 expected dirty=1");
            err_cnt = err_cnt + 1;
        end
        for (i = 0; i < 16; i = i + 1) begin
            wb_read_check(25'd3, i[3:0]);
        end
        $display("[PASS] Test 1: SB/SH/SW across all 16 words of 64B line");

        // -----------------------------------------------------------------
        // Test 2: Eviction + dirty writeback to DDR3 + re-read verification
        // -----------------------------------------------------------------
        wr_before = wr_cnt;
        wb_write(25'd7, 4'd2, 32'hCAFE_BABE, 4'b1111); // evicts line 3
        if ((wr_cnt - wr_before) != 1) begin
            $display("FAIL: Test 2 expected 1 writeback on eviction, got %0d", wr_cnt - wr_before);
            err_cnt = err_cnt + 1;
        end
        check_ddr_line_matches_gold(25'd3);
        wb_read_check(25'd3, 4'd5); // evicts line 7, reloads line 3
        check_ddr_line_matches_gold(25'd7);
        for (i = 0; i < 16; i = i + 1) begin
            wb_read_check(25'd3, i[3:0]);
        end
        $display("[PASS] Test 2: Line eviction, dirty writeback, and reload");

        // -----------------------------------------------------------------
        // Test 3: 8-word incrementing burst read (1 DDR3 read per 64B line)
        // -----------------------------------------------------------------
        rd_before = rd_cnt;
        wb_burst_read_8_check(25'd12, 4'd0);
        if ((rd_cnt - rd_before) != 1) begin
            $display("FAIL: Test 3 expected 1 DDR3 read for 8-word burst, got %0d", rd_cnt - rd_before);
            err_cnt = err_cnt + 1;
        end
        rd_before = rd_cnt;
        wb_burst_read_8_check(25'd12, 4'd8);
        if ((rd_cnt - rd_before) != 0) begin
            $display("FAIL: Test 3 expected 0 DDR3 reads on second half of cached line, got %0d", rd_cnt - rd_before);
            err_cnt = err_cnt + 1;
        end
        $display("[PASS] Test 3: 8-word burst refill (1 DDR3 read per 64B line)");

        // -----------------------------------------------------------------
        // Test 4: Explicit flush & invalidate coherence with external DMA
        // -----------------------------------------------------------------
        wb_write(25'd15, 4'd4, 32'h55AA_1234, 4'b1111);
        if (!dirty) begin
            $display("FAIL: Test 4 expected dirty=1 before flush");
            err_cnt = err_cnt + 1;
        end
        wr_before = wr_cnt;
        do_flush();
        if (dirty || ((wr_cnt - wr_before) != 1)) begin
            $display("FAIL: Test 4 flush did not writeback cleanly (dirty=%0d wr_delta=%0d)",
                     dirty, wr_cnt - wr_before);
            err_cnt = err_cnt + 1;
        end
        check_ddr_line_matches_gold(25'd15);

        // External DMA overwrites line 15 in DDR3 while bridge still holds valid clean copy
        ext_line = 512'd0;
        for (j = 0; j < 64; j = j + 1) begin
            gold_bytes[15*64 + j] = 8'hC0 ^ j[7:0];
            ext_line[j*8 +: 8]    = gold_bytes[15*64 + j];
        end
        ddr_mem[15] = ext_line;

        wr_before = wr_cnt;
        do_invalidate();
        if ((wr_cnt - wr_before) != 0) begin
            $display("FAIL: Test 4 clean invalidate should not writeback, got %0d", wr_cnt - wr_before);
            err_cnt = err_cnt + 1;
        end
        rd_before = rd_cnt;
        wb_read_check(25'd15, 4'd4);
        if ((rd_cnt - rd_before) != 1) begin
            $display("FAIL: Test 4 read after invalidate must miss DDR3, got %0d", rd_cnt - rd_before);
            err_cnt = err_cnt + 1;
        end

        // Dirty invalidate + simultaneous DMA change on another line
        wb_write(25'd15, 4'd9, 32'h8877_6655, 4'b0111);
        wr_before = wr_cnt;
        do_invalidate();
        if (dirty || ((wr_cnt - wr_before) != 1)) begin
            $display("FAIL: Test 4 dirty invalidate failed (dirty=%0d wr_delta=%0d)",
                     dirty, wr_cnt - wr_before);
            err_cnt = err_cnt + 1;
        end
        check_ddr_line_matches_gold(25'd15);
        // Same-cycle flush + WB hit race check
        @(negedge clk);
        wb_cyc    = 1'b1;
        wb_stb    = 1'b1;
        wb_we     = 1'b1;
        wb_adr    = {1'b0, 25'd15, 4'd1};
        wb_dat_w  = 32'h3344_5566;
        wb_sel    = 4'b1111;
        flush_req = 1'b1;
        @(posedge clk);
        while (!wb_ack) @(posedge clk);
        gold_bytes[15*64 + 4] = 8'h66;
        gold_bytes[15*64 + 5] = 8'h55;
        gold_bytes[15*64 + 6] = 8'h44;
        gold_bytes[15*64 + 7] = 8'h33;
        @(negedge clk);
        wb_cyc    = 1'b0;
        wb_stb    = 1'b0;
        wb_we     = 1'b0;
        flush_req = 1'b0;
        while (busy) @(posedge clk);
        check_ddr_line_matches_gold(25'd15);
        $display("[PASS] Test 4: Explicit flush, invalidate, and same-cycle race");

        // -----------------------------------------------------------------
        // Test 5: 300 randomized narrow/wide ops + flushes/invalidates under
        //         randomized DDR3 backpressure stalls
        // -----------------------------------------------------------------
        rand_stall_en = 1'b1;
        for (op = 0; op < 300; op = op + 1) begin
            r_line = {20'd0, lfsr[12:8] ^ lfsr[4:0]}; // focus on 32 lines for heavy hits + evictions
            r_word = lfsr[16:13];
            r_sel  = lfsr[20:17];
            r_data = lfsr ^ (op * 32'h9E37_79B9);
            r_we   = lfsr[21];

            if ((op % 29) == 0) begin
                do_flush();
                check_ddr_line_matches_gold(r_line);
            end else if ((op % 47) == 0) begin
                do_invalidate();
            end else if (r_we) begin
                wb_write(r_line, r_word, r_data, r_sel);
            end else begin
                wb_read_check(r_line, r_word);
            end
        end
        do_flush();
        for (i = 0; i < 32; i = i + 1) begin
            check_ddr_line_matches_gold(i[24:0]);
        end
        $display("[PASS] Test 5: 300 randomized ops w/ DDR3 stalls (rd=%0d, wr=%0d)", rd_cnt, wr_cnt);

        if (err_cnt == 0) begin
            $display("ALL PASS: tb_wb32_to_native512_rmw_bridge (0 errors)");
        end else begin
            $display("FAIL: tb_wb32_to_native512_rmw_bridge (%0d errors)", err_cnt);
            $fatal(1);
        end
        $finish;
    end

endmodule
`default_nettype wire
