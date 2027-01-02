`default_nettype none
`timescale 1ps / 1ps

module tb_riscv_vex_v1;
    `include "compute_socket_v1_defs.vh"

    localparam [10:0] REG_BOOT_ADDR     = 11'h040;
    localparam [10:0] REG_UART_TX_POP   = 11'h044;
    localparam [10:0] REG_UART_RX_PUSH  = 11'h048;
    localparam [10:0] REG_UART_STATUS   = 11'h04C;
    localparam [10:0] REG_CPU_RESULT0   = 11'h050;
    localparam [10:0] REG_CPU_RESULT1   = 11'h054;
    localparam [10:0] REG_CLINT_MTIME_L = 11'h058;
    localparam [10:0] REG_CLINT_MTIME_H = 11'h05C;

    localparam [31:0] EXP_CHECKSUM      = 32'h9B49_7EAA;
    localparam integer EXP_LEN          = 19;

    shell_bfm #(
        .ENABLE_CH0    (1),
        .ENABLE_CH1    (0),
        .ENABLE_AXIS   (0),
        .MEM_DEPTH     (512),
        .CH0_RD_LAT    (5),
        .STALL_PCT_CH0 (25)
    ) u_bfm ();

    reg [7:0] exp_str [0:EXP_LEN-1];
    reg [7:0] got_str [0:63];
    integer   got_len;
    integer   errors;

    task check_eq32(input [255:0] label, input [31:0] got, input [31:0] exp);
        begin
            if (got !== exp) begin
                $display("FAIL: %0s got=0x%08h exp=0x%08h", label, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    reg [31:0]  rval, st, popv, res0, res1, mtime_lo, cyc;
    reg [511:0] ddr_line;
    integer     poll_i, drain_i, k;

    initial begin
        errors  = 0;
        got_len = 0;
        for (k = 0; k < 64; k = k + 1) got_str[k] = 8'd0;

        // "HELLO YPCB RV32 OK\n"
        exp_str[0]  = "H"; exp_str[1]  = "E"; exp_str[2]  = "L"; exp_str[3]  = "L";
        exp_str[4]  = "O"; exp_str[5]  = " "; exp_str[6]  = "Y"; exp_str[7]  = "P";
        exp_str[8]  = "C"; exp_str[9]  = "B"; exp_str[10] = " "; exp_str[11] = "R";
        exp_str[12] = "V"; exp_str[13] = "3"; exp_str[14] = "2"; exp_str[15] = " ";
        exp_str[16] = "O"; exp_str[17] = "K"; exp_str[18] = 8'h0A;

        // 1. Reset socket and preload firmware into CH0 DDR3 (after BFM initial zero-fill)
        u_bfm.boot_reset();
        $readmemh("kernels/riscv_vex_v1/firmware/fw_512b.hex", u_bfm.mem0);
        if (u_bfm.mem0[0] === 512'd0) begin
            $display("FAIL: fw_512b.hex failed to load (mem0[0] == 0)");
            $fatal(1);
        end

        // 2. Verify discovery registers and default CPU-held-in-reset state
        u_bfm.csr_read(SOCK_REG_MAGIC,     rval); check_eq32("SOCK_MAGIC",     rval, SOCK_MAGIC);
        u_bfm.csr_read(SOCK_REG_ABI_VER,   rval); check_eq32("SOCK_ABI_VER",   rval, SOCK_ABI_VER);
        u_bfm.csr_read(SOCK_REG_VENDOR_ID, rval); check_eq32("VENDOR_ID",      rval, 32'h4F50_454E);
        u_bfm.csr_read(SOCK_REG_KERNEL_ID, rval); check_eq32("KERNEL_ID",      rval, 32'h5256_3332);
        u_bfm.csr_read(SOCK_REG_CAP_FLAGS, rval); check_eq32("CAP_FLAGS",      rval, SOCK_CAP_CH0 | SOCK_CAP_SELFTEST);
        u_bfm.csr_read(SOCK_REG_CLK_KHZ,   rval); check_eq32("CLK_KHZ",        rval, 32'd100_000);
        u_bfm.csr_read(SOCK_REG_STATUS,    rval); check_eq32("INIT_STATUS",    rval, 32'd0);

        // 3. Configure BOOT_ADDR and Host->CPU mailbox
        u_bfm.csr_write(REG_BOOT_ADDR,   32'h0000_0000);
        u_bfm.csr_read (REG_BOOT_ADDR,   rval); check_eq32("BOOT_ADDR",        rval, 32'h0000_0000);
        u_bfm.csr_write(SOCK_REG_SCRATCH, 32'h1234_5678);
        u_bfm.csr_read (SOCK_REG_SCRATCH, rval); check_eq32("SCRATCH",         rval, 32'h1234_5678);

        // 4. Test Host -> CPU RX FIFO path
        u_bfm.csr_read (REG_UART_STATUS, rval); check_eq32("UART_ST_INIT",     rval, 32'd0);
        u_bfm.csr_write(REG_UART_RX_PUSH, 32'h0000_00A5);
        u_bfm.csr_write(REG_UART_RX_PUSH, 32'h0000_005A);
        u_bfm.csr_read (REG_UART_STATUS, rval);
        if (rval[14:8] !== 7'd2 || rval[15] !== 1'b0) begin
            $display("FAIL: UART_RX_PUSH count mismatch: status=0x%08h", rval);
            errors = errors + 1;
        end

        // 5. Release CPU reset (CTRL = CPU_RUN)
        u_bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0001);

        // 6. Poll UART_TX_POP & STATUS until done_sticky == 1 (generous timeout)
        st = 32'd0;
        for (poll_i = 0; poll_i < 40000 && !st[1]; poll_i = poll_i + 1) begin
            for (drain_i = 0; drain_i < 8; drain_i = drain_i + 1) begin
                u_bfm.csr_read(REG_UART_TX_POP, popv);
                if (popv[8]) begin
                    if (got_len < 64) begin
                        got_str[got_len] = popv[7:0];
                        got_len = got_len + 1;
                    end
                    $write("%c", popv[7:0]);
                end else begin
                    drain_i = 8;
                end
            end
            u_bfm.csr_read(SOCK_REG_STATUS, st);
        end

        // Drain any remaining TX bytes after done_sticky
        for (drain_i = 0; drain_i < 64; drain_i = drain_i + 1) begin
            u_bfm.csr_read(REG_UART_TX_POP, popv);
            if (popv[8]) begin
                if (got_len < 64) begin
                    got_str[got_len] = popv[7:0];
                    got_len = got_len + 1;
                end
                $write("%c", popv[7:0]);
            end else begin
                drain_i = 64;
            end
        end

        u_bfm.csr_read(SOCK_REG_STATUS, st);
        if (!st[1]) begin
            $display("FAIL: Timeout waiting for done_sticky! status=0x%08h polls=%0d", st, poll_i);
            errors = errors + 1;
        end
        if (st[2]) begin
            $display("FAIL: err_sticky asserted! status=0x%08h", st);
            errors = errors + 1;
        end
        if (st[3] || st[4]) begin
            $display("FAIL: wb bridge not clean idle after DONE! status=0x%08h", st);
            errors = errors + 1;
        end

        // 7. Verify exact UART output string
        if (got_len !== EXP_LEN) begin
            $display("FAIL: UART len=%0d exp=%0d", got_len, EXP_LEN);
            errors = errors + 1;
        end else begin
            for (k = 0; k < EXP_LEN; k = k + 1) begin
                if (got_str[k] !== exp_str[k]) begin
                    $display("FAIL: UART byte[%0d] got=0x%02h exp=0x%02h", k, got_str[k], exp_str[k]);
                    errors = errors + 1;
                end
            end
        end

        // 8. Verify CPU drained RX FIFO, results, CLINT mtime, cycle counter, and DDR3 line
        u_bfm.csr_read(REG_UART_STATUS,   rval);
        check_eq32("UART_ST_FINAL", rval, 32'd0);

        u_bfm.csr_read(REG_CPU_RESULT0,   res0);
        check_eq32("CPU_RESULT0", res0, EXP_CHECKSUM);

        u_bfm.csr_read(REG_CPU_RESULT1,   res1);
        if (res1 === 32'd0 || ^res1 === 1'bx) begin
            $display("FAIL: CPU_RESULT1 (mtime delta) invalid: 0x%08h", res1);
            errors = errors + 1;
        end

        u_bfm.csr_read(REG_CLINT_MTIME_L, mtime_lo);
        if (mtime_lo === 32'd0 || ^mtime_lo === 1'bx) begin
            $display("FAIL: CLINT_MTIME_LO invalid: 0x%08h", mtime_lo);
            errors = errors + 1;
        end

        u_bfm.csr_read(SOCK_REG_CYCLE_CNT, cyc);
        if (cyc === 32'd0 || ^cyc === 1'bx) begin
            $display("FAIL: CYCLE_CNT invalid: 0x%08h", cyc);
            errors = errors + 1;
        end

        u_bfm.mem_read_512(0, (32'h0000_3000 >> 6), ddr_line);
        check_eq32("DDR3_0x3000", ddr_line[31:0], EXP_CHECKSUM);

        // 9. Verify CPU_HOLD_RST and CLR_DONE
        u_bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0006); // HOLD_RST | CLR_DONE
        u_bfm.csr_read (SOCK_REG_STATUS, rval);
        check_eq32("POST_CLR_STATUS", rval[2:0], 3'b000);

        if (errors == 0) begin
            $display("TB_RISCV_VEX_V1: ALL PASS (polls=%0d, cyc=%0d, mtime=%0d, dt=%0d, res0=0x%08h, ddr3=0x%08h, uart_bytes=%0d)",
                     poll_i, cyc, mtime_lo, res1, res0, ddr_line[31:0], got_len);
            $finish;
        end else begin
            $display("TB_RISCV_VEX_V1: FAILED with %0d error(s)", errors);
            $fatal(1);
        end
    end
endmodule

`default_nettype wire
