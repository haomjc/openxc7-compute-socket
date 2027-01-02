`default_nettype none
`timescale 1ps / 1ps

module tb_pr_ch0_xor_v1;
    `include "compute_socket_v1_defs.vh"

    localparam [10:0] REG_BASE_BURST = 11'h040;
    localparam [10:0] REG_N_BURSTS   = 11'h044;
    localparam [10:0] REG_XOR_DIGEST = 11'h048;
    localparam [10:0] REG_FIRST_WORD = 11'h04C;
    localparam [10:0] REG_LAST_WORD  = 11'h050;
    localparam [10:0] REG_BEATS_DONE = 11'h054;

    shell_bfm #(
        .ENABLE_CH0    (1),
        .ENABLE_CH1    (0),
        .ENABLE_AXIS   (0),
        .MEM_DEPTH     (512),
        .CH0_RD_LAT    (7),
        .STALL_PCT_CH0 (35)
    ) u_bfm ();

    integer errors;
    integer i, j, poll_i;
    reg [31:0]  rv, st, exp_xor, exp_first, exp_last, w;
    reg [511:0] line;

    task check_eq32(input [255:0] label, input [31:0] got, input [31:0] exp);
        begin
            if (got !== exp) begin
                $display("FAIL: %0s got=0x%08h exp=0x%08h", label, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        errors = 0;
        u_bfm.boot_reset();

        // Preload RV32 result word at 0x3000 (burst 0xC0) and 8-beat pattern at burst 0x10..0x17
        line = 512'd0;
        line[31:0] = 32'h9B49_7EAA;
        line[63:32] = 32'h1234_5678;
        u_bfm.mem_write_512(0, 25'h00000C0, line);

        exp_xor = 32'd0;
        for (i = 0; i < 8; i = i + 1) begin
            line = 512'd0;
            for (j = 0; j < 16; j = j + 1) begin
                w = 32'hA500_0000 ^ (i << 12) ^ (j * 32'h0103_0507);
                line[j*32 +: 32] = w;
                exp_xor = exp_xor ^ w;
                if (i == 0 && j == 0) exp_first = w;
                if (i == 7 && j == 0) exp_last  = w;
            end
            u_bfm.mem_write_512(0, 25'h10 + i, line);
        end

        // 1. Discovery header checks
        u_bfm.csr_read(SOCK_REG_MAGIC,     rv); check_eq32("MAGIC",     rv, SOCK_MAGIC);
        u_bfm.csr_read(SOCK_REG_ABI_VER,   rv); check_eq32("ABI_VER",   rv, SOCK_ABI_VER);
        u_bfm.csr_read(SOCK_REG_VENDOR_ID, rv); check_eq32("VENDOR_ID", rv, 32'h4F50_454E);
        u_bfm.csr_read(SOCK_REG_KERNEL_ID, rv); check_eq32("KERNEL_ID", rv, 32'hD0B0_0102);
        u_bfm.csr_read(SOCK_REG_CAP_FLAGS, rv); check_eq32("CAP_FLAGS", rv, SOCK_CAP_CH0 | SOCK_CAP_SELFTEST);
        u_bfm.csr_read(SOCK_REG_CLK_KHZ,   rv); check_eq32("CLK_KHZ",   rv, 32'd100_000);

        // 2. Single-burst readback of RV32 result word at burst 0xC0
        u_bfm.csr_write(REG_BASE_BURST, 32'h0000_00C0);
        u_bfm.csr_write(REG_N_BURSTS,   32'd1);
        u_bfm.csr_write(SOCK_REG_CTRL,  32'd1);
        st = 32'd0;
        for (poll_i = 0; poll_i < 200 && !st[1]; poll_i = poll_i + 1) begin
            u_bfm.csr_read(SOCK_REG_STATUS, st);
        end
        check_eq32("T1_ST",    st, 32'h2);
        u_bfm.csr_read(REG_FIRST_WORD, rv); check_eq32("T1_FIRST", rv, 32'h9B49_7EAA);
        u_bfm.csr_read(REG_LAST_WORD,  rv); check_eq32("T1_LAST",  rv, 32'h9B49_7EAA);
        u_bfm.csr_read(REG_XOR_DIGEST, rv); check_eq32("T1_XOR",   rv, 32'h9B49_7EAA ^ 32'h1234_5678);
        u_bfm.csr_read(REG_BEATS_DONE, rv); check_eq32("T1_CNT",   rv, 32'd1);

        // 3. 8-burst streaming XOR under 35% stalls
        u_bfm.csr_write(REG_BASE_BURST, 32'h0000_0010);
        u_bfm.csr_write(REG_N_BURSTS,   32'd8);
        u_bfm.csr_write(SOCK_REG_CTRL,  32'h5); // CLR_DONE | START
        st = 32'd0;
        for (poll_i = 0; poll_i < 500 && !st[1]; poll_i = poll_i + 1) begin
            u_bfm.csr_read(SOCK_REG_STATUS, st);
        end
        check_eq32("T2_ST",    st, 32'h2);
        u_bfm.csr_read(REG_FIRST_WORD, rv); check_eq32("T2_FIRST", rv, exp_first);
        u_bfm.csr_read(REG_LAST_WORD,  rv); check_eq32("T2_LAST",  rv, exp_last);
        u_bfm.csr_read(REG_XOR_DIGEST, rv); check_eq32("T2_XOR",   rv, exp_xor);
        u_bfm.csr_read(REG_BEATS_DONE, rv); check_eq32("T2_CNT",   rv, 32'd8);

        // 4. N_BURSTS == 0 sets err_sticky & done_sticky
        u_bfm.csr_write(REG_N_BURSTS,   32'd0);
        u_bfm.csr_write(SOCK_REG_CTRL,  32'h5);
        u_bfm.csr_read(SOCK_REG_STATUS, st);
        check_eq32("T3_ERR_ST", st, 32'h6);

        // 5. Clear done & err sticky
        u_bfm.csr_write(SOCK_REG_CTRL,  32'h6); // ABORT | CLR_DONE
        u_bfm.csr_read(SOCK_REG_STATUS, st);
        check_eq32("T4_CLR_ST", st, 32'h0);

        if (errors == 0) begin
            $display("TB_PR_CH0_XOR_V1: ALL PASS (xor=0x%08h, first=0x%08h, last=0x%08h)", exp_xor, exp_first, exp_last);
            $finish;
        end else begin
            $display("TB_PR_CH0_XOR_V1: FAILED with %0d error(s)", errors);
            $fatal(1);
        end
    end
endmodule

`default_nettype wire
