`default_nettype none
`timescale 1ps / 1ps

module tb_vec_mac_ch0_dsp48_v1;
    `include "compute_socket_v1_defs.vh"

    localparam [10:0] REG_BASE_X     = 11'h040;
    localparam [10:0] REG_BASE_Y     = 11'h044;
    localparam [10:0] REG_BASE_Z     = 11'h048;
    localparam [10:0] REG_N_BURSTS   = 11'h04C;
    localparam [10:0] REG_ALPHA      = 11'h050;
    localparam [10:0] REG_BETA       = 11'h054;
    localparam [10:0] REG_SHIFT      = 11'h058;
    localparam [10:0] REG_DOT_LO     = 11'h05C;
    localparam [10:0] REG_DOT_HI     = 11'h060;
    localparam [10:0] REG_BEATS_DONE = 11'h064;

    shell_bfm #(
        .ENABLE_CH0    (1),
        .ENABLE_CH1    (0),
        .ENABLE_AXIS   (0),
        .MEM_DEPTH     (512),
        .CH0_RD_LAT    (7),
        .STALL_PCT_CH0 (35)
    ) u_bfm ();

    integer errors;

    task check_eq32(input [255:0] label, input [31:0] got, input [31:0] exp);
        begin
            if (got !== exp) begin
                $display("FAIL: %0s got=0x%08h exp=0x%08h", label, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    task run_case(
        input integer n_bursts,
        input integer base_x,
        input integer base_y,
        input integer base_z,
        input signed [15:0] alpha,
        input signed [15:0] beta,
        input [3:0] shift,
        input integer tag
    );
        integer b, k, poll_i;
        reg [511:0] lx, ly, lz;
        reg signed [15:0] xv, yv, got_z, exp_z;
        reg signed [31:0] prod;
        reg signed [63:0] exp_dot, got_dot;
        reg [31:0] st, lo, hi, beats;
        begin
            exp_dot = 64'sd0;
            for (b = 0; b < n_bursts; b = b + 1) begin
                lx = 512'd0;
                ly = 512'd0;
                lz = {32{16'hBEEF}};
                for (k = 0; k < 32; k = k + 1) begin
                    xv = $signed(((b * 37 + k * 19 + tag * 11) & 16'h01FF) - 16'sd256);
                    yv = $signed(((b * 53 - k * 23 + tag * 17) & 16'h01FF) - 16'sd256);
                    lx[16*k +: 16] = xv;
                    ly[16*k +: 16] = yv;
                    exp_dot = exp_dot + ($signed({{16{xv[15]}}, xv}) * $signed({{16{yv[15]}}, yv}));
                end
                u_bfm.mem_write_512(0, base_x + b, lx);
                u_bfm.mem_write_512(0, base_y + b, ly);
                u_bfm.mem_write_512(0, base_z + b, lz);
            end

            u_bfm.csr_write(REG_BASE_X,   base_x);
            u_bfm.csr_write(REG_BASE_Y,   base_y);
            u_bfm.csr_write(REG_BASE_Z,   base_z);
            u_bfm.csr_write(REG_N_BURSTS, n_bursts);
            u_bfm.csr_write(REG_ALPHA,    {{16{alpha[15]}}, alpha});
            u_bfm.csr_write(REG_BETA,     {{16{beta[15]}}, beta});
            u_bfm.csr_write(REG_SHIFT,    {28'd0, shift});
            u_bfm.csr_write(SOCK_REG_CTRL, 32'h5); // CLR_DONE | START

            st = 32'd0;
            for (poll_i = 0; poll_i < 1000 && !st[1]; poll_i = poll_i + 1) begin
                u_bfm.csr_read(SOCK_REG_STATUS, st);
            end
            check_eq32("CASE_ST", st, 32'h2);

            u_bfm.csr_read(REG_DOT_LO, lo);
            u_bfm.csr_read(REG_DOT_HI, hi);
            u_bfm.csr_read(REG_BEATS_DONE, beats);
            got_dot = {hi, lo};
            check_eq32("CASE_BEATS", beats, n_bursts);
            if (got_dot !== exp_dot) begin
                $display("FAIL tag=%0d DOT got=0x%016h exp=0x%016h", tag, got_dot, exp_dot);
                errors = errors + 1;
            end

            for (b = 0; b < n_bursts; b = b + 1) begin
                u_bfm.mem_read_512(0, base_x + b, lx);
                u_bfm.mem_read_512(0, base_y + b, ly);
                u_bfm.mem_read_512(0, base_z + b, lz);
                for (k = 0; k < 32; k = k + 1) begin
                    xv = $signed(lx[16*k +: 16]);
                    yv = $signed(ly[16*k +: 16]);
                    prod = ($signed({{16{xv[15]}}, xv}) * $signed({{16{alpha[15]}}, alpha}))
                         + ($signed({{16{yv[15]}}, yv}) * $signed({{16{beta[15]}}, beta}));
                    exp_z = prod >>> shift;
                    got_z = $signed(lz[16*k +: 16]);
                    if (got_z !== exp_z) begin
                        $display("FAIL tag=%0d b=%0d k=%0d got=0x%04h exp=0x%04h", tag, b, k, got_z, exp_z);
                        errors = errors + 1;
                    end
                end
            end
            $display("PASS [case %0d] n=%0d alpha=%0d beta=%0d shift=%0d dot=%0d", tag, n_bursts, alpha, beta, shift, got_dot);
        end
    endtask

    reg [31:0] rv;
    initial begin
        errors = 0;
        u_bfm.boot_reset();

        u_bfm.csr_read(SOCK_REG_MAGIC,     rv); check_eq32("MAGIC",     rv, SOCK_MAGIC);
        u_bfm.csr_read(SOCK_REG_ABI_VER,   rv); check_eq32("ABI_VER",   rv, SOCK_ABI_VER);
        u_bfm.csr_read(SOCK_REG_VENDOR_ID, rv); check_eq32("VENDOR_ID", rv, 32'h4F50_454E);
        u_bfm.csr_read(SOCK_REG_KERNEL_ID, rv); check_eq32("KERNEL_ID", rv, 32'hD0C0_0048);
        u_bfm.csr_read(SOCK_REG_CAP_FLAGS, rv); check_eq32("CAP_FLAGS", rv, SOCK_CAP_CH0 | SOCK_CAP_DSP48);
        u_bfm.csr_read(SOCK_REG_CLK_KHZ,   rv); check_eq32("CLK_KHZ",   rv, 32'd100_000);

        run_case(1, 0,  16, 32,  16'sd3, -16'sd2, 4'd0, 1);
        run_case(8, 64, 80, 96, -16'sd5,  16'sd7, 4'd3, 2);

        if (errors != 0) begin
            $display("TB_VEC_MAC_CH0_DSP48_V1: FAILED errors=%0d", errors);
            $fatal(1);
        end
        $display("TB_VEC_MAC_CH0_DSP48_V1: ALL PASS");
        $finish;
    end
endmodule

`default_nettype wire
