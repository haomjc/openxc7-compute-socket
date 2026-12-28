`default_nettype none
`timescale 1ps / 1ps

// Standalone Compute Socket v1 BFM Testbench
// Select test via macro:
//   -DTEST_ANCHOR       (anchor_v1 discovery + scratch + selftest + soft reset)
//   -DTEST_ANCHOR_HANG  (anchor_v1 with SIM_HANG_ON_ADDR_7FC=1 anti-hang watchdog + recovery)
//   -DTEST_VEC_MAC      (vec_mac_512_v1 N=1,8,24 across Z_ON_CH1=0/1 + mid-flight soft reset)
//   -DTEST_AXI4_SHIM    (axi4_shim_demo_v1 N=1,12 multi-burst AXI4-128 copy+XOR+checksum)
module tb_socket_bfm;
    `include "compute_socket_v1_defs.vh"

`ifdef TEST_ANCHOR
    localparam integer EN0 = 0;
    localparam integer EN1 = 0;
    localparam integer ENAXIS = 0;
`elsif TEST_ANCHOR_HANG
    localparam integer EN0 = 0;
    localparam integer EN1 = 0;
    localparam integer ENAXIS = 0;
`elsif TEST_VEC_MAC
    localparam integer EN0 = 1;
    localparam integer EN1 = 1;
    localparam integer ENAXIS = 0;
`elsif TEST_AXI4_SHIM
    localparam integer EN0 = 1;
    localparam integer EN1 = 0;
    localparam integer ENAXIS = 0;
`elsif TEST_STREAM_XFORM
    localparam integer EN0 = 0;
    localparam integer EN1 = 0;
    localparam integer ENAXIS = 1;
`endif

    shell_bfm #(
        .ENABLE_CH0    (EN0),
        .ENABLE_CH1    (EN1),
        .ENABLE_AXIS   (ENAXIS),
        .MEM_DEPTH     (1024),
        .CH0_RD_LAT    (5),
        .CH1_RD_LAT    (11),
        .STALL_PCT_CH0 (30),
        .STALL_PCT_CH1 (40),
        .CSR_TO_CYCLES (64)
    ) bfm ();

`ifdef TEST_ANCHOR_HANG
    defparam bfm.u_dut.SIM_HANG_ON_ADDR_7FC = 1;
`endif

    reg [31:0] rd_val;

    task expect_eq32(input [127:0] tag, input [31:0] got, input [31:0] exp);
        begin
            if (got !== exp) begin
                $display("FAIL [%0s]: got=0x%08h exp=0x%08h", tag, got, exp);
                $fatal(1);
            end
        end
    endtask

    initial begin
        bfm.boot_reset();

        // Check Discovery Header common to every Compute Socket v1 kernel
        bfm.csr_read(SOCK_REG_MAGIC, rd_val);
        expect_eq32("MAGIC", rd_val, SOCK_MAGIC);
        bfm.csr_read(SOCK_REG_ABI_VER, rd_val);
        expect_eq32("ABI_VER", rd_val, SOCK_ABI_VER);
        bfm.csr_read(SOCK_REG_VENDOR_ID, rd_val);
        expect_eq32("VENDOR_ID", rd_val, 32'h4F50_454E);
        bfm.csr_read(SOCK_REG_CLK_KHZ, rd_val);
        expect_eq32("CLK_KHZ", rd_val, 32'd200_000);

        bfm.csr_write(SOCK_REG_SCRATCH, 32'h1234_ABCD);
        bfm.csr_read(SOCK_REG_SCRATCH, rd_val);
        expect_eq32("SCRATCH", rd_val, 32'h1234_ABCD);

`ifdef TEST_ANCHOR
        bfm.csr_read(SOCK_REG_KERNEL_ID, rd_val);
        expect_eq32("ANCHOR_KID", rd_val, 32'h0000_0001);
        bfm.csr_read(SOCK_REG_CAP_FLAGS, rd_val);
        expect_eq32("ANCHOR_CAP", rd_val, SOCK_CAP_SELFTEST);
        bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0001);
        bfm.wait_kernel_done(20, rd_val);
        if (!rd_val[1]) begin $display("FAIL: anchor DONE not set"); $fatal(1); end
        bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0004);
        bfm.csr_read(SOCK_REG_STATUS, rd_val);
        expect_eq32("ANCHOR_CLR", rd_val, 32'd0);
        bfm.sock_soft_reset();
        bfm.csr_read(SOCK_REG_SCRATCH, rd_val);
        expect_eq32("ANCHOR_RST_SCR", rd_val, 32'hA5A5_50C1);
        $display("PASS TEST_ANCHOR");
`endif

`ifdef TEST_ANCHOR_HANG
        // Trigger simulated hung CSR read at 0x7FC -> watchdog must return 0xDEAD_50C0
        bfm.csr_read(11'h7FC, rd_val);
        expect_eq32("HANG_SENTINEL", rd_val, SOCK_CSR_TIMEOUT_VAL);
        if (!bfm.csr_timeout_sticky) begin $display("FAIL: timeout_sticky not set!"); $fatal(1); end
        // Bridge stays locked returning timeout sentinel until soft_rst
        bfm.csr_read(SOCK_REG_MAGIC, rd_val);
        expect_eq32("LOCKED_SENTINEL", rd_val, SOCK_CSR_TIMEOUT_VAL);
        // Soft reset must cleanly unlock and restore normal CSR service
        bfm.sock_soft_reset();
        if (bfm.csr_timeout_sticky) begin $display("FAIL: timeout_sticky not cleared!"); $fatal(1); end
        bfm.csr_read(SOCK_REG_MAGIC, rd_val);
        expect_eq32("RECOVER_MAGIC", rd_val, SOCK_MAGIC);
        bfm.csr_read(SOCK_REG_KERNEL_ID, rd_val);
        expect_eq32("RECOVER_KID", rd_val, 32'h0000_0001);
        $display("PASS TEST_ANCHOR_HANG");
`endif

`ifdef TEST_VEC_MAC
        begin : blk_vmac
            integer n, k, nb, zch;
            integer base_x, base_y, base_z;
            reg signed [15:0] alpha, beta, xv, yv, zv_exp, zv_got;
            reg [3:0] sh;
            reg signed [32:0] tmp33;
            reg signed [63:0] dot_exp, dot_got;
            reg [511:0] bx, by, bz;
            reg [31:0] dlo, dhi;

            bfm.csr_read(SOCK_REG_KERNEL_ID, rd_val);
            expect_eq32("VMAC_KID", rd_val, 32'h0001_0100);

            // Run N_BURSTS=1, 8, 24 across Z_ON_CH1=0 and 1
            for (zch = 0; zch <= 1; zch = zch + 1) begin
                for (n = 0; n < 3; n = n + 1) begin
                    if (n == 0) begin nb = 1;  alpha = 16'sd3;  beta = -16'sd2; sh = 4'd0; end
                    if (n == 1) begin nb = 8;  alpha = -16'sd5; beta = 16'sd7;  sh = 4'd1; end
                    if (n == 2) begin nb = 24; alpha = 16'sd11; beta = -16'sd9; sh = 4'd2; end
                    base_x = 16;
                    base_y = 64;
                    base_z = 128;
                    dot_exp = 64'sd0;

                    for (k = 0; k < nb; k = k + 1) begin
                        integer lane;
                        bx = 512'd0; by = 512'd0;
                        for (lane = 0; lane < 32; lane = lane + 1) begin
                            xv = $signed(((k * 37 + lane * 13 + zch * 5) % 251) - 125);
                            yv = $signed(((k * 19 + lane * 29 + n * 7) % 239) - 119);
                            bx[16*lane +: 16] = xv;
                            by[16*lane +: 16] = yv;
                            dot_exp = dot_exp + ($signed(xv) * $signed(yv));
                        end
                        bfm.mem_write_512(0, base_x + k, bx);
                        bfm.mem_write_512(1, base_y + k, by);
                        bfm.mem_write_512(zch, base_z + k, 512'd0);
                    end

                    bfm.csr_write(11'h040, base_x);
                    bfm.csr_write(11'h044, base_y);
                    bfm.csr_write(11'h048, base_z);
                    bfm.csr_write(11'h04C, nb);
                    bfm.csr_write(11'h050, {{16{alpha[15]}}, alpha});
                    bfm.csr_write(11'h054, {{16{beta[15]}}, beta});
                    bfm.csr_write(11'h058, {24'd0, sh, 3'd0, zch[0]});
                    bfm.csr_write(SOCK_REG_CTRL, 32'h1);
                    bfm.wait_kernel_done(4000, rd_val);
                    if (!rd_val[1] || rd_val[2]) begin
                        $display("FAIL VMAC status=0x%08h (zch=%0d nb=%0d)", rd_val, zch, nb);
                        $fatal(1);
                    end

                    bfm.csr_read(11'h05C, dlo);
                    bfm.csr_read(11'h060, dhi);
                    dot_got = {dhi, dlo};
                    if (dot_got !== dot_exp) begin
                        $display("FAIL VMAC DOT (zch=%0d nb=%0d): got=%0d exp=%0d", zch, nb, dot_got, dot_exp);
                        $fatal(1);
                    end

                    for (k = 0; k < nb; k = k + 1) begin
                        integer lane;
                        bfm.mem_read_512(0, base_x + k, bx);
                        bfm.mem_read_512(1, base_y + k, by);
                        bfm.mem_read_512(zch, base_z + k, bz);
                        for (lane = 0; lane < 32; lane = lane + 1) begin
                            xv = $signed(bx[16*lane +: 16]);
                            yv = $signed(by[16*lane +: 16]);
                            tmp33 = ($signed(xv) * $signed(alpha)) + ($signed(yv) * $signed(beta));
                            tmp33 = tmp33 >>> sh;
                            zv_exp = tmp33[15:0];
                            zv_got = $signed(bz[16*lane +: 16]);
                            if (zv_got !== zv_exp) begin
                                $display("FAIL VMAC Z (zch=%0d nb=%0d k=%0d lane=%0d): got=%0d exp=%0d", zch, nb, k, lane, zv_got, zv_exp);
                                $fatal(1);
                            end
                        end
                    end
                    $display("  OK vec_mac_512 zch=%0d N_BURSTS=%0d dot=%0d", zch, nb, dot_got);
                end
            end

            // Mid-flight soft reset + clean recovery run
            bfm.csr_write(11'h04C, 24);
            bfm.csr_write(SOCK_REG_CTRL, 32'h1);
            repeat (10) @(posedge bfm.sys_clk);
            bfm.sock_soft_reset();
            bfm.csr_read(SOCK_REG_MAGIC, rd_val);
            expect_eq32("VMAC_POST_RST_MAGIC", rd_val, SOCK_MAGIC);
            bfm.csr_write(11'h040, 16);
            bfm.csr_write(11'h044, 64);
            bfm.csr_write(11'h048, 200);
            bfm.csr_write(11'h04C, 4);
            bfm.csr_write(11'h050, 32'd1);
            bfm.csr_write(11'h054, 32'd1);
            bfm.csr_write(11'h058, 32'd0);
            bfm.csr_write(SOCK_REG_CTRL, 32'h1);
            bfm.wait_kernel_done(4000, rd_val);
            if (!rd_val[1]) begin $display("FAIL VMAC post-reset run did not complete"); $fatal(1); end
            $display("PASS TEST_VEC_MAC (including mid-flight soft_rst recovery)");
        end
`endif

`ifdef TEST_AXI4_SHIM
        begin : blk_axi
            integer n, k, w, nb;
            reg [511:0] bs, bd, bd_exp;
            reg [31:0] mask, csum_exp, csum_got;

            bfm.csr_read(SOCK_REG_KERNEL_ID, rd_val);
            expect_eq32("AXI_KID", rd_val, 32'h0002_0001);

            for (n = 0; n < 2; n = n + 1) begin
                if (n == 0) begin nb = 1;  mask = 32'hA5A5_5A5A; end
                if (n == 1) begin nb = 12; mask = 32'h1357_9BDF; end
                csum_exp = 32'd0;
                for (k = 0; k < nb; k = k + 1) begin
                    for (w = 0; w < 16; w = w + 1)
                        bs[32*w +: 32] = 32'h1000_0000 ^ (k * 32'h0001_0003) ^ (w * 32'h0101_0203);
                    bfm.mem_write_512(0, 32 + k, bs);
                    bfm.mem_write_512(0, 256 + k, 512'd0);
                    for (w = 0; w < 16; w = w + 1)
                        csum_exp = csum_exp ^ (bs[32*w +: 32] ^ mask);
                end

                bfm.csr_write(11'h040, 32);
                bfm.csr_write(11'h044, 256);
                bfm.csr_write(11'h048, nb);
                bfm.csr_write(11'h04C, mask);
                bfm.csr_write(SOCK_REG_CTRL, 32'h1);
                bfm.wait_kernel_done(4000, rd_val);
                if (!rd_val[1] || rd_val[2]) begin
                    $display("FAIL AXI4 status=0x%08h (nb=%0d)", rd_val, nb);
                    $fatal(1);
                end
                bfm.csr_read(11'h050, csum_got);
                expect_eq32("AXI_CSUM", csum_got, csum_exp);
                for (k = 0; k < nb; k = k + 1) begin
                    bfm.mem_read_512(0, 32 + k, bs);
                    bfm.mem_read_512(0, 256 + k, bd);
                    for (w = 0; w < 16; w = w + 1)
                        bd_exp[32*w +: 32] = bs[32*w +: 32] ^ mask;
                    if (bd !== bd_exp) begin
                        $display("FAIL AXI4 data mismatch k=%0d", k);
                        $fatal(1);
                    end
                end
                $display("  OK axi4_shim_demo N_BURSTS=%0d csum=0x%08h", nb, csum_got);
            end
            $display("PASS TEST_AXI4_SHIM");
        end
`endif

`ifdef TEST_STREAM_XFORM
        begin : blk_stream
            integer pkt, b, l, nbeats, stall_c;
            reg signed [15:0] sc, bi, inv, exp_v, got_v;
            reg [3:0] sh;
            reg bypass_raw;
            reg [255:0] tx_buf [0:31];
            reg [31:0]  tx_keep[0:31];
            reg [255:0] rx_d;
            reg [31:0]  rx_k, exp_k;
            reg         rx_l, exp_l;
            reg signed [31:0] prod32;
            reg [31:0] xor_exp, got_bin, got_bout, got_pkts, got_xor, st_val;

            bfm.csr_read(SOCK_REG_KERNEL_ID, rd_val);
            expect_eq32("STRM_KID", rd_val, 32'h0003_0100);
            bfm.csr_read(SOCK_REG_CAP_FLAGS, rd_val);
            expect_eq32("STRM_CAP", rd_val, SOCK_CAP_AXIS256 | SOCK_CAP_DSP48);

            // Packet 0: 8 beats affine transform (SCALE=3, BIAS=-7, SHIFT=1), non-all-1s final tkeep
            // Packet 1: 24 beats raw passthrough (bypass_raw=1)
            // Combined under concurrent send/receive with backpressure stalls!
            for (pkt = 0; pkt < 2; pkt = pkt + 1) begin
                if (pkt == 0) begin nbeats = 8;  sc = 16'sd3; bi = -16'sd7; sh = 4'd1; bypass_raw = 1'b0; end
                else          begin nbeats = 24; sc = 16'sd5; bi =  16'sd9; sh = 4'd2; bypass_raw = 1'b1; end

                bfm.csr_write(11'h040, {{16{sc[15]}}, sc});
                bfm.csr_write(11'h044, {{16{bi[15]}}, bi});
                bfm.csr_write(11'h048, {27'd0, bypass_raw, sh});
                bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0007); // STREAM_EN=1, CLR_STATS=1, CLR_DONE=1

                for (b = 0; b < nbeats; b = b + 1) begin
                    tx_buf[b] = 256'd0;
                    for (l = 0; l < 16; l = l + 1) begin
                        inv = $signed(((pkt * 131 + b * 29 + l * 17) % 503) - 251);
                        tx_buf[b][16*l +: 16] = inv;
                    end
                    tx_keep[b] = (b == nbeats - 1) ? 32'h00FF_FFFF : 32'hFFFF_FFFF;
                end

                xor_exp = 32'd0;
                fork
                    begin : f_tx
                        integer ti;
                        for (ti = 0; ti < nbeats; ti = ti + 1)
                            bfm.axis_send_beat(tx_buf[ti], tx_keep[ti], (ti == nbeats - 1));
                    end
                    begin : f_rx
                        integer ri, rl;
                        for (ri = 0; ri < nbeats; ri = ri + 1) begin
                            stall_c = (ri % 3 == 0) ? 2 : 0;
                            bfm.axis_recv_beat(rx_d, rx_k, rx_l, stall_c);
                            exp_k = tx_keep[ri];
                            exp_l = (ri == nbeats - 1);
                            if (rx_k !== exp_k || rx_l !== exp_l) begin
                                $display("FAIL STRM meta pkt=%0d b=%0d k=0x%08h/0x%08h l=%b/%b", pkt, ri, rx_k, exp_k, rx_l, exp_l);
                                $fatal(1);
                            end
                            for (rl = 0; rl < 16; rl = rl + 1) begin
                                inv = $signed(tx_buf[ri][16*rl +: 16]);
                                if (bypass_raw) begin
                                    exp_v = inv;
                                end else begin
                                    prod32 = ($signed(inv) * $signed(sc)) >>> sh;
                                    prod32 = prod32 + {{16{bi[15]}}, bi};
                                    exp_v = prod32[15:0];
                                end
                                got_v = $signed(rx_d[16*rl +: 16]);
                                if (got_v !== exp_v) begin
                                    $display("FAIL STRM data pkt=%0d b=%0d lane=%0d got=%0d exp=%0d", pkt, ri, rl, got_v, exp_v);
                                    $fatal(1);
                                end
                            end
                            xor_exp = xor_exp ^ rx_d[31:0] ^ rx_d[63:32] ^ rx_d[95:64] ^ rx_d[127:96]
                                              ^ rx_d[159:128] ^ rx_d[191:160] ^ rx_d[223:192] ^ rx_d[255:224];
                        end
                    end
                join

                repeat (12) @(posedge bfm.comp_clk);
                bfm.csr_read(SOCK_REG_STATUS, st_val);
                if (!st_val[1]) begin $display("FAIL STRM DONE not set pkt=%0d status=0x%08h", pkt, st_val); $fatal(1); end
                bfm.csr_read(11'h04C, got_bin);
                bfm.csr_read(11'h050, got_bout);
                bfm.csr_read(11'h054, got_pkts);
                bfm.csr_read(11'h058, got_xor);
                expect_eq32("STRM_BEATS_IN", got_bin, nbeats);
                expect_eq32("STRM_BEATS_OUT", got_bout, nbeats);
                expect_eq32("STRM_PKTS_OUT", got_pkts, 32'd1);
                expect_eq32("STRM_XOR", got_xor, xor_exp);
                $display("  OK stream_xform_256 pkt=%0d nbeats=%0d bypass=%0d xor=0x%08h", pkt, nbeats, bypass_raw, got_xor);
            end

            // Mid-stream soft reset + clean recovery packet
            bfm.axis_send_beat(256'hDEAD_BEEF, 32'hFFFF_FFFF, 1'b0);
            bfm.sock_soft_reset();
            bfm.csr_write(11'h040, 32'd2);
            bfm.csr_write(11'h044, 32'd10);
            bfm.csr_write(11'h048, 32'd0);
            bfm.csr_write(SOCK_REG_CTRL, 32'h0000_0007);
            tx_buf[0] = {16{16'd7}};
            bfm.axis_send_beat(tx_buf[0], 32'hFFFF_FFFF, 1'b1);
            bfm.axis_recv_beat(rx_d, rx_k, rx_l, 0);
            if (rx_l !== 1'b1 || rx_d[15:0] !== 16'd24) begin
                $display("FAIL STRM post-reset recovery got=0x%04h last=%b", rx_d[15:0], rx_l);
                $fatal(1);
            end
            $display("PASS TEST_STREAM_XFORM (including backpressure, tkeep, and soft_rst recovery)");
        end
`endif

        $finish;
    end
endmodule

`default_nettype wire
