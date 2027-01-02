`default_nettype none
`timescale 1ns / 1ps

module tb_pr_decoupler;
    reg sys_clk = 1'b0, comp_clk = 1'b0, sys_rst_n = 1'b0, s_rst_n = 1'b0;
    always #2.5 sys_clk  = ~sys_clk;
    always #3.0 comp_clk = ~comp_clk;

    integer fail_cnt = 0;
    integer cyc, seed = 32'h1357_2468;

    // Shared stimulus drives DUTs sequentially by mode
    reg         pr_dec_sys = 1'b0;
    reg         s_csr_req = 0, s_csr_we = 0;
    reg  [10:0] s_csr_addr = 0;
    reg  [31:0] s_csr_wdata = 0;
    reg         k_csr_ack = 0;
    reg  [31:0] k_csr_rdata = 0;

    reg         k_m0_req_valid = 0, k_m0_req_we = 0, k_m0_rd_ready = 0;
    reg  [24:0] k_m0_req_addr = 0;
    reg [511:0] k_m0_req_wdata = 0;
    reg         s_m0_req_ready = 0, s_m0_wr_done = 0, s_m0_rd_valid = 0;
    reg [511:0] s_m0_rd_data = 0;

    reg         k_m1_req_valid = 0, k_m1_req_we = 0, k_m1_rd_ready = 0;
    reg  [24:0] k_m1_req_addr = 0;
    reg [511:0] k_m1_req_wdata = 0;
    reg         s_m1_req_ready = 0, s_m1_wr_done = 0, s_m1_rd_valid = 0;
    reg [511:0] s_m1_rd_data = 0;

    reg         s_s_axis_valid = 0, s_s_axis_last = 0, s_m_axis_ready = 0;
    reg [255:0] s_s_axis_data = 0;
    reg  [31:0] s_s_axis_keep = 0;
    reg         k_s_axis_ready = 0, k_m_axis_valid = 0, k_m_axis_last = 0;
    reg [255:0] k_m_axis_data = 0;
    reg  [31:0] k_m_axis_keep = 0;

    // Output arrays for 3 primary DUTs (0=Mode0, 1=Mode1 w/CH1=0, 2=Mode2 all on)
    wire [2:0]   dec_ack, k_rst_n, k_csr_req, k_csr_we, s_csr_ack;
    wire [10:0]  k_csr_addr [0:2];
    wire [31:0]  k_csr_wdata [0:2], s_csr_rdata [0:2];
    wire [2:0]   s_m0_rv, s_m0_we, s_m0_rr, k_m0_rr, k_m0_wd, k_m0_rv;
    wire [24:0]  s_m0_ad [0:2];
    wire [511:0] s_m0_wd_dat [0:2], k_m0_rd [0:2];
    wire [2:0]   s_m1_rv, s_m1_we, s_m1_rr, k_m1_rr, k_m1_wd, k_m1_rv;
    wire [24:0]  s_m1_ad [0:2];
    wire [511:0] s_m1_wd_dat [0:2], k_m1_rd [0:2];
    wire [2:0]   k_sax_v, k_sax_l, k_max_r, s_sax_r, s_max_v, s_max_l;
    wire [255:0] k_sax_d [0:2], s_max_d [0:2];
    wire [31:0]  k_sax_k [0:2], s_max_k [0:2];

    genvar gi;
    generate
        for (gi = 0; gi < 3; gi = gi + 1) begin : g_dut
            localparam integer MODE = gi;
            localparam integer EN1  = (gi == 1) ? 0 : 1;
            pr_decoupler #(
                .DATA_PLANE_MODE(MODE),
                .ENABLE_CH0(1),
                .ENABLE_CH1(EN1),
                .ENABLE_AXIS(1)
            ) u_dut (
                .sys_clk(sys_clk), .sys_rst_n(sys_rst_n), .comp_clk(comp_clk),
                .i_pr_decouple_sys(pr_dec_sys), .o_decoupled_sys(dec_ack[gi]),
                .i_s_rst_n(s_rst_n), .o_k_rst_n(k_rst_n[gi]),
                .i_s_csr_req(s_csr_req), .i_s_csr_we(s_csr_we),
                .i_s_csr_addr(s_csr_addr), .i_s_csr_wdata(s_csr_wdata),
                .o_k_csr_req(k_csr_req[gi]), .o_k_csr_we(k_csr_we[gi]),
                .o_k_csr_addr(k_csr_addr[gi]), .o_k_csr_wdata(k_csr_wdata[gi]),
                .i_k_csr_ack(k_csr_ack), .i_k_csr_rdata(k_csr_rdata),
                .o_s_csr_ack(s_csr_ack[gi]), .o_s_csr_rdata(s_csr_rdata[gi]),
                .i_k_m0_req_valid(k_m0_req_valid), .i_k_m0_req_we(k_m0_req_we),
                .i_k_m0_req_addr(k_m0_req_addr), .i_k_m0_req_wdata(k_m0_req_wdata),
                .i_k_m0_rd_ready(k_m0_rd_ready),
                .o_s_m0_req_valid(s_m0_rv[gi]), .o_s_m0_req_we(s_m0_we[gi]),
                .o_s_m0_req_addr(s_m0_ad[gi]), .o_s_m0_req_wdata(s_m0_wd_dat[gi]),
                .o_s_m0_rd_ready(s_m0_rr[gi]),
                .i_s_m0_req_ready(s_m0_req_ready), .i_s_m0_wr_done(s_m0_wr_done),
                .i_s_m0_rd_valid(s_m0_rd_valid), .i_s_m0_rd_data(s_m0_rd_data),
                .o_k_m0_req_ready(k_m0_rr[gi]), .o_k_m0_wr_done(k_m0_wd[gi]),
                .o_k_m0_rd_valid(k_m0_rv[gi]), .o_k_m0_rd_data(k_m0_rd[gi]),
                .i_k_m1_req_valid(k_m1_req_valid), .i_k_m1_req_we(k_m1_req_we),
                .i_k_m1_req_addr(k_m1_req_addr), .i_k_m1_req_wdata(k_m1_req_wdata),
                .i_k_m1_rd_ready(k_m1_rd_ready),
                .o_s_m1_req_valid(s_m1_rv[gi]), .o_s_m1_req_we(s_m1_we[gi]),
                .o_s_m1_req_addr(s_m1_ad[gi]), .o_s_m1_req_wdata(s_m1_wd_dat[gi]),
                .o_s_m1_rd_ready(s_m1_rr[gi]),
                .i_s_m1_req_ready(s_m1_req_ready), .i_s_m1_wr_done(s_m1_wr_done),
                .i_s_m1_rd_valid(s_m1_rd_valid), .i_s_m1_rd_data(s_m1_rd_data),
                .o_k_m1_req_ready(k_m1_rr[gi]), .o_k_m1_wr_done(k_m1_wd[gi]),
                .o_k_m1_rd_valid(k_m1_rv[gi]), .o_k_m1_rd_data(k_m1_rd[gi]),
                .i_s_s_axis_valid(s_s_axis_valid), .i_s_s_axis_data(s_s_axis_data),
                .i_s_s_axis_keep(s_s_axis_keep), .i_s_s_axis_last(s_s_axis_last),
                .i_s_m_axis_ready(s_m_axis_ready),
                .o_k_s_axis_valid(k_sax_v[gi]), .o_k_s_axis_data(k_sax_d[gi]),
                .o_k_s_axis_keep(k_sax_k[gi]), .o_k_s_axis_last(k_sax_l[gi]),
                .o_k_m_axis_ready(k_max_r[gi]),
                .i_k_s_axis_ready(k_s_axis_ready), .i_k_m_axis_valid(k_m_axis_valid),
                .i_k_m_axis_data(k_m_axis_data), .i_k_m_axis_keep(k_m_axis_keep),
                .i_k_m_axis_last(k_m_axis_last),
                .o_s_s_axis_ready(s_sax_r[gi]), .o_s_m_axis_valid(s_max_v[gi]),
                .o_s_m_axis_data(s_max_d[gi]), .o_s_m_axis_keep(s_max_k[gi]),
                .o_s_m_axis_last(s_max_l[gi])
            );
        end
    endgenerate

    // Extra gated instance: Mode 2 with CH1=0, AXIS=0
    wire g2_dec, g2_krst, g2_s_m1v, g2_s_m1r, g2_k_m1r, g2_k_m1v, g2_k_m1w;
    wire g2_k_saxv, g2_k_maxr, g2_s_saxr, g2_s_maxv;
    wire [511:0] g2_s_m1d, g2_k_m1d;
    wire [255:0] g2_k_saxd, g2_s_maxd;
    wire [24:0]  g2_s_m1a;
    wire [31:0]  g2_k_saxk, g2_s_maxk;
    wire         g2_s_m1we, g2_k_saxl, g2_s_maxl;
    wire         g2_u1, g2_u2, g2_u3, g2_u4, g2_u5, g2_u6, g2_u7, g2_u8, g2_u9, g2_u10;
    wire [10:0]  g2_ua; wire [31:0] g2_uw, g2_ur; wire [24:0] g2_ma;
    wire [511:0] g2_mw, g2_mr;

    pr_decoupler #(.DATA_PLANE_MODE(2), .ENABLE_CH0(1), .ENABLE_CH1(0), .ENABLE_AXIS(0)) u_m2_gated (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n), .comp_clk(comp_clk),
        .i_pr_decouple_sys(1'b0), .o_decoupled_sys(g2_dec),
        .i_s_rst_n(s_rst_n), .o_k_rst_n(g2_krst),
        .i_s_csr_req(1'b0), .i_s_csr_we(1'b0), .i_s_csr_addr(11'd0), .i_s_csr_wdata(32'd0),
        .o_k_csr_req(g2_u1), .o_k_csr_we(g2_u2), .o_k_csr_addr(g2_ua), .o_k_csr_wdata(g2_uw),
        .i_k_csr_ack(1'b0), .i_k_csr_rdata(32'd0), .o_s_csr_ack(g2_u3), .o_s_csr_rdata(g2_ur),
        .i_k_m0_req_valid(1'b0), .i_k_m0_req_we(1'b0), .i_k_m0_req_addr(25'd0), .i_k_m0_req_wdata(512'd0),
        .i_k_m0_rd_ready(1'b0), .o_s_m0_req_valid(g2_u4), .o_s_m0_req_we(g2_u5),
        .o_s_m0_req_addr(g2_ma), .o_s_m0_req_wdata(g2_mw), .o_s_m0_rd_ready(g2_u6),
        .i_s_m0_req_ready(1'b0), .i_s_m0_wr_done(1'b0), .i_s_m0_rd_valid(1'b0), .i_s_m0_rd_data(512'd0),
        .o_k_m0_req_ready(g2_u7), .o_k_m0_wr_done(g2_u8), .o_k_m0_rd_valid(g2_u9), .o_k_m0_rd_data(g2_mr),
        .i_k_m1_req_valid(1'b1), .i_k_m1_req_we(1'b1), .i_k_m1_req_addr(25'h1AB), .i_k_m1_req_wdata({16{32'hDEAD_BEEF}}),
        .i_k_m1_rd_ready(1'b1), .o_s_m1_req_valid(g2_s_m1v), .o_s_m1_req_we(g2_s_m1we),
        .o_s_m1_req_addr(g2_s_m1a), .o_s_m1_req_wdata(g2_s_m1d), .o_s_m1_rd_ready(g2_s_m1r),
        .i_s_m1_req_ready(1'b1), .i_s_m1_wr_done(1'b1), .i_s_m1_rd_valid(1'b1), .i_s_m1_rd_data({16{32'hCAFE_BABE}}),
        .o_k_m1_req_ready(g2_k_m1r), .o_k_m1_wr_done(g2_k_m1w), .o_k_m1_rd_valid(g2_k_m1v), .o_k_m1_rd_data(g2_k_m1d),
        .i_s_s_axis_valid(1'b1), .i_s_s_axis_data({8{32'h1122_3344}}), .i_s_s_axis_keep(32'hFFFF_FFFF), .i_s_s_axis_last(1'b1),
        .i_s_m_axis_ready(1'b1), .o_k_s_axis_valid(g2_k_saxv), .o_k_s_axis_data(g2_k_saxd),
        .o_k_s_axis_keep(g2_k_saxk), .o_k_s_axis_last(g2_k_saxl), .o_k_m_axis_ready(g2_k_maxr),
        .i_k_s_axis_ready(1'b1), .i_k_m_axis_valid(1'b1), .i_k_m_axis_data({8{32'h5566_7788}}),
        .i_k_m_axis_keep(32'hAAAA_5555), .i_k_m_axis_last(1'b1), .o_s_s_axis_ready(g2_s_saxr),
        .o_s_m_axis_valid(g2_s_maxv), .o_s_m_axis_data(g2_s_maxd), .o_s_m_axis_keep(g2_s_maxk), .o_s_m_axis_last(g2_s_maxl)
    );

    task assert_all_clamped;
        integer m;
        begin
            for (m = 0; m < 3; m = m + 1) begin
                if (k_rst_n[m] !== 1'b0 ||
                    s_csr_ack[m] !== 1'b0 || s_csr_rdata[m] !== 32'd0 || k_csr_req[m] !== 1'b0 ||
                    s_m0_rv[m] !== 1'b0 || s_m0_we[m] !== 1'b0 || s_m0_rr[m] !== 1'b0 ||
                    s_m0_ad[m] !== 25'd0 || s_m0_wd_dat[m] !== 512'd0 ||
                    k_m0_rr[m] !== 1'b0 || k_m0_wd[m] !== 1'b0 || k_m0_rv[m] !== 1'b0 || k_m0_rd[m] !== 512'd0 ||
                    s_m1_rv[m] !== 1'b0 || s_m1_we[m] !== 1'b0 || s_m1_rr[m] !== 1'b0 ||
                    k_m1_rr[m] !== 1'b0 || k_m1_wd[m] !== 1'b0 || k_m1_rv[m] !== 1'b0 ||
                    k_sax_v[m] !== 1'b0 || k_sax_l[m] !== 1'b0 || k_max_r[m] !== 1'b0 ||
                    s_sax_r[m] !== 1'b0 || s_max_v[m] !== 1'b0 || s_max_l[m] !== 1'b0 ||
                    s_max_d[m] !== 256'd0 || k_sax_d[m] !== 256'd0) begin
                    $display("FAIL [Mode %0d]: non-zero clamped output at %0t", m, $time);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end
    endtask

    task assert_gated_zero;
        begin
            if (s_m1_rv[1] !== 1'b0 || s_m1_rr[1] !== 1'b0 || s_m1_wd_dat[1] !== 512'd0 ||
                k_m1_rr[1] !== 1'b0 || k_m1_rv[1] !== 1'b0 || k_m1_rd[1] !== 512'd0 ||
                g2_s_m1v !== 1'b0 || g2_s_m1d !== 512'd0 || g2_k_m1r !== 1'b0 || g2_k_m1v !== 1'b0 ||
                g2_k_saxv !== 1'b0 || g2_k_saxd !== 256'd0 || g2_s_saxr !== 1'b0 ||
                g2_s_maxv !== 1'b0 || g2_s_maxd !== 256'd0 || g2_k_maxr !== 1'b0) begin
                $display("FAIL: disabled plane leaked non-zero at %0t", $time);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    // Scoreboard stream stress for Mode 1 (0-latency)
    task automatic stress_mode1;
        input integer n_beats;
        integer sm0, rm0, srd, rrd, ssx, rsx, smx, rmx, guard;
        begin
            sm0 = 0; rm0 = 0; srd = 0; rrd = 0; ssx = 0; rsx = 0; smx = 0; rmx = 0; guard = 0;
            while ((rm0 < n_beats || rrd < n_beats || rsx < n_beats || rmx < n_beats) && guard < n_beats * 10) begin
                @(negedge comp_clk);
                k_m0_req_valid = (sm0 < n_beats) && (($random(seed) & 3) != 0);
                k_m0_req_we    = sm0[0];
                k_m0_req_addr  = 25'h1000 + sm0;
                k_m0_req_wdata = {16{32'hA000_0000 + sm0}};
                s_m0_req_ready = (($random(seed) & 3) != 0);
                s_m0_rd_valid  = (srd < n_beats) && (($random(seed) & 3) != 0);
                s_m0_rd_data   = {16{32'hB000_0000 + srd}};
                k_m0_rd_ready  = (($random(seed) & 3) != 0);
                s_s_axis_valid = (ssx < n_beats) && (($random(seed) & 3) != 0);
                s_s_axis_data  = {8{32'hC000_0000 + ssx}};
                s_s_axis_keep  = 32'hFFFF_FFFF;
                s_s_axis_last  = (ssx[2:0] == 3'd7);
                k_s_axis_ready = (($random(seed) & 3) != 0);
                k_m_axis_valid = (smx < n_beats) && (($random(seed) & 3) != 0);
                k_m_axis_data  = {8{32'hD000_0000 + smx}};
                k_m_axis_keep  = 32'h55AA_55AA;
                k_m_axis_last  = (smx[1:0] == 2'd3);
                s_m_axis_ready = (($random(seed) & 3) != 0);
                @(posedge comp_clk);
                if (k_m0_req_valid && k_m0_rr[1]) sm0 = sm0 + 1;
                if (s_m0_rv[1] && s_m0_req_ready) begin
                    if (s_m0_wd_dat[1][31:0] !== (32'hA000_0000 + rm0) || s_m0_ad[1] !== (25'h1000 + rm0)) fail_cnt = fail_cnt + 1;
                    rm0 = rm0 + 1;
                end
                if (s_m0_rd_valid && s_m0_rr[1]) srd = srd + 1;
                if (k_m0_rv[1] && k_m0_rd_ready) begin
                    if (k_m0_rd[1][31:0] !== (32'hB000_0000 + rrd)) fail_cnt = fail_cnt + 1;
                    rrd = rrd + 1;
                end
                if (s_s_axis_valid && s_sax_r[1]) ssx = ssx + 1;
                if (k_sax_v[1] && k_s_axis_ready) begin
                    if (k_sax_d[1][31:0] !== (32'hC000_0000 + rsx) || k_sax_l[1] !== (rsx[2:0] == 3'd7)) fail_cnt = fail_cnt + 1;
                    rsx = rsx + 1;
                end
                if (k_m_axis_valid && k_max_r[1]) smx = smx + 1;
                if (s_max_v[1] && s_m_axis_ready) begin
                    if (s_max_d[1][31:0] !== (32'hD000_0000 + rmx) || s_max_l[1] !== (rmx[1:0] == 2'd3)) fail_cnt = fail_cnt + 1;
                    rmx = rmx + 1;
                end
                assert_gated_zero();
                guard = guard + 1;
            end
            @(negedge comp_clk);
            k_m0_req_valid = 0; s_m0_rd_valid = 0; s_s_axis_valid = 0; k_m_axis_valid = 0;
            if (rm0 !== n_beats || rrd !== n_beats || rsx !== n_beats || rmx !== n_beats ||
                sm0 !== n_beats || srd !== n_beats || ssx !== n_beats || smx !== n_beats) begin
                $display("FAIL [Mode 1]: count mismatch m0=%0d/%0d rd=%0d/%0d sx=%0d/%0d mx=%0d/%0d",
                         sm0, rm0, srd, rrd, ssx, rsx, smx, rmx);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    // Scoreboard stream stress for Mode 2 (all 6 valid/ready skid slices)
    task automatic stress_mode2;
        input integer n_beats;
        input integer full_rate;
        integer sm0, rm0, sr0, rr0, sm1, rm1, sr1, rr1, ssx, rsx, smx, rmx, guard;
        reg pm0, pr0, pm1, pr1, psx, pmx;
        begin
            sm0 = 0; rm0 = 0; sr0 = 0; rr0 = 0;
            sm1 = 0; rm1 = 0; sr1 = 0; rr1 = 0;
            ssx = 0; rsx = 0; smx = 0; rmx = 0; guard = 0;
            while ((rm0 < n_beats || rr0 < n_beats || rm1 < n_beats || rr1 < n_beats ||
                    rsx < n_beats || rmx < n_beats) && guard < n_beats * 12) begin
                @(negedge comp_clk);
                k_m0_req_valid = (sm0 < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                k_m0_req_we    = sm0[0];
                k_m0_req_addr  = 25'h2000 + sm0;
                k_m0_req_wdata = {16{32'h1000_0000 + sm0}};
                s_m0_req_ready = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                s_m0_rd_valid  = (sr0 < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                s_m0_rd_data   = {16{32'h2000_0000 + sr0}};
                k_m0_rd_ready  = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                k_m1_req_valid = (sm1 < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                k_m1_req_we    = ~sm1[0];
                k_m1_req_addr  = 25'h3000 + sm1;
                k_m1_req_wdata = {16{32'h3000_0000 + sm1}};
                s_m1_req_ready = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                s_m1_rd_valid  = (sr1 < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                s_m1_rd_data   = {16{32'h4000_0000 + sr1}};
                k_m1_rd_ready  = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                s_s_axis_valid = (ssx < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                s_s_axis_data  = {8{32'h5000_0000 + ssx}};
                s_s_axis_keep  = 32'hFFFF_00FF;
                s_s_axis_last  = (ssx[2:0] == 3'd7);
                k_s_axis_ready = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                k_m_axis_valid = (smx < n_beats) && (full_rate || (($random(seed) & 3) != 0));
                k_m_axis_data  = {8{32'h6000_0000 + smx}};
                k_m_axis_keep  = 32'h00FF_FFFF;
                k_m_axis_last  = (smx[1:0] == 2'd3);
                s_m_axis_ready = full_rate ? 1'b1 : (($random(seed) & 3) != 0);

                #1;
                pm0 = k_m0_req_valid && k_m0_rr[2];
                pr0 = s_m0_rd_valid  && s_m0_rr[2];
                pm1 = k_m1_req_valid && k_m1_rr[2];
                pr1 = s_m1_rd_valid  && s_m1_rr[2];
                psx = s_s_axis_valid && s_sax_r[2];
                pmx = k_m_axis_valid && k_max_r[2];

                if (s_m0_rv[2] && s_m0_req_ready) begin
                    if (s_m0_wd_dat[2][31:0] !== (32'h1000_0000 + rm0) || s_m0_ad[2] !== (25'h2000 + rm0)) fail_cnt = fail_cnt + 1;
                    rm0 = rm0 + 1;
                end
                if (k_m0_rv[2] && k_m0_rd_ready) begin
                    if (k_m0_rd[2][31:0] !== (32'h2000_0000 + rr0)) fail_cnt = fail_cnt + 1;
                    rr0 = rr0 + 1;
                end
                if (s_m1_rv[2] && s_m1_req_ready) begin
                    if (s_m1_wd_dat[2][31:0] !== (32'h3000_0000 + rm1) || s_m1_ad[2] !== (25'h3000 + rm1)) fail_cnt = fail_cnt + 1;
                    rm1 = rm1 + 1;
                end
                if (k_m1_rv[2] && k_m1_rd_ready) begin
                    if (k_m1_rd[2][31:0] !== (32'h4000_0000 + rr1)) fail_cnt = fail_cnt + 1;
                    rr1 = rr1 + 1;
                end
                if (k_sax_v[2] && k_s_axis_ready) begin
                    if (k_sax_d[2][31:0] !== (32'h5000_0000 + rsx) || k_sax_l[2] !== (rsx[2:0] == 3'd7)) fail_cnt = fail_cnt + 1;
                    rsx = rsx + 1;
                end
                if (s_max_v[2] && s_m_axis_ready) begin
                    if (s_max_d[2][31:0] !== (32'h6000_0000 + rmx) || s_max_l[2] !== (rmx[1:0] == 2'd3)) fail_cnt = fail_cnt + 1;
                    rmx = rmx + 1;
                end
                @(posedge comp_clk);
                if (pm0) sm0 = sm0 + 1;
                if (pr0) sr0 = sr0 + 1;
                if (pm1) sm1 = sm1 + 1;
                if (pr1) sr1 = sr1 + 1;
                if (psx) ssx = ssx + 1;
                if (pmx) smx = smx + 1;
                assert_gated_zero();
                guard = guard + 1;
            end
            @(negedge comp_clk);
            k_m0_req_valid = 0; s_m0_rd_valid = 0; k_m1_req_valid = 0; s_m1_rd_valid = 0;
            s_s_axis_valid = 0; k_m_axis_valid = 0;
            if (full_rate && guard !== (n_beats + 1)) begin
                $display("FAIL [Mode 2 full-rate]: exp %0d cycles, got %0d", n_beats + 1, guard);
                fail_cnt = fail_cnt + 1;
            end
            if (rm0 !== n_beats || rr0 !== n_beats || rm1 !== n_beats || rr1 !== n_beats ||
                rsx !== n_beats || rmx !== n_beats ||
                sm0 !== n_beats || sr0 !== n_beats || sm1 !== n_beats || sr1 !== n_beats ||
                ssx !== n_beats || smx !== n_beats) begin
                $display("FAIL [Mode 2]: count mismatch rm0=%0d rr0=%0d rm1=%0d rr1=%0d rsx=%0d rmx=%0d",
                         rm0, rr0, rm1, rr1, rsx, rmx);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    initial begin
        repeat (4) @(posedge comp_clk);
        sys_rst_n = 1'b1;
        s_rst_n   = 1'b1;
        repeat (6) @(posedge comp_clk);

        // Test 1: Mode 0 legacy pass-through + Mode 1 0-latency pass-through
        @(negedge comp_clk);
        s_csr_req = 1; s_csr_we = 1; s_csr_addr = 11'h024; s_csr_wdata = 32'hCAFE_BABE;
        k_csr_ack = 1; k_csr_rdata = 32'h534F_434B;
        k_m0_req_valid = 1; k_m0_req_we = 1; k_m0_req_addr = 25'h12345; k_m0_req_wdata = {16{32'hA5A5_1111}};
        s_m0_req_ready = 1; s_m0_wr_done = 1; s_m0_rd_valid = 1; s_m0_rd_data = {16{32'h5A5A_2222}}; k_m0_rd_ready = 1;
        k_m1_req_valid = 1; k_m1_req_we = 1; k_m1_rd_ready = 1; s_m1_req_ready = 1; s_m1_wr_done = 1; s_m1_rd_valid = 1;
        s_s_axis_valid = 1; s_s_axis_last = 1; s_m_axis_ready = 1;
        k_s_axis_ready = 1; k_m_axis_valid = 1; k_m_axis_last = 1;
        #1;
        if (s_m0_rv[1] !== 1'b1 || s_m0_ad[1] !== 25'h12345 || k_m0_rr[1] !== 1'b1) begin
            $display("FAIL [Mode 1]: expected 0-latency comb pass-through");
            fail_cnt = fail_cnt + 1;
        end
        repeat (2) @(posedge comp_clk); #1;
        if (k_rst_n !== 3'b111 || k_csr_req[0] !== 1'b1 || s_csr_ack[0] !== 1'b1 ||
            s_m0_rv[0] !== 1'b1 || s_m0_ad[0] !== 25'h12345 || k_m0_rr[0] !== 1'b1 ||
            k_m0_wd[2] !== 1'b1 || k_csr_req[2] !== 1'b1 || s_csr_ack[2] !== 1'b1) begin
            $display("FAIL: initial pass-through mismatch");
            fail_cnt = fail_cnt + 1;
        end else $display("[PASS] Test 1: Mode 0 reg, Mode 1 0-lat comb, Mode 2 CSR/wr_done reg");

        // Drain Mode 2 skid slices cleanly before streaming scoreboards
        @(negedge comp_clk);
        k_m0_req_valid = 0; s_m0_rd_valid = 0; k_m1_req_valid = 0; s_m1_rd_valid = 0;
        s_s_axis_valid = 0; k_m_axis_valid = 0;
        s_m0_req_ready = 1; k_m0_rd_ready = 1; s_m1_req_ready = 1; k_m1_rd_ready = 1;
        k_s_axis_ready = 1; s_m_axis_ready = 1;
        repeat (4) @(posedge comp_clk);

        // Test 2: Mode 1 stress w/ backpressure + disabled CH1=0
        stress_mode1(200);
        $display("[PASS] Test 2: Mode 1 200-beat stress w/ backpressure + CH1=0");

        // Test 3: Mode 2 full-rate (0 bubbles) + 256-beat random backpressure across all 6 streams
        stress_mode2(64, 1);
        stress_mode2(256, 0);
        $display("[PASS] Test 3: Mode 2 64-beat full-rate (0 bubbles) + 256-beat random backpressure (6 streams)");

        // Test 4: Fill Mode 2 skid buffers mid-flight, decouple all 3 DUTs, hammer 150 cycles + soft reset
        @(negedge comp_clk);
        s_m0_req_ready = 0; k_m0_rd_ready = 0; s_m1_req_ready = 0; k_m1_rd_ready = 0;
        k_s_axis_ready = 0; s_m_axis_ready = 0;
        k_m0_req_valid = 1; k_m0_req_wdata = {16{32'hFEED_1111}};
        s_m0_rd_valid  = 1; s_m0_rd_data   = {16{32'hFEED_2222}};
        s_s_axis_valid = 1; s_s_axis_data  = {8{32'hFEED_3333}};
        k_m_axis_valid = 1; k_m_axis_data  = {8{32'hFEED_4444}};
        repeat (3) @(posedge comp_clk);

        @(posedge sys_clk); pr_dec_sys <= 1'b1;
        wait (dec_ack === 3'b111);
        repeat (2) @(posedge comp_clk);
        for (cyc = 0; cyc < 150; cyc = cyc + 1) begin
            k_csr_ack <= $random(seed); s_csr_req <= $random(seed);
            k_m0_req_valid <= $random(seed); s_m0_req_ready <= $random(seed);
            s_m0_wr_done <= $random(seed); s_m0_rd_valid <= $random(seed); k_m0_rd_ready <= $random(seed);
            k_m1_req_valid <= $random(seed); s_m1_req_ready <= $random(seed);
            s_m1_wr_done <= $random(seed); s_m1_rd_valid <= $random(seed); k_m1_rd_ready <= $random(seed);
            s_s_axis_valid <= $random(seed); k_s_axis_ready <= $random(seed);
            k_m_axis_valid <= $random(seed); s_m_axis_ready <= $random(seed);
            if (cyc == 50) s_rst_n <= 1'b0;
            if (cyc == 60) s_rst_n <= 1'b1;
            @(posedge comp_clk); #1;
            assert_all_clamped();
            assert_gated_zero();
        end
        $display("[PASS] Test 4: 150-cyc clamp + soft-reset across Modes 0/1/2 (0 glitches)");

        // Test 5: Release decouple and verify clean resume on all 3 modes
        @(negedge comp_clk);
        k_m0_req_valid = 0; s_m0_rd_valid = 0; k_m1_req_valid = 0; s_m1_rd_valid = 0;
        s_s_axis_valid = 0; k_m_axis_valid = 0;
        @(posedge sys_clk); pr_dec_sys <= 1'b0;
        k_csr_ack <= 1'b1; k_csr_rdata <= 32'hD0B0_0002; s_csr_req <= 1'b1;
        wait (dec_ack === 3'b000);
        repeat (3) @(posedge comp_clk); #1;
        if (k_rst_n !== 3'b111 || s_csr_ack !== 3'b111 ||
            s_csr_rdata[0] !== 32'hD0B0_0002 || s_csr_rdata[1] !== 32'hD0B0_0002 || s_csr_rdata[2] !== 32'hD0B0_0002) begin
            $display("FAIL: CSR recovery mismatch");
            fail_cnt = fail_cnt + 1;
        end
        stress_mode1(64);
        stress_mode2(64, 0);
        $display("[PASS] Test 5: Clean recovery & 64-beat resume on Modes 0/1/2");

        if (fail_cnt == 0) begin
            $display("ALL TESTS PASS: tb_pr_decoupler");
            $finish;
        end else begin
            $display("FAILED: %0d error(s) in tb_pr_decoupler", fail_cnt);
            $fatal(1);
        end
    end
endmodule

`default_nettype wire
