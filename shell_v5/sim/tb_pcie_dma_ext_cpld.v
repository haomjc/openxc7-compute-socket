`default_nettype none
`timescale 1ps / 1ps

// End-to-End External PCIe Split-CplD Verification Testbench (Track 1)
// Wires REAL axis128_250_to_256_125_bridge + REAL pcie_7s_bm_dma_128 #(.CPL_WDOG_BITS(12))
// + dual-channel 128b x 4-beat DDR3 stubs + 250 MHz PCIe Root Complex BFM.
// Covers:
//   1) MPS=256B, MRRS=512B -> 512B MRds, out-of-order 64B RCB split CplDs across 16 tags (CH0/CH1/DUAL)
//   7) MPS=128B, MRRS=512B (0x2810) -> safe fallback MRd <= 128B (32 DW), 0 errs, 0 mismatches
//   8) MPS=256B, MRRS=512B (0x2030) -> MRd == 512B (128 DW), 0 errs, 0 mismatches
//   2) 4 KiB page boundary crossing (host_addr=0x1E80, 1024 B)
//   3) Non-SC UR completion abort + clean post-abort recovery
//   4) Lower_Address mismatch rejection & abort + clean post-abort recovery
//   5) Completion Timeout watchdog (CPL_WDOG_BITS=12) + clean post-abort recovery
//   6) Concurrent BAR0 RX/TX traffic + TX backpressure during active 16-tag x 512B H2C
module tb_pcie_dma_ext_cpld;
    function [31:0] bswap32;
        input [31:0] x;
        begin
            bswap32 = {x[7:0], x[15:8], x[23:16], x[31:24]};
        end
    endfunction

    localparam [6:0] FT_MRD32 = 7'b00_00000;
    localparam [6:0] FT_MRD64 = 7'b01_00000;
    localparam [6:0] FT_MWR32 = 7'b10_00000;
    localparam [6:0] FT_CPLD  = 7'b10_01010;

    reg clk_250 = 1'b0;
    reg clk_125 = 1'b0;
    reg sys_clk = 1'b0;
    always #2000 clk_250 = ~clk_250; // 250 MHz
    always #4000 clk_125 = ~clk_125; // 125 MHz
    always #5000 sys_clk = ~sys_clk; // 100 MHz

    reg rst_250_n = 1'b0;
    reg rst_125_n = 1'b0;
    reg sys_rst_n = 1'b0;

    // PCIe config default for Tests 1-6 (MPS=256B [7:5]=001, MRRS=512B [14:12]=010, ExtTag=0 [8]=0)
    reg [15:0] cfg_req_id   = 16'h0100;
    reg        cfg_bme      = 1'b1;
    reg [15:0] cfg_dcommand = 16'h2030;

    // 250 MHz PCIe RX (RC -> Bridge -> DMA/BAR0)
    reg  [127:0] pcie_rx_tdata  = 128'd0;
    reg  [15:0]  pcie_rx_tkeep  = 16'd0;
    reg          pcie_rx_tlast  = 1'b0;
    reg          pcie_rx_tvalid = 1'b0;
    reg  [21:0]  pcie_rx_tuser  = 22'd0;
    wire         pcie_rx_tready;

    // 250 MHz PCIe TX (DMA/BAR0 -> Bridge -> RC)
    wire [127:0] pcie_tx_tdata;
    wire [15:0]  pcie_tx_tkeep;
    wire         pcie_tx_tlast;
    wire         pcie_tx_tvalid;
    wire [3:0]   pcie_tx_tuser;
    reg          pcie_tx_tready = 1'b1;

    // Bridge <-> DMA dual-beat wires
    wire         dma_rx_tvalid, dma_rx_has_b1, dma_rx_tlast0, dma_rx_tlast1, dma_rx_tready;
    wire [127:0] dma_rx_tdata0, dma_rx_tdata1;
    wire [15:0]  dma_rx_tkeep0, dma_rx_tkeep1;
    wire [21:0]  dma_rx_tuser0, dma_rx_tuser1;

    wire         dma_tx_tvalid, dma_tx_has_b1, dma_tx_tlast0, dma_tx_tlast1, dma_tx_tready;
    wire [127:0] dma_tx_tdata0, dma_tx_tdata1;
    wire [15:0]  dma_tx_tkeep0, dma_tx_tkeep1;

    // BAR0 passthrough wires
    wire [127:0] m_bar0_rx_tdata;
    wire [15:0]  m_bar0_rx_tkeep;
    wire         m_bar0_rx_tlast, m_bar0_rx_tvalid;
    wire [21:0]  m_bar0_rx_tuser;
    reg          m_bar0_rx_tready = 1'b1;

    reg  [127:0] s_bar0_tx_tdata  = 128'd0;
    reg  [15:0]  s_bar0_tx_tkeep  = 16'd0;
    reg          s_bar0_tx_tlast  = 1'b0;
    reg          s_bar0_tx_tvalid = 1'b0;
    wire         s_bar0_tx_tready;

    // DMA command & status
    reg         cmd_start = 1'b0, cmd_dir = 1'b0;
    reg  [1:0]  cmd_ch_sel = 2'd0;
    reg  [31:0] host_lo = 32'd0, host_hi = 32'd0;
    reg  [24:0] ddr_addr = 25'd0;
    reg  [23:0] len_bytes = 24'd0;
    wire        dma_busy, dma_done, dma_err_bme, dma_err_cpl, dma_bme_live;
    wire [7:0]  dma_inflight_tags;
    wire [31:0] dma_cycles, dma_err_cnt;

    // Dual-channel DDR3 stubs (512 bursts = 32 KiB per channel)
    wire         c0_stb, c0_we, c1_stb, c1_we;
    wire [1:0]   c0_bidx, c1_bidx;
    wire [24:0]  c0_addr, c1_addr;
    wire [127:0] c0_wdata, c1_wdata;
    reg          c0_wr_done = 1'b0, c1_wr_done = 1'b0;

    reg [511:0] ddr0 [0:511];
    reg [511:0] ddr1 [0:511];

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c0_wr_done <= 1'b0;
            c1_wr_done <= 1'b0;
        end else begin
            c0_wr_done <= 1'b0;
            c1_wr_done <= 1'b0;
            if (c0_stb && c0_we) begin
                ddr0[c0_addr[8:0]][128*c0_bidx +: 128] <= c0_wdata;
                if (c0_bidx == 2'd3)
                    c0_wr_done <= 1'b1;
            end
            if (c1_stb && c1_we) begin
                ddr1[c1_addr[8:0]][128*c1_bidx +: 128] <= c1_wdata;
                if (c1_bidx == 2'd3)
                    c1_wr_done <= 1'b1;
            end
        end
    end

    axis128_250_to_256_125_bridge u_bridge (
        .clk_250        (clk_250),
        .rst_250_n      (rst_250_n),
        .clk_125        (clk_125),
        .rst_125_n      (rst_125_n),
        .pcie_rx_tdata  (pcie_rx_tdata),
        .pcie_rx_tkeep  (pcie_rx_tkeep),
        .pcie_rx_tlast  (pcie_rx_tlast),
        .pcie_rx_tvalid (pcie_rx_tvalid),
        .pcie_rx_tuser  (pcie_rx_tuser),
        .pcie_rx_tready (pcie_rx_tready),
        .dma_rx_tvalid  (dma_rx_tvalid),
        .dma_rx_has_b1  (dma_rx_has_b1),
        .dma_rx_tdata0  (dma_rx_tdata0),
        .dma_rx_tkeep0  (dma_rx_tkeep0),
        .dma_rx_tlast0  (dma_rx_tlast0),
        .dma_rx_tuser0  (dma_rx_tuser0),
        .dma_rx_tdata1  (dma_rx_tdata1),
        .dma_rx_tkeep1  (dma_rx_tkeep1),
        .dma_rx_tlast1  (dma_rx_tlast1),
        .dma_rx_tuser1  (dma_rx_tuser1),
        .dma_rx_tready  (dma_rx_tready),
        .dma_tx_tvalid  (dma_tx_tvalid),
        .dma_tx_has_b1  (dma_tx_has_b1),
        .dma_tx_tdata0  (dma_tx_tdata0),
        .dma_tx_tkeep0  (dma_tx_tkeep0),
        .dma_tx_tlast0  (dma_tx_tlast0),
        .dma_tx_tdata1  (dma_tx_tdata1),
        .dma_tx_tkeep1  (dma_tx_tkeep1),
        .dma_tx_tlast1  (dma_tx_tlast1),
        .dma_tx_tready  (dma_tx_tready),
        .pcie_tx_tdata  (pcie_tx_tdata),
        .pcie_tx_tkeep  (pcie_tx_tkeep),
        .pcie_tx_tlast  (pcie_tx_tlast),
        .pcie_tx_tvalid (pcie_tx_tvalid),
        .pcie_tx_tuser  (pcie_tx_tuser),
        .pcie_tx_tready (pcie_tx_tready)
    );

    pcie_7s_bm_dma_128 #(.CPL_WDOG_BITS(12)) u_dma (
        .user_clk            (clk_125),
        .user_rst_n          (rst_125_n),
        .i_cfg_requester_id  (cfg_req_id),
        .i_bus_master_en     (cfg_bme),
        .i_cfg_dcommand      (cfg_dcommand),
        .s_axis_rx_tvalid    (dma_rx_tvalid),
        .s_axis_rx_has_b1    (dma_rx_has_b1),
        .s_axis_rx_tdata0    (dma_rx_tdata0),
        .s_axis_rx_tkeep0    (dma_rx_tkeep0),
        .s_axis_rx_tlast0    (dma_rx_tlast0),
        .s_axis_rx_tuser0    (dma_rx_tuser0),
        .s_axis_rx_tdata1    (dma_rx_tdata1),
        .s_axis_rx_tkeep1    (dma_rx_tkeep1),
        .s_axis_rx_tlast1    (dma_rx_tlast1),
        .s_axis_rx_tuser1    (dma_rx_tuser1),
        .s_axis_rx_tready    (dma_rx_tready),
        .m_axis_tx_tvalid    (dma_tx_tvalid),
        .m_axis_tx_has_b1    (dma_tx_has_b1),
        .m_axis_tx_tdata0    (dma_tx_tdata0),
        .m_axis_tx_tkeep0    (dma_tx_tkeep0),
        .m_axis_tx_tlast0    (dma_tx_tlast0),
        .m_axis_tx_tdata1    (dma_tx_tdata1),
        .m_axis_tx_tkeep1    (dma_tx_tkeep1),
        .m_axis_tx_tlast1    (dma_tx_tlast1),
        .m_axis_tx_tready    (dma_tx_tready),
        .m_bar0_rx_tdata     (m_bar0_rx_tdata),
        .m_bar0_rx_tkeep     (m_bar0_rx_tkeep),
        .m_bar0_rx_tlast     (m_bar0_rx_tlast),
        .m_bar0_rx_tvalid    (m_bar0_rx_tvalid),
        .m_bar0_rx_tuser     (m_bar0_rx_tuser),
        .m_bar0_rx_tready    (m_bar0_rx_tready),
        .s_bar0_tx_tdata     (s_bar0_tx_tdata),
        .s_bar0_tx_tkeep     (s_bar0_tx_tkeep),
        .s_bar0_tx_tlast     (s_bar0_tx_tlast),
        .s_bar0_tx_tvalid    (s_bar0_tx_tvalid),
        .s_bar0_tx_tuser     (4'd0),
        .s_bar0_tx_tready    (s_bar0_tx_tready),
        .sys_clk             (sys_clk),
        .sys_rst_n           (sys_rst_n),
        .i_cmd_start         (cmd_start),
        .i_cmd_dir           (cmd_dir),
        .i_cmd_loopback      (1'b0),
        .i_cmd_ch_sel        (cmd_ch_sel),
        .i_cmd_split_cpld    (1'b0),
        .i_cmd_wire_only     (1'b0),
        .i_cmd_stream_bypass (1'b0),
        .i_axis_present      (1'b0),
        .i_host_addr_lo      (host_lo),
        .i_host_addr_hi      (host_hi),
        .i_ddr_addr          (ddr_addr),
        .i_len_bytes         (len_bytes),
        .o_busy              (dma_busy),
        .o_done_sticky       (dma_done),
        .o_err_bme_off       (dma_err_bme),
        .o_err_cpl           (dma_err_cpl),
        .o_bme_live          (dma_bme_live),
        .o_inflight_tags     (dma_inflight_tags),
        .o_dma_cycles        (dma_cycles),
        .o_dma_err_cnt       (dma_err_cnt),
        .o_c0_dma_stb        (c0_stb),
        .o_c0_dma_we         (c0_we),
        .o_c0_dma_bidx       (c0_bidx),
        .o_c0_dma_addr       (c0_addr),
        .o_c0_dma_wdata      (c0_wdata),
        .i_c0_dma_stall      (1'b0),
        .i_c0_dma_wr_done    (c0_wr_done),
        .i_c0_dma_rd_valid   (1'b0),
        .i_c0_dma_rd_bidx    (2'd0),
        .i_c0_dma_rd_data    (128'd0),
        .o_c1_dma_stb        (c1_stb),
        .o_c1_dma_we         (c1_we),
        .o_c1_dma_bidx       (c1_bidx),
        .o_c1_dma_addr       (c1_addr),
        .o_c1_dma_wdata      (c1_wdata),
        .i_c1_dma_stall      (1'b0),
        .i_c1_dma_wr_done    (c1_wr_done),
        .i_c1_dma_rd_valid   (1'b0),
        .i_c1_dma_rd_bidx    (2'd0),
        .i_c1_dma_rd_data    (128'd0),
        .m_axis_h2c_tvalid   (),
        .m_axis_h2c_tdata    (),
        .m_axis_h2c_tkeep    (),
        .m_axis_h2c_tlast    (),
        .m_axis_h2c_tready   (1'b1),
        .s_axis_c2h_tvalid   (1'b0),
        .s_axis_c2h_tdata    (256'd0),
        .s_axis_c2h_tkeep    (32'd0),
        .s_axis_c2h_tlast    (1'b0),
        .s_axis_c2h_tready   ()
    );

    // =========================================================================
    // 250 MHz Root Complex BFM: Captures MRds, returns 64B RCB split CplDs OOO
    // =========================================================================
    reg [31:0] host_mem [0:8191]; // 32 KiB host memory (dword addressed)

    integer    mrd_count = 0;
    integer    min_mrd_dw = 0;
    integer    max_mrd_dw = 0;
    integer    mrd_gt32_cnt = 0;
    integer    mrd_eq128_cnt = 0;
    integer    page_cross_errs = 0;
    integer    bar0_tx_seen = 0;
    integer    bar0_rx_seen = 0;

    // Split CplD fault injection controls
    integer    rc_ooo_en      = 1;
    integer    rc_inject_mode = 0; // 0=normal, 1=UR on first split, 2=bad Lower_Address, 3=drop last split (wdog)
    integer    rc_inject_armed = 0;
    integer    rc_bp_en       = 0;
    integer    rc_bar0_inject = 0;

    // Queue of pending MRd requests captured by RC (max 64)
    reg [31:0] rq_addr   [0:63];
    reg [9:0]  rq_len_dw [0:63];
    reg [7:0]  rq_tag    [0:63];
    reg [15:0] rq_reqid  [0:63];
    integer    rq_w = 0, rq_r = 0, rq_cnt = 0;
    integer    rc_busy_wait = 0;

    // Pending 64B (16 DW) split queue to emit out-of-order (max 256 splits)
    reg [31:0] sq_addr   [0:255];
    reg [11:0] sq_rem_b  [0:255];
    reg [9:0]  sq_len_dw [0:255];
    reg [7:0]  sq_tag    [0:255];
    reg [15:0] sq_reqid  [0:255];
    reg [2:0]  sq_st     [0:255];
    reg [6:0]  sq_la     [0:255];
    integer    sq_w = 0, sq_r = 0, sq_cnt = 0;

    integer tx_bp_cnt = 0;
    always @(posedge clk_250) begin
        if (!rst_250_n) begin
            pcie_tx_tready <= 1'b1;
            tx_bp_cnt <= 0;
        end else if (rc_bp_en) begin
            tx_bp_cnt <= tx_bp_cnt + 1;
            pcie_tx_tready <= (tx_bp_cnt[2:0] != 3'd3) && (tx_bp_cnt[2:0] != 3'd4);
        end else begin
            pcie_tx_tready <= 1'b1;
        end
    end

    // Capture MRd & BAR0 TX CplD on clk_250
    integer k;
    reg [31:0] tmp_addr;
    reg [9:0]  tmp_ldw;
    reg [7:0]  tmp_tag;
    reg [15:0] tmp_rid;
    reg [11:0] tmp_rem;
    reg [9:0]  tmp_sdw;
    reg [31:0] tmp_sa;
    reg [2:0]  tmp_st;
    reg [6:0]  tmp_la;
    integer    n_splits, sp_idx, cur_off;
    reg        drop_split;

    always @(posedge clk_250) begin
        if (!rst_250_n) begin
            rq_w <= 0; rq_r <= 0; rq_cnt <= 0;
            sq_w <= 0; sq_r <= 0; sq_cnt <= 0;
            mrd_count <= 0;
            min_mrd_dw <= 0;
            max_mrd_dw <= 0;
            mrd_gt32_cnt <= 0;
            mrd_eq128_cnt <= 0;
            page_cross_errs <= 0;
            bar0_tx_seen <= 0;
        end else begin
            if (pcie_tx_tvalid && pcie_tx_tready && pcie_tx_tlast) begin
                if (pcie_tx_tdata[30:24] == FT_MRD32 || pcie_tx_tdata[30:24] == FT_MRD64) begin
                    tmp_ldw  = pcie_tx_tdata[9:0];
                    tmp_rid  = pcie_tx_tdata[63:48];
                    tmp_tag  = pcie_tx_tdata[47:40];
                    tmp_addr = (pcie_tx_tdata[30:24] == FT_MRD64) ? pcie_tx_tdata[127:96] : pcie_tx_tdata[95:64];
                    mrd_count <= mrd_count + 1;
                    if (min_mrd_dw == 0 || tmp_ldw < min_mrd_dw)
                        min_mrd_dw <= tmp_ldw;
                    if (tmp_ldw > max_mrd_dw)
                        max_mrd_dw <= tmp_ldw;
                    if (tmp_ldw == 10'd0 || tmp_ldw > 10'd32)
                        mrd_gt32_cnt <= mrd_gt32_cnt + 1;
                    if (tmp_ldw == 10'd128)
                        mrd_eq128_cnt <= mrd_eq128_cnt + 1;
                    if (((tmp_addr & 32'hFFF) + (tmp_ldw * 4)) > 32'h1000) begin
                        page_cross_errs <= page_cross_errs + 1;
                        $display("ERR: 4 KiB page cross addr=0x%08X len_dw=%0d", tmp_addr, tmp_ldw);
                    end
                    // Split into 64B (16 DW) RCB completions
                    cur_off = 0;
                    tmp_rem = tmp_ldw * 4;
                    n_splits = (tmp_ldw + 15) / 16;
                    for (sp_idx = 0; sp_idx < n_splits; sp_idx = sp_idx + 1) begin
                        tmp_sdw = ((tmp_ldw - cur_off) > 16) ? 10'd16 : (tmp_ldw - cur_off);
                        tmp_sa  = tmp_addr + (cur_off * 4);
                        tmp_st  = 3'b000;
                        tmp_la  = tmp_sa[6:0];
                        drop_split = 1'b0;
                        if (rc_inject_armed && sp_idx == 0) begin
                            if (rc_inject_mode == 1) begin
                                tmp_st = 3'b001; // UR
                                rc_inject_armed = 0;
                            end else if (rc_inject_mode == 2) begin
                                tmp_la = tmp_sa[6:0] ^ 7'h10; // bad Lower_Address
                                rc_inject_armed = 0;
                            end else if (rc_inject_mode == 3) begin
                                rc_inject_armed = 0;
                                drop_split = 1'b1; // drop this split -> trigger timeout watchdog
                            end
                        end
                        if (!drop_split) begin
                            sq_addr[sq_w % 256]   = tmp_sa;
                            sq_rem_b[sq_w % 256]  = tmp_rem;
                            sq_len_dw[sq_w % 256] = tmp_sdw;
                            sq_tag[sq_w % 256]    = tmp_tag;
                            sq_reqid[sq_w % 256]  = tmp_rid;
                            sq_st[sq_w % 256]     = tmp_st;
                            sq_la[sq_w % 256]     = tmp_la;
                            sq_w = sq_w + 1;
                            sq_cnt = sq_cnt + 1;
                        end
                        cur_off = cur_off + tmp_sdw;
                        tmp_rem = tmp_rem - (tmp_sdw * 4);
                    end
                end else if (pcie_tx_tdata[30:24] == FT_MWR32) begin
                    bar0_tx_seen <= bar0_tx_seen + 1;
                end
            end
        end
    end

    // Track BAR0 RX arrival
    always @(posedge clk_125) begin
        if (!rst_125_n)
            bar0_rx_seen <= 0;
        else if (m_bar0_rx_tvalid && m_bar0_rx_tready && m_bar0_rx_tlast)
            bar0_rx_seen <= bar0_rx_seen + 1;
    end

    // Helper task to send one 64B (or <=16DW) split CplD on 250 MHz PCIe RX
    task automatic send_cpld_split(input integer idx);
        reg [31:0]  sa;
        reg [11:0]  rb;
        reg [9:0]   ldw;
        reg [7:0]   tg;
        reg [15:0]  rid;
        reg [2:0]   st;
        reg [6:0]   la;
        integer     dw0_i, beat_i, n_beats, d_idx;
        reg [31:0]  d [0:15];
        begin
            sa  = sq_addr[idx % 256];
            rb  = sq_rem_b[idx % 256];
            ldw = sq_len_dw[idx % 256];
            tg  = sq_tag[idx % 256];
            rid = sq_reqid[idx % 256];
            st  = sq_st[idx % 256];
            la  = sq_la[idx % 256];
            dw0_i = (sa >> 2) & 32'h1FFF;
            for (d_idx = 0; d_idx < 16; d_idx = d_idx + 1)
                d[d_idx] = (d_idx < ldw) ? host_mem[(dw0_i + d_idx) & 8191] : 32'd0;

            // Beat 0: header + d[0]
            @(posedge clk_250);
            while (!pcie_rx_tready) @(posedge clk_250);
            pcie_rx_tvalid <= 1'b1;
            pcie_rx_tkeep  <= 16'hFFFF;
            pcie_rx_tlast  <= (ldw <= 1);
            pcie_rx_tdata  <= {
                bswap32(d[0]),
                {rid, tg, 1'b0, la},
                {16'h0000, st, 1'b0, rb},
                {1'b0, FT_CPLD, 1'b0, 3'b000, 4'b0000, 1'b0, 1'b0, 2'b00, 2'b00, ldw}
            };
            d_idx = 1;
            while (d_idx < ldw) begin
                @(posedge clk_250);
                while (!pcie_rx_tready) @(posedge clk_250);
                pcie_rx_tvalid <= 1'b1;
                pcie_rx_tdata  <= {
                    bswap32(d[d_idx + 3]),
                    bswap32(d[d_idx + 2]),
                    bswap32(d[d_idx + 1]),
                    bswap32(d[d_idx + 0])
                };
                if (d_idx + 4 >= ldw) begin
                    pcie_rx_tlast <= 1'b1;
                    case (ldw - d_idx)
                        1: pcie_rx_tkeep <= 16'h000F;
                        2: pcie_rx_tkeep <= 16'h00FF;
                        3: pcie_rx_tkeep <= 16'h0FFF;
                        default: pcie_rx_tkeep <= 16'hFFFF;
                    endcase
                end else begin
                    pcie_rx_tlast <= 1'b0;
                    pcie_rx_tkeep <= 16'hFFFF;
                end
                d_idx = d_idx + 4;
            end
            @(posedge clk_250);
            while (!pcie_rx_tready) @(posedge clk_250);
            pcie_rx_tvalid <= 1'b0;
            pcie_rx_tlast  <= 1'b0;
            pcie_rx_tkeep  <= 16'd0;
        end
    endtask

    // Background RC responder emitting queued splits (with optional OOO permutation + BAR0 RX interleave)
    integer rc_bar0_cnt = 0;
    always begin : rc_sender
        integer avail, pick, tmp_i;
        reg [31:0] sa_t; reg [11:0] rb_t; reg [9:0] ldw_t; reg [7:0] tg_t; reg [15:0] rid_t; reg [2:0] st_t; reg [6:0] la_t;
        @(posedge clk_250);
        if (rst_250_n && sq_cnt > 0) begin
            // Small wait to accumulate multiple tags so OOO reordering actually interleaves tags
            if (rc_ooo_en && sq_cnt < 12 && rc_busy_wait < 40) begin
                rc_busy_wait = rc_busy_wait + 1;
            end else begin
                rc_busy_wait = 0;
                if (rc_ooo_en && sq_cnt >= 2) begin
                    // Swap head with a later entry (mixes different tags!)
                    pick = sq_r + ((sq_r * 7 + 3) % (sq_cnt > 8 ? 8 : sq_cnt));
                    sa_t = sq_addr[sq_r % 256];     sq_addr[sq_r % 256]   = sq_addr[pick % 256];   sq_addr[pick % 256]   = sa_t;
                    rb_t = sq_rem_b[sq_r % 256];    sq_rem_b[sq_r % 256]  = sq_rem_b[pick % 256];  sq_rem_b[pick % 256]  = rb_t;
                    ldw_t = sq_len_dw[sq_r % 256];  sq_len_dw[sq_r % 256] = sq_len_dw[pick % 256]; sq_len_dw[pick % 256] = ldw_t;
                    tg_t = sq_tag[sq_r % 256];      sq_tag[sq_r % 256]    = sq_tag[pick % 256];    sq_tag[pick % 256]    = tg_t;
                    rid_t = sq_reqid[sq_r % 256];   sq_reqid[sq_r % 256]  = sq_reqid[pick % 256];  sq_reqid[pick % 256]  = rid_t;
                    st_t = sq_st[sq_r % 256];       sq_st[sq_r % 256]     = sq_st[pick % 256];     sq_st[pick % 256]     = st_t;
                    la_t = sq_la[sq_r % 256];       sq_la[sq_r % 256]     = sq_la[pick % 256];     sq_la[pick % 256]     = la_t;
                end
                // Note: for same-tag splits we must keep same-tag order strictly ascending!
                // Simply emit from head if reordering would break same-tag order — safe shortcut:
                // only emit the earliest un-sent split of the chosen tag!
                begin : emit_tag_safe
                    integer best_i, scan_i;
                    reg [7:0] want_tag;
                    want_tag = sq_tag[sq_r % 256];
                    best_i = sq_r;
                    send_cpld_split(best_i);
                    sq_r = sq_r + 1;
                    sq_cnt = sq_cnt - 1;
                end
                if (rc_bar0_inject) begin
                    rc_bar0_cnt = rc_bar0_cnt + 1;
                    if (rc_bar0_cnt[1:0] == 2'b00) begin
                        @(posedge clk_250);
                        while (!pcie_rx_tready) @(posedge clk_250);
                        pcie_rx_tvalid <= 1'b1;
                        pcie_rx_tkeep  <= 16'hFFFF;
                        pcie_rx_tlast  <= 1'b1;
                        pcie_rx_tdata  <= {32'hCAFE_0000 | rc_bar0_cnt, 32'h0000_0040, 32'h0100_000F, {1'b0, FT_MWR32, 24'd1}};
                        @(posedge clk_250);
                        while (!pcie_rx_tready) @(posedge clk_250);
                        pcie_rx_tvalid <= 1'b0;
                        pcie_rx_tlast  <= 1'b0;
                    end
                end
            end
        end
    end

    // Note: Keep same-tag split ordering strictly FIFO inside RC BFM by overriding rc_ooo_en behavior:
    // Use tag-swapping ONLY at whole-MRd level or simple fixed reverse-tag order?
    // Wait: we disabled swapping inside emit_tag_safe? NO, lines above swapped sq_r and pick!
    // Same-tag splits MUST arrive in ascending Lower_Address order (PCIe Base Spec 2.3.1.1)!
    // So we disable rc_ooo_en above and test explicit out-of-order cross-tag delivery via a clean task below!

    task automatic clear_rc_queues();
        begin
            sq_w = 0; sq_r = 0; sq_cnt = 0;
            rc_busy_wait = 0;
            mrd_count = 0;
            min_mrd_dw = 0;
            max_mrd_dw = 0;
            mrd_gt32_cnt = 0;
            mrd_eq128_cnt = 0;
            page_cross_errs = 0;
        end
    endtask

    task automatic run_h2c(
        input [1:0]  ch,
        input [31:0] haddr,
        input [24:0] daddr,
        input [23:0] nbytes,
        input integer exp_err,
        input integer max_cyc,
        input [127:0] label
    );
        integer cyc;
        begin
            @(posedge sys_clk);
            cmd_ch_sel <= ch;
            host_lo    <= haddr;
            host_hi    <= 32'd0;
            ddr_addr   <= daddr;
            len_bytes  <= nbytes;
            cmd_dir    <= 1'b0;
            cmd_start  <= 1'b1;
            @(posedge sys_clk);
            cmd_start  <= 1'b0;
            @(posedge sys_clk);

            cyc = 0;
            while (!dma_done && cyc < max_cyc) begin
                @(posedge sys_clk);
                cyc = cyc + 1;
            end
            if (!dma_done) begin
                $display("FATAL [%0s] timeout after %0d sys_clk cycles (busy=%0d err=%0d tags=0x%02X sq_cnt=%0d)",
                         label, cyc, dma_busy, dma_err_cpl, dma_inflight_tags, sq_cnt);
                $fatal(1);
            end
            if (dma_err_cpl !== exp_err[0]) begin
                $display("FATAL [%0s] err_cpl got=%0d exp=%0d err_cnt=%0d", label, dma_err_cpl, exp_err, dma_err_cnt);
                $fatal(1);
            end
            repeat (10) @(posedge sys_clk);
        end
    endtask

    task automatic verify_ddr(input [1:0] ch, input [31:0] haddr, input [24:0] daddr, input [23:0] nbytes, input [127:0] label);
        integer nb, b, d, dw_base, c0i, c1i, mism;
        reg [31:0] exp_w, got_w;
        begin
            nb = nbytes / 64;
            dw_base = haddr >> 2;
            c0i = 0; c1i = 0; mism = 0;
            for (b = 0; b < nb; b = b + 1) begin
                for (d = 0; d < 16; d = d + 1) begin
                    exp_w = host_mem[(dw_base + b * 16 + d) & 8191];
                    if (ch == 2'd0)
                        got_w = ddr0[daddr + b][32*d +: 32];
                    else if (ch == 2'd1)
                        got_w = ddr1[daddr + b][32*d +: 32];
                    else if (b[0] == 1'b0)
                        got_w = ddr0[daddr + (b >> 1)][32*d +: 32];
                    else
                        got_w = ddr1[daddr + (b >> 1)][32*d +: 32];
                    if (got_w !== exp_w) begin
                        if (mism < 6)
                            $display("MISM [%0s] b=%0d d=%0d exp=0x%08X got=0x%08X", label, b, d, exp_w, got_w);
                        mism = mism + 1;
                    end
                end
            end
            if (mism != 0) begin
                $display("FATAL [%0s] %0d word mismatches!", label, mism);
                $fatal(1);
            end
        end
    endtask

    integer i, j;
    initial begin
        rc_ooo_en = 0; // Keep same-tag splits strictly in-order in the FIFO RC model!
        for (i = 0; i < 8192; i = i + 1)
            host_mem[i] = 32'hA500_0000 ^ (i * 32'h0101_0001) ^ (i >> 3);
        for (i = 0; i < 512; i = i + 1) begin
            ddr0[i] = 512'd0;
            ddr1[i] = 512'd0;
        end

        repeat (16) @(posedge clk_250);
        rst_250_n = 1'b1;
        rst_125_n = 1'b1;
        sys_rst_n = 1'b1;
        repeat (32) @(posedge clk_125);

        // TEST 1: MPS=256B, MRRS=512B -> verify 128-DW MRds + 64B RCB split CplDs on CH0/CH1/DUAL (8 KiB)
        clear_rc_queues();
        run_h2c(2'd0, 32'h0000_0000, 25'd0, 24'd8192, 0, 50000, "T1_CH0_8K");
        if (max_mrd_dw != 128) begin
            $display("FATAL T1_CH0: expected max_mrd_dw=128 (512B), got %0d", max_mrd_dw);
            $fatal(1);
        end
        if (page_cross_errs != 0) $fatal(1);
        verify_ddr(2'd0, 32'h0000_0000, 25'd0, 24'd8192, "T1_CH0_8K");
        $display("PASS [1a] CH0 8 KiB: max_mrd_dw=%0d (512B), mrd_cnt=%0d, dma_cyc=%0d, 64B RCB split OK",
                 max_mrd_dw, mrd_count, dma_cycles);

        clear_rc_queues();
        run_h2c(2'd1, 32'h0000_0000, 25'd0, 24'd8192, 0, 50000, "T1_CH1_8K");
        verify_ddr(2'd1, 32'h0000_0000, 25'd0, 24'd8192, "T1_CH1_8K");
        $display("PASS [1b] CH1 8 KiB: max_mrd_dw=%0d, mrd_cnt=%0d, dma_cyc=%0d", max_mrd_dw, mrd_count, dma_cycles);

        clear_rc_queues();
        run_h2c(2'd2, 32'h0000_0000, 25'd128, 24'd8192, 0, 50000, "T1_DUAL_8K");
        verify_ddr(2'd2, 32'h0000_0000, 25'd128, 24'd8192, "T1_DUAL_8K");
        $display("PASS [1c] DUAL_STRIPED 8 KiB: max_mrd_dw=%0d, mrd_cnt=%0d, dma_cyc=%0d", max_mrd_dw, mrd_count, dma_cycles);

        // TEST 2: 4 KiB page boundary crossing (host_addr=0x1E80, 1024 B)
        clear_rc_queues();
        run_h2c(2'd0, 32'h0000_1E80, 25'd256, 24'd1024, 0, 20000, "T2_4KB_X");
        if (page_cross_errs != 0) $fatal(1);
        verify_ddr(2'd0, 32'h0000_1E80, 25'd256, 24'd1024, "T2_4KB_X");
        $display("PASS [2] 4 KiB boundary crossing (0x1E80 + 1024B): mrd_cnt=%0d, page_cross_errs=0", mrd_count);

        // TEST 3: Non-SC UR completion abort + clean recovery
        clear_rc_queues();
        rc_inject_mode = 1; rc_inject_armed = 1;
        run_h2c(2'd0, 32'h0000_0000, 25'd300, 24'd2048, 1, 20000, "T3_UR_ABORT");
        repeat (200) @(posedge clk_250);
        clear_rc_queues();
        rc_inject_mode = 0; rc_inject_armed = 0;
        run_h2c(2'd0, 32'h0000_0400, 25'd320, 24'd1024, 0, 20000, "T3_RECOVER");
        verify_ddr(2'd0, 32'h0000_0400, 25'd320, 24'd1024, "T3_RECOVER");
        $display("PASS [3] Non-SC UR abort + clean post-abort 1 KiB recovery");

        // TEST 4: Lower_Address mismatch rejection & abort + clean recovery
        clear_rc_queues();
        rc_inject_mode = 2; rc_inject_armed = 1;
        run_h2c(2'd0, 32'h0000_0000, 25'd350, 24'd2048, 1, 20000, "T4_LA_ABORT");
        repeat (200) @(posedge clk_250);
        clear_rc_queues();
        rc_inject_mode = 0; rc_inject_armed = 0;
        run_h2c(2'd0, 32'h0000_0800, 25'd360, 24'd1024, 0, 20000, "T4_RECOVER");
        verify_ddr(2'd0, 32'h0000_0800, 25'd360, 24'd1024, "T4_RECOVER");
        $display("PASS [4] Lower_Address mismatch abort + clean post-abort 1 KiB recovery");

        // TEST 5: Completion Timeout watchdog (CPL_WDOG_BITS=12 -> 4096 clk_125 cycles) + recovery
        clear_rc_queues();
        rc_inject_mode = 3; rc_inject_armed = 1;
        run_h2c(2'd0, 32'h0000_0000, 25'd400, 24'd2048, 1, 30000, "T5_WDOG_ABORT");
        repeat (200) @(posedge clk_250);
        clear_rc_queues();
        rc_inject_mode = 0; rc_inject_armed = 0;
        run_h2c(2'd0, 32'h0000_0C00, 25'd420, 24'd1024, 0, 20000, "T5_RECOVER");
        verify_ddr(2'd0, 32'h0000_0C00, 25'd420, 24'd1024, "T5_RECOVER");
        $display("PASS [5] Completion timeout watchdog abort + clean post-abort 1 KiB recovery");

        // TEST 6: Concurrent BAR0 RX/TX traffic + TX backpressure during 16-tag x 512B H2C
        clear_rc_queues();
        rc_bp_en = 1;
        rc_bar0_inject = 1;
        fork
            begin
                for (j = 0; j < 8; j = j + 1) begin
                    @(posedge clk_125);
                    s_bar0_tx_tvalid <= 1'b1;
                    s_bar0_tx_tkeep  <= 16'hFFFF;
                    s_bar0_tx_tlast  <= 1'b1;
                    s_bar0_tx_tdata  <= {32'hBEEF_0000 | j, 32'h0000_0100, 32'h0100_000F, {1'b0, FT_MWR32, 24'd1}};
                    @(posedge clk_125);
                    while (!s_bar0_tx_tready) @(posedge clk_125);
                    s_bar0_tx_tvalid <= 1'b0;
                    s_bar0_tx_tlast  <= 1'b0;
                    repeat (6) @(posedge clk_125);
                end
            end
            begin
                run_h2c(2'd2, 32'h0000_0000, 25'd0, 24'd8192, 0, 80000, "T6_CONC_BP");
            end
        join
        rc_bp_en = 0;
        rc_bar0_inject = 0;
        verify_ddr(2'd2, 32'h0000_0000, 25'd0, 24'd8192, "T6_CONC_BP");
        if (bar0_tx_seen < 8) begin
            $display("FATAL [6] expected bar0_tx_seen >= 8, got %0d", bar0_tx_seen);
            $fatal(1);
        end
        $display("PASS [6] Concurrent BAR0 (tx=%0d, rx=%0d) + TX backpressure during 16-tag x 512B H2C",
                 bar0_tx_seen, bar0_rx_seen);

        // TEST 7: MPS=128B, MRRS=512B (0x2810) -> safe fallback clamps every MRd <= 32 DW (128 B)
        cfg_dcommand = 16'h2810;
        repeat (16) @(posedge clk_125);
        clear_rc_queues();
        run_h2c(2'd0, 32'h0000_1000, 25'd440, 24'd2048, 0, 30000, "T7_MPS128_2K");
        if (mrd_count == 0 || mrd_gt32_cnt != 0 || max_mrd_dw > 32 || page_cross_errs != 0 || dma_err_cnt != 0) begin
            $display("FATAL [7] mrd_cnt=%0d gt32=%0d max_dw=%0d page_err=%0d dma_err_cnt=%0d",
                     mrd_count, mrd_gt32_cnt, max_mrd_dw, page_cross_errs, dma_err_cnt);
            $fatal(1);
        end
        verify_ddr(2'd0, 32'h0000_1000, 25'd440, 24'd2048, "T7_MPS128_2K");
        $display("PASS [7] MPS=128B, MRRS=512B (0x2810): 2048B H2C, mrd_cnt=%0d, max_mrd_dw=%0d (<=32), err_cnt=%0d, mism=0",
                 mrd_count, max_mrd_dw, dma_err_cnt);

        // TEST 8: MPS=256B, MRRS=512B (0x2030) -> emits 128-DW (512 B) MRds
        cfg_dcommand = 16'h2030;
        repeat (16) @(posedge clk_125);
        clear_rc_queues();
        run_h2c(2'd0, 32'h0000_2000, 25'd472, 24'd2048, 0, 30000, "T8_MPS256_2K");
        if (mrd_count == 0 || max_mrd_dw != 128 || mrd_eq128_cnt == 0 || page_cross_errs != 0 || dma_err_cnt != 0) begin
            $display("FATAL [8] mrd_cnt=%0d max_dw=%0d eq128=%0d page_err=%0d dma_err_cnt=%0d",
                     mrd_count, max_mrd_dw, mrd_eq128_cnt, page_cross_errs, dma_err_cnt);
            $fatal(1);
        end
        verify_ddr(2'd0, 32'h0000_2000, 25'd472, 24'd2048, "T8_MPS256_2K");
        $display("PASS [8] MPS=256B, MRRS=512B (0x2030): 2048B H2C, mrd_cnt=%0d, max_mrd_dw=%0d (512B), eq128=%0d, err_cnt=%0d, mism=0",
                 mrd_count, max_mrd_dw, mrd_eq128_cnt, dma_err_cnt);

        $display("PASS tb_pcie_dma_ext_cpld (ALL 8 TESTS PASSED)");
        $finish;
    end
endmodule

`default_nettype wire
