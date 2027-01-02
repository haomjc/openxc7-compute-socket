`default_nettype none
`timescale 1ns / 1ps

// Async LUTRAM FIFO (distributed RAM only, zero BRAM, zero DOA_REG=1 risk).
// FWFT-style combinational read port for minimal streaming latency.
module icap_dpr_async_lutram_fifo #(
    parameter integer DATA_W = 32,
    parameter integer ADDR_W = 8
) (
    input  wire                wr_clk,
    input  wire                wr_rst_n,
    input  wire                wr_clr,
    input  wire                wr_en,
    input  wire [DATA_W-1:0]   wr_data,
    output wire                wr_full,
    output wire [ADDR_W:0]     wr_count,

    input  wire                rd_clk,
    input  wire                rd_rst_n,
    input  wire                rd_clr,
    input  wire                rd_en,
    output wire [DATA_W-1:0]   rd_data,
    output wire                rd_empty,
    output wire [ADDR_W:0]     rd_count
);
    localparam integer DEPTH = (1 << ADDR_W);

    (* ram_style = "distributed" *) reg [DATA_W-1:0] mem [0:DEPTH-1];

    reg  [ADDR_W:0] wr_bin, wr_gray;
    reg  [ADDR_W:0] rd_bin, rd_gray;

    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] rd_gray_ws1, rd_gray_ws2;
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] wr_gray_rs1, wr_gray_rs2;

    function [ADDR_W:0] bin2gray;
        input [ADDR_W:0] b;
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    function [ADDR_W:0] gray2bin;
        input [ADDR_W:0] g;
        integer idx;
        begin
            gray2bin[ADDR_W] = g[ADDR_W];
            for (idx = ADDR_W - 1; idx >= 0; idx = idx - 1) begin
                gray2bin[idx] = gray2bin[idx + 1] ^ g[idx];
            end
        end
    endfunction

    wire [ADDR_W:0] wr_bin_next  = wr_bin + {{ADDR_W{1'b0}}, (wr_en && !wr_full)};
    wire [ADDR_W:0] wr_gray_next = bin2gray(wr_bin_next);

    wire [ADDR_W:0] rd_bin_sync_w = gray2bin(rd_gray_ws2);
    assign wr_count = wr_bin - rd_bin_sync_w;
    assign wr_full  = (wr_gray == {~rd_gray_ws2[ADDR_W:ADDR_W-1], rd_gray_ws2[ADDR_W-2:0]});

    wire [ADDR_W:0] rd_bin_next  = rd_bin + {{ADDR_W{1'b0}}, (rd_en && !rd_empty)};
    wire [ADDR_W:0] rd_gray_next = bin2gray(rd_bin_next);

    wire [ADDR_W:0] wr_bin_sync_r = gray2bin(wr_gray_rs2);
    assign rd_count = wr_bin_sync_r - rd_bin;
    assign rd_empty = (rd_gray == wr_gray_rs2);
    assign rd_data  = mem[rd_bin[ADDR_W-1:0]];

    always @(posedge wr_clk) begin
        if (!wr_rst_n || wr_clr) begin
            wr_bin      <= {(ADDR_W+1){1'b0}};
            wr_gray     <= {(ADDR_W+1){1'b0}};
            rd_gray_ws1 <= {(ADDR_W+1){1'b0}};
            rd_gray_ws2 <= {(ADDR_W+1){1'b0}};
        end else begin
            rd_gray_ws1 <= rd_gray;
            rd_gray_ws2 <= rd_gray_ws1;
            if (wr_en && !wr_full) begin
                mem[wr_bin[ADDR_W-1:0]] <= wr_data;
                wr_bin                  <= wr_bin_next;
                wr_gray                 <= wr_gray_next;
            end
        end
    end

    always @(posedge rd_clk) begin
        if (!rd_rst_n || rd_clr) begin
            rd_bin      <= {(ADDR_W+1){1'b0}};
            rd_gray     <= {(ADDR_W+1){1'b0}};
            wr_gray_rs1 <= {(ADDR_W+1){1'b0}};
            wr_gray_rs2 <= {(ADDR_W+1){1'b0}};
        end else begin
            wr_gray_rs1 <= wr_gray;
            wr_gray_rs2 <= wr_gray_rs1;
            if (rd_en && !rd_empty) begin
                rd_bin  <= rd_bin_next;
                rd_gray <= rd_gray_next;
            end
        end
    end
endmodule

// Xilinx 7-Series ICAPE2 (ICAP_X0Y1, X32) DPR Streaming + Readback Controller
// with Hardware FAR/Command Firewall and Drop-In Legacy IPROG MultiBoot compatibility.
//
// Xilinx 7-series mid-row 1-frame FDRI pipeline flush firewall:
//   When FDRI writes reach ALLOWED_COL_MAX (e.g. col=45, minor=35), the controller
//   tracks auto-incremented FAR into the virtual flush column ALLOWED_COL_MAX + 1.
//   At most FLUSH_FRAMES (1 frame = 101 words) is permitted in that virtual column,
//   AND every word in that flush frame MUST be 32'h0000_0000 (a 2nd zero flush frame
//   overwrites live COL_MAX+1/minor=0 SRAM!). Any non-zero flush word or 2nd flush
//   frame latches o_fw_blocked_sticky and forces CSIB=1.
module icap_dpr_ctrl #(
    parameter integer USE_ICAPE2          = 1,
    parameter integer ALLOWED_HALF        = 1,
    parameter integer ALLOWED_ROW         = 0,
    parameter integer ALLOWED_ROW_MIN     = ALLOWED_ROW,
    parameter integer ALLOWED_ROW_MAX     = ALLOWED_ROW,
    parameter integer ALLOWED_COL_MIN     = 38,
    parameter integer ALLOWED_COL_MAX     = 45,
    parameter integer ALLOWED_BT0_ONLY    = 1,
    parameter integer ALLOW_BT1           = 0,
    parameter integer ALLOWED_BT1_COL_MIN = 0,
    parameter integer ALLOWED_BT1_COL_MAX = 0,
    parameter integer BT1_FRAMES_PER_COL  = 128,
    parameter integer BT0_MAX_MINOR       = 36,
    parameter integer FRAMES_PER_COL      = 36,
    parameter integer WORDS_PER_FRAME     = 101,
    parameter integer FLUSH_FRAMES        = 1, // Mid-row FDRI pipeline depth is 1 frame (101w); 2nd frame wipes COL_MAX+1 minor=0!
    parameter integer TX_DEPTH_LOG2       = 8, // 256 x 32b LUTRAM
    parameter integer RX_DEPTH_LOG2       = 6  // 64 x 32b LUTRAM
) (
    // Dual clock domains: sys_clk (CSR/host streaming) and icap_clk (<=100 MHz ICAPE2)
    input  wire                     sys_clk,
    input  wire                     sys_rst_n,
    input  wire                     icap_clk,
    input  wire                     icap_rst_n,

    // Legacy MultiBoot ports (icap_clk domain; 100% compatible with icap_multiboot.v)
    input  wire                     start,
    input  wire                     armed,
    input  wire [31:0]              bootaddr,
    output reg                      busy,
    output reg                      done,
    output reg  [31:0]              dbg_last_word,
    output reg                      dbg_icap_en,

    // DPR firewall control (sys_clk domain)
    input  wire                     i_fw_en,

    // TX streaming FIFO interface (sys_clk domain)
    input  wire                     i_tx_fifo_clr,
    input  wire                     i_tx_wr_en,
    input  wire [31:0]              i_tx_wr_data,
    output wire                     o_tx_full,
    output wire [TX_DEPTH_LOG2:0]   o_tx_count,

    // RX readback FIFO interface (sys_clk domain, FWFT)
    input  wire                     i_rx_fifo_clr,
    input  wire                     i_rx_rd_en,
    output wire [31:0]              o_rx_rd_data,
    output wire                     o_rx_empty,
    output wire [RX_DEPTH_LOG2:0]   o_rx_count,

    // Readback trigger (sys_clk domain)
    input  wire                     i_rd_start,
    input  wire [7:0]               i_rd_count,

    // Status outputs (sys_clk domain)
    output wire                     o_dpr_busy,
    output wire                     o_fw_blocked_sticky,
    output wire [31:0]              o_last_rd_word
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

    // UG470 register & command constants
    localparam [4:0] REG_FAR    = 5'h01;
    localparam [4:0] REG_FDRI   = 5'h02;
    localparam [4:0] REG_CMD    = 5'h04;
    localparam [4:0] REG_CTL0   = 5'h05;
    localparam [4:0] REG_COR0   = 5'h09;
    localparam [4:0] REG_COR1   = 5'h0E;
    localparam [4:0] REG_WBSTAR = 5'h10;
    localparam [4:0] REG_TIMER  = 5'h11;
    localparam [4:0] REG_CTL1   = 5'h18;

    localparam [31:0] CMD_LFRM     = 32'h0000_0003;
    localparam [31:0] CMD_START    = 32'h0000_0005;
    localparam [31:0] CMD_RCRC     = 32'h0000_0007;
    localparam [31:0] CMD_AGHIGH   = 32'h0000_0008;
    localparam [31:0] CMD_GRESTORE = 32'h0000_000A;
    localparam [31:0] CMD_SHUTDOWN = 32'h0000_000B;
    localparam [31:0] CMD_DESYNC   = 32'h0000_000D;
    localparam [31:0] CMD_IPROG    = 32'h0000_000F;

    localparam [31:0] WORD_SYNC = 32'hAA99_5566;
    localparam [31:0] WORD_NOOP = 32'h2000_0000;

    function is_forbidden_reg;
        input [4:0] r;
        begin
            is_forbidden_reg = (r == REG_CTL0) || (r == REG_CTL1) ||
                               (r == REG_COR0) || (r == REG_COR1) ||
                               (r == REG_WBSTAR) || (r == REG_TIMER);
        end
    endfunction

    function is_forbidden_cmd;
        input [31:0] v;
        begin
            is_forbidden_cmd = (v == CMD_IPROG) || (v == CMD_SHUTDOWN) ||
                               (v == CMD_GRESTORE) || (v == CMD_AGHIGH) ||
                               (v == CMD_LFRM) || (v == CMD_START) ||
                               (v[4:0] == 5'h0F) || (v[4:0] == 5'h0B) ||
                               (v[4:0] == 5'h0A) || (v[4:0] == 5'h08) ||
                               (v[4:0] == 5'h03) || (v[4:0] == 5'h05);
        end
    endfunction

    function is_far_allowed;
        input [31:0] far_w;
        reg [2:0] bt;
        reg       hf;
        reg [4:0] rw;
        reg [9:0] cl;
        reg [6:0] mn;
        reg       row_ok;
        reg       bt0_ok;
        reg       bt1_ok;
        begin
            bt = far_w[25:23];
            hf = far_w[22];
            rw = far_w[21:17];
            cl = far_w[16:7];
            mn = far_w[6:0];
            row_ok = (hf == ALLOWED_HALF[0]) &&
                     (rw >= ALLOWED_ROW_MIN[4:0]) &&
                     (rw <= ALLOWED_ROW_MAX[4:0]);
            bt0_ok = (bt == 3'd0) &&
                     (cl >= ALLOWED_COL_MIN[9:0]) &&
                     (cl <= ALLOWED_COL_MAX[9:0]) &&
                     ({1'b0, mn} < BT0_MAX_MINOR[7:0]);
            bt1_ok = (bt == 3'd1) &&
                     ((ALLOW_BT1 != 0) || (ALLOWED_BT0_ONLY == 0)) &&
                     (cl >= ALLOWED_BT1_COL_MIN[9:0]) &&
                     (cl <= ALLOWED_BT1_COL_MAX[9:0]) &&
                     ({1'b0, mn} < BT1_FRAMES_PER_COL[7:0]);
            is_far_allowed = row_ok && (bt0_ok || bt1_ok);
        end
    endfunction

    // -------------------------------------------------------------------------
    // CDC toggles: sys_clk -> icap_clk
    // -------------------------------------------------------------------------
    reg       tx_clr_tog_sys;
    reg       rx_clr_tog_sys;
    reg       rd_req_tog_sys;
    reg [7:0] rd_cnt_lat_sys;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            tx_clr_tog_sys <= 1'b0;
            rx_clr_tog_sys <= 1'b0;
            rd_req_tog_sys <= 1'b0;
            rd_cnt_lat_sys <= 8'd0;
        end else begin
            if (i_tx_fifo_clr) begin
                tx_clr_tog_sys <= ~tx_clr_tog_sys;
            end
            if (i_rx_fifo_clr) begin
                rx_clr_tog_sys <= ~rx_clr_tog_sys;
            end
            if (i_rd_start && (i_rd_count != 8'd0)) begin
                rd_req_tog_sys <= ~rd_req_tog_sys;
                rd_cnt_lat_sys <= i_rd_count;
            end
        end
    end

    (* ASYNC_REG = "TRUE" *) reg tx_clr_s1, tx_clr_s2, tx_clr_s3;
    (* ASYNC_REG = "TRUE" *) reg rx_clr_s1, rx_clr_s2, rx_clr_s3;
    (* ASYNC_REG = "TRUE" *) reg rd_req_s1, rd_req_s2, rd_req_s3;
    (* ASYNC_REG = "TRUE" *) reg fw_en_s1,  fw_en_s2;

    wire tx_clr_pulse_icap = (tx_clr_s2 != tx_clr_s3);
    wire rx_clr_pulse_icap = (rx_clr_s2 != rx_clr_s3);
    wire rd_req_pulse_icap = (rd_req_s2 != rd_req_s3);

    // -------------------------------------------------------------------------
    // Async LUTRAM FIFOs
    // -------------------------------------------------------------------------
    reg         tx_rd_en;
    wire [31:0] tx_rd_data;
    wire        tx_empty;
    wire [TX_DEPTH_LOG2:0] tx_rd_count_unused;

    reg         rx_wr_en;
    reg  [31:0] rx_wr_data;
    wire        rx_full;
    wire [RX_DEPTH_LOG2:0] rx_wr_count_unused;

    icap_dpr_async_lutram_fifo #(
        .DATA_W(32),
        .ADDR_W(TX_DEPTH_LOG2)
    ) u_tx_fifo (
        .wr_clk   (sys_clk),
        .wr_rst_n (sys_rst_n),
        .wr_clr   (i_tx_fifo_clr),
        .wr_en    (i_tx_wr_en),
        .wr_data  (i_tx_wr_data),
        .wr_full  (o_tx_full),
        .wr_count (o_tx_count),
        .rd_clk   (icap_clk),
        .rd_rst_n (icap_rst_n),
        .rd_clr   (tx_clr_pulse_icap),
        .rd_en    (tx_rd_en),
        .rd_data  (tx_rd_data),
        .rd_empty (tx_empty),
        .rd_count (tx_rd_count_unused)
    );

    icap_dpr_async_lutram_fifo #(
        .DATA_W(32),
        .ADDR_W(RX_DEPTH_LOG2)
    ) u_rx_fifo (
        .wr_clk   (icap_clk),
        .wr_rst_n (icap_rst_n),
        .wr_clr   (rx_clr_pulse_icap),
        .wr_en    (rx_wr_en),
        .wr_data  (rx_wr_data),
        .wr_full  (rx_full),
        .wr_count (rx_wr_count_unused),
        .rd_clk   (sys_clk),
        .rd_rst_n (sys_rst_n),
        .rd_clr   (i_rx_fifo_clr),
        .rd_en    (i_rx_rd_en),
        .rd_data  (o_rx_rd_data),
        .rd_empty (o_rx_empty),
        .rd_count (o_rx_count)
    );

    // -------------------------------------------------------------------------
    // ICAPE2 primitive (ICAP_X0Y1, X32)
    // -------------------------------------------------------------------------
    reg  [31:0] icap_din;
    reg         icap_csib;
    reg         icap_rdwrb;
    wire [31:0] icap_dout;

    generate
        if (USE_ICAPE2) begin : g_icap
            (* LOC = "ICAP_X0Y1", KEEP = "TRUE" *)
            ICAPE2 #(
                .ICAP_WIDTH("X32"),
                .SIM_CFG_FILE_NAME("NONE")
            ) u_icap (
                .CLK   (icap_clk),
                .CSIB  (icap_csib),
                .RDWRB (icap_rdwrb),
                .I     (icap_din),
                .O     (icap_dout)
            );
        end else begin : g_sim
            assign icap_dout = 32'd0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Main ICAP state machine + Legacy MultiBoot ROM + Hardware Firewall
    // -------------------------------------------------------------------------
    localparam [3:0] ST_IDLE      = 4'd0;
    localparam [3:0] ST_WR_TURN1  = 4'd1;
    localparam [3:0] ST_WR_TURN2  = 4'd2;
    localparam [3:0] ST_WR_STREAM = 4'd3;
    localparam [3:0] ST_RD_TURN1  = 4'd4;
    localparam [3:0] ST_RD_TURN2  = 4'd5;
    localparam [3:0] ST_RD_ACTIVE = 4'd6;
    localparam [3:0] ST_RD_POST1  = 4'd7;
    localparam [3:0] ST_RD_POST2  = 4'd8;
    localparam [3:0] ST_MB_TURN1  = 4'd9;
    localparam [3:0] ST_MB_TURN2  = 4'd10;
    localparam [3:0] ST_MB_STREAM = 4'd11;

    reg [3:0]  state;
    reg [31:0] mb_seq [0:10];
    reg [3:0]  mb_idx;

    reg        rd_pending;
    reg [7:0]  rd_cnt_rem;
    reg        rd_sample_pipe;
    reg [31:0] last_rd_word_icap;
    reg        fw_blocked_sticky_icap;

    // Packet parser & FAR firewall state (icap_clk domain)
    reg        pkt_synced;
    reg [4:0]  pkt_last_reg;
    reg [4:0]  pkt_cur_reg;
    reg [26:0] pkt_rem;
    reg        far_valid_seen;
    reg [2:0]  cur_far_bt;
    reg [9:0]  cur_far_col;
    reg [6:0]  cur_far_minor;
    reg [6:0]  fdri_word_in_frame;

    // Combinational firewall evaluation of current head word tx_rd_data
    reg        fw_word_bad;
    reg        fw_next_synced;
    reg [4:0]  fw_next_last_reg;
    reg [4:0]  fw_next_cur_reg;
    reg [26:0] fw_next_rem;
    reg        fw_next_far_valid;
    reg [2:0]  fw_next_bt;
    reg [9:0]  fw_next_col;
    reg [6:0]  fw_next_minor;
    reg [6:0]  fw_next_wif;
    reg [9:0]  act_col_max;
    reg [7:0]  act_max_minor;

    always @(*) begin
        fw_word_bad       = 1'b0;
        fw_next_synced    = pkt_synced;
        fw_next_last_reg  = pkt_last_reg;
        fw_next_cur_reg   = pkt_cur_reg;
        fw_next_rem       = pkt_rem;
        fw_next_far_valid = far_valid_seen;
        fw_next_bt        = cur_far_bt;
        fw_next_col       = cur_far_col;
        fw_next_minor     = cur_far_minor;
        fw_next_wif       = fdri_word_in_frame;
        act_col_max       = (cur_far_bt == 3'd1) ? ALLOWED_BT1_COL_MAX[9:0] : ALLOWED_COL_MAX[9:0];
        act_max_minor     = (cur_far_bt == 3'd1) ? BT1_FRAMES_PER_COL[7:0]  : BT0_MAX_MINOR[7:0];

        if (pkt_rem != 27'd0) begin
            fw_next_rem = pkt_rem - 27'd1;
            if (pkt_cur_reg == REG_CMD) begin
                if (is_forbidden_cmd(tx_rd_data)) begin
                    fw_word_bad = 1'b1;
                end else if (tx_rd_data == CMD_DESYNC) begin
                    fw_next_synced = 1'b0;
                end else if (tx_rd_data == CMD_RCRC) begin
                    fw_next_far_valid = 1'b0;
                    fw_next_bt        = 3'd0;
                    fw_next_wif       = 7'd0;
                end
            end else if (pkt_cur_reg == REG_FAR) begin
                if (!is_far_allowed(tx_rd_data)) begin
                    fw_word_bad = 1'b1;
                end else begin
                    fw_next_far_valid = 1'b1;
                    fw_next_bt        = tx_rd_data[25:23];
                    fw_next_col       = tx_rd_data[16:7];
                    fw_next_minor     = tx_rd_data[6:0];
                    fw_next_wif       = 7'd0;
                end
            end else if (pkt_cur_reg == REG_FDRI) begin
                if (!far_valid_seen) begin
                    fw_word_bad = 1'b1;
                end else if (cur_far_col <= act_col_max) begin
                    // Valid in-window column write (BT=0 or enabled BT=1)
                    if (fdri_word_in_frame == (WORDS_PER_FRAME - 1)) begin
                        fw_next_wif = 7'd0;
                        if ({1'b0, cur_far_minor} == (act_max_minor - 8'd1)) begin
                            fw_next_minor = 7'd0;
                            fw_next_col   = cur_far_col + 10'd1;
                        end else begin
                            fw_next_minor = cur_far_minor + 7'd1;
                        end
                    end else begin
                        fw_next_wif = fdri_word_in_frame + 7'd1;
                    end
                end else if ((cur_far_col == (act_col_max + 10'd1)) &&
                             (cur_far_minor < FLUSH_FRAMES[6:0]) &&
                             (tx_rd_data == 32'd0)) begin
                    // Virtual flush zone: <= FLUSH_FRAMES (default 1) all-zero pipeline-flush frame past act_col_max
                    if (fdri_word_in_frame == (WORDS_PER_FRAME - 1)) begin
                        fw_next_wif   = 7'd0;
                        fw_next_minor = cur_far_minor + 7'd1;
                    end else begin
                        fw_next_wif = fdri_word_in_frame + 7'd1;
                    end
                end else begin
                    fw_word_bad = 1'b1;
                end
            end else if (is_forbidden_reg(pkt_cur_reg)) begin
                fw_word_bad = 1'b1;
            end
        end else if (!pkt_synced) begin
            if (tx_rd_data == WORD_SYNC) begin
                fw_next_synced = 1'b1;
            end
        end else if (tx_rd_data == WORD_NOOP) begin
            // Allowed NOOP
        end else if (tx_rd_data[31:29] == 3'b001) begin
            // Type-1 packet header
            fw_next_last_reg = tx_rd_data[17:13];
            if (tx_rd_data[28:27] == 2'b10) begin
                if (is_forbidden_reg(tx_rd_data[17:13])) begin
                    fw_word_bad = 1'b1;
                end else if (tx_rd_data[10:0] != 11'd0) begin
                    fw_next_cur_reg = tx_rd_data[17:13];
                    fw_next_rem     = {16'd0, tx_rd_data[10:0]};
                end
            end
            // Note: OP_RD (2'b01) has no TX payload words; do not arm pkt_rem.
        end else if (tx_rd_data[31:29] == 3'b010) begin
            // Type-2 packet header (inherits pkt_last_reg)
            if (tx_rd_data[28:27] == 2'b10) begin
                if (is_forbidden_reg(pkt_last_reg)) begin
                    fw_word_bad = 1'b1;
                end else if (tx_rd_data[26:0] != 27'd0) begin
                    fw_next_cur_reg = pkt_last_reg;
                    fw_next_rem     = tx_rd_data[26:0];
                end
            end
        end else begin
            // Unknown packet header while synced
            fw_word_bad = 1'b1;
        end
    end

    wire dpr_busy_icap = (state != ST_IDLE) && (state != ST_MB_TURN1) &&
                         (state != ST_MB_TURN2) && (state != ST_MB_STREAM);

    // TX FIFO read strobe (FWFT combinational pop)
    always @(*) begin
        tx_rd_en = 1'b0;
        if (state == ST_WR_STREAM && !tx_empty && !tx_clr_pulse_icap) begin
            tx_rd_en = 1'b1;
        end
    end

    always @(posedge icap_clk) begin
        if (!icap_rst_n) begin
            tx_clr_s1 <= 1'b0; tx_clr_s2 <= 1'b0; tx_clr_s3 <= 1'b0;
            rx_clr_s1 <= 1'b0; rx_clr_s2 <= 1'b0; rx_clr_s3 <= 1'b0;
            rd_req_s1 <= 1'b0; rd_req_s2 <= 1'b0; rd_req_s3 <= 1'b0;
            fw_en_s1  <= 1'b1; fw_en_s2  <= 1'b1;

            state                  <= ST_IDLE;
            mb_idx                 <= 4'd0;
            busy                   <= 1'b0;
            done                   <= 1'b0;
            dbg_last_word          <= 32'd0;
            dbg_icap_en            <= 1'b0;
            icap_din               <= 32'hFFFF_FFFF;
            icap_csib              <= 1'b1;
            icap_rdwrb             <= 1'b1;
            rd_pending             <= 1'b0;
            rd_cnt_rem             <= 8'd0;
            rd_sample_pipe         <= 1'b0;
            rx_wr_en               <= 1'b0;
            rx_wr_data             <= 32'd0;
            last_rd_word_icap      <= 32'd0;
            fw_blocked_sticky_icap <= 1'b0;
            pkt_synced             <= 1'b0;
            pkt_last_reg           <= 5'd0;
            pkt_cur_reg            <= 5'd0;
            pkt_rem                <= 27'd0;
            far_valid_seen         <= 1'b0;
            cur_far_bt             <= 3'd0;
            cur_far_col            <= 10'd0;
            cur_far_minor          <= 7'd0;
            fdri_word_in_frame     <= 7'd0;
        end else begin
            tx_clr_s1 <= tx_clr_tog_sys; tx_clr_s2 <= tx_clr_s1; tx_clr_s3 <= tx_clr_s2;
            rx_clr_s1 <= rx_clr_tog_sys; rx_clr_s2 <= rx_clr_s1; rx_clr_s3 <= rx_clr_s2;
            rd_req_s1 <= rd_req_tog_sys; rd_req_s2 <= rd_req_s1; rd_req_s3 <= rd_req_s2;
            fw_en_s1  <= i_fw_en;        fw_en_s2  <= fw_en_s1;

            done        <= 1'b0;
            dbg_icap_en <= 1'b0;
            rx_wr_en    <= 1'b0;

            if (rd_req_pulse_icap) begin
                rd_pending <= 1'b1;
                rd_cnt_rem <= rd_cnt_lat_sys;
            end

            if (tx_clr_pulse_icap) begin
                fw_blocked_sticky_icap <= 1'b0;
                pkt_synced             <= 1'b0;
                pkt_last_reg           <= 5'd0;
                pkt_cur_reg            <= 5'd0;
                pkt_rem                <= 27'd0;
                far_valid_seen         <= 1'b0;
                cur_far_bt             <= 3'd0;
                cur_far_col            <= 10'd0;
                cur_far_minor          <= 7'd0;
                fdri_word_in_frame     <= 7'd0;
            end

            // Sample pipe lags ICAPE2 rising-edge (CSIB=0 && RDWRB=1) by 1 cycle to match registered O
            rd_sample_pipe <= (!icap_csib && icap_rdwrb);

            if (rd_sample_pipe) begin
                last_rd_word_icap <= bitrev_bytes(icap_dout);
                if (!rx_full && !rx_clr_pulse_icap) begin
                    rx_wr_en   <= 1'b1;
                    rx_wr_data <= bitrev_bytes(icap_dout);
                end
            end

            case (state)
                ST_IDLE: begin
                    icap_csib      <= 1'b1;
                    icap_rdwrb     <= 1'b1;
                    if (start && armed && !busy) begin
                        // Legacy MultiBoot path (unaffected by DPR firewall)
                        mb_seq[0]  <= bitrev_bytes(32'hFFFF_FFFF); // Dummy
                        mb_seq[1]  <= bitrev_bytes(32'hAA99_5566); // Sync
                        mb_seq[2]  <= bitrev_bytes(32'h2000_0000); // NOOP
                        mb_seq[3]  <= bitrev_bytes(32'h3002_0001); // Write WBSTAR
                        mb_seq[4]  <= bitrev_bytes({3'b000, bootaddr[28:0]});
                        mb_seq[5]  <= bitrev_bytes(32'h3000_8001); // Write CMD
                        mb_seq[6]  <= bitrev_bytes(32'h0000_000F); // IPROG
                        mb_seq[7]  <= bitrev_bytes(32'h2000_0000); // NOOP
                        mb_seq[8]  <= bitrev_bytes(32'h2000_0000); // NOOP
                        mb_seq[9]  <= bitrev_bytes(32'h2000_0000); // NOOP
                        mb_seq[10] <= bitrev_bytes(32'h2000_0000); // NOOP
                        mb_idx     <= 4'd0;
                        busy       <= 1'b1;
                        state      <= ST_MB_TURN1;
                    end else if (!tx_empty) begin
                        state <= ST_WR_TURN1;
                    end else if (rd_pending) begin
                        rd_pending <= 1'b0;
                        state      <= ST_RD_TURN1;
                    end
                end

                ST_WR_TURN1: begin
                    icap_csib  <= 1'b1;
                    icap_rdwrb <= 1'b0;
                    state      <= ST_WR_TURN2;
                end

                ST_WR_TURN2: begin
                    icap_csib  <= 1'b1;
                    icap_rdwrb <= 1'b0;
                    state      <= ST_WR_STREAM;
                end

                ST_WR_STREAM: begin
                    icap_rdwrb <= 1'b0;
                    if (tx_clr_pulse_icap) begin
                        icap_csib <= 1'b1;
                        state     <= ST_IDLE;
                    end else if (tx_empty) begin
                        icap_csib <= 1'b1;
                        if (rd_pending) begin
                            rd_pending <= 1'b0;
                            state      <= ST_RD_TURN1;
                        end else if (start && armed && !busy) begin
                            state <= ST_IDLE;
                        end
                    end else if (fw_blocked_sticky_icap || (fw_en_s2 && fw_word_bad)) begin
                        icap_csib              <= 1'b1;
                        fw_blocked_sticky_icap <= 1'b1;
                    end else begin
                        icap_csib          <= 1'b0;
                        icap_din           <= bitrev_bytes(tx_rd_data);
                        dbg_last_word      <= bitrev_bytes(tx_rd_data);
                        dbg_icap_en        <= 1'b1;
                        pkt_synced         <= fw_next_synced;
                        pkt_last_reg       <= fw_next_last_reg;
                        pkt_cur_reg        <= fw_next_cur_reg;
                        pkt_rem            <= fw_next_rem;
                        far_valid_seen     <= fw_next_far_valid;
                        cur_far_bt         <= fw_next_bt;
                        cur_far_col        <= fw_next_col;
                        cur_far_minor      <= fw_next_minor;
                        fdri_word_in_frame <= fw_next_wif;
                    end
                end

                ST_RD_TURN1: begin
                    icap_csib      <= 1'b1;
                    icap_rdwrb     <= 1'b1;
                    state          <= ST_RD_TURN2;
                end

                ST_RD_TURN2: begin
                    icap_csib      <= 1'b1;
                    icap_rdwrb     <= 1'b1;
                    state          <= ST_RD_ACTIVE;
                end

                ST_RD_ACTIVE: begin
                    icap_rdwrb     <= 1'b1;
                    icap_csib      <= 1'b0;
                    if (rd_cnt_rem <= 8'd1) begin
                        rd_cnt_rem <= 8'd0;
                        state      <= ST_RD_POST1;
                    end else begin
                        rd_cnt_rem <= rd_cnt_rem - 8'd1;
                    end
                end

                ST_RD_POST1: begin
                    icap_csib      <= 1'b1;
                    icap_rdwrb     <= 1'b1;
                    state          <= ST_RD_POST2;
                end

                ST_RD_POST2: begin
                    icap_csib      <= 1'b1;
                    icap_rdwrb     <= 1'b1;
                    state          <= ST_IDLE;
                end

                ST_MB_TURN1: begin
                    icap_csib  <= 1'b1;
                    icap_rdwrb <= 1'b0;
                    state      <= ST_MB_TURN2;
                end

                ST_MB_TURN2: begin
                    icap_csib  <= 1'b1;
                    icap_rdwrb <= 1'b0;
                    state      <= ST_MB_STREAM;
                end

                ST_MB_STREAM: begin
                    icap_din      <= mb_seq[mb_idx];
                    icap_csib     <= 1'b0;
                    icap_rdwrb    <= 1'b0;
                    dbg_last_word <= mb_seq[mb_idx];
                    dbg_icap_en   <= 1'b1;
                    if (mb_idx == 4'd10) begin
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        mb_idx <= mb_idx + 4'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Status CDC: icap_clk -> sys_clk
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg        dpr_busy_s1, dpr_busy_s2;
    (* ASYNC_REG = "TRUE" *) reg        fw_blk_s1,   fw_blk_s2;
    (* ASYNC_REG = "TRUE" *) reg [31:0] last_rd_s1,  last_rd_s2;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            dpr_busy_s1 <= 1'b0; dpr_busy_s2 <= 1'b0;
            fw_blk_s1   <= 1'b0; fw_blk_s2   <= 1'b0;
            last_rd_s1  <= 32'd0; last_rd_s2 <= 32'd0;
        end else begin
            dpr_busy_s1 <= dpr_busy_icap || rd_pending;
            dpr_busy_s2 <= dpr_busy_s1;
            fw_blk_s1   <= fw_blocked_sticky_icap;
            fw_blk_s2   <= fw_blk_s1;
            last_rd_s1  <= last_rd_word_icap;
            last_rd_s2  <= last_rd_s1;
        end
    end

    assign o_dpr_busy          = dpr_busy_s2 || (o_tx_count != {(TX_DEPTH_LOG2+1){1'b0}});
    assign o_fw_blocked_sticky = fw_blk_s2;
    assign o_last_rd_word      = last_rd_s2;
endmodule

`default_nettype wire
