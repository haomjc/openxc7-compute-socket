`default_nettype none
`timescale 1ns / 1ps

// Motherboard-Safe Multi-Master Arbitrated SMBus 2.0 / I2C Controller + Passive Bus Sniffer
// for YPCB-00338-1P1 PCIe Edge SMBus pins (R26 = SCL, R27 = SDA, HR Bank 15 LVCMOS18).
// - Strictly open-drain IOBUFs (never drives logic high; defaults 100% Hi-Z at boot).
// - Always-on 30 ns glitch filter + passive START/address sniffer.
// - Host-triggered ~100 kHz Master with bus-free t_BUF guard, clock-stretch timeout, and arb-loss abort.
module pcie_smbus_controller #(
    parameter integer QTR_DIV = 333 // 133.333 MHz / (4 * 333) ~= 100.1 kHz SCL
) (
    input  wire        clk,
    input  wire        rst_n,
    inout  wire        pcie_smb_scl,
    inout  wire        pcie_smb_sda,

    input  wire        i_cmd_stb,
    input  wire [31:0] i_cmd_word, // [1:0]=type(1=QProbeR,2=RegRd,3=RegWr), [2]=word16, [14:8]=addr, [23:16]=reg, [31:24]=tx

    output reg         o_busy,
    output reg         o_done_sticky,
    output reg         o_ack_ok,
    output wire        o_bus_free,
    output wire        o_scl_pin,
    output wire        o_sda_pin,
    output reg         o_err_arb_lost,
    output reg         o_err_timeout,
    output reg  [7:0]  o_last_sniff,
    output reg  [15:0] o_start_cnt,
    output reg  [15:0] o_rdata16
);
    localparam integer BUS_FREE_CYC = (QTR_DIV < 32) ? (4 * QTR_DIV) : 667;   // ~5.0 us t_BUF
    localparam integer WAIT_FREE_TO = (QTR_DIV < 32) ? (64 * QTR_DIV) : (512 * QTR_DIV);
    localparam integer STRETCH_TO   = (QTR_DIV < 32) ? (64 * QTR_DIV) : (1024 * QTR_DIV);

    // Strictly open-drain IOBUFs: I=0, T=1 -> Hi-Z, T=0 -> drive 0
    reg  scl_oe_n = 1'b1;
    reg  sda_oe_n = 1'b1;
    wire scl_raw, sda_raw;

    IOBUF u_smb_scl_iobuf (.I(1'b0), .T(scl_oe_n), .O(scl_raw), .IO(pcie_smb_scl));
    IOBUF u_smb_sda_iobuf (.I(1'b0), .T(sda_oe_n), .O(sda_raw), .IO(pcie_smb_sda));

    // 2-FF CDC sync + 4-sample (~30 ns) digital glitch filter per SMBus 2.0
    (* ASYNC_REG = "TRUE" *) reg scl_s1 = 1'b1, scl_s2 = 1'b1;
    (* ASYNC_REG = "TRUE" *) reg sda_s1 = 1'b1, sda_s2 = 1'b1;
    reg [3:0] scl_sh = 4'hF, sda_sh = 4'hF;
    reg       scl_filt = 1'b1, sda_filt = 1'b1;
    reg       scl_prev = 1'b1, sda_prev = 1'b1;

    assign o_scl_pin = scl_filt;
    assign o_sda_pin = sda_filt;

    reg [10:0] bus_free_cnt_q = 11'd0;
    assign o_bus_free = (bus_free_cnt_q >= BUS_FREE_CYC[10:0]);

    wire start_det = scl_filt && scl_prev && sda_prev && !sda_filt;
    wire stop_det  = scl_filt && scl_prev && !sda_prev && sda_filt;
    wire scl_rise  = !scl_prev && scl_filt;

    reg       sniff_act_q = 1'b0;
    reg [3:0] sniff_bit_q = 4'd0;
    reg [7:0] sniff_sh_q  = 8'd0;

    // Low-level SMBus bit engine
    localparam [2:0] OP_IDLE   = 3'd0;
    localparam [2:0] OP_START  = 3'd1;
    localparam [2:0] OP_RSTART = 3'd2;
    localparam [2:0] OP_TX     = 3'd3;
    localparam [2:0] OP_RX     = 3'd4;
    localparam [2:0] OP_STOP   = 3'd5;

    // High-level command FSM
    localparam [3:0] HL_IDLE      = 4'd0;
    localparam [3:0] HL_WAIT_FREE = 4'd1;
    localparam [3:0] HL_START     = 4'd2;
    localparam [3:0] HL_ADDR1     = 4'd3;
    localparam [3:0] HL_REG_PTR   = 4'd4;
    localparam [3:0] HL_TX_DATA   = 4'd5;
    localparam [3:0] HL_RSTART    = 4'd6;
    localparam [3:0] HL_ADDR_RD   = 4'd7;
    localparam [3:0] HL_RX_HI     = 4'd8;
    localparam [3:0] HL_RX_LO     = 4'd9;
    localparam [3:0] HL_STOP      = 4'd10;

    reg [2:0]  op_q;
    reg [1:0]  ph_q;
    reg [3:0]  bit_q;
    reg [7:0]  sh_q;
    reg        rx_send_ack_q;
    reg        op_ack_ok_q;
    reg        op_done_q;

    reg [3:0]  hl_q;
    reg [1:0]  cmd_type_q;
    reg        cmd_word16_q;
    reg [6:0]  cmd_addr_q;
    reg [7:0]  cmd_reg_q;
    reg [7:0]  cmd_tx_q;
    reg        cmd_ack_acc_q;

    reg [9:0]  qtr_cnt_q;
    reg [19:0] to_cnt_q;

    wire stretch_hold = (op_q == OP_TX || op_q == OP_RX) && (ph_q == 2'd1 || ph_q == 2'd2) && scl_oe_n && !scl_filt;
    wire qtr_tick     = (qtr_cnt_q == (QTR_DIV - 1)) && !stretch_hold;

    always @(posedge clk) begin
        if (!rst_n) begin
            scl_oe_n       <= 1'b1;
            sda_oe_n       <= 1'b1;
            scl_s1         <= 1'b1;
            scl_s2         <= 1'b1;
            sda_s1         <= 1'b1;
            sda_s2         <= 1'b1;
            scl_sh         <= 4'hF;
            sda_sh         <= 4'hF;
            scl_filt       <= 1'b1;
            sda_filt       <= 1'b1;
            scl_prev       <= 1'b1;
            sda_prev       <= 1'b1;
            bus_free_cnt_q <= 11'd0;
            sniff_act_q    <= 1'b0;
            sniff_bit_q    <= 4'd0;
            sniff_sh_q     <= 8'd0;
            o_last_sniff   <= 8'd0;
            o_start_cnt    <= 16'd0;
            o_busy         <= 1'b0;
            o_done_sticky  <= 1'b0;
            o_ack_ok       <= 1'b0;
            o_err_arb_lost <= 1'b0;
            o_err_timeout  <= 1'b0;
            o_rdata16      <= 16'd0;
            op_q           <= OP_IDLE;
            ph_q           <= 2'd0;
            bit_q          <= 4'd0;
            sh_q           <= 8'd0;
            rx_send_ack_q  <= 1'b0;
            op_ack_ok_q    <= 1'b0;
            op_done_q      <= 1'b0;
            hl_q           <= HL_IDLE;
            cmd_type_q     <= 2'd0;
            cmd_word16_q   <= 1'b0;
            cmd_addr_q     <= 7'd0;
            cmd_reg_q      <= 8'd0;
            cmd_tx_q       <= 8'd0;
            cmd_ack_acc_q  <= 1'b0;
            qtr_cnt_q      <= 10'd0;
            to_cnt_q       <= 20'd0;
        end else begin
            // Input sync + 4-sample glitch filter
            scl_s1   <= scl_raw;
            scl_s2   <= scl_s1;
            sda_s1   <= sda_raw;
            sda_s2   <= sda_s1;
            scl_sh   <= {scl_sh[2:0], scl_s2};
            sda_sh   <= {sda_sh[2:0], sda_s2};
            scl_prev <= scl_filt;
            sda_prev <= sda_filt;
            if (&scl_sh)       scl_filt <= 1'b1;
            else if (~|scl_sh) scl_filt <= 1'b0;
            if (&sda_sh)       sda_filt <= 1'b1;
            else if (~|sda_sh) sda_filt <= 1'b0;

            // Bus-free t_BUF detector
            if (scl_filt && sda_filt) begin
                if (bus_free_cnt_q < BUS_FREE_CYC[10:0])
                    bus_free_cnt_q <= bus_free_cnt_q + 11'd1;
            end else begin
                bus_free_cnt_q <= 11'd0;
            end

            // Always-on passive START / 8-bit address+RW sniffer
            if (start_det) begin
                o_start_cnt <= o_start_cnt + 16'd1;
                sniff_act_q <= 1'b1;
                sniff_bit_q <= 4'd0;
                sniff_sh_q  <= 8'd0;
            end else if (stop_det) begin
                sniff_act_q <= 1'b0;
            end else if (sniff_act_q && scl_rise) begin
                sniff_sh_q  <= {sniff_sh_q[6:0], sda_filt};
                sniff_bit_q <= sniff_bit_q + 4'd1;
                if (sniff_bit_q == 4'd7) begin
                    o_last_sniff <= {sniff_sh_q[6:0], sda_filt};
                    sniff_act_q  <= 1'b0;
                end
            end

            // Quarter-bit clock divider (pauses cleanly on clock-stretching)
            if (op_q == OP_IDLE) begin
                qtr_cnt_q <= 10'd0;
            end else if (!stretch_hold) begin
                if (qtr_cnt_q == (QTR_DIV - 1))
                    qtr_cnt_q <= 10'd0;
                else
                    qtr_cnt_q <= qtr_cnt_q + 10'd1;
            end

            op_done_q <= 1'b0;

            // Watchdog for clock-stretching timeout
            if (stretch_hold) begin
                if (to_cnt_q >= STRETCH_TO[19:0]) begin
                    scl_oe_n      <= 1'b1;
                    sda_oe_n      <= 1'b1;
                    op_q          <= OP_IDLE;
                    hl_q          <= HL_IDLE;
                    o_busy        <= 1'b0;
                    o_done_sticky <= 1'b1;
                    o_ack_ok      <= 1'b0;
                    o_err_timeout <= 1'b1;
                    to_cnt_q      <= 20'd0;
                end else begin
                    to_cnt_q <= to_cnt_q + 20'd1;
                end
            end else if (hl_q != HL_WAIT_FREE) begin
                to_cnt_q <= 20'd0;
            end

            // Low-level bit engine
            if (op_q != OP_IDLE && qtr_tick) begin
                case (op_q)
                    OP_START: begin
                        case (ph_q)
                            2'd0: begin sda_oe_n <= 1'b1; scl_oe_n <= 1'b1; ph_q <= 2'd1; end
                            2'd1: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b1; ph_q <= 2'd2; end
                            2'd2: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b0; ph_q <= 2'd3; end
                            2'd3: begin op_q <= OP_IDLE; op_done_q <= 1'b1; ph_q <= 2'd0; end
                        endcase
                    end

                    OP_RSTART: begin
                        case (ph_q)
                            2'd0: begin sda_oe_n <= 1'b1; scl_oe_n <= 1'b0; ph_q <= 2'd1; end
                            2'd1: begin sda_oe_n <= 1'b1; scl_oe_n <= 1'b1; ph_q <= 2'd2; end
                            2'd2: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b1; ph_q <= 2'd3; end
                            2'd3: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b0; op_q <= OP_IDLE; op_done_q <= 1'b1; ph_q <= 2'd0; end
                        endcase
                    end

                    OP_STOP: begin
                        case (ph_q)
                            2'd0: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b0; ph_q <= 2'd1; end
                            2'd1: begin sda_oe_n <= 1'b0; scl_oe_n <= 1'b1; ph_q <= 2'd2; end
                            2'd2: begin sda_oe_n <= 1'b1; scl_oe_n <= 1'b1; ph_q <= 2'd3; end
                            2'd3: begin op_q <= OP_IDLE; op_done_q <= 1'b1; ph_q <= 2'd0; end
                        endcase
                    end

                    OP_TX: begin
                        case (ph_q)
                            2'd0: begin
                                scl_oe_n <= 1'b0;
                                sda_oe_n <= (bit_q < 4'd8) ? sh_q[7] : 1'b1;
                                ph_q     <= 2'd1;
                            end
                            2'd1: begin
                                scl_oe_n <= 1'b1;
                                ph_q     <= 2'd2;
                            end
                            2'd2: begin
                                if (bit_q < 4'd8 && sda_oe_n && !sda_filt) begin
                                    // Multi-master arbitration lost: immediately release bus to Hi-Z!
                                    scl_oe_n       <= 1'b1;
                                    sda_oe_n       <= 1'b1;
                                    op_q           <= OP_IDLE;
                                    hl_q           <= HL_IDLE;
                                    o_busy         <= 1'b0;
                                    o_done_sticky  <= 1'b1;
                                    o_ack_ok       <= 1'b0;
                                    o_err_arb_lost <= 1'b1;
                                    ph_q           <= 2'd0;
                                end else begin
                                    if (bit_q == 4'd8) op_ack_ok_q <= ~sda_filt;
                                    ph_q <= 2'd3;
                                end
                            end
                            2'd3: begin
                                scl_oe_n <= 1'b0;
                                ph_q     <= 2'd0;
                                if (bit_q == 4'd8) begin
                                    op_q      <= OP_IDLE;
                                    op_done_q <= 1'b1;
                                end else begin
                                    sh_q  <= {sh_q[6:0], 1'b0};
                                    bit_q <= bit_q + 4'd1;
                                end
                            end
                        endcase
                    end

                    OP_RX: begin
                        case (ph_q)
                            2'd0: begin
                                scl_oe_n <= 1'b0;
                                sda_oe_n <= (bit_q < 4'd8) ? 1'b1 : (rx_send_ack_q ? 1'b0 : 1'b1);
                                ph_q     <= 2'd1;
                            end
                            2'd1: begin
                                scl_oe_n <= 1'b1;
                                ph_q     <= 2'd2;
                            end
                            2'd2: begin
                                if (bit_q < 4'd8) sh_q <= {sh_q[6:0], sda_filt};
                                ph_q <= 2'd3;
                            end
                            2'd3: begin
                                scl_oe_n <= 1'b0;
                                ph_q     <= 2'd0;
                                if (bit_q == 4'd8) begin
                                    op_q      <= OP_IDLE;
                                    op_done_q <= 1'b1;
                                end else begin
                                    bit_q <= bit_q + 4'd1;
                                end
                            end
                        endcase
                    end

                    default: op_q <= OP_IDLE;
                endcase
            end

            // High-level host-commanded SMBus master FSM
            case (hl_q)
                HL_IDLE: begin
                    scl_oe_n <= 1'b1;
                    sda_oe_n <= 1'b1;
                    if (i_cmd_stb && (i_cmd_word[1:0] != 2'd0)) begin
                        cmd_type_q     <= i_cmd_word[1:0];
                        cmd_word16_q   <= i_cmd_word[2];
                        cmd_addr_q     <= i_cmd_word[14:8];
                        cmd_reg_q      <= i_cmd_word[23:16];
                        cmd_tx_q       <= i_cmd_word[31:24];
                        cmd_ack_acc_q  <= 1'b1;
                        o_busy         <= 1'b1;
                        o_done_sticky  <= 1'b0;
                        o_ack_ok       <= 1'b0;
                        o_err_arb_lost <= 1'b0;
                        o_err_timeout  <= 1'b0;
                        o_rdata16      <= 16'd0;
                        to_cnt_q       <= 20'd0;
                        hl_q           <= HL_WAIT_FREE;
                    end
                end

                HL_WAIT_FREE: begin
                    if (o_bus_free) begin
                        to_cnt_q <= 20'd0;
                        op_q     <= OP_START;
                        ph_q     <= 2'd0;
                        hl_q     <= HL_START;
                    end else if (to_cnt_q >= WAIT_FREE_TO[19:0]) begin
                        hl_q          <= HL_IDLE;
                        o_busy        <= 1'b0;
                        o_done_sticky <= 1'b1;
                        o_err_timeout <= 1'b1;
                    end else begin
                        to_cnt_q <= to_cnt_q + 20'd1;
                    end
                end

                HL_START: if (op_done_q) begin
                    // Quick-Probe (cmd_type=1) sends Read (R/W=1); RegRd/RegWr send Write (R/W=0)
                    sh_q  <= {cmd_addr_q, (cmd_type_q == 2'd1)};
                    bit_q <= 4'd0;
                    ph_q  <= 2'd0;
                    op_q  <= OP_TX;
                    hl_q  <= HL_ADDR1;
                end

                HL_ADDR1: if (op_done_q) begin
                    if (!op_ack_ok_q) begin
                        cmd_ack_acc_q <= 1'b0;
                        op_q          <= OP_STOP;
                        ph_q          <= 2'd0;
                        hl_q          <= HL_STOP;
                    end else if (cmd_type_q == 2'd1) begin
                        // Read-only Quick Probe ACKed -> read 1 byte with NACK then STOP
                        rx_send_ack_q <= 1'b0;
                        sh_q          <= 8'd0;
                        bit_q         <= 4'd0;
                        ph_q          <= 2'd0;
                        op_q          <= OP_RX;
                        hl_q          <= HL_RX_LO;
                    end else begin
                        // RegRd or RegWr -> send register pointer
                        sh_q  <= cmd_reg_q;
                        bit_q <= 4'd0;
                        ph_q  <= 2'd0;
                        op_q  <= OP_TX;
                        hl_q  <= HL_REG_PTR;
                    end
                end

                HL_REG_PTR: if (op_done_q) begin
                    if (!op_ack_ok_q) begin
                        cmd_ack_acc_q <= 1'b0;
                        op_q          <= OP_STOP;
                        ph_q          <= 2'd0;
                        hl_q          <= HL_STOP;
                    end else if (cmd_type_q == 2'd3) begin
                        sh_q  <= cmd_tx_q;
                        bit_q <= 4'd0;
                        ph_q  <= 2'd0;
                        op_q  <= OP_TX;
                        hl_q  <= HL_TX_DATA;
                    end else begin
                        op_q <= OP_RSTART;
                        ph_q <= 2'd0;
                        hl_q <= HL_RSTART;
                    end
                end

                HL_TX_DATA: if (op_done_q) begin
                    if (!op_ack_ok_q) cmd_ack_acc_q <= 1'b0;
                    op_q <= OP_STOP;
                    ph_q <= 2'd0;
                    hl_q <= HL_STOP;
                end

                HL_RSTART: if (op_done_q) begin
                    sh_q  <= {cmd_addr_q, 1'b1};
                    bit_q <= 4'd0;
                    ph_q  <= 2'd0;
                    op_q  <= OP_TX;
                    hl_q  <= HL_ADDR_RD;
                end

                HL_ADDR_RD: if (op_done_q) begin
                    if (!op_ack_ok_q) begin
                        cmd_ack_acc_q <= 1'b0;
                        op_q          <= OP_STOP;
                        ph_q          <= 2'd0;
                        hl_q          <= HL_STOP;
                    end else if (cmd_word16_q) begin
                        rx_send_ack_q <= 1'b1; // ACK first byte, then read second byte
                        sh_q          <= 8'd0;
                        bit_q         <= 4'd0;
                        ph_q          <= 2'd0;
                        op_q          <= OP_RX;
                        hl_q          <= HL_RX_HI;
                    end else begin
                        rx_send_ack_q <= 1'b0; // NACK single byte
                        sh_q          <= 8'd0;
                        bit_q         <= 4'd0;
                        ph_q          <= 2'd0;
                        op_q          <= OP_RX;
                        hl_q          <= HL_RX_LO;
                    end
                end

                HL_RX_HI: if (op_done_q) begin
                    o_rdata16[15:8] <= sh_q;
                    rx_send_ack_q   <= 1'b0; // NACK final byte
                    sh_q            <= 8'd0;
                    bit_q           <= 4'd0;
                    ph_q            <= 2'd0;
                    op_q            <= OP_RX;
                    hl_q            <= HL_RX_LO;
                end

                HL_RX_LO: if (op_done_q) begin
                    o_rdata16[7:0] <= sh_q;
                    op_q           <= OP_STOP;
                    ph_q           <= 2'd0;
                    hl_q           <= HL_STOP;
                end

                HL_STOP: if (op_done_q) begin
                    o_ack_ok      <= cmd_ack_acc_q;
                    o_busy        <= 1'b0;
                    o_done_sticky <= 1'b1;
                    hl_q          <= HL_IDLE;
                end

                default: hl_q <= HL_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
