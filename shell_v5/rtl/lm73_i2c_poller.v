`default_nettype none
`timescale 1ns / 1ps

// Compact ~100 kHz open-drain I2C auto-scanner & continuous temperature poller
// for the onboard TI LM73 digital PCB temperature sensor (SCL=N24, SDA=N25, ALERT=P25).
module lm73_i2c_poller #(
    parameter integer QTR_DIV = 333  // 133.333 MHz / (4 * 333) ~= 100.1 kHz SCL
) (
    input  wire        clk,
    input  wire        rst_n,
    inout  wire        lm73_scl,
    inout  wire        lm73_sda,
    input  wire        lm73_alert,

    output reg         o_ack_ok,
    output reg  [6:0]  o_found_addr,
    output reg  [15:0] o_chip_id,
    output reg  [15:0] o_temp_raw,
    output reg         o_alert_pin
);
    reg scl_oe_n = 1'b1; // 1 = Hi-Z (pulled high), 0 = drive low
    reg sda_oe_n = 1'b1;
    wire scl_in, sda_in, alert_in;

    IOBUF u_scl_iobuf (.I(1'b0), .T(scl_oe_n), .O(scl_in), .IO(lm73_scl));
    IOBUF u_sda_iobuf (.I(1'b0), .T(sda_oe_n), .O(sda_in), .IO(lm73_sda));
    IBUF  u_alrt_ibuf (.I(lm73_alert), .O(alert_in));

    // Synchronize SDA and ALERT inputs
    reg sda_s1 = 1'b1, sda_s2 = 1'b1;
    reg alrt_s1 = 1'b1, alrt_s2 = 1'b1;
    always @(posedge clk) begin
        sda_s1  <= sda_in;
        sda_s2  <= sda_s1;
        alrt_s1 <= alert_in;
        alrt_s2 <= alrt_s1;
        o_alert_pin <= alrt_s2;
    end

    // Quarter-bit I2C clock generator
    reg [9:0] qtr_cnt = 10'd0;
    wire qtr_tick = (qtr_cnt == QTR_DIV - 1);
    always @(posedge clk) begin
        if (!rst_n)
            qtr_cnt <= 10'd0;
        else if (qtr_tick)
            qtr_cnt <= 10'd0;
        else
            qtr_cnt <= qtr_cnt + 10'd1;
    end

    // Low-level I2C primitive engine
    localparam [2:0] OP_IDLE  = 3'd0;
    localparam [2:0] OP_START = 3'd1;
    localparam [2:0] OP_TX    = 3'd2;
    localparam [2:0] OP_RX    = 3'd3;
    localparam [2:0] OP_STOP  = 3'd4;

    reg [2:0] op_q = OP_IDLE;
    reg [1:0] ph_q = 2'd0;
    reg [3:0] bit_q = 4'd0;
    reg [7:0] sh_q = 8'd0;
    reg       rx_send_ack_q = 1'b0;
    reg       op_ack_ok_q = 1'b0;
    reg       op_done_q = 1'b0;

    // High-level LM73 transaction FSM
    localparam [4:0] HL_WAIT_BOOT   = 5'd0;
    localparam [4:0] HL_PTR_START   = 5'd1;
    localparam [4:0] HL_PTR_ADDR    = 5'd2;
    localparam [4:0] HL_PTR_REG     = 5'd3;
    localparam [4:0] HL_PTR_STOP    = 5'd4;
    localparam [4:0] HL_RD_START    = 5'd5;
    localparam [4:0] HL_RD_ADDR     = 5'd6;
    localparam [4:0] HL_RD_HI       = 5'd7;
    localparam [4:0] HL_RD_LO       = 5'd8;
    localparam [4:0] HL_RD_STOP     = 5'd9;
    localparam [4:0] HL_POLL_DELAY  = 5'd10;

    reg [4:0]  hl_q = HL_WAIT_BOOT;
    reg [2:0]  scan_idx_q = 3'd0;
    reg        mode_id_q = 1'b1; // 1 = read chip ID (ptr 0x07), 0 = read temp (ptr 0x00)
    reg [7:0]  rx_hi_q = 8'd0;
    reg [23:0] delay_cnt_q = 24'd0;

    reg [6:0] cur_addr;
    always @* begin
        case (scan_idx_q)
            3'd0: cur_addr = 7'h48; // LM73-0 ADDR=Float
            3'd1: cur_addr = 7'h49; // LM73-0 ADDR=GND
            3'd2: cur_addr = 7'h4A; // LM73-0 ADDR=VDD
            3'd3: cur_addr = 7'h4C; // LM73-1 ADDR=Float
            3'd4: cur_addr = 7'h4D; // LM73-1 ADDR=GND
            default: cur_addr = 7'h4E; // LM73-1 ADDR=VDD
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            scl_oe_n      <= 1'b1;
            sda_oe_n      <= 1'b1;
            op_q          <= OP_IDLE;
            ph_q          <= 2'd0;
            bit_q         <= 4'd0;
            sh_q          <= 8'd0;
            rx_send_ack_q <= 1'b0;
            op_ack_ok_q   <= 1'b0;
            op_done_q     <= 1'b0;
            hl_q          <= HL_WAIT_BOOT;
            scan_idx_q    <= 3'd0;
            mode_id_q     <= 1'b1;
            rx_hi_q       <= 8'd0;
            delay_cnt_q   <= 24'd0;
            o_ack_ok      <= 1'b0;
            o_found_addr  <= 7'd0;
            o_chip_id     <= 16'd0;
            o_temp_raw    <= 16'd0;
        end else begin
            op_done_q <= 1'b0;

            // Low-level I2C bit engine stepped on qtr_tick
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
                                sda_oe_n <= (bit_q < 4'd8) ? sh_q[7] : 1'b1; // release SDA for ACK bit 8
                                ph_q     <= 2'd1;
                            end
                            2'd1: begin
                                scl_oe_n <= 1'b1;
                                ph_q     <= 2'd2;
                            end
                            2'd2: begin
                                if (bit_q == 4'd8) op_ack_ok_q <= ~sda_s2; // ACK is low
                                ph_q <= 2'd3;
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
                                if (bit_q < 4'd8) sh_q <= {sh_q[6:0], sda_s2};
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

            // High-level scanner & temperature poller FSM
            case (hl_q)
                HL_WAIT_BOOT: begin
                    delay_cnt_q <= delay_cnt_q + 24'd1;
                    if (delay_cnt_q == 24'd1_000_000) begin // ~7.5 ms settle after reset
                        delay_cnt_q <= 24'd0;
                        op_q <= OP_START;
                        ph_q <= 2'd0;
                        hl_q <= HL_PTR_START;
                    end
                end

                HL_PTR_START: if (op_done_q) begin
                    sh_q  <= {cur_addr, 1'b0}; // Write
                    bit_q <= 4'd0;
                    ph_q  <= 2'd0;
                    op_q  <= OP_TX;
                    hl_q  <= HL_PTR_ADDR;
                end

                HL_PTR_ADDR: if (op_done_q) begin
                    if (op_ack_ok_q) begin
                        o_ack_ok     <= 1'b1;
                        o_found_addr <= cur_addr;
                        sh_q         <= mode_id_q ? 8'h07 : 8'h00; // 0x07=ID, 0x00=Temp
                        bit_q        <= 4'd0;
                        ph_q         <= 2'd0;
                        op_q         <= OP_TX;
                        hl_q         <= HL_PTR_REG;
                    end else begin
                        // NACK: stop and try next candidate LM73 address
                        op_q <= OP_STOP;
                        ph_q <= 2'd0;
                        hl_q <= HL_RD_STOP;
                    end
                end

                HL_PTR_REG: if (op_done_q) begin
                    op_q <= OP_STOP;
                    ph_q <= 2'd0;
                    hl_q <= HL_PTR_STOP;
                end

                HL_PTR_STOP: if (op_done_q) begin
                    op_q <= OP_START;
                    ph_q <= 2'd0;
                    hl_q <= HL_RD_START;
                end

                HL_RD_START: if (op_done_q) begin
                    sh_q  <= {cur_addr, 1'b1}; // Read
                    bit_q <= 4'd0;
                    ph_q  <= 2'd0;
                    op_q  <= OP_TX;
                    hl_q  <= HL_RD_ADDR;
                end

                HL_RD_ADDR: if (op_done_q) begin
                    if (op_ack_ok_q) begin
                        rx_send_ack_q <= 1'b1; // ACK after MSB
                        bit_q         <= 4'd0;
                        ph_q          <= 2'd0;
                        op_q          <= OP_RX;
                        hl_q          <= HL_RD_HI;
                    end else begin
                        op_q <= OP_STOP;
                        ph_q <= 2'd0;
                        hl_q <= HL_RD_STOP;
                    end
                end

                HL_RD_HI: if (op_done_q) begin
                    rx_hi_q       <= sh_q;
                    rx_send_ack_q <= 1'b0; // NACK after LSB
                    bit_q         <= 4'd0;
                    ph_q          <= 2'd0;
                    op_q          <= OP_RX;
                    hl_q          <= HL_RD_LO;
                end

                HL_RD_LO: if (op_done_q) begin
                    if (mode_id_q) begin
                        o_chip_id <= {rx_hi_q, sh_q};
                        mode_id_q <= 1'b0; // switch to temperature register polling
                    end else begin
                        o_temp_raw <= {rx_hi_q, sh_q};
                    end
                    op_q <= OP_STOP;
                    ph_q <= 2'd0;
                    hl_q <= HL_RD_STOP;
                end

                HL_RD_STOP: if (op_done_q) begin
                    if (!o_ack_ok) begin
                        scan_idx_q <= (scan_idx_q == 3'd5) ? 3'd0 : (scan_idx_q + 3'd1);
                    end
                    delay_cnt_q <= 24'd0;
                    hl_q        <= HL_POLL_DELAY;
                end

                HL_POLL_DELAY: begin
                    delay_cnt_q <= delay_cnt_q + 24'd1;
                    // Poll every ~100 ms once locked, or quickly (~1 ms) while scanning addresses
                    if ((!o_ack_ok && delay_cnt_q == 24'd133_333) ||
                        ( o_ack_ok && delay_cnt_q == 24'd13_333_333)) begin
                        delay_cnt_q <= 24'd0;
                        op_q        <= OP_START;
                        ph_q        <= 2'd0;
                        hl_q        <= HL_PTR_START;
                    end
                end

                default: hl_q <= HL_WAIT_BOOT;
            endcase
        end
    end
endmodule

`default_nettype wire
