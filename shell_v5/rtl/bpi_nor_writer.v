`default_nettype none
`timescale 1ns / 1ps

// Micron MT28GU512AAA1EGC-0SIT (64 MiB BPI x16 NOR Flash) controller
// Timed for controller_clk = 133.333 MHz (7.5 ns period: tAVQV = 142.5 ns > 110 ns, tWLWH = 82.5 ns > 50 ns).
module bpi_nor_writer #(
    parameter integer A_W = 25,
    parameter [24:0]  UPDATE_WORD_BASE = 25'h0C00000, // byte 0x0180_0000 >> 1
    parameter integer USE_IOBUF = 1
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire [3:0]      cmd,
    input  wire            start,
    input  wire [A_W-1:0]  addr,
    input  wire [15:0]     wdata,
    input  wire            golden_unlock_ok,
    output reg  [15:0]     rdata,
    output reg  [15:0]     status_reg,
    output reg             busy,
    output reg             done,
    output reg             err,
    output reg  [A_W:1]    f_a,
    inout  wire [15:0]     f_dq,
    output reg             f_wen,
    output reg             f_oen,
    output reg             f_ce_n,
    output reg             f_adv
);
    localparam [3:0]
        OP_NOP       = 4'd0,
        OP_RDSTATUS  = 4'd1,
        OP_RDARRAY   = 4'd2,
        OP_RDID      = 4'd3,
        OP_CLRSTATUS = 4'd4,
        OP_UNLOCK    = 4'd5,
        OP_ERASE     = 4'd6,
        OP_PROGRAM   = 4'd7,
        OP_RAW_WR    = 4'd8;

    // Micron MT28GU512AAA (G18, 0x0089/0x887E) CFI commands
    localparam [15:0]
        CMD_RDARRAY   = 16'h00FF,
        CMD_RDSTATUS  = 16'h0070,
        CMD_CLRSTATUS = 16'h0050,
        CMD_RDID      = 16'h0090,
        CMD_PROGRAM   = 16'h0041,
        CMD_ERASE1    = 16'h0020,
        CMD_UNLOCK1   = 16'h0060,
        CMD_CONFIRM   = 16'h00D0;

    localparam [3:0]
        ST_IDLE     = 4'd0,
        ST_WR_SETUP = 4'd1,
        ST_WR_LOW   = 4'd2,
        ST_WR_REC   = 4'd3,
        ST_RD_WAIT  = 4'd4,
        ST_RD_REC   = 4'd5,
        ST_DISPATCH = 4'd6,
        ST_POLL_GAP = 4'd7;

    reg [3:0]     state;
    reg [3:0]     op_q;
    reg [2:0]     phase;
    reg [A_W-1:0] addr_q;
    reg [15:0]    wdata_q;
    reg [15:0]    dq_out;
    reg           dq_oe;
    reg [5:0]     bus_cnt;
    reg [27:0]    poll_timeout;
    reg           poll_timeout_zero_q;
    reg [7:0]     poll_gap;
    reg           pending_err;

    wire [15:0] dq_in;
    generate
        if (USE_IOBUF) begin : g_iobuf
            genvar gi;
            for (gi = 0; gi < 16; gi = gi + 1) begin : g_bit
                IOBUF u_dq_iobuf (
                    .I(dq_out[gi]),
                    .O(dq_in[gi]),
                    .T(!dq_oe),
                    .IO(f_dq[gi])
                );
            end
        end else begin : g_tristate
            assign f_dq = dq_oe ? dq_out : 16'hzzzz;
            assign dq_in = f_dq;
        end
    endgenerate

    wire is_mutating_op = (cmd == OP_UNLOCK) || (cmd == OP_ERASE) || (cmd == OP_PROGRAM) || (cmd == OP_RAW_WR);
    wire addr_protected = is_mutating_op && (addr < UPDATE_WORD_BASE) && !golden_unlock_ok;

    task start_wr;
        input [A_W-1:0] w_a;
        input [15:0]    w_d;
        begin
            f_a     <= w_a;
            dq_out  <= w_d;
            dq_oe   <= 1'b1;
            f_ce_n  <= 1'b0;
            f_adv   <= 1'b0;
            f_oen   <= 1'b1;
            f_wen   <= 1'b1;
            bus_cnt <= 6'd4; // 5 cycles = 37.5 ns setup
            state   <= ST_WR_SETUP;
        end
    endtask

    task start_rd;
        input [A_W-1:0] r_a;
        begin
            f_a     <= r_a;
            dq_oe   <= 1'b0;
            f_ce_n  <= 1'b0;
            f_adv   <= 1'b0;
            f_wen   <= 1'b1;
            f_oen   <= 1'b0;
            bus_cnt <= 6'd18; // 19 cycles = 142.5 ns > 110 ns tAVQV
            state   <= ST_RD_WAIT;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            op_q         <= OP_NOP;
            phase        <= 3'd0;
            addr_q       <= {A_W{1'b0}};
            wdata_q      <= 16'd0;
            rdata        <= 16'd0;
            status_reg   <= 16'd0;
            busy         <= 1'b0;
            done         <= 1'b0;
            err          <= 1'b0;
            pending_err  <= 1'b0;
            f_a          <= {A_W{1'b0}};
            dq_out       <= 16'd0;
            dq_oe        <= 1'b0;
            f_wen        <= 1'b1;
            f_oen        <= 1'b1;
            f_ce_n       <= 1'b1;
            f_adv        <= 1'b1;
            bus_cnt      <= 6'd0;
            poll_timeout        <= 28'd0;
            poll_timeout_zero_q <= 1'b1;
            poll_gap            <= 8'd0;
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    busy   <= 1'b0;
                    f_wen  <= 1'b1;
                    f_oen  <= 1'b1;
                    f_ce_n <= 1'b1;
                    f_adv  <= 1'b1;
                    dq_oe  <= 1'b0;
                    if (start && cmd != OP_NOP) begin
                        op_q        <= cmd;
                        addr_q      <= addr;
                        wdata_q     <= wdata;
                        phase       <= 3'd0;
                        pending_err <= 1'b0;
                        if (addr_protected) begin
                            err  <= 1'b1;
                            done <= 1'b1;
                            busy <= 1'b0;
                        end else begin
                            err  <= 1'b0;
                            busy <= 1'b1;
                            case (cmd)
                                OP_RDSTATUS:  start_wr(addr, CMD_RDSTATUS);
                                OP_RDARRAY:   start_wr(addr, CMD_RDARRAY);
                                OP_RDID:      start_wr(addr, CMD_RDID);
                                OP_CLRSTATUS: start_wr(addr, CMD_CLRSTATUS);
                                OP_UNLOCK:    start_wr(addr, CMD_UNLOCK1);
                                OP_RAW_WR:    start_wr(addr, wdata);
                                OP_ERASE: begin
                                    poll_timeout        <= 28'd200_000_000; // 1.5 s at 133.333 MHz
                                    poll_timeout_zero_q <= 1'b0;
                                    start_wr(addr, CMD_ERASE1);
                                end
                                OP_PROGRAM: begin
                                    poll_timeout        <= 28'd1_500_000;   // 11.25 ms at 133.333 MHz
                                    poll_timeout_zero_q <= 1'b0;
                                    start_wr(addr, CMD_PROGRAM);
                                end
                                default: begin
                                    busy <= 1'b0;
                                    err  <= 1'b1;
                                    done <= 1'b1;
                                end
                            endcase
                        end
                    end
                end

                ST_WR_SETUP: begin
                    if (bus_cnt == 6'd0) begin
                        f_wen   <= 1'b0;
                        bus_cnt <= 6'd10; // 11 cycles = 82.5 ns > 50 ns tWLWH
                        state   <= ST_WR_LOW;
                    end else begin
                        bus_cnt <= bus_cnt - 6'd1;
                    end
                end

                ST_WR_LOW: begin
                    if (bus_cnt == 6'd0) begin
                        f_wen   <= 1'b1;
                        bus_cnt <= 6'd4; // 5 cycles = 37.5 ns recovery
                        state   <= ST_WR_REC;
                    end else begin
                        bus_cnt <= bus_cnt - 6'd1;
                    end
                end

                ST_WR_REC: begin
                    if (bus_cnt == 6'd0) begin
                        dq_oe  <= 1'b0;
                        f_ce_n <= 1'b1;
                        f_adv  <= 1'b1;
                        state  <= ST_DISPATCH;
                    end else begin
                        bus_cnt <= bus_cnt - 6'd1;
                    end
                end

                ST_RD_WAIT: begin
                    if (bus_cnt == 6'd0) begin
                        rdata <= dq_in;
                        if (op_q == OP_RDSTATUS || ((op_q == OP_ERASE || op_q == OP_PROGRAM) && phase == 3'd3))
                            status_reg <= {8'h00, dq_in[7:0]};
                        f_oen   <= 1'b1;
                        f_ce_n  <= 1'b1;
                        f_adv   <= 1'b1;
                        bus_cnt <= 6'd4; // 5 cycles = 37.5 ns recovery
                        state   <= ST_RD_REC;
                    end else begin
                        bus_cnt <= bus_cnt - 6'd1;
                    end
                end

                ST_RD_REC: begin
                    if (bus_cnt == 6'd0) state <= ST_DISPATCH;
                    else bus_cnt <= bus_cnt - 6'd1;
                end

                ST_DISPATCH: begin
                    case (op_q)
                        OP_CLRSTATUS, OP_RAW_WR: begin
                            done  <= 1'b1;
                            busy  <= 1'b0;
                            state <= ST_IDLE;
                        end
                        OP_RDSTATUS: begin
                            if (phase == 3'd0) begin
                                phase <= 3'd1;
                                start_rd(addr_q);
                            end else if (phase == 3'd1) begin
                                phase <= 3'd2;
                                start_wr(addr_q, CMD_RDARRAY);
                            end else begin
                                done  <= 1'b1;
                                busy  <= 1'b0;
                                state <= ST_IDLE;
                            end
                        end
                        OP_RDARRAY: begin
                            if (phase == 3'd0) begin
                                phase <= 3'd1;
                                start_rd(addr_q);
                            end else begin
                                done  <= 1'b1;
                                busy  <= 1'b0;
                                state <= ST_IDLE;
                            end
                        end
                        OP_RDID: begin
                            if (phase == 3'd0) begin
                                phase <= 3'd1;
                                start_rd(addr_q);
                            end else if (phase == 3'd1) begin
                                phase <= 3'd2;
                                start_wr(addr_q, CMD_RDARRAY);
                            end else begin
                                done  <= 1'b1;
                                busy  <= 1'b0;
                                state <= ST_IDLE;
                            end
                        end
                        OP_UNLOCK: begin
                            if (phase == 3'd0) begin
                                phase <= 3'd1;
                                start_wr(addr_q, CMD_CONFIRM);
                            end else if (phase == 3'd1) begin
                                phase <= 3'd2;
                                start_wr(addr_q, CMD_RDARRAY);
                            end else begin
                                done  <= 1'b1;
                                busy  <= 1'b0;
                                state <= ST_IDLE;
                            end
                        end
                        OP_ERASE, OP_PROGRAM: begin
                            if (phase == 3'd0) begin
                                phase <= 3'd1;
                                start_wr(addr_q, (op_q == OP_ERASE) ? CMD_CONFIRM : wdata_q);
                            end else if (phase == 3'd1) begin
                                phase <= 3'd2;
                                start_wr(addr_q, CMD_RDSTATUS);
                            end else if (phase == 3'd2) begin
                                phase    <= 3'd3;
                                poll_gap <= 8'd16;
                                state    <= ST_POLL_GAP;
                            end else if (phase == 3'd3) begin
                                if (rdata[7]) begin
                                    if (rdata[5] || rdata[4] || rdata[3] || rdata[1])
                                        pending_err <= 1'b1;
                                    phase <= 3'd4;
                                    start_wr(addr_q, CMD_RDARRAY);
                                end else if (poll_timeout_zero_q) begin
                                    pending_err <= 1'b1;
                                    phase <= 3'd4;
                                    start_wr(addr_q, CMD_RDARRAY);
                                end else begin
                                    poll_gap <= 8'd64;
                                    state    <= ST_POLL_GAP;
                                end
                            end else begin
                                err   <= pending_err;
                                done  <= 1'b1;
                                busy  <= 1'b0;
                                state <= ST_IDLE;
                            end
                        end
                        default: begin
                            busy  <= 1'b0;
                            state <= ST_IDLE;
                        end
                    endcase
                end

                ST_POLL_GAP: begin
                    if (!poll_timeout_zero_q) begin
                        poll_timeout        <= poll_timeout - 28'd1;
                        poll_timeout_zero_q <= (poll_timeout == 28'd1);
                    end
                    if (poll_gap == 8'd0)
                        start_rd(addr_q);
                    else
                        poll_gap <= poll_gap - 8'd1;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
