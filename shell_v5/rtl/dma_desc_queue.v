`default_nettype none
`timescale 1ns / 1ps

// 32-Entry Pure-FF Hardware DMA Descriptor Queue + Optional MSI Interrupt CDC
// License: MIT
//
// Features:
//   - 100% backward compatible with legacy single-shot 0x340..0x354 DMA launches.
//   - Pure-FF circular queue (zero RAM32M, zero SRL) in controller_clk (sys_clk).
//   - Stages up to 32 descriptors (DDR3 H2C/C2H and AXIS-256 stream bypass mixed)
//     and dispatches them back-to-back with zero host BAR0 round-trips between ops.
//   - Optional MSI toggle CDC (sys_clk -> 250 MHz pcie_user_clk) strictly silent
//     at reset (irq_en = 0) and gated by cfg_interrupt_msienable.
module pcie_msi_cdc (
    input  wire       sys_clk,
    input  wire       sys_rst_n,
    input  wire       i_irq_pulse,
    input  wire [7:0] i_irq_vector,
    output reg  [7:0] o_msi_sent_cnt,

    input  wire       pcie_user_clk,
    input  wire       pcie_user_rst_n,
    input  wire       i_cfg_interrupt_msienable,
    input  wire       i_cfg_interrupt_rdy,
    output reg        o_cfg_interrupt,
    output reg  [7:0] o_cfg_interrupt_di,
    output wire       o_msi_en_sync
);
    reg       req_tog_q = 1'b0;
    reg [7:0] vec_lat_q = 8'd0;

    (* ASYNC_REG = "TRUE" *) reg ack_s1 = 1'b0, ack_s2 = 1'b0;
    reg ack_prev_q = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg msien_s1 = 1'b0, msien_s2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg req_s1 = 1'b0, req_s2 = 1'b0;
    reg ack_tog_q = 1'b0;

    assign o_msi_en_sync = msien_s2;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            req_tog_q      <= 1'b0;
            vec_lat_q      <= 8'd0;
            ack_s1         <= 1'b0;
            ack_s2         <= 1'b0;
            ack_prev_q     <= 1'b0;
            msien_s1       <= 1'b0;
            msien_s2       <= 1'b0;
            o_msi_sent_cnt <= 8'd0;
        end else begin
            ack_s1     <= ack_tog_q;
            ack_s2     <= ack_s1;
            ack_prev_q <= ack_s2;
            msien_s1   <= i_cfg_interrupt_msienable;
            msien_s2   <= msien_s1;
            if (i_irq_pulse && msien_s2 && (req_tog_q == ack_s2)) begin
                vec_lat_q <= i_irq_vector;
                req_tog_q <= ~req_tog_q;
            end
            if (ack_s2 != ack_prev_q) begin
                o_msi_sent_cnt <= o_msi_sent_cnt + 8'd1;
            end
        end
    end

    always @(posedge pcie_user_clk) begin
        if (!pcie_user_rst_n) begin
            req_s1             <= 1'b0;
            req_s2             <= 1'b0;
            ack_tog_q          <= 1'b0;
            o_cfg_interrupt    <= 1'b0;
            o_cfg_interrupt_di <= 8'd0;
        end else begin
            req_s1 <= req_tog_q;
            req_s2 <= req_s1;
            if (!o_cfg_interrupt) begin
                if (req_s2 != ack_tog_q) begin
                    if (i_cfg_interrupt_msienable) begin
                        o_cfg_interrupt    <= 1'b1;
                        o_cfg_interrupt_di <= vec_lat_q;
                    end else begin
                        ack_tog_q <= req_s2;
                    end
                end
            end else if (i_cfg_interrupt_rdy) begin
                o_cfg_interrupt <= 1'b0;
                ack_tog_q       <= req_s2;
            end
        end
    end
endmodule

module dma_desc_queue #(
    parameter integer DEPTH = 32,
    parameter integer PTR_W = 5
) (
    input  wire        sys_clk,
    input  wire        sys_rst_n,

    // Legacy single-shot command interface from joint_soc_csr (0x340..0x354)
    input  wire        i_leg_start,
    input  wire        i_leg_dir,
    input  wire        i_leg_loopback,
    input  wire [1:0]  i_leg_ch_sel,
    input  wire        i_leg_split_cpld,
    input  wire        i_leg_wire_only,
    input  wire        i_leg_stream_bypass,
    input  wire [31:0] i_leg_host_addr_lo,
    input  wire [31:0] i_leg_host_addr_hi,
    input  wire [24:0] i_leg_ddr_addr,
    input  wire [23:0] i_leg_len_bytes,

    // Queue CSR interface from joint_soc_csr (0x368..0x37C)
    input  wire        i_q_push_stb,
    input  wire [6:0]  i_q_push_flags,      // {stream_bypass, wire_only, split_cpld, ch_sel[1:0], loopback, dir}
    input  wire        i_q_ctrl_we,
    input  wire [31:0] i_q_ctrl_wdata,
    input  wire        i_q_irq_we,
    input  wire [31:0] i_q_irq_wdata,

    output wire [31:0] o_q_status_word,     // 0x36C
    output wire [31:0] o_q_ctrl_word,       // 0x370
    output reg  [31:0] o_q_completed,       // 0x374
    output reg  [31:0] o_q_total_cycles,    // 0x378
    output wire [31:0] o_q_irq_word,        // 0x37C

    // Status back to joint_soc_csr (0x344)
    output wire        o_csr_busy,

    // Downstream command interface to pcie_7s_bm_dma_128
    output reg         o_dma_cmd_start,
    output reg         o_dma_cmd_dir,
    output reg         o_dma_cmd_loopback,
    output reg  [1:0]  o_dma_cmd_ch_sel,
    output reg         o_dma_cmd_split_cpld,
    output reg         o_dma_cmd_wire_only,
    output reg         o_dma_cmd_stream_bypass,
    output reg  [31:0] o_dma_host_addr_lo,
    output reg  [31:0] o_dma_host_addr_hi,
    output reg  [24:0] o_dma_ddr_addr,
    output reg  [23:0] o_dma_len_bytes,
    input  wire        i_dma_busy,
    input  wire        i_dma_done_sticky,
    input  wire        i_dma_err_bme_off,
    input  wire        i_dma_err_cpl,
    input  wire [31:0] i_dma_cycles,

    // Optional PCIe MSI interface (250 MHz user_clk_out domain)
    input  wire        pcie_user_clk,
    input  wire        pcie_user_rst_n,
    input  wire        i_cfg_interrupt_msienable,
    input  wire        i_cfg_interrupt_rdy,
    output wire        o_cfg_interrupt,
    output wire [7:0]  o_cfg_interrupt_di
);
    localparam [1:0] ST_IDLE        = 2'd0;
    localparam [1:0] ST_LAUNCH      = 2'd1;
    localparam [1:0] ST_WAIT_ACCEPT = 2'd2;
    localparam [1:0] ST_WAIT_DONE   = 2'd3;

    // Explicit pure-FF storage (no RAM32M / SRL inference)
    reg [6:0]  q_flags [0:DEPTH-1];
    reg [31:0] q_hlo   [0:DEPTH-1];
    reg [31:0] q_hhi   [0:DEPTH-1];
    reg [24:0] q_ddr   [0:DEPTH-1];
    reg [23:0] q_len   [0:DEPTH-1];

    reg [PTR_W-1:0] head_q = {PTR_W{1'b0}};
    reg [PTR_W-1:0] tail_q = {PTR_W{1'b0}};
    reg [PTR_W:0]   cnt_q  = {(PTR_W+1){1'b0}};

    reg [1:0] state_q           = ST_IDLE;
    reg       active_from_q     = 1'b0;
    reg       run_en_q          = 1'b1;
    reg       stop_on_err_q     = 1'b1;
    reg       overflow_sticky_q = 1'b0;
    reg       err_halt_sticky_q = 1'b0;

    reg       irq_en_q       = 1'b0;
    reg       irq_on_drain_q = 1'b1;
    reg       irq_on_each_q  = 1'b0;
    reg       irq_on_err_q   = 1'b1;
    reg [7:0] msi_vec_q      = 8'd0;
    reg       irq_pending_q  = 1'b0;
    reg       irq_pulse_q    = 1'b0;

    wire [7:0] msi_sent_cnt_w;
    wire       msi_en_sync_w;

    pcie_msi_cdc u_msi_cdc (
        .sys_clk                   (sys_clk),
        .sys_rst_n                 (sys_rst_n),
        .i_irq_pulse               (irq_pulse_q),
        .i_irq_vector              (msi_vec_q),
        .o_msi_sent_cnt            (msi_sent_cnt_w),
        .pcie_user_clk             (pcie_user_clk),
        .pcie_user_rst_n           (pcie_user_rst_n),
        .i_cfg_interrupt_msienable (i_cfg_interrupt_msienable),
        .i_cfg_interrupt_rdy       (i_cfg_interrupt_rdy),
        .o_cfg_interrupt           (o_cfg_interrupt),
        .o_cfg_interrupt_di        (o_cfg_interrupt_di),
        .o_msi_en_sync             (msi_en_sync_w)
    );

    wire q_empty = (cnt_q == {(PTR_W+1){1'b0}});
    wire q_full  = (cnt_q == DEPTH[PTR_W:0]);
    wire q_busy  = (state_q != ST_IDLE) || i_dma_busy;

    wire [5:0] tail_ext = tail_q;
    wire [5:0] head_ext = head_q;
    wire [5:0] cnt_ext  = cnt_q;

    assign o_csr_busy = q_busy;
    assign o_q_status_word = {
        2'd0, tail_ext,
        2'd0, head_ext,
        2'd0, cnt_ext,
        2'd0, msi_en_sync_w, overflow_sticky_q, err_halt_sticky_q, q_full, q_empty, q_busy
    };
    assign o_q_ctrl_word = {28'd0, stop_on_err_q, 1'b0, 1'b0, run_en_q};
    assign o_q_irq_word  = {irq_pending_q, 7'd0, msi_sent_cnt_w, msi_vec_q, 4'd0, irq_on_err_q, irq_on_each_q, irq_on_drain_q, irq_en_q};

    wire do_abort = i_q_ctrl_we && i_q_ctrl_wdata[1];
    wire do_clr_c = i_q_ctrl_we && i_q_ctrl_wdata[2];

    reg do_push;
    reg do_pop;
    integer idx;

    always @(*) begin
        do_push = i_q_push_stb && !q_full && !do_abort;
        do_pop  = 1'b0;
        if (!do_abort && state_q == ST_IDLE && run_en_q && !err_halt_sticky_q && !q_empty && !i_dma_busy) begin
            do_pop = 1'b1;
        end
    end

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            for (idx = 0; idx < DEPTH; idx = idx + 1) begin
                q_flags[idx] <= 7'd0;
                q_hlo[idx]   <= 32'd0;
                q_hhi[idx]   <= 32'd0;
                q_ddr[idx]   <= 25'd0;
                q_len[idx]   <= 24'd0;
            end
            head_q                  <= {PTR_W{1'b0}};
            tail_q                  <= {PTR_W{1'b0}};
            cnt_q                   <= {(PTR_W+1){1'b0}};
            state_q                 <= ST_IDLE;
            active_from_q           <= 1'b0;
            run_en_q                <= 1'b1;
            stop_on_err_q           <= 1'b1;
            overflow_sticky_q       <= 1'b0;
            err_halt_sticky_q       <= 1'b0;
            o_q_completed           <= 32'd0;
            o_q_total_cycles        <= 32'd0;
            irq_en_q                <= 1'b0;
            irq_on_drain_q          <= 1'b1;
            irq_on_each_q           <= 1'b0;
            irq_on_err_q            <= 1'b1;
            msi_vec_q               <= 8'd0;
            irq_pending_q           <= 1'b0;
            irq_pulse_q             <= 1'b0;
            o_dma_cmd_start         <= 1'b0;
            o_dma_cmd_dir           <= 1'b0;
            o_dma_cmd_loopback      <= 1'b0;
            o_dma_cmd_ch_sel        <= 2'd0;
            o_dma_cmd_split_cpld    <= 1'b0;
            o_dma_cmd_wire_only     <= 1'b0;
            o_dma_cmd_stream_bypass <= 1'b0;
            o_dma_host_addr_lo      <= 32'd0;
            o_dma_host_addr_hi      <= 32'd0;
            o_dma_ddr_addr          <= 25'd0;
            o_dma_len_bytes         <= 24'd0;
        end else begin
            o_dma_cmd_start <= 1'b0;
            irq_pulse_q     <= 1'b0;

            if (i_q_ctrl_we) begin
                run_en_q      <= i_q_ctrl_wdata[0];
                stop_on_err_q <= i_q_ctrl_wdata[3];
                if (i_q_ctrl_wdata[1]) begin
                    head_q            <= {PTR_W{1'b0}};
                    tail_q            <= {PTR_W{1'b0}};
                    cnt_q             <= {(PTR_W+1){1'b0}};
                    overflow_sticky_q <= 1'b0;
                    err_halt_sticky_q <= 1'b0;
                    if (!i_dma_busy) begin
                        state_q       <= ST_IDLE;
                        active_from_q <= 1'b0;
                    end
                end
                if (i_q_ctrl_wdata[2]) begin
                    o_q_completed    <= 32'd0;
                    o_q_total_cycles <= 32'd0;
                end
            end

            if (i_q_irq_we) begin
                irq_en_q       <= i_q_irq_wdata[0];
                irq_on_drain_q <= i_q_irq_wdata[1];
                irq_on_each_q  <= i_q_irq_wdata[2];
                irq_on_err_q   <= i_q_irq_wdata[3];
                msi_vec_q      <= i_q_irq_wdata[15:8];
                if (i_q_irq_wdata[31]) begin
                    irq_pending_q <= 1'b0;
                end
            end

            if (i_q_push_stb && !do_abort) begin
                if (q_full) begin
                    overflow_sticky_q <= 1'b1;
                end else begin
                    q_flags[tail_q] <= i_q_push_flags;
                    q_hlo[tail_q]   <= i_leg_host_addr_lo;
                    q_hhi[tail_q]   <= i_leg_host_addr_hi;
                    q_ddr[tail_q]   <= i_leg_ddr_addr;
                    q_len[tail_q]   <= i_leg_len_bytes;
                    tail_q          <= (tail_q == (DEPTH[PTR_W-1:0] - 1'b1)) ? {PTR_W{1'b0}} : (tail_q + 1'b1);
                end
            end

            if (do_pop) begin
                head_q <= (head_q == (DEPTH[PTR_W-1:0] - 1'b1)) ? {PTR_W{1'b0}} : (head_q + 1'b1);
            end

            if (!do_abort) begin
                case ({do_push, do_pop})
                    2'b10: cnt_q <= cnt_q + 1'b1;
                    2'b01: cnt_q <= cnt_q - 1'b1;
                    default: ;
                endcase
            end

            case (state_q)
                ST_IDLE: begin
                    if (do_pop) begin
                        o_dma_cmd_start         <= 1'b1;
                        o_dma_cmd_dir           <= q_flags[head_q][0];
                        o_dma_cmd_loopback      <= q_flags[head_q][1];
                        o_dma_cmd_ch_sel        <= q_flags[head_q][3:2];
                        o_dma_cmd_split_cpld    <= q_flags[head_q][4];
                        o_dma_cmd_wire_only     <= q_flags[head_q][5];
                        o_dma_cmd_stream_bypass <= q_flags[head_q][6];
                        o_dma_host_addr_lo      <= q_hlo[head_q];
                        o_dma_host_addr_hi      <= q_hhi[head_q];
                        o_dma_ddr_addr          <= q_ddr[head_q];
                        o_dma_len_bytes         <= q_len[head_q];
                        active_from_q           <= 1'b1;
                        state_q                 <= ST_LAUNCH;
                    end else if (i_leg_start && q_empty && !i_dma_busy && !do_abort) begin
                        o_dma_cmd_start         <= 1'b1;
                        o_dma_cmd_dir           <= i_leg_dir;
                        o_dma_cmd_loopback      <= i_leg_loopback;
                        o_dma_cmd_ch_sel        <= i_leg_ch_sel;
                        o_dma_cmd_split_cpld    <= i_leg_split_cpld;
                        o_dma_cmd_wire_only     <= i_leg_wire_only;
                        o_dma_cmd_stream_bypass <= i_leg_stream_bypass;
                        o_dma_host_addr_lo      <= i_leg_host_addr_lo;
                        o_dma_host_addr_hi      <= i_leg_host_addr_hi;
                        o_dma_ddr_addr          <= i_leg_ddr_addr;
                        o_dma_len_bytes         <= i_leg_len_bytes;
                        active_from_q           <= 1'b0;
                        state_q                 <= ST_LAUNCH;
                    end
                end

                ST_LAUNCH: begin
                    // o_dma_cmd_start is high during this cycle; u_dma registers its response at this posedge.
                    state_q <= ST_WAIT_ACCEPT;
                end

                ST_WAIT_ACCEPT: begin
                    if (i_dma_busy) begin
                        state_q <= ST_WAIT_DONE;
                    end else if (i_dma_done_sticky) begin
                        // Immediate command rejection (e.g., BME off or stream_bypass without AXIS).
                        if (active_from_q) begin
                            if (stop_on_err_q)
                                err_halt_sticky_q <= 1'b1;
                            if (irq_on_err_q) begin
                                irq_pending_q <= 1'b1;
                                if (irq_en_q)
                                    irq_pulse_q <= 1'b1;
                            end
                        end
                        active_from_q <= 1'b0;
                        state_q       <= ST_IDLE;
                    end else begin
                        state_q <= ST_IDLE;
                    end
                end

                ST_WAIT_DONE: begin
                    if (!i_dma_busy) begin
                        if (active_from_q) begin
                            if (!do_clr_c) begin
                                o_q_completed    <= o_q_completed + 32'd1;
                                o_q_total_cycles <= o_q_total_cycles + i_dma_cycles;
                            end
                            if ((i_dma_err_bme_off || i_dma_err_cpl) && stop_on_err_q) begin
                                err_halt_sticky_q <= 1'b1;
                            end
                            if ((i_dma_err_bme_off || i_dma_err_cpl) && irq_on_err_q) begin
                                irq_pending_q <= 1'b1;
                                if (irq_en_q)
                                    irq_pulse_q <= 1'b1;
                            end else if (irq_on_each_q || (irq_on_drain_q && q_empty && !do_push)) begin
                                irq_pending_q <= 1'b1;
                                if (irq_en_q)
                                    irq_pulse_q <= 1'b1;
                            end
                        end
                        active_from_q <= 1'b0;
                        state_q       <= ST_IDLE;
                    end
                end
            endcase
        end
    end
endmodule

`default_nettype wire
