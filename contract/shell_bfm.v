`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Standalone Simulation Bus Functional Model (Layer A)
// Exercises real compute_socket_csr_cdc + dual compute_socket_mem_cdc + DUT compute_kernel_top
// under independent async clocks (sys_clk=133.333 MHz, comp_clk=200.0 MHz), asymmetric
// CH0/CH1 read latencies, and pseudo-random backpressure stalls.
module shell_bfm #(
    parameter integer ENABLE_CH0     = 1,
    parameter integer ENABLE_CH1     = 1,
    parameter integer ENABLE_AXIS    = 0,
    parameter integer MEM_DEPTH      = 4096,
    parameter integer CH0_RD_LAT     = 5,
    parameter integer CH1_RD_LAT     = 11,
    parameter integer STALL_PCT_CH0  = 25,
    parameter integer STALL_PCT_CH1  = 35,
    parameter integer CSR_TO_CYCLES  = 128
) ();
    `include "compute_socket_v1_defs.vh"

    reg sys_clk  = 1'b0;
    reg comp_clk = 1'b0;
    reg dma_clk  = 1'b0;
    always #3750 sys_clk  = ~sys_clk;  // 133.333 MHz (7.5 ns)
    always #2500 comp_clk = ~comp_clk; // 200.000 MHz (5.0 ns)
    always #4000 dma_clk  = ~dma_clk;  // 125.000 MHz (8.0 ns)

    reg sys_rst_n    = 1'b0;
    reg soft_rst     = 1'b0;
    reg clr_sticky   = 1'b0;

    // Shell-side CSR driver
    reg        sys_csr_req   = 1'b0;
    reg        sys_csr_we    = 1'b0;
    reg [10:0] sys_csr_addr  = 11'd0;
    reg [31:0] sys_csr_wdata = 32'd0;
    wire       sys_csr_ack;
    wire [31:0] sys_csr_rdata;
    wire       comp_clk_alive, comp_rst_active, csr_timeout_sticky;

    // Compute-side CSR wires
    wire        comp_rst_n;
    wire        k_csr_req, k_csr_we;
    wire [10:0] k_csr_addr;
    wire [31:0] k_csr_wdata;
    wire        k_csr_ack;
    wire [31:0] k_csr_rdata;

    // Compute-side Memory wires (CH0 & CH1)
    wire        m0_req_valid, m0_req_we, m0_req_ready, m0_wr_done, m0_rd_valid, m0_rd_ready;
    wire [24:0] m0_req_addr;
    wire [511:0] m0_req_wdata, m0_rd_data;

    wire        m1_req_valid, m1_req_we, m1_req_ready, m1_wr_done, m1_rd_valid, m1_rd_ready;
    wire [24:0] m1_req_addr;
    wire [511:0] m1_req_wdata, m1_rd_data;

    // Shell-side DDR3 wires
    wire        c0_sys_en, c0_sys_stb, c0_sys_we, c0_sys_quiescent;
    wire [24:0] c0_sys_addr;
    wire [511:0] c0_sys_wdata;
    reg         c0_sys_stall = 1'b0;
    reg         c0_sys_wr_done = 1'b0;
    reg         c0_sys_rd_valid = 1'b0;
    reg [511:0] c0_sys_rd_data = 512'd0;
    reg [7:0]   c0_sys_inflight = 8'd0;

    wire        c1_sys_en, c1_sys_stb, c1_sys_we, c1_sys_quiescent;
    wire [24:0] c1_sys_addr;
    wire [511:0] c1_sys_wdata;
    reg         c1_sys_stall = 1'b0;
    reg         c1_sys_wr_done = 1'b0;
    reg         c1_sys_rd_valid = 1'b0;
    reg [511:0] c1_sys_rd_data = 512'd0;
    reg [7:0]   c1_sys_inflight = 8'd0;

    wire mem_quiescent = c0_sys_quiescent && c1_sys_quiescent;

    compute_socket_csr_cdc #(
        .TIMEOUT_CYCLES (CSR_TO_CYCLES)
    ) u_csr_cdc (
        .sys_clk           (sys_clk),
        .sys_rst_n         (sys_rst_n),
        .i_soft_rst        (soft_rst),
        .i_clr_sticky      (clr_sticky),
        .i_mem_quiescent   (mem_quiescent),
        .i_sys_req         (sys_csr_req),
        .i_sys_we          (sys_csr_we),
        .i_sys_addr        (sys_csr_addr),
        .i_sys_wdata       (sys_csr_wdata),
        .o_sys_ack         (sys_csr_ack),
        .o_sys_rdata       (sys_csr_rdata),
        .o_comp_clk_alive  (comp_clk_alive),
        .o_comp_rst_active (comp_rst_active),
        .o_timeout_sticky  (csr_timeout_sticky),
        .comp_clk          (comp_clk),
        .o_comp_rst_n      (comp_rst_n),
        .o_comp_req        (k_csr_req),
        .o_comp_we         (k_csr_we),
        .o_comp_addr       (k_csr_addr),
        .o_comp_wdata      (k_csr_wdata),
        .i_comp_ack        (k_csr_ack),
        .i_comp_rdata      (k_csr_rdata)
    );

    compute_socket_mem_cdc #(.ENABLE(ENABLE_CH0)) u_c0_cdc (
        .sys_clk         (sys_clk),
        .sys_rst_n       (sys_rst_n),
        .comp_clk        (comp_clk),
        .comp_rst_n      (comp_rst_n),
        .i_drain_req     (soft_rst),
        .o_sys_quiescent (c0_sys_quiescent),
        .i_req_valid     (m0_req_valid),
        .i_req_we        (m0_req_we),
        .i_req_addr      (m0_req_addr),
        .i_req_wdata     (m0_req_wdata),
        .o_req_ready     (m0_req_ready),
        .o_wr_done       (m0_wr_done),
        .o_rd_valid      (m0_rd_valid),
        .o_rd_data       (m0_rd_data),
        .i_rd_ready      (m0_rd_ready),
        .o_sys_en        (c0_sys_en),
        .o_sys_stb       (c0_sys_stb),
        .o_sys_we        (c0_sys_we),
        .o_sys_addr      (c0_sys_addr),
        .o_sys_wdata     (c0_sys_wdata),
        .i_sys_stall     (c0_sys_stall),
        .i_sys_wr_done   (c0_sys_wr_done),
        .i_sys_rd_valid  (c0_sys_rd_valid),
        .i_sys_rd_data   (c0_sys_rd_data),
        .i_sys_inflight  (c0_sys_inflight)
    );

    compute_socket_mem_cdc #(.ENABLE(ENABLE_CH1)) u_c1_cdc (
        .sys_clk         (sys_clk),
        .sys_rst_n       (sys_rst_n),
        .comp_clk        (comp_clk),
        .comp_rst_n      (comp_rst_n),
        .i_drain_req     (soft_rst),
        .o_sys_quiescent (c1_sys_quiescent),
        .i_req_valid     (m1_req_valid),
        .i_req_we        (m1_req_we),
        .i_req_addr      (m1_req_addr),
        .i_req_wdata     (m1_req_wdata),
        .o_req_ready     (m1_req_ready),
        .o_wr_done       (m1_wr_done),
        .o_rd_valid      (m1_rd_valid),
        .o_rd_data       (m1_rd_data),
        .i_rd_ready      (m1_rd_ready),
        .o_sys_en        (c1_sys_en),
        .o_sys_stb       (c1_sys_stb),
        .o_sys_we        (c1_sys_we),
        .o_sys_addr      (c1_sys_addr),
        .o_sys_wdata     (c1_sys_wdata),
        .i_sys_stall     (c1_sys_stall),
        .i_sys_wr_done   (c1_sys_wr_done),
        .i_sys_rd_valid  (c1_sys_rd_valid),
        .i_sys_rd_data   (c1_sys_rd_data),
        .i_sys_inflight  (c1_sys_inflight)
    );

    // Plane 3 AXIS-256 DMA-side & kernel-side wires
    (* ASYNC_REG = "TRUE" *) reg dma_rst_s1 = 1'b0, dma_rst_s2 = 1'b0;
    always @(posedge dma_clk) begin
        dma_rst_s1 <= sys_rst_n;
        dma_rst_s2 <= dma_rst_s1;
    end

    reg          dma_h2c_tvalid = 1'b0;
    reg  [255:0] dma_h2c_tdata  = 256'd0;
    reg  [31:0]  dma_h2c_tkeep  = 32'd0;
    reg          dma_h2c_tlast  = 1'b0;
    wire         dma_h2c_tready;

    wire         dma_c2h_tvalid;
    wire [255:0] dma_c2h_tdata;
    wire [31:0]  dma_c2h_tkeep;
    wire         dma_c2h_tlast;
    reg          dma_c2h_tready = 1'b1;

    wire         k_s_axis_valid, k_s_axis_last, k_s_axis_ready;
    wire [255:0] k_s_axis_data;
    wire [31:0]  k_s_axis_keep;
    wire         k_m_axis_valid, k_m_axis_last, k_m_axis_ready;
    wire [255:0] k_m_axis_data;
    wire [31:0]  k_m_axis_keep;
    wire         axis_quiescent;

    compute_socket_axis_cdc #(.ENABLE(ENABLE_AXIS)) u_axis_cdc (
        .dma_clk          (dma_clk),
        .dma_rst_n        (dma_rst_s2),
        .comp_clk         (comp_clk),
        .comp_rst_n       (comp_rst_n),
        .i_drain_req      (soft_rst),
        .o_axis_quiescent (axis_quiescent),
        .i_dma_h2c_tvalid (dma_h2c_tvalid),
        .i_dma_h2c_tdata  (dma_h2c_tdata),
        .i_dma_h2c_tkeep  (dma_h2c_tkeep),
        .i_dma_h2c_tlast  (dma_h2c_tlast),
        .o_dma_h2c_tready (dma_h2c_tready),
        .o_dma_c2h_tvalid (dma_c2h_tvalid),
        .o_dma_c2h_tdata  (dma_c2h_tdata),
        .o_dma_c2h_tkeep  (dma_c2h_tkeep),
        .o_dma_c2h_tlast  (dma_c2h_tlast),
        .i_dma_c2h_tready (dma_c2h_tready),
        .o_k_s_axis_valid (k_s_axis_valid),
        .o_k_s_axis_data  (k_s_axis_data),
        .o_k_s_axis_keep  (k_s_axis_keep),
        .o_k_s_axis_last  (k_s_axis_last),
        .i_k_s_axis_ready (k_s_axis_ready),
        .i_k_m_axis_valid (k_m_axis_valid),
        .i_k_m_axis_data  (k_m_axis_data),
        .i_k_m_axis_keep  (k_m_axis_keep),
        .i_k_m_axis_last  (k_m_axis_last),
        .o_k_m_axis_ready (k_m_axis_ready)
    );

    // Canonical Compute Socket v1 Kernel DUT
    compute_kernel_top u_dut (
        .clk           (comp_clk),
        .rst_n         (comp_rst_n),
        .i_csr_req     (k_csr_req),
        .i_csr_we      (k_csr_we),
        .i_csr_addr    (k_csr_addr),
        .i_csr_wdata   (k_csr_wdata),
        .o_csr_ack     (k_csr_ack),
        .o_csr_rdata   (k_csr_rdata),
        .o_m0_req_valid (m0_req_valid),
        .o_m0_req_we    (m0_req_we),
        .o_m0_req_addr  (m0_req_addr),
        .o_m0_req_wdata (m0_req_wdata),
        .i_m0_req_ready (m0_req_ready),
        .i_m0_wr_done   (m0_wr_done),
        .i_m0_rd_valid  (m0_rd_valid),
        .i_m0_rd_data   (m0_rd_data),
        .o_m0_rd_ready  (m0_rd_ready),
        .o_m1_req_valid (m1_req_valid),
        .o_m1_req_we    (m1_req_we),
        .o_m1_req_addr  (m1_req_addr),
        .o_m1_req_wdata (m1_req_wdata),
        .i_m1_req_ready (m1_req_ready),
        .i_m1_wr_done   (m1_wr_done),
        .i_m1_rd_valid  (m1_rd_valid),
        .i_m1_rd_data   (m1_rd_data),
        .o_m1_rd_ready  (m1_rd_ready),
        .i_s_axis_valid (k_s_axis_valid),
        .i_s_axis_data  (k_s_axis_data),
        .i_s_axis_keep  (k_s_axis_keep),
        .i_s_axis_last  (k_s_axis_last),
        .o_s_axis_ready (k_s_axis_ready),
        .o_m_axis_valid (k_m_axis_valid),
        .o_m_axis_data  (k_m_axis_data),
        .o_m_axis_keep  (k_m_axis_keep),
        .o_m_axis_last  (k_m_axis_last),
        .i_m_axis_ready (k_m_axis_ready)
    );

    // Backing 512-bit DDR3 channel models with configurable asymmetric read latency + stalls
    reg [511:0] mem0 [0:MEM_DEPTH-1];
    reg [511:0] mem1 [0:MEM_DEPTH-1];
    reg [31:0]  lfsr0 = 32'hACE1_BEEF;
    reg [31:0]  lfsr1 = 32'h1234_5678;

    reg         c0_pipe_v [0:CH0_RD_LAT-1];
    reg         c0_pipe_we[0:CH0_RD_LAT-1];
    reg [511:0] c0_pipe_d [0:CH0_RD_LAT-1];

    reg         c1_pipe_v [0:CH1_RD_LAT-1];
    reg         c1_pipe_we[0:CH1_RD_LAT-1];
    reg [511:0] c1_pipe_d [0:CH1_RD_LAT-1];

    integer i0, i1;
    initial begin
        for (i0 = 0; i0 < MEM_DEPTH; i0 = i0 + 1) begin
            mem0[i0] = 512'd0;
            mem1[i0] = 512'd0;
        end
        for (i0 = 0; i0 < CH0_RD_LAT; i0 = i0 + 1) begin
            c0_pipe_v[i0] = 1'b0; c0_pipe_we[i0] = 1'b0; c0_pipe_d[i0] = 512'd0;
        end
        for (i1 = 0; i1 < CH1_RD_LAT; i1 = i1 + 1) begin
            c1_pipe_v[i1] = 1'b0; c1_pipe_we[i1] = 1'b0; c1_pipe_d[i1] = 512'd0;
        end
    end

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c0_sys_stall    <= 1'b0;
            c0_sys_wr_done  <= 1'b0;
            c0_sys_rd_valid <= 1'b0;
            c0_sys_inflight <= 8'd0;
            for (i0 = 0; i0 < CH0_RD_LAT; i0 = i0 + 1) begin
                c0_pipe_v[i0] <= 1'b0; c0_pipe_we[i0] <= 1'b0;
            end
        end else begin
            lfsr0 <= {lfsr0[30:0], lfsr0[31] ^ lfsr0[21] ^ lfsr0[1] ^ lfsr0[0]};
            c0_sys_stall <= ((lfsr0 % 100) < STALL_PCT_CH0);
            for (i0 = CH0_RD_LAT - 1; i0 > 0; i0 = i0 - 1) begin
                c0_pipe_v[i0]  <= c0_pipe_v[i0-1];
                c0_pipe_we[i0] <= c0_pipe_we[i0-1];
                c0_pipe_d[i0]  <= c0_pipe_d[i0-1];
            end
            c0_pipe_v[0] <= 1'b0;
            if (c0_sys_stb && !c0_sys_stall) begin
                c0_pipe_v[0]  <= 1'b1;
                c0_pipe_we[0] <= c0_sys_we;
                if (c0_sys_we) begin
                    mem0[c0_sys_addr % MEM_DEPTH] <= c0_sys_wdata;
                    c0_pipe_d[0] <= 512'd0;
                end else begin
                    c0_pipe_d[0] <= mem0[c0_sys_addr % MEM_DEPTH];
                end
            end
            c0_sys_wr_done  <= c0_pipe_v[CH0_RD_LAT-1] && c0_pipe_we[CH0_RD_LAT-1];
            c0_sys_rd_valid <= c0_pipe_v[CH0_RD_LAT-1] && !c0_pipe_we[CH0_RD_LAT-1];
            c0_sys_rd_data  <= c0_pipe_d[CH0_RD_LAT-1];
            case ({(c0_sys_stb && !c0_sys_stall), c0_pipe_v[CH0_RD_LAT-1]})
                2'b10: c0_sys_inflight <= c0_sys_inflight + 8'd1;
                2'b01: c0_sys_inflight <= c0_sys_inflight - 8'd1;
                default: ;
            endcase
        end
    end

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            c1_sys_stall    <= 1'b0;
            c1_sys_wr_done  <= 1'b0;
            c1_sys_rd_valid <= 1'b0;
            c1_sys_inflight <= 8'd0;
            for (i1 = 0; i1 < CH1_RD_LAT; i1 = i1 + 1) begin
                c1_pipe_v[i1] <= 1'b0; c1_pipe_we[i1] <= 1'b0;
            end
        end else begin
            lfsr1 <= {lfsr1[30:0], lfsr1[31] ^ lfsr1[21] ^ lfsr1[1] ^ lfsr1[0]};
            c1_sys_stall <= ((lfsr1 % 100) < STALL_PCT_CH1);
            for (i1 = CH1_RD_LAT - 1; i1 > 0; i1 = i1 - 1) begin
                c1_pipe_v[i1]  <= c1_pipe_v[i1-1];
                c1_pipe_we[i1] <= c1_pipe_we[i1-1];
                c1_pipe_d[i1]  <= c1_pipe_d[i1-1];
            end
            c1_pipe_v[0] <= 1'b0;
            if (c1_sys_stb && !c1_sys_stall) begin
                c1_pipe_v[0]  <= 1'b1;
                c1_pipe_we[0] <= c1_sys_we;
                if (c1_sys_we) begin
                    mem1[c1_sys_addr % MEM_DEPTH] <= c1_sys_wdata;
                    c1_pipe_d[0] <= 512'd0;
                end else begin
                    c1_pipe_d[0] <= mem1[c1_sys_addr % MEM_DEPTH];
                end
            end
            c1_sys_wr_done  <= c1_pipe_v[CH1_RD_LAT-1] && c1_pipe_we[CH1_RD_LAT-1];
            c1_sys_rd_valid <= c1_pipe_v[CH1_RD_LAT-1] && !c1_pipe_we[CH1_RD_LAT-1];
            c1_sys_rd_data  <= c1_pipe_d[CH1_RD_LAT-1];
            case ({(c1_sys_stb && !c1_sys_stall), c1_pipe_v[CH1_RD_LAT-1]})
                2'b10: c1_sys_inflight <= c1_sys_inflight + 8'd1;
                2'b01: c1_sys_inflight <= c1_sys_inflight - 8'd1;
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Public BFM Tasks
    // -------------------------------------------------------------------------
    task boot_reset;
        begin
            sys_rst_n  = 1'b0;
            soft_rst   = 1'b0;
            clr_sticky = 1'b0;
            repeat (12) @(posedge sys_clk);
            sys_rst_n  = 1'b1;
            repeat (24) @(posedge sys_clk);
        end
    endtask

    task sock_soft_reset;
        integer k;
        begin
            @(posedge sys_clk);
            soft_rst <= 1'b1;
            k = 0;
            while (!mem_quiescent && k < 500) begin
                @(posedge sys_clk);
                k = k + 1;
            end
            repeat (12) @(posedge sys_clk);
            clr_sticky <= 1'b1;
            @(posedge sys_clk);
            clr_sticky <= 1'b0;
            soft_rst   <= 1'b0;
            repeat (20) @(posedge sys_clk);
        end
    endtask

    task csr_write(input [10:0] addr, input [31:0] data);
        integer guard;
        begin
            @(posedge sys_clk);
            sys_csr_req   <= 1'b1;
            sys_csr_we    <= 1'b1;
            sys_csr_addr  <= addr;
            sys_csr_wdata <= data;
            @(posedge sys_clk);
            sys_csr_req   <= 1'b0;
            guard = 0;
            while (!sys_csr_ack && guard < (CSR_TO_CYCLES + 100)) begin
                @(posedge sys_clk);
                guard = guard + 1;
            end
            if (!sys_csr_ack) begin
                $display("FATAL: csr_write(0x%03h) never acked!", addr);
                $fatal(1);
            end
        end
    endtask

    task csr_read(input [10:0] addr, output [31:0] data);
        integer guard;
        begin
            @(posedge sys_clk);
            sys_csr_req   <= 1'b1;
            sys_csr_we    <= 1'b0;
            sys_csr_addr  <= addr;
            sys_csr_wdata <= 32'd0;
            @(posedge sys_clk);
            sys_csr_req   <= 1'b0;
            guard = 0;
            while (!sys_csr_ack && guard < (CSR_TO_CYCLES + 100)) begin
                @(posedge sys_clk);
                guard = guard + 1;
            end
            if (!sys_csr_ack) begin
                $display("FATAL: csr_read(0x%03h) never acked!", addr);
                $fatal(1);
            end
            data = sys_csr_rdata;
        end
    endtask

    task mem_write_512(input integer ch, input integer addr, input [511:0] data);
        begin
            if (ch == 0) mem0[addr % MEM_DEPTH] = data;
            else         mem1[addr % MEM_DEPTH] = data;
        end
    endtask

    task mem_read_512(input integer ch, input integer addr, output [511:0] data);
        begin
            if (ch == 0) data = mem0[addr % MEM_DEPTH];
            else         data = mem1[addr % MEM_DEPTH];
        end
    endtask

    task wait_kernel_done(input integer max_polls, output [31:0] status_out);
        integer p;
        begin
            status_out = 32'd0;
            for (p = 0; p < max_polls; p = p + 1) begin
                csr_read(SOCK_REG_STATUS, status_out);
                if (status_out[1] || status_out[2]) p = max_polls;
                else repeat (8) @(posedge sys_clk);
            end
        end
    endtask

    task axis_send_beat(input [255:0] data, input [31:0] keep, input last);
        integer guard;
        begin
            @(posedge dma_clk);
            dma_h2c_tvalid <= 1'b1;
            dma_h2c_tdata  <= data;
            dma_h2c_tkeep  <= keep;
            dma_h2c_tlast  <= last;
            guard = 0;
            @(posedge dma_clk);
            while (!dma_h2c_tready && guard < 2000) begin
                @(posedge dma_clk);
                guard = guard + 1;
            end
            if (!dma_h2c_tready) begin
                $display("FATAL: axis_send_beat timeout waiting for tready");
                $fatal(1);
            end
            dma_h2c_tvalid <= 1'b0;
            dma_h2c_tlast  <= 1'b0;
        end
    endtask

    task axis_recv_beat(output [255:0] data, output [31:0] keep, output last, input integer stall_cycles);
        integer guard;
        begin
            if (stall_cycles > 0) begin
                dma_c2h_tready <= 1'b0;
                repeat (stall_cycles) @(posedge dma_clk);
            end
            dma_c2h_tready <= 1'b1;
            guard = 0;
            @(posedge dma_clk);
            while (!dma_c2h_tvalid && guard < 4000) begin
                @(posedge dma_clk);
                guard = guard + 1;
            end
            if (!dma_c2h_tvalid) begin
                $display("FATAL: axis_recv_beat timeout waiting for tvalid");
                $fatal(1);
            end
            data = dma_c2h_tdata;
            keep = dma_c2h_tkeep;
            last = dma_c2h_tlast;
            dma_c2h_tready <= 1'b0;
        end
    endtask
endmodule

`default_nettype wire
