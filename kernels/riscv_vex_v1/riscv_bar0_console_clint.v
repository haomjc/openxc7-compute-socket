`default_nettype none
`timescale 1ps / 1ps

// -----------------------------------------------------------------------------
// riscv_bar0_console_clint.v
// Dual-side BAR0 CSR + CPU Wishbone MMIO console (64x8 distributed LUTRAM
// TX/RX FIFOs, 0 BRAM, 0 DOA_REG=1), mailbox, bridge maintenance, and CLINT.
// -----------------------------------------------------------------------------
module riscv_bar0_console_clint (
    input  wire        clk,
    input  wire        rst_n,

    // Host BAR0 CSR side (comp_clk, 2 KiB window)
    input  wire        i_csr_req,
    input  wire        i_csr_we,
    input  wire [10:0] i_csr_addr,
    input  wire [31:0] i_csr_wdata,
    output reg         o_csr_ack,
    output reg  [31:0] o_csr_rdata,

    // CPU Wishbone MMIO slave side (byte_addr[31]==1, offset byte_addr[15:0])
    input  wire        i_mmio_cyc,
    input  wire        i_mmio_stb,
    input  wire        i_mmio_we,
    input  wire [15:0] i_mmio_byte_addr,
    input  wire [31:0] i_mmio_wdata,
    input  wire [3:0]  i_mmio_sel,
    output reg         o_mmio_ack,
    output reg  [31:0] o_mmio_dat_r,

    // CPU control & IRQs
    output reg         o_cpu_run,
    output reg  [31:0] o_boot_addr,
    output wire        o_timer_irq,
    output reg         o_sw_irq,

    // wb32_to_native512_rmw_bridge coherence hooks
    output reg         o_wb_flush_req,
    output reg         o_wb_inval_req,
    input  wire        i_wb_busy,
    input  wire        i_wb_dirty
);
    `include "compute_socket_v1_defs.vh"

    localparam [31:0] K_VENDOR_ID = 32'h4F50_454E; // "OPEN"
    localparam [31:0] K_KERNEL_ID = 32'h5256_3332; // "RV32"
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_SELFTEST;
    localparam [31:0] K_CLK_KHZ   = 32'd100_000;

    // Host BAR0 extended register offsets (0x040..0x05C)
    localparam [10:0] REG_BOOT_ADDR     = 11'h040;
    localparam [10:0] REG_UART_TX_POP   = 11'h044;
    localparam [10:0] REG_UART_RX_PUSH  = 11'h048;
    localparam [10:0] REG_UART_STATUS   = 11'h04C;
    localparam [10:0] REG_CPU_RESULT0   = 11'h050;
    localparam [10:0] REG_CPU_RESULT1   = 11'h054;
    localparam [10:0] REG_CLINT_MTIME_L = 11'h058;
    localparam [10:0] REG_CLINT_MTIME_H = 11'h05C;

    // CPU MMIO offsets (base 0x8000_0000)
    localparam [15:0] MMIO_UART_TXDATA  = 16'h0000;
    localparam [15:0] MMIO_UART_RXDATA  = 16'h0004;
    localparam [15:0] MMIO_UART_STATUS  = 16'h0008;
    localparam [15:0] MMIO_SYS_CTRL     = 16'h0010;
    localparam [15:0] MMIO_SYS_RESULT0  = 16'h0014;
    localparam [15:0] MMIO_SYS_RESULT1  = 16'h0018;
    localparam [15:0] MMIO_SYS_SCRATCH  = 16'h001C;
    localparam [15:0] MMIO_CLINT_MSIP   = 16'h1000;
    localparam [15:0] MMIO_CLINT_MTIME_L    = 16'h1008;
    localparam [15:0] MMIO_CLINT_MTIME_H    = 16'h100C;
    localparam [15:0] MMIO_CLINT_MTIMECMP_L = 16'h1010;
    localparam [15:0] MMIO_CLINT_MTIMECMP_H = 16'h1014;

    // 64x8 distributed LUTRAM FIFOs (0 BRAM, 0 DOA_REG=1)
    (* ram_style = "distributed" *) reg [7:0] tx_fifo_mem [0:63];
    (* ram_style = "distributed" *) reg [7:0] rx_fifo_mem [0:63];

    reg [5:0] tx_wr_ptr_q, tx_rd_ptr_q;
    reg [6:0] tx_cnt_q;
    reg [5:0] rx_wr_ptr_q, rx_rd_ptr_q;
    reg [6:0] rx_cnt_q;

    wire tx_empty = (tx_cnt_q == 7'd0);
    wire tx_full  = (tx_cnt_q == 7'd64);
    wire rx_empty = (rx_cnt_q == 7'd0);
    wire rx_full  = (rx_cnt_q == 7'd64);

    wire [7:0] tx_head = tx_fifo_mem[tx_rd_ptr_q];
    wire [7:0] rx_head = rx_fifo_mem[rx_rd_ptr_q];

    // Shared state registers
    reg        done_sticky_q;
    reg        err_sticky_q;
    reg [31:0] cycle_cnt_q;
    reg [31:0] scratch_q;
    reg [31:0] result0_q;
    reg [31:0] result1_q;
    reg [63:0] mtime_q;
    reg [63:0] mtimecmp_q;

    assign o_timer_irq = (mtime_q >= mtimecmp_q);

    // Report busy if bridge is busy OR a 1-cycle maintenance pulse is in flight
    wire wb_busy_eff = i_wb_busy || o_wb_flush_req || o_wb_inval_req;

    // Single-cycle handshakes (strictly zero double-ack)
    wire csr_fire  = i_csr_req && !o_csr_ack;
    wire mmio_fire = i_mmio_cyc && i_mmio_stb && !o_mmio_ack;

    wire csr_tx_pop  = csr_fire && !i_csr_we && (i_csr_addr == REG_UART_TX_POP)  && !tx_empty;
    wire csr_rx_push = csr_fire &&  i_csr_we && (i_csr_addr == REG_UART_RX_PUSH) && !rx_full;

    wire cpu_tx_push = mmio_fire &&  i_mmio_we && (i_mmio_byte_addr == MMIO_UART_TXDATA) && !tx_full;
    wire cpu_rx_pop  = mmio_fire && !i_mmio_we && (i_mmio_byte_addr == MMIO_UART_RXDATA) && !rx_empty;

    function [31:0] merge_bytes(
        input [31:0] old_val,
        input [31:0] new_val,
        input [3:0]  sel
    );
        begin
            merge_bytes = {
                sel[3] ? new_val[31:24] : old_val[31:24],
                sel[2] ? new_val[23:16] : old_val[23:16],
                sel[1] ? new_val[15:8]  : old_val[15:8],
                sel[0] ? new_val[7:0]   : old_val[7:0]
            };
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack      <= 1'b0;
            o_csr_rdata    <= 32'd0;
            o_mmio_ack     <= 1'b0;
            o_mmio_dat_r   <= 32'd0;
            o_cpu_run      <= 1'b0;
            o_boot_addr    <= 32'h0000_0000;
            o_sw_irq       <= 1'b0;
            o_wb_flush_req <= 1'b0;
            o_wb_inval_req <= 1'b0;

            tx_wr_ptr_q    <= 6'd0;
            tx_rd_ptr_q    <= 6'd0;
            tx_cnt_q       <= 7'd0;
            rx_wr_ptr_q    <= 6'd0;
            rx_rd_ptr_q    <= 6'd0;
            rx_cnt_q       <= 7'd0;

            done_sticky_q  <= 1'b0;
            err_sticky_q   <= 1'b0;
            cycle_cnt_q    <= 32'd0;
            scratch_q      <= 32'd0;
            result0_q      <= 32'd0;
            result1_q      <= 32'd0;
            mtime_q        <= 64'd0;
            mtimecmp_q     <= 64'hFFFF_FFFF_FFFF_FFFF;
        end else begin
            // Default 1-cycle pulses
            o_csr_ack      <= 1'b0;
            o_mmio_ack     <= 1'b0;
            o_wb_flush_req <= 1'b0;
            o_wb_inval_req <= 1'b0;

            if (o_cpu_run) begin
                cycle_cnt_q <= cycle_cnt_q + 32'd1;
                mtime_q     <= mtime_q + 64'd1;
            end

            // TX FIFO (CPU -> Host)
            if (cpu_tx_push) begin
                tx_fifo_mem[tx_wr_ptr_q] <= i_mmio_wdata[7:0];
                tx_wr_ptr_q              <= tx_wr_ptr_q + 6'd1;
            end
            if (csr_tx_pop) begin
                tx_rd_ptr_q <= tx_rd_ptr_q + 6'd1;
            end
            case ({cpu_tx_push, csr_tx_pop})
                2'b10:   tx_cnt_q <= tx_cnt_q + 7'd1;
                2'b01:   tx_cnt_q <= tx_cnt_q - 7'd1;
                default: tx_cnt_q <= tx_cnt_q;
            endcase

            // RX FIFO (Host -> CPU)
            if (csr_rx_push) begin
                rx_fifo_mem[rx_wr_ptr_q] <= i_csr_wdata[7:0];
                rx_wr_ptr_q              <= rx_wr_ptr_q + 6'd1;
            end
            if (cpu_rx_pop) begin
                rx_rd_ptr_q <= rx_rd_ptr_q + 6'd1;
            end
            case ({csr_rx_push, cpu_rx_pop})
                2'b10:   rx_cnt_q <= rx_cnt_q + 7'd1;
                2'b01:   rx_cnt_q <= rx_cnt_q - 7'd1;
                default: rx_cnt_q <= rx_cnt_q;
            endcase

            // Host BAR0 CSR handler
            if (csr_fire) begin
                o_csr_ack <= 1'b1;
                if (i_csr_we) begin
                    o_csr_rdata <= 32'd0;
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            if (i_csr_wdata[0])
                                o_cpu_run <= 1'b1;
                            if (i_csr_wdata[1])
                                o_cpu_run <= 1'b0;
                            if (i_csr_wdata[2]) begin
                                done_sticky_q <= 1'b0;
                                err_sticky_q  <= 1'b0;
                            end
                            if (i_csr_wdata[3])
                                o_wb_flush_req <= 1'b1;
                            if (i_csr_wdata[4])
                                o_wb_inval_req <= 1'b1;
                        end
                        SOCK_REG_SCRATCH: scratch_q   <= i_csr_wdata;
                        REG_BOOT_ADDR:    o_boot_addr <= i_csr_wdata;
                        REG_UART_RX_PUSH: ; // handled by csr_rx_push
                        default: ;
                    endcase
                end else begin
                    case (i_csr_addr)
                        SOCK_REG_MAGIC:     o_csr_rdata <= SOCK_MAGIC;
                        SOCK_REG_ABI_VER:   o_csr_rdata <= SOCK_ABI_VER;
                        SOCK_REG_VENDOR_ID: o_csr_rdata <= K_VENDOR_ID;
                        SOCK_REG_KERNEL_ID: o_csr_rdata <= K_KERNEL_ID;
                        SOCK_REG_CAP_FLAGS: o_csr_rdata <= K_CAP_FLAGS;
                        SOCK_REG_CLK_KHZ:   o_csr_rdata <= K_CLK_KHZ;
                        SOCK_REG_CTRL:      o_csr_rdata <= {31'd0, o_cpu_run};
                        SOCK_REG_STATUS:    o_csr_rdata <= {25'd0, rx_full, !tx_empty, i_wb_dirty, wb_busy_eff, err_sticky_q, done_sticky_q, o_cpu_run};
                        SOCK_REG_CYCLE_CNT: o_csr_rdata <= cycle_cnt_q;
                        SOCK_REG_SCRATCH:   o_csr_rdata <= scratch_q;
                        REG_BOOT_ADDR:      o_csr_rdata <= o_boot_addr;
                        REG_UART_TX_POP:    o_csr_rdata <= tx_empty ? 32'd0 : {16'd0, tx_cnt_q, 1'b1, tx_head};
                        REG_UART_STATUS:    o_csr_rdata <= {16'd0, rx_full, rx_cnt_q, tx_full, tx_cnt_q};
                        REG_CPU_RESULT0:    o_csr_rdata <= result0_q;
                        REG_CPU_RESULT1:    o_csr_rdata <= result1_q;
                        REG_CLINT_MTIME_L:  o_csr_rdata <= mtime_q[31:0];
                        REG_CLINT_MTIME_H:  o_csr_rdata <= mtime_q[63:32];
                        default:            o_csr_rdata <= 32'hDEAD_BEEF;
                    endcase
                end
            end

            // CPU Wishbone MMIO handler (0x8000_xxxx)
            if (mmio_fire) begin
                o_mmio_ack <= 1'b1;
                if (i_mmio_we) begin
                    o_mmio_dat_r <= 32'd0;
                    case (i_mmio_byte_addr)
                        MMIO_UART_TXDATA: ; // handled by cpu_tx_push
                        MMIO_SYS_CTRL: begin
                            if (i_mmio_wdata[0]) done_sticky_q  <= 1'b1;
                            if (i_mmio_wdata[1]) err_sticky_q   <= 1'b1;
                            if (i_mmio_wdata[2]) o_wb_flush_req <= 1'b1;
                            if (i_mmio_wdata[3]) o_wb_inval_req <= 1'b1;
                        end
                        MMIO_SYS_RESULT0:     result0_q          <= merge_bytes(result0_q,          i_mmio_wdata, i_mmio_sel);
                        MMIO_SYS_RESULT1:     result1_q          <= merge_bytes(result1_q,          i_mmio_wdata, i_mmio_sel);
                        MMIO_SYS_SCRATCH:     scratch_q          <= merge_bytes(scratch_q,          i_mmio_wdata, i_mmio_sel);
                        MMIO_CLINT_MSIP:      o_sw_irq           <= i_mmio_wdata[0];
                        MMIO_CLINT_MTIMECMP_L: mtimecmp_q[31:0]  <= merge_bytes(mtimecmp_q[31:0],   i_mmio_wdata, i_mmio_sel);
                        MMIO_CLINT_MTIMECMP_H: mtimecmp_q[63:32] <= merge_bytes(mtimecmp_q[63:32],  i_mmio_wdata, i_mmio_sel);
                        default: ;
                    endcase
                end else begin
                    case (i_mmio_byte_addr)
                        MMIO_UART_TXDATA:     o_mmio_dat_r <= {tx_full, 24'd0, tx_cnt_q};
                        MMIO_UART_RXDATA:     o_mmio_dat_r <= rx_empty ? 32'h8000_0000 : {1'b0, 23'd0, rx_head};
                        MMIO_UART_STATUS:     o_mmio_dat_r <= {16'd0, rx_full, rx_cnt_q, tx_full, tx_cnt_q};
                        MMIO_SYS_CTRL:        o_mmio_dat_r <= {29'd0, i_wb_dirty, wb_busy_eff, done_sticky_q};
                        MMIO_SYS_RESULT0:     o_mmio_dat_r <= result0_q;
                        MMIO_SYS_RESULT1:     o_mmio_dat_r <= result1_q;
                        MMIO_SYS_SCRATCH:     o_mmio_dat_r <= scratch_q;
                        MMIO_CLINT_MSIP:      o_mmio_dat_r <= {31'd0, o_sw_irq};
                        MMIO_CLINT_MTIME_L:   o_mmio_dat_r <= mtime_q[31:0];
                        MMIO_CLINT_MTIME_H:   o_mmio_dat_r <= mtime_q[63:32];
                        MMIO_CLINT_MTIMECMP_L: o_mmio_dat_r <= mtimecmp_q[31:0];
                        MMIO_CLINT_MTIMECMP_H: o_mmio_dat_r <= mtimecmp_q[63:32];
                        default:              o_mmio_dat_r <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
