`default_nettype none
`timescale 1ps / 1ps

// -----------------------------------------------------------------------------
// compute_kernel_top.v (riscv_vex_v1)
// RV32IM VexRiscv_Full Compute Socket v1 kernel:
//   - CH0 ECC DDR3 via wb32_to_native512_rmw_bridge (single 64B write-back line)
//   - Non-preemptive 2-to-1 Wishbone arbiter (dBus / iBus) with round-robin tie-break
//   - BAR0 console FIFOs, mailbox, bridge flush/inval, and CLINT MMIO at 0x8000_xxxx
//   - CH1 and AXI-Stream tied off cleanly
// -----------------------------------------------------------------------------
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    // Plane 1: Control (2 KiB CSR window, comp_clk)
    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output wire         o_csr_ack,
    output wire [31:0]  o_csr_rdata,

    // Plane 2: Native 512-bit ECC DDR3 Ports
    output wire         o_m0_req_valid,
    output wire         o_m0_req_we,
    output wire [24:0]  o_m0_req_addr,
    output wire [511:0] o_m0_req_wdata,
    input  wire         i_m0_req_ready,
    input  wire         i_m0_wr_done,
    input  wire         i_m0_rd_valid,
    input  wire [511:0] i_m0_rd_data,
    output wire         o_m0_rd_ready,

    output wire         o_m1_req_valid,
    output wire         o_m1_req_we,
    output wire [24:0]  o_m1_req_addr,
    output wire [511:0] o_m1_req_wdata,
    input  wire         i_m1_req_ready,
    input  wire         i_m1_wr_done,
    input  wire         i_m1_rd_valid,
    input  wire [511:0] i_m1_rd_data,
    output wire         o_m1_rd_ready,

    // Plane 3: 256-bit AXI-Stream Bypass (unused)
    input  wire         i_s_axis_valid,
    input  wire [255:0] i_s_axis_data,
    input  wire [31:0]  i_s_axis_keep,
    input  wire         i_s_axis_last,
    output wire         o_s_axis_ready,
    output wire         o_m_axis_valid,
    output wire [255:0] o_m_axis_data,
    output wire [31:0]  o_m_axis_keep,
    output wire         o_m_axis_last,
    input  wire         i_m_axis_ready
);
    // Tie off unused CH1 and AXI-Stream planes cleanly (matching anchor_v1)
    assign o_m1_req_valid = 1'b0;
    assign o_m1_req_we    = 1'b0;
    assign o_m1_req_addr  = 25'd0;
    assign o_m1_req_wdata = 512'd0;
    assign o_m1_rd_ready  = 1'b1;

    assign o_s_axis_ready = 1'b1;
    assign o_m_axis_valid = 1'b0;
    assign o_m_axis_data  = 256'd0;
    assign o_m_axis_keep  = 32'd0;
    assign o_m_axis_last  = 1'b0;

    // Control & CLINT wires
    wire        cpu_run;
    wire [31:0] boot_addr;
    wire        timer_irq;
    wire        sw_irq;
    wire        wb_flush_req;
    wire        wb_inval_req;
    wire        wb_busy;
    wire        wb_dirty;

    wire        cpu_reset = (!rst_n) || (!cpu_run);

    // VexRiscv Wishbone buses
    wire        ibus_cyc, ibus_stb, ibus_we, ibus_ack;
    wire [29:0] ibus_adr;
    wire [31:0] ibus_dat_miso, ibus_dat_mosi;
    wire [3:0]  ibus_sel;
    wire [2:0]  ibus_cti;
    wire [1:0]  ibus_bte;

    wire        dbus_cyc, dbus_stb, dbus_we, dbus_ack;
    wire [29:0] dbus_adr;
    wire [31:0] dbus_dat_miso, dbus_dat_mosi;
    wire [3:0]  dbus_sel;
    wire [2:0]  dbus_cti;
    wire [1:0]  dbus_bte;

    // Decode dBus address bit 31 (word addr bit 29): 1 = MMIO (0x8000_xxxx), 0 = DDR3
    wire dbus_is_mmio = dbus_adr[29];
    wire dbus_mmio_cyc = cpu_run && dbus_cyc &&  dbus_is_mmio;
    wire dbus_mmio_stb = cpu_run && dbus_stb &&  dbus_is_mmio;
    wire dbus_mem_cyc  = cpu_run && dbus_cyc && !dbus_is_mmio;
    wire dbus_mem_stb  = cpu_run && dbus_stb && !dbus_is_mmio;
    wire dbus_mem_req  = dbus_mem_cyc && dbus_mem_stb;

    wire ibus_mem_cyc  = cpu_run && ibus_cyc && !ibus_adr[29];
    wire ibus_mem_stb  = cpu_run && ibus_stb && !ibus_adr[29];
    wire ibus_mem_req  = ibus_mem_cyc && ibus_mem_stb;

    // MMIO slave signals
    wire        mmio_ack;
    wire [31:0] mmio_dat_r;

    // Bridge signals
    wire        br_ack;
    wire [31:0] br_dat_r;
    wire        br_err;

    // Non-preemptive 2-to-1 Wishbone arbiter (round-robin tie-break, holds grant until br_ack)
    localparam [1:0] GRANT_NONE = 2'd0;
    localparam [1:0] GRANT_DBUS = 2'd1;
    localparam [1:0] GRANT_IBUS = 2'd2;

    reg [1:0] grant_q;
    reg [1:0] last_grant_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            grant_q      <= GRANT_NONE;
            last_grant_q <= GRANT_IBUS;
        end else begin
            case (grant_q)
                GRANT_NONE: begin
                    if (!br_ack) begin
                        if (dbus_mem_req && ibus_mem_req) begin
                            if (last_grant_q == GRANT_DBUS)
                                grant_q <= GRANT_IBUS;
                            else
                                grant_q <= GRANT_DBUS;
                        end else if (dbus_mem_req) begin
                            grant_q <= GRANT_DBUS;
                        end else if (ibus_mem_req) begin
                            grant_q <= GRANT_IBUS;
                        end
                    end
                end

                GRANT_DBUS: begin
                    if (br_ack) begin
                        grant_q      <= GRANT_NONE;
                        last_grant_q <= GRANT_DBUS;
                    end else if (!wb_busy && !dbus_mem_req) begin
                        grant_q      <= GRANT_NONE;
                    end
                end

                GRANT_IBUS: begin
                    if (br_ack) begin
                        grant_q      <= GRANT_NONE;
                        last_grant_q <= GRANT_IBUS;
                    end else if (!wb_busy && !ibus_mem_req) begin
                        grant_q      <= GRANT_NONE;
                    end
                end

                default: grant_q <= GRANT_NONE;
            endcase
        end
    end

    wire        br_cyc   = (grant_q == GRANT_DBUS) ? dbus_mem_cyc :
                           (grant_q == GRANT_IBUS) ? ibus_mem_cyc : 1'b0;
    wire        br_stb   = (grant_q == GRANT_DBUS) ? (dbus_mem_stb && !br_ack) :
                           (grant_q == GRANT_IBUS) ? (ibus_mem_stb && !br_ack) : 1'b0;
    wire        br_we    = (grant_q == GRANT_DBUS) ? dbus_we : 1'b0;
    wire [29:0] br_adr   = (grant_q == GRANT_DBUS) ? dbus_adr : ibus_adr;
    wire [31:0] br_dat_w = (grant_q == GRANT_DBUS) ? dbus_dat_mosi : 32'd0;
    wire [3:0]  br_sel   = (grant_q == GRANT_DBUS) ? dbus_sel : 4'hF;

    assign ibus_ack      = (grant_q == GRANT_IBUS) && br_ack;
    assign ibus_dat_miso = br_dat_r;

    assign dbus_ack      = dbus_is_mmio ? mmio_ack : ((grant_q == GRANT_DBUS) && br_ack);
    assign dbus_dat_miso = dbus_is_mmio ? mmio_dat_r : br_dat_r;

    VexRiscv u_cpu (
        .externalResetVector    (boot_addr),
        .timerInterrupt         (timer_irq),
        .softwareInterrupt      (sw_irq),
        .externalInterruptArray (32'd0),
        .iBusWishbone_CYC       (ibus_cyc),
        .iBusWishbone_STB       (ibus_stb),
        .iBusWishbone_ACK       (ibus_ack),
        .iBusWishbone_WE        (ibus_we),
        .iBusWishbone_ADR       (ibus_adr),
        .iBusWishbone_DAT_MISO  (ibus_dat_miso),
        .iBusWishbone_DAT_MOSI  (ibus_dat_mosi),
        .iBusWishbone_SEL       (ibus_sel),
        .iBusWishbone_ERR       (br_err && (grant_q == GRANT_IBUS)),
        .iBusWishbone_CTI       (ibus_cti),
        .iBusWishbone_BTE       (ibus_bte),
        .dBusWishbone_CYC       (dbus_cyc),
        .dBusWishbone_STB       (dbus_stb),
        .dBusWishbone_ACK       (dbus_ack),
        .dBusWishbone_WE        (dbus_we),
        .dBusWishbone_ADR       (dbus_adr),
        .dBusWishbone_DAT_MISO  (dbus_dat_miso),
        .dBusWishbone_DAT_MOSI  (dbus_dat_mosi),
        .dBusWishbone_SEL       (dbus_sel),
        .dBusWishbone_ERR       (br_err && !dbus_is_mmio && (grant_q == GRANT_DBUS)),
        .dBusWishbone_CTI       (dbus_cti),
        .dBusWishbone_BTE       (dbus_bte),
        .clk                    (clk),
        .reset                  (cpu_reset)
    );

    riscv_bar0_console_clint u_periph (
        .clk              (clk),
        .rst_n            (rst_n),
        .i_csr_req        (i_csr_req),
        .i_csr_we         (i_csr_we),
        .i_csr_addr       (i_csr_addr),
        .i_csr_wdata      (i_csr_wdata),
        .o_csr_ack        (o_csr_ack),
        .o_csr_rdata      (o_csr_rdata),
        .i_mmio_cyc       (dbus_mmio_cyc),
        .i_mmio_stb       (dbus_mmio_stb),
        .i_mmio_we        (dbus_we),
        .i_mmio_byte_addr ({dbus_adr[13:0], 2'b00}),
        .i_mmio_wdata     (dbus_dat_mosi),
        .i_mmio_sel       (dbus_sel),
        .o_mmio_ack       (mmio_ack),
        .o_mmio_dat_r     (mmio_dat_r),
        .o_cpu_run        (cpu_run),
        .o_boot_addr      (boot_addr),
        .o_timer_irq      (timer_irq),
        .o_sw_irq         (sw_irq),
        .o_wb_flush_req   (wb_flush_req),
        .o_wb_inval_req   (wb_inval_req),
        .i_wb_busy        (wb_busy),
        .i_wb_dirty       (wb_dirty)
    );

    wb32_to_native512_rmw_bridge #(
        .ADDR_W (30)
    ) u_wb_bridge (
        .clk              (clk),
        .rst_n            (rst_n),
        .i_wb_cyc         (br_cyc),
        .i_wb_stb         (br_stb),
        .i_wb_we          (br_we),
        .i_wb_adr         (br_adr),
        .i_wb_dat_w       (br_dat_w),
        .i_wb_sel         (br_sel),
        .o_wb_ack         (br_ack),
        .o_wb_dat_r       (br_dat_r),
        .o_wb_err         (br_err),
        .i_flush_req      (wb_flush_req),
        .i_invalidate_req (wb_inval_req),
        .o_busy           (wb_busy),
        .o_dirty          (wb_dirty),
        .o_m_req_valid    (o_m0_req_valid),
        .o_m_req_we       (o_m0_req_we),
        .o_m_req_addr     (o_m0_req_addr),
        .o_m_req_wdata    (o_m0_req_wdata),
        .i_m_req_ready    (i_m0_req_ready),
        .i_m_wr_done      (i_m0_wr_done),
        .i_m_rd_valid     (i_m0_rd_valid),
        .i_m_rd_data      (i_m0_rd_data),
        .o_m_rd_ready     (o_m0_rd_ready)
    );
endmodule

`default_nettype wire
