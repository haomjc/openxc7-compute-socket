`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - Tier-1 AXI4-128 Integration Demo Kernel
// Wraps a pure AXI4-128 copy+XOR+checksum master exclusively through axi4_to_native512_shim,
// proving third-party AXI4 cores plug into Compute Socket v1 with zero Shell modifications.
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    // Plane 1: Control
    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

    // Plane 2: Native 512-bit ECC DDR3 Ports (CH0 only via shim)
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
    `include "compute_socket_v1_defs.vh"

    localparam [31:0] K_VENDOR_ID = 32'h4F50_454E; // "OPEN"
    localparam [31:0] K_KERNEL_ID = 32'h0002_0001; // axi4_shim_demo_v1
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_SELFTEST;
    localparam [31:0] K_CLK_KHZ   = 32'd200_000;

    localparam [10:0] REG_SRC_ADDR = 11'h040; // 25-bit 64B burst address
    localparam [10:0] REG_DST_ADDR = 11'h044; // 25-bit 64B burst address
    localparam [10:0] REG_NBURSTS  = 11'h048; // count of 64B bursts (up to 64 per AXI txn, multi-txn supported)
    localparam [10:0] REG_XOR_MASK = 11'h04C; // 32-bit XOR mask replicated across 128b beat
    localparam [10:0] REG_CHECKSUM = 11'h050; // 32-bit XOR fold of all output 32b words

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

    // AXI4-128 wires between master FSM and shim
    reg  [30:0]  m_awaddr_q  = 31'd0;
    reg  [7:0]   m_awlen_q   = 8'd0;
    reg          m_awvalid_q = 1'b0;
    wire         m_awready;

    reg  [127:0] m_wdata_q   = 128'd0;
    reg          m_wlast_q   = 1'b0;
    reg          m_wvalid_q  = 1'b0;
    wire         m_wready;

    wire [1:0]   m_bresp;
    wire         m_bvalid;
    wire         m_bready = 1'b1;

    reg  [30:0]  m_araddr_q  = 31'd0;
    reg  [7:0]   m_arlen_q   = 8'd0;
    reg          m_arvalid_q = 1'b0;
    wire         m_arready;

    wire [127:0] m_rdata;
    wire [1:0]   m_rresp;
    wire         m_rlast;
    wire         m_rvalid;
    wire         m_rready;

    axi4_to_native512_shim u_shim (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awaddr  (m_awaddr_q),
        .s_axi_awlen   (m_awlen_q),
        .s_axi_awsize  (3'd4),
        .s_axi_awburst (2'b01),
        .s_axi_awvalid (m_awvalid_q),
        .s_axi_awready (m_awready),
        .s_axi_wdata   (m_wdata_q),
        .s_axi_wstrb   (16'hFFFF),
        .s_axi_wlast   (m_wlast_q),
        .s_axi_wvalid  (m_wvalid_q),
        .s_axi_wready  (m_wready),
        .s_axi_bresp   (m_bresp),
        .s_axi_bvalid  (m_bvalid),
        .s_axi_bready  (m_bready),
        .s_axi_araddr  (m_araddr_q),
        .s_axi_arlen   (m_arlen_q),
        .s_axi_arsize  (3'd4),
        .s_axi_arburst (2'b01),
        .s_axi_arvalid (m_arvalid_q),
        .s_axi_arready (m_arready),
        .s_axi_rdata   (m_rdata),
        .s_axi_rresp   (m_rresp),
        .s_axi_rlast   (m_rlast),
        .s_axi_rvalid  (m_rvalid),
        .s_axi_rready  (m_rready),
        .o_m_req_valid (o_m0_req_valid),
        .o_m_req_we    (o_m0_req_we),
        .o_m_req_addr  (o_m0_req_addr),
        .o_m_req_wdata (o_m0_req_wdata),
        .i_m_req_ready (i_m0_req_ready),
        .i_m_wr_done   (i_m0_wr_done),
        .i_m_rd_valid  (i_m0_rd_valid),
        .i_m_rd_data   (i_m0_rd_data),
        .o_m_rd_ready  (o_m0_rd_ready)
    );

    reg [24:0] src_addr_q    = 25'd0;
    reg [24:0] dst_addr_q    = 25'd0;
    reg [15:0] n_bursts_q    = 16'd0;
    reg [31:0] xor_mask_q    = 32'd0;
    reg [31:0] checksum_q    = 32'd0;
    reg [31:0] scratch_q     = 32'h4158_4934; // "AXI4"
    reg [31:0] cycle_cnt_q   = 32'd0;
    reg        busy_q        = 1'b0;
    reg        done_sticky_q = 1'b0;
    reg        err_sticky_q  = 1'b0;

    // Simple 1-burst-at-a-time or multi-burst AXI4 copy+XOR state machine (chunk = up to 4 x 64B = 16 beats)
    localparam [2:0] ST_IDLE  = 3'd0;
    localparam [2:0] ST_AR    = 3'd1;
    localparam [2:0] ST_AW    = 3'd2;
    localparam [2:0] ST_XFER  = 3'd3;
    localparam [2:0] ST_WAITB = 3'd4;

    reg [2:0]  st_q      = ST_IDLE;
    reg [15:0] rem_q     = 16'd0;
    reg [15:0] cur_off_q = 16'd0;
    reg [2:0]  chunk_q   = 3'd0; // 1..4 64B bursts in current AXI4 txn

    wire [15:0] start_chunk16 = (n_bursts_q > 16'd4) ? 16'd4 : n_bursts_q;
    wire [15:0] rem_after16   = rem_q - {13'd0, chunk_q};
    wire [7:0]  chunk_len8   = {chunk_q[2:0], 2'b00} - 8'd1; // (chunk*4) - 1 beats
    wire [127:0] xor128      = {4{xor_mask_q}};
    wire [127:0] xored_beat  = m_rdata ^ xor128;

    assign m_rready = (st_q == ST_XFER) && (!m_wvalid_q || m_wready);

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack     <= 1'b0;
            o_csr_rdata   <= 32'd0;
            src_addr_q    <= 25'd0;
            dst_addr_q    <= 25'd0;
            n_bursts_q    <= 16'd0;
            xor_mask_q    <= 32'd0;
            checksum_q    <= 32'd0;
            scratch_q     <= 32'h4158_4934;
            cycle_cnt_q   <= 32'd0;
            busy_q        <= 1'b0;
            done_sticky_q <= 1'b0;
            err_sticky_q  <= 1'b0;
            st_q          <= ST_IDLE;
            rem_q         <= 16'd0;
            cur_off_q     <= 16'd0;
            chunk_q       <= 3'd0;
            m_awvalid_q   <= 1'b0;
            m_wvalid_q    <= 1'b0;
            m_wlast_q     <= 1'b0;
            m_arvalid_q   <= 1'b0;
        end else begin
            o_csr_ack <= 1'b0;
            if (busy_q)
                cycle_cnt_q <= cycle_cnt_q + 32'd1;

            if (m_wvalid_q && m_wready)
                m_wvalid_q <= 1'b0;

            case (st_q)
                ST_IDLE: ;

                ST_AR: begin
                    if (!m_arvalid_q) begin
                        m_araddr_q  <= {src_addr_q + {9'd0, cur_off_q}, 6'd0};
                        m_arlen_q   <= chunk_len8;
                        m_arvalid_q <= 1'b1;
                    end else if (m_arready) begin
                        m_arvalid_q <= 1'b0;
                        st_q        <= ST_AW;
                    end
                end

                ST_AW: begin
                    if (!m_awvalid_q) begin
                        m_awaddr_q  <= {dst_addr_q + {9'd0, cur_off_q}, 6'd0};
                        m_awlen_q   <= chunk_len8;
                        m_awvalid_q <= 1'b1;
                    end else if (m_awready) begin
                        m_awvalid_q <= 1'b0;
                        st_q        <= ST_XFER;
                    end
                end

                ST_XFER: begin
                    if (m_rvalid && m_rready) begin
                        m_wdata_q  <= xored_beat;
                        m_wlast_q  <= m_rlast;
                        m_wvalid_q <= 1'b1;
                        checksum_q <= checksum_q ^ xored_beat[31:0] ^ xored_beat[63:32]
                                                 ^ xored_beat[95:64] ^ xored_beat[127:96];
                        if (m_rlast)
                            st_q <= ST_WAITB;
                    end
                end

                ST_WAITB: begin
                    if (m_bvalid && m_bready) begin
                        if (m_bresp != 2'b00)
                            err_sticky_q <= 1'b1;
                        if (rem_q <= {13'd0, chunk_q}) begin
                            rem_q         <= 16'd0;
                            busy_q        <= 1'b0;
                            done_sticky_q <= 1'b1;
                            st_q          <= ST_IDLE;
                        end else begin
                            rem_q     <= rem_after16;
                            cur_off_q <= cur_off_q + {13'd0, chunk_q};
                            chunk_q   <= (rem_after16 > 16'd4) ? 3'd4 : rem_after16[2:0];
                            st_q      <= ST_AR;
                        end
                    end
                end

                default: st_q <= ST_IDLE;
            endcase

            if (i_csr_req) begin
                o_csr_ack <= 1'b1;
                if (i_csr_we) begin
                    o_csr_rdata <= 32'd0;
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            if (i_csr_wdata[2]) begin
                                done_sticky_q <= 1'b0;
                                err_sticky_q  <= 1'b0;
                            end
                            if (i_csr_wdata[1]) begin
                                busy_q      <= 1'b0;
                                st_q        <= ST_IDLE;
                                m_arvalid_q <= 1'b0;
                                m_awvalid_q <= 1'b0;
                                m_wvalid_q  <= 1'b0;
                            end
                            if (i_csr_wdata[0] && !busy_q) begin
                                done_sticky_q <= 1'b0;
                                err_sticky_q  <= 1'b0;
                                checksum_q    <= 32'd0;
                                cycle_cnt_q   <= 32'd0;
                                cur_off_q     <= 16'd0;
                                rem_q         <= n_bursts_q;
                                chunk_q       <= start_chunk16[2:0];
                                if (n_bursts_q == 16'd0)
                                    done_sticky_q <= 1'b1;
                                else begin
                                    busy_q <= 1'b1;
                                    st_q   <= ST_AR;
                                end
                            end
                        end
                        SOCK_REG_SCRATCH: scratch_q  <= i_csr_wdata;
                        REG_SRC_ADDR:     src_addr_q <= i_csr_wdata[24:0];
                        REG_DST_ADDR:     dst_addr_q <= i_csr_wdata[24:0];
                        REG_NBURSTS:      n_bursts_q <= i_csr_wdata[15:0];
                        REG_XOR_MASK:     xor_mask_q <= i_csr_wdata;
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
                        SOCK_REG_CTRL:      o_csr_rdata <= 32'd0;
                        SOCK_REG_STATUS:    o_csr_rdata <= {29'd0, err_sticky_q, done_sticky_q, busy_q};
                        SOCK_REG_CYCLE_CNT: o_csr_rdata <= cycle_cnt_q;
                        SOCK_REG_SCRATCH:   o_csr_rdata <= scratch_q;
                        REG_SRC_ADDR:       o_csr_rdata <= {7'd0, src_addr_q};
                        REG_DST_ADDR:       o_csr_rdata <= {7'd0, dst_addr_q};
                        REG_NBURSTS:        o_csr_rdata <= {16'd0, n_bursts_q};
                        REG_XOR_MASK:       o_csr_rdata <= xor_mask_q;
                        REG_CHECKSUM:       o_csr_rdata <= checksum_q;
                        default:            o_csr_rdata <= 32'hDEAD_BEEF;
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
