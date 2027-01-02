`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v1 - X1Y2 DPR Hot-Swap Kernel: 512-bit CH0 DDR3 Streaming XOR Checksum Reader
// Zero BRAM, zero DSP48E1. Reads N_BURSTS consecutive 64B beats starting at BASE_BURST,
// folds all 16 DWORDs per beat with XOR into XOR_DIGEST, and captures FIRST_WORD / LAST_WORD.
//
// CSR offsets (BAR0 0x800 + offset):
//   0x000..0x024  Standard Compute Socket v1 Discovery Header
//   0x040         BASE_BURST  (RW): 64B burst address [24:0]
//   0x044         N_BURSTS    (RW): burst count (>= 1)
//   0x048         XOR_DIGEST  (RO): cumulative 32-bit XOR across all 16 DWORDs of every beat
//   0x04C         FIRST_WORD  (RO): beat 0 bits [31:0]
//   0x050         LAST_WORD   (RO): final beat bits [31:0]
//   0x054         BEATS_DONE  (RO): completed read beats
module compute_kernel_top (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         i_csr_req,
    input  wire         i_csr_we,
    input  wire [10:0]  i_csr_addr,
    input  wire [31:0]  i_csr_wdata,
    output reg          o_csr_ack,
    output reg  [31:0]  o_csr_rdata,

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
    localparam [31:0] K_KERNEL_ID = 32'hD0B0_0102; // CH0 XOR DPR partner
    localparam [31:0] K_CAP_FLAGS = SOCK_CAP_CH0 | SOCK_CAP_SELFTEST;
    localparam [31:0] K_CLK_KHZ   = 32'd100_000;

    localparam [10:0] REG_BASE_BURST = 11'h040;
    localparam [10:0] REG_N_BURSTS   = 11'h044;
    localparam [10:0] REG_XOR_DIGEST = 11'h048;
    localparam [10:0] REG_FIRST_WORD = 11'h04C;
    localparam [10:0] REG_LAST_WORD  = 11'h050;
    localparam [10:0] REG_BEATS_DONE = 11'h054;

    // Tie off unused CH1 and AXI-Stream planes cleanly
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

    reg        busy_q        = 1'b0;
    reg        done_sticky_q = 1'b0;
    reg        err_sticky_q  = 1'b0;
    reg [31:0] scratch_q     = 32'hD0B0_0102;
    reg [31:0] cycle_cnt_q   = 32'd0;

    reg [24:0] base_burst_q  = 25'd0;
    reg [31:0] n_bursts_q    = 32'd1;
    reg [24:0] req_addr_q    = 25'd0;
    reg [31:0] req_rem_q     = 32'd0;
    reg [31:0] resp_cnt_q    = 32'd0;
    reg [31:0] target_cnt_q  = 32'd0;
    reg [31:0] xor_q         = 32'd0;
    reg [31:0] first_word_q  = 32'd0;
    reg [31:0] last_word_q   = 32'd0;

    // Keep o_m0_rd_ready asserted to drain stale responses cleanly after an abort.
    assign o_m0_req_valid = busy_q && (req_rem_q != 32'd0);
    assign o_m0_req_we    = 1'b0;
    assign o_m0_req_addr  = req_addr_q;
    assign o_m0_req_wdata = 512'd0;
    assign o_m0_rd_ready  = 1'b1;

    wire req_fire  = o_m0_req_valid && i_m0_req_ready;
    wire resp_fire = busy_q && i_m0_rd_valid && o_m0_rd_ready;
    wire csr_fire  = i_csr_req && !o_csr_ack;

    wire [31:0] beat_xor =
        i_m0_rd_data[ 31:  0] ^ i_m0_rd_data[ 63: 32] ^
        i_m0_rd_data[ 95: 64] ^ i_m0_rd_data[127: 96] ^
        i_m0_rd_data[159:128] ^ i_m0_rd_data[191:160] ^
        i_m0_rd_data[223:192] ^ i_m0_rd_data[255:224] ^
        i_m0_rd_data[287:256] ^ i_m0_rd_data[319:288] ^
        i_m0_rd_data[351:320] ^ i_m0_rd_data[383:352] ^
        i_m0_rd_data[415:384] ^ i_m0_rd_data[447:416] ^
        i_m0_rd_data[479:448] ^ i_m0_rd_data[511:480];

    always @(posedge clk) begin
        if (!rst_n) begin
            o_csr_ack     <= 1'b0;
            o_csr_rdata   <= 32'd0;
            busy_q        <= 1'b0;
            done_sticky_q <= 1'b0;
            err_sticky_q  <= 1'b0;
            scratch_q     <= 32'hD0B0_0102;
            cycle_cnt_q   <= 32'd0;
            base_burst_q  <= 25'd0;
            n_bursts_q    <= 32'd1;
            req_addr_q    <= 25'd0;
            req_rem_q     <= 32'd0;
            resp_cnt_q    <= 32'd0;
            target_cnt_q  <= 32'd0;
            xor_q         <= 32'd0;
            first_word_q  <= 32'd0;
            last_word_q   <= 32'd0;
        end else begin
            o_csr_ack <= csr_fire;
            if (busy_q) begin
                cycle_cnt_q <= cycle_cnt_q + 32'd1;
            end

            if (req_fire) begin
                req_addr_q <= req_addr_q + 25'd1;
                req_rem_q  <= req_rem_q - 32'd1;
            end

            if (resp_fire) begin
                xor_q       <= xor_q ^ beat_xor;
                last_word_q <= i_m0_rd_data[31:0];
                if (resp_cnt_q == 32'd0) begin
                    first_word_q <= i_m0_rd_data[31:0];
                end
                resp_cnt_q <= resp_cnt_q + 32'd1;
                if ((resp_cnt_q + 32'd1) >= target_cnt_q) begin
                    busy_q        <= 1'b0;
                    done_sticky_q <= 1'b1;
                end
            end

            if (csr_fire) begin
                if (i_csr_we) begin
                    case (i_csr_addr)
                        SOCK_REG_CTRL: begin
                            if (i_csr_wdata[2]) begin
                                done_sticky_q <= 1'b0;
                                err_sticky_q  <= 1'b0;
                            end
                            if (i_csr_wdata[1]) begin
                                busy_q       <= 1'b0;
                                req_rem_q    <= 32'd0;
                                resp_cnt_q   <= 32'd0;
                                target_cnt_q <= 32'd0;
                                xor_q        <= 32'd0;
                                first_word_q <= 32'd0;
                                last_word_q  <= 32'd0;
                            end
                            if (i_csr_wdata[0] && !busy_q) begin
                                cycle_cnt_q   <= 32'd0;
                                xor_q         <= 32'd0;
                                first_word_q  <= 32'd0;
                                last_word_q   <= 32'd0;
                                resp_cnt_q    <= 32'd0;
                                if (n_bursts_q == 32'd0) begin
                                    err_sticky_q  <= 1'b1;
                                    done_sticky_q <= 1'b1;
                                    busy_q        <= 1'b0;
                                    req_rem_q     <= 32'd0;
                                    target_cnt_q  <= 32'd0;
                                end else begin
                                    err_sticky_q  <= 1'b0;
                                    done_sticky_q <= 1'b0;
                                    busy_q        <= 1'b1;
                                    req_addr_q    <= base_burst_q;
                                    req_rem_q     <= n_bursts_q;
                                    target_cnt_q  <= n_bursts_q;
                                end
                            end
                        end
                        SOCK_REG_SCRATCH: scratch_q    <= i_csr_wdata;
                        REG_BASE_BURST:   base_burst_q <= i_csr_wdata[24:0];
                        REG_N_BURSTS:     n_bursts_q   <= i_csr_wdata;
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
                        SOCK_REG_STATUS:    o_csr_rdata <= {29'd0, err_sticky_q, done_sticky_q, busy_q};
                        SOCK_REG_CYCLE_CNT: o_csr_rdata <= cycle_cnt_q;
                        SOCK_REG_SCRATCH:   o_csr_rdata <= scratch_q;
                        REG_BASE_BURST:     o_csr_rdata <= {7'd0, base_burst_q};
                        REG_N_BURSTS:       o_csr_rdata <= n_bursts_q;
                        REG_XOR_DIGEST:     o_csr_rdata <= xor_q;
                        REG_FIRST_WORD:     o_csr_rdata <= first_word_q;
                        REG_LAST_WORD:      o_csr_rdata <= last_word_q;
                        REG_BEATS_DONE:     o_csr_rdata <= resp_cnt_q;
                        default:            o_csr_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
