`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v2 - 256-bit AXIS Switch & 2-Stage Pipeline Chaining Crossbar
//   - Packet-boundary safe route latching (updates only when idle).
//   - Registered 1-beat forward pipeline slice on the inter-stage chain link
//     (stage0.M_AXIS -> ch_slice -> stage1.S_AXIS) breaking timing paths and
//     preventing ready/valid combinational loops.
//   - Safe fallback: if chain_en==1 and s0==s1 (or index >= N_AXIS), clamps
//     cleanly to single-stage valid port.
module socket_v2_axis_xbar #(
    parameter integer N_AXIS = 2,
    parameter integer SEL_W  = 3
) (
    input  wire                      clk,
    input  wire                      rst_n,

    // Runtime configuration (compact AXIS port indices 0..N_AXIS-1)
    input  wire                      i_cfg_chain_en,
    input  wire [SEL_W-1:0]          i_cfg_s0,
    input  wire [SEL_W-1:0]          i_cfg_s1,
    output wire                      o_act_chain_en,
    output wire [SEL_W-1:0]          o_act_s0,
    output wire [SEL_W-1:0]          o_act_s1,
    output wire                      o_ch_slice_vld,
    output wire                      o_in_pkt,
    output wire [5:0]                o_out_pkt_cnt,

    // External DMA-side S_AXIS (from compute_socket_axis_cdc)
    input  wire                      i_s_axis_valid,
    input  wire [255:0]              i_s_axis_data,
    input  wire [31:0]               i_s_axis_keep,
    input  wire                      i_s_axis_last,
    output wire                      o_s_axis_ready,

    // External DMA-side M_AXIS (to compute_socket_axis_cdc)
    output wire                      o_m_axis_valid,
    output wire [255:0]              o_m_axis_data,
    output wire [31:0]               o_m_axis_keep,
    output wire                      o_m_axis_last,
    input  wire                      i_m_axis_ready,

    // Slot-side S_AXIS inputs (crossbar -> slots)
    output reg  [N_AXIS-1:0]         o_slot_s_valid,
    output reg  [256*N_AXIS-1:0]     o_slot_s_data,
    output reg  [32*N_AXIS-1:0]      o_slot_s_keep,
    output reg  [N_AXIS-1:0]         o_slot_s_last,
    input  wire [N_AXIS-1:0]         i_slot_s_ready,

    // Slot-side M_AXIS outputs (slots -> crossbar)
    input  wire [N_AXIS-1:0]         i_slot_m_valid,
    input  wire [256*N_AXIS-1:0]     i_slot_m_data,
    input  wire [32*N_AXIS-1:0]      i_slot_m_keep,
    input  wire [N_AXIS-1:0]         i_slot_m_last,
    output reg  [N_AXIS-1:0]         o_slot_m_ready
);
    generate
        if (N_AXIS == 1) begin : g_axis_bypass
            assign o_act_chain_en = 1'b0;
            assign o_act_s0       = {SEL_W{1'b0}};
            assign o_act_s1       = {SEL_W{1'b0}};
            assign o_ch_slice_vld = 1'b0;
            assign o_in_pkt       = 1'b0;
            assign o_out_pkt_cnt  = 6'd0;

            assign o_s_axis_ready = i_slot_s_ready[0];
            assign o_m_axis_valid = i_slot_m_valid[0];
            assign o_m_axis_data  = i_slot_m_data[255:0];
            assign o_m_axis_keep  = i_slot_m_keep[31:0];
            assign o_m_axis_last  = i_slot_m_last[0];

            always @* begin
                o_slot_s_valid = i_s_axis_valid;
                o_slot_s_data  = i_s_axis_data;
                o_slot_s_keep  = i_s_axis_keep;
                o_slot_s_last  = i_s_axis_last;
                o_slot_m_ready = i_m_axis_ready;
            end
        end else begin : g_axis_xbar
            reg             chain_en_act_q;
            reg [SEL_W-1:0] s0_act_q;
            reg [SEL_W-1:0] s1_act_q;

            // Registered 1-beat inter-stage chain slice (stage0 -> slice -> stage1)
            reg             ch_vld_q;
            reg [255:0]     ch_data_q;
            reg [31:0]      ch_keep_q;
            reg             ch_last_q;

            // Packet tracking for glitch-free route reconfiguration
            reg             s_in_pkt_q;
            reg [5:0]       out_pkt_cnt_q;

            wire [SEL_W-1:0] s0_safe_cfg = (i_cfg_s0 < N_AXIS[SEL_W-1:0]) ? i_cfg_s0 : {SEL_W{1'b0}};
            wire [SEL_W-1:0] s1_safe_cfg = (i_cfg_s1 < N_AXIS[SEL_W-1:0]) ? i_cfg_s1 : {SEL_W{1'b0}};
            wire             chain_safe_cfg = i_cfg_chain_en && (s0_safe_cfg != s1_safe_cfg);

            wire eff_chain = chain_en_act_q && (s0_act_q != s1_act_q);
            wire [SEL_W-1:0] out_src = eff_chain ? s1_act_q : s0_act_q;

            wire idle_for_reconf = !s_in_pkt_q && (out_pkt_cnt_q == 6'd0) && !ch_vld_q && !(|i_slot_m_valid);

            assign o_act_chain_en = eff_chain;
            assign o_act_s0       = s0_act_q;
            assign o_act_s1       = s1_act_q;
            assign o_ch_slice_vld = ch_vld_q;
            assign o_in_pkt       = s_in_pkt_q;
            assign o_out_pkt_cnt  = out_pkt_cnt_q;

            // External S_AXIS always drives s0_act_q
            assign o_s_axis_ready = i_slot_s_ready[s0_act_q];

            // External M_AXIS always comes from out_src (s1 in chain mode, s0 otherwise)
            assign o_m_axis_valid = i_slot_m_valid[out_src];
            assign o_m_axis_data  = i_slot_m_data[256*out_src +: 256];
            assign o_m_axis_keep  = i_slot_m_keep[32*out_src +: 32];
            assign o_m_axis_last  = i_slot_m_last[out_src];

            // Registered inter-stage slice ready (independent of s0 combinational path)
            wire s1_s_ready  = i_slot_s_ready[s1_act_q];
            wire ch_slice_ready = !ch_vld_q || s1_s_ready;

            integer si;
            always @* begin
                o_slot_s_valid = {N_AXIS{1'b0}};
                o_slot_s_data  = {(256*N_AXIS){1'b0}};
                o_slot_s_keep  = {(32*N_AXIS){1'b0}};
                o_slot_s_last  = {N_AXIS{1'b0}};
                o_slot_m_ready = {N_AXIS{1'b0}};

                for (si = 0; si < N_AXIS; si = si + 1) begin
                    if (si[SEL_W-1:0] == s0_act_q) begin
                        o_slot_s_valid[si] = i_s_axis_valid;
                        o_slot_s_data[256*si +: 256] = i_s_axis_data;
                        o_slot_s_keep[32*si +: 32]   = i_s_axis_keep;
                        o_slot_s_last[si]  = i_s_axis_last;
                        o_slot_m_ready[si] = eff_chain ? ch_slice_ready : i_m_axis_ready;
                    end else if (eff_chain && (si[SEL_W-1:0] == s1_act_q)) begin
                        o_slot_s_valid[si] = ch_vld_q;
                        o_slot_s_data[256*si +: 256] = ch_data_q;
                        o_slot_s_keep[32*si +: 32]   = ch_keep_q;
                        o_slot_s_last[si]  = ch_last_q;
                        o_slot_m_ready[si] = i_m_axis_ready;
                    end
                end
            end

            wire s_fire   = i_s_axis_valid && o_s_axis_ready;
            wire m_fire   = o_m_axis_valid && i_m_axis_ready;
            wire ch_in_fire  = eff_chain && i_slot_m_valid[s0_act_q] && ch_slice_ready;
            wire ch_out_fire = eff_chain && ch_vld_q && s1_s_ready;
            wire pkt_push = s_fire && i_s_axis_last;
            wire pkt_pop  = m_fire && o_m_axis_last;

            always @(posedge clk) begin
                if (!rst_n) begin
                    chain_en_act_q <= 1'b0;
                    s0_act_q       <= {SEL_W{1'b0}};
                    s1_act_q       <= {SEL_W{1'b0}};
                    ch_vld_q       <= 1'b0;
                    ch_data_q      <= 256'd0;
                    ch_keep_q      <= 32'd0;
                    ch_last_q      <= 1'b0;
                    s_in_pkt_q     <= 1'b0;
                    out_pkt_cnt_q  <= 6'd0;
                end else begin
                    if (idle_for_reconf) begin
                        chain_en_act_q <= chain_safe_cfg;
                        s0_act_q       <= s0_safe_cfg;
                        s1_act_q       <= s1_safe_cfg;
                    end

                    if (s_fire)
                        s_in_pkt_q <= !i_s_axis_last;

                    case ({pkt_push, pkt_pop})
                        2'b10:   out_pkt_cnt_q <= out_pkt_cnt_q + 6'd1;
                        2'b01:   if (out_pkt_cnt_q != 6'd0) out_pkt_cnt_q <= out_pkt_cnt_q - 6'd1;
                        default: ;
                    endcase

                    if (ch_in_fire) begin
                        ch_vld_q  <= 1'b1;
                        ch_data_q <= i_slot_m_data[256*s0_act_q +: 256];
                        ch_keep_q <= i_slot_m_keep[32*s0_act_q +: 32];
                        ch_last_q <= i_slot_m_last[s0_act_q];
                    end else if (ch_out_fire) begin
                        ch_vld_q  <= 1'b0;
                    end
                end
            end
        end
    endgenerate
endmodule
`default_nettype wire
