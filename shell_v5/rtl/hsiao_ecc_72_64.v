`default_nettype none
`timescale 1ps / 1ps

// Systematic Odd-Weight-Column Hsiao (72, 64) SECDED ECC Codec
// - Data bits [63:0] stay untouched on physical DDR3 Data Chips 0..7 (Lanes 0..7)
// - Check byte [7:0] maps directly onto physical 9th ECC DDR3 Chip 8 (Lane 8, DQ[71:64])
// - Uniform row weight = 26 (2 LUT6 levels); 100% 72-bit SEC + 100% 2,556-pair DED
module hsiao_ecc_enc64 (
    input  wire [63:0] d_i,
    output wire [7:0]  p_o
);
    assign p_o[0] = ^(d_i & 64'hF104225844B12CB7);
    assign p_o[1] = ^(d_i & 64'hE30844A88952555B);
    assign p_o[2] = ^(d_i & 64'hC710893112649A6D);
    assign p_o[3] = ^(d_i & 64'h8F2111C22388E38E);
    assign p_o[4] = ^(d_i & 64'h1F421E043C0F03F0);
    assign p_o[5] = ^(d_i & 64'h3E83E007C00FFC00);
    assign p_o[6] = ^(d_i & 64'h7CFC0007FFF00000);
    assign p_o[7] = ^(d_i & 64'hF8FFFFF800000000);
endmodule

module hsiao_ecc_syn72 (
    input  wire [63:0] d_i,
    input  wire [7:0]  p_i,
    output wire [7:0]  syn_o
);
    wire [7:0] p_calc;
    hsiao_ecc_enc64 u_enc (.d_i(d_i), .p_o(p_calc));
    assign syn_o = p_i ^ p_calc;
endmodule

module hsiao_ecc_corr72 (
    input  wire [63:0] d_i,
    input  wire [7:0]  p_i,
    input  wire [7:0]  syn_i,
    output wire [63:0] d_corr_o,
    output wire [7:0]  p_corr_o,
    output wire        sec_o,
    output wire        ded_o,
    output reg  [6:0]  err_bit_o
);
    wire syn_nz  = |syn_i;
    wire syn_odd = ^syn_i;
    assign sec_o = syn_nz && syn_odd;
    assign ded_o = syn_nz && !syn_odd;

    assign d_corr_o[ 0] = d_i[ 0] ^ (syn_i == 8'h07);
    assign d_corr_o[ 1] = d_i[ 1] ^ (syn_i == 8'h0B);
    assign d_corr_o[ 2] = d_i[ 2] ^ (syn_i == 8'h0D);
    assign d_corr_o[ 3] = d_i[ 3] ^ (syn_i == 8'h0E);
    assign d_corr_o[ 4] = d_i[ 4] ^ (syn_i == 8'h13);
    assign d_corr_o[ 5] = d_i[ 5] ^ (syn_i == 8'h15);
    assign d_corr_o[ 6] = d_i[ 6] ^ (syn_i == 8'h16);
    assign d_corr_o[ 7] = d_i[ 7] ^ (syn_i == 8'h19);
    assign d_corr_o[ 8] = d_i[ 8] ^ (syn_i == 8'h1A);
    assign d_corr_o[ 9] = d_i[ 9] ^ (syn_i == 8'h1C);
    assign d_corr_o[10] = d_i[10] ^ (syn_i == 8'h23);
    assign d_corr_o[11] = d_i[11] ^ (syn_i == 8'h25);
    assign d_corr_o[12] = d_i[12] ^ (syn_i == 8'h26);
    assign d_corr_o[13] = d_i[13] ^ (syn_i == 8'h29);
    assign d_corr_o[14] = d_i[14] ^ (syn_i == 8'h2A);
    assign d_corr_o[15] = d_i[15] ^ (syn_i == 8'h2C);
    assign d_corr_o[16] = d_i[16] ^ (syn_i == 8'h31);
    assign d_corr_o[17] = d_i[17] ^ (syn_i == 8'h32);
    assign d_corr_o[18] = d_i[18] ^ (syn_i == 8'h34);
    assign d_corr_o[19] = d_i[19] ^ (syn_i == 8'h38);
    assign d_corr_o[20] = d_i[20] ^ (syn_i == 8'h43);
    assign d_corr_o[21] = d_i[21] ^ (syn_i == 8'h45);
    assign d_corr_o[22] = d_i[22] ^ (syn_i == 8'h46);
    assign d_corr_o[23] = d_i[23] ^ (syn_i == 8'h49);
    assign d_corr_o[24] = d_i[24] ^ (syn_i == 8'h4A);
    assign d_corr_o[25] = d_i[25] ^ (syn_i == 8'h4C);
    assign d_corr_o[26] = d_i[26] ^ (syn_i == 8'h51);
    assign d_corr_o[27] = d_i[27] ^ (syn_i == 8'h52);
    assign d_corr_o[28] = d_i[28] ^ (syn_i == 8'h54);
    assign d_corr_o[29] = d_i[29] ^ (syn_i == 8'h58);
    assign d_corr_o[30] = d_i[30] ^ (syn_i == 8'h61);
    assign d_corr_o[31] = d_i[31] ^ (syn_i == 8'h62);
    assign d_corr_o[32] = d_i[32] ^ (syn_i == 8'h64);
    assign d_corr_o[33] = d_i[33] ^ (syn_i == 8'h68);
    assign d_corr_o[34] = d_i[34] ^ (syn_i == 8'h70);
    assign d_corr_o[35] = d_i[35] ^ (syn_i == 8'h83);
    assign d_corr_o[36] = d_i[36] ^ (syn_i == 8'h85);
    assign d_corr_o[37] = d_i[37] ^ (syn_i == 8'h86);
    assign d_corr_o[38] = d_i[38] ^ (syn_i == 8'h89);
    assign d_corr_o[39] = d_i[39] ^ (syn_i == 8'h8A);
    assign d_corr_o[40] = d_i[40] ^ (syn_i == 8'h8C);
    assign d_corr_o[41] = d_i[41] ^ (syn_i == 8'h91);
    assign d_corr_o[42] = d_i[42] ^ (syn_i == 8'h92);
    assign d_corr_o[43] = d_i[43] ^ (syn_i == 8'h94);
    assign d_corr_o[44] = d_i[44] ^ (syn_i == 8'h98);
    assign d_corr_o[45] = d_i[45] ^ (syn_i == 8'hA1);
    assign d_corr_o[46] = d_i[46] ^ (syn_i == 8'hA2);
    assign d_corr_o[47] = d_i[47] ^ (syn_i == 8'hA4);
    assign d_corr_o[48] = d_i[48] ^ (syn_i == 8'hA8);
    assign d_corr_o[49] = d_i[49] ^ (syn_i == 8'hB0);
    assign d_corr_o[50] = d_i[50] ^ (syn_i == 8'hC1);
    assign d_corr_o[51] = d_i[51] ^ (syn_i == 8'hC2);
    assign d_corr_o[52] = d_i[52] ^ (syn_i == 8'hC4);
    assign d_corr_o[53] = d_i[53] ^ (syn_i == 8'hC8);
    assign d_corr_o[54] = d_i[54] ^ (syn_i == 8'hD0);
    assign d_corr_o[55] = d_i[55] ^ (syn_i == 8'hE0);
    assign d_corr_o[56] = d_i[56] ^ (syn_i == 8'h1F);
    assign d_corr_o[57] = d_i[57] ^ (syn_i == 8'h3E);
    assign d_corr_o[58] = d_i[58] ^ (syn_i == 8'h7C);
    assign d_corr_o[59] = d_i[59] ^ (syn_i == 8'hF8);
    assign d_corr_o[60] = d_i[60] ^ (syn_i == 8'hF1);
    assign d_corr_o[61] = d_i[61] ^ (syn_i == 8'hE3);
    assign d_corr_o[62] = d_i[62] ^ (syn_i == 8'hC7);
    assign d_corr_o[63] = d_i[63] ^ (syn_i == 8'h8F);

    assign p_corr_o[0] = p_i[0] ^ (syn_i == 8'h01);
    assign p_corr_o[1] = p_i[1] ^ (syn_i == 8'h02);
    assign p_corr_o[2] = p_i[2] ^ (syn_i == 8'h04);
    assign p_corr_o[3] = p_i[3] ^ (syn_i == 8'h08);
    assign p_corr_o[4] = p_i[4] ^ (syn_i == 8'h10);
    assign p_corr_o[5] = p_i[5] ^ (syn_i == 8'h20);
    assign p_corr_o[6] = p_i[6] ^ (syn_i == 8'h40);
    assign p_corr_o[7] = p_i[7] ^ (syn_i == 8'h80);

    always @* begin
        case (syn_i)
            8'h07: err_bit_o = 7'd0;
            8'h0B: err_bit_o = 7'd1;
            8'h0D: err_bit_o = 7'd2;
            8'h0E: err_bit_o = 7'd3;
            8'h13: err_bit_o = 7'd4;
            8'h15: err_bit_o = 7'd5;
            8'h16: err_bit_o = 7'd6;
            8'h19: err_bit_o = 7'd7;
            8'h1A: err_bit_o = 7'd8;
            8'h1C: err_bit_o = 7'd9;
            8'h23: err_bit_o = 7'd10;
            8'h25: err_bit_o = 7'd11;
            8'h26: err_bit_o = 7'd12;
            8'h29: err_bit_o = 7'd13;
            8'h2A: err_bit_o = 7'd14;
            8'h2C: err_bit_o = 7'd15;
            8'h31: err_bit_o = 7'd16;
            8'h32: err_bit_o = 7'd17;
            8'h34: err_bit_o = 7'd18;
            8'h38: err_bit_o = 7'd19;
            8'h43: err_bit_o = 7'd20;
            8'h45: err_bit_o = 7'd21;
            8'h46: err_bit_o = 7'd22;
            8'h49: err_bit_o = 7'd23;
            8'h4A: err_bit_o = 7'd24;
            8'h4C: err_bit_o = 7'd25;
            8'h51: err_bit_o = 7'd26;
            8'h52: err_bit_o = 7'd27;
            8'h54: err_bit_o = 7'd28;
            8'h58: err_bit_o = 7'd29;
            8'h61: err_bit_o = 7'd30;
            8'h62: err_bit_o = 7'd31;
            8'h64: err_bit_o = 7'd32;
            8'h68: err_bit_o = 7'd33;
            8'h70: err_bit_o = 7'd34;
            8'h83: err_bit_o = 7'd35;
            8'h85: err_bit_o = 7'd36;
            8'h86: err_bit_o = 7'd37;
            8'h89: err_bit_o = 7'd38;
            8'h8A: err_bit_o = 7'd39;
            8'h8C: err_bit_o = 7'd40;
            8'h91: err_bit_o = 7'd41;
            8'h92: err_bit_o = 7'd42;
            8'h94: err_bit_o = 7'd43;
            8'h98: err_bit_o = 7'd44;
            8'hA1: err_bit_o = 7'd45;
            8'hA2: err_bit_o = 7'd46;
            8'hA4: err_bit_o = 7'd47;
            8'hA8: err_bit_o = 7'd48;
            8'hB0: err_bit_o = 7'd49;
            8'hC1: err_bit_o = 7'd50;
            8'hC2: err_bit_o = 7'd51;
            8'hC4: err_bit_o = 7'd52;
            8'hC8: err_bit_o = 7'd53;
            8'hD0: err_bit_o = 7'd54;
            8'hE0: err_bit_o = 7'd55;
            8'h1F: err_bit_o = 7'd56;
            8'h3E: err_bit_o = 7'd57;
            8'h7C: err_bit_o = 7'd58;
            8'hF8: err_bit_o = 7'd59;
            8'hF1: err_bit_o = 7'd60;
            8'hE3: err_bit_o = 7'd61;
            8'hC7: err_bit_o = 7'd62;
            8'h8F: err_bit_o = 7'd63;
            8'h01: err_bit_o = 7'd64;
            8'h02: err_bit_o = 7'd65;
            8'h04: err_bit_o = 7'd66;
            8'h08: err_bit_o = 7'd67;
            8'h10: err_bit_o = 7'd68;
            8'h20: err_bit_o = 7'd69;
            8'h40: err_bit_o = 7'd70;
            8'h80: err_bit_o = 7'd71;
            default: err_bit_o = 7'd127;
        endcase
    end
endmodule

// 2-LUT6 Shannon cofactor decoder (8-bit syndrome -> 7-bit err_bit + 9-bit chip_mask)
// Explicit LUT6 primitives under synthesis avoid MUXF7/MUXF8 packer trees and guarantee exact 2-LUT6 depth.
module hsiao_err_bit_chip_2lut (
    input  wire [7:0] syn_i,
    output wire [6:0] err_bit_o,
    output wire [8:0] chip_mask_o
);
`ifdef __ICARUS__
    wire err_bit_b0_q0 = (64'hFFEDFBB77BB6DF6D >> syn_i[5:0]) & 1'b1;
    wire err_bit_b0_q1 = (64'hEFFEFFEDFFEDFBB6 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b0_q2 = (64'hFFFFFEFBFEFBEDDF >> syn_i[5:0]) & 1'b1;
    wire err_bit_b0_q3 = (64'hFFFDFFFFFFFEFF6D >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[0] = syn_i[7] ? (syn_i[6] ? err_bit_b0_q3 : err_bit_b0_q2) : (syn_i[6] ? err_bit_b0_q1 : err_bit_b0_q0);
    wire err_bit_b1_q0 = (64'hBFF9FDBE6BD6F779 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b1_q1 = (64'hFFFFFEEFFEEFEBD7 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b1_q2 = (64'hFFFEFEFDFEFDEF9F >> syn_i[5:0]) & 1'b1;
    wire err_bit_b1_q3 = (64'hFFFDFFF7FFFFFEEF >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[1] = syn_i[7] ? (syn_i[6] ? err_bit_b1_q3 : err_bit_b1_q2) : (syn_i[6] ? err_bit_b1_q1 : err_bit_b1_q0);
    wire err_bit_b2_q0 = (64'hBEE9FFD76BFF9669 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b2_q1 = (64'hEFFEFEEFFFF9EBFF >> syn_i[5:0]) & 1'b1;
    wire err_bit_b2_q2 = (64'hFFFEFEFFFFE9EFF7 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b2_q3 = (64'hFEFFFFFFFFFFFFF9 >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[2] = syn_i[7] ? (syn_i[6] ? err_bit_b2_q3 : err_bit_b2_q2) : (syn_i[6] ? err_bit_b2_q1 : err_bit_b2_q0);
    wire err_bit_b3_q0 = (64'hFEE9FFFEFD969669 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b3_q1 = (64'hFFFEFEEFFFFFFD96 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b3_q2 = (64'hFFFEFEFFFFFFF996 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b3_q3 = (64'hFFFFFFFEFFFEFEE9 >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[3] = syn_i[7] ? (syn_i[6] ? err_bit_b3_q3 : err_bit_b3_q2) : (syn_i[6] ? err_bit_b3_q1 : err_bit_b3_q0);
    wire err_bit_b4_q0 = (64'hFFFFE996E9969669 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b4_q1 = (64'hFFFEFEEFFFFFFFFE >> syn_i[5:0]) & 1'b1;
    wire err_bit_b4_q2 = (64'hFFFFFFE9FEE9E996 >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[4] = syn_i[7] ? (syn_i[6] ? 1'b1 : err_bit_b4_q2) : (syn_i[6] ? err_bit_b4_q1 : err_bit_b4_q0);
    wire err_bit_b5_q0 = (64'hFEE9E996E9969669 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b5_q1 = (64'hFFFFFFF9FEE9E996 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b5_q2 = (64'hFFFFFFFFFFFFFFFE >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[5] = syn_i[7] ? (syn_i[6] ? 1'b1 : err_bit_b5_q2) : (syn_i[6] ? err_bit_b5_q1 : err_bit_b5_q0);
    wire err_bit_b6_q0 = (64'hBEE9E9976997977F >> syn_i[5:0]) & 1'b1;
    wire err_bit_b6_q1 = (64'hEFFEFEE9FEE9E997 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b6_q2 = (64'hFFFEFEE9FEE96997 >> syn_i[5:0]) & 1'b1;
    wire err_bit_b6_q3 = (64'hFEFDFFF6FFFEFE69 >> syn_i[5:0]) & 1'b1;
    assign err_bit_o[6] = syn_i[7] ? (syn_i[6] ? err_bit_b6_q3 : err_bit_b6_q2) : (syn_i[6] ? err_bit_b6_q1 : err_bit_b6_q0);
    wire chip_mask_b0_q0 = (64'h0000000002686880 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[0] = syn_i[7] ? (syn_i[6] ? 1'b0 : 1'b0) : (syn_i[6] ? 1'b0 : chip_mask_b0_q0);
    wire chip_mask_b1_q0 = (64'h0000166814000000 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[1] = syn_i[7] ? (syn_i[6] ? 1'b0 : 1'b0) : (syn_i[6] ? 1'b0 : chip_mask_b1_q0);
    wire chip_mask_b2_q0 = (64'h0116000000000000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b2_q1 = (64'h0000000000000268 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[2] = syn_i[7] ? (syn_i[6] ? 1'b0 : 1'b0) : (syn_i[6] ? chip_mask_b2_q1 : chip_mask_b2_q0);
    wire chip_mask_b3_q1 = (64'h0000000601161400 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[3] = syn_i[7] ? (syn_i[6] ? 1'b0 : 1'b0) : (syn_i[6] ? chip_mask_b3_q1 : 1'b0);
    wire chip_mask_b4_q1 = (64'h0001011000000000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b4_q2 = (64'h0000000000000668 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[4] = syn_i[7] ? (syn_i[6] ? 1'b0 : chip_mask_b4_q2) : (syn_i[6] ? chip_mask_b4_q1 : 1'b0);
    wire chip_mask_b5_q2 = (64'h0000001601161000 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[5] = syn_i[7] ? (syn_i[6] ? 1'b0 : chip_mask_b5_q2) : (syn_i[6] ? 1'b0 : 1'b0);
    wire chip_mask_b6_q2 = (64'h0001010000000000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b6_q3 = (64'h0000000100010116 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[6] = syn_i[7] ? (syn_i[6] ? chip_mask_b6_q3 : chip_mask_b6_q2) : (syn_i[6] ? 1'b0 : 1'b0);
    wire chip_mask_b7_q0 = (64'h4000000080000000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b7_q1 = (64'h1000000000000000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b7_q2 = (64'h0000000000008000 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b7_q3 = (64'h0102000800000080 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[7] = syn_i[7] ? (syn_i[6] ? chip_mask_b7_q3 : chip_mask_b7_q2) : (syn_i[6] ? chip_mask_b7_q1 : chip_mask_b7_q0);
    wire chip_mask_b8_q0 = (64'h0000000100010116 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b8_q1 = (64'h0000000000000001 >> syn_i[5:0]) & 1'b1;
    wire chip_mask_b8_q2 = (64'h0000000000000001 >> syn_i[5:0]) & 1'b1;
    assign chip_mask_o[8] = syn_i[7] ? (syn_i[6] ? 1'b0 : chip_mask_b8_q2) : (syn_i[6] ? chip_mask_b8_q1 : chip_mask_b8_q0);
`else
    wire err_bit_b0_q0;
    LUT6 #(.INIT(64'hFFEDFBB77BB6DF6D)) u_err_bit_b0_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b0_q0)
    );
    wire err_bit_b0_q1;
    LUT6 #(.INIT(64'hEFFEFFEDFFEDFBB6)) u_err_bit_b0_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b0_q1)
    );
    wire err_bit_b0_q2;
    LUT6 #(.INIT(64'hFFFFFEFBFEFBEDDF)) u_err_bit_b0_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b0_q2)
    );
    wire err_bit_b0_q3;
    LUT6 #(.INIT(64'hFFFDFFFFFFFEFF6D)) u_err_bit_b0_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b0_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b0_mux (
        .I0(err_bit_b0_q0), .I1(err_bit_b0_q1), .I2(err_bit_b0_q2), .I3(err_bit_b0_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[0])
    );
    wire err_bit_b1_q0;
    LUT6 #(.INIT(64'hBFF9FDBE6BD6F779)) u_err_bit_b1_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b1_q0)
    );
    wire err_bit_b1_q1;
    LUT6 #(.INIT(64'hFFFFFEEFFEEFEBD7)) u_err_bit_b1_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b1_q1)
    );
    wire err_bit_b1_q2;
    LUT6 #(.INIT(64'hFFFEFEFDFEFDEF9F)) u_err_bit_b1_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b1_q2)
    );
    wire err_bit_b1_q3;
    LUT6 #(.INIT(64'hFFFDFFF7FFFFFEEF)) u_err_bit_b1_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b1_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b1_mux (
        .I0(err_bit_b1_q0), .I1(err_bit_b1_q1), .I2(err_bit_b1_q2), .I3(err_bit_b1_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[1])
    );
    wire err_bit_b2_q0;
    LUT6 #(.INIT(64'hBEE9FFD76BFF9669)) u_err_bit_b2_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b2_q0)
    );
    wire err_bit_b2_q1;
    LUT6 #(.INIT(64'hEFFEFEEFFFF9EBFF)) u_err_bit_b2_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b2_q1)
    );
    wire err_bit_b2_q2;
    LUT6 #(.INIT(64'hFFFEFEFFFFE9EFF7)) u_err_bit_b2_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b2_q2)
    );
    wire err_bit_b2_q3;
    LUT6 #(.INIT(64'hFEFFFFFFFFFFFFF9)) u_err_bit_b2_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b2_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b2_mux (
        .I0(err_bit_b2_q0), .I1(err_bit_b2_q1), .I2(err_bit_b2_q2), .I3(err_bit_b2_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[2])
    );
    wire err_bit_b3_q0;
    LUT6 #(.INIT(64'hFEE9FFFEFD969669)) u_err_bit_b3_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b3_q0)
    );
    wire err_bit_b3_q1;
    LUT6 #(.INIT(64'hFFFEFEEFFFFFFD96)) u_err_bit_b3_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b3_q1)
    );
    wire err_bit_b3_q2;
    LUT6 #(.INIT(64'hFFFEFEFFFFFFF996)) u_err_bit_b3_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b3_q2)
    );
    wire err_bit_b3_q3;
    LUT6 #(.INIT(64'hFFFFFFFEFFFEFEE9)) u_err_bit_b3_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b3_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b3_mux (
        .I0(err_bit_b3_q0), .I1(err_bit_b3_q1), .I2(err_bit_b3_q2), .I3(err_bit_b3_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[3])
    );
    wire err_bit_b4_q0;
    LUT6 #(.INIT(64'hFFFFE996E9969669)) u_err_bit_b4_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b4_q0)
    );
    wire err_bit_b4_q1;
    LUT6 #(.INIT(64'hFFFEFEEFFFFFFFFE)) u_err_bit_b4_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b4_q1)
    );
    wire err_bit_b4_q2;
    LUT6 #(.INIT(64'hFFFFFFE9FEE9E996)) u_err_bit_b4_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b4_q2)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b4_mux (
        .I0(err_bit_b4_q0), .I1(err_bit_b4_q1), .I2(err_bit_b4_q2), .I3(1'b1),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[4])
    );
    wire err_bit_b5_q0;
    LUT6 #(.INIT(64'hFEE9E996E9969669)) u_err_bit_b5_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b5_q0)
    );
    wire err_bit_b5_q1;
    LUT6 #(.INIT(64'hFFFFFFF9FEE9E996)) u_err_bit_b5_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b5_q1)
    );
    wire err_bit_b5_q2;
    LUT6 #(.INIT(64'hFFFFFFFFFFFFFFFE)) u_err_bit_b5_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b5_q2)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b5_mux (
        .I0(err_bit_b5_q0), .I1(err_bit_b5_q1), .I2(err_bit_b5_q2), .I3(1'b1),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[5])
    );
    wire err_bit_b6_q0;
    LUT6 #(.INIT(64'hBEE9E9976997977F)) u_err_bit_b6_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b6_q0)
    );
    wire err_bit_b6_q1;
    LUT6 #(.INIT(64'hEFFEFEE9FEE9E997)) u_err_bit_b6_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b6_q1)
    );
    wire err_bit_b6_q2;
    LUT6 #(.INIT(64'hFFFEFEE9FEE96997)) u_err_bit_b6_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b6_q2)
    );
    wire err_bit_b6_q3;
    LUT6 #(.INIT(64'hFEFDFFF6FFFEFE69)) u_err_bit_b6_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(err_bit_b6_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_err_bit_b6_mux (
        .I0(err_bit_b6_q0), .I1(err_bit_b6_q1), .I2(err_bit_b6_q2), .I3(err_bit_b6_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(err_bit_o[6])
    );
    wire chip_mask_b0_q0;
    LUT6 #(.INIT(64'h0000000002686880)) u_chip_mask_b0_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b0_q0)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b0_mux (
        .I0(chip_mask_b0_q0), .I1(1'b0), .I2(1'b0), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[0])
    );
    wire chip_mask_b1_q0;
    LUT6 #(.INIT(64'h0000166814000000)) u_chip_mask_b1_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b1_q0)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b1_mux (
        .I0(chip_mask_b1_q0), .I1(1'b0), .I2(1'b0), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[1])
    );
    wire chip_mask_b2_q0;
    LUT6 #(.INIT(64'h0116000000000000)) u_chip_mask_b2_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b2_q0)
    );
    wire chip_mask_b2_q1;
    LUT6 #(.INIT(64'h0000000000000268)) u_chip_mask_b2_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b2_q1)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b2_mux (
        .I0(chip_mask_b2_q0), .I1(chip_mask_b2_q1), .I2(1'b0), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[2])
    );
    wire chip_mask_b3_q1;
    LUT6 #(.INIT(64'h0000000601161400)) u_chip_mask_b3_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b3_q1)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b3_mux (
        .I0(1'b0), .I1(chip_mask_b3_q1), .I2(1'b0), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[3])
    );
    wire chip_mask_b4_q1;
    LUT6 #(.INIT(64'h0001011000000000)) u_chip_mask_b4_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b4_q1)
    );
    wire chip_mask_b4_q2;
    LUT6 #(.INIT(64'h0000000000000668)) u_chip_mask_b4_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b4_q2)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b4_mux (
        .I0(1'b0), .I1(chip_mask_b4_q1), .I2(chip_mask_b4_q2), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[4])
    );
    wire chip_mask_b5_q2;
    LUT6 #(.INIT(64'h0000001601161000)) u_chip_mask_b5_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b5_q2)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b5_mux (
        .I0(1'b0), .I1(1'b0), .I2(chip_mask_b5_q2), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[5])
    );
    wire chip_mask_b6_q2;
    LUT6 #(.INIT(64'h0001010000000000)) u_chip_mask_b6_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b6_q2)
    );
    wire chip_mask_b6_q3;
    LUT6 #(.INIT(64'h0000000100010116)) u_chip_mask_b6_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b6_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b6_mux (
        .I0(1'b0), .I1(1'b0), .I2(chip_mask_b6_q2), .I3(chip_mask_b6_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[6])
    );
    wire chip_mask_b7_q0;
    LUT6 #(.INIT(64'h4000000080000000)) u_chip_mask_b7_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b7_q0)
    );
    wire chip_mask_b7_q1;
    LUT6 #(.INIT(64'h1000000000000000)) u_chip_mask_b7_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b7_q1)
    );
    wire chip_mask_b7_q2;
    LUT6 #(.INIT(64'h0000000000008000)) u_chip_mask_b7_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b7_q2)
    );
    wire chip_mask_b7_q3;
    LUT6 #(.INIT(64'h0102000800000080)) u_chip_mask_b7_q3 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b7_q3)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b7_mux (
        .I0(chip_mask_b7_q0), .I1(chip_mask_b7_q1), .I2(chip_mask_b7_q2), .I3(chip_mask_b7_q3),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[7])
    );
    wire chip_mask_b8_q0;
    LUT6 #(.INIT(64'h0000000100010116)) u_chip_mask_b8_q0 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b8_q0)
    );
    wire chip_mask_b8_q1;
    LUT6 #(.INIT(64'h0000000000000001)) u_chip_mask_b8_q1 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b8_q1)
    );
    wire chip_mask_b8_q2;
    LUT6 #(.INIT(64'h0000000000000001)) u_chip_mask_b8_q2 (
        .I0(syn_i[0]), .I1(syn_i[1]), .I2(syn_i[2]),
        .I3(syn_i[3]), .I4(syn_i[4]), .I5(syn_i[5]), .O(chip_mask_b8_q2)
    );
    LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_chip_mask_b8_mux (
        .I0(chip_mask_b8_q0), .I1(chip_mask_b8_q1), .I2(chip_mask_b8_q2), .I3(1'b0),
        .I4(syn_i[6]), .I5(syn_i[7]), .O(chip_mask_o[8])
    );
`endif
endmodule

`default_nettype wire
