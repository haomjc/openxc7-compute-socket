`default_nettype none
`timescale 1ps / 1ps

// Compute Socket v2 - In-Order Tag-Tracking Round-Robin 512-bit DDR3 Arbiter
//   - N_MASTERS == 1: zero-LUT direct wire bypass.
//   - N_MASTERS >= 2: round-robin request grant + separate 32-deep pure-FF
//     read/write owner ring FIFOs (0 RAM32M, 0 SRL).
module socket_v2_mem_arb #(
    parameter integer N_MASTERS = 2,
    parameter integer ID_W      = (N_MASTERS <= 2) ? 1 : 2,
    parameter integer FIFO_LOG2 = 5
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // Upstream compute-slot masters (packed least-significant master = 0)
    input  wire [N_MASTERS-1:0]         i_req_valid,
    input  wire [N_MASTERS-1:0]         i_req_we,
    input  wire [25*N_MASTERS-1:0]      i_req_addr,
    input  wire [512*N_MASTERS-1:0]     i_req_wdata,
    output wire [N_MASTERS-1:0]         o_req_ready,
    output wire [N_MASTERS-1:0]         o_wr_done,
    output wire [N_MASTERS-1:0]         o_rd_valid,
    output wire [512*N_MASTERS-1:0]     o_rd_data,
    input  wire [N_MASTERS-1:0]         i_rd_ready,

    // Downstream single native 512-bit ECC DDR3 port (compute_socket_mem_cdc)
    output wire                         o_ds_req_valid,
    output wire                         o_ds_req_we,
    output wire [24:0]                  o_ds_req_addr,
    output wire [511:0]                 o_ds_req_wdata,
    input  wire                         i_ds_req_ready,
    input  wire                         i_ds_wr_done,
    input  wire                         i_ds_rd_valid,
    input  wire [511:0]                 i_ds_rd_data,
    output wire                         o_ds_rd_ready
);
    localparam integer FIFO_DEPTH = (1 << FIFO_LOG2);

    generate
        if (N_MASTERS == 1) begin : g_bypass
            assign o_ds_req_valid = i_req_valid[0];
            assign o_ds_req_we    = i_req_we[0];
            assign o_ds_req_addr  = i_req_addr[24:0];
            assign o_ds_req_wdata = i_req_wdata[511:0];
            assign o_req_ready[0] = i_ds_req_ready;
            assign o_wr_done[0]   = i_ds_wr_done;
            assign o_rd_valid[0]  = i_ds_rd_valid;
            assign o_rd_data      = i_ds_rd_data;
            assign o_ds_rd_ready  = i_rd_ready[0];
        end else begin : g_arb
            reg [ID_W-1:0] rr_ptr_q;

            (* ram_style = "registers" *) reg [ID_W-1:0] rd_owner_fifo [0:FIFO_DEPTH-1];
            reg [FIFO_LOG2-1:0] rd_wr_ptr_q;
            reg [FIFO_LOG2-1:0] rd_rd_ptr_q;
            reg [FIFO_LOG2:0]   rd_cnt_q;

            (* ram_style = "registers" *) reg [ID_W-1:0] wr_owner_fifo [0:FIFO_DEPTH-1];
            reg [FIFO_LOG2-1:0] wr_wr_ptr_q;
            reg [FIFO_LOG2-1:0] wr_rd_ptr_q;
            reg [FIFO_LOG2:0]   wr_cnt_q;

            wire rd_fifo_full  = (rd_cnt_q == FIFO_DEPTH[FIFO_LOG2:0]);
            wire wr_fifo_full  = (wr_cnt_q == FIFO_DEPTH[FIFO_LOG2:0]);
            wire rd_fifo_empty = (rd_cnt_q == {(FIFO_LOG2+1){1'b0}});
            wire wr_fifo_empty = (wr_cnt_q == {(FIFO_LOG2+1){1'b0}});

            // Determine eligibility per master (block if target response FIFO is full)
            reg [N_MASTERS-1:0] elig;
            integer em;
            always @* begin
                for (em = 0; em < N_MASTERS; em = em + 1) begin
                    elig[em] = i_req_valid[em] && (i_req_we[em] ? !wr_fifo_full : !rd_fifo_full);
                end
            end

            // Strict round-robin selection starting at rr_ptr_q
            reg            grant_vld;
            reg [ID_W-1:0] grant_id;
            integer off, cand;
            always @* begin
                grant_vld = 1'b0;
                grant_id  = {ID_W{1'b0}};
                for (off = 0; off < N_MASTERS; off = off + 1) begin
                    cand = rr_ptr_q + off;
                    if (cand >= N_MASTERS)
                        cand = cand - N_MASTERS;
                    if (!grant_vld && elig[cand]) begin
                        grant_vld = 1'b1;
                        grant_id  = cand[ID_W-1:0];
                    end
                end
            end

            assign o_ds_req_valid = grant_vld;
            assign o_ds_req_we    = grant_vld ? i_req_we[grant_id] : 1'b0;
            assign o_ds_req_addr  = grant_vld ? i_req_addr[25*grant_id +: 25] : 25'd0;
            assign o_ds_req_wdata = grant_vld ? i_req_wdata[512*grant_id +: 512] : 512'd0;

            genvar gm;
            for (gm = 0; gm < N_MASTERS; gm = gm + 1) begin : g_req_rdy
                assign o_req_ready[gm] = i_ds_req_ready && grant_vld && (grant_id == gm[ID_W-1:0]);
                assign o_rd_data[512*gm +: 512] = i_ds_rd_data;
            end

            wire req_fire = grant_vld && i_ds_req_ready;
            wire rd_push  = req_fire && !o_ds_req_we;
            wire wr_push  = req_fire &&  o_ds_req_we;

            wire [ID_W-1:0] rd_head_id = rd_owner_fifo[rd_rd_ptr_q];
            wire [ID_W-1:0] wr_head_id = wr_owner_fifo[wr_rd_ptr_q];

            assign o_ds_rd_ready = !rd_fifo_empty ? i_rd_ready[rd_head_id] : 1'b0;

            wire rd_pop = i_ds_rd_valid && o_ds_rd_ready && !rd_fifo_empty;
            wire wr_pop = i_ds_wr_done && !wr_fifo_empty;

            reg [N_MASTERS-1:0] rd_valid_mux;
            reg [N_MASTERS-1:0] wr_done_mux;
            integer rm;
            always @* begin
                rd_valid_mux = {N_MASTERS{1'b0}};
                wr_done_mux  = {N_MASTERS{1'b0}};
                if (i_ds_rd_valid && !rd_fifo_empty)
                    rd_valid_mux[rd_head_id] = 1'b1;
                if (i_ds_wr_done && !wr_fifo_empty)
                    wr_done_mux[wr_head_id] = 1'b1;
            end
            assign o_rd_valid = rd_valid_mux;
            assign o_wr_done  = wr_done_mux;

            integer fi;
            always @(posedge clk) begin
                if (!rst_n) begin
                    rr_ptr_q    <= {ID_W{1'b0}};
                    rd_wr_ptr_q <= {FIFO_LOG2{1'b0}};
                    rd_rd_ptr_q <= {FIFO_LOG2{1'b0}};
                    rd_cnt_q    <= {(FIFO_LOG2+1){1'b0}};
                    wr_wr_ptr_q <= {FIFO_LOG2{1'b0}};
                    wr_rd_ptr_q <= {FIFO_LOG2{1'b0}};
                    wr_cnt_q    <= {(FIFO_LOG2+1){1'b0}};
                    for (fi = 0; fi < FIFO_DEPTH; fi = fi + 1) begin
                        rd_owner_fifo[fi] <= {ID_W{1'b0}};
                        wr_owner_fifo[fi] <= {ID_W{1'b0}};
                    end
                end else begin
                    if (req_fire) begin
                        if (grant_id == (N_MASTERS - 1))
                            rr_ptr_q <= {ID_W{1'b0}};
                        else
                            rr_ptr_q <= grant_id + {{(ID_W-1){1'b0}}, 1'b1};
                    end

                    if (rd_push) begin
                        rd_owner_fifo[rd_wr_ptr_q] <= grant_id;
                        rd_wr_ptr_q <= rd_wr_ptr_q + {{(FIFO_LOG2-1){1'b0}}, 1'b1};
                    end
                    if (rd_pop)
                        rd_rd_ptr_q <= rd_rd_ptr_q + {{(FIFO_LOG2-1){1'b0}}, 1'b1};
                    case ({rd_push, rd_pop})
                        2'b10:   rd_cnt_q <= rd_cnt_q + {{FIFO_LOG2{1'b0}}, 1'b1};
                        2'b01:   rd_cnt_q <= rd_cnt_q - {{FIFO_LOG2{1'b0}}, 1'b1};
                        default: ;
                    endcase

                    if (wr_push) begin
                        wr_owner_fifo[wr_wr_ptr_q] <= grant_id;
                        wr_wr_ptr_q <= wr_wr_ptr_q + {{(FIFO_LOG2-1){1'b0}}, 1'b1};
                    end
                    if (wr_pop)
                        wr_rd_ptr_q <= wr_rd_ptr_q + {{(FIFO_LOG2-1){1'b0}}, 1'b1};
                    case ({wr_push, wr_pop})
                        2'b10:   wr_cnt_q <= wr_cnt_q + {{FIFO_LOG2{1'b0}}, 1'b1};
                        2'b01:   wr_cnt_q <= wr_cnt_q - {{FIFO_LOG2{1'b0}}, 1'b1};
                        default: ;
                    endcase
                end
            end
        end
    endgenerate
endmodule
`default_nettype wire
