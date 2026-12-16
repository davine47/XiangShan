// =============================================================================
// Module      : l1i_32k_rvi
// Description : 32 KiB 4-Way Single-Bank Pure 32-bit RVI L1 Instruction Cache
//               - Geometry : 128 Sets x 4 Ways x 64B (16 x 32-bit RVI insns)
//               - Single-Port Access arbitrated by tc_512_rvi (Demand > Shadow PF)
//               - 4-Entry Non-Blocking MSHR (deduplicates outstanding line misses)
//               - 1-Cycle FENCE.I tag invalidation
//               - Standard Ready/Valid 64B L2 Refill Interface
// Target      : 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module l1i_32k_rvi
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned SETS      = 128,
  parameter int unsigned WAYS      = 4,
  parameter int unsigned MSHR_NUM  = 4
) (
  input  logic                      clk,
  input  logic                      rst_n,

  input  logic                      fence_i_i,

  // Single-Bank Fetch / Prefetch Request (from tc_512_rvi arbiter + ITLB)
  input  logic                      req_valid_i,
  input  logic                      req_is_pf_i,
  input  logic [RVI_WORD_PC_W-1:0]  req_paddr_w_i,     // Physical word address (pc_w)
  input  logic [RVI_WORD_PC_W-1:0]  req_vaddr_w_i,     // Virtual word address (for predecode)
  input  fe_ckpt_t                  req_ckpt_i,
  input  logic [RVI_WORD_PC_W-1:0]  req_pred_next_w_i,
  input  logic [5:0]                req_ftq_idx_i,

  // 16-Lane Pure-RVI Line Response (to Predecode & 16-Wide Decoder)
  output logic                      resp_valid_o,
  output logic [RVI_WORD_PC_W-1:0]  resp_pc_w_o,
  output logic [15:0][31:0]         resp_insns_o,
  output fe_ckpt_t                  resp_ckpt_o,
  output logic [RVI_WORD_PC_W-1:0]  resp_pred_next_w_o,
  output logic [5:0]                resp_ftq_idx_o,
  output logic                      resp_miss_stall_o,

  // Downstream L2 64B Line Refill Port (Ready/Valid)
  output logic                      l2_req_valid_o,
  input  logic                      l2_req_ready_i,
  output logic [RVI_WORD_PC_W-5:0]  l2_req_line_addr_o, // 64B line address = paddr_w[61:4]
  output logic                      l2_req_is_pf_o,

  input  logic                      l2_resp_valid_i,
  input  logic [RVI_WORD_PC_W-5:0]  l2_resp_line_addr_i,
  input  logic [15:0][31:0]         l2_resp_data_i,

  // Telemetry
  output logic [31:0]               cnt_l1i_hit_o,
  output logic [31:0]               cnt_l1i_miss_o,
  output logic [31:0]               cnt_l1i_pf_fill_o
);

  // 64B line = 16 RVI words -> word offset [3:0], set index [10:4] (7b), tag [61:11] (51b)
  localparam int unsigned LINE_ADDR_W = RVI_WORD_PC_W - 4; // 58 bits
  localparam int unsigned IDX_W       = $clog2(SETS);      // 7 bits
  localparam int unsigned TAG_W       = 24;                // Compact physical tag [34:11]

  logic                tag_valid_q [0:SETS-1][0:WAYS-1];
  logic [TAG_W-1:0]    tag_mem_q   [0:SETS-1][0:WAYS-1];
  logic [15:0][31:0]   data_mem_q  [0:SETS-1][0:WAYS-1];
  logic [1:0]          repl_way_q  [0:SETS-1];

  // 4-Entry MSHR
  typedef struct packed {
    logic                    valid;
    logic                    sent;
    logic                    is_pf;
    logic [LINE_ADDR_W-1:0]  line_addr;
    logic [RVI_WORD_PC_W-1:0] vaddr_w;
    fe_ckpt_t                ckpt;
    logic [RVI_WORD_PC_W-1:0] pred_next_w;
    logic [5:0]              ftq_idx;
  } mshr_entry_t;

  mshr_entry_t mshr_q [0:MSHR_NUM-1];

  // S0 -> S1 Lookup Pipeline
  logic [LINE_ADDR_W-1:0] req_line_addr;
  logic [IDX_W-1:0]       req_idx;
  logic [TAG_W-1:0]       req_tag;

  assign req_line_addr = req_paddr_w_i[RVI_WORD_PC_W-1:4];
  assign req_idx       = req_line_addr[IDX_W-1:0];
  assign req_tag       = req_line_addr[IDX_W +: TAG_W];

  logic              hit_comb;
  logic [1:0]        hit_way_comb;
  logic [15:0][31:0] hit_data_comb;

  always_comb begin
    hit_comb      = 1'b0;
    hit_way_comb  = 2'd0;
    hit_data_comb = '0;
    for (int w = 0; w < WAYS; w++) begin
      if (tag_valid_q[req_idx][w] && (tag_mem_q[req_idx][w] == req_tag)) begin
        hit_comb      = 1'b1;
        hit_way_comb  = w[1:0];
        hit_data_comb = data_mem_q[req_idx][w];
      end
    end
  end

  // Check MSHR hit / free slot
  logic       mshr_hit_comb;
  logic       mshr_has_free;
  logic [1:0] mshr_free_idx;
  logic       mshr_has_unsent;
  logic [1:0] mshr_send_idx;

  always_comb begin
    mshr_hit_comb   = 1'b0;
    mshr_has_free   = 1'b0;
    mshr_free_idx   = 2'd0;
    mshr_has_unsent = 1'b0;
    mshr_send_idx   = 2'd0;

    for (int m = MSHR_NUM-1; m >= 0; m--) begin
      if (mshr_q[m].valid && (mshr_q[m].line_addr == req_line_addr)) begin
        mshr_hit_comb = 1'b1;
      end
      if (!mshr_q[m].valid) begin
        mshr_has_free = 1'b1;
        mshr_free_idx = m[1:0];
      end
      if (mshr_q[m].valid && !mshr_q[m].sent) begin
        mshr_has_unsent = 1'b1;
        mshr_send_idx   = m[1:0];
      end
    end
  end

  assign l2_req_valid_o     = mshr_has_unsent;
  assign l2_req_line_addr_o = mshr_q[mshr_send_idx].line_addr;
  assign l2_req_is_pf_o     = mshr_q[mshr_send_idx].is_pf;
  assign resp_miss_stall_o  = req_valid_i && !req_is_pf_i && !hit_comb;

  // Registered 1-cycle Response (Hit or L2 Refill Bypass)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      resp_valid_o       <= 1'b0;
      resp_pc_w_o        <= '0;
      resp_insns_o       <= '0;
      resp_ckpt_o        <= '0;
      resp_pred_next_w_o <= '0;
      resp_ftq_idx_o     <= 6'd0;
      cnt_l1i_hit_o      <= 32'd0;
      cnt_l1i_miss_o     <= 32'd0;
      cnt_l1i_pf_fill_o  <= 32'd0;
      for (int s = 0; s < SETS; s++) begin
        repl_way_q[s] <= 2'd0;
        for (int w = 0; w < WAYS; w++) begin
          tag_valid_q[s][w] <= 1'b0;
          tag_mem_q[s][w]   <= '0;
        end
      end
      for (int m = 0; m < MSHR_NUM; m++) begin
        mshr_q[m] <= '0;
      end
    end else if (fence_i_i) begin
      resp_valid_o <= 1'b0;
      for (int s = 0; s < SETS; s++) begin
        for (int w = 0; w < WAYS; w++) begin
          tag_valid_q[s][w] <= 1'b0;
        end
      end
      for (int m = 0; m < MSHR_NUM; m++) begin
        mshr_q[m].valid <= 1'b0;
      end
    end else begin
      resp_valid_o <= 1'b0;

      // 1. Mark L2 request sent
      if (mshr_has_unsent && l2_req_ready_i) begin
        mshr_q[mshr_send_idx].sent <= 1'b1;
      end

      // 2. Service L2 64B Refill Response
      if (l2_resp_valid_i) begin
        logic [IDX_W-1:0] f_idx;
        logic [TAG_W-1:0] f_tag;
        logic [1:0]       f_way;
        f_idx = l2_resp_line_addr_i[IDX_W-1:0];
        f_tag = l2_resp_line_addr_i[IDX_W +: TAG_W];
        f_way = repl_way_q[f_idx];

        tag_valid_q[f_idx][f_way] <= 1'b1;
        tag_mem_q[f_idx][f_way]   <= f_tag;
        data_mem_q[f_idx][f_way]  <= l2_resp_data_i;
        repl_way_q[f_idx]         <= repl_way_q[f_idx] + 2'd1;

        for (int m = 0; m < MSHR_NUM; m++) begin
          if (mshr_q[m].valid && (mshr_q[m].line_addr == l2_resp_line_addr_i)) begin
            mshr_q[m].valid <= 1'b0;
            if (mshr_q[m].is_pf) begin
              cnt_l1i_pf_fill_o <= cnt_l1i_pf_fill_o + 32'd1;
            end else begin
              // Bypass filled demand line directly to Predecode/Decode
              resp_valid_o       <= 1'b1;
              resp_pc_w_o        <= mshr_q[m].vaddr_w;
              resp_insns_o       <= l2_resp_data_i;
              resp_ckpt_o        <= mshr_q[m].ckpt;
              resp_pred_next_w_o <= mshr_q[m].pred_next_w;
              resp_ftq_idx_o     <= mshr_q[m].ftq_idx;
            end
          end
        end
      end

      // 3. Service Incoming Single-Bank Request (Demand or Shadow Prefetch)
      if (req_valid_i) begin
        if (hit_comb) begin
          if (!req_is_pf_i) begin
            cnt_l1i_hit_o      <= cnt_l1i_hit_o + 32'd1;
            resp_valid_o       <= 1'b1;
            resp_pc_w_o        <= req_vaddr_w_i;
            resp_insns_o       <= hit_data_comb;
            resp_ckpt_o        <= req_ckpt_i;
            resp_pred_next_w_o <= req_pred_next_w_i;
            resp_ftq_idx_o     <= req_ftq_idx_i;
          end
        end else begin
          if (!req_is_pf_i) begin
            cnt_l1i_miss_o <= cnt_l1i_miss_o + 32'd1;
          end
          if (!mshr_hit_comb && mshr_has_free) begin
            mshr_q[mshr_free_idx].valid       <= 1'b1;
            mshr_q[mshr_free_idx].sent        <= 1'b0;
            mshr_q[mshr_free_idx].is_pf       <= req_is_pf_i;
            mshr_q[mshr_free_idx].line_addr   <= req_line_addr;
            mshr_q[mshr_free_idx].vaddr_w     <= req_vaddr_w_i;
            mshr_q[mshr_free_idx].ckpt        <= req_ckpt_i;
            mshr_q[mshr_free_idx].pred_next_w <= req_pred_next_w_i;
            mshr_q[mshr_free_idx].ftq_idx     <= req_ftq_idx_i;
          end
        end
      end
    end
  end

endmodule : l1i_32k_rvi
