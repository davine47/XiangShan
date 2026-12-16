// =============================================================================
// Module      : main_ftb_8k_rvi
// Description : 2-Cycle S2 MainFTB-8K (2048 Sets x 4 Ways) for MTP-3T-TC-3G+
//               Pure 32-bit RVI Granularity (pc_w = pc[63:2], zero is_rvc).
//               Key 3G+ Co-Design Rule:
//                 When S1 Mini-TAGE hit (s1_mtage_hit_i == 1), MainFTB preserves
//                 S1 Mini-TAGE's 6-slot direction vector instead of clobbering
//                 it with static dom_mask, eliminating false S2 overrides!
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module main_ftb_8k_rvi
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned MFTB_SETS  = 2048,
  parameter int unsigned MFTB_WAYS  = 4,
  parameter int unsigned MFTB_SET_W = $clog2(MFTB_SETS), // 11 bits
  parameter int unsigned MFTB_TAG_W = 18
) (
  input  logic                       clk,
  input  logic                       rst_n,

  // S0 Lookup Request (Pure 32-bit RVI Word PC[63:2])
  input  logic                       s0_valid_i,
  input  logic                       s0_stall_i,
  input  logic                       s0_flush_i,
  input  logic [RVI_WORD_PC_W-1:0]   s0_pc_w_i,

  // S1 Pipeline Sideband (Captured at S1 -> Compared in S2)
  input  logic                       s1_flush_i,
  input  logic                       s1_mtage_hit_i,
  input  logic [BLK_MAX_SLOTS-1:0]   s1_pred_dir_i,
  input  logic [RVI_WORD_PC_W-1:0]   s1_pred_next_pc_w_i,

  // S2 Override Outputs (+1c Bubble Override)
  output logic                       s2_valid_o,
  output logic                       s2_hit_o,
  output logic                       s2_redirect_o,
  output logic [RVI_WORD_PC_W-1:0]   s2_redir_pc_w_o,
  output logic [BLK_MAX_SLOTS-1:0]   s2_final_dir_o,
  output logic [BLK_MAX_SLOTS-1:0]   s2_slot_mask_o,

  // Training / Allocation Port (from S3 / Commit)
  input  logic                       upd_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]   upd_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]   upd_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]   upd_dom_mask_i,
  input  logic [RVI_WORD_PC_W-1:0]   upd_taken_tgt_w_i,
  input  logic [BLK_INST_IDX_W-1:0]  upd_len_m1_i
);

  typedef struct packed {
    logic                       valid;
    logic [MFTB_TAG_W-1:0]      tag;
    logic [BLK_MAX_SLOTS-1:0]   slot_mask;
    logic [BLK_MAX_SLOTS-1:0]   dom_mask;
    logic [BLK_INST_IDX_W-1:0]  len_m1;
    logic [RVI_WORD_PC_W-1:0]   taken_tgt_w;
  } mftb_entry_t;

  localparam int unsigned MFTB_ENTRY_W = $bits(mftb_entry_t);

  function automatic logic [MFTB_SET_W-1:0] calc_set(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[MFTB_SET_W-1:0] ^ pc_w[2*MFTB_SET_W-1:MFTB_SET_W];
  endfunction

  function automatic logic [MFTB_TAG_W-1:0] calc_tag(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[MFTB_SET_W+MFTB_TAG_W-1:MFTB_SET_W];
  endfunction

  // S0 -> S1 -> S2 Pipeline
  logic [MFTB_SET_W-1:0]    s0_set;
  logic [MFTB_TAG_W-1:0]    s0_tag;

  logic                     s1_valid_q;
  logic [MFTB_SET_W-1:0]    s1_set_q;
  logic [MFTB_TAG_W-1:0]    s1_tag_q;
  logic [RVI_WORD_PC_W-1:0] s1_pc_w_q;

  logic                     s2_valid_q;
  logic [MFTB_SET_W-1:0]    s2_set_q;
  logic [MFTB_TAG_W-1:0]    s2_tag_q;
  logic [RVI_WORD_PC_W-1:0] s2_pc_w_q;
  logic                     s2_mtage_hit_q;
  logic [BLK_MAX_SLOTS-1:0] s2_s1_dir_q;
  logic [RVI_WORD_PC_W-1:0] s2_s1_next_pc_w_q;
  mftb_entry_t              s2_way_q [0:MFTB_WAYS-1];

  // Round-robin victim pointer per set (compact 2b/set for 2048 sets)
  logic [1:0]               rr_ptr_q [0:MFTB_SETS-1];

  assign s0_set = calc_set(s0_pc_w_i);
  assign s0_tag = calc_tag(s0_pc_w_i);

  // Update write logic
  logic [MFTB_SET_W-1:0] upd_set;
  logic [1:0]            upd_way;
  mftb_entry_t           upd_entry;

  always_comb begin
    upd_set               = calc_set(upd_pc_w_i);
    upd_way               = rr_ptr_q[upd_set];
    upd_entry.valid       = 1'b1;
    upd_entry.tag         = calc_tag(upd_pc_w_i);
    upd_entry.slot_mask   = upd_slot_mask_i;
    upd_entry.dom_mask    = upd_dom_mask_i;
    upd_entry.len_m1      = upd_len_m1_i;
    upd_entry.taken_tgt_w = upd_taken_tgt_w_i;
  end

  // 4-Way 1R1W SRAMs (read S0 -> S1, registered into S2 for 3.0 GHz timing)
  logic [MFTB_ENTRY_W-1:0] s1_rdata [0:MFTB_WAYS-1];

  genvar w;
  generate
    for (w = 0; w < MFTB_WAYS; w++) begin : gen_mftb_ways
      semantage_sram_1r1w #(
        .DEPTH       (MFTB_SETS),
        .DATA_WIDTH  (MFTB_ENTRY_W),
        .FWD_ON_COLL (1'b1)
      ) u_mftb_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .re_i    (s0_valid_i && !s0_stall_i && !s0_flush_i),
        .raddr_i (s0_set),
        .rdata_o (s1_rdata[w]),
        .we_i    (upd_valid_i && (upd_way == w[1:0])),
        .waddr_i (upd_set),
        .wdata_i (upd_entry),
        .wmask_i ({MFTB_ENTRY_W{1'b1}})
      );
    end
  endgenerate

  // S2 Tag Compare & Override Decision
  logic [MFTB_WAYS-1:0]     s2_way_hit;
  mftb_entry_t              s2_hit_entry;
  logic [BLK_MAX_SLOTS-1:0] s2_eff_dir;
  logic                     s2_any_taken;
  logic [RVI_WORD_PC_W-1:0] s2_fallthru_w;
  logic [RVI_WORD_PC_W-1:0] s2_calc_next_w;

  always_comb begin
    for (int unsigned i = 0; i < MFTB_WAYS; i++) begin
      s2_way_hit[i] = s2_valid_q && s2_way_q[i].valid && (s2_way_q[i].tag == s2_tag_q);
    end
    s2_valid_o = s2_valid_q;
    s2_hit_o   = |s2_way_hit;

    if (s2_way_hit[0])      s2_hit_entry = s2_way_q[0];
    else if (s2_way_hit[1]) s2_hit_entry = s2_way_q[1];
    else if (s2_way_hit[2]) s2_hit_entry = s2_way_q[2];
    else                    s2_hit_entry = s2_way_q[3];

    // 3G+ Rule: Preserve S1 Mini-TAGE direction on hit; otherwise use MainFTB dom_mask
    s2_eff_dir     = s2_mtage_hit_q ? s2_s1_dir_q : s2_hit_entry.dom_mask;
    s2_any_taken   = |(s2_eff_dir & s2_hit_entry.slot_mask);
    s2_fallthru_w  = s2_pc_w_q + {{(RVI_WORD_PC_W-BLK_INST_IDX_W){1'b0}}, s2_hit_entry.len_m1} + 62'd1;
    s2_calc_next_w = s2_any_taken ? s2_hit_entry.taken_tgt_w : s2_fallthru_w;

    s2_final_dir_o  = s2_hit_o ? s2_eff_dir : s2_s1_dir_q;
    s2_slot_mask_o  = s2_hit_o ? s2_hit_entry.slot_mask : '0;
    s2_redir_pc_w_o = s2_calc_next_w;
    s2_redirect_o   = s2_valid_q && s2_hit_o && (s2_calc_next_w != s2_s1_next_pc_w_q);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q        <= 1'b0;
      s1_set_q          <= '0;
      s1_tag_q          <= '0;
      s1_pc_w_q         <= '0;
      s2_valid_q        <= 1'b0;
      s2_set_q          <= '0;
      s2_tag_q          <= '0;
      s2_pc_w_q         <= '0;
      s2_mtage_hit_q    <= 1'b0;
      s2_s1_dir_q       <= '0;
      s2_s1_next_pc_w_q <= '0;
      for (int unsigned i = 0; i < MFTB_WAYS; i++) begin
        s2_way_q[i] <= '0;
      end
      for (int unsigned s = 0; s < MFTB_SETS; s++) begin
        rr_ptr_q[s] <= '0;
      end
    end else begin
      if (upd_valid_i) begin
        rr_ptr_q[upd_set] <= rr_ptr_q[upd_set] + 2'd1;
      end

      if (!s0_stall_i) begin
        s1_valid_q <= s0_valid_i && !s0_flush_i;
        s1_set_q   <= s0_set;
        s1_tag_q   <= s0_tag;
        s1_pc_w_q  <= s0_pc_w_i;

        s2_valid_q        <= s1_valid_q && !s1_flush_i;
        s2_set_q          <= s1_set_q;
        s2_tag_q          <= s1_tag_q;
        s2_pc_w_q         <= s1_pc_w_q;
        s2_mtage_hit_q    <= s1_mtage_hit_i;
        s2_s1_dir_q       <= s1_pred_dir_i;
        s2_s1_next_pc_w_q <= s1_pred_next_pc_w_i;
        for (int unsigned i = 0; i < MFTB_WAYS; i++) begin
          s2_way_q[i] <= mftb_entry_t'(s1_rdata[i]);
        end
      end
    end
  end

endmodule : main_ftb_8k_rvi
