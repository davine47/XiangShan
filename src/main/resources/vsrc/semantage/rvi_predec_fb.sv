// =============================================================================
// Module      : rvi_predec_fb
// Description : Pure 32-bit RVI 16-Lane Predecode Checker, BPU Feedback Loop &
//               SPE (PPU + CRCU) Semantic Extractor for MTP-3T-TC-3G+
//
// Pure 32-bit RVI Advantages (Zero RVC):
//   - 16 fixed 4B-aligned instructions per 64B L1I cache line (zero 2B splits)
//   - Exact word-aligned B-type & J-type target math (pc_w + imm_w) in < 80 ps
//   - Registered 1-cycle feedback outputs so S0/S1 critical path is untouched
//
// Feedback Loops Closed:
//   [1] IFU Predecode Redirect (BE > Predecode > S3 > S2 > S1):
//       Detects False-Hit (non-branch predicted), Missed Unconditional JAL,
//       and Static Target Mismatch on L1I fetch path; outputs corrected PC,
//       unified 6-slot GHR (from fe_ckpt_t.ghr_pre), and ASB squash trigger.
//   [2] Automatic FTB Repair:
//       Drives ftb_repair_* pulse to overwrite bad uFTB-512 / MainFTB-8K entry
//       immediately so the same False-Hit block never re-triggers flush.
//   [3] Decode-Time Semantic Provenance Feed (SPE: PPU + CRCU):
//       Extracts 6-slot branch rs1/rs2/rs2_is_x0, 32b SLT/Load destination
//       register masks, and ABI Call/Ret events for S3 SEMANTAGE-192 (ppu_lag=3).
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module rvi_predec_fb
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned LINE_INSNS = 16 // 64B cache line / 4B pure RVI = 16
) (
  input  logic                                clk,
  input  logic                                rst_n,
  input  logic                                flush_i,              // Backend flush

  // ---------------------------------------------------------------------------
  // L1I Cache-Line Fetch Response + FTQ Checkpoint Sideband (TC-Miss Path)
  // ---------------------------------------------------------------------------
  input  logic                                l1i_resp_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]            l1i_resp_pc_w_i,      // Block start pc[63:2]
  input  logic [LINE_INSNS-1:0][31:0]         l1i_resp_insns_i,     // 16 pure 32-bit RVI insns
  input  fe_ckpt_t                            l1i_resp_ckpt_i,      // BPU S1/FTQ checkpoint
  input  logic [RVI_WORD_PC_W-1:0]            l1i_resp_pred_next_w_i,

  // ---------------------------------------------------------------------------
  // [1] Registered Predecode Redirect Feedback -> S0 / ASB / GHR
  // ---------------------------------------------------------------------------
  output logic                                predec_redirect_o,
  output logic [RVI_WORD_PC_W-1:0]            predec_redir_pc_w_o,
  output logic [MTAGE_GHR_T2_L-1:0]           predec_redir_ghr_o,
  output logic                                predec_false_hit_o,
  output logic                                predec_missed_jal_o,
  output logic                                predec_bad_target_o,

  // ---------------------------------------------------------------------------
  // [2] Registered FTB Auto-Repair Feedback -> uFTB-512 & MainFTB-8K
  // ---------------------------------------------------------------------------
  output logic                                predec_ftb_upd_valid_o,
  output logic [RVI_WORD_PC_W-1:0]            predec_ftb_upd_pc_w_o,
  output logic [BLK_MAX_SLOTS-1:0]            predec_ftb_upd_slot_mask_o,
  output logic [BLK_MAX_SLOTS-1:0]            predec_ftb_upd_dom_mask_o,
  output logic [RVI_WORD_PC_W-1:0]            predec_ftb_upd_taken_tgt_w_o,
  output logic [BLK_INST_IDX_W-1:0]           predec_ftb_upd_len_m1_o,

  // ---------------------------------------------------------------------------
  // [3] Registered Decode-Time SPE (PPU + CRCU) Semantic Provenance Feed
  // ---------------------------------------------------------------------------
  output logic                                spe_valid_o,
  output logic [BLK_MAX_SLOTS-1:0][4:0]       spe_slot_rs1_o,
  output logic [BLK_MAX_SLOTS-1:0][4:0]       spe_slot_rs2_o,
  output logic [BLK_MAX_SLOTS-1:0]            spe_slot_rs2_zero_o,
  output logic [31:0]                         spe_slt_rd_mask_o,
  output logic [31:0]                         spe_load_rd_mask_o,
  output logic                                spe_call_valid_o,
  output logic                                spe_ret_valid_o,

  // ---------------------------------------------------------------------------
  // Performance Telemetry Counters
  // ---------------------------------------------------------------------------
  output logic [31:0]                         cnt_predec_redir_o,
  output logic [31:0]                         cnt_predec_false_hit_o,
  output logic [31:0]                         cnt_predec_missed_jal_o
);

  // ---------------------------------------------------------------------------
  // 16-Lane Pure 32-bit RVI Parallel Predecoder (Combinational, < 80 ps)
  // ---------------------------------------------------------------------------
  logic [LINE_INSNS-1:0]                     lane_is_br;
  logic [LINE_INSNS-1:0]                     lane_is_jal;
  logic [LINE_INSNS-1:0]                     lane_is_jalr;
  logic [LINE_INSNS-1:0]                     lane_is_call;
  logic [LINE_INSNS-1:0]                     lane_is_ret;
  logic [LINE_INSNS-1:0]                     lane_is_slt;
  logic [LINE_INSNS-1:0]                     lane_is_load;
  logic [LINE_INSNS-1:0][4:0]                lane_rd;
  logic [LINE_INSNS-1:0][4:0]                lane_rs1;
  logic [LINE_INSNS-1:0][4:0]                lane_rs2;
  logic [LINE_INSNS-1:0][RVI_WORD_PC_W-1:0]  lane_tgt_w;

  always_comb begin
    for (int i = 0; i < LINE_INSNS; i++) begin
      logic [31:0]               inst;
      logic [6:0]                opc;
      logic [2:0]                f3;
      logic [4:0]                rd, rs1, rs2;
      logic [RVI_WORD_PC_W-1:0]  pc_i_w, imm_b_w, imm_j_w;

      inst = l1i_resp_insns_i[i];
      opc  = inst[6:0];
      rd   = inst[11:7];
      f3   = inst[14:12];
      rs1  = inst[19:15];
      rs2  = inst[24:20];

      lane_rd[i]  = rd;
      lane_rs1[i] = rs1;
      lane_rs2[i] = rs2;

      lane_is_br[i]   = (opc == 7'b1100011); // BEQ/BNE/BLT/BGE/BLTU/BGEU
      lane_is_jal[i]  = (opc == 7'b1101111); // JAL
      lane_is_jalr[i] = (opc == 7'b1100111); // JALR
      lane_is_call[i] = (lane_is_jal[i] || lane_is_jalr[i]) && ((rd == 5'd1) || (rd == 5'd5));
      lane_is_ret[i]  = lane_is_jalr[i] && (rd == 5'd0) && ((rs1 == 5'd1) || (rs1 == 5'd5));
      lane_is_slt[i]  = ((opc == 7'b0110011) || (opc == 7'b0010011)) &&
                        ((f3 == 3'b010) || (f3 == 3'b011));
      lane_is_load[i] = (opc == 7'b0000011);

      // Pure 32-bit RVI: 4-byte aligned word offset (imm[1:0] == 2'b00)
      pc_i_w  = l1i_resp_pc_w_i + RVI_WORD_PC_W'(i);
      imm_b_w = {{51{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:9]};
      imm_j_w = {{43{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:22]};

      lane_tgt_w[i] = lane_is_jal[i] ? (pc_i_w + imm_j_w) : (pc_i_w + imm_b_w);
    end
  end

  // ---------------------------------------------------------------------------
  // Block-Level Control-Flow & Semantic Aggregation + BPU Cross-Check
  // ---------------------------------------------------------------------------
  logic [BLK_MAX_SLOTS-1:0]      real_slot_mask;
  logic [BLK_MAX_SLOTS-1:0]      real_eff_dir;
  logic [BLK_MAX_SLOTS-1:0][4:0] comb_slot_rs1;
  logic [BLK_MAX_SLOTS-1:0][4:0] comb_slot_rs2;
  logic [BLK_MAX_SLOTS-1:0]      comb_slot_rs2_zero;
  logic [31:0]                   comb_slt_rd_mask;
  logic [31:0]                   comb_load_rd_mask;
  logic                          comb_call_valid;
  logic                          comb_ret_valid;

  logic                          found_taken_exit;
  logic                          exit_is_jal;
  logic                          exit_is_jalr;
  logic [RVI_WORD_PC_W-1:0]      real_next_pc_w;
  logic [BLK_INST_IDX_W-1:0]     real_len_m1;

  logic                          comb_false_hit;
  logic                          comb_missed_jal;
  logic                          comb_bad_target;
  logic                          comb_need_redir;
  logic [MTAGE_GHR_T2_L-1:0]     comb_corr_ghr;

  always_comb begin
    int slot_idx;
    slot_idx           = 0;
    real_slot_mask     = '0;
    real_eff_dir       = '0;
    comb_slot_rs1      = '0;
    comb_slot_rs2      = '0;
    comb_slot_rs2_zero = '0;
    comb_slt_rd_mask   = '0;
    comb_load_rd_mask  = '0;
    comb_call_valid    = 1'b0;
    comb_ret_valid     = 1'b0;
    found_taken_exit   = 1'b0;
    exit_is_jal        = 1'b0;
    exit_is_jalr       = 1'b0;
    real_len_m1        = BLK_INST_IDX_W'(LINE_INSNS - 1);
    real_next_pc_w     = l1i_resp_pc_w_i + RVI_WORD_PC_W'(LINE_INSNS);

    for (int i = 0; i < LINE_INSNS; i++) begin
      if (!found_taken_exit) begin
        // Semantic provenance extraction for SPE (PPU + CRCU)
        if (lane_is_slt[i] && (lane_rd[i] != 5'd0)) begin
          comb_slt_rd_mask[lane_rd[i]] = 1'b1;
        end
        if (lane_is_load[i] && (lane_rd[i] != 5'd0)) begin
          comb_load_rd_mask[lane_rd[i]] = 1'b1;
        end
        if (lane_is_call[i]) comb_call_valid = 1'b1;
        if (lane_is_ret[i])  comb_ret_valid  = 1'b1;

        if (lane_is_br[i] && (slot_idx < BLK_MAX_SLOTS)) begin
          real_slot_mask[slot_idx]     = 1'b1;
          comb_slot_rs1[slot_idx]      = lane_rs1[i];
          comb_slot_rs2[slot_idx]      = lane_rs2[i];
          comb_slot_rs2_zero[slot_idx] = (lane_rs2[i] == 5'd0);
          if (l1i_resp_ckpt_i.pred_dir[slot_idx]) begin
            real_eff_dir[slot_idx] = 1'b1;
            found_taken_exit       = 1'b1;
            real_len_m1            = BLK_INST_IDX_W'(i);
            real_next_pc_w         = lane_tgt_w[i];
          end
          slot_idx++;
        end else if (lane_is_jal[i]) begin
          found_taken_exit = 1'b1;
          exit_is_jal      = 1'b1;
          real_len_m1      = BLK_INST_IDX_W'(i);
          real_next_pc_w   = lane_tgt_w[i];
        end else if (lane_is_jalr[i]) begin
          found_taken_exit = 1'b1;
          exit_is_jalr     = 1'b1;
          real_len_m1      = BLK_INST_IDX_W'(i);
          // JALR target is dynamic (RAS/SemITTAGE); do not override with static imm
          real_next_pc_w   = l1i_resp_pred_next_w_i;
        end
      end
    end

    // Cross-check BPU checkpoint against true RVI predecode
    comb_false_hit  = |(l1i_resp_ckpt_i.slot_mask & ~real_slot_mask);
    comb_missed_jal = exit_is_jal && (l1i_resp_pred_next_w_i != real_next_pc_w);
    comb_bad_target = found_taken_exit && !exit_is_jal && !exit_is_jalr &&
                      (l1i_resp_pred_next_w_i != real_next_pc_w);

    // Also catch Fallthrough-mismatch when False-Hit caused a bogus Taken prediction
    comb_need_redir = l1i_resp_valid_i && !flush_i &&
                      (comb_false_hit || comb_missed_jal || comb_bad_target ||
                       (!found_taken_exit && (l1i_resp_pred_next_w_i != real_next_pc_w)));

    // Exact corrected GHR using unified 6-slot shift from checkpoint ghr_pre
    comb_corr_ghr   = mtage_ghr_shift_block(l1i_resp_ckpt_i.ghr_pre,
                                            real_slot_mask,
                                            real_eff_dir);
  end

  // ---------------------------------------------------------------------------
  // 1-Cycle Registered Feedback Outputs (Zero Impact on S0/S1 Timing Closure)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      predec_redirect_o            <= 1'b0;
      predec_redir_pc_w_o          <= '0;
      predec_redir_ghr_o           <= '0;
      predec_false_hit_o           <= 1'b0;
      predec_missed_jal_o          <= 1'b0;
      predec_bad_target_o          <= 1'b0;
      predec_ftb_upd_valid_o       <= 1'b0;
      predec_ftb_upd_pc_w_o        <= '0;
      predec_ftb_upd_slot_mask_o   <= '0;
      predec_ftb_upd_dom_mask_o    <= '0;
      predec_ftb_upd_taken_tgt_w_o <= '0;
      predec_ftb_upd_len_m1_o      <= '0;
      spe_valid_o                  <= 1'b0;
      spe_slot_rs1_o               <= '0;
      spe_slot_rs2_o               <= '0;
      spe_slot_rs2_zero_o          <= '0;
      spe_slt_rd_mask_o            <= '0;
      spe_load_rd_mask_o           <= '0;
      spe_call_valid_o             <= 1'b0;
      spe_ret_valid_o              <= 1'b0;
      cnt_predec_redir_o           <= 32'd0;
      cnt_predec_false_hit_o       <= 32'd0;
      cnt_predec_missed_jal_o      <= 32'd0;
    end else if (flush_i) begin
      predec_redirect_o            <= 1'b0;
      predec_false_hit_o           <= 1'b0;
      predec_missed_jal_o          <= 1'b0;
      predec_bad_target_o          <= 1'b0;
      predec_ftb_upd_valid_o       <= 1'b0;
      spe_valid_o                  <= 1'b0;
    end else begin
      predec_redirect_o            <= comb_need_redir;
      predec_redir_pc_w_o          <= real_next_pc_w;
      predec_redir_ghr_o           <= comb_corr_ghr;
      predec_false_hit_o           <= comb_need_redir && comb_false_hit;
      predec_missed_jal_o          <= comb_need_redir && comb_missed_jal;
      predec_bad_target_o          <= comb_need_redir && comb_bad_target;

      // Auto-repair FTB whenever Predecode catches a structural BPU mismatch
      predec_ftb_upd_valid_o       <= comb_need_redir;
      predec_ftb_upd_pc_w_o        <= l1i_resp_pc_w_i;
      predec_ftb_upd_slot_mask_o   <= real_slot_mask;
      predec_ftb_upd_dom_mask_o    <= real_eff_dir;
      predec_ftb_upd_taken_tgt_w_o <= real_next_pc_w;
      predec_ftb_upd_len_m1_o      <= real_len_m1;

      // SPE (PPU + CRCU) semantic provenance feed
      spe_valid_o                  <= l1i_resp_valid_i;
      spe_slot_rs1_o               <= comb_slot_rs1;
      spe_slot_rs2_o               <= comb_slot_rs2;
      spe_slot_rs2_zero_o          <= comb_slot_rs2_zero;
      spe_slt_rd_mask_o            <= comb_slt_rd_mask;
      spe_load_rd_mask_o           <= comb_load_rd_mask;
      spe_call_valid_o             <= comb_call_valid;
      spe_ret_valid_o              <= comb_ret_valid;

      if (comb_need_redir) begin
        cnt_predec_redir_o <= cnt_predec_redir_o + 32'd1;
        if (comb_false_hit)  cnt_predec_false_hit_o  <= cnt_predec_false_hit_o  + 32'd1;
        if (comb_missed_jal) cnt_predec_missed_jal_o <= cnt_predec_missed_jal_o + 32'd1;
      end
    end
  end

endmodule : rvi_predec_fb
