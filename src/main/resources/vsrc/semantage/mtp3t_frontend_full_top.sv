// =============================================================================
// Module      : mtp3t_frontend_full_top
// Description : Complete Standalone RV64 Pure 32-bit RVI 3.0 GHz Frontend Top
//
// Integrated Complete Pipeline:
//   [BPU/TC/PF] mtp3t_fe_3g_plus_top : S0/S1/S2 BPU + 3.5KiB S1 Mini-TAGE +
//                                      2-Entry ASB + 64KiB TC-512 +
//                                      16-Lane rvi_predec_fb + Mode C rvi_shadow_pf
//   [FTQ]       rvi_ftq_64           : 64-Entry Decoupled Lookahead FTQ
//   [S3 Core]   rvi_s3_pred_core     : SEMANTAGE-192 + SPE (PPU/CRCU/IFFU) +
//                                      SemITTAGE-4K + 32-Entry Hardware RAS
//   [MMU]       l1_itlb_64_rvi       : 64-Entry Sv39 L1 ITLB + Mode C Gated PF
//   [Fetch]     l1i_32k_rvi          : 32KiB 4-Way Single-Bank L1I + 4-MSHR
//   [Dec/IB]    rvi_decode_tfb_ib    : 16-Wide Pure-RVI Decoder + Auto TFB +
//                                      64-Entry Dual-Path IB -> 8-Wide Dispatch
//
// External System Boundaries:
//   - Downstream: L2 64B Refill (Ready/Valid) + PTW (Sv39 Translation)
//   - Upstream  : 8-Wide Rename/ROB Dispatch + Backend Redirect & Commit
// Target      : 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module mtp3t_frontend_full_top
  import mtp3t_rvi_pkg::*;
#(
  parameter logic [RVI_WORD_PC_W-1:0] RESET_PC_W            = 62'h0000_0000_0000_4000,
  parameter bit                       S1_FWD_ON_COLL        = 1'b0,
  parameter int unsigned              SHADOW_TC_WIN_SIZE    = 256,
  parameter int unsigned              SHADOW_TC_GATE_THRESH = 218,
  parameter int unsigned              DISP_WIDTH            = 8
) (
  input  logic                                    clk,
  input  logic                                    rst_n,

  // ---------------------------------------------------------------------------
  // CSR & Coherency Controls
  // ---------------------------------------------------------------------------
  input  logic                                    fetch_en_i,
  input  logic                                    vm_en_i,
  input  logic                                    fence_i_i,
  input  logic                                    sfence_vma_i,
  input  logic                                    smc_inv_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]                smc_inv_pc_w_i,
  input  logic                                    csr_shadow_pf_en_i,
  input  logic                                    csr_force_itlb_pf_i,
  input  logic                                    csr_rvc_en_i = 1'b1,

  // ---------------------------------------------------------------------------
  // Upstream Backend Interface (8-Wide Rename/ROB Dispatch + Redirect + Commit)
  // ---------------------------------------------------------------------------
  output logic [DISP_WIDTH-1:0]                   disp_valid_o,
  input  logic                                    disp_ready_i,
  output logic [DISP_WIDTH-1:0][31:0]             disp_uop_o,
  output logic [DISP_WIDTH-1:0][RVI_WORD_PC_W-1:0] disp_pc_w_o,
  output logic [DISP_WIDTH-1:0][5:0]              disp_ftq_idx_o,
  output logic [DISP_WIDTH-1:0]                   disp_exc_o,
  output logic [DISP_WIDTH-1:0][3:0]              disp_exc_cause_o,

  input  logic                                    be_redirect_i,
  input  logic [RVI_WORD_PC_W-1:0]                be_redir_pc_w_i,
  input  logic [MTAGE_GHR_T2_L-1:0]               be_redir_ghr_i,
  input  logic [5:0]                              be_redir_ftq_idx_i,

  input  logic                                    be_commit_valid_i,
  input  logic [5:0]                              be_commit_ftq_idx_i,
  input  logic [BLK_MAX_SLOTS-1:0]                be_commit_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]                be_commit_actual_dir_i,
  input  logic                                    be_commit_is_indirect_i,
  input  logic [RVI_WORD_PC_W-1:0]                be_commit_actual_tgt_w_i,
  input  logic [BLK_INST_IDX_W-1:0]               be_commit_len_m1_i,
  input  logic                                    be_commit_misp_i,

  // ---------------------------------------------------------------------------
  // Downstream Memory / MMU Interface (L2 64B Refill + Sv39 PTW)
  // ---------------------------------------------------------------------------
  output logic                                    l2_req_valid_o,
  input  logic                                    l2_req_ready_i,
  output logic [RVI_WORD_PC_W-5:0]                l2_req_line_addr_o,
  output logic                                    l2_req_is_pf_o,

  input  logic                                    l2_resp_valid_i,
  input  logic [RVI_WORD_PC_W-5:0]                l2_resp_line_addr_i,
  input  logic [15:0][31:0]                       l2_resp_data_i,

  output logic                                    ptw_req_valid_o,
  input  logic                                    ptw_req_ready_i,
  output logic [26:0]                             ptw_req_vpn_o,
  output logic                                    ptw_req_is_pf_o,

  input  logic                                    ptw_resp_valid_i,
  input  logic [26:0]                             ptw_resp_vpn_i,
  input  logic [43:0]                             ptw_resp_ppn_i,
  input  logic                                    ptw_resp_fault_i,

  // ---------------------------------------------------------------------------
  // Consolidated Frontend Performance Telemetry
  // ---------------------------------------------------------------------------
  output logic                                    shadow_itlb_gate_en_o,
  output logic [31:0]                             cnt_s1_zero_bub_o,
  output logic [31:0]                             cnt_bpu_bubble_o,
  output logic [31:0]                             cnt_tc_hit_o,
  output logic [31:0]                             cnt_tc_miss_o,
  output logic [31:0]                             cnt_l1i_hit_o,
  output logic [31:0]                             cnt_l1i_miss_o,
  output logic [31:0]                             cnt_l1i_pf_fill_o,
  output logic [31:0]                             cnt_predec_redir_o,
  output logic [31:0]                             cnt_s3_override_o,
  output logic [31:0]                             cnt_shadow_emit_o,
  output logic [31:0]                             cnt_shadow_itlb_emit_o,
  output logic [31:0]                             cnt_tfb_auto_commit_o,
  output logic [31:0]                             cnt_disp_uops_o,
  output logic [31:0]                             cnt_rvc_expanded_o,
  output logic [31:0]                             cnt_rvc_split_line_o
);

  // ===========================================================================
  // Internal Interconnect Wires
  // ===========================================================================
  logic                          fe_stall;
  logic                          ftq_full;
  logic                          ib_almost_full;
  logic                          l1i_miss_stall;

  // S3 <-> Top wires
  logic                          s3_redirect;
  logic [RVI_WORD_PC_W-1:0]      s3_redir_pc_w;
  logic [MTAGE_GHR_T2_L-1:0]     s3_redir_ghr;
  logic                          s3_sram_re;
  logic [ASB_IDX_W-1:0]          s3_sram_raddr;
  logic                          s3_sram_is_ahead;
  logic [ASB_PAYLOAD_W-1:0]      s3_sram_rdata;

  // S1 sideband
  logic                          s1_valid;
  logic [RVI_WORD_PC_W-1:0]      s1_pc_w;
  logic [RVI_WORD_PC_W-1:0]      s1_next_pc_w;
  logic [BLK_MAX_SLOTS-1:0]      s1_pred_dir;
  logic                          s1_mtage_hit;
  mtage_meta_t                   s1_mtage_meta;
  fe_ckpt_t                      s1_ckpt;
  logic                          s1_asb_hit;
  logic                          s1_asb_fallback;
  logic [ASB_PAYLOAD_W-1:0]      s1_asb_payload;
  asb_state_e                    asb_state;

  // TC-512 & L1I / Shadow PF wires
  logic                          tc_resp_valid;
  logic                          tc_hit;
  logic                          tc_miss;
  logic                          tc_bank_b_active;
  logic [BLK_INST_IDX_W-1:0]     tc_uop_cnt_m1;
  logic [15:0][31:0]             tc_uops_a;
  logic [15:0][31:0]             tc_uops_b;
  logic                          tc_spe_valid;
  logic [31:0]                   tc_spe_slt_rd_mask;
  logic [31:0]                   tc_spe_load_rd_mask;
  logic                          tc_spe_call_valid;
  logic                          tc_spe_ret_valid;
  logic [65:0]                   tc_fill_spe_summary;
  logic                          pf_req_grant;
  logic                          l1i_req_valid;
  logic                          l1i_req_is_pf;
  logic [RVI_WORD_PC_W-1:0]      l1i_req_pc_w;
  logic                          l1i_fetch_cancel;
  logic                          shadow_pf_valid;
  logic [RVI_WORD_PC_W-1:0]      shadow_pf_pc_w;
  logic                          shadow_pf_l2i;
  logic                          shadow_pf_l1_itlb;
  logic                          shadow_pf_stlb;

  // Predecode & SPE wires
  logic                          predec_redirect;
  logic                          predec_false_hit;
  logic                          predec_missed_jal;
  logic                          predec_bad_target;
  logic                          spe_valid;
  logic [BLK_MAX_SLOTS-1:0][4:0] spe_slot_rs1;
  logic [BLK_MAX_SLOTS-1:0][4:0] spe_slot_rs2;
  logic [BLK_MAX_SLOTS-1:0]      spe_slot_rs2_zero;
  logic [31:0]                   spe_slt_rd_mask;
  logic [31:0]                   spe_load_rd_mask;
  logic                          spe_call_valid;
  logic                          spe_ret_valid;

  // FTQ <-> IFU / Commit wires
  logic [5:0]                    bpu_enq_ptr;
  logic                          ifu_valid;
  logic [5:0]                    ifu_ftq_idx;
  logic [RVI_WORD_PC_W-1:0]      ifu_pc_w;
  logic [RVI_WORD_PC_W-1:0]      ifu_pred_next_w;
  fe_ckpt_t                      ifu_ckpt;
  logic                          commit_valid;
  logic [RVI_WORD_PC_W-1:0]      commit_pc_w;
  fe_ckpt_t                      commit_ckpt;
  logic [4:0]                    commit_ras_tos;
  logic [4:0]                    ras_tos;
  logic [4:0]                    redir_ras_tos;
  logic [6:0]                    ftq_count;

  // ITLB <-> L1I wires
  logic                          itlb_resp_valid;
  logic                          itlb_resp_hit;
  logic [RVI_WORD_PC_W-1:0]      itlb_resp_paddr_w;
  logic                          itlb_resp_page_fault;
  logic [31:0]                   cnt_itlb_hit, cnt_itlb_miss;

  // L1I Response -> Cold-Path RVC Expander -> Predecode & Decoder
  logic                          l1i_resp_valid;
  logic [RVI_WORD_PC_W-1:0]      l1i_resp_pc_w;
  logic [15:0][31:0]             l1i_resp_insns;
  fe_ckpt_t                      l1i_resp_ckpt;
  logic [RVI_WORD_PC_W-1:0]      l1i_resp_pred_next_w;
  logic [5:0]                    l1i_resp_ftq_idx;

  logic                          exp_valid;
  logic [RVI_WORD_PC_W-1:0]      exp_pc_w;
  logic [15:0][31:0]             exp_insns;
  logic [15:0]                   exp_is_rvc;
  logic [4:0]                    exp_valid_cnt;
  fe_ckpt_t                      exp_ckpt;
  logic [5:0]                    exp_ftq_idx;
  logic                          exp_page_fault;
  logic                          exp_split_pending;

  // TFB -> TC-512 wires
  logic                          tc_fill_start;
  logic                          tc_fill_commit;
  logic [RVI_WORD_PC_W-1:0]      tc_fill_pc_w;
  logic [BLK_MAX_SLOTS-1:0]      tc_fill_br_dir;
  logic [BLK_MAX_SLOTS-1:0]      tc_fill_br_mask;
  logic [BLK_INST_IDX_W-1:0]     tc_fill_uop_cnt_m1;
  logic [15:0][31:0]             tc_fill_uops_a;
  logic [15:0][31:0]             tc_fill_uops_b;
  logic                          tc_fill_squashed;

  // S1 Mini-TAGE training from S3/Commit
  logic                          mtage_upd_valid;
  logic [BLK_MAX_SLOTS-1:0]      mtage_upd_slot_mask;
  logic [BLK_MAX_SLOTS-1:0]      mtage_upd_actual_dir;
  logic                          mtage_upd_misp;
  mtage_meta_t                   mtage_upd_meta;

  logic [31:0]                   cnt_asb_armed_hit, cnt_asb_fallback, cnt_s2_redir;
  logic [31:0]                   cnt_ittage_hit, cnt_ras_pop, cnt_dec_uops;

  // Track 2-cycle delayed PC/FTQ idx for TC-512 hit delivery to IB
  logic [RVI_WORD_PC_W-1:0]      tc_f1_pc_w_q, tc_f2_pc_w_q;
  logic [5:0]                    tc_f1_ftq_q,  tc_f2_ftq_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tc_f1_pc_w_q <= '0;
      tc_f2_pc_w_q <= '0;
      tc_f1_ftq_q  <= '0;
      tc_f2_ftq_q  <= '0;
    end else if (!fe_stall) begin
      tc_f1_pc_w_q <= s1_pc_w;
      tc_f1_ftq_q  <= bpu_enq_ptr;
      tc_f2_pc_w_q <= tc_f1_pc_w_q;
      tc_f2_ftq_q  <= tc_f1_ftq_q;
    end
  end

  // Combined frontend backpressure
  assign fe_stall = ftq_full || ib_almost_full || l1i_miss_stall || (l1i_req_valid && !l1i_req_is_pf && !itlb_resp_hit);

  // ===========================================================================
  // [1] Core BPU / ASB / TC-512 / Predecode Feedback / Mode C Shadow Prefetcher
  // ===========================================================================
  mtp3t_fe_3g_plus_top #(
    .RESET_PC_W            (RESET_PC_W),
    .S1_FWD_ON_COLL        (S1_FWD_ON_COLL),
    .SHADOW_TC_WIN_SIZE    (SHADOW_TC_WIN_SIZE),
    .SHADOW_TC_GATE_THRESH (SHADOW_TC_GATE_THRESH)
  ) u_bpu_tc_core (
    .clk                    (clk),
    .rst_n                  (rst_n),
    .fetch_en_i             (fetch_en_i),
    .fe_stall_i             (fe_stall),
    .fence_i_i              (fence_i_i),
    .smc_inv_valid_i        (smc_inv_valid_i),
    .smc_inv_pc_w_i         (smc_inv_pc_w_i),
    .be_redirect_i          (be_redirect_i),
    .be_redir_pc_w_i        (be_redir_pc_w_i),
    .be_redir_ghr_i         (be_redir_ghr_i),
    .s3_redirect_i          (s3_redirect),
    .s3_redir_pc_w_i        (s3_redir_pc_w),
    .s3_redir_ghr_i         (s3_redir_ghr),
    .s3_sram_re_o           (s3_sram_re),
    .s3_sram_raddr_o        (s3_sram_raddr),
    .s3_sram_is_ahead_o     (s3_sram_is_ahead),
    .s3_sram_rdata_i        (s3_sram_rdata),
    .s1_valid_o             (s1_valid),
    .s1_pc_w_o              (s1_pc_w),
    .s1_next_pc_w_o         (s1_next_pc_w),
    .s1_pred_dir_o          (s1_pred_dir),
    .s1_mtage_hit_o         (s1_mtage_hit),
    .s1_mtage_meta_o        (s1_mtage_meta),
    .s1_ckpt_o              (s1_ckpt),
    .s1_asb_hit_o           (s1_asb_hit),
    .s1_asb_fallback_o      (s1_asb_fallback),
    .s1_asb_payload_o       (s1_asb_payload),
    .asb_state_o            (asb_state),
    .tc_resp_valid_o        (tc_resp_valid),
    .tc_hit_o               (tc_hit),
    .tc_miss_o              (tc_miss),
    .tc_bank_b_active_o     (tc_bank_b_active),
    .tc_uop_cnt_m1_o        (tc_uop_cnt_m1),
    .tc_uops_a_o            (tc_uops_a),
    .tc_uops_b_o            (tc_uops_b),
    .tc_spe_valid_o         (tc_spe_valid),
    .tc_spe_slt_rd_mask_o   (tc_spe_slt_rd_mask),
    .tc_spe_load_rd_mask_o  (tc_spe_load_rd_mask),
    .tc_spe_call_valid_o    (tc_spe_call_valid),
    .tc_spe_ret_valid_o     (tc_spe_ret_valid),
    .csr_shadow_pf_en_i     (csr_shadow_pf_en_i),
    .csr_force_itlb_pf_i    (csr_force_itlb_pf_i),
    .pf_req_valid_i         (1'b0), // Mode C internal shadow walker drives idle L1I port
    .pf_req_pc_w_i          ('0),
    .pf_req_grant_o         (pf_req_grant),
    .l1i_req_valid_o        (l1i_req_valid),
    .l1i_req_is_pf_o        (l1i_req_is_pf),
    .l1i_req_pc_w_o         (l1i_req_pc_w),
    .l1i_fetch_cancel_o     (l1i_fetch_cancel),
    .shadow_pf_valid_o      (shadow_pf_valid),
    .shadow_pf_pc_w_o       (shadow_pf_pc_w),
    .shadow_pf_l2i_o        (shadow_pf_l2i),
    .shadow_pf_l1_itlb_o    (shadow_pf_l1_itlb),
    .shadow_pf_stlb_o       (shadow_pf_stlb),
    .shadow_itlb_gate_en_o  (shadow_itlb_gate_en_o),
    .l1i_resp_valid_i       (exp_valid && !exp_page_fault),
    .l1i_resp_pc_w_i        (exp_pc_w),
    .l1i_resp_insns_i       (exp_insns),
    .l1i_resp_ckpt_i        (exp_ckpt),
    .l1i_resp_pred_next_w_i (l1i_resp_pred_next_w),
    .predec_redirect_o      (predec_redirect),
    .predec_false_hit_o     (predec_false_hit),
    .predec_missed_jal_o    (predec_missed_jal),
    .predec_bad_target_o    (predec_bad_target),
    .spe_valid_o            (spe_valid),
    .spe_slot_rs1_o         (spe_slot_rs1),
    .spe_slot_rs2_o         (spe_slot_rs2),
    .spe_slot_rs2_zero_o    (spe_slot_rs2_zero),
    .spe_slt_rd_mask_o      (spe_slt_rd_mask),
    .spe_load_rd_mask_o     (spe_load_rd_mask),
    .spe_call_valid_o       (spe_call_valid),
    .spe_ret_valid_o        (spe_ret_valid),
    .ftb_upd_valid_i        (commit_valid),
    .ftb_upd_pc_w_i         (commit_pc_w),
    .ftb_upd_slot_mask_i    (be_commit_slot_mask_i),
    .ftb_upd_dom_mask_i     (be_commit_actual_dir_i),
    .ftb_upd_taken_tgt_w_i  (be_commit_actual_tgt_w_i),
    .ftb_upd_len_m1_i       (be_commit_len_m1_i),
    .mtage_upd_valid_i      (mtage_upd_valid),
    .mtage_upd_slot_mask_i  (mtage_upd_slot_mask),
    .mtage_upd_actual_dir_i (mtage_upd_actual_dir),
    .mtage_upd_misp_i       (mtage_upd_misp),
    .mtage_upd_meta_i       (mtage_upd_meta),
    .tc_fill_start_i        (tc_fill_start),
    .tc_fill_commit_i       (tc_fill_commit),
    .tc_fill_pc_w_i         (tc_fill_pc_w),
    .tc_fill_br_dir_i       (tc_fill_br_dir),
    .tc_fill_br_mask_i      (tc_fill_br_mask),
    .tc_fill_uop_cnt_m1_i   (tc_fill_uop_cnt_m1),
    .tc_fill_uops_a_i       (tc_fill_uops_a),
    .tc_fill_uops_b_i       (tc_fill_uops_b),
    .tc_fill_spe_summary_i  (tc_fill_spe_summary),
    .tc_fill_squashed_o     (tc_fill_squashed),
    .cnt_asb_armed_hit_o    (cnt_asb_armed_hit),
    .cnt_asb_fallback_o     (cnt_asb_fallback),
    .cnt_s2_redir_o         (cnt_s2_redir),
    .cnt_tc_hit_o           (cnt_tc_hit_o),
    .cnt_tc_miss_o          (cnt_tc_miss_o),
    .cnt_s1_zero_bub_o      (cnt_s1_zero_bub_o),
    .cnt_bpu_bubble_o       (cnt_bpu_bubble_o),
    .cnt_predec_redir_o     (cnt_predec_redir_o),
    .cnt_shadow_emit_o      (cnt_shadow_emit_o),
    .cnt_shadow_itlb_emit_o (cnt_shadow_itlb_emit_o)
  );

  // ===========================================================================
  // [2] 64-Entry Pure-RVI Decoupled Lookahead FTQ
  // ===========================================================================
  rvi_ftq_64 u_rvi_ftq (
    .clk                    (clk),
    .rst_n                  (rst_n),
    .bpu_enq_valid_i        (s1_valid && !fe_stall),
    .bpu_enq_pc_w_i         (s1_pc_w),
    .bpu_enq_next_pc_w_i    (s1_next_pc_w),
    .bpu_enq_ckpt_i         (s1_ckpt),
    .bpu_enq_ras_tos_i      (ras_tos),
    .ftq_full_o             (ftq_full),
    .bpu_enq_ptr_o          (bpu_enq_ptr),
    .be_redirect_i          (be_redirect_i),
    .be_redir_ftq_idx_i     (be_redir_ftq_idx_i),
    .predec_redirect_i      (predec_redirect),
    .predec_redir_ftq_idx_i (l1i_resp_ftq_idx),
    .s3_redirect_i          (s3_redirect),
    .s3_redir_ftq_idx_i     (tc_f1_ftq_q),
    .s2_redirect_i          (1'b0),
    .ifu_consume_i          ((l1i_req_valid && !l1i_req_is_pf && itlb_resp_hit && !l1i_miss_stall) || (tc_resp_valid && tc_hit)),
    .ifu_valid_o            (ifu_valid),
    .ifu_ftq_idx_o          (ifu_ftq_idx),
    .ifu_pc_w_o             (ifu_pc_w),
    .ifu_pred_next_w_o      (ifu_pred_next_w),
    .ifu_ckpt_o             (ifu_ckpt),
    .be_commit_valid_i      (be_commit_valid_i),
    .be_commit_ftq_idx_i    (be_commit_ftq_idx_i),
    .commit_valid_o         (commit_valid),
    .commit_pc_w_o          (commit_pc_w),
    .commit_ckpt_o          (commit_ckpt),
    .commit_ras_tos_o       (commit_ras_tos),
    .redir_ras_tos_o        (redir_ras_tos),
    .ftq_count_o            (ftq_count)
  );

  // ===========================================================================
  // [3] Unified Pure-RVI S3 Prediction Core (SEMANTAGE-192 + SPE + SemITTAGE + RAS)
  // ===========================================================================
  rvi_s3_pred_core u_s3_pred_core (
    .clk                     (clk),
    .rst_n                   (rst_n),
    .s3_sram_re_i            (s3_sram_re),
    .s3_sram_raddr_i         (s3_sram_raddr),
    .s3_sram_is_ahead_i      (s3_sram_is_ahead),
    .s3_sram_rdata_o         (s3_sram_rdata),
    .s1_valid_i              (s1_valid),
    .s1_pc_w_i               (s1_pc_w),
    .s1_next_pc_w_i          (s1_next_pc_w),
    .s1_ckpt_i               (s1_ckpt),
    .s1_asb_hit_i            (s1_asb_hit),
    .s1_asb_payload_i        (s1_asb_payload),
    .spe_valid_i             (spe_valid || tc_spe_valid),
    .spe_slot_rs1_i          (spe_slot_rs1),
    .spe_slot_rs2_i          (spe_slot_rs2),
    .spe_slot_rs2_zero_i     (spe_slot_rs2_zero),
    .spe_slt_rd_mask_i       ((spe_valid ? spe_slt_rd_mask  : 32'd0) | (tc_spe_valid ? tc_spe_slt_rd_mask  : 32'd0)),
    .spe_load_rd_mask_i      ((spe_valid ? spe_load_rd_mask : 32'd0) | (tc_spe_valid ? tc_spe_load_rd_mask : 32'd0)),
    .spe_call_valid_i        ((spe_valid && spe_call_valid) || (tc_spe_valid && tc_spe_call_valid)),
    .spe_ret_valid_i         ((spe_valid && spe_ret_valid)  || (tc_spe_valid && tc_spe_ret_valid)),
    .spe_call_ret_pc_w_i     (tc_spe_valid ? (tc_f2_pc_w_q + 62'(tc_uop_cnt_m1) + 62'd1) : (l1i_resp_pc_w + 62'd1)),
    .be_redirect_i           (be_redirect_i),
    .be_redir_ras_tos_i      (redir_ras_tos),
    .predec_redirect_i       (predec_redirect),
    .commit_valid_i          (commit_valid),
    .commit_pc_w_i           (commit_pc_w),
    .commit_slot_mask_i      (be_commit_slot_mask_i),
    .commit_actual_dir_i     (be_commit_actual_dir_i),
    .commit_is_indirect_i    (be_commit_is_indirect_i),
    .commit_actual_tgt_w_i   (be_commit_actual_tgt_w_i),
    .commit_misp_i           (be_commit_misp_i),
    .commit_ckpt_i           (commit_ckpt),
    .s3_redirect_o           (s3_redirect),
    .s3_redir_pc_w_o         (s3_redir_pc_w),
    .s3_redir_ghr_o          (s3_redir_ghr),
    .ras_tos_o               (ras_tos),
    .mtage_upd_valid_o       (mtage_upd_valid),
    .mtage_upd_slot_mask_o   (mtage_upd_slot_mask),
    .mtage_upd_actual_dir_o  (mtage_upd_actual_dir),
    .mtage_upd_misp_o        (mtage_upd_misp),
    .mtage_upd_meta_o        (mtage_upd_meta),
    .cnt_s3_override_o       (cnt_s3_override_o),
    .cnt_ittage_hit_o        (cnt_ittage_hit),
    .cnt_ras_pop_o           (cnt_ras_pop)
  );

  // ===========================================================================
  // [4] 64-Entry Pure-RVI L1 ITLB (Sv39 + Mode C Gated Prefetch Fill)
  // ===========================================================================
  l1_itlb_64_rvi u_l1_itlb (
    .clk               (clk),
    .rst_n             (rst_n),
    .sfence_vma_i      (sfence_vma_i),
    .vm_en_i           (vm_en_i),
    .req_valid_i       (l1i_req_valid && !l1i_req_is_pf),
    .req_pc_w_i        (l1i_req_pc_w),
    .resp_valid_o      (itlb_resp_valid),
    .resp_hit_o        (itlb_resp_hit),
    .resp_paddr_w_o    (itlb_resp_paddr_w),
    .resp_page_fault_o (itlb_resp_page_fault),
    .pf_itlb_valid_i   (shadow_pf_valid && shadow_pf_l1_itlb),
    .pf_itlb_pc_w_i    (shadow_pf_pc_w),
    .ptw_req_valid_o   (ptw_req_valid_o),
    .ptw_req_ready_i   (ptw_req_ready_i),
    .ptw_req_vpn_o     (ptw_req_vpn_o),
    .ptw_req_is_pf_o   (ptw_req_is_pf_o),
    .ptw_resp_valid_i  (ptw_resp_valid_i),
    .ptw_resp_vpn_i    (ptw_resp_vpn_i),
    .ptw_resp_ppn_i    (ptw_resp_ppn_i),
    .ptw_resp_fault_i  (ptw_resp_fault_i),
    .cnt_itlb_hit_o    (cnt_itlb_hit),
    .cnt_itlb_miss_o   (cnt_itlb_miss)
  );

  // ===========================================================================
  // [5] 32 KiB 4-Way Single-Bank Pure-RVI L1I Cache + 4-Entry MSHR
  // ===========================================================================
  l1i_32k_rvi u_l1i_32k (
    .clk                 (clk),
    .rst_n               (rst_n),
    .fence_i_i           (fence_i_i),
    .req_valid_i         (l1i_req_valid && (l1i_req_is_pf || (itlb_resp_hit && !itlb_resp_page_fault))),
    .req_is_pf_i         (l1i_req_is_pf),
    .req_paddr_w_i       (l1i_req_is_pf ? l1i_req_pc_w : itlb_resp_paddr_w),
    .req_vaddr_w_i       (l1i_req_pc_w),
    .req_ckpt_i          (ifu_ckpt),
    .req_pred_next_w_i   (ifu_pred_next_w),
    .req_ftq_idx_i       (ifu_ftq_idx),
    .resp_valid_o        (l1i_resp_valid),
    .resp_pc_w_o         (l1i_resp_pc_w),
    .resp_insns_o        (l1i_resp_insns),
    .resp_ckpt_o         (l1i_resp_ckpt),
    .resp_pred_next_w_o  (l1i_resp_pred_next_w),
    .resp_ftq_idx_o      (l1i_resp_ftq_idx),
    .resp_miss_stall_o   (l1i_miss_stall),
    .l2_req_valid_o      (l2_req_valid_o),
    .l2_req_ready_i      (l2_req_ready_i),
    .l2_req_line_addr_o  (l2_req_line_addr_o),
    .l2_req_is_pf_o      (l2_req_is_pf_o),
    .l2_resp_valid_i     (l2_resp_valid_i),
    .l2_resp_line_addr_i (l2_resp_line_addr_i),
    .l2_resp_data_i      (l2_resp_data_i),
    .cnt_l1i_hit_o       (cnt_l1i_hit_o),
    .cnt_l1i_miss_o      (cnt_l1i_miss_o),
    .cnt_l1i_pf_fill_o   (cnt_l1i_pf_fill_o)
  );

  // ===========================================================================
  // [5b] Cold-Path 1-Cycle Pipelined RV64C Expander (Isolated Outside TC-512)
  // ===========================================================================
  rvi_c_expander u_rvc_expander (
    .clk                  (clk),
    .rst_n                (rst_n),
    .rvc_en_i             (csr_rvc_en_i),
    .flush_i              (be_redirect_i || predec_redirect || fence_i_i),
    .in_valid_i           (l1i_resp_valid || itlb_resp_page_fault),
    .in_pc_w_i            (itlb_resp_page_fault ? l1i_req_pc_w : l1i_resp_pc_w),
    .in_pc_half_i         (1'b0),
    .in_insns_i           (l1i_resp_insns),
    .in_ckpt_i            (l1i_resp_ckpt),
    .in_ftq_idx_i         (l1i_resp_ftq_idx),
    .in_page_fault_i      (itlb_resp_page_fault),
    .out_valid_o          (exp_valid),
    .out_pc_w_o           (exp_pc_w),
    .out_insns_o          (exp_insns),
    .out_is_rvc_o         (exp_is_rvc),
    .out_valid_cnt_o      (exp_valid_cnt),
    .out_ckpt_o           (exp_ckpt),
    .out_ftq_idx_o        (exp_ftq_idx),
    .out_page_fault_o     (exp_page_fault),
    .split_pending_o      (exp_split_pending),
    .cnt_rvc_expanded_o   (cnt_rvc_expanded_o),
    .cnt_rvc_split_line_o (cnt_rvc_split_line_o)
  );

  // ===========================================================================
  // [6] 16-Wide Pure-RVI Decoder + Auto TFB + 64-Entry Dual-Path IB (8-Wide Out)
  // ===========================================================================
  rvi_decode_tfb_ib #(
    .DISP_WIDTH (DISP_WIDTH)
  ) u_dec_tfb_ib (
    .clk                   (clk),
    .rst_n                 (rst_n),
    .be_redirect_i         (be_redirect_i),
    .predec_redirect_i     (predec_redirect),
    .fence_i_i             (fence_i_i),
    .tc_resp_valid_i       (tc_resp_valid),
    .tc_hit_i              (tc_hit),
    .tc_bank_b_active_i    (tc_bank_b_active),
    .tc_uop_cnt_m1_i       (tc_uop_cnt_m1),
    .tc_uops_a_i           (tc_uops_a),
    .tc_uops_b_i           (tc_uops_b),
    .tc_pc_w_i             (tc_f2_pc_w_q),
    .tc_ftq_idx_i          (tc_f2_ftq_q),
    .l1i_resp_valid_i      (exp_valid),
    .l1i_resp_pc_w_i       (exp_pc_w),
    .l1i_resp_insns_i      (exp_insns),
    .l1i_resp_ckpt_i       (exp_ckpt),
    .l1i_resp_ftq_idx_i    (exp_ftq_idx),
    .l1i_page_fault_i      (exp_page_fault),
    .tc_fill_start_o       (tc_fill_start),
    .tc_fill_commit_o      (tc_fill_commit),
    .tc_fill_pc_w_o        (tc_fill_pc_w),
    .tc_fill_br_dir_o      (tc_fill_br_dir),
    .tc_fill_br_mask_o     (tc_fill_br_mask),
    .tc_fill_uop_cnt_m1_o  (tc_fill_uop_cnt_m1),
    .tc_fill_uops_a_o      (tc_fill_uops_a),
    .tc_fill_uops_b_o      (tc_fill_uops_b),
    .tc_fill_spe_summary_o (tc_fill_spe_summary),
    .disp_valid_o          (disp_valid_o),
    .disp_ready_i          (disp_ready_i),
    .disp_uop_o            (disp_uop_o),
    .disp_pc_w_o           (disp_pc_w_o),
    .disp_ftq_idx_o        (disp_ftq_idx_o),
    .disp_exc_o            (disp_exc_o),
    .disp_exc_cause_o      (disp_exc_cause_o),
    .ib_almost_full_o      (ib_almost_full),
    .cnt_dec_uops_o        (cnt_dec_uops),
    .cnt_disp_uops_o       (cnt_disp_uops_o),
    .cnt_tfb_auto_commit_o (cnt_tfb_auto_commit_o)
  );

endmodule : mtp3t_frontend_full_top
