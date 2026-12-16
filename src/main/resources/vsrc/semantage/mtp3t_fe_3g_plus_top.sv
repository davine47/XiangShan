// =============================================================================
// Module      : mtp3t_fe_3g_plus_top
// Description : Complete Pure 32-bit RVI 3.0 GHz Frontend Top-Level for
//               MTP-3T-TC-3G+ (3-Taken, 32I/6C Macro-Block, pc[63:2] Aligned)
//
// Integrated Subsystems:
//   [S0 -> S1] uftb_512_rvi      : 512-entry 2-way true zero-bubble uFTB (no is_rvc)
//   [S0 -> S1] s1_minitage       : 3.500 KiB single-cycle 6-slot S1 Mini-TAGE
//   [S0 -> S2] main_ftb_8k_rvi   : 8K-entry 4-way MainFTB (preserves S1 mTAGE dir)
//   [S0 -> S3] asb_ahead_ctrl    : 2-entry ASB + strict 1R1W S3 SRAM 2-blk fallback
//   [S1 -> F2] tc_512_rvi        : 512-entry 64 KiB Decoded Trace Cache (1c FENCE.I)
//                                  + 32 KiB Single-Bank L1I / Shadow PF Arbiter
//   [F2 -> S0] rvi_predec_fb     : 16-lane Pure-RVI Predecode Check + FTB Repair
//                                  + SPE (PPU/CRCU) Semantic Provenance Feed
//   [Mode C]   rvi_shadow_pf     : 10.22 KiB Macro-Twig Shadow Prefetcher (Cloud)
//                                  + TC-Hit-Rate Sliding-Window L1 ITLB Gate
//
// Redirect Priority (Strict):
//   Backend (BE) > Predecode (IFU) > S3 Override > S2 Override > S1 NextPC
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module mtp3t_fe_3g_plus_top
  import mtp3t_rvi_pkg::*;
#(
  parameter logic [RVI_WORD_PC_W-1:0] RESET_PC_W            = 62'h0000_0000_0000_4000,
  parameter int unsigned              TC_BANK_UOPS          = 16,
  parameter int unsigned              TC_UOP_W              = 32,
  parameter bit                       S1_FWD_ON_COLL        = 1'b0, // Disable S1 RW-bypass for 3.0 GHz
  parameter int unsigned              SHADOW_TC_WIN_SIZE    = 256,
  parameter int unsigned              SHADOW_TC_GATE_THRESH = 218   // <85.15% TC hit enables L1 ITLB PF
) (
  input  logic                                    clk,
  input  logic                                    rst_n,

  // ---------------------------------------------------------------------------
  // Global Frontend Control & Coherency
  // ---------------------------------------------------------------------------
  input  logic                                    fetch_en_i,
  input  logic                                    fe_stall_i,        // FTQ/IB backpressure
  input  logic                                    fence_i_i,         // 1-cycle TC-512 flush
  input  logic                                    smc_inv_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]                smc_inv_pc_w_i,

  // ---------------------------------------------------------------------------
  // External Redirects (Backend Mispredict & S3 SEMANTAGE/SemITTAGE Override)
  // ---------------------------------------------------------------------------
  input  logic                                    be_redirect_i,
  input  logic [RVI_WORD_PC_W-1:0]                be_redir_pc_w_i,
  input  logic [MTAGE_GHR_T2_L-1:0]               be_redir_ghr_i,

  input  logic                                    s3_redirect_i,
  input  logic [RVI_WORD_PC_W-1:0]                s3_redir_pc_w_i,
  input  logic [MTAGE_GHR_T2_L-1:0]               s3_redir_ghr_i,

  // ---------------------------------------------------------------------------
  // S3 SEMANTAGE-192 / SemITTAGE-4K Strict 1R1W SRAM Port (via ASB Controller)
  // ---------------------------------------------------------------------------
  output logic                                    s3_sram_re_o,
  output logic [ASB_IDX_W-1:0]                    s3_sram_raddr_o,
  output logic                                    s3_sram_is_ahead_o,
  input  logic [ASB_PAYLOAD_W-1:0]                s3_sram_rdata_i,

  // S1 -> S2/S3 Pipeline Sideband (for FTQ / S3 Tag Compare & Update)
  output logic                                    s1_valid_o,
  output logic [RVI_WORD_PC_W-1:0]                s1_pc_w_o,
  output logic [RVI_WORD_PC_W-1:0]                s1_next_pc_w_o,
  output logic [BLK_MAX_SLOTS-1:0]                s1_pred_dir_o,
  output logic                                    s1_mtage_hit_o,
  output mtage_meta_t                             s1_mtage_meta_o,
  output fe_ckpt_t                                s1_ckpt_o,
  output logic                                    s1_asb_hit_o,
  output logic                                    s1_asb_fallback_o,
  output logic [ASB_PAYLOAD_W-1:0]                s1_asb_payload_o,
  output asb_state_e                              asb_state_o,

  // ---------------------------------------------------------------------------
  // Decoded Trace Cache Output (12c Short-Pipeline Direct to IB / Rename)
  // ---------------------------------------------------------------------------
  output logic                                    tc_resp_valid_o,
  output logic                                    tc_hit_o,
  output logic                                    tc_miss_o,
  output logic                                    tc_bank_b_active_o,
  output logic [BLK_INST_IDX_W-1:0]               tc_uop_cnt_m1_o,
  output logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_uops_a_o,
  output logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_uops_b_o,
  output logic                                    tc_spe_valid_o,
  output logic [31:0]                             tc_spe_slt_rd_mask_o,
  output logic [31:0]                             tc_spe_load_rd_mask_o,
  output logic                                    tc_spe_call_valid_o,
  output logic                                    tc_spe_ret_valid_o,

  // ---------------------------------------------------------------------------
  // 32 KiB Single-Bank L1I & Mode C Shadow Prefetcher Arbitration Port
  // ---------------------------------------------------------------------------
  input  logic                                    csr_shadow_pf_en_i  = 1'b1,
  input  logic                                    csr_force_itlb_pf_i = 1'b0,
  input  logic                                    pf_req_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]                pf_req_pc_w_i,
  output logic                                    pf_req_grant_o,
  output logic                                    l1i_req_valid_o,
  output logic                                    l1i_req_is_pf_o,
  output logic [RVI_WORD_PC_W-1:0]                l1i_req_pc_w_o,
  output logic                                    l1i_fetch_cancel_o,
  output logic                                    shadow_pf_valid_o,
  output logic [RVI_WORD_PC_W-1:0]                shadow_pf_pc_w_o,
  output logic                                    shadow_pf_l2i_o,
  output logic                                    shadow_pf_l1_itlb_o,
  output logic                                    shadow_pf_stlb_o,
  output logic                                    shadow_itlb_gate_en_o,

  // ---------------------------------------------------------------------------
  // L1I Fetch Line Response -> Pure 32-bit RVI Predecode Feedback & SPE Feed
  // ---------------------------------------------------------------------------
  input  logic                                    l1i_resp_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]                l1i_resp_pc_w_i,
  input  logic [15:0][31:0]                       l1i_resp_insns_i,
  input  fe_ckpt_t                                l1i_resp_ckpt_i,
  input  logic [RVI_WORD_PC_W-1:0]                l1i_resp_pred_next_w_i,

  output logic                                    predec_redirect_o,
  output logic                                    predec_false_hit_o,
  output logic                                    predec_missed_jal_o,
  output logic                                    predec_bad_target_o,
  output logic                                    spe_valid_o,
  output logic [BLK_MAX_SLOTS-1:0][4:0]           spe_slot_rs1_o,
  output logic [BLK_MAX_SLOTS-1:0][4:0]           spe_slot_rs2_o,
  output logic [BLK_MAX_SLOTS-1:0]                spe_slot_rs2_zero_o,
  output logic [31:0]                             spe_slt_rd_mask_o,
  output logic [31:0]                             spe_load_rd_mask_o,
  output logic                                    spe_call_valid_o,
  output logic                                    spe_ret_valid_o,

  // ---------------------------------------------------------------------------
  // Training & Trace Fill Ports (from S3 / Decode / Commit)
  // ---------------------------------------------------------------------------
  input  logic                                    ftb_upd_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]                ftb_upd_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]                ftb_upd_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]                ftb_upd_dom_mask_i,
  input  logic [RVI_WORD_PC_W-1:0]                ftb_upd_taken_tgt_w_i,
  input  logic [BLK_INST_IDX_W-1:0]               ftb_upd_len_m1_i,

  input  logic                                    mtage_upd_valid_i,
  input  logic [BLK_MAX_SLOTS-1:0]                mtage_upd_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]                mtage_upd_actual_dir_i,
  input  logic                                    mtage_upd_misp_i,
  input  mtage_meta_t                             mtage_upd_meta_i,

  input  logic                                    tc_fill_start_i,
  input  logic                                    tc_fill_commit_i,
  input  logic [RVI_WORD_PC_W-1:0]                tc_fill_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]                tc_fill_br_dir_i,
  input  logic [BLK_MAX_SLOTS-1:0]                tc_fill_br_mask_i,
  input  logic [BLK_INST_IDX_W-1:0]               tc_fill_uop_cnt_m1_i,
  input  logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_fill_uops_a_i,
  input  logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_fill_uops_b_i,
  input  logic [65:0]                             tc_fill_spe_summary_i,
  output logic                                    tc_fill_squashed_o,

  // ---------------------------------------------------------------------------
  // Consolidated Performance Telemetry Outputs
  // ---------------------------------------------------------------------------
  output logic [31:0]                             cnt_asb_armed_hit_o,
  output logic [31:0]                             cnt_asb_fallback_o,
  output logic [31:0]                             cnt_s2_redir_o,
  output logic [31:0]                             cnt_tc_hit_o,
  output logic [31:0]                             cnt_tc_miss_o,
  output logic [31:0]                             cnt_s1_zero_bub_o,
  output logic [31:0]                             cnt_bpu_bubble_o,
  output logic [31:0]                             cnt_predec_redir_o,
  output logic [31:0]                             cnt_shadow_emit_o,
  output logic [31:0]                             cnt_shadow_itlb_emit_o
);

  // ---------------------------------------------------------------------------
  // S0 Fetch PC & Speculative 28-bit GHR State (True Zero-Bubble Direct Drive)
  // ---------------------------------------------------------------------------
  logic [RVI_WORD_PC_W-1:0]  s0_pc_w_q, s0_pc_w_d;
  logic [MTAGE_GHR_T2_L-1:0] s0_ghr_q,  s0_ghr_d;
  logic                      s0_valid;

  logic                      s1_valid_q;
  logic [RVI_WORD_PC_W-1:0]  s1_pc_w_q;
  logic [MTAGE_GHR_T2_L-1:0] s1_ghr_q;

  logic [MTAGE_GHR_T2_L-1:0] s2_ghr_q;

  // uFTB-512 <-> S1 Mini-TAGE wires
  logic                      uftb_s1_valid;
  logic                      uftb_s1_hit;
  logic [BLK_MAX_SLOTS-1:0]  uftb_s1_slot_mask;
  logic [BLK_MAX_SLOTS-1:0]  uftb_s1_base_dir;
  logic [RVI_WORD_PC_W-1:0]  uftb_s1_taken_tgt_w;
  logic [RVI_WORD_PC_W-1:0]  uftb_s1_fallthru_w;

  logic                      mtage_s1_valid;
  logic [BLK_MAX_SLOTS-1:0]  mtage_s1_pred_dir;
  logic                      mtage_s1_hit;
  mtage_prov_e               mtage_s1_prov;
  mtage_meta_t               mtage_s1_meta;

  // S2 MainFTB-8K wires
  logic                      mftb_s2_valid;
  logic                      mftb_s2_hit;
  logic                      mftb_s2_redirect;
  logic [RVI_WORD_PC_W-1:0]  mftb_s2_redir_pc_w;
  logic [BLK_MAX_SLOTS-1:0]  mftb_s2_final_dir;
  logic [BLK_MAX_SLOTS-1:0]  mftb_s2_slot_mask;

  // Predecode Feedback wires
  logic                      predec_redirect;
  logic [RVI_WORD_PC_W-1:0]  predec_redir_pc_w;
  logic [MTAGE_GHR_T2_L-1:0] predec_redir_ghr;
  logic                      predec_ftb_upd_valid;
  logic [RVI_WORD_PC_W-1:0]  predec_ftb_upd_pc_w;
  logic [BLK_MAX_SLOTS-1:0]  predec_ftb_upd_slot_mask;
  logic [BLK_MAX_SLOTS-1:0]  predec_ftb_upd_dom_mask;
  logic [RVI_WORD_PC_W-1:0]  predec_ftb_upd_taken_tgt_w;
  logic [BLK_INST_IDX_W-1:0] predec_ftb_upd_len_m1;

  // FTB Update Arbiter (External Commit/S3 Training > Predecode Auto-Repair)
  logic                      eff_ftb_upd_valid;
  logic [RVI_WORD_PC_W-1:0]  eff_ftb_upd_pc_w;
  logic [BLK_MAX_SLOTS-1:0]  eff_ftb_upd_slot_mask;
  logic [BLK_MAX_SLOTS-1:0]  eff_ftb_upd_dom_mask;
  logic [RVI_WORD_PC_W-1:0]  eff_ftb_upd_taken_tgt_w;
  logic [BLK_INST_IDX_W-1:0] eff_ftb_upd_len_m1;

  always_comb begin
    if (ftb_upd_valid_i) begin
      eff_ftb_upd_valid       = 1'b1;
      eff_ftb_upd_pc_w        = ftb_upd_pc_w_i;
      eff_ftb_upd_slot_mask   = ftb_upd_slot_mask_i;
      eff_ftb_upd_dom_mask    = ftb_upd_dom_mask_i;
      eff_ftb_upd_taken_tgt_w = ftb_upd_taken_tgt_w_i;
      eff_ftb_upd_len_m1      = ftb_upd_len_m1_i;
    end else begin
      eff_ftb_upd_valid       = predec_ftb_upd_valid;
      eff_ftb_upd_pc_w        = predec_ftb_upd_pc_w;
      eff_ftb_upd_slot_mask   = predec_ftb_upd_slot_mask;
      eff_ftb_upd_dom_mask    = predec_ftb_upd_dom_mask;
      eff_ftb_upd_taken_tgt_w = predec_ftb_upd_taken_tgt_w;
      eff_ftb_upd_len_m1      = predec_ftb_upd_len_m1;
    end
  end

  // S1 Next-PC & Unified 6-Slot Speculative GHR Computation
  logic [BLK_MAX_SLOTS-1:0]  s1_eff_slot_mask;
  logic                      s1_any_taken;
  logic [RVI_WORD_PC_W-1:0]  s1_next_pc_w;
  logic [MTAGE_GHR_T2_L-1:0] s1_next_ghr;
  logic [MTAGE_GHR_T2_L-1:0] s2_redir_ghr;
  logic                      any_redir;

  always_comb begin
    s1_eff_slot_mask = uftb_s1_hit ? uftb_s1_slot_mask : '0;
    s1_any_taken     = uftb_s1_hit && (|(mtage_s1_pred_dir & uftb_s1_slot_mask));
    s1_next_pc_w     = s1_any_taken ? uftb_s1_taken_tgt_w : uftb_s1_fallthru_w;
    s1_next_ghr      = mtage_ghr_shift_block(s1_ghr_q, s1_eff_slot_mask, mtage_s1_pred_dir);

    s2_redir_ghr     = mtage_ghr_shift_block(s2_ghr_q, mftb_s2_slot_mask, mftb_s2_final_dir);
    any_redir        = be_redirect_i || predec_redirect || s3_redirect_i || mftb_s2_redirect;
    s0_valid         = fetch_en_i && !any_redir;

    // Strict Next-PC / Next-GHR Arbitration: BE > Predecode > S3 > S2 > S1 > Held S0
    if (be_redirect_i) begin
      s0_pc_w_d = be_redir_pc_w_i;
      s0_ghr_d  = be_redir_ghr_i;
    end else if (predec_redirect) begin
      s0_pc_w_d = predec_redir_pc_w;
      s0_ghr_d  = predec_redir_ghr;
    end else if (s3_redirect_i) begin
      s0_pc_w_d = s3_redir_pc_w_i;
      s0_ghr_d  = s3_redir_ghr_i;
    end else if (mftb_s2_redirect) begin
      s0_pc_w_d = mftb_s2_redir_pc_w;
      s0_ghr_d  = s2_redir_ghr;
    end else if (s1_valid_q) begin
      s0_pc_w_d = s1_next_pc_w;
      s0_ghr_d  = s1_next_ghr;
    end else begin
      s0_pc_w_d = s0_pc_w_q;
      s0_ghr_d  = s0_ghr_q;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s0_pc_w_q         <= RESET_PC_W;
      s0_ghr_q          <= '0;
      s1_valid_q        <= 1'b0;
      s1_pc_w_q         <= RESET_PC_W;
      s1_ghr_q          <= '0;
      s2_ghr_q          <= '0;
      cnt_s1_zero_bub_o <= 32'd0;
      cnt_bpu_bubble_o  <= 32'd0;
    end else if (any_redir) begin
      s0_pc_w_q         <= s0_pc_w_d;
      s0_ghr_q          <= s0_ghr_d;
      s1_valid_q        <= 1'b0;
      if (fetch_en_i && !fe_stall_i) begin
        cnt_bpu_bubble_o <= cnt_bpu_bubble_o + 32'd1;
      end
    end else if (!fe_stall_i && fetch_en_i) begin
      s0_pc_w_q         <= s0_pc_w_d + 62'd16;
      s0_ghr_q          <= s0_ghr_d;
      s1_valid_q        <= 1'b1;
      s1_pc_w_q         <= s0_pc_w_d;
      s1_ghr_q          <= s0_ghr_d;
      s2_ghr_q          <= s1_ghr_q;
      if (s1_valid_q) begin
        cnt_s1_zero_bub_o <= cnt_s1_zero_bub_o + 32'd1;
      end else begin
        cnt_bpu_bubble_o  <= cnt_bpu_bubble_o + 32'd1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // [1] S1 True Zero-Bubble uFTB-512 (Pure 32-bit RVI, S1_FWD_ON_COLL=0)
  // ---------------------------------------------------------------------------
  uftb_512_rvi #(
    .S1_FWD_ON_COLL (S1_FWD_ON_COLL)
  ) u_uftb_512 (
    .clk               (clk),
    .rst_n             (rst_n),
    .s0_valid_i        (s0_valid),
    .s0_stall_i        (fe_stall_i),
    .s0_pc_w_i         (s0_pc_w_d),
    .s1_valid_o        (uftb_s1_valid),
    .s1_hit_o          (uftb_s1_hit),
    .s1_slot_mask_o    (uftb_s1_slot_mask),
    .s1_base_dir_o     (uftb_s1_base_dir),
    .s1_taken_tgt_w_o  (uftb_s1_taken_tgt_w),
    .s1_fallthru_w_o   (uftb_s1_fallthru_w),
    .upd_valid_i       (eff_ftb_upd_valid),
    .upd_pc_w_i        (eff_ftb_upd_pc_w),
    .upd_slot_mask_i   (eff_ftb_upd_slot_mask),
    .upd_dom_mask_i    (eff_ftb_upd_dom_mask),
    .upd_taken_tgt_w_i (eff_ftb_upd_taken_tgt_w),
    .upd_len_m1_i      (eff_ftb_upd_len_m1)
  );

  // ---------------------------------------------------------------------------
  // [2] 3.500 KiB Single-Cycle S1 Mini-TAGE (Parallel with uFTB-512)
  // ---------------------------------------------------------------------------
  s1_minitage #(
    .S1_FWD_ON_COLL (S1_FWD_ON_COLL)
  ) u_s1_minitage (
    .clk              (clk),
    .rst_n            (rst_n),
    .s0_valid_i       (s0_valid),
    .s0_stall_i       (fe_stall_i),
    .s0_pc_w_i        (s0_pc_w_d),
    .s0_ghr_i         (s0_ghr_d),
    .s1_uftb_dir_i    (uftb_s1_base_dir),
    .s1_valid_o       (mtage_s1_valid),
    .s1_pred_dir_o    (mtage_s1_pred_dir),
    .s1_mtage_hit_o   (mtage_s1_hit),
    .s1_provider_o    (mtage_s1_prov),
    .s1_meta_o        (mtage_s1_meta),
    .upd_valid_i      (mtage_upd_valid_i),
    .upd_slot_mask_i  (mtage_upd_slot_mask_i),
    .upd_actual_dir_i (mtage_upd_actual_dir_i),
    .upd_misp_i       (mtage_upd_misp_i),
    .upd_meta_i       (mtage_upd_meta_i)
  );

  // ---------------------------------------------------------------------------
  // [3] S2 MainFTB-8K (Preserves S1 Mini-TAGE Direction on Hit)
  // ---------------------------------------------------------------------------
  main_ftb_8k_rvi u_main_ftb_8k (
    .clk                  (clk),
    .rst_n                (rst_n),
    .s0_valid_i           (s0_valid),
    .s0_stall_i           (fe_stall_i),
    .s0_flush_i           (any_redir),
    .s0_pc_w_i            (s0_pc_w_d),
    .s1_flush_i           (any_redir),
    .s1_mtage_hit_i       (mtage_s1_hit),
    .s1_pred_dir_i        (mtage_s1_pred_dir),
    .s1_pred_next_pc_w_i  (s1_next_pc_w),
    .s2_valid_o           (mftb_s2_valid),
    .s2_hit_o             (mftb_s2_hit),
    .s2_redirect_o        (mftb_s2_redirect),
    .s2_redir_pc_w_o      (mftb_s2_redir_pc_w),
    .s2_final_dir_o       (mftb_s2_final_dir),
    .s2_slot_mask_o       (mftb_s2_slot_mask),
    .upd_valid_i          (eff_ftb_upd_valid),
    .upd_pc_w_i           (eff_ftb_upd_pc_w),
    .upd_slot_mask_i      (eff_ftb_upd_slot_mask),
    .upd_dom_mask_i       (eff_ftb_upd_dom_mask),
    .upd_taken_tgt_w_i    (eff_ftb_upd_taken_tgt_w),
    .upd_len_m1_i         (eff_ftb_upd_len_m1)
  );

  // ---------------------------------------------------------------------------
  // [4] 2-Entry Ahead-Shadow Buffer (ASB) & Strict 1R1W S3 SRAM Controller
  // ---------------------------------------------------------------------------
  fe_redir_src_e unused_active_redir;
  logic [31:0]   unused_cnt_total_blk, unused_cnt_ahead_s3, unused_cnt_fb_s3, unused_cnt_be;

  asb_ahead_ctrl u_asb_ctrl (
    .clk                     (clk),
    .rst_n                   (rst_n),
    .fe_stall_i              (fe_stall_i),
    .be_redirect_i           (be_redirect_i),
    .be_redir_pc_w_i         (be_redir_pc_w_i),
    .be_redir_ghr_i          (be_redir_ghr_i[ASB_GHR_TAG_W-1:0]),
    .predec_redirect_i       (predec_redirect),
    .predec_redir_pc_w_i     (predec_redir_pc_w),
    .predec_redir_ghr_i      (predec_redir_ghr[ASB_GHR_TAG_W-1:0]),
    .s3_redirect_i           (s3_redirect_i),
    .s3_redir_pc_w_i         (s3_redir_pc_w_i),
    .s3_redir_ghr_i          (s3_redir_ghr_i[ASB_GHR_TAG_W-1:0]),
    .s2_redirect_i           (mftb_s2_redirect),
    .s2_redir_pc_w_i         (mftb_s2_redir_pc_w),
    .s2_redir_ghr_i          (s2_redir_ghr[ASB_GHR_TAG_W-1:0]),
    .s0_valid_i              (s0_valid),
    .s0_pc_w_i               (s0_pc_w_d),
    .s0_ghr_tag_i            (s0_ghr_d[ASB_GHR_TAG_W-1:0]),
    .s1_valid_i              (s1_valid_q && !any_redir),
    .s1_pc_w_i               (s1_pc_w_q),
    .s1_ghr_tag_i            (s1_ghr_q[ASB_GHR_TAG_W-1:0]),
    .s1_next_pc_w_i          (s1_next_pc_w),
    .s1_next_ghr_tag_i       (s1_next_ghr[ASB_GHR_TAG_W-1:0]),
    .s1_mtage_hit_i          (mtage_s1_hit),
    .s3_sram_re_o            (s3_sram_re_o),
    .s3_sram_raddr_o         (s3_sram_raddr_o),
    .s3_sram_is_ahead_o      (s3_sram_is_ahead_o),
    .s3_sram_rdata_i         (s3_sram_rdata_i),
    .s1_asb_hit_o            (s1_asb_hit_o),
    .s1_asb_fallback_o       (s1_asb_fallback_o),
    .s1_asb_payload_o        (s1_asb_payload_o),
    .asb_state_o             (asb_state_o),
    .active_redir_o          (unused_active_redir),
    .cnt_total_blk_o         (unused_cnt_total_blk),
    .cnt_asb_armed_hit_o     (cnt_asb_armed_hit_o),
    .cnt_asb_fallback_o      (cnt_asb_fallback_o),
    .cnt_s2_redir_o          (cnt_s2_redir_o),
    .cnt_ahead_s3_redir_o    (unused_cnt_ahead_s3),
    .cnt_fallback_s3_redir_o (unused_cnt_fb_s3),
    .cnt_be_redir_o          (unused_cnt_be)
  );

  // ---------------------------------------------------------------------------
  // [5] 512-Entry Pure 32-bit RVI Decoded Trace Cache (64 KiB) + L1I Arbiter
  // ---------------------------------------------------------------------------
  logic [31:0]              unused_cnt_fence_i, unused_cnt_tfb_commit, unused_cnt_tfb_squash;
  logic                     shadow_pf_l1i;
  logic [2:0]               unused_shadow_hop;
  logic                     eff_pf_req_valid;
  logic [RVI_WORD_PC_W-1:0] eff_pf_req_pc_w;

  // External FDIP/PF port has priority; otherwise Mode C Shadow Walker feeds idle L1I port
  assign eff_pf_req_valid = pf_req_valid_i ? 1'b1          : (shadow_pf_valid_o && shadow_pf_l1i);
  assign eff_pf_req_pc_w  = pf_req_valid_i ? pf_req_pc_w_i : shadow_pf_pc_w_o;

  tc_512_rvi #(
    .TC_BANK_UOPS (TC_BANK_UOPS),
    .TC_UOP_W     (TC_UOP_W)
  ) u_tc_512 (
    .clk                 (clk),
    .rst_n               (rst_n),
    .fence_i_i           (fence_i_i),
    .smc_inv_valid_i     (smc_inv_valid_i),
    .smc_inv_pc_w_i      (smc_inv_pc_w_i),
    .req_valid_i         (s1_valid_q && !any_redir),
    .req_stall_i         (fe_stall_i),
    .req_pc_w_i          (s1_pc_w_q),
    .req_pred_dir_i      (mtage_s1_pred_dir),
    .tc_resp_valid_o     (tc_resp_valid_o),
    .tc_hit_o            (tc_hit_o),
    .tc_miss_o           (tc_miss_o),
    .tc_bank_b_active_o  (tc_bank_b_active_o),
    .tc_uop_cnt_m1_o     (tc_uop_cnt_m1_o),
    .tc_uops_a_o           (tc_uops_a_o),
    .tc_uops_b_o           (tc_uops_b_o),
    .tc_spe_valid_o        (tc_spe_valid_o),
    .tc_spe_slt_rd_mask_o  (tc_spe_slt_rd_mask_o),
    .tc_spe_load_rd_mask_o (tc_spe_load_rd_mask_o),
    .tc_spe_call_valid_o   (tc_spe_call_valid_o),
    .tc_spe_ret_valid_o    (tc_spe_ret_valid_o),
    .pf_req_valid_i        (eff_pf_req_valid),
    .pf_req_pc_w_i       (eff_pf_req_pc_w),
    .pf_req_grant_o      (pf_req_grant_o),
    .l1i_req_valid_o     (l1i_req_valid_o),
    .l1i_req_is_pf_o     (l1i_req_is_pf_o),
    .l1i_req_pc_w_o      (l1i_req_pc_w_o),
    .l1i_fetch_cancel_o  (l1i_fetch_cancel_o),
    .fill_start_i        (tc_fill_start_i),
    .fill_commit_i       (tc_fill_commit_i),
    .fill_pc_w_i         (tc_fill_pc_w_i),
    .fill_br_dir_i       (tc_fill_br_dir_i),
    .fill_br_mask_i      (tc_fill_br_mask_i),
    .fill_uop_cnt_m1_i   (tc_fill_uop_cnt_m1_i),
    .fill_uops_a_i       (tc_fill_uops_a_i),
    .fill_uops_b_i       (tc_fill_uops_b_i),
    .fill_spe_summary_i  (tc_fill_spe_summary_i),
    .fill_squashed_o     (tc_fill_squashed_o),
    .cnt_tc_hit_o        (cnt_tc_hit_o),
    .cnt_tc_miss_o       (cnt_tc_miss_o),
    .cnt_fence_i_flush_o (unused_cnt_fence_i),
    .cnt_tfb_commit_o    (unused_cnt_tfb_commit),
    .cnt_tfb_squash_o    (unused_cnt_tfb_squash)
  );

  // ---------------------------------------------------------------------------
  // [6] Pure 32-bit RVI 16-Lane Predecode Checker, FTB Repair & SPE Extractor
  // ---------------------------------------------------------------------------
  logic [31:0] unused_cnt_predec_fh, unused_cnt_predec_mj;

  rvi_predec_fb u_rvi_predec_fb (
    .clk                          (clk),
    .rst_n                        (rst_n),
    .flush_i                      (be_redirect_i),
    .l1i_resp_valid_i             (l1i_resp_valid_i),
    .l1i_resp_pc_w_i              (l1i_resp_pc_w_i),
    .l1i_resp_insns_i             (l1i_resp_insns_i),
    .l1i_resp_ckpt_i              (l1i_resp_ckpt_i),
    .l1i_resp_pred_next_w_i       (l1i_resp_pred_next_w_i),
    .predec_redirect_o            (predec_redirect),
    .predec_redir_pc_w_o          (predec_redir_pc_w),
    .predec_redir_ghr_o           (predec_redir_ghr),
    .predec_false_hit_o           (predec_false_hit_o),
    .predec_missed_jal_o          (predec_missed_jal_o),
    .predec_bad_target_o          (predec_bad_target_o),
    .predec_ftb_upd_valid_o       (predec_ftb_upd_valid),
    .predec_ftb_upd_pc_w_o        (predec_ftb_upd_pc_w),
    .predec_ftb_upd_slot_mask_o   (predec_ftb_upd_slot_mask),
    .predec_ftb_upd_dom_mask_o    (predec_ftb_upd_dom_mask),
    .predec_ftb_upd_taken_tgt_w_o (predec_ftb_upd_taken_tgt_w),
    .predec_ftb_upd_len_m1_o      (predec_ftb_upd_len_m1),
    .spe_valid_o                  (spe_valid_o),
    .spe_slot_rs1_o               (spe_slot_rs1_o),
    .spe_slot_rs2_o               (spe_slot_rs2_o),
    .spe_slot_rs2_zero_o          (spe_slot_rs2_zero_o),
    .spe_slt_rd_mask_o            (spe_slt_rd_mask_o),
    .spe_load_rd_mask_o           (spe_load_rd_mask_o),
    .spe_call_valid_o             (spe_call_valid_o),
    .spe_ret_valid_o              (spe_ret_valid_o),
    .cnt_predec_redir_o           (cnt_predec_redir_o),
    .cnt_predec_false_hit_o       (unused_cnt_predec_fh),
    .cnt_predec_missed_jal_o      (unused_cnt_predec_mj)
  );

  assign predec_redirect_o = predec_redirect;

  // ---------------------------------------------------------------------------
  // [7] Mode C: Pure-RVI 10.22 KiB Macro-Twig Shadow Prefetcher + TC ITLB Gate
  // ---------------------------------------------------------------------------
  rvi_shadow_pf #(
    .TC_WIN_SIZE         (SHADOW_TC_WIN_SIZE),
    .TC_ITLB_GATE_THRESH (SHADOW_TC_GATE_THRESH)
  ) u_rvi_shadow_pf (
    .clk                    (clk),
    .rst_n                  (rst_n),
    .csr_shadow_pf_en_i     (csr_shadow_pf_en_i),
    .csr_force_itlb_pf_i    (csr_force_itlb_pf_i),
    .redir_valid_i          (any_redir),
    .redir_pc_w_i           (s0_pc_w_d),
    .train_valid_i          (s1_valid_q && !any_redir),
    .train_src_pc_w_i       (s1_pc_w_q),
    .train_dst_pc_w_i       (s1_next_pc_w),
    .tc_resp_valid_i        (tc_resp_valid_o),
    .tc_hit_i               (tc_hit_o),
    .pf_req_valid_o         (shadow_pf_valid_o),
    .pf_req_pc_w_o          (shadow_pf_pc_w_o),
    .pf_req_l1i_o           (shadow_pf_l1i),
    .pf_req_l2i_o           (shadow_pf_l2i_o),
    .pf_req_l1_itlb_o       (shadow_pf_l1_itlb_o),
    .pf_req_stlb_o          (shadow_pf_stlb_o),
    .pf_req_hop_o           (unused_shadow_hop),
    .shadow_itlb_gate_en_o  (shadow_itlb_gate_en_o),
    .cnt_shadow_emit_o      (cnt_shadow_emit_o),
    .cnt_shadow_itlb_emit_o (cnt_shadow_itlb_emit_o)
  );

  // S1 Pipeline Sideband & Bit-Exact Checkpoint Exports
  assign s1_valid_o      = s1_valid_q && !any_redir;
  assign s1_pc_w_o       = s1_pc_w_q;
  assign s1_next_pc_w_o  = s1_next_pc_w;
  assign s1_pred_dir_o   = mtage_s1_pred_dir;
  assign s1_mtage_hit_o  = mtage_s1_hit;
  assign s1_mtage_meta_o = mtage_s1_meta;

  always_comb begin
    s1_ckpt_o.pc_w       = s1_pc_w_q;
    s1_ckpt_o.ghr_pre    = s1_ghr_q;
    s1_ckpt_o.ghr_post   = s1_next_ghr;
    s1_ckpt_o.slot_mask  = s1_eff_slot_mask;
    s1_ckpt_o.pred_dir   = mtage_s1_pred_dir;
    s1_ckpt_o.mtage_hit  = mtage_s1_hit;
    s1_ckpt_o.mtage_meta = mtage_s1_meta;
  end

endmodule : mtp3t_fe_3g_plus_top
