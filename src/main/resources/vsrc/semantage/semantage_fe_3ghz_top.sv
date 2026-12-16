// =============================================================================
// Module      : semantage_fe_3ghz_top
// Description : Production 3.0 GHz Multi-Level Overriding Frontend Top-Level
//               integrating:
//                 - S1 (1c, Zero-Bubble) : uFTB-256 (semantage_uftb_s1)
//                 - S2 (2c, +1c Override): MainFTB-4K + RAS-32 + ITTAGE-1K
//                 - S3 (3c, +2c Override): Single-Copy 37-Bank SEMANTAGE-MTP
//                                          (179.442 KiB) + Path B Async SPE
//                 - Lookahead FTQ (64e)  : Multi-Segment Trace Descriptor +
//                                          Slot-Level Intra-Block Partial Rollback
//                 - Shadow Prefetcher    : Gated Macro-Twig Shadow Walker
//                                          (10.219 KiB, Hop 1..2 ITLB gated)
//
// Total BPU + Macro-Twig Core Footprint: 189.661 KiB (<= 192.000 KiB budget)
// Target Clock Period                  : 333 ps (3.0 GHz, N5/N3 standard cell)
// Standard                             : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_fe_3ghz_top
  import semantage_pkg::*;
  import semantage_fe_pkg::*;
(
  input  logic                    clk,
  input  logic                    rst_n,

  // Reset Boot Vector & Global Frontend Stall
  input  logic [63:0]             boot_pc_i,
  input  logic                    fe_enable_i,

  // Decoupled Pre-Decode Metadata for Path B Async SPE (ppu_lag=3 macro-blocks)
  input  decode_info_t            dec_info_i,
  input  logic [3:0][4:0]         predec_slot_rs1_i,
  input  logic [3:0][4:0]         predec_slot_rs2_i,
  input  logic [3:0]              predec_slot_rs2_zero_i,

  // Lookahead FTQ -> I-Cache Fetch Dispatch Interface
  output logic                    fetch_req_valid_o,
  output ftq_trace_desc_t         fetch_req_desc_o,
  output logic [FTQ_PTR_BITS-1:0] fetch_req_idx_o,
  input  logic                    fetch_req_ready_i,

  // Gated Macro-Twig Shadow Prefetcher -> L1I / L2I / ITLB Interface
  output shadow_pf_req_t          shadow_pf_req_o,

  // Backend Commit / Mispredict Redirect Interface
  input  fe_commit_t              commit_i,

  // Partial Rollback & Pipeline Observability Outputs
  output logic                    partial_rollback_o,
  output logic [1:0]              preserved_slots_o,
  output logic                    s2_override_o,
  output logic                    s3_override_o
);

  // ---------------------------------------------------------------------------
  // Internal Wires & Pipeline Tracking
  // ---------------------------------------------------------------------------
  logic [63:0]             pc_q;
  logic [63:0]             path_hist_q;
  logic                    ftq_full;
  logic                    s0_valid;

  uftb_resp_t              s1_uftb_resp;
  mftb_resp_t              s2_mftb_resp;
  s3_pred_resp_t           s3_tage_resp;

  logic [63:0]             ras_top_pc;
  logic [RAS_PTR_BITS-1:0] ras_sp;
  logic                    ras_ret_taint_vld;
  logic [8:0]              ras_ret_taint_fp;
  logic [63:0]             ras_crcu_hist;
  logic [CKPT_BITS-1:0]    s0_ckpt_id;

  logic [FTQ_PTR_BITS-1:0] s1_ftq_idx;
  logic [FTQ_PTR_BITS-1:0] s2_ftq_idx_q;
  logic [FTQ_PTR_BITS-1:0] s3_ftq_idx_q;

  logic                    be_redirect;
  logic                    s3_override;
  logic                    s2_override;
  logic [63:0]             restart_pc;

  assign be_redirect   = commit_i.valid && commit_i.mispredict;
  assign s3_override   = s3_tage_resp.valid && s3_tage_resp.override && !be_redirect;
  assign s2_override   = s2_mftb_resp.valid && s2_mftb_resp.override && !be_redirect && !s3_override;
  assign s2_override_o = s2_override;
  assign s3_override_o = s3_override;

  assign s0_valid = fe_enable_i && !ftq_full && !be_redirect;

  // ---------------------------------------------------------------------------
  // 1. Overriding Next-PC Generator (Priority: Backend > S3 > S2 > S1 uFTB)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc_q        <= boot_pc_i;
      path_hist_q <= 64'd0;
    end else if (be_redirect) begin
      pc_q        <= restart_pc;
      path_hist_q <= (path_hist_q << 2) ^ {58'd0, commit_i.start_pc[7:2]};
    end else if (s3_override) begin
      pc_q        <= s3_tage_resp.next_pc;
    end else if (s2_override) begin
      pc_q        <= s2_mftb_resp.next_pc;
    end else if (s0_valid) begin
      pc_q        <= s1_uftb_resp.valid ? s1_uftb_resp.next_pc : (pc_q + 64'd24);
      path_hist_q <= (path_hist_q << 2) ^ {58'd0, pc_q[7:2]};
    end
  end

  // Track FTQ index down S1 -> S2 -> S3 pipeline
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s2_ftq_idx_q <= '0;
      s3_ftq_idx_q <= '0;
    end else begin
      s2_ftq_idx_q <= s1_ftq_idx;
      s3_ftq_idx_q <= s2_ftq_idx_q;
    end
  end

  // ---------------------------------------------------------------------------
  // 2. Stage S1: Zero-Bubble uFTB-256 (1-Cycle)
  // ---------------------------------------------------------------------------
  semantage_uftb_s1 u_uftb_s1 (
    .clk          (clk),
    .rst_n        (rst_n),
    .req_valid_i  (s0_valid),
    .req_pc_i     (pc_q),
    .ras_top_pc_i (ras_top_pc),
    .resp_o       (s1_uftb_resp),
    .commit_i     (commit_i)
  );

  // ---------------------------------------------------------------------------
  // 2b. Unified Speculative NOS RAS-32 + CRCU (Zero Duplicate Call-Stack)
  //     - Feeds zero-bubble ras_top_pc to S1 uFTB and S2 MainFTB
  //     - Feeds exact ras_crcu_hist + RET->a0 taint to S3 SEMANTAGE & PPU
  //     - Checkpoints on exact S0 s0_ckpt_id (fixing S3-delayed ckpt skew)
  // ---------------------------------------------------------------------------
  semantage_ras_crcu u_ras_crcu (
    .clk                     (clk),
    .rst_n                   (rst_n),
    .spec_valid_i            (s1_uftb_resp.valid && s1_uftb_resp.hit),
    .spec_ras_op_i           (s1_uftb_resp.ras_op),
    .spec_br_pc_i            (s1_uftb_resp.start_pc),
    .spec_ret_pc_i           (s1_uftb_resp.start_pc + 64'd4),
    .ov_recover_i            (s2_override || s3_override),
    .ov_from_s3_i            (s3_override),
    .dec_valid_i             (dec_info_i.valid),
    .dec_is_call_i           (dec_info_i.is_call),
    .dec_is_ret_i            (dec_info_i.is_ret),
    .dec_br_pc_i             (dec_info_i.pc),
    .dec_ret_pc_i            (dec_info_i.ret_pc),
    .ckpt_alloc_i            (s0_valid),
    .ckpt_alloc_id_i         (s0_ckpt_id),
    .ckpt_recover_i          (be_redirect),
    .ckpt_recover_id_i       (commit_i.ckpt_id),
    .ckpt_partial_has_call_i (partial_rollback_o && commit_i.preserved_has_call),
    .ckpt_partial_br_pc_i    (commit_i.preserved_call_br_pc),
    .ckpt_partial_ret_pc_i   (commit_i.preserved_call_ret_pc),
    .commit_valid_i          (commit_i.valid),
    .commit_is_call_i        (commit_i.has_call && !commit_i.is_call_ret_fold),
    .commit_is_ret_i         (commit_i.ends_ret && !commit_i.is_call_ret_fold),
    .commit_br_pc_i          (commit_i.start_pc),
    .commit_ret_pc_i         (commit_i.actual_next_pc),
    .ras_top_pc_o            (ras_top_pc),
    .ras_sp_o                (ras_sp),
    .ret_taint_valid_o       (ras_ret_taint_vld),
    .ret_taint_fp_o          (ras_ret_taint_fp),
    .ras_hist_o              (ras_crcu_hist)
  );

  // ---------------------------------------------------------------------------
  // 3. Stage S2: MainFTB-4K + ITTAGE-1K (2-Cycle, consumes unified RAS TOS)
  // ---------------------------------------------------------------------------
  semantage_main_ftb_s2 u_main_ftb_s2 (
    .clk               (clk),
    .rst_n             (rst_n),
    .req_valid_i       (s0_valid),
    .req_pc_i          (pc_q),
    .path_hist_i       (path_hist_q),
    .s1_uftb_resp_i    (s1_uftb_resp),
    .ras_top_pc_i      (ras_top_pc),
    .resp_o            (s2_mftb_resp),
    .commit_i          (commit_i)
  );

  // ---------------------------------------------------------------------------
  // 4. Stage S3: Single-Copy 37-Bank SEMANTAGE-MTP + Path B Async SPE (3-Cycle)
  // ---------------------------------------------------------------------------
  semantage_tage_3ghz_s3 u_tage_s3 (
    .clk                   (clk),
    .rst_n                 (rst_n),
    .req_valid_i           (s0_valid),
    .req_start_pc_i        (pc_q),
    .slot_rs1_i            (predec_slot_rs1_i),
    .slot_rs2_i            (predec_slot_rs2_i),
    .slot_rs2_zero_i       (predec_slot_rs2_zero_i),
    .dec_info_i            (dec_info_i),
    .ras_ret_taint_valid_i (ras_ret_taint_vld),
    .ras_ret_taint_fp_i    (ras_ret_taint_fp),
    .ras_crcu_hist_i       (ras_crcu_hist),
    .s0_ckpt_id_o          (s0_ckpt_id),
    .s2_mftb_resp_i        (s2_mftb_resp),
    .resp_o                (s3_tage_resp),
    .commit_i              (commit_i)
  );

  // ---------------------------------------------------------------------------
  // 5. 64-Entry Lookahead FTQ (Multi-Segment Trace + Slot Partial Rollback)
  // ---------------------------------------------------------------------------
  semantage_lookahead_ftq u_lookahead_ftq (
    .clk                (clk),
    .rst_n              (rst_n),
    .s1_enq_i           (s1_uftb_resp),
    .s1_ras_sp_i        (ras_sp),
    .ftq_full_o         (ftq_full),
    .s1_alloc_idx_o     (s1_ftq_idx),
    .s2_upd_i           (s2_mftb_resp),
    .s2_idx_i           (s2_ftq_idx_q),
    .s3_upd_i           (s3_tage_resp),
    .s3_idx_i           (s3_ftq_idx_q),
    .fetch_req_valid_o  (fetch_req_valid_o),
    .fetch_req_desc_o   (fetch_req_desc_o),
    .fetch_req_idx_o    (fetch_req_idx_o),
    .fetch_req_ready_i  (fetch_req_ready_i),
    .commit_i           (commit_i),
    .partial_rollback_o (partial_rollback_o),
    .preserved_slots_o  (preserved_slots_o),
    .restart_pc_o       (restart_pc)
  );

  // ---------------------------------------------------------------------------
  // 6. Gated Macro-Twig Shadow Prefetcher (10.219 KiB, Off-Critical-Path)
  // ---------------------------------------------------------------------------
  logic        shd_anchor_vld;
  logic [63:0] shd_anchor_pc;
  logic        shd_flush;

  assign shd_flush      = be_redirect || s3_override || s2_override;
  assign shd_anchor_vld = be_redirect || s3_override || s2_override || s0_valid;
  assign shd_anchor_pc  = be_redirect ? restart_pc :
                          s3_override ? s3_tage_resp.next_pc :
                          s2_override ? s2_mftb_resp.next_pc : pc_q;

  semantage_shadow_prefetcher u_shadow_pf (
    .clk            (clk),
    .rst_n          (rst_n),
    .anchor_valid_i (shd_anchor_vld),
    .anchor_pc_i    (shd_anchor_pc),
    .flush_walk_i   (shd_flush),
    .pf_req_o       (shadow_pf_req_o),
    .commit_i       (commit_i)
  );

endmodule : semantage_fe_3ghz_top
