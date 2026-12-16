// =============================================================================
// Module      : semantage_top
// Description : Top-Level SEMANTAGE Branch Prediction Unit (BPU) for RV64.
//               Parameterized for both SEMANTAGE-64 (30-bank, 63.869 KiB) and
//               SEMANTAGE-192 (40-bank, 191.192 KiB).
//               3-Cycle High-Frequency Pipeline:
//                 S0 : Index/Hash generation, SPE feature packing, SRAM launch
//                 S1 : 1RW SRAM read return & parallel Tag comparison
//                 S2 : Longest-history TAGE arbitration, Trimmed Loop override,
//                      and balanced SPE fusion adder tree
//               Zero backend execution-value forwarding ports required.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_top
  import semantage_pkg::*;
#(
  parameter semantage_cfg_e CFG = CFG_SEMANTAGE_192,
  localparam semantage_params_t P = get_semantage_params(CFG),
  localparam int unsigned CKPT_W  = $clog2(P.ckpt_depth)
) (
  input  logic         clk,
  input  logic         rst_n,

  // Decode-stage metadata stream (PPU/CRCU/IFFU tracking)
  input  decode_info_t dec_i,

  // S0 Fetch / Branch Prediction Request
  input  pred_req_t    pred_req_i,

  // S2 Branch Prediction Response (3-cycle latency)
  output pred_resp_t   pred_resp_o,

  // S0 Snapshot Metadata Out (to FTQ for backend commit update)
  output logic [63:0]  ftq_semantic_feat_o,
  output logic [63:0]  ftq_ras_hist_o,
  output logic [55:0]  ftq_flow_hist_o,
  output logic [63:0]  ftq_ghist_low_o,
  output logic [26:0]  ftq_phist_o,

  // Backend Commit / Mispredict Redirect Update
  input  update_req_t  upd_i
);

  // ---------------------------------------------------------------------------
  // Speculative Checkpoint Allocator (Circular ID Counter)
  // ---------------------------------------------------------------------------
  logic [CKPT_W-1:0] ckpt_wr_ptr_q;
  logic              ckpt_alloc;
  logic              ckpt_recover;
  logic [CKPT_W-1:0] ckpt_recover_id;

  assign ckpt_alloc      = pred_req_i.valid && !ckpt_recover;
  assign ckpt_recover    = upd_i.valid && upd_i.mispredict;
  assign ckpt_recover_id = upd_i.ckpt_id[CKPT_W-1:0];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ckpt_wr_ptr_q <= '0;
    end else if (ckpt_recover) begin
      ckpt_wr_ptr_q <= ckpt_recover_id + CKPT_W'(1);
    end else if (ckpt_alloc) begin
      ckpt_wr_ptr_q <= ckpt_wr_ptr_q + CKPT_W'(1);
    end
  end

  // ---------------------------------------------------------------------------
  // Pipeline Metadata Tracking (S0 -> S1 -> S2)
  // ---------------------------------------------------------------------------
  logic [7:0]        s1_req_id_q, s2_req_id_q;
  logic [63:0]       s1_pc_q,     s2_pc_q;
  logic [CKPT_W-1:0] s1_ckpt_q,   s2_ckpt_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_req_id_q <= 8'd0;
      s2_req_id_q <= 8'd0;
      s1_pc_q     <= 64'd0;
      s2_pc_q     <= 64'd0;
      s1_ckpt_q   <= '0;
      s2_ckpt_q   <= '0;
    end else begin
      s1_req_id_q <= pred_req_i.req_id;
      s1_pc_q     <= pred_req_i.pc;
      s1_ckpt_q   <= ckpt_wr_ptr_q;

      s2_req_id_q <= s1_req_id_q;
      s2_pc_q     <= s1_pc_q;
      s2_ckpt_q   <= s1_ckpt_q;
    end
  end

  // ---------------------------------------------------------------------------
  // 1. Capacity-Aware Bank-Dense TAGE Core (30-bank 64K / 40-bank 192K)
  // ---------------------------------------------------------------------------
  logic              s0_ghist_valid;
  logic [63:0]       s0_ghist_low;
  logic [26:0]       s0_phist;
  logic              s2_tage_valid;
  logic              s2_tage_pred;
  logic              s2_alt_pred;
  logic              s2_tage_hit;
  logic [5:0]        s2_provider_bank;
  logic [5:0]        s2_alt_bank;
  logic signed [3:0] s2_provider_ctr;

  logic              s2_final_dir;

  semantage_tage_core #(
    .CFG (CFG)
  ) u_tage_core (
    .clk                (clk),
    .rst_n              (rst_n),
    .s0_req_i           (pred_req_i),
    .ckpt_alloc_i       (ckpt_alloc),
    .ckpt_alloc_id_i    (ckpt_wr_ptr_q),
    .ckpt_recover_i     (ckpt_recover),
    .ckpt_recover_id_i  (ckpt_recover_id),
    .spec_br_valid_i    (s2_tage_valid),
    .spec_br_taken_i    (s2_final_dir),
    .spec_br_pc_i       (s2_pc_q),
    .upd_i              (upd_i),
    .s0_ghist_low_o     (s0_ghist_low),
    .s0_phist_o         (s0_phist),
    .s2_valid_o         (s2_tage_valid),
    .s2_tage_pred_o     (s2_tage_pred),
    .s2_alt_pred_o      (s2_alt_pred),
    .s2_hit_o           (s2_tage_hit),
    .s2_provider_bank_o (s2_provider_bank),
    .s2_alt_bank_o      (s2_alt_bank),
    .s2_provider_ctr_o  (s2_provider_ctr)
  );

  // ---------------------------------------------------------------------------
  // 2. Semantic Provenance Engine (SPE: PPU + CRCU + IFFU)
  // ---------------------------------------------------------------------------
  logic               s2_spe_valid;
  logic signed [11:0] s2_spe_sum;

  semantage_spe #(
    .CFG (CFG)
  ) u_spe (
    .clk                (clk),
    .rst_n              (rst_n),
    .dec_i              (dec_i),
    .s0_req_i           (pred_req_i),
    .s0_dir_ghist_i     (s0_ghist_low[27:0]),
    .ckpt_alloc_i       (ckpt_alloc),
    .ckpt_alloc_id_i    (ckpt_wr_ptr_q),
    .ckpt_recover_i     (ckpt_recover),
    .ckpt_recover_id_i  (ckpt_recover_id),
    .upd_i              (upd_i),
    .s0_semantic_feat_o (ftq_semantic_feat_o),
    .s0_ras_hist_o      (ftq_ras_hist_o),
    .s0_flow_hist_o     (ftq_flow_hist_o),
    .s2_valid_o         (s2_spe_valid),
    .s2_spe_sum_o       (s2_spe_sum)
  );

  assign ftq_ghist_low_o = s0_ghist_low;
  assign ftq_phist_o     = s0_phist;

  // ---------------------------------------------------------------------------
  // 3. Trimmed 4-Way Loop Override (0.24% at 64K / 0.16% at 192K)
  // ---------------------------------------------------------------------------
  logic s2_loop_valid;
  logic s2_loop_override;
  logic s2_loop_dir;

  semantage_loop #(
    .LOGL (P.logl)
  ) u_loop (
    .clk           (clk),
    .rst_n         (rst_n),
    .s0_valid_i    (pred_req_i.valid),
    .s0_pc_i       (pred_req_i.pc),
    .upd_valid_i   (upd_i.valid),
    .upd_pc_i      (upd_i.pc),
    .upd_taken_i   (upd_i.taken),
    .s2_valid_o    (s2_loop_valid),
    .s2_override_o (s2_loop_override),
    .s2_pred_dir_o (s2_loop_dir)
  );

  // ---------------------------------------------------------------------------
  // 4. S2 Final Fusion Decision (TAGE Core + Loop Override + SPE Fusion)
  //    Dynamic threshold guards against low-confidence SPE inversions.
  // ---------------------------------------------------------------------------
  logic signed [7:0]  spe_thresh_q;
  logic               s2_base_dir;
  logic signed [11:0] s2_tage_bias;
  logic signed [11:0] s2_total_sum;
  logic [11:0]        s2_abs_sum;
  logic               s2_spe_invert;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      spe_thresh_q <= 8'sd35;
    end else if (upd_i.valid) begin
      // Adaptive SPE confidence threshold update
      if ((upd_i.pred_dir != upd_i.tage_pred)) begin
        if (upd_i.pred_dir == upd_i.taken) begin
          if (spe_thresh_q > 8'sd12) spe_thresh_q <= spe_thresh_q - 8'sd1;
        end else begin
          if (spe_thresh_q < 8'sd96) spe_thresh_q <= spe_thresh_q + 8'sd2;
        end
      end
    end
  end

  always_comb begin
    // Step 1: Trimmed Loop override sits transparently between TAGE and SPE
    s2_base_dir  = s2_loop_override ? s2_loop_dir : s2_tage_pred;

    // Step 2: Weighted TAGE confidence + SPE semantic sum
    s2_tage_bias = s2_tage_hit
                   ? ((12'(s2_provider_ctr) <<< 3) + 12'sd4)
                   : (s2_base_dir ? 12'sd12 : -12'sd12);
    s2_total_sum = s2_tage_bias + s2_spe_sum;
    s2_abs_sum   = s2_total_sum[11] ? (-s2_total_sum) : s2_total_sum;

    // Step 3: Allow SPE to invert TAGE only when fused confidence exceeds threshold
    s2_spe_invert = (!s2_loop_override) &&
                    (s2_abs_sum > {4'd0, spe_thresh_q}) &&
                    ((~s2_total_sum[11]) != s2_base_dir);
    s2_final_dir  = s2_spe_invert ? (~s2_base_dir) : s2_base_dir;
  end

  // ---------------------------------------------------------------------------
  // S2 Response Packing
  // ---------------------------------------------------------------------------
  always_comb begin
    pred_resp_o.valid         = s2_tage_valid;
    pred_resp_o.req_id        = s2_req_id_q;
    pred_resp_o.pred_dir      = s2_final_dir;
    pred_resp_o.tage_pred     = s2_tage_pred;
    pred_resp_o.alt_pred      = s2_alt_pred;
    pred_resp_o.loop_override = s2_loop_override;
    pred_resp_o.spe_override  = s2_spe_invert;
    pred_resp_o.provider_bank = s2_provider_bank;
    pred_resp_o.alt_bank      = s2_alt_bank;
    pred_resp_o.spe_sum       = s2_spe_sum;
    pred_resp_o.ckpt_id       = 3'(s2_ckpt_q);
  end

endmodule : semantage_top
