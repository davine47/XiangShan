// =============================================================================
// Module      : semantage_mtp_top
// Description : Top-Level SEMANTAGE-MTP (Multi-Taken Macro-Block SEMANTAGE) BPU.
//               Combines:
//                 1. MPC-TwigNet v0.8.B0 Route-B Macro Engine
//                    (MacroTwigShapeTable + Direct/LeanFork Synapse Topology)
//                 2. 4-Slot Parallel Micro-SEMANTAGE Core (MAX_COND = 4)
//                    with shared Decode-Time SPE (PPU + CRCU + IFFU)
//                 3. At-Least 2-Taken S2 Fetch-Block Sealer (MAX_TAKEN = 2)
//               3-Cycle High-Frequency Pipeline (S0 -> S1 -> S2), Zero Diverged
//               Cliff, Zero Backend Execution-Value Forwarding.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_mtp_top
  import semantage_pkg::*;
  import semantage_mtp_pkg::*;
#(
  parameter semantage_cfg_e CFG = CFG_SEMANTAGE_192
) (
  input  logic            clk,
  input  logic            rst_n,

  // Decode-stage instruction metadata (feeds shared PPU/CRCU/IFFU)
  input  decode_info_t    dec_i,

  // S0 Multi-Taken Fetch-Block Request (up to 4 conditional branch slots)
  input  mtp_pred_req_t   mtp_req_i,

  // S2 Multi-Taken Fetch-Block Response (up to 2 Taken branches / cycle)
  output mtp_pred_resp_t  mtp_resp_o,

  // S0 FTQ Snapshot Outputs (for backend commit & recovery)
  output logic [63:0]     ftq_semantic_feat_o,
  output logic [63:0]     ftq_ras_hist_o,
  output logic [55:0]     ftq_flow_hist_o,
  output logic [63:0]     ftq_ghist_low_o,
  output logic [26:0]     ftq_phist_o,

  // Backend Commit / Macro-Block Seal Update
  input  mtp_update_req_t mtp_upd_i
);

  // ---------------------------------------------------------------------------
  // Pipeline Tracking for Multi-Taken Fetch-Block Control (S0 -> S1 -> S2)
  // ---------------------------------------------------------------------------
  logic       s1_valid_q, s2_valid_q;
  logic [7:0] s1_req_id_q, s2_req_id_q;
  logic [3:0] s1_slot_valid_q, s2_slot_valid_q;
  logic [3:0] s1_slot_far_q,   s2_slot_far_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q      <= 1'b0;
      s2_valid_q      <= 1'b0;
      s1_req_id_q     <= 8'd0;
      s2_req_id_q     <= 8'd0;
      s1_slot_valid_q <= 4'd0;
      s2_slot_valid_q <= 4'd0;
      s1_slot_far_q   <= 4'd0;
      s2_slot_far_q   <= 4'd0;
    end else begin
      s1_valid_q      <= mtp_req_i.valid;
      s1_req_id_q     <= mtp_req_i.req_id;
      s1_slot_valid_q <= mtp_req_i.slot_valid;
      s1_slot_far_q   <= mtp_req_i.slot_is_far_or_ind;

      s2_valid_q      <= s1_valid_q;
      s2_req_id_q     <= s1_req_id_q;
      s2_slot_valid_q <= s1_slot_valid_q;
      s2_slot_far_q   <= s1_slot_far_q;
    end
  end

  // ---------------------------------------------------------------------------
  // 1. Route-B Macro-Block Engine (Shape Table + Direct/Fork Synapse Topology)
  // ---------------------------------------------------------------------------
  macro_ctx_t s2_macro_ctx;

  semantage_macro_engine u_macro_engine (
    .clk              (clk),
    .rst_n            (rst_n),
    .s0_valid_i       (mtp_req_i.valid),
    .s0_start_pc_i    (mtp_req_i.start_pc),
    .s0_recent_dirs_i (ftq_ghist_low_o[7:0]),
    .upd_valid_i      (mtp_upd_i.valid),
    .upd_start_pc_i   (mtp_upd_i.start_pc),
    .upd_n_cond_i     (mtp_upd_i.actual_n_cond),
    .upd_dir_mask_i   (mtp_upd_i.actual_dir_mask),
    .upd_exit_type_i  (mtp_upd_i.actual_exit_type),
    .s2_macro_ctx_o   (s2_macro_ctx)
  );

  // ---------------------------------------------------------------------------
  // 2. Slot-0 Primary SEMANTAGE Core (Drives Shared SPE + Primary FTQ Snapshot)
  //    Slots 1..3 run bank-interleaved micro lanes in parallel for 4-slot /
  //    2-taken per-cycle throughput without duplicating PPU/CRCU/IFFU state.
  // ---------------------------------------------------------------------------
  pred_req_t   slot_req  [0:MAX_COND-1];
  pred_resp_t  slot_resp [0:MAX_COND-1];
  update_req_t slot_upd  [0:MAX_COND-1];

  logic [63:0] lane_sem  [0:MAX_COND-1];
  logic [63:0] lane_ras  [0:MAX_COND-1];
  logic [55:0] lane_flow [0:MAX_COND-1];
  logic [63:0] lane_gh   [0:MAX_COND-1];
  logic [26:0] lane_ph   [0:MAX_COND-1];

  genvar s;
  generate
    for (s = 0; s < MAX_COND; s++) begin : gen_micro_slot
      always_comb begin
        slot_req[s].valid       = mtp_req_i.valid && mtp_req_i.slot_valid[s];
        slot_req[s].pc          = mtp_req_i.slot_pc[s];
        slot_req[s].rs1         = mtp_req_i.slot_rs1[s];
        slot_req[s].rs2         = mtp_req_i.slot_rs2[s];
        slot_req[s].rs2_is_zero = mtp_req_i.slot_rs2_is_zero[s];
        slot_req[s].req_id      = mtp_req_i.req_id;

        slot_upd[s]               = '0;
        slot_upd[s].valid         = mtp_upd_i.valid && mtp_upd_i.slot_valid[s];
        slot_upd[s].mispredict    = mtp_upd_i.mispredict;
        slot_upd[s].ckpt_id       = mtp_upd_i.ckpt_id;
        slot_upd[s].pc            = mtp_upd_i.slot_pc[s];
        slot_upd[s].taken         = mtp_upd_i.slot_taken[s];
        slot_upd[s].semantic_feat = mtp_upd_i.semantic_feat;
        slot_upd[s].ras_hist      = mtp_upd_i.ras_hist;
        slot_upd[s].flow_hist     = mtp_upd_i.flow_hist;
        slot_upd[s].ghist_low     = mtp_upd_i.ghist_low;
        slot_upd[s].phist         = mtp_upd_i.phist;
      end

      // Slot 0 uses full configured profile; Slots 1..3 use compact 64K-class
      // bank-interleaved micro lanes to keep total multi-taken SRAM within budget.
      semantage_top #(
        .CFG ((s == 0) ? CFG : CFG_SEMANTAGE_64)
      ) u_slot_semantage (
        .clk                 (clk),
        .rst_n               (rst_n),
        .dec_i               (dec_i),
        .pred_req_i          (slot_req[s]),
        .pred_resp_o         (slot_resp[s]),
        .ftq_semantic_feat_o (lane_sem[s]),
        .ftq_ras_hist_o      (lane_ras[s]),
        .ftq_flow_hist_o     (lane_flow[s]),
        .ftq_ghist_low_o     (lane_gh[s]),
        .ftq_phist_o         (lane_ph[s]),
        .upd_i               (slot_upd[s])
      );
    end
  endgenerate

  assign ftq_semantic_feat_o = lane_sem[0];
  assign ftq_ras_hist_o      = lane_ras[0];
  assign ftq_flow_hist_o     = lane_flow[0];
  assign ftq_ghist_low_o     = lane_gh[0];
  assign ftq_phist_o         = lane_ph[0];

  // ---------------------------------------------------------------------------
  // 3. S2 At-Least 2-Taken Fetch-Block Arbiter (Decoupled Macro + Micro)
  //    QEMU 6B SPEC06 validation confirmed that overriding micro bimodal/SPE
  //    with Macro dom_mask degrades MPKI (override acc 1.01%-2.27%), so Macro
  //    strictly owns Shape/Next-Twig Chaining while SEMANTAGE SPE owns direction.
  // ---------------------------------------------------------------------------
  logic [3:0] s2_raw_dir;

  always_comb begin
    for (int unsigned k = 0; k < MAX_COND; k++) begin
      s2_raw_dir[k] = slot_resp[k].pred_dir;
    end
  end

  logic [3:0]     s2_masked_dir;
  logic [1:0]     s2_taken_cnt;
  logic           s2_t0_valid, s2_t1_valid;
  logic [1:0]     s2_t0_slot,  s2_t1_slot;
  logic [1:0]     s2_seal_slot;
  mtp_exit_type_e s2_seal_exit;

  semantage_mtp_arbiter u_mtp_arbiter (
    .s2_valid_i           (s2_valid_q),
    .slot_valid_i         (s2_slot_valid_q),
    .slot_dir_i           (s2_raw_dir),
    .slot_is_far_or_ind_i (s2_slot_far_q),
    .masked_dir_o         (s2_masked_dir),
    .taken_cnt_o          (s2_taken_cnt),
    .taken0_valid_o       (s2_t0_valid),
    .taken0_slot_o        (s2_t0_slot),
    .taken1_valid_o       (s2_t1_valid),
    .taken1_slot_o        (s2_t1_slot),
    .seal_slot_o          (s2_seal_slot),
    .seal_exit_type_o     (s2_seal_exit)
  );

  // ---------------------------------------------------------------------------
  // 4. S2 Multi-Taken Fetch-Block Packet Packing
  // ---------------------------------------------------------------------------
  always_comb begin
    mtp_resp_o.valid           = s2_valid_q;
    mtp_resp_o.req_id          = s2_req_id_q;
    mtp_resp_o.raw_dir_mask    = s2_raw_dir;
    mtp_resp_o.pred_dir_mask   = s2_masked_dir;
    mtp_resp_o.taken_cnt       = s2_taken_cnt;
    mtp_resp_o.taken0_valid    = s2_t0_valid;
    mtp_resp_o.taken0_slot     = s2_t0_slot;
    mtp_resp_o.taken1_valid    = s2_t1_valid;
    mtp_resp_o.taken1_slot     = s2_t1_slot;
    mtp_resp_o.seal_slot       = s2_seal_slot;
    mtp_resp_o.seal_exit_type  = s2_seal_exit;
    mtp_resp_o.macro_shape_hit = s2_macro_ctx.shape_hit;
    mtp_resp_o.curr_node_id    = s2_macro_ctx.curr_node_id;
    mtp_resp_o.next_node_valid = s2_macro_ctx.next_node_valid;
    mtp_resp_o.next_node_id    = s2_macro_ctx.next_node_id;
    mtp_resp_o.ckpt_id         = slot_resp[0].ckpt_id;
  end

endmodule : semantage_mtp_top
