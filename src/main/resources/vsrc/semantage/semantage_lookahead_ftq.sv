// =============================================================================
// Module      : semantage_lookahead_ftq
// Description : 64-Entry Lookahead Fetch Target Queue (FTQ) storing
//               Multi-Segment Macro-Block Trace Descriptors with:
//                 1. S1 Enqueue -> S2 In-Place Override -> S3 Confirmation/Override
//                 2. Slot-Level Intra-Block Partial Rollback on backend
//                    mispredicts (preserves valid pre-slot instructions 0..slot-1
//                    and only squashes tail entries after ftq_idx).
//                 3. Decoupled I-Cache Fetch Dispatch Interface.
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_lookahead_ftq
  import semantage_fe_pkg::*;
(
  input  logic                    clk,
  input  logic                    rst_n,

  // S1 Enqueue (Zero-Bubble Allocation)
  input  uftb_resp_t              s1_enq_i,
  input  logic [RAS_PTR_BITS-1:0] s1_ras_sp_i,
  output logic                    ftq_full_o,
  output logic [FTQ_PTR_BITS-1:0] s1_alloc_idx_o,

  // S2 MainFTB In-Place Update / Override
  input  mftb_resp_t              s2_upd_i,
  input  logic [FTQ_PTR_BITS-1:0] s2_idx_i,

  // S3 SEMANTAGE+SPE In-Place Confirmation / Override
  input  s3_pred_resp_t           s3_upd_i,
  input  logic [FTQ_PTR_BITS-1:0] s3_idx_i,

  // Fetch Dispatch to I-Cache / Pre-Decode
  output logic                    fetch_req_valid_o,
  output ftq_trace_desc_t         fetch_req_desc_o,
  output logic [FTQ_PTR_BITS-1:0] fetch_req_idx_o,
  input  logic                    fetch_req_ready_i,

  // Backend Commit / Redirect (Supports Slot-Level Partial Rollback)
  input  fe_commit_t              commit_i,
  output logic                    partial_rollback_o,
  output logic [1:0]              preserved_slots_o,
  output logic [63:0]             restart_pc_o
);

  ftq_trace_desc_t entries_q [0:FTQ_DEPTH-1];

  logic [FTQ_PTR_BITS:0] head_ptr_q;   // Backend commit retire pointer
  logic [FTQ_PTR_BITS:0] fetch_ptr_q;  // I-Cache dispatch pointer
  logic [FTQ_PTR_BITS:0] tail_ptr_q;   // S1 allocation pointer

  logic [FTQ_PTR_BITS-1:0] head_idx, fetch_idx, tail_idx;
  assign head_idx  = head_ptr_q[FTQ_PTR_BITS-1:0];
  assign fetch_idx = fetch_ptr_q[FTQ_PTR_BITS-1:0];
  assign tail_idx  = tail_ptr_q[FTQ_PTR_BITS-1:0];

  assign ftq_full_o     = (tail_ptr_q[FTQ_PTR_BITS] != head_ptr_q[FTQ_PTR_BITS]) &&
                          (tail_idx == head_idx);
  assign s1_alloc_idx_o = tail_idx;

  // Fetch Dispatch Output
  assign fetch_req_valid_o = (fetch_ptr_q != tail_ptr_q) && entries_q[fetch_idx].valid;
  assign fetch_req_desc_o  = entries_q[fetch_idx];
  assign fetch_req_idx_o   = fetch_idx;

  // ---------------------------------------------------------------------------
  // Slot-Level Intra-Block Partial Rollback Status
  // ---------------------------------------------------------------------------
  always_comb begin
    partial_rollback_o = 1'b0;
    preserved_slots_o  = 2'd0;
    restart_pc_o       = commit_i.actual_next_pc;

    if (commit_i.valid && commit_i.mispredict) begin
      if (commit_i.bad_slot_valid && (commit_i.first_bad_slot > 2'd0)) begin
        // Preserve valid instructions in slots 0 .. (first_bad_slot - 1)!
        partial_rollback_o = 1'b1;
        preserved_slots_o  = commit_i.first_bad_slot;
        restart_pc_o       = commit_i.redirect_pc;
      end else begin
        partial_rollback_o = 1'b0;
        preserved_slots_o  = 2'd0;
        restart_pc_o       = commit_i.redirect_pc;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // FTQ Circular Queue & Multi-Level Override Pointer Management
  // Priority: Backend Redirect > S3 Override > S2 Override > S1 Enqueue
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      head_ptr_q  <= '0;
      fetch_ptr_q <= '0;
      tail_ptr_q  <= '0;
      for (int unsigned i = 0; i < FTQ_DEPTH; i++) begin
        entries_q[i] <= '0;
      end
    end else begin
      // 1. Backend Commit / Mispredict Redirect (Highest Priority)
      if (commit_i.valid) begin
        if (commit_i.mispredict) begin
          // Squash all younger speculative FTQ entries after commit_i.ftq_idx.
          // If Partial Rollback is active, keep commit_i.ftq_idx trimmed to
          // preserved slots; otherwise retire through commit_i.ftq_idx.
          logic [FTQ_PTR_BITS:0] next_after_bad;
          next_after_bad = {head_ptr_q[FTQ_PTR_BITS], commit_i.ftq_idx} + 7'd1;

          if (commit_i.bad_slot_valid && (commit_i.first_bad_slot > 2'd0)) begin
            // Trim mispredicted macro-block descriptor in-place to preserve
            // valid pre-slot instructions 0 .. (first_bad_slot - 1)
            entries_q[commit_i.ftq_idx].seal_slot     <= commit_i.first_bad_slot - 2'd1;
            entries_q[commit_i.ftq_idx].pred_dir_mask <= commit_i.actual_dir_mask;
            entries_q[commit_i.ftq_idx].next_pc       <= commit_i.redirect_pc;
          end

          tail_ptr_q  <= next_after_bad;
          fetch_ptr_q <= next_after_bad;
          head_ptr_q  <= head_ptr_q + 7'd1;
        end else begin
          // Clean retirement of committed macro-block
          entries_q[head_idx].valid <= 1'b0;
          head_ptr_q                <= head_ptr_q + 7'd1;
        end
      end else begin
        // 2. Normal Operation: S3 Override > S2 Override > S1 Enqueue
        if (s3_upd_i.valid) begin
          entries_q[s3_idx_i].s3_confirmed  <= 1'b1;
          entries_q[s3_idx_i].pred_dir_mask <= s3_upd_i.final_dir_mask;
          entries_q[s3_idx_i].taken_cnt     <= s3_upd_i.taken_cnt;
          entries_q[s3_idx_i].taken0_slot   <= s3_upd_i.taken0_slot;
          entries_q[s3_idx_i].taken1_slot   <= s3_upd_i.taken1_slot;
          entries_q[s3_idx_i].seal_slot     <= s3_upd_i.seal_slot;
          entries_q[s3_idx_i].next_pc       <= s3_upd_i.next_pc;
          entries_q[s3_idx_i].ckpt_id       <= s3_upd_i.ckpt_id;

          if (s3_upd_i.override) begin
            // Squash younger S1/S2 speculative entries allocated after s3_idx_i
            tail_ptr_q <= {tail_ptr_q[FTQ_PTR_BITS], s3_idx_i} + 7'd1;
          end
        end

        if (s2_upd_i.valid && !(s3_upd_i.valid && s3_upd_i.override)) begin
          entries_q[s2_idx_i].n_cond        <= s2_upd_i.n_cond;
          entries_q[s2_idx_i].pred_dir_mask <= s2_upd_i.dir_mask;
          entries_q[s2_idx_i].next_pc       <= s2_upd_i.next_pc;

          if (s2_upd_i.override) begin
            // Squash younger S1 speculative entry allocated after s2_idx_i
            tail_ptr_q <= {tail_ptr_q[FTQ_PTR_BITS], s2_idx_i} + 7'd1;
          end
        end

        if (s1_enq_i.valid && !ftq_full_o &&
            !(s3_upd_i.valid && s3_upd_i.override) &&
            !(s2_upd_i.valid && s2_upd_i.override)) begin
          entries_q[tail_idx].valid         <= 1'b1;
          entries_q[tail_idx].s3_confirmed  <= 1'b0;
          entries_q[tail_idx].start_pc      <= s1_enq_i.start_pc;
          entries_q[tail_idx].n_cond        <= s1_enq_i.n_cond;
          entries_q[tail_idx].pred_dir_mask <= s1_enq_i.dir_mask;
          entries_q[tail_idx].next_pc       <= s1_enq_i.next_pc;
          entries_q[tail_idx].ras_sp_ckpt   <= s1_ras_sp_i;
          entries_q[tail_idx].seal_slot     <= 2'd3;
          tail_ptr_q                        <= tail_ptr_q + 7'd1;
        end

        // 3. Advance Fetch Dispatch Pointer when I-Cache accepts descriptor
        if (fetch_req_valid_o && fetch_req_ready_i) begin
          fetch_ptr_q <= fetch_ptr_q + 7'd1;
        end
      end
    end
  end

endmodule : semantage_lookahead_ftq
