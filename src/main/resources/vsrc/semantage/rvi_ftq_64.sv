// =============================================================================
// Module      : rvi_ftq_64
// Description : 64-Entry Pure 32-bit RVI Decoupled Lookahead FTQ
//               - Buffers predicted macro-blocks (pc_w, pred_next_pc_w, fe_ckpt_t)
//               - Tracks BPU write ptr, IFU fetch/predecode ptr, and Commit ptr
//               - Precise pointer rollback on BE > Predecode > S3 > S2 redirects
//               - Drives Commit-time BPU/FTB/Mini-TAGE/S3 training signals
// Target      : 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module rvi_ftq_64
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned FTQ_ENTRIES = 64,
  parameter int unsigned FTQ_PTR_W   = $clog2(FTQ_ENTRIES)
) (
  input  logic                          clk,
  input  logic                          rst_n,

  // ---------------------------------------------------------------------------
  // BPU Enqueue Port (from S1 Prediction Stage)
  // ---------------------------------------------------------------------------
  input  logic                          bpu_enq_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]      bpu_enq_pc_w_i,
  input  logic [RVI_WORD_PC_W-1:0]      bpu_enq_next_pc_w_i,
  input  fe_ckpt_t                      bpu_enq_ckpt_i,
  input  logic [4:0]                    bpu_enq_ras_tos_i,
  output logic                          ftq_full_o,
  output logic [FTQ_PTR_W-1:0]          bpu_enq_ptr_o,

  // ---------------------------------------------------------------------------
  // Redirect / Rollback Ports (Strict Priority: BE > Predec > S3 > S2)
  // ---------------------------------------------------------------------------
  input  logic                          be_redirect_i,
  input  logic [FTQ_PTR_W-1:0]          be_redir_ftq_idx_i,
  input  logic                          predec_redirect_i,
  input  logic [FTQ_PTR_W-1:0]          predec_redir_ftq_idx_i,
  input  logic                          s3_redirect_i,
  input  logic [FTQ_PTR_W-1:0]          s3_redir_ftq_idx_i,
  input  logic                          s2_redirect_i,

  // ---------------------------------------------------------------------------
  // IFU Read / Predecode Context Port
  // ---------------------------------------------------------------------------
  input  logic                          ifu_consume_i,
  output logic                          ifu_valid_o,
  output logic [FTQ_PTR_W-1:0]          ifu_ftq_idx_o,
  output logic [RVI_WORD_PC_W-1:0]      ifu_pc_w_o,
  output logic [RVI_WORD_PC_W-1:0]      ifu_pred_next_w_o,
  output fe_ckpt_t                      ifu_ckpt_o,

  // ---------------------------------------------------------------------------
  // Backend Commit / Retire Port -> Training Metadata Readout
  // ---------------------------------------------------------------------------
  input  logic                          be_commit_valid_i,
  input  logic [FTQ_PTR_W-1:0]          be_commit_ftq_idx_i,
  output logic                          commit_valid_o,
  output logic [RVI_WORD_PC_W-1:0]      commit_pc_w_o,
  output fe_ckpt_t                      commit_ckpt_o,
  output logic [4:0]                    commit_ras_tos_o,

  // Rollback RAS TOS lookup for recovery
  output logic [4:0]                    redir_ras_tos_o,

  // Telemetry
  output logic [FTQ_PTR_W:0]            ftq_count_o
);

  typedef struct packed {
    logic                      valid;
    logic [RVI_WORD_PC_W-1:0]  pc_w;
    logic [RVI_WORD_PC_W-1:0]  pred_next_w;
    fe_ckpt_t                  ckpt;
    logic [4:0]                ras_tos;
  } ftq_entry_t;

  ftq_entry_t ftq_mem [0:FTQ_ENTRIES-1];

  // Extended pointers with wrap bit [FTQ_PTR_W]
  logic [FTQ_PTR_W:0] bpu_ptr_q;
  logic [FTQ_PTR_W:0] ifu_ptr_q;
  logic [FTQ_PTR_W:0] commit_ptr_q;

  logic [FTQ_PTR_W-1:0] bpu_idx;
  logic [FTQ_PTR_W-1:0] ifu_idx;
  logic [FTQ_PTR_W-1:0] commit_idx;

  assign bpu_idx    = bpu_ptr_q[FTQ_PTR_W-1:0];
  assign ifu_idx    = ifu_ptr_q[FTQ_PTR_W-1:0];
  assign commit_idx = commit_ptr_q[FTQ_PTR_W-1:0];

  assign ftq_count_o   = bpu_ptr_q - commit_ptr_q;
  assign ftq_full_o    = (ftq_count_o >= (FTQ_ENTRIES[FTQ_PTR_W:0] - {{FTQ_PTR_W{1'b0}}, 1'b1} - {{(FTQ_PTR_W-1){1'b0}}, 2'd1})); // leave 2-entry skid
  assign bpu_enq_ptr_o = bpu_idx;

  // IFU Readout
  assign ifu_valid_o       = (ifu_ptr_q != bpu_ptr_q) && ftq_mem[ifu_idx].valid;
  assign ifu_ftq_idx_o     = ifu_idx;
  assign ifu_pc_w_o        = ftq_mem[ifu_idx].pc_w;
  assign ifu_pred_next_w_o = ftq_mem[ifu_idx].pred_next_w;
  assign ifu_ckpt_o        = ftq_mem[ifu_idx].ckpt;

  // Commit Readout
  logic [FTQ_PTR_W-1:0] eff_commit_idx;
  assign eff_commit_idx   = be_commit_valid_i ? be_commit_ftq_idx_i : commit_idx;
  assign commit_valid_o   = be_commit_valid_i && (bpu_ptr_q != commit_ptr_q);
  assign commit_pc_w_o    = ftq_mem[eff_commit_idx].pc_w;
  assign commit_ckpt_o    = ftq_mem[eff_commit_idx].ckpt;
  assign commit_ras_tos_o = ftq_mem[eff_commit_idx].ras_tos;

  // Redirect RAS TOS Readout
  always_comb begin
    if (be_redirect_i) begin
      redir_ras_tos_o = ftq_mem[be_redir_ftq_idx_i].ras_tos;
    end else if (predec_redirect_i) begin
      redir_ras_tos_o = ftq_mem[predec_redir_ftq_idx_i].ras_tos;
    end else if (s3_redirect_i) begin
      redir_ras_tos_o = ftq_mem[s3_redir_ftq_idx_i].ras_tos;
    end else begin
      redir_ras_tos_o = ftq_mem[bpu_idx - {{(FTQ_PTR_W-1){1'b0}}, 1'b1}].ras_tos;
    end
  end

  // Helper to reconstruct extended pointer relative to commit_ptr_q
  function automatic logic [FTQ_PTR_W:0] mk_ptr_after(
    input logic [FTQ_PTR_W:0]   base_commit,
    input logic [FTQ_PTR_W-1:0] target_idx
  );
    logic [FTQ_PTR_W-1:0] next_idx;
    logic                 wrap;
    next_idx = target_idx + {{(FTQ_PTR_W-1){1'b0}}, 1'b1};
    wrap     = (next_idx < base_commit[FTQ_PTR_W-1:0]) ? ~base_commit[FTQ_PTR_W] : base_commit[FTQ_PTR_W];
    return {wrap, next_idx};
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bpu_ptr_q    <= '0;
      ifu_ptr_q    <= '0;
      commit_ptr_q <= '0;
      for (int i = 0; i < FTQ_ENTRIES; i++) begin
        ftq_mem[i] <= '0;
      end
    end else begin
      // 1. Commit pointer advancement
      if (be_commit_valid_i && (commit_ptr_q != bpu_ptr_q)) begin
        ftq_mem[commit_idx].valid <= 1'b0;
        commit_ptr_q              <= commit_ptr_q + {{FTQ_PTR_W{1'b0}}, 1'b1};
      end

      // 2. Redirect Rollback (BE > Predec > S3 > S2)
      if (be_redirect_i) begin
        bpu_ptr_q <= mk_ptr_after(commit_ptr_q, be_redir_ftq_idx_i);
        ifu_ptr_q <= mk_ptr_after(commit_ptr_q, be_redir_ftq_idx_i);
      end else if (predec_redirect_i) begin
        bpu_ptr_q <= mk_ptr_after(commit_ptr_q, predec_redir_ftq_idx_i);
        ifu_ptr_q <= mk_ptr_after(commit_ptr_q, predec_redir_ftq_idx_i);
      end else if (s3_redirect_i) begin
        bpu_ptr_q <= mk_ptr_after(commit_ptr_q, s3_redir_ftq_idx_i);
        if (ifu_ptr_q > mk_ptr_after(commit_ptr_q, s3_redir_ftq_idx_i)) begin
          ifu_ptr_q <= mk_ptr_after(commit_ptr_q, s3_redir_ftq_idx_i);
        end
      end else if (s2_redirect_i) begin
        // S2 corrects the block just enqueued 1 cycle ago
        if (bpu_ptr_q != commit_ptr_q) begin
          bpu_ptr_q <= bpu_ptr_q - {{FTQ_PTR_W{1'b0}}, 1'b1};
        end
      end else begin
        // Normal enqueue & IFU consumption
        if (bpu_enq_valid_i && !ftq_full_o) begin
          ftq_mem[bpu_idx].valid       <= 1'b1;
          ftq_mem[bpu_idx].pc_w        <= bpu_enq_pc_w_i;
          ftq_mem[bpu_idx].pred_next_w <= bpu_enq_next_pc_w_i;
          ftq_mem[bpu_idx].ckpt        <= bpu_enq_ckpt_i;
          ftq_mem[bpu_idx].ras_tos     <= bpu_enq_ras_tos_i;
          bpu_ptr_q                    <= bpu_ptr_q + {{FTQ_PTR_W{1'b0}}, 1'b1};
        end

        if (ifu_consume_i && (ifu_ptr_q != bpu_ptr_q)) begin
          ifu_ptr_q <= ifu_ptr_q + {{FTQ_PTR_W{1'b0}}, 1'b1};
        end
      end
    end
  end

endmodule : rvi_ftq_64
