// =============================================================================
// Module      : semantage_ras_crcu (v2 — 3.0 GHz Shadow-Cached Edition)
// Description : Unified Speculative NOS (Next-On-Stack) Hardware RAS-32 +
//               CRCU (Call-Return Context Unit) for 2-Taken RV64 3.0 GHz FE.
//
// v2 Architectural & 3.0 GHz Timing Optimizations:
//   1. Scalar Shadow Top-1 PC Cache (tos_pc_cache_q, 64 FF):
//      Exports ras_top_pc_o directly from FF Q-pin (< 25 ps), breaking the
//      16:1/32:1 spec_buf mux off the S0->S1 uFTB critical path (~185 ps total).
//   2. Shadow Top-3 Fingerprint Shift Cache (f0_q, f1_q, f2_q, 36 FF) +
//      S1->S2 Output Register (ras_hist_s2_q):
//      Eliminates the 3-hop serial linked-list traversal (TOS->e1->e2->f2).
//      PUSH shifts in 0 table hops; POP performs only a single 1-hop read.
//   3. 2-Taken Intra-Block CALL->RET Folding (RAS_OP_CALL_RET_FOLD):
//      Leaves NOS pointers/spec_alloc unchanged (0 slot cost), folds CALL+RET
//      into call_hist_q, and emits exact RET->a0 taint using call_fp_0[8:0].
//   4. S1 Speculative Prediction-Stream Update + 2-Entry S1/S2 Override
//      Snapshots + 32-Entry Speculative NOS Buffer (SPEC_DEPTH=32):
//      Eliminates back-to-back CALL->RET lag and prevents 16-entry wraparound.
//   5. Partial Rollback Prefix-CALL Replay:
//      On intra-block partial rollback where slot 0 CALL is preserved, replays
//      the preserved CALL atomically on top of the restored entry checkpoint.
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_ras_crcu
  import semantage_fe_pkg::*;
#(
  parameter int unsigned ARCH_DEPTH = RAS_DEPTH, // 32-entry committed RAS
  parameter int unsigned SPEC_DEPTH = 32,        // 32-entry speculative NOS buf
  parameter int unsigned CKPT_DEPTH = (1 << CKPT_BITS),
  localparam int unsigned ARCH_W    = $clog2(ARCH_DEPTH),
  localparam int unsigned SPEC_W    = $clog2(SPEC_DEPTH),
  localparam int unsigned CKPT_W    = $clog2(CKPT_DEPTH)
) (
  input  logic               clk,
  input  logic               rst_n,

  // S1 Prediction-Stream Speculative RAS/CRCU Update (0-Lag for Back-to-Back CALL->RET)
  input  logic               spec_valid_i,
  input  ras_op_e            spec_ras_op_i,
  input  logic [63:0]        spec_br_pc_i,
  input  logic [63:0]        spec_ret_pc_i,

  // S2 / S3 Frontend Override Fast Snapshot Recovery (1-Cycle Zero-Bubble Fix)
  input  logic               ov_recover_i,
  input  logic               ov_from_s3_i,

  // Path B Async Decode-Stage RET->a0 Taint Alignment (ppu_lag=3 synced with PPU)
  input  logic               dec_valid_i,
  input  logic               dec_is_call_i,
  input  logic               dec_is_ret_i,
  input  logic [63:0]        dec_br_pc_i,
  input  logic [63:0]        dec_ret_pc_i,

  // Unified S0 Checkpoint Allocation & Backend Flush / Partial Rollback Recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,
  input  logic               ckpt_partial_has_call_i,
  input  logic [63:0]        ckpt_partial_br_pc_i,
  input  logic [63:0]        ckpt_partial_ret_pc_i,

  // Backend Architectural Commit Update (keeps Arch-RAS permanently clean)
  input  logic               commit_valid_i,
  input  logic               commit_is_call_i,
  input  logic               commit_is_ret_i,
  input  logic [63:0]        commit_br_pc_i,
  input  logic [63:0]        commit_ret_pc_i,

  // Target Prediction Outputs (0-Hop FF Q-Pin to S1 uFTB + S2 MainFTB + FTQ)
  output logic [63:0]        ras_top_pc_o,
  output logic [ARCH_W-1:0]  ras_sp_o,

  // CRCU Semantic Outputs to S3 SEMANTAGE & PPU (Off S0 Critical Path)
  output logic               ret_taint_valid_o,
  output logic [8:0]         ret_taint_fp_o,
  output logic [63:0]        ras_hist_o
);

  // ---------------------------------------------------------------------------
  // Entry & Checkpoint Structures
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [63:0] ret_pc;
    logic [11:0] call_fp;
  } arch_ras_entry_t;

  typedef struct packed {
    logic [63:0]       ret_pc;
    logic [11:0]       call_fp;
    logic              nos_is_spec;
    logic [ARCH_W-1:0] nos_ptr;
  } spec_ras_entry_t;

  // Compact snapshot storing NOS pointers + Shadow Top-1 PC + Shadow Top-3 FPs
  typedef struct packed {
    logic              tos_is_spec;
    logic [ARCH_W-1:0] tos_ptr;
    logic [SPEC_W-1:0] spec_alloc;
    logic [63:0]       tos_pc_cache;
    logic [11:0]       f0;
    logic [11:0]       f1;
    logic [11:0]       f2;
    logic [27:0]       call_hist;
  } ras_ckpt_t;

  // ---------------------------------------------------------------------------
  // Storage Arrays & Shadow Top-1 / Top-3 Scalar Registers
  // ---------------------------------------------------------------------------
  arch_ras_entry_t   arch_ras_q  [0:ARCH_DEPTH-1];
  logic [ARCH_W-1:0] arch_sp_q;

  spec_ras_entry_t   spec_buf_q  [0:SPEC_DEPTH-1];
  logic              tos_is_spec_q;
  logic [ARCH_W-1:0] tos_ptr_q;
  logic [SPEC_W-1:0] spec_alloc_q;
  logic [63:0]       tos_pc_cache_q; // 0-hop FF Q-pin -> ras_top_pc_o (< 25 ps)
  logic [11:0]       f0_q, f1_q, f2_q;
  logic [27:0]       call_hist_q;
  logic [63:0]       ras_hist_s2_q;  // Registered CRCU history off S0 path

  // 8-Entry Backend Checkpoints + 2-Entry S1/S2 Override Snapshots
  ras_ckpt_t         ckpt_q      [0:CKPT_DEPTH-1];
  ras_ckpt_t         s1_snap_q, s2_snap_q;

  // ---------------------------------------------------------------------------
  // 1-Hop NOS Lookup Only (Used Strictly on POP/SWAP; Off S0->S1 Bypass Path!)
  // ---------------------------------------------------------------------------
  logic              e1_is_spec;
  logic [ARCH_W-1:0] e1_ptr;
  logic [63:0]       e1_ret_pc;
  logic [11:0]       e3_fp_refill;

  logic [11:0]       spec_fp_cur;
  logic [11:0]       dec_fp_cur;
  logic [11:0]       commit_fp;
  logic [11:0]       partial_fp;

  assign spec_fp_cur = spec_ret_pc_i[12:1] ^ spec_br_pc_i[16:5];
  assign dec_fp_cur  = dec_ret_pc_i[12:1]  ^ dec_br_pc_i[16:5];
  assign commit_fp   = commit_ret_pc_i[12:1] ^ commit_br_pc_i[16:5];
  assign partial_fp  = ckpt_partial_ret_pc_i[12:1] ^ ckpt_partial_br_pc_i[16:5];

  // Zero-Hop Direct Register Output to S1 uFTB & S2 MainFTB
  assign ras_top_pc_o = tos_pc_cache_q;
  assign ras_sp_o     = tos_ptr_q;
  assign ras_hist_o   = ras_hist_s2_q;

  always_comb begin
    // Single-hop read of NOS(TOS) for POP/SWAP next-cycle cache update
    if (tos_is_spec_q) begin
      e1_is_spec = spec_buf_q[tos_ptr_q[SPEC_W-1:0]].nos_is_spec;
      e1_ptr     = spec_buf_q[tos_ptr_q[SPEC_W-1:0]].nos_ptr;
    end else begin
      e1_is_spec = 1'b0;
      e1_ptr     = tos_ptr_q - ARCH_W'(1);
    end

    if (e1_is_spec) begin
      e1_ret_pc = spec_buf_q[e1_ptr[SPEC_W-1:0]].ret_pc;
    end else begin
      e1_ret_pc = arch_ras_q[e1_ptr].ret_pc;
    end

    // Single-hop architectural refill for f2_q on POP (avoids 3-hop chain)
    e3_fp_refill = arch_ras_q[e1_ptr - ARCH_W'(2)].call_fp;

    // Path B Async RET->a0 Provenance Taint (ppu_lag=3 aligned with PPU):
    //   - Standard RET: injects current TOS fingerprint f0_q[8:0]
    //   - Intra-block CALL->RET fold (dec_is_call_i && dec_is_ret_i):
    //     injects THIS call's fingerprint dec_fp_cur[8:0] (not stale caller f0_q!)
    ret_taint_valid_o = dec_valid_i && dec_is_ret_i && !ckpt_recover_i;
    ret_taint_fp_o    = (dec_is_call_i && dec_is_ret_i) ? dec_fp_cur[8:0] : f0_q[8:0];
  end

  // Helper function to pack current speculative state into a snapshot
  function automatic ras_ckpt_t pack_cur_state();
    ras_ckpt_t s;
    s.tos_is_spec  = tos_is_spec_q;
    s.tos_ptr      = tos_ptr_q;
    s.spec_alloc   = spec_alloc_q;
    s.tos_pc_cache = tos_pc_cache_q;
    s.f0           = f0_q;
    s.f1           = f1_q;
    s.f2           = f2_q;
    s.call_hist    = call_hist_q;
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // Sequential Update: Arch Commit, Backend/Partial Recovery, S2/S3 Override,
  //                    and S1 Speculative NOS Push/Pop/Swap/Fold
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      arch_sp_q      <= '0;
      tos_is_spec_q  <= 1'b0;
      tos_ptr_q      <= '0;
      spec_alloc_q   <= '0;
      tos_pc_cache_q <= 64'd0;
      f0_q           <= 12'd0;
      f1_q           <= 12'd0;
      f2_q           <= 12'd0;
      call_hist_q    <= 28'd0;
      ras_hist_s2_q  <= 64'd0;
      s1_snap_q      <= '0;
      s2_snap_q      <= '0;
      for (int unsigned i = 0; i < ARCH_DEPTH; i++) arch_ras_q[i] <= '0;
      for (int unsigned i = 0; i < SPEC_DEPTH; i++) spec_buf_q[i] <= '0;
      for (int unsigned c = 0; c < CKPT_DEPTH; c++) ckpt_q[c]     <= '0;
    end else begin
      // Register CRCU history off S0 critical path for S3 SEMANTAGE
      ras_hist_s2_q <= {call_hist_q, f2_q, f1_q, f0_q};

      // 1. Committed Architectural RAS Update (always independent of flush)
      if (commit_valid_i) begin
        if (commit_is_call_i && commit_is_ret_i) begin
          arch_ras_q[arch_sp_q].ret_pc  <= commit_ret_pc_i;
          arch_ras_q[arch_sp_q].call_fp <= commit_fp;
        end else if (commit_is_call_i) begin
          logic [ARCH_W-1:0] nxt_arch_sp;
          nxt_arch_sp = arch_sp_q + ARCH_W'(1);
          arch_sp_q                       <= nxt_arch_sp;
          arch_ras_q[nxt_arch_sp].ret_pc  <= commit_ret_pc_i;
          arch_ras_q[nxt_arch_sp].call_fp <= commit_fp;
        end else if (commit_is_ret_i) begin
          arch_sp_q <= arch_sp_q - ARCH_W'(1);
        end
      end

      // 2. Speculative NOS RAS + Shadow Top-1/Top-3 Recovery & Update
      if (ckpt_recover_i) begin
        ras_ckpt_t base_s;
        base_s = ckpt_q[ckpt_recover_id_i];

        if (ckpt_partial_has_call_i) begin
          // Intra-Block Partial Rollback: restore entry ckpt + atomically replay
          // preserved prefix CALL (RET is always block-sealing, so prefix has <=1 CALL)
          spec_buf_q[base_s.spec_alloc].ret_pc      <= ckpt_partial_ret_pc_i;
          spec_buf_q[base_s.spec_alloc].call_fp     <= partial_fp;
          spec_buf_q[base_s.spec_alloc].nos_is_spec <= base_s.tos_is_spec;
          spec_buf_q[base_s.spec_alloc].nos_ptr     <= base_s.tos_ptr;
          tos_is_spec_q  <= 1'b1;
          tos_ptr_q      <= base_s.spec_alloc;
          spec_alloc_q   <= base_s.spec_alloc + SPEC_W'(1);
          tos_pc_cache_q <= ckpt_partial_ret_pc_i;
          f0_q           <= partial_fp;
          f1_q           <= base_s.f0;
          f2_q           <= base_s.f1;
          call_hist_q    <= {base_s.call_hist[23:0], 4'd0} ^
                            {24'd0, (partial_fp[3:0] ^ partial_fp[7:4])};
        end else begin
          tos_is_spec_q  <= base_s.tos_is_spec;
          tos_ptr_q      <= base_s.tos_ptr;
          spec_alloc_q   <= base_s.spec_alloc;
          tos_pc_cache_q <= base_s.tos_pc_cache;
          f0_q           <= base_s.f0;
          f1_q           <= base_s.f1;
          f2_q           <= base_s.f2;
          call_hist_q    <= base_s.call_hist;
        end
      end else if (ov_recover_i) begin
        // S2/S3 Frontend Override: 1-cycle restore to S1 or S2 snapshot
        ras_ckpt_t ov_s;
        ov_s = ov_from_s3_i ? s2_snap_q : s1_snap_q;
        tos_is_spec_q  <= ov_s.tos_is_spec;
        tos_ptr_q      <= ov_s.tos_ptr;
        spec_alloc_q   <= ov_s.spec_alloc;
        tos_pc_cache_q <= ov_s.tos_pc_cache;
        f0_q           <= ov_s.f0;
        f1_q           <= ov_s.f1;
        f2_q           <= ov_s.f2;
        call_hist_q    <= ov_s.call_hist;
      end else begin
        // Shift S1/S2 override snapshots every non-flush cycle
        s2_snap_q <= s1_snap_q;
        s1_snap_q <= pack_cur_state();

        if (ckpt_alloc_i) begin
          ckpt_q[ckpt_alloc_id_i] <= pack_cur_state();
        end

        if (spec_valid_i) begin
          unique case (spec_ras_op_i)
            RAS_OP_PUSH: begin
              spec_buf_q[spec_alloc_q].ret_pc      <= spec_ret_pc_i;
              spec_buf_q[spec_alloc_q].call_fp     <= spec_fp_cur;
              spec_buf_q[spec_alloc_q].nos_is_spec <= tos_is_spec_q;
              spec_buf_q[spec_alloc_q].nos_ptr     <= tos_ptr_q;
              tos_is_spec_q  <= 1'b1;
              tos_ptr_q      <= spec_alloc_q;
              spec_alloc_q   <= spec_alloc_q + SPEC_W'(1);
              tos_pc_cache_q <= spec_ret_pc_i;
              f0_q           <= spec_fp_cur;
              f1_q           <= f0_q;
              f2_q           <= f1_q;
              call_hist_q    <= {call_hist_q[23:0], 4'd0} ^
                                {24'd0, (spec_fp_cur[3:0] ^ spec_fp_cur[7:4])};
            end

            RAS_OP_POP: begin
              tos_is_spec_q  <= e1_is_spec;
              tos_ptr_q      <= e1_ptr;
              tos_pc_cache_q <= e1_ret_pc;
              f0_q           <= f1_q;
              f1_q           <= f2_q;
              f2_q           <= e3_fp_refill;
              call_hist_q    <= {call_hist_q[24:0], 3'd0} ^
                                {25'd0, (f0_q[2:0] ^ 3'b101)};
            end

            RAS_OP_SWAP: begin
              // RISC-V Coroutine Swap: atomic pop-then-push (nos_ptr <= e1)
              spec_buf_q[spec_alloc_q].ret_pc      <= spec_ret_pc_i;
              spec_buf_q[spec_alloc_q].call_fp     <= spec_fp_cur;
              spec_buf_q[spec_alloc_q].nos_is_spec <= e1_is_spec;
              spec_buf_q[spec_alloc_q].nos_ptr     <= e1_ptr;
              tos_is_spec_q  <= 1'b1;
              tos_ptr_q      <= spec_alloc_q;
              spec_alloc_q   <= spec_alloc_q + SPEC_W'(1);
              tos_pc_cache_q <= spec_ret_pc_i;
              f0_q           <= spec_fp_cur;
              call_hist_q    <= {call_hist_q[23:0], 4'd0} ^
                                {24'd0, (spec_fp_cur[3:0] ^ spec_fp_cur[7:4])};
            end

            RAS_OP_CALL_RET_FOLD: begin
              // 2-Taken Intra-Block CALL->RET Fold:
              //   - Net NOS stack delta = 0 (0 spec_buf slots consumed, TOS unchanged)
              //   - CRCU folds both CALL and RET sequentially into call_hist_q
              logic [27:0] after_call_hist;
              after_call_hist = {call_hist_q[23:0], 4'd0} ^
                                {24'd0, (spec_fp_cur[3:0] ^ spec_fp_cur[7:4])};
              call_hist_q <= {after_call_hist[24:0], 3'd0} ^
                             {25'd0, (spec_fp_cur[2:0] ^ 3'b101)};
            end

            default: ;
          endcase
        end
      end
    end
  end

endmodule : semantage_ras_crcu
