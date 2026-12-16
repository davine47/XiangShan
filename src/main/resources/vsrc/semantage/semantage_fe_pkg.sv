// =============================================================================
// Package     : semantage_fe_pkg
// Description : 3.0 GHz Multi-Level Overriding Frontend Architecture Package
//               for SEMANTAGE-MTP-192 + Lookahead FTQ + Gated Macro-Twig
//               Shadow Prefetcher on RV64.
//
// Pipeline Timing Budget (3.0 GHz = 333 ps period, ~265 ps effective window):
//   S0 -> S1 (1c, Zero-Bubble) : uFTB-256 (64x4 FF/RegFile) -> next_pc
//   S0 -> S2 (2c, +1c Override): MainFTB-4K (2x512 Banked SRAM) + RAS-32 + ITTAGE-1K
//   S0 -> S3 (3c, +2c Override): Single-Copy 37-Bank SEMANTAGE-MTP (179.44 KiB)
//                                + Path B Async SPE (PPU+CRCU+IFFU, ppu_lag=3)
//   Off-Critical-Path          : Lookahead FTQ (64-entry, Slot Partial Rollback)
//                                + Gated Macro-Twig Shadow Prefetcher (10.22 KiB)
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

package semantage_fe_pkg;

  // ---------------------------------------------------------------------------
  // Global 3.0 GHz Frontend Parameters
  // ---------------------------------------------------------------------------
  localparam int unsigned FE_PC_WIDTH       = 64;
  localparam int unsigned FE_MAX_COND       = 4;
  localparam int unsigned FE_MAX_TAKEN      = 2;
  localparam int unsigned FE_FTB_EXITS      = 4;

  // S1 uFTB-256 (64 sets x 4 ways, register-file array)
  localparam int unsigned UFTB_SETS         = 64;
  localparam int unsigned UFTB_WAYS         = 4;
  localparam int unsigned UFTB_TAG_BITS     = 20;

  // S2 MainFTB-4K (1024 sets x 4 ways, 2-bank 512-depth 1RW SRAM)
  localparam int unsigned MFTB_SETS         = 1024;
  localparam int unsigned MFTB_WAYS         = 4;
  localparam int unsigned MFTB_TAG_BITS     = 20;

  // S2 RAS-32 & ITTAGE-1K
  localparam int unsigned RAS_DEPTH         = 32;
  localparam int unsigned RAS_PTR_BITS      = 5;
  localparam int unsigned ITTG_SETS         = 256;
  localparam int unsigned ITTG_WAYS         = 4;
  localparam int unsigned ITTG_TAG_BITS     = 20;

  // S3 Single-Copy 37-Bank SEMANTAGE-MTP Core (179.442 KiB)
  localparam int unsigned S3_NBANK_LOW      = 15;
  localparam int unsigned S3_NBANK_HIGH     = 22;
  localparam int unsigned S3_NBANKS         = S3_NBANK_LOW + S3_NBANK_HIGH; // 37
  localparam int unsigned S3_LOGG           = 11; // Split into 2x1024 sub-banks

  // Lookahead FTQ (64-entry circular buffer)
  localparam int unsigned FTQ_DEPTH         = 64;
  localparam int unsigned FTQ_PTR_BITS      = 6;
  localparam int unsigned CKPT_BITS         = 3;

  // Gated Macro-Twig Shadow Prefetcher (10.219 KiB)
  localparam int unsigned SHD_SHAPE_SETS    = 512;
  localparam int unsigned SHD_SHAPE_WAYS    = 4;
  localparam int unsigned SHD_DIRECT_SETS   = 512;
  localparam int unsigned SHD_FORK_SETS     = 128;
  localparam int unsigned SHD_SYN_WAYS      = 2;
  localparam int unsigned SHD_MAX_HOPS      = 8;
  localparam logic [10:0] SHD_INVALID_NODE  = 11'h7FF;

  // ---------------------------------------------------------------------------
  // Exit Reason & Prefetch Confidence Tier Enums
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    FE_EXIT_SPAN_OR_COND = 2'd0,
    FE_EXIT_2TAKEN       = 2'd1,
    FE_EXIT_ANCHOR_FAR   = 2'd2,
    FE_EXIT_IND_OR_RET   = 2'd3
  } fe_exit_type_e;

  // Hardware-Verified Tiered Confidence Policy (eliminates 403.gcc ITLB thrashing)
  typedef enum logic [1:0] {
    PF_TIER_NONE        = 2'd0,
    PF_TIER_L1_L2_ITLB  = 2'd1, // Hops 1..2 Direct-Synapse only
    PF_TIER_L1_L2_ONLY  = 2'd2, // Hop 3 Direct-Synapse (no L1 ITLB allocation)
    PF_TIER_L2_ONLY     = 2'd3  // Hops 4..8 & Fork Secondary (L2I only)
  } pf_tier_e;

  // 2-Taken Macro-Block RAS Operation Encoding (RET-Sealed 3.0 GHz Policy)
  //   - RET and Coroutine Swap always seal the macro-block (max 1 Push or 1 Pop/cycle)
  //   - Intra-block CALL->RET folds into RAS_OP_CALL_RET_FOLD (static ret_pc in FTB)
  typedef enum logic [2:0] {
    RAS_OP_NONE          = 3'd0,
    RAS_OP_PUSH          = 3'd1,
    RAS_OP_POP           = 3'd2,
    RAS_OP_SWAP          = 3'd3,
    RAS_OP_CALL_RET_FOLD = 3'd4
  } ras_op_e;

  // ---------------------------------------------------------------------------
  // FTB Per-Exit-Path Slot (Keyed by 4-bit dir_mask)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [3:0]  dir_mask;
    logic        is_ret;
    logic        is_ind;
    logic        is_call_ret_fold; // Intra-block CALL->RET: use static next_pc, skip RAS bypass
    ras_op_e     ras_op;           // Speculative S1/S2 NOS RAS op for this exit path
    logic [63:0] next_pc;
  } ftb_exit_slot_t;

  // ---------------------------------------------------------------------------
  // S1 uFTB-256 Prediction Response (1-Cycle Zero-Bubble)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic        hit;
    logic [63:0] start_pc;
    logic [1:0]  n_cond;
    logic [3:0]  dir_mask;
    logic        is_ret;
    logic        is_ind;
    logic        is_call_ret_fold;
    ras_op_e     ras_op;
    logic [63:0] next_pc;
  } uftb_resp_t;

  // ---------------------------------------------------------------------------
  // S2 MainFTB-4K + RAS-32 + ITTAGE-1K Prediction Response (2-Cycle Override)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                   valid;
    logic                   hit;
    logic                   override;      // Disagrees with S1 uFTB
    logic [63:0]            start_pc;
    logic [1:0]             n_cond;
    logic [3:0]             dir_mask;
    logic                   is_ret;
    logic                   is_ind;
    logic                   is_call_ret_fold;
    ras_op_e                ras_op;
    logic [63:0]            next_pc;
    logic [63:0]            ras_pred_pc;
    logic                   ittg_hit;
    logic [63:0]            ittg_pred_pc;
    ftb_exit_slot_t [3:0]   exits;         // Forwarded to S3 for fast target mux
  } mftb_resp_t;

  // ---------------------------------------------------------------------------
  // S3 Single-Copy 37-Bank SEMANTAGE-MTP + Path B SPE Response (3-Cycle)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic        override;       // Disagrees with S2 direction or resolved target
    logic [63:0] start_pc;
    logic [3:0]  tage_dir_mask;  // Pure 37-Bank TAGE 4-slot mask
    logic [3:0]  final_dir_mask; // After Path B Async SPE fusion & 2-Taken seal
    logic [1:0]  taken_cnt;      // 0, 1, or 2 taken branches
    logic        taken0_valid;
    logic [1:0]  taken0_slot;
    logic        taken1_valid;
    logic [1:0]  taken1_slot;
    logic [1:0]  seal_slot;
    logic        spe_override;
    logic [63:0] next_pc;
    logic [2:0]  ckpt_id;
  } s3_pred_resp_t;

  // ---------------------------------------------------------------------------
  // Lookahead FTQ Multi-Segment Trace Descriptor (64-Entry Circular Queue)
  // Supports Slot-Level Intra-Block Partial Rollback
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic             valid;
    logic             s3_confirmed;    // Cleared S3 SEMANTAGE+SPE check
    logic [63:0]      start_pc;
    logic [1:0]       n_cond;
    logic [3:0]       pred_dir_mask;
    logic [1:0]       taken_cnt;
    logic [1:0]       taken0_slot;
    logic [1:0]       taken1_slot;
    logic [1:0]       seal_slot;
    logic [3:0][5:0]  slot_byte_off;   // Byte offset of each cond branch in block
    logic [63:0]      next_pc;
    logic [2:0]       ckpt_id;
    logic [4:0]       ras_sp_ckpt;
  } ftq_trace_desc_t;

  // ---------------------------------------------------------------------------
  // Backend Commit / Redirect Packet (Supports Intra-Block Partial Rollback)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                  valid;
    logic                  mispredict;
    logic [FTQ_PTR_BITS-1:0] ftq_idx;
    logic [2:0]            ckpt_id;
    logic [63:0]           start_pc;
    logic [1:0]            actual_n_cond;
    logic [3:0]            actual_dir_mask;
    logic [1:0]            first_bad_slot;  // 0..3: if >0, triggers Partial Rollback
    logic                  bad_slot_valid;  // 1 if direction mismatch in cond slot
    logic                  has_call;        // Block executed a CALL (updates Arch-RAS)
    logic                  ends_ret;
    logic                  ends_ind;
    logic                  is_call_ret_fold;// Intra-block CALL->RET folded static return
    logic                  preserved_has_call;      // Partial Rollback: preserved prefix has CALL
    logic [63:0]           preserved_call_br_pc;    // Preserved CALL PC for NOS/CRCU replay
    logic [63:0]           preserved_call_ret_pc;   // Preserved CALL return PC for NOS replay
    fe_exit_type_e         exit_type;
    logic [63:0]           actual_next_pc;  // Redirect PC on mispredict
    logic [63:0]           redirect_pc;     // Exact restart PC after bad slot
  } fe_commit_t;

  // ---------------------------------------------------------------------------
  // Gated Shadow Prefetcher Request to I-Cache / L2I / ITLB
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [63:0] addr;
    pf_tier_e    tier;
    logic        pf_l1i;
    logic        pf_l2i;
    logic        pf_itlb;       // Strictly gated to Hop 1..2 Direct-Synapse
    logic [3:0]  hop_depth;     // 1..8
  } shadow_pf_req_t;

  // ---------------------------------------------------------------------------
  // Shared Hash Functions (Timing-Clean XOR Folding, 2-level Logic)
  // ---------------------------------------------------------------------------
  function automatic logic [5:0] uftb_set_hash(input logic [63:0] pc);
    return pc[7:2] ^ pc[13:8];
  endfunction

  function automatic logic [19:0] uftb_tag_hash(input logic [63:0] pc);
    return pc[27:8] ^ pc[37:18];
  endfunction

  function automatic logic [9:0] mftb_set_hash(input logic [63:0] pc);
    return pc[11:2] ^ pc[21:12];
  endfunction

  function automatic logic [19:0] mftb_tag_hash(input logic [63:0] pc);
    return pc[31:12] ^ pc[43:24];
  endfunction

  function automatic logic [7:0] ittg_set_hash(input logic [63:0] pc, input logic [63:0] ph);
    return pc[9:2] ^ ph[8:1] ^ ph[16:9];
  endfunction

  function automatic logic [19:0] ittg_tag_hash(input logic [63:0] pc, input logic [63:0] ph);
    return pc[29:10] ^ ph[22:3] ^ ph[34:15];
  endfunction

endpackage : semantage_fe_pkg
