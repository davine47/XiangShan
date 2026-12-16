// =============================================================================
// Package     : mtp3t_rvi_pkg
// Description : Pure 32-bit RVI Granularity Package for MTP-3T-TC-3G+ Frontend
//               - Strictly 4-byte aligned PC (PC[1:0] == 2'b00, pc_w = pc[63:2])
//               - Zero RVC support (no is_rvc flags, no 2B split-line handling)
//               - 3-Taken Macro-Block: up to 32 RVI insns (128B = 2x64B lines)
//                 and up to 6 conditional branch slots (6C/32I)
//               - 3.500 KiB Single-Cycle S1 Mini-TAGE + 2-Entry ASB Controller
// Target      : 3.0 GHz (333 ps period, ~265 ps effective logic window)
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

package mtp3t_rvi_pkg;

  // ---------------------------------------------------------------------------
  // Pure 32-bit RVI Global Parameters
  // ---------------------------------------------------------------------------
  localparam int unsigned RVI_PC_W         = 64;
  localparam int unsigned RVI_ALIGN_SHIFT  = 2;                  // 4-byte aligned
  localparam int unsigned RVI_WORD_PC_W    = RVI_PC_W - RVI_ALIGN_SHIFT; // 62 bits

  // 3-Taken Macro-Block Geometry (32I / 6C, Unsealed RET)
  localparam int unsigned BLK_MAX_INSNS    = 32;                 // 32 RVI insns = 128B
  localparam int unsigned BLK_INST_IDX_W   = 5;                  // 0..31 exact encoding
  localparam int unsigned BLK_MAX_SLOTS    = 6;                  // 6 cond branch slots
  localparam int unsigned BLK_MAX_TAKEN    = 3;                  // 3-Taken per macro-block

  // ---------------------------------------------------------------------------
  // 3.500 KiB Single-Cycle S1 Mini-TAGE Parameters
  //   Storage = 2 banks x 512 entries x (9b tag + 6x3b ctr + 1b u)
  //           = 2 x 512 x 28b = 28,672 bits = 3.500 KiB (exact)
  // ---------------------------------------------------------------------------
  localparam int unsigned MTAGE_BANKS      = 2;
  localparam int unsigned MTAGE_ENTRIES    = 512;
  localparam int unsigned MTAGE_IDX_W      = 9;                  // $clog2(512)
  localparam int unsigned MTAGE_TAG_W      = 9;
  localparam int unsigned MTAGE_CTR_W      = 3;                  // 0..7 (>=4 Taken)
  localparam int unsigned MTAGE_U_W        = 1;
  localparam int unsigned MTAGE_GHR_T1_L   = 10;                 // Short geometric history
  localparam int unsigned MTAGE_GHR_T2_L   = 28;                 // Medium geometric history
  localparam int unsigned MTAGE_ENTRY_W    = MTAGE_TAG_W + (BLK_MAX_SLOTS * MTAGE_CTR_W) + MTAGE_U_W; // 28b
  localparam int unsigned MTAGE_TOTAL_BITS = MTAGE_BANKS * MTAGE_ENTRIES * MTAGE_ENTRY_W; // 28,672b

  // Provider Encoding
  typedef enum logic [1:0] {
    MTAGE_PROV_BASE = 2'd0, // Fallback to uFTB-512 base dom_mask
    MTAGE_PROV_T1   = 2'd1, // Bank 1 (L=10b GHR) hit
    MTAGE_PROV_T2   = 2'd2  // Bank 2 (L=28b GHR) hit (highest priority)
  } mtage_prov_e;

  // Packed 28-bit SRAM Entry Format (1 entry = 1 macro-block across 6 slots)
  typedef struct packed {
    logic [MTAGE_TAG_W-1:0]                     tag;    // [27:19] 9-bit tag
    logic [BLK_MAX_SLOTS-1:0][MTAGE_CTR_W-1:0]  ctr;    // [18:1]  6 x 3-bit saturating counters
    logic                                       u;      // [0]     1-bit useful counter
  } mtage_entry_t;

  // Compact S1 -> S3/Commit Update Metadata (eliminates extra SRAM read port on update)
  typedef struct packed {
    logic [MTAGE_IDX_W-1:0]                     idx_t1;
    logic [MTAGE_IDX_W-1:0]                     idx_t2;
    logic [MTAGE_TAG_W-1:0]                     tag_t1;
    logic [MTAGE_TAG_W-1:0]                     tag_t2;
    logic                                       hit_t1;
    logic                                       hit_t2;
    mtage_prov_e                                prov;
    logic [BLK_MAX_SLOTS-1:0]                   base_dir; // uFTB base direction for alt comparison
    mtage_entry_t                               entry_t1; // Snapshot of T1 readout at S1
    mtage_entry_t                               entry_t2; // Snapshot of T2 readout at S1
  } mtage_meta_t;

  // ---------------------------------------------------------------------------
  // Ahead-Shadow Buffer (ASB) & Ahead-Pipelined S3 Parameters
  // ---------------------------------------------------------------------------
  localparam int unsigned ASB_ENTRIES      = 2;                  // 2-entry ping-pong shadow buffer
  localparam int unsigned ASB_PTR_W        = 1;
  localparam int unsigned ASB_GHR_TAG_W    = 16;                 // Folded GHR tag for exact match
  localparam int unsigned ASB_PAYLOAD_W    = 64;                 // Parameterizable S3 SRAM readout payload
  localparam int unsigned ASB_IDX_W        = 11;                 // 2048-entry S3 SRAM bank index

  // Strict 1R1W SRAM Redirect Fallback FSM States
  typedef enum logic [1:0] {
    ASB_ST_ARMED         = 2'd0, // Steady-state: ahead-pipelining active (1c S3 override)
    ASB_ST_FALLBACK_BLK1 = 2'd1, // Redirect target block B_redir: 1R1W port busy (2c S3)
    ASB_ST_FALLBACK_BLK2 = 2'd2  // Following block B_{redir+1}: no ahead-read (2c S3, re-arms B_{redir+2})
  } asb_state_e;

  // Redirect Source Priority Encoding (Backend > Predecode > S3 > S2 > None)
  typedef enum logic [2:0] {
    REDIR_NONE   = 3'd0,
    REDIR_S2     = 3'd1, // MainFTB-8K / RAS / SemITTAGE-4K override (+1c)
    REDIR_S3     = 3'd2, // SEMANTAGE-192 override (+1c if ASB hit, +2c if fallback)
    REDIR_PREDEC = 3'd3, // IFU Pure-RVI Predecode Check (False-Hit / Missed-JAL / Bad-Tgt)
    REDIR_BE     = 3'd4  // Backend branch mispredict / exception flush (highest)
  } fe_redir_src_e;

  // ASB Shadow Entry
  typedef struct packed {
    logic                       valid;
    logic [RVI_WORD_PC_W-1:0]   pred_pc_w;    // Word-aligned predicted PC[63:2] of B_{k+1}
    logic [ASB_GHR_TAG_W-1:0]   ghr_tag;      // Folded GHR tag at ahead-launch time
    logic [ASB_PAYLOAD_W-1:0]   sram_payload; // Prefetched S3 SRAM readout data
  } asb_entry_t;

  // ---------------------------------------------------------------------------
  // Pure 32-bit RVI Helper Functions (pc >> 2, Zero RVC)
  // ---------------------------------------------------------------------------
  function automatic logic [MTAGE_IDX_W-1:0] mtage_calc_idx_t1(
    input logic [RVI_WORD_PC_W-1:0] pc_w,
    input logic [MTAGE_GHR_T2_L-1:0] ghr
  );
    return pc_w[8:0] ^ pc_w[17:9] ^ ghr[8:0] ^ {8'b0, ghr[9]};
  endfunction

  function automatic logic [MTAGE_TAG_W-1:0] mtage_calc_tag_t1(
    input logic [RVI_WORD_PC_W-1:0] pc_w,
    input logic [MTAGE_GHR_T2_L-1:0] ghr
  );
    logic [MTAGE_TAG_W-1:0] raw;
    raw = pc_w[17:9] ^ pc_w[26:18] ^ ghr[9:1] ^ {ghr[0], ghr[8:1]};
    return (raw == '0) ? {{(MTAGE_TAG_W-1){1'b0}}, 1'b1} : raw;
  endfunction

  function automatic logic [MTAGE_IDX_W-1:0] mtage_calc_idx_t2(
    input logic [RVI_WORD_PC_W-1:0] pc_w,
    input logic [MTAGE_GHR_T2_L-1:0] ghr
  );
    logic [8:0] ghr_fold;
    ghr_fold = ghr[8:0] ^ ghr[17:9] ^ ghr[26:18] ^ {8'b0, ghr[27]};
    return pc_w[8:0] ^ pc_w[17:9] ^ ghr_fold;
  endfunction

  function automatic logic [MTAGE_TAG_W-1:0] mtage_calc_tag_t2(
    input logic [RVI_WORD_PC_W-1:0] pc_w,
    input logic [MTAGE_GHR_T2_L-1:0] ghr
  );
    logic [MTAGE_TAG_W-1:0] raw;
    raw = pc_w[17:9] ^ pc_w[26:18] ^ ghr[9:1] ^ ghr[18:10] ^ ghr[27:19];
    return (raw == '0) ? {{(MTAGE_TAG_W-1){1'b0}}, 1'b1} : raw;
  endfunction

  // 3-bit Saturating Counter Update (0..7, Taken >= 4, Not-Taken <= 3)
  function automatic logic [MTAGE_CTR_W-1:0] sat_ctr3_upd(
    input logic [MTAGE_CTR_W-1:0] ctr,
    input logic                   taken
  );
    if (taken) begin
      return (ctr == 3'd7) ? 3'd7 : (ctr + 3'd1);
    end else begin
      return (ctr == 3'd0) ? 3'd0 : (ctr - 3'd1);
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Unified Multi-Slot Macro-Block GHR Shift (Up to & Including First Taken)
  //   Prevents S1/S2/S3 GHR divergence across 6C/32I pure-RVI macro-blocks.
  //   Example: slot_mask=6'b00_0111, pred_dir=6'b00_0100 -> shifts 3'b001.
  // ---------------------------------------------------------------------------
  function automatic logic [MTAGE_GHR_T2_L-1:0] mtage_ghr_shift_block(
    input logic [MTAGE_GHR_T2_L-1:0] ghr_in,
    input logic [BLK_MAX_SLOTS-1:0]  slot_mask,
    input logic [BLK_MAX_SLOTS-1:0]  pred_dir
  );
    logic [MTAGE_GHR_T2_L-1:0] ghr_next;
    logic                      stopped;
    ghr_next = ghr_in;
    stopped  = 1'b0;
    for (int i = 0; i < BLK_MAX_SLOTS; i++) begin
      if (!stopped && slot_mask[i]) begin
        ghr_next = {ghr_next[MTAGE_GHR_T2_L-2:0], pred_dir[i]};
        if (pred_dir[i]) begin
          stopped = 1'b1;
        end
      end
    end
    return ghr_next;
  endfunction

  // Bit-Exact Frontend GHR & Predictor Checkpoint (FTQ / S3 / BE Rollback)
  typedef struct packed {
    logic [RVI_WORD_PC_W-1:0]  pc_w;
    logic [MTAGE_GHR_T2_L-1:0] ghr_pre;
    logic [MTAGE_GHR_T2_L-1:0] ghr_post;
    logic [BLK_MAX_SLOTS-1:0]  slot_mask;
    logic [BLK_MAX_SLOTS-1:0]  pred_dir;
    logic                      mtage_hit;
    mtage_meta_t               mtage_meta;
  } fe_ckpt_t;

endpackage : mtp3t_rvi_pkg
