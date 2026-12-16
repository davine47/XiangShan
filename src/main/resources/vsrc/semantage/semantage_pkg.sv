// =============================================================================
// Module      : semantage_pkg
// Description : Parameterized configuration package, packed microarchitecture
//               data structures, and bit-level hash helpers for SEMANTAGE
//               (SEMantic-Aware Non-Value TAGE) on RV64.
//               Supports both SEMANTAGE-64 (30-bank, 63.869 KiB) and
//               SEMANTAGE-192 (40-bank, 191.192 KiB) in a unified 3-cycle
//               high-frequency pipeline (S0 -> S1 -> S2).
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

package semantage_pkg;

  // ---------------------------------------------------------------------------
  // Architecture Profile Selection
  // ---------------------------------------------------------------------------
  typedef enum logic {
    CFG_SEMANTAGE_64  = 1'b0,
    CFG_SEMANTAGE_192 = 1'b1
  } semantage_cfg_e;

  // ---------------------------------------------------------------------------
  // Unified Parameter Bundle (Computed at Elaboration Time)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    int unsigned pc_width;
    int unsigned nhist;
    int unsigned born;
    int unsigned nbank_low;
    int unsigned nbank_high;
    int unsigned fold_factor;     // Logical banks folded per physical 1RW SRAM
    int unsigned logg;            // Log2 entries per logical TAGE bank
    int unsigned tbits_low;       // Tag width for low-history pool
    int unsigned tbits_high;      // Tag width for high-history pool (+4 bits)
    int unsigned cwidth;          // TAGE prediction counter width (3-bit signed)
    int unsigned uwidth;          // TAGE useful counter width (1-bit)
    int unsigned logb;            // Bimodal table log2 entries
    int unsigned hyst_shift;      // Bimodal hysteresis sharing shift
    int unsigned logl;            // Trimmed Loop override log2 entries
    int unsigned min_hist;        // Geometric history lower bound
    int unsigned max_hist;        // Geometric history upper bound
    int unsigned perc_width;      // Signed GEHL counter width (6-bit)
    int unsigned log_pnb;         // PPU semantic GEHL table log2 entries
    int unsigned log_rnb;         // CRCU call-return GEHL table log2 entries
    int unsigned log_fnb;         // IFFU indirect-flow GEHL table log2 entries
    bit          enable_iffu;     // 0 for 64 KiB, 1 for 192 KiB
    int unsigned ckpt_depth;      // Speculative checkpoint FIFO depth
  } semantage_params_t;

  function automatic semantage_params_t get_semantage_params(input semantage_cfg_e cfg);
    semantage_params_t p;
    p.pc_width   = 64;
    p.nhist      = 36;
    p.born       = 13;
    p.cwidth     = 3;
    p.uwidth     = 1;
    p.hyst_shift = 2;
    p.perc_width = 6;
    p.ckpt_depth = 8;

    if (cfg == CFG_SEMANTAGE_192) begin
      // SEMANTAGE-192: 191.192 KiB, 40 logical banks (folded into 10 physical SRAMs)
      p.nbank_low   = 15;
      p.nbank_high  = 25;
      p.fold_factor = 4;
      p.logg        = 11;
      p.tbits_low   = 9;
      p.tbits_high  = 13;
      p.logb        = 15;
      p.logl        = 6;
      p.min_hist    = 6;
      p.max_hist    = 3000;
      p.log_pnb     = 11;
      p.log_rnb     = 10;
      p.log_fnb     = 10;
      p.enable_iffu = 1'b1;
    end else begin
      // SEMANTAGE-64: 63.869 KiB, 30 logical banks (folded into 15 physical SRAMs)
      p.nbank_low   = 10;
      p.nbank_high  = 20;
      p.fold_factor = 2;
      p.logg        = 10;
      p.tbits_low   = 8;
      p.tbits_high  = 12;
      p.logb        = 13;
      p.logl        = 5;
      p.min_hist    = 5;
      p.max_hist    = 2000;
      p.log_pnb     = 9;
      p.log_rnb     = 9;
      p.log_fnb     = 10;
      p.enable_iffu = 1'b0;
    end
    return p;
  endfunction

  // ---------------------------------------------------------------------------
  // PPU (Producer Provenance Unit) 16-bit Register Metadata Format
  // Exact 1:1 match with SEMANTAGE C++ Golden Model:
  //   [15]    direct_load : Produced directly by a memory load instruction
  //   [14]    load_chain  : Transitive load-dependency taint from rs1/rs2
  //   [13]    ret_prov    : Populated by RET->a0 taint or propagated via SLT/CMP
  //   [12:11] src_kind    : XOR-inherited 2-bit producer class from rs1/rs2
  //   [10:9]  prod_kind   : Producer op class (0:ALU, 1:Shift, 2:Cmp, 3:Load)
  //   [8:0]   prod_pc_fp  : 9-bit folded PC fingerprint (pc[9:1] ^ pc[17:9])
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic       direct_load;
    logic       load_chain;
    logic       ret_prov;
    logic [1:0] src_kind;
    logic [1:0] prod_kind;
    logic [8:0] prod_pc_fp;
  } ppu_entry_t;

  // ---------------------------------------------------------------------------
  // Decode-Stage Metadata Interface (Zero Backend Value Forwarding)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [63:0] pc;
    logic [4:0]  rd;
    logic [4:0]  rs1;
    logic [4:0]  rs2;
    logic        is_load;
    logic [1:0]  prod_kind;   // 0:ALU, 1:Shift, 2:Cmp/SLT, 3:Load
    logic        is_cmp_op;   // Asserted for RV64 slt/slti/sltu/sltiu
    logic        is_call;     // JAL/JALR with rd in {x1, x5}
    logic        is_ret;      // JALR rs1 in {x1, x5}, rd == x0
    logic [63:0] ret_pc;      // Link address (pc + 4 or pc + 2 for RVC)
    logic        is_ind_br;   // Indirect jump/branch (non-return JALR)
    logic [63:0] ind_tgt_pc;  // Resolved/predicted indirect target PC
  } decode_info_t;

  // ---------------------------------------------------------------------------
  // S0 Prediction Request Interface
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [63:0] pc;
    logic [4:0]  rs1;
    logic [4:0]  rs2;
    logic        rs2_is_zero; // True when rs2==x0 or immediate-zero compare
    logic [7:0]  req_id;      // Fetch/FTQ tracking tag
  } pred_req_t;

  // ---------------------------------------------------------------------------
  // S2 Prediction Response Interface (3-Cycle Latency: S0 -> S1 -> S2)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic               valid;
    logic [7:0]         req_id;
    logic               pred_dir;       // Final fused direction (1=Taken, 0=NT)
    logic               tage_pred;      // Core TAGE direction before SPE fusion
    logic               alt_pred;       // Alternate TAGE/bimodal direction
    logic               loop_override;  // Trimmed Loop override asserted
    logic               spe_override;   // SPE fusion inverted TAGE direction
    logic [5:0]         provider_bank;  // Winning TAGE logical table (0=bimodal)
    logic [5:0]         alt_bank;       // Alternate TAGE logical table
    logic signed [11:0] spe_sum;        // Signed SPE fusion confidence sum
    logic [2:0]         ckpt_id;        // Allocated speculative checkpoint ID
  } pred_resp_t;

  // ---------------------------------------------------------------------------
  // Backend Commit / Redirect Update Interface
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic               valid;
    logic               mispredict;     // Triggers 1-cycle checkpoint recovery
    logic [2:0]         ckpt_id;        // Checkpoint ID to restore on flush
    logic [63:0]        pc;
    logic               taken;          // Actual resolved branch direction
    logic               pred_dir;       // Original S2 prediction
    logic               tage_pred;      // Original TAGE prediction
    logic               alt_pred;       // Original alternate prediction
    logic [5:0]         provider_bank;  // Original winning TAGE table
    logic [5:0]         alt_bank;       // Original alternate TAGE table
    logic signed [11:0] spe_sum;        // Original SPE sum
    logic [63:0]        semantic_feat;  // Captured S0 PPU 64b semantic feature
    logic [63:0]        ras_hist;       // Captured S0 CRCU 64b call-return hist
    logic [55:0]        flow_hist;      // Captured S0 IFFU 56b indirect-flow hist
    logic [63:0]        ghist_low;      // Captured S0 lower 64b global history
    logic [26:0]        phist;          // Captured S0 27b path history
  } update_req_t;

  // ---------------------------------------------------------------------------
  // Saturating Signed Counter Update Helper
  // ---------------------------------------------------------------------------
  function automatic logic signed [7:0] sat_update_s(
    input logic signed [7:0] val,
    input logic              inc,
    input int unsigned       width
  );
    logic signed [7:0] max_val;
    logic signed [7:0] min_val;
    max_val =  (8'sd1 <<< (width - 1)) - 8'sd1;
    min_val = -(8'sd1 <<< (width - 1));
    if (inc) begin
      return (val < max_val) ? (val + 8'sd1) : max_val;
    end else begin
      return (val > min_val) ? (val - 8'sd1) : min_val;
    end
  endfunction

  // ---------------------------------------------------------------------------
  // GEHL History Folding Index Function (Exact Match with Gindex)
  // ---------------------------------------------------------------------------
  function automatic logic [15:0] gehl_fold_index(
    input logic [63:0] pc,
    input logic [63:0] hist,
    input int unsigned hist_len,
    input int unsigned log_entries
  );
    logic [63:0] masked_hist;
    logic [15:0] acc;
    int unsigned shift;
    masked_hist = (hist_len >= 64) ? hist : (hist & ((64'd1 << hist_len) - 64'd1));
    acc         = pc[15:0] ^ (pc[31:16] >> 1);
    for (shift = 0; shift < 64; shift += log_entries) begin
      if (shift < hist_len) begin
        acc ^= logic'(masked_hist >> shift);
      end
    end
    return acc & ((16'd1 << log_entries) - 16'd1);
  endfunction

endpackage : semantage_pkg
