// =============================================================================
// Package     : semantage_mtp_pkg
// Description : Multi-Taken Macro-Block (At-Least 2-Taken, MAX_COND=4,
//               MAX_TAKEN=2) data structures and constants for SEMANTAGE-MTP.
//               Integrates MPC-TwigNet v0.8.B0 Route-B Macro Engine
//               (MacroTwigShapeTable + Direct/LeanFork Synapse Topology)
//               with SEMANTAGE's SPE + Bank-Dense TAGE micro core.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

package semantage_mtp_pkg;

  // ---------------------------------------------------------------------------
  // Multi-Taken Fetch-Block Architectural Constants (v0.8.B0 Redlines)
  // ---------------------------------------------------------------------------
  localparam int unsigned MAX_COND         = 4;
  localparam int unsigned MAX_TAKEN        = 2;
  localparam int unsigned SHAPE_SETS       = 512;
  localparam int unsigned SHAPE_WAYS       = 4;
  localparam int unsigned DIRECT_SETS      = 512;
  localparam int unsigned FORK_SETS        = 128;
  localparam int unsigned SYNAPSE_WAYS     = 2;
  localparam int unsigned FORK_POOL_ROWS   = 64;
  localparam int unsigned N_FORK_FEATS     = 8;
  localparam logic [10:0] INVALID_NODE_ID  = 11'h7FF;

  typedef enum logic [1:0] {
    EXIT_SPAN_OR_COND = 2'd0,
    EXIT_2TAKEN       = 2'd1,
    EXIT_ANCHOR_FAR   = 2'd2,
    EXIT_IND_OR_RET   = 2'd3
  } mtp_exit_type_e;

  // ---------------------------------------------------------------------------
  // 24-bit Explicit Macro Twig Shape Entry (512 x 4-way = 2048 x 24b = 6.0 KiB)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic       valid;
    logic [9:0] tag;        // 10-bit PC tag
    logic [1:0] n_cond;     // 0..3 representing 1..4 conditional branches
    logic [3:0] dom_mask;   // Dominant 4-bit intra-block direction template
    logic [1:0] exit_type;  // mtp_exit_type_e
    logic [3:0] conf;       // Shape stability confidence (0..15)
    logic       reserved;
  } macro_shape_entry_t;    // Total = 24 bits

  // ---------------------------------------------------------------------------
  // 24-bit Direct Synapse Entry (512 x 2-way = 1024 entries)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [9:0]  tag;
    logic [10:0] next_node_id;
    logic [1:0]  u;
  } direct_synapse_t;       // Total = 24 bits

  // ---------------------------------------------------------------------------
  // 35-bit LeanFork Synapse Entry (128 x 2-way = 256 entries)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [9:0]  tag;
    logic [10:0] target0;
    logic [10:0] target1;
    logic [1:0]  u;
  } lean_fork_entry_t;      // Total = 35 bits

  // ---------------------------------------------------------------------------
  // S0 Multi-Taken Fetch-Block Prediction Request (up to 4 conditional slots)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic              valid;
    logic [7:0]        req_id;
    logic [63:0]       start_pc;                   // Macro-block entry PC
    logic [3:0]        slot_valid;                 // Active branch slots (0..3)
    logic [3:0][63:0]  slot_pc;                    // Exact per-branch PCs
    logic [3:0][4:0]   slot_rs1;                   // Decode/predecode rs1
    logic [3:0][4:0]   slot_rs2;                   // Decode/predecode rs2
    logic [3:0]        slot_rs2_is_zero;           // Compare-to-x0 flag
    logic [3:0]        slot_is_far_or_ind;         // Forces early block seal
  } mtp_pred_req_t;

  // ---------------------------------------------------------------------------
  // S2 Macro Engine Context Output
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic        shape_hit;
    logic [10:0] curr_node_id;
    logic [1:0]  pred_n_cond;
    logic [3:0]  pred_dom_mask;
    logic [1:0]  pred_exit_type;
    logic [3:0]  shape_conf;
    logic        next_node_valid;
    logic [10:0] next_node_id;     // Predicted successor macro-block node
    logic [3:0]  syn_topo_sig;     // Hop bucket + Direct/Fork match signature
  } macro_ctx_t;

  // ---------------------------------------------------------------------------
  // S2 Multi-Taken Fetch-Block Prediction Response (At-Least 2-Taken / Cycle)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic              valid;
    logic [7:0]        req_id;
    logic [3:0]        raw_dir_mask;       // Unmasked 4-slot directions
    logic [3:0]        pred_dir_mask;      // Masked directions up to seal slot
    logic [1:0]        taken_cnt;          // 0, 1, or 2 taken branches this cycle
    logic              taken0_valid;       // 1st taken branch valid
    logic [1:0]        taken0_slot;        // 1st taken branch slot index (0..3)
    logic              taken1_valid;       // 2nd taken branch valid (2-Taken hit!)
    logic [1:0]        taken1_slot;        // 2nd taken branch slot index (1..3)
    logic [1:0]        seal_slot;          // Last valid slot in sealed fetch block
    mtp_exit_type_e    seal_exit_type;     // Block termination reason
    logic              macro_shape_hit;
    logic [10:0]       curr_node_id;
    logic              next_node_valid;
    logic [10:0]       next_node_id;       // Macro-Chain lookahead target node
    logic [2:0]        ckpt_id;            // Speculative checkpoint ID
  } mtp_pred_resp_t;

  // ---------------------------------------------------------------------------
  // Backend Macro-Block Commit / Seal Update
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic        mispredict;
    logic [2:0]  ckpt_id;
    logic [63:0] start_pc;
    logic [1:0]  actual_n_cond;
    logic [3:0]  actual_dir_mask;
    logic [1:0]  actual_exit_type;
    logic [3:0]  slot_valid;
    logic [3:0][63:0] slot_pc;
    logic [3:0]  slot_taken;
    logic [63:0] semantic_feat;
    logic [63:0] ras_hist;
    logic [55:0] flow_hist;
    logic [63:0] ghist_low;
    logic [26:0] phist;
  } mtp_update_req_t;

endpackage : semantage_mtp_pkg
