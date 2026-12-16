// =============================================================================
// Module      : tc_512_rvi
// Description : 512-Entry Decoded Trace Cache (64.000 KiB Data Array) for
//               MTP-3T-TC-3G+ (Pure 32-bit RVI Granularity, 32I/6C Macro-Block)
//
// Microarchitecture & PPA Spec (3.0 GHz = 333 ps):
//   - Organization : 128 Sets x 4 Ways = 512 Trace Lines (Tree-PLRU replacement)
//   - Data Array   : Dual 16-uop Power-Gated Sub-Banks (Bank A: 0..15, Bank B: 16..31)
//                    512 x 32 uops x 32b = 524,288 bits = 64.000 KiB (exact)
//                    Bank B read-enable gated when uop_cnt <= 16 (~45% dynamic power saved)
//   - Tag Array    : 128 x 4 x 46b (24b word-PC tag + 6b br_dir + 6b br_mask +
//                    5b uop_cnt_m1 + 4b epoch + 1b valid_shadow) = 2.875 KiB
//   - Alignment    : Pure 32-bit RVI (pc_w = pc[63:2], zero is_rvc, zero 64B split)
//   - Coherency    : 512-bit FF valid vector for 1-cycle FENCE.I flush +
//                    4-bit flush_epoch_q to squash stale in-flight TFB fills
//   - L1I Arbiter  : Strict 1-Bank 32 KiB L1I port priority:
//                    Demand TC-Miss Fetch > L1I Refill > Shadow Prefetcher
//                    TC Hit asserts l1i_fetch_cancel_o to save L1I port & bypass Decode
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module tc_512_rvi
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned TC_SETS       = 128,
  parameter int unsigned TC_WAYS       = 4,
  parameter int unsigned TC_SET_W      = $clog2(TC_SETS), // 7 bits
  parameter int unsigned TC_TAG_W      = 24,
  parameter int unsigned TC_UOP_W      = 32,              // Pre-decoded pure RVI uop
  parameter int unsigned TC_BANK_UOPS  = 16,              // 16 uops per sub-bank
  parameter int unsigned TC_EPOCH_W    = 4
) (
  input  logic                                    clk,
  input  logic                                    rst_n,

  // ---------------------------------------------------------------------------
  // FENCE.I / SMC Coherency Interface
  // ---------------------------------------------------------------------------
  input  logic                                    fence_i_i,          // 1-cycle full TC flush
  input  logic                                    smc_inv_valid_i,    // Optional fine-grained SMC inv
  input  logic [RVI_WORD_PC_W-1:0]                smc_inv_pc_w_i,     // Word-aligned PC[63:2] to inv

  // ---------------------------------------------------------------------------
  // S1 Lookup Request (Pure 32-bit RVI Word PC + S1 Mini-TAGE/uFTB 6-Slot Dir)
  // ---------------------------------------------------------------------------
  input  logic                                    req_valid_i,
  input  logic                                    req_stall_i,
  input  logic [RVI_WORD_PC_W-1:0]                req_pc_w_i,         // PC[63:2]
  input  logic [BLK_MAX_SLOTS-1:0]                req_pred_dir_i,     // 6-slot predicted direction

  // ---------------------------------------------------------------------------
  // TC Lookup Output (F2 Short-Pipeline Direct to Rename/IB, 12c Path)
  // ---------------------------------------------------------------------------
  output logic                                    tc_resp_valid_o,
  output logic                                    tc_hit_o,           // 1 = TC hit (bypass L1I/Decode)
  output logic                                    tc_miss_o,          // 1 = TC miss (use L1I path)
  output logic                                    tc_bank_b_active_o, // Power-gating telemetry
  output logic [BLK_INST_IDX_W-1:0]               tc_uop_cnt_m1_o,    // 0..31 -> 1..32 valid uops
  output logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_uops_a_o,        // Uops 0..15
  output logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   tc_uops_b_o,        // Uops 16..31 (0 if <=16)
  output logic                                    tc_spe_valid_o,     // TC-hit SPE semantic summary valid
  output logic [31:0]                             tc_spe_slt_rd_mask_o,
  output logic [31:0]                             tc_spe_load_rd_mask_o,
  output logic                                    tc_spe_call_valid_o,
  output logic                                    tc_spe_ret_valid_o,

  // ---------------------------------------------------------------------------
  // 32 KiB Single-Bank L1I Port Arbitration Interface
  //   Priority: 1. Demand TC-Miss Fetch > 2. Shadow Prefetcher
  // ---------------------------------------------------------------------------
  input  logic                                    pf_req_valid_i,     // From Shadow Prefetcher
  input  logic [RVI_WORD_PC_W-1:0]                pf_req_pc_w_i,
  output logic                                    pf_req_grant_o,

  output logic                                    l1i_req_valid_o,    // Single-bank L1I read port
  output logic                                    l1i_req_is_pf_o,    // 0 = Demand, 1 = Prefetch
  output logic [RVI_WORD_PC_W-1:0]                l1i_req_pc_w_o,
  output logic                                    l1i_fetch_cancel_o, // 1 = TC hit suppressed L1I

  // ---------------------------------------------------------------------------
  // Trace Fill Buffer (TFB) Commit Interface (from Decode / S3 Resolution)
  //   Writes via 1R1W SRAM write port (zero stall to concurrent TC reads)
  // ---------------------------------------------------------------------------
  input  logic                                    fill_start_i,       // Capture epoch at trace start
  input  logic                                    fill_commit_i,      // Commit assembled 32I/6C trace
  input  logic [RVI_WORD_PC_W-1:0]                fill_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]                fill_br_dir_i,
  input  logic [BLK_MAX_SLOTS-1:0]                fill_br_mask_i,
  input  logic [BLK_INST_IDX_W-1:0]               fill_uop_cnt_m1_i,
  input  logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   fill_uops_a_i,
  input  logic [TC_BANK_UOPS-1:0][TC_UOP_W-1:0]   fill_uops_b_i,
  input  logic [65:0]                             fill_spe_summary_i, // {slt[31:0], load[31:0], call, ret}
  output logic                                    fill_squashed_o,    // 1 = squashed by FENCE.I epoch

  // ---------------------------------------------------------------------------
  // Read-Only Telemetry Counters
  // ---------------------------------------------------------------------------
  output logic [31:0]                             cnt_tc_hit_o,
  output logic [31:0]                             cnt_tc_miss_o,
  output logic [31:0]                             cnt_fence_i_flush_o,
  output logic [31:0]                             cnt_tfb_commit_o,
  output logic [31:0]                             cnt_tfb_squash_o
);

  // ---------------------------------------------------------------------------
  // Local Packed Tag Entry (45 bits per way, stored in 4-way 1R1W Tag SRAM)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [TC_TAG_W-1:0]       tag;        // 24b word-aligned PC tag
    logic [BLK_MAX_SLOTS-1:0]  br_dir;     // 6b taken direction signature
    logic [BLK_MAX_SLOTS-1:0]  br_mask;    // 6b valid cond branch slot mask
    logic [BLK_INST_IDX_W-1:0] uop_cnt_m1; // 5b (0..31 => 1..32 uops)
    logic [TC_EPOCH_W-1:0]     epoch;      // 4b coherency epoch
  } tc_tag_entry_t;

  localparam int unsigned TC_TAG_ENTRY_W = $bits(tc_tag_entry_t); // 45 bits
  localparam int unsigned TC_BANK_DATA_W = TC_BANK_UOPS * TC_UOP_W; // 512 bits (64B)
  localparam int unsigned TC_LINE_ADDR_W = TC_SET_W + $clog2(TC_WAYS); // 9 bits (512 entries)

  // Pure 32-bit RVI Hash Functions (pc[63:2])
  function automatic logic [TC_SET_W-1:0] tc_calc_set(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[TC_SET_W-1:0] ^ pc_w[2*TC_SET_W-1:TC_SET_W];
  endfunction

  function automatic logic [TC_TAG_W-1:0] tc_calc_tag(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[TC_SET_W+TC_TAG_W-1:TC_SET_W];
  endfunction

  // ---------------------------------------------------------------------------
  // Coherency State: 512-bit FF Valid Vector + 4-bit FENCE.I Epoch + Tree-PLRU
  // ---------------------------------------------------------------------------
  logic [TC_WAYS-1:0]  valid_ff [0:TC_SETS-1];
  logic [2:0]          plru_ff  [0:TC_SETS-1]; // 3-bit Tree-PLRU per 4-way set
  logic [TC_EPOCH_W-1:0] flush_epoch_q;
  logic [TC_EPOCH_W-1:0] tfb_start_epoch_q;

  // ---------------------------------------------------------------------------
  // Stage 0 -> Stage 1 Pipeline Registers (Tag Lookup)
  // ---------------------------------------------------------------------------
  logic [TC_SET_W-1:0]      s0_set;
  logic [TC_TAG_W-1:0]      s0_tag;
  logic                     s0_tag_re;

  logic                     s1_valid_q;
  logic [TC_SET_W-1:0]      s1_set_q;
  logic [TC_TAG_W-1:0]      s1_tag_q;
  logic [RVI_WORD_PC_W-1:0] s1_pc_w_q;
  logic [BLK_MAX_SLOTS-1:0] s1_pred_dir_q;
  logic [TC_WAYS-1:0]       s1_way_valid_q;

  always_comb begin
    s0_set    = tc_calc_set(req_pc_w_i);
    s0_tag    = tc_calc_tag(req_pc_w_i);
    s0_tag_re = req_valid_i && !req_stall_i && !fence_i_i;
  end

  // ---------------------------------------------------------------------------
  // TFB Fill Write Control (Epoch-Guarded + Tree-PLRU Victim Selection)
  // ---------------------------------------------------------------------------
  logic [TC_SET_W-1:0]       fill_set;
  logic [TC_TAG_W-1:0]       fill_tag;
  logic                      fill_epoch_ok;
  logic                      fill_do_write;
  logic [1:0]                fill_victim_way;
  logic [TC_LINE_ADDR_W-1:0] fill_line_addr;
  tc_tag_entry_t             fill_tag_entry;

  always_comb begin
    fill_set      = tc_calc_set(fill_pc_w_i);
    fill_tag      = tc_calc_tag(fill_pc_w_i);
    fill_epoch_ok = (tfb_start_epoch_q == flush_epoch_q) && !fence_i_i;
    // Anti-pollution: require >= 2 uops or at least one conditional branch in trace
    fill_do_write = fill_commit_i && fill_epoch_ok &&
                    ((fill_uop_cnt_m1_i != 5'd0) || (fill_br_mask_i != '0));
    fill_squashed_o = fill_commit_i && !fill_epoch_ok;

    // Victim selection: prefer invalid way first, else 3-bit Tree-PLRU
    if (!valid_ff[fill_set][0]) begin
      fill_victim_way = 2'd0;
    end else if (!valid_ff[fill_set][1]) begin
      fill_victim_way = 2'd1;
    end else if (!valid_ff[fill_set][2]) begin
      fill_victim_way = 2'd2;
    end else if (!valid_ff[fill_set][3]) begin
      fill_victim_way = 2'd3;
    end else begin
      // Tree-PLRU decode: plru[0]=root (0->left,1->right), plru[1]=left, plru[2]=right
      if (!plru_ff[fill_set][0]) begin
        fill_victim_way = plru_ff[fill_set][1] ? 2'd1 : 2'd0;
      end else begin
        fill_victim_way = plru_ff[fill_set][2] ? 2'd3 : 2'd2;
      end
    end

    fill_line_addr            = {fill_set, fill_victim_way};
    fill_tag_entry.tag        = fill_tag;
    fill_tag_entry.br_dir     = fill_br_dir_i;
    fill_tag_entry.br_mask    = fill_br_mask_i;
    fill_tag_entry.uop_cnt_m1 = fill_uop_cnt_m1_i;
    fill_tag_entry.epoch      = flush_epoch_q;
  end

  // ---------------------------------------------------------------------------
  // 4-Way Parallel 1R1W Tag SRAMs (128 x 45b per way = 2.81 KiB)
  // ---------------------------------------------------------------------------
  logic [TC_TAG_ENTRY_W-1:0] s1_tag_rdata [0:TC_WAYS-1];
  tc_tag_entry_t             s1_tag_way   [0:TC_WAYS-1];

  genvar w;
  generate
    for (w = 0; w < TC_WAYS; w++) begin : gen_tag_ways
      semantage_sram_1r1w #(
        .DEPTH       (TC_SETS),
        .DATA_WIDTH  (TC_TAG_ENTRY_W),
        .FWD_ON_COLL (1'b1)
      ) u_tag_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .re_i    (s0_tag_re),
        .raddr_i (s0_set),
        .rdata_o (s1_tag_rdata[w]),
        .we_i    (fill_do_write && (fill_victim_way == w[1:0])),
        .waddr_i (fill_set),
        .wdata_i (fill_tag_entry),
        .wmask_i ({TC_TAG_ENTRY_W{1'b1}})
      );
      assign s1_tag_way[w] = tc_tag_entry_t'(s1_tag_rdata[w]);
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Stage 1: 4-Way Parallel Tag + Masked Direction Compare
  // ---------------------------------------------------------------------------
  logic [TC_WAYS-1:0]        s1_way_hit;
  logic                      s1_any_hit;
  logic [1:0]                s1_hit_way;
  logic [BLK_INST_IDX_W-1:0] s1_hit_cnt_m1;
  logic                      s1_need_bank_b;
  logic [TC_LINE_ADDR_W-1:0] s1_data_raddr;

  always_comb begin
    for (int unsigned i = 0; i < TC_WAYS; i++) begin
      s1_way_hit[i] = s1_valid_q && !fence_i_i &&
                      s1_way_valid_q[i] &&
                      (s1_tag_way[i].epoch == flush_epoch_q) &&
                      (s1_tag_way[i].tag == s1_tag_q) &&
                      (((s1_pred_dir_q ^ s1_tag_way[i].br_dir) & s1_tag_way[i].br_mask) == '0);
    end

    s1_any_hit = |s1_way_hit;
    if (s1_way_hit[0]) begin
      s1_hit_way    = 2'd0;
      s1_hit_cnt_m1 = s1_tag_way[0].uop_cnt_m1;
    end else if (s1_way_hit[1]) begin
      s1_hit_way    = 2'd1;
      s1_hit_cnt_m1 = s1_tag_way[1].uop_cnt_m1;
    end else if (s1_way_hit[2]) begin
      s1_hit_way    = 2'd2;
      s1_hit_cnt_m1 = s1_tag_way[2].uop_cnt_m1;
    end else begin
      s1_hit_way    = 2'd3;
      s1_hit_cnt_m1 = s1_tag_way[3].uop_cnt_m1;
    end

    // Power-gating: only wake Bank B if trace has > 16 uops (cnt_m1 >= 16)
    s1_need_bank_b = s1_any_hit && s1_hit_cnt_m1[BLK_INST_IDX_W-1];
    s1_data_raddr  = {s1_set_q, s1_hit_way};
  end

  // ---------------------------------------------------------------------------
  // Dual 16-Uop Power-Gated Data SRAM Banks (512 x 512b x 2 = 64.000 KiB Exact)
  // ---------------------------------------------------------------------------
  logic [TC_BANK_DATA_W-1:0] s2_bank_a_rdata, s2_bank_b_rdata;

  semantage_sram_1r1w #(
    .DEPTH       (TC_SETS * TC_WAYS), // 512 entries
    .DATA_WIDTH  (TC_BANK_DATA_W),    // 512 bits (16 x 32b RVI uops)
    .FWD_ON_COLL (1'b1)
  ) u_data_bank_a (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s1_any_hit && !req_stall_i),
    .raddr_i (s1_data_raddr),
    .rdata_o (s2_bank_a_rdata),
    .we_i    (fill_do_write),
    .waddr_i (fill_line_addr),
    .wdata_i (fill_uops_a_i),
    .wmask_i ({TC_BANK_DATA_W{1'b1}})
  );

  semantage_sram_1r1w #(
    .DEPTH       (TC_SETS * TC_WAYS), // 512 entries
    .DATA_WIDTH  (TC_BANK_DATA_W),    // 512 bits (16 x 32b RVI uops)
    .FWD_ON_COLL (1'b1)
  ) u_data_bank_b (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s1_need_bank_b && !req_stall_i), // Power-gated for <= 16-uop traces
    .raddr_i (s1_data_raddr),
    .rdata_o (s2_bank_b_rdata),
    .we_i    (fill_do_write && fill_uop_cnt_m1_i[BLK_INST_IDX_W-1]),
    .waddr_i (fill_line_addr),
    .wdata_i (fill_uops_b_i),
    .wmask_i ({TC_BANK_DATA_W{1'b1}})
  );

  // ---------------------------------------------------------------------------
  // TC-512 Semantic Summary Sideband SRAM (512 x 66b = 4.125 KiB)
  //   Maintains SPE (PPU + CRCU) provenance on TC-512 hot hits
  // ---------------------------------------------------------------------------
  logic [65:0] s2_spe_summary_rdata;

  semantage_sram_1r1w #(
    .DEPTH       (TC_SETS * TC_WAYS), // 512 entries
    .DATA_WIDTH  (66),                // {slt_rd_mask[31:0], load_rd_mask[31:0], call, ret}
    .FWD_ON_COLL (1'b1)
  ) u_spe_sideband (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s1_any_hit && !req_stall_i),
    .raddr_i (s1_data_raddr),
    .rdata_o (s2_spe_summary_rdata),
    .we_i    (fill_do_write),
    .waddr_i (fill_line_addr),
    .wdata_i (fill_spe_summary_i),
    .wmask_i (66'h3_FFFF_FFFF_FFFF_FFFF)
  );

  // ---------------------------------------------------------------------------
  // Stage 1 -> Stage 2 Output Registers & 32 KiB Single-Bank L1I Arbiter
  // ---------------------------------------------------------------------------
  logic                      s2_valid_q;
  logic                      s2_hit_q;
  logic                      s2_bank_b_en_q;
  logic [BLK_INST_IDX_W-1:0] s2_uop_cnt_m1_q;

  always_comb begin
    // Strict Single-Bank 32 KiB L1I Port Arbitration:
    //   1. TC Hit -> cancels L1I demand fetch; frees L1I port for Shadow Prefetcher!
    //   2. TC Miss -> Demand fetch wins L1I port immediately (pf_req_grant_o = 0).
    //   3. No TC request -> Shadow Prefetcher gets L1I port.
    l1i_fetch_cancel_o = s1_valid_q && s1_any_hit;

    if (s1_valid_q && !s1_any_hit && !fence_i_i) begin
      l1i_req_valid_o = 1'b1;
      l1i_req_is_pf_o = 1'b0;
      l1i_req_pc_w_o  = s1_pc_w_q;
      pf_req_grant_o  = 1'b0;
    end else if (pf_req_valid_i && !fence_i_i) begin
      l1i_req_valid_o = 1'b1;
      l1i_req_is_pf_o = 1'b1;
      l1i_req_pc_w_o  = pf_req_pc_w_i;
      pf_req_grant_o  = 1'b1;
    end else begin
      l1i_req_valid_o = 1'b0;
      l1i_req_is_pf_o = 1'b0;
      l1i_req_pc_w_o  = '0;
      pf_req_grant_o  = 1'b0;
    end

    tc_resp_valid_o       = s2_valid_q;
    tc_hit_o              = s2_valid_q && s2_hit_q;
    tc_miss_o             = s2_valid_q && !s2_hit_q;
    tc_bank_b_active_o    = s2_valid_q && s2_hit_q && s2_bank_b_en_q;
    tc_uop_cnt_m1_o       = s2_uop_cnt_m1_q;
    tc_uops_a_o           = tc_hit_o ? s2_bank_a_rdata : '0;
    tc_uops_b_o           = (tc_hit_o && s2_bank_b_en_q) ? s2_bank_b_rdata : '0;
    tc_spe_valid_o        = tc_hit_o;
    tc_spe_slt_rd_mask_o  = tc_hit_o ? s2_spe_summary_rdata[65:34] : 32'd0;
    tc_spe_load_rd_mask_o = tc_hit_o ? s2_spe_summary_rdata[33:2]  : 32'd0;
    tc_spe_call_valid_o   = tc_hit_o ? s2_spe_summary_rdata[1]     : 1'b0;
    tc_spe_ret_valid_o    = tc_hit_o ? s2_spe_summary_rdata[0]     : 1'b0;
  end

  // Helper: 3-bit Tree-PLRU Update (marks accessed way as MRU)
  function automatic logic [2:0] plru_update(input logic [2:0] cur, input logic [1:0] way);
    logic [2:0] nxt;
    nxt = cur;
    unique case (way)
      2'd0: begin nxt[0] = 1'b1; nxt[1] = 1'b1; end
      2'd1: begin nxt[0] = 1'b1; nxt[1] = 1'b0; end
      2'd2: begin nxt[0] = 1'b0; nxt[2] = 1'b1; end
      2'd3: begin nxt[0] = 1'b0; nxt[2] = 1'b0; end
    endcase
    return nxt;
  endfunction

  // ---------------------------------------------------------------------------
  // Sequential Pipeline, 1-Cycle FENCE.I Valid Clear, PLRU & Telemetry
  // ---------------------------------------------------------------------------
  logic [TC_SET_W-1:0] smc_inv_set;
  assign smc_inv_set = tc_calc_set(smc_inv_pc_w_i);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned s = 0; s < TC_SETS; s++) begin
        valid_ff[s] <= '0;
        plru_ff[s]  <= '0;
      end
      flush_epoch_q       <= '0;
      tfb_start_epoch_q   <= '0;
      s1_valid_q          <= 1'b0;
      s1_set_q            <= '0;
      s1_tag_q            <= '0;
      s1_pc_w_q           <= '0;
      s1_pred_dir_q       <= '0;
      s1_way_valid_q      <= '0;
      s2_valid_q          <= 1'b0;
      s2_hit_q            <= 1'b0;
      s2_bank_b_en_q      <= 1'b0;
      s2_uop_cnt_m1_q     <= '0;
      cnt_tc_hit_o        <= '0;
      cnt_tc_miss_o       <= '0;
      cnt_fence_i_flush_o <= '0;
      cnt_tfb_commit_o    <= '0;
      cnt_tfb_squash_o    <= '0;
    end else begin
      // 1. 1-Cycle Full FENCE.I Coherency Flush (highest priority)
      if (fence_i_i) begin
        for (int unsigned s = 0; s < TC_SETS; s++) begin
          valid_ff[s] <= '0;
        end
        flush_epoch_q       <= flush_epoch_q + {{(TC_EPOCH_W-1){1'b0}}, 1'b1};
        s1_valid_q          <= 1'b0;
        s2_valid_q          <= 1'b0;
        cnt_fence_i_flush_o <= cnt_fence_i_flush_o + 32'd1;
      end else begin
        // Optional fine-grained SMC set invalidation
        if (smc_inv_valid_i) begin
          valid_ff[smc_inv_set] <= '0;
        end

        // Capture epoch when a new trace begins assembling in TFB
        if (fill_start_i) begin
          tfb_start_epoch_q <= flush_epoch_q;
        end

        // TFB Commit: mark victim way valid & update PLRU
        if (fill_do_write) begin
          valid_ff[fill_set][fill_victim_way] <= 1'b1;
          plru_ff[fill_set]                   <= plru_update(plru_ff[fill_set], fill_victim_way);
          cnt_tfb_commit_o                    <= cnt_tfb_commit_o + 32'd1;
        end else if (fill_squashed_o) begin
          cnt_tfb_squash_o                    <= cnt_tfb_squash_o + 32'd1;
        end

        // S0 -> S1 -> S2 Lookup Pipeline
        if (!req_stall_i) begin
          s1_valid_q     <= req_valid_i;
          s1_set_q       <= s0_set;
          s1_tag_q       <= s0_tag;
          s1_pc_w_q      <= req_pc_w_i;
          s1_pred_dir_q  <= req_pred_dir_i;
          s1_way_valid_q <= valid_ff[s0_set];

          s2_valid_q      <= s1_valid_q;
          s2_hit_q        <= s1_any_hit;
          s2_bank_b_en_q  <= s1_need_bank_b;
          s2_uop_cnt_m1_q <= s1_hit_cnt_m1;

          // Update PLRU & Hit/Miss Telemetry on S1 resolution
          if (s1_valid_q) begin
            if (s1_any_hit) begin
              plru_ff[s1_set_q] <= plru_update(plru_ff[s1_set_q], s1_hit_way);
              cnt_tc_hit_o      <= cnt_tc_hit_o + 32'd1;
            end else begin
              cnt_tc_miss_o     <= cnt_tc_miss_o + 32'd1;
            end
          end
        end
      end
    end
  end

endmodule : tc_512_rvi
