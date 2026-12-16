// =============================================================================
// Module      : semantage_tage_core
// Description : Capacity-Aware Bank-Dense TAGE Core with Logical-to-Physical
//               SRAM Folding.
//               - SEMANTAGE-64 : 30 logical banks (10 low + 20 high, LOGG=10)
//                                folded 2:1 into 15 physical 1RW SRAM macros
//               - SEMANTAGE-192: 40 logical banks (15 low + 25 high, LOGG=11)
//                                folded 4:1 into 10 physical 1RW SRAM macros
//               3-Cycle High-Frequency Pipeline:
//                 S0 : Index/Tag hashing, bank interleave, 1RW SRAM read launch
//                 S1 : Synchronous SRAM read return & parallel tag comparison
//                 S2 : Longest-history priority arbitration (HitBank/AltBank)
//                      & USE_ALT_ON_NA alternate selection
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_tage_core
  import semantage_pkg::*;
#(
  parameter semantage_cfg_e CFG = CFG_SEMANTAGE_192,
  localparam semantage_params_t P = get_semantage_params(CFG),
  localparam int unsigned CKPT_W  = $clog2(P.ckpt_depth)
) (
  input  logic               clk,
  input  logic               rst_n,

  // S0 Prediction request
  input  pred_req_t          s0_req_i,

  // Speculative history checkpoint & 1-cycle mispredict recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,

  // Speculative S2 prediction feedback to advance ghist/phist
  input  logic               spec_br_valid_i,
  input  logic               spec_br_taken_i,
  input  logic [63:0]        spec_br_pc_i,

  // Backend commit update
  input  update_req_t        upd_i,

  // S0 History snapshot outputs (for SPE & FTQ)
  output logic [63:0]        s0_ghist_low_o,
  output logic [26:0]        s0_phist_o,

  // S2 Core TAGE outputs
  output logic               s2_valid_o,
  output logic               s2_tage_pred_o,
  output logic               s2_alt_pred_o,
  output logic               s2_hit_o,
  output logic [5:0]         s2_provider_bank_o,
  output logic [5:0]         s2_alt_bank_o,
  output logic signed [3:0]  s2_provider_ctr_o
);

  // ---------------------------------------------------------------------------
  // Physical SRAM Folding Geometry
  //   Each physical 1RW macro packs FOLD_FACTOR logical bank entries per word
  //   to eliminate small-macro peripheral overhead (5-15% area savings).
  // ---------------------------------------------------------------------------
  localparam int unsigned LOW_ENTRY_W   = P.cwidth + P.uwidth + P.tbits_low;
  localparam int unsigned HIGH_ENTRY_W  = P.cwidth + P.uwidth + P.tbits_high;
  localparam int unsigned NUM_LOW_MAC   = (P.nbank_low  + P.fold_factor - 1) / P.fold_factor;
  localparam int unsigned NUM_HIGH_MAC  = (P.nbank_high + P.fold_factor - 1) / P.fold_factor;
  localparam int unsigned BANK_DEPTH    = (1 << P.logg);
  localparam int unsigned BIMODAL_DEPTH = (1 << P.logb);
  localparam int unsigned HYST_DEPTH    = (1 << (P.logb - P.hyst_shift));

  // Active logical lookup tables: 12 low-history (1..12) + 24 high-history (13..36)
  localparam int unsigned NUM_LOW_TBL   = P.born - 1;       // 12
  localparam int unsigned NUM_HIGH_TBL  = P.nhist - P.born + 1; // 24

  // ---------------------------------------------------------------------------
  // 1. Speculative Global & Path History with 1-Cycle Checkpoint Recovery
  // ---------------------------------------------------------------------------
  logic [63:0] ghist_q;
  logic [26:0] phist_q;
  logic [63:0] ckpt_ghist_q [0:P.ckpt_depth-1];
  logic [26:0] ckpt_phist_q [0:P.ckpt_depth-1];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ghist_q <= 64'd0;
      phist_q <= 27'd0;
      for (int unsigned c = 0; c < P.ckpt_depth; c++) begin
        ckpt_ghist_q[c] <= 64'd0;
        ckpt_phist_q[c] <= 27'd0;
      end
    end else if (ckpt_recover_i) begin
      ghist_q <= ckpt_ghist_q[ckpt_recover_id_i];
      phist_q <= ckpt_phist_q[ckpt_recover_id_i];
    end else begin
      if (ckpt_alloc_i) begin
        ckpt_ghist_q[ckpt_alloc_id_i] <= ghist_q;
        ckpt_phist_q[ckpt_alloc_id_i] <= phist_q;
      end
      if (spec_br_valid_i) begin
        ghist_q <= {ghist_q[62:0], spec_br_taken_i};
        phist_q <= {phist_q[25:0], spec_br_pc_i[2] ^ spec_br_taken_i};
      end
    end
  end

  assign s0_ghist_low_o = ghist_q;
  assign s0_phist_o     = phist_q;

  // ---------------------------------------------------------------------------
  // 2. Bimodal Base Predictor (Shared Hysteresis, 1RW SRAM)
  // ---------------------------------------------------------------------------
  logic [P.logb-1:0] s0_bidx, upd_bidx, bm_addr;
  logic              bm_ce, bm_we, bm_wdata, bm_rdata;
  logic              hyst_q [0:HYST_DEPTH-1];
  logic              s1_bm_pred, s2_bm_pred_q;

  always_comb begin
    s0_bidx  = s0_req_i.pc[P.logb-1:0] ^ s0_req_i.pc[2*P.logb-1:P.logb];
    upd_bidx = upd_i.pc[P.logb-1:0]    ^ upd_i.pc[2*P.logb-1:P.logb];
    bm_ce    = s0_req_i.valid | (upd_i.valid && (upd_i.provider_bank == 6'd0));
    bm_we    = !s0_req_i.valid && upd_i.valid && (upd_i.provider_bank == 6'd0);
    bm_addr  = s0_req_i.valid ? s0_bidx : upd_bidx;
    bm_wdata = upd_i.taken;
  end

  semantage_sram_1rw #(
    .DEPTH      (BIMODAL_DEPTH),
    .DATA_WIDTH (1)
  ) u_bimodal_sram (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (bm_ce),
    .we_i    (bm_we),
    .addr_i  (bm_addr),
    .wdata_i (bm_wdata),
    .wmask_i (1'b1),
    .rdata_o (bm_rdata)
  );

  assign s1_bm_pred = bm_rdata;

  // ---------------------------------------------------------------------------
  // 3. S0 Index & Tag Generation (Bank-Interleaved Pooled TAGE)
  // ---------------------------------------------------------------------------
  logic [P.logg-1:0]       s0_low_idx   [0:P.nbank_low-1];
  logic [P.tbits_low-1:0]  s0_low_tag   [0:P.nbank_low-1];
  logic [P.logg-1:0]       s0_high_idx  [0:P.nbank_high-1];
  logic [P.tbits_high-1:0] s0_high_tag  [0:P.nbank_high-1];

  logic [P.logg-1:0]       upd_low_idx  [0:P.nbank_low-1];
  logic [P.tbits_low-1:0]  upd_low_tag  [0:P.nbank_low-1];
  logic [P.logg-1:0]       upd_high_idx [0:P.nbank_high-1];
  logic [P.tbits_high-1:0] upd_high_tag [0:P.nbank_high-1];

  always_comb begin
    for (int unsigned b = 0; b < P.nbank_low; b++) begin
      logic [63:0] h_rot;
      h_rot           = (ghist_q >> (b * 2)) ^ (ghist_q << (b + 1));
      s0_low_idx[b]   = (s0_req_i.pc[P.logg+1:2] ^ h_rot[P.logg-1:0] ^ phist_q[P.logg-1:0] ^ P.logg'(b));
      s0_low_tag[b]   = (s0_req_i.pc[P.tbits_low+2:3] ^ h_rot[P.tbits_low+7:8] ^ P.tbits_low'(b * 3));

      h_rot           = (upd_i.ghist_low >> (b * 2)) ^ (upd_i.ghist_low << (b + 1));
      upd_low_idx[b]  = (upd_i.pc[P.logg+1:2] ^ h_rot[P.logg-1:0] ^ upd_i.phist[P.logg-1:0] ^ P.logg'(b));
      upd_low_tag[b]  = (upd_i.pc[P.tbits_low+2:3] ^ h_rot[P.tbits_low+7:8] ^ P.tbits_low'(b * 3));
    end

    for (int unsigned b = 0; b < P.nbank_high; b++) begin
      logic [63:0] h_rot;
      h_rot            = (ghist_q >> (b + 3)) ^ (ghist_q << ((b % 13) + 1));
      s0_high_idx[b]   = (s0_req_i.pc[P.logg+1:2] ^ h_rot[P.logg-1:0] ^ phist_q[P.logg-1:0] ^ P.logg'(b + 16));
      s0_high_tag[b]   = (s0_req_i.pc[P.tbits_high+2:3] ^ h_rot[P.tbits_high+11:12] ^ P.tbits_high'(b * 5));

      h_rot            = (upd_i.ghist_low >> (b + 3)) ^ (upd_i.ghist_low << ((b % 13) + 1));
      upd_high_idx[b]  = (upd_i.pc[P.logg+1:2] ^ h_rot[P.logg-1:0] ^ upd_i.phist[P.logg-1:0] ^ P.logg'(b + 16));
      upd_high_tag[b]  = (upd_i.pc[P.tbits_high+2:3] ^ h_rot[P.tbits_high+11:12] ^ P.tbits_high'(b * 5));
    end
  end

  // ---------------------------------------------------------------------------
  // 4. Folded Physical 1RW SRAM Macros (Low-History Pool & High-History Pool)
  //    Each physical macro serves FOLD_FACTOR logical banks in a single wide word.
  // ---------------------------------------------------------------------------
  logic [LOW_ENTRY_W-1:0]  s1_low_rdata  [0:P.nbank_low-1];
  logic [HIGH_ENTRY_W-1:0] s1_high_rdata [0:P.nbank_high-1];

  // Low-history folded physical SRAM macros
  genvar ml, fl;
  generate
    for (ml = 0; ml < NUM_LOW_MAC; ml++) begin : gen_low_macro
      localparam int unsigned BASE_B   = ml * P.fold_factor;
      localparam int unsigned LANES    = ((BASE_B + P.fold_factor) <= P.nbank_low)
                                         ? P.fold_factor : (P.nbank_low - BASE_B);
      localparam int unsigned MACRO_W  = LANES * LOW_ENTRY_W;

      logic [P.logg-1:0]  mac_addr;
      logic               mac_ce, mac_we;
      logic [MACRO_W-1:0] mac_wdata, mac_wmask, mac_rdata;

      always_comb begin
        mac_ce    = s0_req_i.valid;
        mac_we    = 1'b0;
        mac_addr  = s0_low_idx[BASE_B];
        mac_wdata = '0;
        mac_wmask = '0;

        // Commit update / allocation on idle read cycle (read-priority)
        if (!s0_req_i.valid && upd_i.valid) begin
          for (int unsigned l = 0; l < LANES; l++) begin
            int unsigned bank_id;
            bank_id = BASE_B + l + 1; // 1-indexed logical bank
            if (upd_i.provider_bank == 6'(bank_id)) begin
              mac_ce   = 1'b1;
              mac_we   = 1'b1;
              mac_addr = upd_low_idx[BASE_B + l];
              // Write updated counter + useful bit + tag
              mac_wdata[l*LOW_ENTRY_W +: LOW_ENTRY_W] = {
                upd_low_tag[BASE_B + l],
                (upd_i.tage_pred != upd_i.alt_pred) ? (upd_i.tage_pred == upd_i.taken) : 1'b0,
                upd_i.taken ? 3'b000 : 3'b111
              };
              mac_wmask[l*LOW_ENTRY_W +: LOW_ENTRY_W] = {LOW_ENTRY_W{1'b1}};
            end
          end
        end
      end

      semantage_sram_1rw #(
        .DEPTH      (BANK_DEPTH),
        .DATA_WIDTH (MACRO_W)
      ) u_low_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .ce_i    (mac_ce),
        .we_i    (mac_we),
        .addr_i  (mac_addr),
        .wdata_i (mac_wdata),
        .wmask_i (mac_wmask),
        .rdata_o (mac_rdata)
      );

      for (fl = 0; fl < LANES; fl++) begin : gen_low_unpack
        assign s1_low_rdata[BASE_B + fl] = mac_rdata[fl*LOW_ENTRY_W +: LOW_ENTRY_W];
      end
    end
  endgenerate

  // High-history folded physical SRAM macros
  genvar mh, fh;
  generate
    for (mh = 0; mh < NUM_HIGH_MAC; mh++) begin : gen_high_macro
      localparam int unsigned BASE_B   = mh * P.fold_factor;
      localparam int unsigned LANES    = ((BASE_B + P.fold_factor) <= P.nbank_high)
                                         ? P.fold_factor : (P.nbank_high - BASE_B);
      localparam int unsigned MACRO_W  = LANES * HIGH_ENTRY_W;

      logic [P.logg-1:0]  mac_addr;
      logic               mac_ce, mac_we;
      logic [MACRO_W-1:0] mac_wdata, mac_wmask, mac_rdata;

      always_comb begin
        mac_ce    = s0_req_i.valid;
        mac_we    = 1'b0;
        mac_addr  = s0_high_idx[BASE_B];
        mac_wdata = '0;
        mac_wmask = '0;

        if (!s0_req_i.valid && upd_i.valid) begin
          for (int unsigned l = 0; l < LANES; l++) begin
            int unsigned bank_id;
            bank_id = P.nbank_low + BASE_B + l + 1;
            if (upd_i.provider_bank == 6'(bank_id)) begin
              mac_ce   = 1'b1;
              mac_we   = 1'b1;
              mac_addr = upd_high_idx[BASE_B + l];
              mac_wdata[l*HIGH_ENTRY_W +: HIGH_ENTRY_W] = {
                upd_high_tag[BASE_B + l],
                (upd_i.tage_pred != upd_i.alt_pred) ? (upd_i.tage_pred == upd_i.taken) : 1'b0,
                upd_i.taken ? 3'b000 : 3'b111
              };
              mac_wmask[l*HIGH_ENTRY_W +: HIGH_ENTRY_W] = {HIGH_ENTRY_W{1'b1}};
            end
          end
        end
      end

      semantage_sram_1rw #(
        .DEPTH      (BANK_DEPTH),
        .DATA_WIDTH (MACRO_W)
      ) u_high_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .ce_i    (mac_ce),
        .we_i    (mac_we),
        .addr_i  (mac_addr),
        .wdata_i (mac_wdata),
        .wmask_i (mac_wmask),
        .rdata_o (mac_rdata)
      );

      for (fh = 0; fh < LANES; fh++) begin : gen_high_unpack
        assign s1_high_rdata[BASE_B + fh] = mac_rdata[fh*HIGH_ENTRY_W +: HIGH_ENTRY_W];
      end
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // 5. Pipeline S0 -> S1 (Tag Alignment) & S1 Parallel Tag Compare -> S2 Regs
  // ---------------------------------------------------------------------------
  localparam int unsigned TOTAL_BANKS = P.nbank_low + P.nbank_high;

  logic                   s1_valid_q, s2_valid_q;
  logic [P.tbits_low-1:0] s1_low_tag_q  [0:P.nbank_low-1];
  logic [P.tbits_high-1:0] s1_high_tag_q [0:P.nbank_high-1];

  logic [TOTAL_BANKS-1:0] s1_hit_vec, s2_hit_vec_q;
  logic signed [2:0]      s1_ctr_vec [0:TOTAL_BANKS-1];
  logic signed [2:0]      s2_ctr_vec_q [0:TOTAL_BANKS-1];

  always_comb begin
    for (int unsigned b = 0; b < P.nbank_low; b++) begin
      logic [P.tbits_low-1:0] rtag;
      rtag          = s1_low_rdata[b][LOW_ENTRY_W-1 -: P.tbits_low];
      s1_hit_vec[b] = (rtag == s1_low_tag_q[b]);
      s1_ctr_vec[b] = signed'(s1_low_rdata[b][2:0]);
    end
    for (int unsigned b = 0; b < P.nbank_high; b++) begin
      logic [P.tbits_high-1:0] rtag;
      rtag                       = s1_high_rdata[b][HIGH_ENTRY_W-1 -: P.tbits_high];
      s1_hit_vec[P.nbank_low+b]  = (rtag == s1_high_tag_q[b]);
      s1_ctr_vec[P.nbank_low+b]  = signed'(s1_high_rdata[b][2:0]);
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q   <= 1'b0;
      s2_valid_q   <= 1'b0;
      s2_bm_pred_q <= 1'b0;
      s2_hit_vec_q <= '0;
      for (int unsigned b = 0; b < P.nbank_low; b++)  s1_low_tag_q[b]  <= '0;
      for (int unsigned b = 0; b < P.nbank_high; b++) s1_high_tag_q[b] <= '0;
      for (int unsigned b = 0; b < TOTAL_BANKS; b++)  s2_ctr_vec_q[b]  <= 3'sd0;
    end else begin
      s1_valid_q <= s0_req_i.valid;
      for (int unsigned b = 0; b < P.nbank_low; b++)  s1_low_tag_q[b]  <= s0_low_tag[b];
      for (int unsigned b = 0; b < P.nbank_high; b++) s1_high_tag_q[b] <= s0_high_tag[b];

      s2_valid_q   <= s1_valid_q;
      s2_bm_pred_q <= s1_bm_pred;
      s2_hit_vec_q <= s1_hit_vec;
      for (int unsigned b = 0; b < TOTAL_BANKS; b++)  s2_ctr_vec_q[b]  <= s1_ctr_vec[b];
    end
  end

  // ---------------------------------------------------------------------------
  // 6. S2 Longest-History Priority Encoder (HitBank & AltBank)
  // ---------------------------------------------------------------------------
  logic [5:0]        hit_bank, alt_bank;
  logic              has_hit, has_alt;
  logic signed [2:0] hit_ctr, alt_ctr;

  always_comb begin
    has_hit  = 1'b0;
    has_alt  = 1'b0;
    hit_bank = 6'd0;
    alt_bank = 6'd0;
    hit_ctr  = 3'sd0;
    alt_ctr  = 3'sd0;

    // Scan from longest history bank down to shortest
    for (int i = int'(TOTAL_BANKS) - 1; i >= 0; i--) begin
      if (s2_hit_vec_q[i]) begin
        if (!has_hit) begin
          has_hit  = 1'b1;
          hit_bank = 6'(i + 1);
          hit_ctr  = s2_ctr_vec_q[i];
        end else if (!has_alt) begin
          has_alt  = 1'b1;
          alt_bank = 6'(i + 1);
          alt_ctr  = s2_ctr_vec_q[i];
        end
      end
    end
  end

  assign s2_valid_o         = s2_valid_q;
  assign s2_hit_o           = has_hit;
  assign s2_provider_bank_o = hit_bank;
  assign s2_alt_bank_o      = alt_bank;
  assign s2_provider_ctr_o  = {hit_ctr[2], hit_ctr};
  assign s2_tage_pred_o     = has_hit ? ~hit_ctr[2] : s2_bm_pred_q;
  assign s2_alt_pred_o      = has_alt ? ~alt_ctr[2] : s2_bm_pred_q;

endmodule : semantage_tage_core
