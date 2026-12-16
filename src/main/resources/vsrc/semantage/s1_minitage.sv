// =============================================================================
// Module      : s1_minitage
// Description : 3.500 KiB Single-Cycle S1 Mini-TAGE Direction Predictor for
//               MTP-3T-TC-3G+ (Pure 32-bit RVI Granularity, 6-Slot / 32I Block)
//
// Architecture & Storage Audit:
//   - Bank 1 (T1): 512 entries x 28 bits (9b tag + 6x3b ctr + 1b u), L=10b GHR
//   - Bank 2 (T2): 512 entries x 28 bits (9b tag + 6x3b ctr + 1b u), L=28b GHR
//   - Total SRAM : 2 x 512 x 28 = 28,672 bits = 3.500 KiB (exact)
//   - Base Table : Reuses uFTB-512 6-slot dom_mask_i (zero extra base SRAM)
//   - Alignment  : Pure 32-bit RVI (pc_w = pc[63:2], zero is_rvc bits)
//
// 3.0 GHz Pipeline Timing (333 ps period):
//   - S0: Folded XOR index/tag generation (~55 ps) -> 1R1W SRAM read setup
//   - S1: Parallel with uFTB-512 -> 9-bit tag compare (~35 ps) + 3:1 dir mux (~25 ps)
//   - S2: s1_mtage_hit_o forwarded so MainFTB-8K preserves S1 Mini-TAGE direction
//   - Update: Single-cycle 1W port using S1-captured mtage_meta_t (0 extra read ports)
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module s1_minitage
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned U_DECAY_LOG2   = 10,  // Periodic u-bit reset every 1024 updates
  parameter bit          S1_FWD_ON_COLL = 1'b1 // Set 0 in top-level to save ~20ps at 3.0GHz
) (
  input  logic                       clk,
  input  logic                       rst_n,

  // ---------------------------------------------------------------------------
  // S0 Lookup Request (Pure 32-bit RVI Word-Aligned PC[63:2])
  // ---------------------------------------------------------------------------
  input  logic                       s0_valid_i,
  input  logic                       s0_stall_i,     // Hold S1 outputs on frontend stall
  input  logic [RVI_WORD_PC_W-1:0]   s0_pc_w_i,      // PC[63:2]
  input  logic [MTAGE_GHR_T2_L-1:0]  s0_ghr_i,       // Latest 28b speculative GHR

  // ---------------------------------------------------------------------------
  // S1 Parallel Base Input (from uFTB-512 in S1) & Final Prediction Output
  // ---------------------------------------------------------------------------
  input  logic [BLK_MAX_SLOTS-1:0]   s1_uftb_dir_i,  // uFTB-512 6-slot base direction
  output logic                       s1_valid_o,
  output logic [BLK_MAX_SLOTS-1:0]   s1_pred_dir_o,  // Final 6-slot predicted direction
  output logic                       s1_mtage_hit_o, // 1 = T1 or T2 hit (preserve in S2)
  output mtage_prov_e                s1_provider_o,
  output mtage_meta_t                s1_meta_o,      // Carried to S3/Commit for 1W update

  // ---------------------------------------------------------------------------
  // S3 Override / Backend Commit Training Port (1 Block/Cycle, Pure 1W)
  // ---------------------------------------------------------------------------
  input  logic                       upd_valid_i,
  input  logic [BLK_MAX_SLOTS-1:0]   upd_slot_mask_i, // Valid cond branch slots in block
  input  logic [BLK_MAX_SLOTS-1:0]   upd_actual_dir_i,// Ground-truth taken vector
  input  logic                       upd_misp_i,      // 1 = S1 direction mismatched truth
  input  mtage_meta_t                upd_meta_i
);

  // ---------------------------------------------------------------------------
  // S0 Index & Tag Generation (Pure 32-bit RVI, pc >> 2)
  // ---------------------------------------------------------------------------
  logic [MTAGE_IDX_W-1:0] s0_idx_t1, s0_idx_t2;
  logic [MTAGE_TAG_W-1:0] s0_tag_t1, s0_tag_t2;
  logic                   s0_sram_re;

  always_comb begin
    s0_idx_t1  = mtage_calc_idx_t1(s0_pc_w_i, s0_ghr_i);
    s0_tag_t1  = mtage_calc_tag_t1(s0_pc_w_i, s0_ghr_i);
    s0_idx_t2  = mtage_calc_idx_t2(s0_pc_w_i, s0_ghr_i);
    s0_tag_t2  = mtage_calc_tag_t2(s0_pc_w_i, s0_ghr_i);
    s0_sram_re = s0_valid_i && !s0_stall_i;
  end

  // S0 -> S1 Pipeline Registers
  logic                   s1_valid_q;
  logic [MTAGE_IDX_W-1:0] s1_idx_t1_q, s1_idx_t2_q;
  logic [MTAGE_TAG_W-1:0] s1_tag_t1_q, s1_tag_t2_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q  <= 1'b0;
      s1_idx_t1_q <= '0;
      s1_idx_t2_q <= '0;
      s1_tag_t1_q <= '0;
      s1_tag_t2_q <= '0;
    end else if (!s0_stall_i) begin
      s1_valid_q  <= s0_valid_i;
      s1_idx_t1_q <= s0_idx_t1;
      s1_idx_t2_q <= s0_idx_t2;
      s1_tag_t1_q <= s0_tag_t1;
      s1_tag_t2_q <= s0_tag_t2;
    end
  end

  // ---------------------------------------------------------------------------
  // 2 x 512 x 28-bit 1R1W SRAM / High-Speed RF Banks (Exact 28,672b = 3.500 KiB)
  // ---------------------------------------------------------------------------
  logic [MTAGE_ENTRY_W-1:0] s1_rdata_t1_raw, s1_rdata_t2_raw;
  logic                     t1_we, t2_we;
  logic [MTAGE_IDX_W-1:0]   t1_waddr, t2_waddr;
  logic [MTAGE_ENTRY_W-1:0] t1_wdata, t2_wdata;
  logic [MTAGE_ENTRY_W-1:0] t1_wmask, t2_wmask;

  semantage_sram_1r1w #(
    .DEPTH       (MTAGE_ENTRIES),
    .DATA_WIDTH  (MTAGE_ENTRY_W),
    .FWD_ON_COLL (S1_FWD_ON_COLL)
  ) u_sram_t1 (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s0_sram_re),
    .raddr_i (s0_idx_t1),
    .rdata_o (s1_rdata_t1_raw),
    .we_i    (t1_we),
    .waddr_i (t1_waddr),
    .wdata_i (t1_wdata),
    .wmask_i (t1_wmask)
  );

  semantage_sram_1r1w #(
    .DEPTH       (MTAGE_ENTRIES),
    .DATA_WIDTH  (MTAGE_ENTRY_W),
    .FWD_ON_COLL (S1_FWD_ON_COLL)
  ) u_sram_t2 (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s0_sram_re),
    .raddr_i (s0_idx_t2),
    .rdata_o (s1_rdata_t2_raw),
    .we_i    (t2_we),
    .waddr_i (t2_waddr),
    .wdata_i (t2_wdata),
    .wmask_i (t2_wmask)
  );

  // ---------------------------------------------------------------------------
  // S1 Tag Comparison & 3:1 Provider Selection (T2 > T1 > uFTB Base)
  // ---------------------------------------------------------------------------
  mtage_entry_t             s1_entry_t1, s1_entry_t2;
  logic                     s1_hit_t1, s1_hit_t2;
  logic [BLK_MAX_SLOTS-1:0] s1_dir_t1, s1_dir_t2;

  always_comb begin
    s1_entry_t1 = mtage_entry_t'(s1_rdata_t1_raw);
    s1_entry_t2 = mtage_entry_t'(s1_rdata_t2_raw);

    // Non-zero tag check prevents cold-reset false hits before first allocation
    s1_hit_t1 = s1_valid_q && (s1_entry_t1.tag == s1_tag_t1_q) && (s1_entry_t1.tag != '0);
    s1_hit_t2 = s1_valid_q && (s1_entry_t2.tag == s1_tag_t2_q) && (s1_entry_t2.tag != '0);

    for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
      s1_dir_t1[s] = s1_entry_t1.ctr[s][MTAGE_CTR_W-1]; // MSB: >= 4 is Taken
      s1_dir_t2[s] = s1_entry_t2.ctr[s][MTAGE_CTR_W-1];
    end

    if (s1_hit_t2) begin
      s1_provider_o  = MTAGE_PROV_T2;
      s1_pred_dir_o  = s1_dir_t2;
      s1_mtage_hit_o = 1'b1;
    end else if (s1_hit_t1) begin
      s1_provider_o  = MTAGE_PROV_T1;
      s1_pred_dir_o  = s1_dir_t1;
      s1_mtage_hit_o = 1'b1;
    end else begin
      s1_provider_o  = MTAGE_PROV_BASE;
      s1_pred_dir_o  = s1_uftb_dir_i;
      s1_mtage_hit_o = 1'b0;
    end

    s1_valid_o          = s1_valid_q;
    s1_meta_o.idx_t1    = s1_idx_t1_q;
    s1_meta_o.idx_t2    = s1_idx_t2_q;
    s1_meta_o.tag_t1    = s1_tag_t1_q;
    s1_meta_o.tag_t2    = s1_tag_t2_q;
    s1_meta_o.hit_t1    = s1_hit_t1;
    s1_meta_o.hit_t2    = s1_hit_t2;
    s1_meta_o.prov      = s1_provider_o;
    s1_meta_o.base_dir  = s1_uftb_dir_i;
    s1_meta_o.entry_t1  = s1_entry_t1;
    s1_meta_o.entry_t2  = s1_entry_t2;
  end

  // ---------------------------------------------------------------------------
  // Periodic Useful-Bit Decay Counter (prevents permanent stale-entry lockup)
  // ---------------------------------------------------------------------------
  logic [U_DECAY_LOG2-1:0] u_decay_cnt_q;
  logic                    u_decay_pulse;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      u_decay_cnt_q <= '0;
    end else if (upd_valid_i) begin
      u_decay_cnt_q <= u_decay_cnt_q + {{(U_DECAY_LOG2-1){1'b0}}, 1'b1};
    end
  end

  assign u_decay_pulse = (u_decay_cnt_q == '1);

  // ---------------------------------------------------------------------------
  // Training & Allocation Logic (Pure Single-Cycle 1W Update)
  // ---------------------------------------------------------------------------
  mtage_entry_t             upd_new_t1, upd_new_t2;
  logic [BLK_MAX_SLOTS-1:0] upd_t1_dir, upd_t2_dir, upd_alt_dir;
  logic                     prov_diff_alt;
  logic [MTAGE_TAG_W-1:0]   safe_tag_t1, safe_tag_t2;

  always_comb begin
    t1_we    = 1'b0;
    t2_we    = 1'b0;
    t1_waddr = upd_meta_i.idx_t1;
    t2_waddr = upd_meta_i.idx_t2;
    t1_wmask = {MTAGE_ENTRY_W{1'b1}};
    t2_wmask = {MTAGE_ENTRY_W{1'b1}};

    upd_new_t1 = upd_meta_i.entry_t1;
    upd_new_t2 = upd_meta_i.entry_t2;

    // Avoid writing all-zero tag (reserved for invalid/cold entry)
    safe_tag_t1 = (upd_meta_i.tag_t1 == '0) ? {{(MTAGE_TAG_W-1){1'b0}}, 1'b1} : upd_meta_i.tag_t1;
    safe_tag_t2 = (upd_meta_i.tag_t2 == '0) ? {{(MTAGE_TAG_W-1){1'b0}}, 1'b1} : upd_meta_i.tag_t2;

    for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
      upd_t1_dir[s] = upd_meta_i.entry_t1.ctr[s][MTAGE_CTR_W-1];
      upd_t2_dir[s] = upd_meta_i.entry_t2.ctr[s][MTAGE_CTR_W-1];
    end

    // Alternate prediction: T1 if T2 is provider and T1 hit, else uFTB Base
    upd_alt_dir   = (upd_meta_i.prov == MTAGE_PROV_T2 && upd_meta_i.hit_t1)
                    ? upd_t1_dir : upd_meta_i.base_dir;
    prov_diff_alt = ((upd_meta_i.prov == MTAGE_PROV_T2)
                     ? ((upd_t2_dir ^ upd_alt_dir) & upd_slot_mask_i) != '0
                     : ((upd_t1_dir ^ upd_alt_dir) & upd_slot_mask_i) != '0);

    if (upd_valid_i && (upd_slot_mask_i != '0)) begin
      unique case (upd_meta_i.prov)
        // ---------------------------------------------------------------------
        // Case 1: T2 Provider -> Update T2 counters & u bit
        // ---------------------------------------------------------------------
        MTAGE_PROV_T2: begin
          t2_we = 1'b1;
          for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
            if (upd_slot_mask_i[s]) begin
              upd_new_t2.ctr[s] = sat_ctr3_upd(upd_meta_i.entry_t2.ctr[s], upd_actual_dir_i[s]);
            end
          end
          if (u_decay_pulse) begin
            upd_new_t2.u = 1'b0;
          end else if (prov_diff_alt) begin
            upd_new_t2.u = !upd_misp_i;
          end
        end

        // ---------------------------------------------------------------------
        // Case 2: T1 Provider -> Update T1; on misp, allocate into longer T2
        // ---------------------------------------------------------------------
        MTAGE_PROV_T1: begin
          t1_we = 1'b1;
          for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
            if (upd_slot_mask_i[s]) begin
              upd_new_t1.ctr[s] = sat_ctr3_upd(upd_meta_i.entry_t1.ctr[s], upd_actual_dir_i[s]);
            end
          end
          if (u_decay_pulse) begin
            upd_new_t1.u = 1'b0;
          end else if (prov_diff_alt) begin
            upd_new_t1.u = !upd_misp_i;
          end

          // Allocate in T2 on T1 misprediction
          if (upd_misp_i) begin
            t2_we = 1'b1;
            if (!upd_meta_i.entry_t2.u || u_decay_pulse) begin
              upd_new_t2.tag = safe_tag_t2;
              upd_new_t2.u   = 1'b0;
              for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
                upd_new_t2.ctr[s] = upd_slot_mask_i[s]
                                    ? (upd_actual_dir_i[s] ? 3'd4 : 3'd3)
                                    : 3'd3;
              end
            end else begin
              // Graceful eviction: clear u bit only
              upd_new_t2.u = 1'b0;
              t2_wmask     = {{(MTAGE_ENTRY_W-1){1'b0}}, 1'b1};
            end
          end
        end

        // ---------------------------------------------------------------------
        // Case 3: Base Provider (uFTB) -> Allocate T1 (preferred) or T2 on misp
        // ---------------------------------------------------------------------
        default: begin
          if (upd_misp_i) begin
            if (!upd_meta_i.entry_t1.u || u_decay_pulse) begin
              t1_we          = 1'b1;
              upd_new_t1.tag = safe_tag_t1;
              upd_new_t1.u   = 1'b0;
              for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
                upd_new_t1.ctr[s] = upd_slot_mask_i[s]
                                    ? (upd_actual_dir_i[s] ? 3'd4 : 3'd3)
                                    : 3'd3;
              end
            end else if (!upd_meta_i.entry_t2.u) begin
              t2_we          = 1'b1;
              upd_new_t2.tag = safe_tag_t2;
              upd_new_t2.u   = 1'b0;
              for (int unsigned s = 0; s < BLK_MAX_SLOTS; s++) begin
                upd_new_t2.ctr[s] = upd_slot_mask_i[s]
                                    ? (upd_actual_dir_i[s] ? 3'd4 : 3'd3)
                                    : 3'd3;
              end
            end else begin
              // Both occupied & useful: decay both u bits for next miss
              t1_we        = 1'b1;
              t2_we        = 1'b1;
              upd_new_t1.u = 1'b0;
              upd_new_t2.u = 1'b0;
              t1_wmask     = {{(MTAGE_ENTRY_W-1){1'b0}}, 1'b1};
              t2_wmask     = {{(MTAGE_ENTRY_W-1){1'b0}}, 1'b1};
            end
          end
        end
      endcase
    end

    t1_wdata = upd_new_t1;
    t2_wdata = upd_new_t2;
  end

endmodule : s1_minitage
