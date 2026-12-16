// =============================================================================
// Module      : semantage_spe
// Description : Semantic Provenance Engine (SPE) Top Module.
//               Integrates PPU (68B register lineage), CRCU (8x12b call stack
//               + RET->a0 taint), IFFU (indirect-flow fusion, 192K only), and
//               their dedicated 3-cycle aligned GEHL lookup banks.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_spe
  import semantage_pkg::*;
#(
  parameter semantage_cfg_e CFG = CFG_SEMANTAGE_192,
  localparam semantage_params_t P = get_semantage_params(CFG),
  localparam int unsigned CKPT_W  = $clog2(P.ckpt_depth)
) (
  input  logic               clk,
  input  logic               rst_n,

  // Decode-stage instruction stream (zero backend value bypass)
  input  decode_info_t       dec_i,

  // S0 Branch prediction lookup
  input  pred_req_t          s0_req_i,
  input  logic [27:0]        s0_dir_ghist_i,

  // Speculative checkpoint & 1-cycle recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,

  // Backend commit update
  input  update_req_t        upd_i,

  // S0 Captured SPE feature snapshot (stored in FTQ for commit update)
  output logic [63:0]        s0_semantic_feat_o,
  output logic [63:0]        s0_ras_hist_o,
  output logic [55:0]        s0_flow_hist_o,

  // S2 Fused signed SPE contribution to final adder tree
  output logic               s2_valid_o,
  output logic signed [11:0] s2_spe_sum_o
);

  // ---------------------------------------------------------------------------
  // Internal Wires: CRCU -> PPU RET-to-a0 Taint Injection
  // ---------------------------------------------------------------------------
  logic       ret_taint_valid;
  logic [8:0] ret_taint_fp;

  logic [63:0] s0_semantic_feat;
  logic [63:0] s0_ras_hist;
  logic [55:0] s0_flow_hist;

  // ---------------------------------------------------------------------------
  // 1. Producer Provenance Unit (PPU) — 68 Bytes
  // ---------------------------------------------------------------------------
  semantage_ppu #(
    .CKPT_DEPTH (P.ckpt_depth)
  ) u_ppu (
    .clk               (clk),
    .rst_n             (rst_n),
    .dec_i             (dec_i),
    .ret_taint_valid_i (ret_taint_valid),
    .ret_taint_fp_i    (ret_taint_fp),
    .br_rs1_i          (s0_req_i.rs1),
    .br_rs2_i          (s0_req_i.rs2),
    .br_rs2_is_zero_i  (s0_req_i.rs2_is_zero),
    .ghist_low16_i     (s0_dir_ghist_i[15:0]),
    .ckpt_alloc_i      (ckpt_alloc_i),
    .ckpt_alloc_id_i   (ckpt_alloc_id_i),
    .ckpt_recover_i    (ckpt_recover_i),
    .ckpt_recover_id_i (ckpt_recover_id_i),
    .semantic_feat_o   (s0_semantic_feat)
  );

  // ---------------------------------------------------------------------------
  // 2. Call-Return Context Unit (CRCU) — 8x12b Stack + 28b Call History
  // ---------------------------------------------------------------------------
  semantage_crcu #(
    .CKPT_DEPTH (P.ckpt_depth)
  ) u_crcu (
    .clk               (clk),
    .rst_n             (rst_n),
    .dec_valid_i       (dec_i.valid),
    .is_call_i         (dec_i.is_call),
    .is_ret_i          (dec_i.is_ret),
    .br_pc_i           (dec_i.pc),
    .ret_pc_i          (dec_i.ret_pc),
    .ckpt_alloc_i      (ckpt_alloc_i),
    .ckpt_alloc_id_i   (ckpt_alloc_id_i),
    .ckpt_recover_i    (ckpt_recover_i),
    .ckpt_recover_id_i (ckpt_recover_id_i),
    .ret_taint_valid_o (ret_taint_valid),
    .ret_taint_fp_o    (ret_taint_fp),
    .ras_hist_o        (s0_ras_hist)
  );

  // ---------------------------------------------------------------------------
  // 3. Indirect-Flow Fusion Unit (IFFU) — Active in SEMANTAGE-192 Only
  // ---------------------------------------------------------------------------
  semantage_iffu #(
    .ENABLE_IFFU (P.enable_iffu),
    .CKPT_DEPTH  (P.ckpt_depth)
  ) u_iffu (
    .clk               (clk),
    .rst_n             (rst_n),
    .ind_br_valid_i    (dec_i.valid && dec_i.is_ind_br),
    .ind_tgt_pc_i      (dec_i.ind_tgt_pc),
    .dir_ghist_i       (s0_dir_ghist_i),
    .ckpt_alloc_i      (ckpt_alloc_i),
    .ckpt_alloc_id_i   (ckpt_alloc_id_i),
    .ckpt_recover_i    (ckpt_recover_i),
    .ckpt_recover_id_i (ckpt_recover_id_i),
    .flow_hist_o       (s0_flow_hist)
  );

  assign s0_semantic_feat_o = s0_semantic_feat;
  assign s0_ras_hist_o      = s0_ras_hist;
  assign s0_flow_hist_o     = s0_flow_hist;

  // ---------------------------------------------------------------------------
  // 4. Dedicated SPE GEHL Banks (3-Cycle Aligned with TAGE Core)
  // ---------------------------------------------------------------------------
  logic               s2_ppu_valid, s2_crcu_valid, s2_iffu_valid;
  logic signed [10:0] s2_ppu_sum,   s2_crcu_sum,   s2_iffu_sum;

  // PPU Semantic Dataflow GEHL Bank (History lengths {60, 32, 16})
  semantage_gehl_bank #(
    .NUM_TABLES  (3),
    .LOG_ENTRIES (P.log_pnb),
    .PERC_WIDTH  (P.perc_width),
    .HIST_LEN_0  (60),
    .HIST_LEN_1  (32),
    .HIST_LEN_2  (16)
  ) u_ppu_gehl (
    .clk         (clk),
    .rst_n       (rst_n),
    .s0_valid_i  (s0_req_i.valid),
    .s0_pc_i     (s0_req_i.pc),
    .s0_hist_i   (s0_semantic_feat),
    .upd_valid_i (upd_i.valid),
    .upd_pc_i    (upd_i.pc),
    .upd_hist_i  (upd_i.semantic_feat),
    .upd_taken_i (upd_i.taken),
    .s2_valid_o  (s2_ppu_valid),
    .s2_sum_o    (s2_ppu_sum)
  );

  // CRCU Call-Return Context GEHL Bank (History lengths {48, 24, 12})
  semantage_gehl_bank #(
    .NUM_TABLES  (3),
    .LOG_ENTRIES (P.log_rnb),
    .PERC_WIDTH  (P.perc_width),
    .HIST_LEN_0  (48),
    .HIST_LEN_1  (24),
    .HIST_LEN_2  (12)
  ) u_crcu_gehl (
    .clk         (clk),
    .rst_n       (rst_n),
    .s0_valid_i  (s0_req_i.valid),
    .s0_pc_i     (s0_req_i.pc),
    .s0_hist_i   (s0_ras_hist),
    .upd_valid_i (upd_i.valid),
    .upd_pc_i    (upd_i.pc),
    .upd_hist_i  (upd_i.ras_hist),
    .upd_taken_i (upd_i.taken),
    .s2_valid_o  (s2_crcu_valid),
    .s2_sum_o    (s2_crcu_sum)
  );

  // IFFU Indirect-Flow Fusion GEHL Bank (History lengths {56, 28, 12}, 192K only)
  generate
    if (P.enable_iffu) begin : gen_iffu_gehl
      semantage_gehl_bank #(
        .NUM_TABLES  (3),
        .LOG_ENTRIES (P.log_fnb),
        .PERC_WIDTH  (P.perc_width),
        .HIST_LEN_0  (56),
        .HIST_LEN_1  (28),
        .HIST_LEN_2  (12)
      ) u_iffu_gehl (
        .clk         (clk),
        .rst_n       (rst_n),
        .s0_valid_i  (s0_req_i.valid),
        .s0_pc_i     (s0_req_i.pc),
        .s0_hist_i   ({8'd0, s0_flow_hist}),
        .upd_valid_i (upd_i.valid),
        .upd_pc_i    (upd_i.pc),
        .upd_hist_i  ({8'd0, upd_i.flow_hist}),
        .upd_taken_i (upd_i.taken),
        .s2_valid_o  (s2_iffu_valid),
        .s2_sum_o    (s2_iffu_sum)
      );
    end else begin : gen_no_iffu_gehl
      assign s2_iffu_valid = s2_ppu_valid;
      assign s2_iffu_sum   = 11'sd0;
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // S2 Balanced SPE Adder Tree
  // ---------------------------------------------------------------------------
  assign s2_valid_o   = s2_ppu_valid;
  assign s2_spe_sum_o = 12'(s2_ppu_sum) + 12'(s2_crcu_sum) + 12'(s2_iffu_sum);

endmodule : semantage_spe
