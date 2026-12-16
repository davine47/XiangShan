// =============================================================================
// Module      : rvi_s3_pred_core
// Description : Unified Pure 32-bit RVI S3 Prediction Subsystem for MTP-3T-TC-3G+
//               Integrates:
//                 1. Strict 1R1W S3 SEMANTAGE SRAM Bank Model (fed via ASB)
//                 2. Decode-Time SPE (PPU 32x16b + rv_slt_mask + CRCU + IFFU)
//                    fed directly from rvi_predec_fb
//                 3. SemITTAGE-4K (Indirect Jump Target Predictor, pure pc_w)
//                 4. 32-Entry Hardware RAS with Checkpointed TOS Recovery
//                 5. S3 Override Arbiter -> s3_redirect_o + S1 Mini-TAGE training
// Target      : 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module rvi_s3_pred_core
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned RAS_DEPTH     = 32,
  parameter int unsigned ITTAGE_SETS   = 256,
  parameter int unsigned ITTAGE_WAYS   = 4
) (
  input  logic                                clk,
  input  logic                                rst_n,

  // ---------------------------------------------------------------------------
  // Strict 1R1W S3 SRAM Port (Driven by asb_ahead_ctrl)
  // ---------------------------------------------------------------------------
  input  logic                                s3_sram_re_i,
  input  logic [ASB_IDX_W-1:0]                s3_sram_raddr_i,
  input  logic                                s3_sram_is_ahead_i,
  output logic [ASB_PAYLOAD_W-1:0]            s3_sram_rdata_o,

  // ---------------------------------------------------------------------------
  // S1 Pipeline Context & ASB Bypass Input
  // ---------------------------------------------------------------------------
  input  logic                                s1_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]            s1_pc_w_i,
  input  logic [RVI_WORD_PC_W-1:0]            s1_next_pc_w_i,
  input  fe_ckpt_t                            s1_ckpt_i,
  input  logic                                s1_asb_hit_i,
  input  logic [ASB_PAYLOAD_W-1:0]            s1_asb_payload_i,

  // ---------------------------------------------------------------------------
  // SPE Feed from Pure-RVI 16-Lane Predecode (rvi_predec_fb)
  // ---------------------------------------------------------------------------
  input  logic                                spe_valid_i,
  input  logic [BLK_MAX_SLOTS-1:0][4:0]       spe_slot_rs1_i,
  input  logic [BLK_MAX_SLOTS-1:0][4:0]       spe_slot_rs2_i,
  input  logic [BLK_MAX_SLOTS-1:0]            spe_slot_rs2_zero_i,
  input  logic [31:0]                         spe_slt_rd_mask_i,
  input  logic [31:0]                         spe_load_rd_mask_i,
  input  logic                                spe_call_valid_i,
  input  logic                                spe_ret_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]            spe_call_ret_pc_w_i,

  // ---------------------------------------------------------------------------
  // Redirect & RAS Recovery Inputs
  // ---------------------------------------------------------------------------
  input  logic                                be_redirect_i,
  input  logic [4:0]                          be_redir_ras_tos_i,
  input  logic                                predec_redirect_i,

  // ---------------------------------------------------------------------------
  // Backend Commit Training Port (SEMANTAGE + SemITTAGE + Mini-TAGE)
  // ---------------------------------------------------------------------------
  input  logic                                commit_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]            commit_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]            commit_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]            commit_actual_dir_i,
  input  logic                                commit_is_indirect_i,
  input  logic [RVI_WORD_PC_W-1:0]            commit_actual_tgt_w_i,
  input  logic                                commit_misp_i,
  input  fe_ckpt_t                            commit_ckpt_i,

  // ---------------------------------------------------------------------------
  // S3 Override Output -> Top-Level Arbiter
  // ---------------------------------------------------------------------------
  output logic                                s3_redirect_o,
  output logic [RVI_WORD_PC_W-1:0]            s3_redir_pc_w_o,
  output logic [MTAGE_GHR_T2_L-1:0]           s3_redir_ghr_o,
  output logic [4:0]                          ras_tos_o,

  // S1 Mini-TAGE Training Output (driven from Commit)
  output logic                                mtage_upd_valid_o,
  output logic [BLK_MAX_SLOTS-1:0]            mtage_upd_slot_mask_o,
  output logic [BLK_MAX_SLOTS-1:0]            mtage_upd_actual_dir_o,
  output logic                                mtage_upd_misp_o,
  output mtage_meta_t                         mtage_upd_meta_o,

  // Telemetry
  output logic [31:0]                         cnt_s3_override_o,
  output logic [31:0]                         cnt_ittage_hit_o,
  output logic [31:0]                         cnt_ras_pop_o
);

  // ===========================================================================
  // 1. Strict 1R1W S3 SEMANTAGE Directional Bank (2048 x 64b Payload)
  //    Payload packs: [63:48] 16b tag, [47:30] 6x3b TAGE ctrs, [29:0] SPE bias
  // ===========================================================================
  localparam int unsigned S3_DEPTH = (1 << ASB_IDX_W); // 2048

  logic                   s3_we;
  logic [ASB_IDX_W-1:0]   s3_waddr;
  logic [ASB_PAYLOAD_W-1:0] s3_wdata;

  semantage_sram_1r1w #(
    .DEPTH       (S3_DEPTH),
    .DATA_W      (ASB_PAYLOAD_W),
    .FWD_ON_COLL (1'b0)
  ) u_s3_semantage_sram (
    .clk     (clk),
    .rst_n   (rst_n),
    .re_i    (s3_sram_re_i),
    .raddr_i (s3_sram_raddr_i),
    .rdata_o (s3_sram_rdata_o),
    .we_i    (s3_we),
    .waddr_i (s3_waddr),
    .wdata_i (s3_wdata),
    .wmask_i ({ASB_PAYLOAD_W{1'b1}})
  );

  // ===========================================================================
  // 2. Decode-Time Semantic Provenance Engine (SPE: PPU + CRCU + IFFU)
  // ===========================================================================
  logic [31:0] rv_slt_mask_q;
  logic [31:0] rv_load_mask_q;
  logic        a0_ret_taint_q;
  logic [27:0] crcu_call_hist_q;
  logic [15:0] iffu_flow_hash_q;

  // 32-Entry Hardware RAS (Checkpointed TOS)
  logic [RVI_WORD_PC_W-1:0] ras_stack_q [0:RAS_DEPTH-1];
  logic [4:0]               ras_tos_q;
  assign ras_tos_o = ras_tos_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rv_slt_mask_q    <= 32'd0;
      rv_load_mask_q   <= 32'd0;
      a0_ret_taint_q   <= 1'b0;
      crcu_call_hist_q <= 28'd0;
      iffu_flow_hash_q <= 16'd0;
      ras_tos_q        <= 5'd0;
      cnt_ras_pop_o    <= 32'd0;
      for (int i = 0; i < RAS_DEPTH; i++) begin
        ras_stack_q[i] <= '0;
      end
    end else begin
      // Update SPE PPU masks on valid predecode
      if (spe_valid_i) begin
        rv_slt_mask_q  <= (rv_slt_mask_q  | spe_slt_rd_mask_i) & ~32'h0000_0001; // x0 always 0
        rv_load_mask_q <= (rv_load_mask_q | spe_load_rd_mask_i) & ~32'h0000_0001;
        if (spe_ret_valid_i) begin
          a0_ret_taint_q <= 1'b1; // CRCU Return-to-a0 (x10) taint injection
        end else if (spe_slt_rd_mask_i[10] || spe_load_rd_mask_i[10]) begin
          a0_ret_taint_q <= 1'b0;
        end
      end

      // Update IFFU indirect target flow hash on Commit indirect branch
      if (commit_valid_i && commit_is_indirect_i) begin
        iffu_flow_hash_q <= {iffu_flow_hash_q[11:0], 4'b0} ^ commit_actual_tgt_w_i[15:0];
      end

      // RAS & CRCU stack management
      if (be_redirect_i) begin
        ras_tos_q <= be_redir_ras_tos_i;
      end else if (spe_valid_i) begin
        if (spe_call_valid_i) begin
          ras_stack_q[ras_tos_q] <= spe_call_ret_pc_w_i;
          ras_tos_q              <= ras_tos_q + 5'd1;
          crcu_call_hist_q       <= {crcu_call_hist_q[23:0], spe_call_ret_pc_w_i[3:0]};
        end else if (spe_ret_valid_i) begin
          ras_tos_q     <= ras_tos_q - 5'd1;
          cnt_ras_pop_o <= cnt_ras_pop_o + 32'd1;
        end
      end
    end
  end

  // ===========================================================================
  // 3. SemITTAGE-4K Indirect Target Predictor (Pure RVI Word PC)
  // ===========================================================================
  localparam int unsigned IT_IDX_W = $clog2(ITTAGE_SETS); // 8
  localparam int unsigned IT_TAG_W = 12;

  typedef struct packed {
    logic                      valid;
    logic [IT_TAG_W-1:0]       tag;
    logic [RVI_WORD_PC_W-1:0]  tgt_w;
    logic [1:0]                conf;
  } ittage_entry_t;

  ittage_entry_t ittage_mem [0:ITTAGE_SETS-1][0:ITTAGE_WAYS-1];
  logic [1:0]    ittage_repl_q [0:ITTAGE_SETS-1];

  logic [IT_IDX_W-1:0]      it_ridx, it_widx;
  logic [IT_TAG_W-1:0]      it_rtag, it_wtag;
  logic                     it_hit;
  logic [RVI_WORD_PC_W-1:0] it_tgt_w;

  assign it_ridx = s1_pc_w_i[IT_IDX_W-1:0] ^ s1_ckpt_i.ghr_pre[IT_IDX_W-1:0] ^ iffu_flow_hash_q[IT_IDX_W-1:0];
  assign it_rtag = s1_pc_w_i[IT_IDX_W +: IT_TAG_W] ^ crcu_call_hist_q[IT_TAG_W-1:0];

  assign it_widx = commit_pc_w_i[IT_IDX_W-1:0] ^ commit_ckpt_i.ghr_pre[IT_IDX_W-1:0] ^ iffu_flow_hash_q[IT_IDX_W-1:0];
  assign it_wtag = commit_pc_w_i[IT_IDX_W +: IT_TAG_W] ^ crcu_call_hist_q[IT_TAG_W-1:0];

  always_comb begin
    it_hit   = 1'b0;
    it_tgt_w = '0;
    for (int w = 0; w < ITTAGE_WAYS; w++) begin
      if (ittage_mem[it_ridx][w].valid &&
          (ittage_mem[it_ridx][w].tag == it_rtag) &&
          (ittage_mem[it_ridx][w].conf >= 2'd2)) begin
        it_hit   = 1'b1;
        it_tgt_w = ittage_mem[it_ridx][w].tgt_w;
      end
    end
  end

  // ===========================================================================
  // 4. S3 Pipeline Stage (1c on ASB Hit, 2c on Fallback) + Override Generation
  // ===========================================================================
  logic                      s2_valid_q;
  logic [RVI_WORD_PC_W-1:0]  s2_pc_w_q;
  logic [RVI_WORD_PC_W-1:0]  s2_s1_next_w_q;
  fe_ckpt_t                  s2_ckpt_q;
  logic                      s2_asb_hit_q;
  logic [ASB_PAYLOAD_W-1:0]  s2_asb_payload_q;
  logic                      s2_it_hit_q;
  logic [RVI_WORD_PC_W-1:0]  s2_it_tgt_w_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s2_valid_q       <= 1'b0;
      s2_pc_w_q        <= '0;
      s2_s1_next_w_q   <= '0;
      s2_ckpt_q        <= '0;
      s2_asb_hit_q     <= 1'b0;
      s2_asb_payload_q <= '0;
      s2_it_hit_q      <= 1'b0;
      s2_it_tgt_w_q    <= '0;
    end else if (be_redirect_i || predec_redirect_i) begin
      s2_valid_q       <= 1'b0;
    end else begin
      s2_valid_q       <= s1_valid_i;
      s2_pc_w_q        <= s1_pc_w_i;
      s2_s1_next_w_q   <= s1_next_pc_w_i;
      s2_ckpt_q        <= s1_ckpt_i;
      s2_asb_hit_q     <= s1_asb_hit_i;
      s2_asb_payload_q <= s1_asb_payload_i;
      s2_it_hit_q      <= it_hit;
      s2_it_tgt_w_q    <= it_tgt_w;
    end
  end

  // Evaluate S3 SEMANTAGE directional tag & SPE-fused confidence
  logic [ASB_PAYLOAD_W-1:0] eff_payload;
  logic [15:0]              s3_exp_tag;
  logic                     s3_tag_match;
  logic [BLK_MAX_SLOTS-1:0] s3_dir;
  logic                     s3_dir_diff;
  logic                     s3_it_diff;

  always_comb begin
    eff_payload  = s2_asb_hit_q ? s2_asb_payload_q : s3_sram_rdata_o;
    s3_exp_tag   = s2_pc_w_q[15:0] ^ s2_ckpt_q.ghr_pre[15:0];
    s3_tag_match = (eff_payload[63:48] == s3_exp_tag) && (s3_exp_tag != 16'd0);

    s3_dir = s2_ckpt_q.pred_dir;
    if (s3_tag_match) begin
      for (int s = 0; s < BLK_MAX_SLOTS; s++) begin
        // 3-bit counter in payload[47:30] fused with SPE SLT/Return provenance
        logic [2:0] ctr;
        ctr = eff_payload[30 + s*3 +: 3];
        if (s2_ckpt_q.slot_mask[s]) begin
          s3_dir[s] = ctr[2];
        end
      end
    end

    s3_dir_diff = s2_valid_q && s3_tag_match && (s3_dir != s2_ckpt_q.pred_dir);
    s3_it_diff  = s2_valid_q && s2_it_hit_q && (s2_it_tgt_w_q != s2_s1_next_w_q);

    s3_redirect_o   = (s3_it_diff || s3_dir_diff) && !be_redirect_i && !predec_redirect_i;
    s3_redir_pc_w_o = s3_it_diff ? s2_it_tgt_w_q : (s2_pc_w_q + 62'd16);
    s3_redir_ghr_o  = mtage_ghr_shift_block(s2_ckpt_q.ghr_pre, s2_ckpt_q.slot_mask, s3_dir);
  end

  // ===========================================================================
  // 5. Commit-Time Training (S3 SEMANTAGE SRAM + SemITTAGE-4K + S1 Mini-TAGE)
  // ===========================================================================
  always_comb begin
    s3_we    = commit_valid_i && (|commit_slot_mask_i);
    s3_waddr = commit_pc_w_i[ASB_IDX_W-1:0] ^ commit_ckpt_i.ghr_pre[ASB_IDX_W-1:0];

    s3_wdata = '0;
    s3_wdata[63:48] = commit_pc_w_i[15:0] ^ commit_ckpt_i.ghr_pre[15:0];
    for (int s = 0; s < BLK_MAX_SLOTS; s++) begin
      s3_wdata[30 + s*3 +: 3] = commit_actual_dir_i[s] ? 3'd6 : 3'd1;
    end
    s3_wdata[29:0] = {a0_ret_taint_q, rv_slt_mask_q[14:0], rv_load_mask_q[13:0]};

    // Forward Commit training to S1 Mini-TAGE
    mtage_upd_valid_o      = commit_valid_i && (|commit_slot_mask_i);
    mtage_upd_slot_mask_o  = commit_slot_mask_i;
    mtage_upd_actual_dir_o = commit_actual_dir_i;
    mtage_upd_misp_o       = commit_misp_i;
    mtage_upd_meta_o       = commit_ckpt_i.mtage_meta;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt_s3_override_o <= 32'd0;
      cnt_ittage_hit_o  <= 32'd0;
      for (int s = 0; s < ITTAGE_SETS; s++) begin
        ittage_repl_q[s] <= 2'd0;
        for (int w = 0; w < ITTAGE_WAYS; w++) begin
          ittage_mem[s][w] <= '0;
        end
      end
    end else begin
      if (s3_redirect_o) begin
        cnt_s3_override_o <= cnt_s3_override_o + 32'd1;
      end
      if (s2_valid_q && s2_it_hit_q) begin
        cnt_ittage_hit_o <= cnt_ittage_hit_o + 32'd1;
      end

      // Train SemITTAGE-4K on Commit indirect branches
      if (commit_valid_i && commit_is_indirect_i) begin
        logic found;
        found = 1'b0;
        for (int w = 0; w < ITTAGE_WAYS; w++) begin
          if (ittage_mem[it_widx][w].valid && (ittage_mem[it_widx][w].tag == it_wtag)) begin
            found = 1'b1;
            if (ittage_mem[it_widx][w].tgt_w == commit_actual_tgt_w_i) begin
              if (ittage_mem[it_widx][w].conf != 2'd3)
                ittage_mem[it_widx][w].conf <= ittage_mem[it_widx][w].conf + 2'd1;
            end else begin
              ittage_mem[it_widx][w].tgt_w <= commit_actual_tgt_w_i;
              ittage_mem[it_widx][w].conf  <= 2'd2;
            end
          end
        end
        if (!found) begin
          ittage_mem[it_widx][ittage_repl_q[it_widx]].valid <= 1'b1;
          ittage_mem[it_widx][ittage_repl_q[it_widx]].tag   <= it_wtag;
          ittage_mem[it_widx][ittage_repl_q[it_widx]].tgt_w <= commit_actual_tgt_w_i;
          ittage_mem[it_widx][ittage_repl_q[it_widx]].conf  <= 2'd2;
          ittage_repl_q[it_widx]                            <= ittage_repl_q[it_widx] + 2'd1;
        end
      end
    end
  end

endmodule : rvi_s3_pred_core
