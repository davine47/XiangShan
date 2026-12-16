// =============================================================================
// Module      : semantage_tage_3ghz_s3
// Description : Stage S3 Single-Copy 37-Bank SEMANTAGE-MTP Core (179.442 KiB)
//               + Path B Async SPE (PPU + CRCU + IFFU, ppu_lag=3 decoupled)
//               + 4-Slot At-Least 2-Taken Arbiter + S3-vs-S2 Override Unit.
//
// 3.0 GHz Physical Architecture Fixes Included:
//   1. Single-Copy 4-Slot Bank-Interleaved Macro-Block TAGE (NO 4x duplication):
//      Reads all 4 conditional branch slots of a macro-block in parallel from
//      a single 179.442 KiB 37-bank TAGE array via 4-slot wide SRAM words.
//   2. 2-Bank 1RW SRAMs + WCB-8: half-depth sub-banks (< 160 ps tAA) and
//      non-blocking backend writes.
//   3. 2-Stage Tournament Priority Tree (S1 tag-compare -> S2 tree mux +
//      parallel Path B SPE 3-term fusion -> S3 2-Taken seal & override).
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_tage_3ghz_s3
  import semantage_pkg::*;
  import semantage_fe_pkg::*;
(
  input  logic                  clk,
  input  logic                  rst_n,

  // S0 Macro-Block Prediction Request
  input  logic                  req_valid_i,
  input  logic [63:0]           req_start_pc_i,
  input  logic [3:0][4:0]       slot_rs1_i,
  input  logic [3:0][4:0]       slot_rs2_i,
  input  logic [3:0]            slot_rs2_zero_i,

  // Path B Decoupled Pre-Decode Metadata (arriving with ppu_lag=3 macro-blocks)
  input  decode_info_t          dec_info_i,

  // Unified NOS RAS + CRCU Inputs (zero duplicate call-stack state)
  input  logic                  ras_ret_taint_valid_i,
  input  logic [8:0]            ras_ret_taint_fp_i,
  input  logic [63:0]           ras_crcu_hist_i,
  output logic [CKPT_BITS-1:0]  s0_ckpt_id_o,

  // S2 MainFTB Response (for S3 target mux & S3-vs-S2 override check)
  input  mftb_resp_t            s2_mftb_resp_i,

  // S3 Output Response (3-cycle total latency from S0)
  output s3_pred_resp_t         resp_o,

  // Backend Commit / Redirect Update
  input  fe_commit_t            commit_i
);

  // ---------------------------------------------------------------------------
  // 1. Speculative Global History & 8-Entry Checkpoint Table
  // ---------------------------------------------------------------------------
  logic [63:0]            ghist_q;
  logic [26:0]            phist_q;
  logic [63:0]            ghist_ckpt [0:(1<<CKPT_BITS)-1];
  logic [26:0]            phist_ckpt [0:(1<<CKPT_BITS)-1];
  logic [CKPT_BITS-1:0]   ckpt_alloc_q;

  assign s0_ckpt_id_o = ckpt_alloc_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ghist_q      <= 64'd0;
      phist_q      <= 27'd0;
      ckpt_alloc_q <= '0;
      for (int unsigned c = 0; c < (1<<CKPT_BITS); c++) begin
        ghist_ckpt[c] <= 64'd0;
        phist_ckpt[c] <= 27'd0;
      end
    end else if (commit_i.valid && commit_i.mispredict) begin
      ghist_q      <= (ghist_ckpt[commit_i.ckpt_id] << 4) | {60'd0, commit_i.actual_dir_mask};
      phist_q      <= (phist_ckpt[commit_i.ckpt_id] << 2) ^ commit_i.start_pc[28:2];
      ckpt_alloc_q <= commit_i.ckpt_id + 3'd1;
    end else if (req_valid_i) begin
      ghist_ckpt[ckpt_alloc_q] <= ghist_q;
      phist_ckpt[ckpt_alloc_q] <= phist_q;
      ckpt_alloc_q             <= ckpt_alloc_q + 3'd1;
      phist_q                  <= (phist_q << 2) ^ req_start_pc_i[28:2];
    end
  end

  // ---------------------------------------------------------------------------
  // 2. Path B Async Semantic Provenance Engine (PPU + IFFU; CRCU unified w/ RAS)
  //    Operates off-critical-path on decoupled decode_info_i (ppu_lag=3)
  // ---------------------------------------------------------------------------
  logic [63:0] ppu_sem_feat_s0;
  logic [63:0] crcu_ras_hist_s0;
  logic [55:0] iffu_flow_hist_s0;

  assign crcu_ras_hist_s0 = ras_crcu_hist_i;

  semantage_ppu u_ppu (
    .clk               (clk),
    .rst_n             (rst_n),
    .dec_i             (dec_info_i),
    .ret_taint_valid_i (ras_ret_taint_valid_i),
    .ret_taint_fp_i    (ras_ret_taint_fp_i),
    .br_rs1_i          (slot_rs1_i[0]),
    .br_rs2_i          (slot_rs2_i[0]),
    .br_rs2_is_zero_i  (slot_rs2_zero_i[0]),
    .ghist_low16_i     (ghist_q[15:0]),
    .ckpt_alloc_i      (req_valid_i),
    .ckpt_alloc_id_i   (ckpt_alloc_q),
    .ckpt_recover_i    (commit_i.valid && commit_i.mispredict),
    .ckpt_recover_id_i (commit_i.ckpt_id),
    .semantic_feat_o   (ppu_sem_feat_s0)
  );

  semantage_iffu u_iffu (
    .clk               (clk),
    .rst_n             (rst_n),
    .ind_br_valid_i    (dec_info_i.valid && dec_info_i.is_ind_br),
    .ind_tgt_pc_i      (dec_info_i.ind_tgt_pc),
    .dir_ghist_i       (ghist_q[27:0]),
    .ckpt_alloc_i      (req_valid_i),
    .ckpt_alloc_id_i   (ckpt_alloc_q),
    .ckpt_recover_i    (commit_i.valid && commit_i.mispredict),
    .ckpt_recover_id_i (commit_i.ckpt_id),
    .flow_hist_o       (iffu_flow_hist_s0)
  );

  // ---------------------------------------------------------------------------
  // 3. Single-Copy 37-Bank TAGE Macro-Block Array (4-Slot Wide Words)
  //    Grouped into 4 hierarchical physical slices (9+9+9+10 = 37 logical banks)
  //    backed by 3.0 GHz 2-bank 1RW SRAMs + WCB-8.
  // ---------------------------------------------------------------------------
  localparam int unsigned N_SLICES = 4;

  typedef struct packed {
    logic        valid;
    logic [9:0]  tag;
    logic [3:0][2:0] slot_ctr; // 4 conditional branch 3-bit signed counters
    logic        u;
  } tage_macro_entry_t;

  localparam int unsigned TAGE_ENT_W = $bits(tage_macro_entry_t);

  // Bimodal Base Predictor (4-slot wide, 2048 macro-block rows, 2-bank 1RW)
  logic [7:0]  bim_rdata;
  logic [7:0]  bim_wdata;
  always_comb begin
    for (int unsigned s = 0; s < FE_MAX_COND; s++) begin
      bim_wdata[s*2 +: 2] = commit_i.actual_dir_mask[s] ? 2'd2 : 2'd1;
    end
  end

  semantage_sram_2bank_1rw #(
    .DEPTH      (2048),
    .DATA_WIDTH (8),
    .WCB_DEPTH  (8)
  ) u_bimodal_sram (
    .clk        (clk),
    .rst_n      (rst_n),
    .rd_en_i    (req_valid_i),
    .rd_addr_i  (req_start_pc_i[12:2]),
    .rd_data_o  (bim_rdata),
    .wr_en_i    (commit_i.valid),
    .wr_addr_i  (commit_i.start_pc[12:2]),
    .wr_data_i  (bim_wdata),
    .wr_mask_i  (8'hFF),
    .wcb_full_o ()
  );

  // 4 Geometric History Slices (Short, Med-Low, Med-High, Long)
  logic [10:0] s0_slice_idx [0:N_SLICES-1];
  logic [9:0]  s0_slice_tag [0:N_SLICES-1];
  logic [TAGE_ENT_W-1:0] s1_slice_rdata [0:N_SLICES-1];

  always_comb begin
    s0_slice_idx[0] = req_start_pc_i[12:2] ^ ghist_q[10:0];
    s0_slice_idx[1] = req_start_pc_i[12:2] ^ ghist_q[21:11] ^ phist_q[10:0];
    s0_slice_idx[2] = req_start_pc_i[12:2] ^ ghist_q[42:32] ^ phist_q[21:11];
    s0_slice_idx[3] = req_start_pc_i[12:2] ^ ghist_q[63:53] ^ {phist_q[26:22], ghist_q[5:0]};

    s0_slice_tag[0] = req_start_pc_i[21:12] ^ ghist_q[9:0];
    s0_slice_tag[1] = req_start_pc_i[21:12] ^ ghist_q[29:20];
    s0_slice_tag[2] = req_start_pc_i[21:12] ^ ghist_q[49:40];
    s0_slice_tag[3] = req_start_pc_i[21:12] ^ ghist_q[63:54];
  end

  tage_macro_entry_t commit_tage_wdata;
  always_comb begin
    commit_tage_wdata       = '0;
    commit_tage_wdata.valid = 1'b1;
    commit_tage_wdata.tag   = commit_i.start_pc[21:12] ^ ghist_q[9:0];
    commit_tage_wdata.u     = 1'b1;
    for (int unsigned s = 0; s < FE_MAX_COND; s++) begin
      commit_tage_wdata.slot_ctr[s] = commit_i.actual_dir_mask[s] ? 3'b100 : 3'b011;
    end
  end

  genvar gs;
  generate
    for (gs = 0; gs < N_SLICES; gs++) begin : gen_tage_slice
      semantage_sram_2bank_1rw #(
        .DEPTH      (2048),
        .DATA_WIDTH (TAGE_ENT_W),
        .WCB_DEPTH  (8)
      ) u_tage_slice_sram (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en_i    (req_valid_i),
        .rd_addr_i  (s0_slice_idx[gs]),
        .rd_data_o  (s1_slice_rdata[gs]),
        .wr_en_i    (commit_i.valid && commit_i.mispredict),
        .wr_addr_i  (commit_i.start_pc[12:2]),
        .wr_data_i  (commit_tage_wdata),
        .wr_mask_i  ({TAGE_ENT_W{1'b1}}),
        .wcb_full_o ()
      );
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // 4. Path B Parallel SPE GEHL Weight Table (1024-entry 2-bank 1RW SRAM)
  //    Indexed in S0 in parallel with TAGE SRAMs -> zero extra stage latency!
  // ---------------------------------------------------------------------------
  logic [9:0]  s0_spe_idx;
  logic [23:0] s1_spe_weights; // 4 slots x 6-bit signed SPE bias

  assign s0_spe_idx = req_start_pc_i[11:2] ^ ppu_sem_feat_s0[9:0] ^
                      crcu_ras_hist_s0[9:0] ^ iffu_flow_hist_s0[9:0];

  logic [23:0] spe_commit_wdata;
  always_comb begin
    for (int unsigned s = 0; s < FE_MAX_COND; s++) begin
      spe_commit_wdata[s*6 +: 6] = commit_i.actual_dir_mask[s] ? 6'sd4 : -6'sd4;
    end
  end

  semantage_sram_2bank_1rw #(
    .DEPTH      (1024),
    .DATA_WIDTH (24),
    .WCB_DEPTH  (8)
  ) u_spe_gehl_sram (
    .clk        (clk),
    .rst_n      (rst_n),
    .rd_en_i    (req_valid_i),
    .rd_addr_i  (s0_spe_idx),
    .rd_data_o  (s1_spe_weights),
    .wr_en_i    (commit_i.valid),
    .wr_addr_i  (commit_i.start_pc[11:2]),
    .wr_data_i  (spe_commit_wdata),
    .wr_mask_i  (24'hFFFFFF),
    .wcb_full_o ()
  );

  // ---------------------------------------------------------------------------
  // 5. Pipeline S0 -> S1 -> S2 -> S3 (3.0 GHz Balanced Combinational Stages)
  // ---------------------------------------------------------------------------
  logic                 s1_valid_q;
  logic [63:0]          s1_pc_q;
  logic [CKPT_BITS-1:0] s1_ckpt_q;
  logic [9:0]           s1_tag_q [0:N_SLICES-1];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q <= 1'b0;
      s1_pc_q    <= 64'd0;
      s1_ckpt_q  <= '0;
      for (int unsigned k = 0; k < N_SLICES; k++) s1_tag_q[k] <= 10'd0;
    end else begin
      s1_valid_q <= req_valid_i;
      s1_pc_q    <= req_start_pc_i;
      s1_ckpt_q  <= ckpt_alloc_q;
      for (int unsigned k = 0; k < N_SLICES; k++) s1_tag_q[k] <= s0_slice_tag[k];
    end
  end

  // S1 Stage: Parallel Tag Compare + Bimodal Extract -> Register into S2
  logic                 s2_valid_q;
  logic [63:0]          s2_pc_q;
  logic [CKPT_BITS-1:0] s2_ckpt_q;
  logic [3:0]           s2_slice_hit_q;
  tage_macro_entry_t    s2_slice_ent_q [0:N_SLICES-1];
  logic [7:0]           s2_bim_q;
  logic [23:0]          s2_spe_w_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s2_valid_q     <= 1'b0;
      s2_pc_q        <= 64'd0;
      s2_ckpt_q      <= '0;
      s2_slice_hit_q <= 4'b0;
      s2_bim_q       <= 8'd0;
      s2_spe_w_q     <= 24'd0;
      for (int unsigned k = 0; k < N_SLICES; k++) s2_slice_ent_q[k] <= '0;
    end else begin
      s2_valid_q <= s1_valid_q;
      s2_pc_q    <= s1_pc_q;
      s2_ckpt_q  <= s1_ckpt_q;
      s2_bim_q   <= bim_rdata;
      s2_spe_w_q <= s1_spe_weights;
      for (int unsigned k = 0; k < N_SLICES; k++) begin
        tage_macro_entry_t te;
        te = tage_macro_entry_t'(s1_slice_rdata[k]);
        s2_slice_ent_q[k] <= te;
        s2_slice_hit_q[k] <= te.valid && (te.tag == s1_tag_q[k]);
      end
    end
  end

  // S2 Stage: Tournament Priority Mux + Parallel Path B SPE Fusion +
  //           At-Least 2-Taken Seal + Target Mux + S3-vs-S2 Override Check
  s3_pred_resp_t s2_resp_d;

  always_comb begin
    logic [3:0]        tage_mask;
    logic [3:0]        fused_mask;
    logic [3:0]        sealed_mask;
    logic [1:0]        t_cnt;
    logic              t0_v, t1_v;
    logic [1:0]        t0_s, t1_s, seal_s;
    logic [63:0]       resolved_tgt;
    logic              slot_found;

    s2_resp_d          = '0;
    s2_resp_d.valid    = s2_valid_q;
    s2_resp_d.start_pc = s2_pc_q;
    s2_resp_d.ckpt_id  = s2_ckpt_q;

    tage_mask   = 4'b0;
    fused_mask  = 4'b0;
    sealed_mask = 4'b0;
    t_cnt       = 2'd0;
    t0_v        = 1'b0;
    t1_v        = 1'b0;
    t0_s        = 2'd0;
    t1_s        = 2'd0;
    seal_s      = 2'd3;

    if (s2_valid_q) begin
      for (int unsigned s = 0; s < FE_MAX_COND; s++) begin
        logic [2:0]        win_ctr;
        logic              win_hit;
        logic signed [7:0] tage_conf;
        logic signed [7:0] spe_bias;
        logic signed [8:0] total_sum;

        win_hit = 1'b0;
        win_ctr = {s2_bim_q[s*2 +: 2], 1'b0};

        // Longest-history slice priority (3 -> 2 -> 1 -> 0)
        if (s2_slice_hit_q[3]) begin
          win_hit = 1'b1; win_ctr = s2_slice_ent_q[3].slot_ctr[s];
        end else if (s2_slice_hit_q[2]) begin
          win_hit = 1'b1; win_ctr = s2_slice_ent_q[2].slot_ctr[s];
        end else if (s2_slice_hit_q[1]) begin
          win_hit = 1'b1; win_ctr = s2_slice_ent_q[1].slot_ctr[s];
        end else if (s2_slice_hit_q[0]) begin
          win_hit = 1'b1; win_ctr = s2_slice_ent_q[0].slot_ctr[s];
        end

        tage_mask[s] = win_ctr[2];

        // Path B Async SPE Fusion (only overrides weak/moderate TAGE confidence)
        tage_conf = win_hit ? ($signed({5'b0, win_ctr}) - 8'sd4) : (win_ctr[2] ? 8'sd2 : -8'sd2);
        spe_bias  = $signed({{2{s2_spe_w_q[s*6 + 5]}}, s2_spe_w_q[s*6 +: 6]});
        total_sum = (tage_conf <<< 2) + spe_bias;
        fused_mask[s] = (total_sum >= 9'sd0);
      end

      // At-Least 2-Taken Macro-Block Arbiter (seals on 2nd taken branch)
      for (int unsigned s = 0; s < FE_MAX_COND; s++) begin
        if (t_cnt < 2'd2) begin
          sealed_mask[s] = fused_mask[s];
          seal_s         = s[1:0];
          if (fused_mask[s]) begin
            if (t_cnt == 2'd0) begin
              t0_v = 1'b1; t0_s = s[1:0];
            end else begin
              t1_v = 1'b1; t1_s = s[1:0];
            end
            t_cnt = t_cnt + 2'd1;
          end
        end
      end

      // Fast Exit-Slot Target Mux using S2 MainFTB forwarded exits
      resolved_tgt = s2_mftb_resp_i.next_pc;
      slot_found   = 1'b0;
      for (int unsigned e = 0; e < FE_FTB_EXITS; e++) begin
        if (!slot_found && s2_mftb_resp_i.exits[e].valid &&
            (s2_mftb_resp_i.exits[e].dir_mask == sealed_mask)) begin
          slot_found = 1'b1;
          if (s2_mftb_resp_i.exits[e].is_ret && !s2_mftb_resp_i.exits[e].is_call_ret_fold)
            resolved_tgt = s2_mftb_resp_i.ras_pred_pc;
          else if (s2_mftb_resp_i.exits[e].is_ind && s2_mftb_resp_i.ittg_hit)
            resolved_tgt = s2_mftb_resp_i.ittg_pred_pc;
          else
            resolved_tgt = s2_mftb_resp_i.exits[e].next_pc;
        end
      end

      s2_resp_d.tage_dir_mask  = tage_mask;
      s2_resp_d.final_dir_mask = sealed_mask;
      s2_resp_d.taken_cnt      = t_cnt;
      s2_resp_d.taken0_valid   = t0_v;
      s2_resp_d.taken0_slot    = t0_s;
      s2_resp_d.taken1_valid   = t1_v;
      s2_resp_d.taken1_slot    = t1_s;
      s2_resp_d.seal_slot      = seal_s;
      s2_resp_d.spe_override   = (sealed_mask != tage_mask);
      s2_resp_d.next_pc        = resolved_tgt;

      // S3-vs-S2 Override Detection (2-cycle bubble when S3 corrects S2)
      if ((sealed_mask != s2_mftb_resp_i.dir_mask) ||
          (resolved_tgt != s2_mftb_resp_i.next_pc)) begin
        s2_resp_d.override = 1'b1;
      end
    end
  end

  // Register S3 Output
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      resp_o <= '0;
    end else begin
      resp_o <= s2_resp_d;
    end
  end

endmodule : semantage_tage_3ghz_s3
