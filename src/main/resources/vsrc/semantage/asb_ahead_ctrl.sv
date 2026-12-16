// =============================================================================
// Module      : asb_ahead_ctrl
// Description : Ahead-Shadow Buffer (ASB) & Ahead-Pipelined S3 Controller for
//               MTP-3T-TC-3G+ (Pure 32-bit RVI Granularity, 32I/6C Macro-Block)
//
// Core Mechanism ("Index-Ahead, Tag-Exact" + Strict 1R1W SRAM 2-Blk Fallback):
//   - Steady-State (ASB_ST_ARMED):
//       During B_k's S1 stage, S1 (uFTB-512 + S1 Mini-TAGE) predicts B_{k+1}'s
//       word-aligned PC (pc[63:2]) and speculative GHR. The controller launches
//       the S3 SRAM read (SEMANTAGE-192 / SemITTAGE-4K) 1 cycle early and latches
//       the readout into a 2-entry ping-pong Ahead-Shadow Buffer (ASB[0..1]).
//       When B_{k+1} reaches S1 and its real (pc_w, ghr_tag) matches ASB, it
//       bypasses SRAM read -> S3 completes 1 cycle early (1c override bubble).
//   - Redirect Conflict (Strict 1R1W SRAM Port Constraint):
//       Any redirect (BE > S3 > S2) immediately squashes both ASB entries and
//       forces a 2-block fallback window:
//         * Block 1 (ASB_ST_FALLBACK_BLK1): Redirect target B_redir occupies the
//           1R1W SRAM read port directly in its S0 -> standard 2c S3 latency.
//         * Block 2 (ASB_ST_FALLBACK_BLK2): Because B_redir occupied the SRAM
//           port in S0, B_{redir+1} has no prefetched ASB data -> 2c S3 latency,
//           while B_{redir+1}'s S1 launches ahead-read for B_{redir+2} and
//           re-arms ASB_ST_ARMED on the next cycle.
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module asb_ahead_ctrl
  import mtp3t_rvi_pkg::*;
(
  input  logic                       clk,
  input  logic                       rst_n,

  // ---------------------------------------------------------------------------
  // Frontend Pipeline Control & Redirect Inputs (Priority: BE > Predec > S3 > S2)
  // ---------------------------------------------------------------------------
  input  logic                       fe_stall_i,        // FTQ full / L1I backpressure
  input  logic                       be_redirect_i,     // Backend mispredict / flush
  input  logic [RVI_WORD_PC_W-1:0]   be_redir_pc_w_i,
  input  logic [ASB_GHR_TAG_W-1:0]   be_redir_ghr_i,

  input  logic                       predec_redirect_i     = 1'b0, // IFU Predecode check
  input  logic [RVI_WORD_PC_W-1:0]   predec_redir_pc_w_i   = '0,
  input  logic [ASB_GHR_TAG_W-1:0]   predec_redir_ghr_i    = '0,

  input  logic                       s3_redirect_i,     // S3 SEMANTAGE/SemITTAGE override
  input  logic [RVI_WORD_PC_W-1:0]   s3_redir_pc_w_i,
  input  logic [ASB_GHR_TAG_W-1:0]   s3_redir_ghr_i,

  input  logic                       s2_redirect_i,     // S2 MainFTB/RAS override
  input  logic [RVI_WORD_PC_W-1:0]   s2_redir_pc_w_i,
  input  logic [ASB_GHR_TAG_W-1:0]   s2_redir_ghr_i,

  // ---------------------------------------------------------------------------
  // S0 Current Fetch Block & S1 Next-Block Prediction (from uFTB + S1 Mini-TAGE)
  // ---------------------------------------------------------------------------
  input  logic                       s0_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]   s0_pc_w_i,         // Current S0 block PC[63:2]
  input  logic [ASB_GHR_TAG_W-1:0]   s0_ghr_tag_i,      // Current S0 folded GHR tag

  input  logic                       s1_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]   s1_pc_w_i,         // Current S1 block PC[63:2]
  input  logic [ASB_GHR_TAG_W-1:0]   s1_ghr_tag_i,      // Current S1 folded GHR tag
  input  logic [RVI_WORD_PC_W-1:0]   s1_next_pc_w_i,    // Predicted B_{k+1} PC[63:2]
  input  logic [ASB_GHR_TAG_W-1:0]   s1_next_ghr_tag_i, // Predicted B_{k+1} GHR tag
  input  logic                       s1_mtage_hit_i,    // S1 Mini-TAGE hit indicator

  // ---------------------------------------------------------------------------
  // Strict 1R1W S3 SRAM Read Port Interface (SEMANTAGE-192 / SemITTAGE-4K)
  // ---------------------------------------------------------------------------
  output logic                       s3_sram_re_o,      // Single read port enable
  output logic [ASB_IDX_W-1:0]       s3_sram_raddr_o,   // Single read port index
  output logic                       s3_sram_is_ahead_o,// 1 = ahead-index B_{k+1}, 0 = direct S0 B_k
  input  logic [ASB_PAYLOAD_W-1:0]   s3_sram_rdata_i,   // 1-cycle synchronous SRAM readout

  // ---------------------------------------------------------------------------
  // S1 -> S2/S3 Pipeline Handshake Outputs
  // ---------------------------------------------------------------------------
  output logic                       s1_asb_hit_o,      // 1 = B_k hit ASB (1c S3 override path)
  output logic                       s1_asb_fallback_o, // 1 = B_k must use standard 2c S3 path
  output logic [ASB_PAYLOAD_W-1:0]   s1_asb_payload_o,  // Prefetched S3 SRAM data on ASB hit
  output asb_state_e                 asb_state_o,       // Current FSM state (debug/trace)
  output fe_redir_src_e              active_redir_o,    // Highest-priority redirect this cycle

  // ---------------------------------------------------------------------------
  // Read-Only Performance Telemetry Counters (Silicon Bring-Up / Verification)
  // ---------------------------------------------------------------------------
  output logic [31:0]                cnt_total_blk_o,
  output logic [31:0]                cnt_asb_armed_hit_o,
  output logic [31:0]                cnt_asb_fallback_o,
  output logic [31:0]                cnt_s2_redir_o,
  output logic [31:0]                cnt_ahead_s3_redir_o,
  output logic [31:0]                cnt_fallback_s3_redir_o,
  output logic [31:0]                cnt_be_redir_o
);

  // ---------------------------------------------------------------------------
  // Internal State & 2-Entry Ping-Pong Ahead-Shadow Buffer
  // ---------------------------------------------------------------------------
  asb_state_e state_q, state_d;
  asb_entry_t asb_q [0:ASB_ENTRIES-1];
  logic       asb_wr_ptr_q;

  // In-flight 1-cycle SRAM ahead-read metadata (matches 1-cycle SRAM readout latency)
  logic                     inflight_ahead_q;
  logic [RVI_WORD_PC_W-1:0] inflight_pc_w_q;
  logic [ASB_GHR_TAG_W-1:0] inflight_ghr_q;

  // Track whether the block currently in S3 was ASB-armed (for 1c vs 2c S3 redirect accounting)
  logic                     s2_was_asb_hit_q;
  logic                     s3_was_asb_hit_q;

  // ---------------------------------------------------------------------------
  // Redirect Priority Arbitration (Strict: BE > S3 > S2)
  // ---------------------------------------------------------------------------
  logic                     any_redir;
  logic [RVI_WORD_PC_W-1:0] redir_pc_w;
  logic [ASB_GHR_TAG_W-1:0] redir_ghr_tag;

  always_comb begin
    if (be_redirect_i) begin
      active_redir_o = REDIR_BE;
      any_redir      = 1'b1;
      redir_pc_w     = be_redir_pc_w_i;
      redir_ghr_tag  = be_redir_ghr_i;
    end else if (predec_redirect_i) begin
      active_redir_o = REDIR_PREDEC;
      any_redir      = 1'b1;
      redir_pc_w     = predec_redir_pc_w_i;
      redir_ghr_tag  = predec_redir_ghr_i;
    end else if (s3_redirect_i) begin
      active_redir_o = REDIR_S3;
      any_redir      = 1'b1;
      redir_pc_w     = s3_redir_pc_w_i;
      redir_ghr_tag  = s3_redir_ghr_i;
    end else if (s2_redirect_i) begin
      active_redir_o = REDIR_S2;
      any_redir      = 1'b1;
      redir_pc_w     = s2_redir_pc_w_i;
      redir_ghr_tag  = s2_redir_ghr_i;
    end else begin
      active_redir_o = REDIR_NONE;
      any_redir      = 1'b0;
      redir_pc_w     = '0;
      redir_ghr_tag  = '0;
    end
  end

  // Helper: Folded S3 SRAM Index from Pure 32-bit RVI Word PC[63:2] + GHR Tag
  function automatic logic [ASB_IDX_W-1:0] calc_s3_idx(
    input logic [RVI_WORD_PC_W-1:0] pc_w,
    input logic [ASB_GHR_TAG_W-1:0] ghr_t
  );
    return pc_w[ASB_IDX_W-1:0] ^ pc_w[2*ASB_IDX_W-1:ASB_IDX_W] ^ ghr_t[ASB_IDX_W-1:0];
  endfunction

  // ---------------------------------------------------------------------------
  // ASB Tag-Exact Associative Lookup for Current S1 Block (2-Entry + Same-Cycle Bypass)
  // ---------------------------------------------------------------------------
  logic                     hit_e0, hit_e1, hit_inflight;
  logic                     raw_asb_hit;
  logic [ASB_PAYLOAD_W-1:0] raw_asb_payload;

  always_comb begin
    hit_e0       = asb_q[0].valid &&
                   (asb_q[0].pred_pc_w == s1_pc_w_i) &&
                   (asb_q[0].ghr_tag   == s1_ghr_tag_i);
    hit_e1       = asb_q[1].valid &&
                   (asb_q[1].pred_pc_w == s1_pc_w_i) &&
                   (asb_q[1].ghr_tag   == s1_ghr_tag_i);
    // Same-cycle bypass: SRAM readout arriving this cycle for B_{k+1} now in S1
    hit_inflight = inflight_ahead_q &&
                   (inflight_pc_w_q == s1_pc_w_i) &&
                   (inflight_ghr_q  == s1_ghr_tag_i);

    if (hit_inflight) begin
      raw_asb_hit     = 1'b1;
      raw_asb_payload = s3_sram_rdata_i;
    end else if (hit_e0) begin
      raw_asb_hit     = 1'b1;
      raw_asb_payload = asb_q[0].sram_payload;
    end else if (hit_e1) begin
      raw_asb_hit     = 1'b1;
      raw_asb_payload = asb_q[1].sram_payload;
    end else begin
      raw_asb_hit     = 1'b0;
      raw_asb_payload = '0;
    end

    // Only grant ASB hit when in ASB_ST_ARMED and not being flushed by redirect
    s1_asb_hit_o      = s1_valid_i && !any_redir && (state_q == ASB_ST_ARMED) && raw_asb_hit;
    s1_asb_fallback_o = s1_valid_i && !any_redir && !s1_asb_hit_o;
    s1_asb_payload_o  = s1_asb_hit_o ? raw_asb_payload : '0;
    asb_state_o       = state_q;
  end

  // ---------------------------------------------------------------------------
  // Strict 1R1W SRAM Read Port Arbitration & Next-State FSM
  // ---------------------------------------------------------------------------
  logic launch_ahead_read;

  always_comb begin
    state_d            = state_q;
    s3_sram_re_o       = 1'b0;
    s3_sram_raddr_o    = '0;
    s3_sram_is_ahead_o = 1'b0;
    launch_ahead_read  = 1'b0;

    if (any_redir) begin
      // Redirect immediately claims the 1R1W SRAM port for B_redir (direct S0 read)
      // and forces the strict 2-block fallback sequence.
      state_d            = ASB_ST_FALLBACK_BLK1;
      s3_sram_re_o       = 1'b1;
      s3_sram_raddr_o    = calc_s3_idx(redir_pc_w, redir_ghr_tag);
      s3_sram_is_ahead_o = 1'b0;
    end else if (!fe_stall_i) begin
      unique case (state_q)
        ASB_ST_ARMED: begin
          // Steady-state: use the 1R1W read port to launch ahead-index for B_{k+1}
          if (s1_valid_i) begin
            s3_sram_re_o       = 1'b1;
            s3_sram_raddr_o    = calc_s3_idx(s1_next_pc_w_i, s1_next_ghr_tag_i);
            s3_sram_is_ahead_o = 1'b1;
            launch_ahead_read  = 1'b1;
          end else if (s0_valid_i) begin
            // Bubble recovery: serve S0 directly if S1 has no valid block
            s3_sram_re_o       = 1'b1;
            s3_sram_raddr_o    = calc_s3_idx(s0_pc_w_i, s0_ghr_tag_i);
            s3_sram_is_ahead_o = 1'b0;
          end
        end

        ASB_ST_FALLBACK_BLK1: begin
          // B_redir is currently in S1 (its direct SRAM read just completed).
          // B_{redir+1} is in S0 and MUST claim the 1R1W SRAM port directly -> 2c fallback.
          if (s0_valid_i) begin
            s3_sram_re_o       = 1'b1;
            s3_sram_raddr_o    = calc_s3_idx(s0_pc_w_i, s0_ghr_tag_i);
            s3_sram_is_ahead_o = 1'b0;
          end
          if (s1_valid_i) begin
            state_d = ASB_ST_FALLBACK_BLK2;
          end
        end

        ASB_ST_FALLBACK_BLK2: begin
          // B_{redir+1} is in S1 (fallback 2c). Its S1 prediction now re-arms
          // the ahead-index for B_{redir+2} using the free 1R1W SRAM port!
          if (s1_valid_i) begin
            s3_sram_re_o       = 1'b1;
            s3_sram_raddr_o    = calc_s3_idx(s1_next_pc_w_i, s1_next_ghr_tag_i);
            s3_sram_is_ahead_o = 1'b1;
            launch_ahead_read  = 1'b1;
            state_d            = ASB_ST_ARMED;
          end
        end

        default: begin
          state_d = ASB_ST_FALLBACK_BLK1;
        end
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Sequential State, 2-Entry ASB Update & Telemetry Counters
  // ---------------------------------------------------------------------------
  // Suppress unused input lint warning (s1_mtage_hit_i available for future adaptive gating)
  logic unused_s1_mtage_hit;
  assign unused_s1_mtage_hit = s1_mtage_hit_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_q                 <= ASB_ST_FALLBACK_BLK1;
      asb_q[0]                <= '0;
      asb_q[1]                <= '0;
      asb_wr_ptr_q            <= 1'b0;
      inflight_ahead_q        <= 1'b0;
      inflight_pc_w_q         <= '0;
      inflight_ghr_q          <= '0;
      s2_was_asb_hit_q        <= 1'b0;
      s3_was_asb_hit_q        <= 1'b0;
      cnt_total_blk_o         <= '0;
      cnt_asb_armed_hit_o     <= '0;
      cnt_asb_fallback_o      <= '0;
      cnt_s2_redir_o          <= '0;
      cnt_ahead_s3_redir_o    <= '0;
      cnt_fallback_s3_redir_o <= '0;
      cnt_be_redir_o          <= '0;
    end else begin
      state_q <= state_d;

      // 1. Redirect Squash: invalidate both ASB entries and any in-flight ahead read
      if (any_redir) begin
        asb_q[0].valid   <= 1'b0;
        asb_q[1].valid   <= 1'b0;
        asb_wr_ptr_q     <= 1'b0;
        inflight_ahead_q <= 1'b0;
        s2_was_asb_hit_q <= 1'b0;
        s3_was_asb_hit_q <= 1'b0;

        // Telemetry: redirect classification
        unique case (active_redir_o)
          REDIR_BE: cnt_be_redir_o <= cnt_be_redir_o + 32'd1;
          REDIR_S3: begin
            if (s3_was_asb_hit_q) begin
              cnt_ahead_s3_redir_o    <= cnt_ahead_s3_redir_o + 32'd1;
            end else begin
              cnt_fallback_s3_redir_o <= cnt_fallback_s3_redir_o + 32'd1;
            end
          end
          REDIR_S2: cnt_s2_redir_o <= cnt_s2_redir_o + 32'd1;
          default: ;
        endcase
      end else if (!fe_stall_i) begin
        // 2. Capture returning 1-cycle SRAM ahead-read into 2-entry ping-pong ASB
        if (inflight_ahead_q) begin
          asb_q[asb_wr_ptr_q].valid        <= 1'b1;
          asb_q[asb_wr_ptr_q].pred_pc_w    <= inflight_pc_w_q;
          asb_q[asb_wr_ptr_q].ghr_tag      <= inflight_ghr_q;
          asb_q[asb_wr_ptr_q].sram_payload <= s3_sram_rdata_i;
          asb_wr_ptr_q                     <= ~asb_wr_ptr_q;
        end

        // 3. Track newly launched ahead-read
        inflight_ahead_q <= launch_ahead_read;
        if (launch_ahead_read) begin
          inflight_pc_w_q <= s1_next_pc_w_i;
          inflight_ghr_q  <= s1_next_ghr_tag_i;
        end

        // 4. Pipeline S1 -> S2 -> S3 ASB-armed status for S3 redirect classification
        s2_was_asb_hit_q <= s1_asb_hit_o;
        s3_was_asb_hit_q <= s2_was_asb_hit_q;

        // 5. Block-level ASB Armed vs Fallback Telemetry
        if (s1_valid_i) begin
          cnt_total_blk_o <= cnt_total_blk_o + 32'd1;
          if (s1_asb_hit_o) begin
            cnt_asb_armed_hit_o <= cnt_asb_armed_hit_o + 32'd1;
          end else begin
            cnt_asb_fallback_o  <= cnt_asb_fallback_o + 32'd1;
          end
        end
      end
    end
  end

endmodule : asb_ahead_ctrl
