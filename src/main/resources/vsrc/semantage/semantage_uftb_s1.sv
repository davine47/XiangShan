// =============================================================================
// Module      : semantage_uftb_s1
// Description : Stage S1 Zero-Bubble Micro-FTB (uFTB-256: 64 sets x 4 ways).
//               Implemented as a flip-flop / multi-port regfile array for
//               single-cycle (< 240 ps) 3.0 GHz lookup.
//               Stores 4 per-dir_mask exit target slots + 2-bit saturating
//               dominant direction counters per macro-block.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_uftb_s1
  import semantage_fe_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,

  // S0 Lookup Request (registered output available in S1 = 1-cycle zero-bubble)
  input  logic        req_valid_i,
  input  logic [63:0] req_pc_i,
  input  logic [63:0] ras_top_pc_i,
  output uftb_resp_t  resp_o,

  // Backend Commit Update (from resolved macro-block)
  input  fe_commit_t  commit_i
);

  typedef struct packed {
    logic                       valid;
    logic [UFTB_TAG_BITS-1:0]   tag;
    logic [1:0]                 n_cond;
    logic [3:0]                 dom_mask;
    logic [3:0][1:0]            ctr;
    logic [1:0]                 lru;
    logic [1:0]                 exit_rr;
    ftb_exit_slot_t [FE_FTB_EXITS-1:0] exits;
  } uftb_entry_t;

  uftb_entry_t table_q [0:UFTB_SETS-1][0:UFTB_WAYS-1];

  // ---------------------------------------------------------------------------
  // S0 Combinational Lookup -> S1 Output Register
  // ---------------------------------------------------------------------------
  logic [5:0]               s0_set;
  logic [UFTB_TAG_BITS-1:0] s0_tag;
  uftb_resp_t               s0_resp;

  assign s0_set = uftb_set_hash(req_pc_i);
  assign s0_tag = uftb_tag_hash(req_pc_i);

  always_comb begin
    s0_resp          = '0;
    s0_resp.valid    = req_valid_i;
    s0_resp.start_pc = req_pc_i;
    s0_resp.next_pc  = req_pc_i + 64'd24; // Default fallthrough macro-block span

    if (req_valid_i) begin
      for (int unsigned w = 0; w < UFTB_WAYS; w++) begin
        if (table_q[s0_set][w].valid && (table_q[s0_set][w].tag == s0_tag)) begin
          logic        slot_found;
          logic [63:0] sel_tgt;
          logic        sel_ret, sel_ind, sel_fold;
          ras_op_e     sel_ras_op;

          s0_resp.hit      = 1'b1;
          s0_resp.n_cond   = table_q[s0_set][w].n_cond;
          s0_resp.dir_mask = table_q[s0_set][w].dom_mask;

          slot_found = 1'b0;
          sel_tgt    = req_pc_i + 64'd24;
          sel_ret    = 1'b0;
          sel_ind    = 1'b0;
          sel_fold   = 1'b0;
          sel_ras_op = RAS_OP_NONE;

          for (int unsigned e = 0; e < FE_FTB_EXITS; e++) begin
            if (!slot_found && table_q[s0_set][w].exits[e].valid &&
                (table_q[s0_set][w].exits[e].dir_mask == table_q[s0_set][w].dom_mask)) begin
              slot_found = 1'b1;
              sel_tgt    = table_q[s0_set][w].exits[e].next_pc;
              sel_ret    = table_q[s0_set][w].exits[e].is_ret;
              sel_ind    = table_q[s0_set][w].exits[e].is_ind;
              sel_fold   = table_q[s0_set][w].exits[e].is_call_ret_fold;
              sel_ras_op = table_q[s0_set][w].exits[e].ras_op;
            end
          end
          if (!slot_found && table_q[s0_set][w].exits[0].valid) begin
            sel_tgt    = table_q[s0_set][w].exits[0].next_pc;
            sel_ret    = table_q[s0_set][w].exits[0].is_ret;
            sel_ind    = table_q[s0_set][w].exits[0].is_ind;
            sel_fold   = table_q[s0_set][w].exits[0].is_call_ret_fold;
            sel_ras_op = table_q[s0_set][w].exits[0].ras_op;
          end

          s0_resp.is_ret           = sel_ret;
          s0_resp.is_ind           = sel_ind;
          s0_resp.is_call_ret_fold = sel_fold;
          s0_resp.ras_op           = sel_ras_op;
          // 2-Taken CALL->RET fold uses static ret_pc stored in FTB, skipping stale RAS TOS
          s0_resp.next_pc          = (sel_ret && !sel_fold) ? ras_top_pc_i : sel_tgt;
        end
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      resp_o <= '0;
    end else begin
      resp_o <= s0_resp;
    end
  end

  // ---------------------------------------------------------------------------
  // Backend Commit Update (LRU + 4-Slot Exit Table + Dominant Mask Counters)
  // ---------------------------------------------------------------------------
  logic [5:0]               u_set;
  logic [UFTB_TAG_BITS-1:0] u_tag;
  assign u_set = uftb_set_hash(commit_i.start_pc);
  assign u_tag = uftb_tag_hash(commit_i.start_pc);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned s = 0; s < UFTB_SETS; s++) begin
        for (int unsigned w = 0; w < UFTB_WAYS; w++) begin
          table_q[s][w] <= '0;
        end
      end
    end else if (commit_i.valid) begin
      logic       hit_found;
      logic [1:0] tgt_way;
      logic       inv_found;
      logic [1:0] old_lru;
      uftb_entry_t nxt;

      hit_found = 1'b0;
      inv_found = 1'b0;
      tgt_way   = 2'd0;

      for (int unsigned w = 0; w < UFTB_WAYS; w++) begin
        if (table_q[u_set][w].valid && (table_q[u_set][w].tag == u_tag)) begin
          hit_found = 1'b1;
          tgt_way   = w[1:0];
        end
      end
      if (!hit_found) begin
        for (int unsigned w = 0; w < UFTB_WAYS; w++) begin
          if (!inv_found && !table_q[u_set][w].valid) begin
            inv_found = 1'b1;
            tgt_way   = w[1:0];
          end
        end
        if (!inv_found) begin
          for (int unsigned w = 1; w < UFTB_WAYS; w++) begin
            if (table_q[u_set][w].lru > table_q[u_set][tgt_way].lru) begin
              tgt_way = w[1:0];
            end
          end
        end
      end

      if (hit_found) begin
        nxt     = table_q[u_set][tgt_way];
        old_lru = nxt.lru;
      end else begin
        nxt       = '0;
        nxt.valid = 1'b1;
        nxt.tag   = u_tag;
        old_lru   = 2'd3;
        for (int unsigned c = 0; c < FE_MAX_COND; c++) begin
          nxt.ctr[c] = commit_i.actual_dir_mask[c] ? 2'd2 : 2'd1;
        end
      end

      nxt.n_cond   = commit_i.actual_n_cond;
      nxt.dom_mask = 4'b0;
      for (int unsigned c = 0; c < FE_MAX_COND; c++) begin
        if (commit_i.actual_dir_mask[c]) begin
          if (nxt.ctr[c] < 2'd3) nxt.ctr[c] = nxt.ctr[c] + 2'd1;
        end else begin
          if (nxt.ctr[c] > 2'd0) nxt.ctr[c] = nxt.ctr[c] - 2'd1;
        end
        nxt.dom_mask[c] = nxt.ctr[c][1];
      end

      // Update per-dir_mask exit slot
      begin
        logic ex_hit, ex_free;
        ex_hit  = 1'b0;
        ex_free = 1'b0;
        for (int unsigned e = 0; e < FE_FTB_EXITS; e++) begin
          if (!ex_hit && nxt.exits[e].valid && (nxt.exits[e].dir_mask == commit_i.actual_dir_mask)) begin
            nxt.exits[e].next_pc = commit_i.actual_next_pc;
            nxt.exits[e].is_ret  = commit_i.ends_ret;
            nxt.exits[e].is_ind  = commit_i.ends_ind;
            ex_hit               = 1'b1;
          end
        end
        if (!ex_hit) begin
          for (int unsigned e = 0; e < FE_FTB_EXITS; e++) begin
            if (!ex_free && !nxt.exits[e].valid) begin
              nxt.exits[e].valid    = 1'b1;
              nxt.exits[e].dir_mask = commit_i.actual_dir_mask;
              nxt.exits[e].is_ret   = commit_i.ends_ret;
              nxt.exits[e].is_ind   = commit_i.ends_ind;
              nxt.exits[e].next_pc  = commit_i.actual_next_pc;
              ex_free               = 1'b1;
            end
          end
          if (!ex_free) begin
            nxt.exits[nxt.exit_rr].valid    = 1'b1;
            nxt.exits[nxt.exit_rr].dir_mask = commit_i.actual_dir_mask;
            nxt.exits[nxt.exit_rr].is_ret   = commit_i.ends_ret;
            nxt.exits[nxt.exit_rr].is_ind   = commit_i.ends_ind;
            nxt.exits[nxt.exit_rr].next_pc  = commit_i.actual_next_pc;
            nxt.exit_rr                     = nxt.exit_rr + 2'd1;
          end
        end
      end

      nxt.lru = 2'd0;
      table_q[u_set][tgt_way] <= nxt;

      for (int unsigned w = 0; w < UFTB_WAYS; w++) begin
        if (w[1:0] != tgt_way) begin
          if (table_q[u_set][w].lru <= old_lru && table_q[u_set][w].lru < 2'd3) begin
            table_q[u_set][w].lru <= table_q[u_set][w].lru + 2'd1;
          end
        end
      end
    end
  end

endmodule : semantage_uftb_s1
