// =============================================================================
// Module      : semantage_main_ftb_s2
// Description : Stage S2 Overriding Main-FTB (4K-entry: 1024 sets x 4 ways,
//               backed by 3.0 GHz 2-bank 1RW SRAM + WCB-8), Speculative RAS-32
//               with 8-entry checkpoint recovery, and ITTAGE-1K (256x4)
//               indirect target predictor.
//
// Pipeline Timing (3.0 GHz, 2-Cycle S0 -> S2):
//   S0 : Compute MainFTB / ITTAGE set hashes, launch banked 1RW SRAM reads.
//   S1 : Receive SRAM read data, parallel 4-way tag compare + exit-slot mux,
//        compare against S1 uFTB prediction, register S2 override decision.
//   S2 : Output mftb_resp_t (including 4 exit slots forwarded to S3).
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_main_ftb_s2
  import semantage_fe_pkg::*;
(
  input  logic                  clk,
  input  logic                  rst_n,

  // S0 Lookup Request
  input  logic                  req_valid_i,
  input  logic [63:0]           req_pc_i,
  input  logic [63:0]           path_hist_i,

  // S1 uFTB Response (for S2-vs-S1 override detection in S1->S2)
  input  uftb_resp_t            s1_uftb_resp_i,

  // Unified Speculative NOS RAS-32 Top-of-Stack Input (from semantage_ras_crcu)
  input  logic [63:0]           ras_top_pc_i,

  // S2 Output Response
  output mftb_resp_t            resp_o,

  // Backend Commit Update
  input  fe_commit_t            commit_i
);

  // ---------------------------------------------------------------------------
  // Packed MainFTB Way Entry & ITTAGE Way Entry
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                       valid;
    logic [MFTB_TAG_BITS-1:0]   tag;
    logic [1:0]                 n_cond;
    logic [3:0]                 dom_mask;
    logic [3:0][1:0]            ctr;
    logic [1:0]                 exit_rr;
    ftb_exit_slot_t [FE_FTB_EXITS-1:0] exits;
  } mftb_way_t;

  typedef struct packed {
    logic                     valid;
    logic [ITTG_TAG_BITS-1:0] tag;
    logic [63:0]              target;
  } ittg_way_t;

  localparam int unsigned MFTB_WAY_W = $bits(mftb_way_t);
  localparam int unsigned ITTG_WAY_W = $bits(ittg_way_t);

  // ---------------------------------------------------------------------------
  // 2. MainFTB-4K (4 Ways x 1024-Entry 2-Bank 1RW SRAM with WCB-8)
  // ---------------------------------------------------------------------------
  logic [9:0]  s0_mset;
  logic [19:0] s0_mtag;
  logic [7:0]  s0_iset;
  logic [19:0] s0_itag;

  assign s0_mset = mftb_set_hash(req_pc_i);
  assign s0_mtag = mftb_tag_hash(req_pc_i);
  assign s0_iset = ittg_set_hash(req_pc_i, path_hist_i);
  assign s0_itag = ittg_tag_hash(req_pc_i, path_hist_i);

  // Replacement round-robin pointers (lightweight 2-bit per set)
  logic [1:0] mftb_rr_q [0:MFTB_SETS-1];
  logic [1:0] ittg_rr_q [0:ITTG_SETS-1];

  logic [MFTB_WAY_W-1:0] mftb_rdata [0:MFTB_WAYS-1];
  logic [ITTG_WAY_W-1:0] ittg_rdata [0:ITTG_WAYS-1];

  // Commit update write signals
  logic [9:0]            u_mset;
  logic [19:0]           u_mtag;
  logic [1:0]            u_mway;
  mftb_way_t             u_mdata;

  logic [7:0]            u_iset;
  logic [19:0]           u_itag;
  logic [1:0]            u_iway;
  ittg_way_t             u_idata;

  assign u_mset = mftb_set_hash(commit_i.start_pc);
  assign u_mtag = mftb_tag_hash(commit_i.start_pc);
  assign u_mway = mftb_rr_q[u_mset];

  assign u_iset = ittg_set_hash(commit_i.start_pc, path_hist_i);
  assign u_itag = ittg_tag_hash(commit_i.start_pc, path_hist_i);
  assign u_iway = ittg_rr_q[u_iset];

  always_comb begin
    u_mdata          = '0;
    u_mdata.valid    = 1'b1;
    u_mdata.tag      = u_mtag;
    u_mdata.n_cond   = commit_i.actual_n_cond;
    u_mdata.dom_mask = commit_i.actual_dir_mask;
    for (int unsigned c = 0; c < FE_MAX_COND; c++) begin
      u_mdata.ctr[c] = commit_i.actual_dir_mask[c] ? 2'd2 : 2'd1;
    end
    u_mdata.exits[0].valid            = 1'b1;
    u_mdata.exits[0].dir_mask         = commit_i.actual_dir_mask;
    u_mdata.exits[0].is_ret           = commit_i.ends_ret;
    u_mdata.exits[0].is_ind           = commit_i.ends_ind;
    u_mdata.exits[0].is_call_ret_fold = commit_i.is_call_ret_fold;
    u_mdata.exits[0].ras_op           = commit_i.is_call_ret_fold ? RAS_OP_CALL_RET_FOLD :
                                        (commit_i.has_call && commit_i.ends_ret) ? RAS_OP_SWAP :
                                        commit_i.has_call ? RAS_OP_PUSH :
                                        commit_i.ends_ret ? RAS_OP_POP : RAS_OP_NONE;
    u_mdata.exits[0].next_pc          = commit_i.actual_next_pc;

    u_idata        = '0;
    u_idata.valid  = 1'b1;
    u_idata.tag    = u_itag;
    u_idata.target = commit_i.actual_next_pc;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned s = 0; s < MFTB_SETS; s++) mftb_rr_q[s] <= 2'd0;
      for (int unsigned s = 0; s < ITTG_SETS; s++) ittg_rr_q[s] <= 2'd0;
    end else if (commit_i.valid) begin
      mftb_rr_q[u_mset] <= mftb_rr_q[u_mset] + 2'd1;
      if (commit_i.ends_ind) begin
        ittg_rr_q[u_iset] <= ittg_rr_q[u_iset] + 2'd1;
      end
    end
  end

  genvar gw;
  generate
    for (gw = 0; gw < MFTB_WAYS; gw++) begin : gen_mftb_way
      semantage_sram_2bank_1rw #(
        .DEPTH      (MFTB_SETS),
        .DATA_WIDTH (MFTB_WAY_W),
        .WCB_DEPTH  (8)
      ) u_mftb_sram (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en_i    (req_valid_i),
        .rd_addr_i  (s0_mset),
        .rd_data_o  (mftb_rdata[gw]),
        .wr_en_i    (commit_i.valid && (u_mway == gw[1:0])),
        .wr_addr_i  (u_mset),
        .wr_data_i  (u_mdata),
        .wr_mask_i  ({MFTB_WAY_W{1'b1}}),
        .wcb_full_o ()
      );
    end

    for (gw = 0; gw < ITTG_WAYS; gw++) begin : gen_ittg_way
      semantage_sram_2bank_1rw #(
        .DEPTH      (ITTG_SETS),
        .DATA_WIDTH (ITTG_WAY_W),
        .WCB_DEPTH  (4)
      ) u_ittg_sram (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en_i    (req_valid_i),
        .rd_addr_i  (s0_iset),
        .rd_data_o  (ittg_rdata[gw]),
        .wr_en_i    (commit_i.valid && commit_i.ends_ind && (u_iway == gw[1:0])),
        .wr_addr_i  (u_iset),
        .wr_data_i  (u_idata),
        .wr_mask_i  ({ITTG_WAY_W{1'b1}}),
        .wcb_full_o ()
      );
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // 3. S0 -> S1 Pipeline Registers (Aligned with Synchronous SRAM Read Data)
  // ---------------------------------------------------------------------------
  logic        s1_valid_q;
  logic [63:0] s1_pc_q;
  logic [19:0] s1_mtag_q;
  logic [19:0] s1_itag_q;
  logic [63:0] s1_ras_top_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q   <= 1'b0;
      s1_pc_q      <= 64'd0;
      s1_mtag_q    <= 20'd0;
      s1_itag_q    <= 20'd0;
      s1_ras_top_q <= 64'd0;
    end else begin
      s1_valid_q   <= req_valid_i;
      s1_pc_q      <= req_pc_i;
      s1_mtag_q    <= s0_mtag;
      s1_itag_q    <= s0_itag;
      s1_ras_top_q <= ras_top_pc_i;
    end
  end

  // ---------------------------------------------------------------------------
  // 4. S1 Combinational Tag Compare + Exit-Slot Mux + S2 Override Check
  // ---------------------------------------------------------------------------
  mftb_resp_t s1_mftb_d;

  always_comb begin
    s1_mftb_d             = '0;
    s1_mftb_d.valid       = s1_valid_q;
    s1_mftb_d.start_pc    = s1_pc_q;
    s1_mftb_d.next_pc     = s1_pc_q + 64'd24;
    s1_mftb_d.ras_pred_pc = s1_ras_top_q;

    if (s1_valid_q) begin
      // ITTAGE-1K parallel 4-way tag compare
      for (int unsigned w = 0; w < ITTG_WAYS; w++) begin
        ittg_way_t iw;
        iw = ittg_way_t'(ittg_rdata[w]);
        if (iw.valid && (iw.tag == s1_itag_q)) begin
          s1_mftb_d.ittg_hit     = 1'b1;
          s1_mftb_d.ittg_pred_pc = iw.target;
        end
      end

      // MainFTB-4K parallel 4-way tag compare
      for (int unsigned w = 0; w < MFTB_WAYS; w++) begin
        mftb_way_t mw;
        mw = mftb_way_t'(mftb_rdata[w]);
        if (mw.valid && (mw.tag == s1_mtag_q)) begin
          logic        slot_found;
          logic [63:0] sel_tgt;
          logic        sel_ret, sel_ind;

          s1_mftb_d.hit      = 1'b1;
          s1_mftb_d.n_cond   = mw.n_cond;
          s1_mftb_d.dir_mask = mw.dom_mask;
          s1_mftb_d.exits    = mw.exits;

          logic    sel_fold;
          ras_op_e sel_ras_op;
          slot_found = 1'b0;
          sel_tgt    = s1_pc_q + 64'd24;
          sel_ret    = 1'b0;
          sel_ind    = 1'b0;
          sel_fold   = 1'b0;
          sel_ras_op = RAS_OP_NONE;
          for (int unsigned e = 0; e < FE_FTB_EXITS; e++) begin
            if (!slot_found && mw.exits[e].valid && (mw.exits[e].dir_mask == mw.dom_mask)) begin
              slot_found = 1'b1;
              sel_tgt    = mw.exits[e].next_pc;
              sel_ret    = mw.exits[e].is_ret;
              sel_ind    = mw.exits[e].is_ind;
              sel_fold   = mw.exits[e].is_call_ret_fold;
              sel_ras_op = mw.exits[e].ras_op;
            end
          end
          if (!slot_found && mw.exits[0].valid) begin
            sel_tgt    = mw.exits[0].next_pc;
            sel_ret    = mw.exits[0].is_ret;
            sel_ind    = mw.exits[0].is_ind;
            sel_fold   = mw.exits[0].is_call_ret_fold;
            sel_ras_op = mw.exits[0].ras_op;
          end

          s1_mftb_d.is_ret           = sel_ret;
          s1_mftb_d.is_ind           = sel_ind;
          s1_mftb_d.is_call_ret_fold = sel_fold;
          s1_mftb_d.ras_op           = sel_ras_op;
          if (sel_ret && !sel_fold) begin
            s1_mftb_d.next_pc = s1_ras_top_q;
          end else if (sel_ind && s1_mftb_d.ittg_hit) begin
            s1_mftb_d.next_pc = s1_mftb_d.ittg_pred_pc;
          end else begin
            s1_mftb_d.next_pc = sel_tgt;
          end
        end
      end

      // S2-vs-S1 Override Detection (1-cycle bubble if MainFTB overrides uFTB)
      if (s1_mftb_d.hit &&
          (!s1_uftb_resp_i.hit ||
           (s1_mftb_d.dir_mask != s1_uftb_resp_i.dir_mask) ||
           (s1_mftb_d.next_pc  != s1_uftb_resp_i.next_pc))) begin
        s1_mftb_d.override = 1'b1;
      end
    end
  end

  // Register S2 Output
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      resp_o <= '0;
    end else begin
      resp_o <= s1_mftb_d;
    end
  end

endmodule : semantage_main_ftb_s2
