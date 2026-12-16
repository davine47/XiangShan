// =============================================================================
// Module      : semantage_macro_engine
// Description : Route-B Macro-Block Engine adapted from MPC-TwigNet v0.8.B0:
//                 1. MacroTwigShapeTable (512 sets x 4-way x 24b = 6.000 KiB)
//                 2. DirectSynapseTable  (512 sets x 2-way x 24b = 3.000 KiB)
//                 3. LeanForkSynapse     (128 sets x 2-way x 35b = 1.094 KiB)
//                 4. 4-Hop Linear Macro-Chain Window
//               3-Cycle High-Frequency Pipeline (S0 -> S1 -> S2) aligned with
//               SEMANTAGE Micro Core.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_macro_engine
  import semantage_mtp_pkg::*;
(
  input  logic            clk,
  input  logic            rst_n,

  // S0 Macro-Block Entry Lookup
  input  logic            s0_valid_i,
  input  logic [63:0]     s0_start_pc_i,
  input  logic [7:0]      s0_recent_dirs_i,

  // Backend Macro-Block Seal Update
  input  logic            upd_valid_i,
  input  logic [63:0]     upd_start_pc_i,
  input  logic [1:0]      upd_n_cond_i,
  input  logic [3:0]      upd_dir_mask_i,
  input  logic [1:0]      upd_exit_type_i,

  // S2 Macro Context Output
  output macro_ctx_t      s2_macro_ctx_o
);

  localparam int unsigned SHAPE_W  = $bits(macro_shape_entry_t);
  localparam int unsigned DIRECT_W = $bits(direct_synapse_t);
  localparam int unsigned FORK_W   = $bits(lean_fork_entry_t);

  // ---------------------------------------------------------------------------
  // Active Macro-Chain State
  // ---------------------------------------------------------------------------
  logic [10:0] prev_node_id_q;
  logic        prev_node_valid_q;
  logic [3:0]  prev_dir_mask_q;
  logic [1:0]  prev_exit_type_q;
  logic [3:0]  cur_chain_hops_q;
  logic [15:0] chain_win_q [0:3];
  logic [1:0]  shape_rr_q;      // Round-robin victim pointer for 4-way shape table

  // ---------------------------------------------------------------------------
  // S0 Hashing (Exact Match with v0.8.B0 shape_set_idx / shape_tag_val)
  // ---------------------------------------------------------------------------
  logic [8:0]  s0_shape_set, upd_shape_set;
  logic [9:0]  s0_shape_tag, upd_shape_tag;

  logic [8:0]  s0_d_set;
  logic [9:0]  s0_d_tag;
  logic [6:0]  s0_f_set;
  logic [9:0]  s0_f_tag;
  logic [19:0] s0_syn_key;

  always_comb begin
    s0_shape_set  = s0_start_pc_i[10:2] ^ s0_start_pc_i[19:11];
    s0_shape_tag  = s0_start_pc_i[20:11] ^ s0_start_pc_i[30:21];

    upd_shape_set = upd_start_pc_i[10:2] ^ upd_start_pc_i[19:11];
    upd_shape_tag = upd_start_pc_i[20:11] ^ upd_start_pc_i[30:21];

    // Synapse edge key from previous macro node + exit shape
    s0_syn_key    = {prev_node_id_q, prev_dir_mask_q, prev_exit_type_q, 3'b000} ^
                    {prev_dir_mask_q, prev_node_id_q, 5'b10101};
    s0_d_set      = s0_syn_key[8:0];
    s0_d_tag      = s0_syn_key[18:9];
    s0_f_set      = s0_syn_key[6:0];
    s0_f_tag      = s0_syn_key[16:7];
  end

  // ---------------------------------------------------------------------------
  // 1. MacroTwigShapeTable (512 sets x 4-way = 96-bit wide 1RW SRAM)
  // ---------------------------------------------------------------------------
  logic [4*SHAPE_W-1:0] shape_rdata, shape_wdata, shape_wmask;
  logic                 shape_ce, shape_we;
  logic [8:0]           shape_addr;

  always_comb begin
    shape_ce    = s0_valid_i | upd_valid_i;
    shape_we    = !s0_valid_i && upd_valid_i;
    shape_addr  = s0_valid_i ? s0_shape_set : upd_shape_set;
    shape_wdata = '0;
    shape_wmask = '0;
    if (shape_we) begin
      macro_shape_entry_t new_e;
      new_e.valid     = 1'b1;
      new_e.tag       = upd_shape_tag;
      new_e.n_cond    = upd_n_cond_i;
      new_e.dom_mask  = upd_dir_mask_i;
      new_e.exit_type = upd_exit_type_i;
      new_e.conf      = 4'd4;
      new_e.reserved  = 1'b0;
      shape_wdata[shape_rr_q * SHAPE_W +: SHAPE_W] = new_e;
      shape_wmask[shape_rr_q * SHAPE_W +: SHAPE_W] = {SHAPE_W{1'b1}};
    end
  end

  semantage_sram_1rw #(
    .DEPTH      (SHAPE_SETS),
    .DATA_WIDTH (4 * SHAPE_W)
  ) u_shape_sram (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (shape_ce),
    .we_i    (shape_we),
    .addr_i  (shape_addr),
    .wdata_i (shape_wdata),
    .wmask_i (shape_wmask),
    .rdata_o (shape_rdata)
  );

  // ---------------------------------------------------------------------------
  // 2. DirectSynapseTable (512 sets x 2-way = 48-bit wide 1RW SRAM)
  // ---------------------------------------------------------------------------
  logic [2*DIRECT_W-1:0] direct_rdata, direct_wdata, direct_wmask;
  logic                  direct_ce, direct_we;
  logic [8:0]            direct_addr;

  always_comb begin
    direct_ce    = (s0_valid_i && prev_node_valid_q) || (upd_valid_i && prev_node_valid_q);
    direct_we    = !s0_valid_i && upd_valid_i && prev_node_valid_q;
    direct_addr  = s0_d_set;
    direct_wdata = '0;
    direct_wmask = '0;
    if (direct_we) begin
      direct_synapse_t de;
      de.valid        = 1'b1;
      de.tag          = s0_d_tag;
      de.next_node_id = {upd_shape_set, shape_rr_q};
      de.u            = 2'd1;
      direct_wdata[0 +: DIRECT_W] = de;
      direct_wmask[0 +: DIRECT_W] = {DIRECT_W{1'b1}};
    end
  end

  semantage_sram_1rw #(
    .DEPTH      (DIRECT_SETS),
    .DATA_WIDTH (2 * DIRECT_W)
  ) u_direct_sram (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (direct_ce),
    .we_i    (direct_we),
    .addr_i  (direct_addr),
    .wdata_i (direct_wdata),
    .wmask_i (direct_wmask),
    .rdata_o (direct_rdata)
  );

  // ---------------------------------------------------------------------------
  // 3. LeanForkSynapse (128 sets x 2-way = 70-bit wide 1RW SRAM)
  // ---------------------------------------------------------------------------
  logic [2*FORK_W-1:0] fork_rdata;
  logic                fork_ce;

  assign fork_ce = s0_valid_i && prev_node_valid_q;

  semantage_sram_1rw #(
    .DEPTH      (FORK_SETS),
    .DATA_WIDTH (2 * FORK_W)
  ) u_fork_sram (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (fork_ce),
    .we_i    (1'b0),
    .addr_i  (s0_f_set),
    .wdata_i ('0),
    .wmask_i ('0),
    .rdata_o (fork_rdata)
  );

  // ---------------------------------------------------------------------------
  // S0 -> S1 Pipeline Registers
  // ---------------------------------------------------------------------------
  logic       s1_valid_q;
  logic [8:0] s1_shape_set_q;
  logic [9:0] s1_shape_tag_q;
  logic [9:0] s1_d_tag_q;
  logic [9:0] s1_f_tag_q;
  logic       s1_has_prev_q;
  logic [7:0] s1_recent_dirs_q;

  // S1 Parallel 4-Way Shape & 2-Way Synapse Tag Compare
  macro_ctx_t s1_ctx_comb, s2_ctx_q;

  always_comb begin
    s1_ctx_comb                 = '0;
    s1_ctx_comb.valid           = s1_valid_q;
    s1_ctx_comb.curr_node_id    = INVALID_NODE_ID;
    s1_ctx_comb.next_node_id    = INVALID_NODE_ID;

    // 4-Way MacroTwigShapeTable Compare
    for (int unsigned w = 0; w < SHAPE_WAYS; w++) begin
      macro_shape_entry_t e;
      e = shape_rdata[w * SHAPE_W +: SHAPE_W];
      if (e.valid && (e.tag == s1_shape_tag_q)) begin
        s1_ctx_comb.shape_hit      = 1'b1;
        s1_ctx_comb.curr_node_id   = {s1_shape_set_q, 2'(w)};
        s1_ctx_comb.pred_n_cond    = e.n_cond;
        s1_ctx_comb.pred_dom_mask  = e.dom_mask;
        s1_ctx_comb.pred_exit_type = e.exit_type;
        s1_ctx_comb.shape_conf     = e.conf;
      end
    end

    // Synapse Topology Next-Node Prediction (Fork priority over Direct)
    if (s1_has_prev_q) begin
      logic fork_hit;
      fork_hit = 1'b0;
      for (int unsigned w = 0; w < SYNAPSE_WAYS; w++) begin
        lean_fork_entry_t fe;
        fe = fork_rdata[w * FORK_W +: FORK_W];
        if (fe.valid && (fe.tag == s1_f_tag_q)) begin
          fork_hit                    = 1'b1;
          s1_ctx_comb.next_node_valid = 1'b1;
          s1_ctx_comb.next_node_id    = s1_recent_dirs_q[0] ? fe.target1 : fe.target0;
          s1_ctx_comb.syn_topo_sig    = {cur_chain_hops_q[3:2], 1'b1, s1_recent_dirs_q[0]};
        end
      end

      if (!fork_hit) begin
        for (int unsigned w = 0; w < SYNAPSE_WAYS; w++) begin
          direct_synapse_t de;
          de = direct_rdata[w * DIRECT_W +: DIRECT_W];
          if (de.valid && (de.tag == s1_d_tag_q)) begin
            s1_ctx_comb.next_node_valid = 1'b1;
            s1_ctx_comb.next_node_id    = de.next_node_id;
            s1_ctx_comb.syn_topo_sig    = {cur_chain_hops_q[3:2], 2'b01};
          end
        end
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q        <= 1'b0;
      s1_shape_set_q    <= '0;
      s1_shape_tag_q    <= '0;
      s1_d_tag_q        <= '0;
      s1_f_tag_q        <= '0;
      s1_has_prev_q     <= 1'b0;
      s1_recent_dirs_q  <= 8'd0;
      s2_ctx_q          <= '0;
      prev_node_id_q    <= INVALID_NODE_ID;
      prev_node_valid_q <= 1'b0;
      prev_dir_mask_q   <= 4'd0;
      prev_exit_type_q  <= 2'd0;
      cur_chain_hops_q  <= 4'd0;
      shape_rr_q        <= 2'd0;
      for (int unsigned k = 0; k < 4; k++) chain_win_q[k] <= 16'd0;
    end else begin
      // S0 -> S1
      s1_valid_q       <= s0_valid_i;
      s1_shape_set_q   <= s0_shape_set;
      s1_shape_tag_q   <= s0_shape_tag;
      s1_d_tag_q       <= s0_d_tag;
      s1_f_tag_q       <= s0_f_tag;
      s1_has_prev_q    <= prev_node_valid_q;
      s1_recent_dirs_q <= s0_recent_dirs_i;

      // S1 -> S2
      s2_ctx_q <= s1_ctx_comb;

      // Commit Macro-Chain Window Update
      if (upd_valid_i) begin
        logic [10:0] resolved_id;
        resolved_id       = {upd_shape_set, shape_rr_q};
        prev_node_id_q    <= resolved_id;
        prev_node_valid_q <= 1'b1;
        prev_dir_mask_q   <= upd_dir_mask_i;
        prev_exit_type_q  <= upd_exit_type_i;
        shape_rr_q        <= shape_rr_q + 2'd1;

        chain_win_q[3] <= chain_win_q[2];
        chain_win_q[2] <= chain_win_q[1];
        chain_win_q[1] <= chain_win_q[0];
        chain_win_q[0] <= {1'b0, resolved_id, upd_dir_mask_i};
        if (cur_chain_hops_q != 4'hF) cur_chain_hops_q <= cur_chain_hops_q + 4'd1;
      end
    end
  end

  assign s2_macro_ctx_o = s2_ctx_q;

endmodule : semantage_macro_engine
