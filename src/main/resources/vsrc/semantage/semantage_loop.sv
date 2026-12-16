// =============================================================================
// Module      : semantage_loop
// Description : Trimmed 4-Way Skewed-Associative Loop Override Predictor.
//               Consumes only 0.24% (LOGL=5, 1,248b) in SEMANTAGE-64 and
//               0.16% (LOGL=6, 2,496b) in SEMANTAGE-192.
//               3-Cycle Pipeline Aligned (S0 index -> S1 4-way compare -> S2 out).
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_loop
  import semantage_pkg::*;
#(
  parameter int unsigned LOGL       = 6,  // 5 for 64K (32 entries), 6 for 192K (64 entries)
  parameter int unsigned LOOPTAG_W  = 10,
  parameter int unsigned ITER_W     = 10
) (
  input  logic        clk,
  input  logic        rst_n,

  // S0 Lookup
  input  logic        s0_valid_i,
  input  logic [63:0] s0_pc_i,

  // Backend Commit Update
  input  logic        upd_valid_i,
  input  logic [63:0] upd_pc_i,
  input  logic        upd_taken_i,

  // S2 Loop Override Output
  output logic        s2_valid_o,
  output logic        s2_override_o,
  output logic        s2_pred_dir_o
);

  localparam int unsigned NUM_SETS = (1 << (LOGL - 2));
  localparam int unsigned SET_W    = (LOGL - 2);

  typedef struct packed {
    logic [ITER_W-1:0]    past_iter;
    logic [ITER_W-1:0]    curr_iter;
    logic [LOOPTAG_W-1:0] tag;
    logic [3:0]           conf;
    logic [3:0]           age;
    logic                 dir;
  } loop_entry_t;

  // Compact register-file array (only 32 or 64 entries total — ideal for flip-flops)
  loop_entry_t ltable_q [0:NUM_SETS-1][0:3];

  // S0 -> S1 Pipeline Registers
  logic                 s1_valid_q;
  logic [SET_W-1:0]     s1_set_q;
  logic [LOOPTAG_W-1:0] s1_tag_q;

  // S1 -> S2 Pipeline Registers
  logic                 s2_valid_q;
  logic                 s2_override_q;
  logic                 s2_pred_dir_q;

  logic [SET_W-1:0]     s0_set;
  logic [LOOPTAG_W-1:0] s0_tag;

  always_comb begin
    s0_set = (s0_pc_i[SET_W-1:0] ^ s0_pc_i[SET_W+1:2]);
    s0_tag = s0_pc_i[SET_W+LOOPTAG_W-1 : SET_W];
  end

  // S1 4-Way Parallel Tag Compare
  logic       s1_hit;
  logic       s1_conf_high;
  logic       s1_dir;

  always_comb begin
    s1_hit       = 1'b0;
    s1_conf_high = 1'b0;
    s1_dir       = 1'b0;
    for (int unsigned w = 0; w < 4; w++) begin
      if (ltable_q[s1_set_q][w].tag == s1_tag_q) begin
        s1_hit       = 1'b1;
        s1_conf_high = (ltable_q[s1_set_q][w].conf == 4'hF);
        // Flip direction on terminal iteration (curr_iter + 1 == past_iter)
        s1_dir       = ((ltable_q[s1_set_q][w].curr_iter + ITER_W'(1)) == ltable_q[s1_set_q][w].past_iter)
                       ? ~ltable_q[s1_set_q][w].dir
                       :  ltable_q[s1_set_q][w].dir;
      end
    end
  end

  // Commit Update Indexing
  logic [SET_W-1:0]     upd_set;
  logic [LOOPTAG_W-1:0] upd_tag;

  always_comb begin
    upd_set = (upd_pc_i[SET_W-1:0] ^ upd_pc_i[SET_W+1:2]);
    upd_tag = upd_pc_i[SET_W+LOOPTAG_W-1 : SET_W];
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q    <= 1'b0;
      s1_set_q      <= '0;
      s1_tag_q      <= '0;
      s2_valid_q    <= 1'b0;
      s2_override_q <= 1'b0;
      s2_pred_dir_q <= 1'b0;
      for (int unsigned s = 0; s < NUM_SETS; s++) begin
        for (int unsigned w = 0; w < 4; w++) begin
          ltable_q[s][w] <= '0;
        end
      end
    end else begin
      // S0 -> S1
      s1_valid_q <= s0_valid_i;
      s1_set_q   <= s0_set;
      s1_tag_q   <= s0_tag;

      // S1 -> S2
      s2_valid_q    <= s1_valid_q;
      s2_override_q <= s1_valid_q & s1_hit & s1_conf_high;
      s2_pred_dir_q <= s1_dir;

      // Commit-Time Loop Table Training
      if (upd_valid_i) begin
        logic found;
        found = 1'b0;
        for (int unsigned w = 0; w < 4; w++) begin
          if (!found && (ltable_q[upd_set][w].tag == upd_tag) && (ltable_q[upd_set][w].age != 4'd0)) begin
            found = 1'b1;
            if (upd_taken_i == ltable_q[upd_set][w].dir) begin
              ltable_q[upd_set][w].curr_iter <= ltable_q[upd_set][w].curr_iter + ITER_W'(1);
              if (ltable_q[upd_set][w].curr_iter == ltable_q[upd_set][w].past_iter) begin
                ltable_q[upd_set][w].conf <= 4'd0;
              end
            end else begin
              // Loop exited
              if ((ltable_q[upd_set][w].curr_iter + ITER_W'(1)) == ltable_q[upd_set][w].past_iter) begin
                if (ltable_q[upd_set][w].conf != 4'hF) begin
                  ltable_q[upd_set][w].conf <= ltable_q[upd_set][w].conf + 4'd1;
                end
              end else begin
                ltable_q[upd_set][w].past_iter <= ltable_q[upd_set][w].curr_iter + ITER_W'(1);
                ltable_q[upd_set][w].conf      <= 4'd0;
              end
              ltable_q[upd_set][w].curr_iter <= '0;
            end
          end
        end

        // Allocate into aged-out way on miss
        if (!found) begin
          logic alloc_done;
          alloc_done = 1'b0;
          for (int unsigned w = 0; w < 4; w++) begin
            if (!alloc_done && (ltable_q[upd_set][w].age == 4'd0)) begin
              alloc_done                     = 1'b1;
              ltable_q[upd_set][w].tag       <= upd_tag;
              ltable_q[upd_set][w].past_iter <= '0;
              ltable_q[upd_set][w].curr_iter <= ITER_W'(1);
              ltable_q[upd_set][w].conf      <= 4'd0;
              ltable_q[upd_set][w].age       <= 4'hF;
              ltable_q[upd_set][w].dir       <= upd_taken_i;
            end else if (!alloc_done && (ltable_q[upd_set][w].age != 4'd0)) begin
              ltable_q[upd_set][w].age <= ltable_q[upd_set][w].age - 4'd1;
            end
          end
        end
      end
    end
  end

  assign s2_valid_o    = s2_valid_q;
  assign s2_override_o = s2_override_q;
  assign s2_pred_dir_o = s2_pred_dir_q;

endmodule : semantage_loop
