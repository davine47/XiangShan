// =============================================================================
// Module      : semantage_iffu
// Description : Indirect-Flow Fusion Unit (IFFU) — Tracks folded 28-bit
//               indirect-target history and fuses it with 28-bit global
//               directional history for SEMANTAGE-192. Synthesizes to zero
//               state when ENABLE_IFFU == 0 (SEMANTAGE-64).
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_iffu #(
  parameter bit          ENABLE_IFFU = 1'b1,
  parameter int unsigned CKPT_DEPTH  = 8,
  localparam int unsigned CKPT_W     = $clog2(CKPT_DEPTH)
) (
  input  logic               clk,
  input  logic               rst_n,

  // Indirect jump/branch target update
  input  logic               ind_br_valid_i,
  input  logic [63:0]        ind_tgt_pc_i,

  // Global directional history (lower 28 bits)
  input  logic [27:0]        dir_ghist_i,

  // Speculative checkpoint & 1-cycle flush recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,

  // S0 combinational 56-bit fused flow history (Exact get_fgehl_hist)
  output logic [55:0]        flow_hist_o
);

  generate
    if (ENABLE_IFFU) begin : gen_iffu_en
      logic [27:0] ind_tgt_hist_q;
      logic [27:0] ckpt_ind_q [0:CKPT_DEPTH-1];
      logic [6:0]  tgt_fp;

      assign tgt_fp = ind_tgt_pc_i[7:1] ^ ind_tgt_pc_i[14:8];

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          ind_tgt_hist_q <= 28'd0;
          for (int unsigned c = 0; c < CKPT_DEPTH; c++) begin
            ckpt_ind_q[c] <= 28'd0;
          end
        end else if (ckpt_recover_i) begin
          ind_tgt_hist_q <= ckpt_ind_q[ckpt_recover_id_i];
        end else begin
          if (ckpt_alloc_i) begin
            ckpt_ind_q[ckpt_alloc_id_i] <= ind_tgt_hist_q;
          end
          if (ind_br_valid_i) begin
            ind_tgt_hist_q <= {ind_tgt_hist_q[20:0], 7'd0} ^ {21'd0, tgt_fp};
          end
        end
      end

      assign flow_hist_o = {ind_tgt_hist_q, dir_ghist_i};
    end else begin : gen_iffu_dis
      assign flow_hist_o = 56'd0;
    end
  endgenerate

endmodule : semantage_iffu
