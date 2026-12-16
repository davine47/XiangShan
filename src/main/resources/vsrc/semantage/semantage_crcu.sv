// =============================================================================
// Module      : semantage_crcu
// Description : Call-Return Context Unit (CRCU) — 8-entry 12-bit circular
//               return-fingerprint stack + 28-bit folded call_hist +
//               RET->a0 (x10) provenance taint injection into PPU.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_crcu
  import semantage_pkg::*;
#(
  parameter int unsigned CKPT_DEPTH = 8,
  localparam int unsigned CKPT_W    = $clog2(CKPT_DEPTH)
) (
  input  logic               clk,
  input  logic               rst_n,

  // Decode-stage call/return events
  input  logic               dec_valid_i,
  input  logic               is_call_i,
  input  logic               is_ret_i,
  input  logic [63:0]        br_pc_i,
  input  logic [63:0]        ret_pc_i,

  // Speculative checkpoint & 1-cycle flush recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,

  // RET -> a0 taint pulse to PPU
  output logic               ret_taint_valid_o,
  output logic [8:0]         ret_taint_fp_o,

  // S0 combinational 64-bit call-return history vector (Exact get_ras_hist)
  output logic [63:0]        ras_hist_o
);

  // ---------------------------------------------------------------------------
  // Active State: 8 x 12b call_stack + 3b pointer + 28b call_hist
  // ---------------------------------------------------------------------------
  logic [7:0][11:0] call_stack_q;
  logic [2:0]       call_sp_q;
  logic [27:0]      call_hist_q;

  // Checkpoint storage
  logic [7:0][11:0] ckpt_stack_q [0:CKPT_DEPTH-1];
  logic [2:0]       ckpt_sp_q    [0:CKPT_DEPTH-1];
  logic [27:0]      ckpt_hist_q  [0:CKPT_DEPTH-1];

  // Combinational call/return fingerprint calculations
  logic [11:0] call_fp;
  logic [11:0] ret_fp;
  logic [2:0]  sp_inc, sp_dec;

  always_comb begin
    call_fp = ret_pc_i[12:1] ^ br_pc_i[16:5];
    ret_fp  = call_stack_q[call_sp_q];
    sp_inc  = call_sp_q + 3'd1;
    sp_dec  = call_sp_q - 3'd1;

    // Emit RET -> a0 taint pulse on valid return
    ret_taint_valid_o = dec_valid_i && !is_call_i && is_ret_i && !ckpt_recover_i;
    ret_taint_fp_o    = ret_fp[8:0];
  end

  // ---------------------------------------------------------------------------
  // Sequential Update & 1-Cycle Checkpoint Recovery
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      call_stack_q <= '0;
      call_sp_q    <= 3'd0;
      call_hist_q  <= 28'd0;
      for (int unsigned c = 0; c < CKPT_DEPTH; c++) begin
        ckpt_stack_q[c] <= '0;
        ckpt_sp_q[c]    <= 3'd0;
        ckpt_hist_q[c]  <= 28'd0;
      end
    end else if (ckpt_recover_i) begin
      call_stack_q <= ckpt_stack_q[ckpt_recover_id_i];
      call_sp_q    <= ckpt_sp_q[ckpt_recover_id_i];
      call_hist_q  <= ckpt_hist_q[ckpt_recover_id_i];
    end else begin
      if (ckpt_alloc_i) begin
        ckpt_stack_q[ckpt_alloc_id_i] <= call_stack_q;
        ckpt_sp_q[ckpt_alloc_id_i]    <= call_sp_q;
        ckpt_hist_q[ckpt_alloc_id_i]  <= call_hist_q;
      end

      if (dec_valid_i) begin
        if (is_call_i) begin
          call_sp_q            <= sp_inc;
          call_stack_q[sp_inc] <= call_fp;
          call_hist_q          <= {call_hist_q[23:0], 4'd0} ^
                                  {24'd0, (call_fp[3:0] ^ call_fp[7:4])};
        end else if (is_ret_i) begin
          call_sp_q   <= sp_dec;
          call_hist_q <= {call_hist_q[24:0], 3'd0} ^
                         {25'd0, (ret_fp[2:0] ^ 3'b101)};
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // S0 Packed 64-bit Call-Return Context Vector
  //   ras_hist = { call_hist[27:0], f2[11:0], f1[11:0], f0[11:0] }
  // ---------------------------------------------------------------------------
  logic [11:0] f0, f1, f2;

  always_comb begin
    f0 = call_stack_q[call_sp_q];
    f1 = call_stack_q[call_sp_q - 3'd1];
    f2 = call_stack_q[call_sp_q - 3'd2];
    ras_hist_o = {call_hist_q, f2, f1, f0};
  end

endmodule : semantage_crcu
