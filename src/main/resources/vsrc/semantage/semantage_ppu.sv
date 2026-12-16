// =============================================================================
// Module      : semantage_ppu
// Description : Producer Provenance Unit (PPU) — 68-byte decode-only semantic
//               register lineage tracker (32x16b reg_prod + 32b rv_slt_mask).
//               Zero backend execution-value forwarding. Supports 1-cycle
//               speculative checkpoint allocation and mispredict recovery.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_ppu
  import semantage_pkg::*;
#(
  parameter int unsigned CKPT_DEPTH = 8,
  localparam int unsigned CKPT_W    = $clog2(CKPT_DEPTH)
) (
  input  logic               clk,
  input  logic               rst_n,

  // Decode-stage instruction stream (updates reg_prod & rv_slt_mask)
  input  decode_info_t       dec_i,

  // RET -> a0 (x10) taint injection from CRCU
  input  logic               ret_taint_valid_i,
  input  logic [8:0]         ret_taint_fp_i,

  // S0 branch operand lookup & global history lower 16 bits
  input  logic [4:0]         br_rs1_i,
  input  logic [4:0]         br_rs2_i,
  input  logic               br_rs2_is_zero_i,
  input  logic [15:0]        ghist_low16_i,

  // Speculative checkpoint & 1-cycle flush recovery
  input  logic               ckpt_alloc_i,
  input  logic [CKPT_W-1:0]  ckpt_alloc_id_i,
  input  logic               ckpt_recover_i,
  input  logic [CKPT_W-1:0]  ckpt_recover_id_i,

  // S0 combinational 64-bit semantic feature output
  output logic [63:0]        semantic_feat_o
);

  // ---------------------------------------------------------------------------
  // Active 68-Byte Front-End Metadata State
  //   reg_prod[0] is hardwired to zero (RV64 x0)
  // ---------------------------------------------------------------------------
  ppu_entry_t [31:0] reg_prod_q;
  logic       [31:0] rv_slt_mask_q;

  // Speculative checkpoint storage (snapshot on branch prediction)
  ppu_entry_t [31:0] ckpt_reg_prod_q [0:CKPT_DEPTH-1];
  logic       [31:0] ckpt_slt_mask_q [0:CKPT_DEPTH-1];

  // ---------------------------------------------------------------------------
  // Decode-Time Provenance Computation (Exact Match with PushRegProd)
  // ---------------------------------------------------------------------------
  ppu_entry_t dec_rs1_e, dec_rs2_e, dec_new_e;
  logic       s1_ld, s2_ld, s1_ret, s2_ret;
  logic [1:0] sk;
  logic [8:0] pfp;

  always_comb begin
    dec_rs1_e = (dec_i.rs1 != 5'd0) ? reg_prod_q[dec_i.rs1] : '0;
    dec_rs2_e = (dec_i.rs2 != 5'd0) ? reg_prod_q[dec_i.rs2] : '0;

    pfp    = dec_i.pc[9:1] ^ dec_i.pc[17:9];
    s1_ld  = dec_rs1_e.direct_load | dec_rs1_e.load_chain;
    s2_ld  = dec_rs2_e.direct_load | dec_rs2_e.load_chain;
    s1_ret = dec_rs1_e.ret_prov;
    s2_ret = dec_rs2_e.ret_prov;
    sk     = dec_rs1_e.prod_kind ^ dec_rs2_e.prod_kind;

    dec_new_e.prod_pc_fp  = pfp;
    dec_new_e.prod_kind   = dec_i.is_load ? 2'd3 : dec_i.prod_kind;
    dec_new_e.src_kind    = sk;
    dec_new_e.ret_prov    = dec_i.is_cmp_op ? (s1_ret | s2_ret) : 1'b0;
    dec_new_e.load_chain  = s1_ld | s2_ld;
    dec_new_e.direct_load = dec_i.is_load;
  end

  // ---------------------------------------------------------------------------
  // State Update & Checkpoint Recovery
  // Priority: Mispredict Recovery > Decode / CRCU RET->a0 Taint
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      reg_prod_q    <= '0;
      rv_slt_mask_q <= 32'd0;
      for (int unsigned c = 0; c < CKPT_DEPTH; c++) begin
        ckpt_reg_prod_q[c] <= '0;
        ckpt_slt_mask_q[c] <= 32'd0;
      end
    end else if (ckpt_recover_i) begin
      reg_prod_q    <= ckpt_reg_prod_q[ckpt_recover_id_i];
      rv_slt_mask_q <= ckpt_slt_mask_q[ckpt_recover_id_i];
    end else begin
      // Snapshot pre-branch state when allocating a checkpoint
      if (ckpt_alloc_i) begin
        ckpt_reg_prod_q[ckpt_alloc_id_i] <= reg_prod_q;
        ckpt_slt_mask_q[ckpt_alloc_id_i] <= rv_slt_mask_q;
      end

      // Apply decode-stage producer provenance update
      if (dec_i.valid && (dec_i.rd != 5'd0)) begin
        reg_prod_q[dec_i.rd]    <= dec_new_e;
        rv_slt_mask_q[dec_i.rd] <= dec_i.is_cmp_op;
      end

      // Apply CRCU RET -> a0 (x10) taint injection
      if (ret_taint_valid_i) begin
        reg_prod_q[5'd10]    <= '{
          direct_load : 1'b0,
          load_chain  : 1'b0,
          ret_prov    : 1'b1,
          src_kind    : 2'b00,
          prod_kind   : 2'b00,
          prod_pc_fp  : ret_taint_fp_i
        };
        rv_slt_mask_q[5'd10] <= 1'b0;
      end

      // Guarantee x0 remains zero
      reg_prod_q[5'd0]    <= '0;
      rv_slt_mask_q[5'd0] <= 1'b0;
    end
  end

  // ---------------------------------------------------------------------------
  // S0 Branch Semantic Feature Packing (Exact Match with SetCondRegs)
  //   semantic_feat = { ghist[15:0], abi16, flow16, sig16 }
  // ---------------------------------------------------------------------------
  logic [15:0] r1, r2;
  logic        zc, slt;
  logic [15:0] sig16, flow16, abi16;

  always_comb begin
    r1  = (br_rs1_i != 5'd0) ? logic'(reg_prod_q[br_rs1_i]) : 16'h0000;
    r2  = (br_rs2_i != 5'd0) ? logic'(reg_prod_q[br_rs2_i]) : 16'h0000;
    zc  = (br_rs1_i == 5'd0) || (br_rs2_i == 5'd0) || br_rs2_is_zero_i;
    slt = ((br_rs1_i != 5'd0) && rv_slt_mask_q[br_rs1_i]) ||
          ((br_rs2_i != 5'd0) && rv_slt_mask_q[br_rs2_i]);

    sig16 = r1
          ^ {br_rs1_i, 11'd0}
          ^ {r2[11:0], r2[15:12]}
          ^ {4'd0, br_rs2_i, 7'd0};

    flow16 = {9'd0, r1[15:9]}
           ^ {6'd0, r2[15:9], 3'd0}
           ^ {4'd0, r1[4:0], 7'd0}
           ^ {slt, zc, 14'd0};

    abi16 = {
      2'b00,
      |(r1[15:14] | r2[15:14]),
      (r1[13] | r2[13]),
      slt,
      zc,
      br_rs2_i,
      br_rs1_i
    };

    semantic_feat_o = {ghist_low16_i, abi16, flow16, sig16};
  end

endmodule : semantage_ppu
