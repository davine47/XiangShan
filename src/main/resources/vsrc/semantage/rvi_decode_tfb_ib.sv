// =============================================================================
// Module      : rvi_decode_tfb_ib
// Description : 16-Wide Pure 32-bit RVI Decoder + Hardware TFB Assembler +
//               Dual-Path 64-Entry Instruction Buffer (IB) -> 8-Wide Dispatch
//
// Datapath:
//   - Path A (TC Hit, 12c): Direct decoded uops (Bank A + optional Bank B) -> IB
//   - Path B (L1I Miss/Decode, 13c): 16x32-bit RVI insns -> 16-Wide Decoder ->
//       (1) Hardware TFB assembles macro-blocks & commits to tc_512_rvi (1W)
//       (2) Decoded uops enqueue into IB with illegal-insn / page-fault flags
//   - Output: Clean 8-wide Ready/Valid uop stream to Rename / ROB
// Target      : 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module rvi_decode_tfb_ib
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned IB_DEPTH   = 64,
  parameter int unsigned DISP_WIDTH = 8,
  parameter int unsigned UOP_W      = 32
) (
  input  logic                                clk,
  input  logic                                rst_n,

  input  logic                                be_redirect_i,
  input  logic                                predec_redirect_i,
  input  logic                                fence_i_i,

  // ---------------------------------------------------------------------------
  // Path A: Decoded Trace Cache Hit Input (12c Short-Pipeline)
  // ---------------------------------------------------------------------------
  input  logic                                tc_resp_valid_i,
  input  logic                                tc_hit_i,
  input  logic                                tc_bank_b_active_i,
  input  logic [BLK_INST_IDX_W-1:0]           tc_uop_cnt_m1_i,
  input  logic [15:0][UOP_W-1:0]              tc_uops_a_i,
  input  logic [15:0][UOP_W-1:0]              tc_uops_b_i,
  input  logic [RVI_WORD_PC_W-1:0]            tc_pc_w_i,
  input  logic [5:0]                          tc_ftq_idx_i,

  // ---------------------------------------------------------------------------
  // Path B: L1I 16-Lane Pure-RVI Fetch Line Input (13c Regular Decode)
  // ---------------------------------------------------------------------------
  input  logic                                l1i_resp_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]            l1i_resp_pc_w_i,
  input  logic [15:0][31:0]                   l1i_resp_insns_i,
  input  fe_ckpt_t                            l1i_resp_ckpt_i,
  input  logic [5:0]                          l1i_resp_ftq_idx_i,
  input  logic                                l1i_page_fault_i,

  // ---------------------------------------------------------------------------
  // Hardware TFB Output -> tc_512_rvi Fill Port
  // ---------------------------------------------------------------------------
  output logic                                tc_fill_start_o,
  output logic                                tc_fill_commit_o,
  output logic [RVI_WORD_PC_W-1:0]            tc_fill_pc_w_o,
  output logic [BLK_MAX_SLOTS-1:0]            tc_fill_br_dir_o,
  output logic [BLK_MAX_SLOTS-1:0]            tc_fill_br_mask_o,
  output logic [BLK_INST_IDX_W-1:0]           tc_fill_uop_cnt_m1_o,
  output logic [15:0][UOP_W-1:0]              tc_fill_uops_a_o,
  output logic [15:0][UOP_W-1:0]              tc_fill_uops_b_o,
  output logic [65:0]                         tc_fill_spe_summary_o,

  // ---------------------------------------------------------------------------
  // 8-Wide Rename / ROB Dispatch Interface (Ready/Valid)
  // ---------------------------------------------------------------------------
  output logic [DISP_WIDTH-1:0]               disp_valid_o,
  input  logic                                disp_ready_i,
  output logic [DISP_WIDTH-1:0][UOP_W-1:0]    disp_uop_o,
  output logic [DISP_WIDTH-1:0][RVI_WORD_PC_W-1:0] disp_pc_w_o,
  output logic [DISP_WIDTH-1:0][5:0]          disp_ftq_idx_o,
  output logic [DISP_WIDTH-1:0]               disp_exc_o,
  output logic [DISP_WIDTH-1:0][3:0]          disp_exc_cause_o,

  // Backpressure & Telemetry
  output logic                                ib_almost_full_o,
  output logic [31:0]                         cnt_dec_uops_o,
  output logic [31:0]                         cnt_disp_uops_o,
  output logic [31:0]                         cnt_tfb_auto_commit_o
);

  localparam int unsigned IB_PTR_W = $clog2(IB_DEPTH); // 6

  // ===========================================================================
  // 1. 16-Wide Pure 32-bit RVI Combinational Decoder
  //    Packs each 32-bit RVI insn into compact 32-bit internal uop:
  //      [31:28] op_class (0=ALU,1=LOAD,2=STORE,3=BR,4=JAL,5=JALR,6=SYS,7=MULDIV,F=ILL)
  //      [27:25] funct3
  //      [24:20] rd
  //      [19:15] rs1
  //      [14:10] rs2
  //      [9:0]   folded immediate / control flags
  // ===========================================================================
  logic [15:0][UOP_W-1:0] dec_uop;
  logic [15:0]            dec_illegal;
  logic [15:0]            dec_is_ctrl;
  logic [15:0]            dec_is_br;
  logic [4:0]             dec_valid_cnt; // 1..16 (truncated after first unconditional JAL/JALR)
  logic [BLK_MAX_SLOTS-1:0] dec_br_mask;
  logic [31:0]            dec_slt_rd_mask;
  logic [31:0]            dec_load_rd_mask;
  logic                   dec_call_valid;
  logic                   dec_ret_valid;

  always_comb begin
    dec_valid_cnt    = 5'd0;
    dec_br_mask      = '0;
    dec_slt_rd_mask  = 32'd0;
    dec_load_rd_mask = 32'd0;
    dec_call_valid   = 1'b0;
    dec_ret_valid    = 1'b0;
    begin
      logic        stopped;
      logic [2:0]  br_slot;
      stopped = 1'b0;
      br_slot = 3'd0;
      for (int i = 0; i < 16; i++) begin
        logic [31:0] insn;
        logic [6:0]  opc;
        logic [2:0]  f3;
        logic [4:0]  rd, rs1, rs2;
        logic [3:0]  op_cls;
        logic        ill;

        insn = l1i_resp_insns_i[i];
        opc  = insn[6:0];
        f3   = insn[14:12];
        rd   = insn[11:7];
        rs1  = insn[19:15];
        rs2  = insn[24:20];
        ill  = 1'b0;

        dec_is_ctrl[i] = 1'b0;
        dec_is_br[i]   = 1'b0;

        // Pure 32-bit RVI check: opcode[1:0] must be 2'b11
        if (opc[1:0] != 2'b11) begin
          op_cls = 4'hF;
          ill    = 1'b1;
        end else begin
          unique case (opc)
            7'b0110111, 7'b0010111,               // LUI, AUIPC
            7'b0010011, 7'b0011011,               // OP-IMM, OP-IMM-32
            7'b0110011, 7'b0111011: begin         // OP, OP-32
              op_cls = (opc[5] && insn[25]) ? 4'h7 : 4'h0;
            end
            7'b0000011: op_cls = 4'h1;            // LOAD
            7'b0100011: op_cls = 4'h2;            // STORE
            7'b1100011: begin                     // BRANCH
              op_cls       = 4'h3;
              dec_is_br[i] = 1'b1;
            end
            7'b1101111: begin                     // JAL
              op_cls         = 4'h4;
              dec_is_ctrl[i] = 1'b1;
            end
            7'b1100111: begin                     // JALR
              op_cls         = 4'h5;
              dec_is_ctrl[i] = 1'b1;
            end
            7'b0001111, 7'b1110011: op_cls = 4'h6;// FENCE / SYSTEM
            7'b0101111:             op_cls = 4'h1;// AMO
            default: begin
              op_cls = 4'hF;
              ill    = 1'b1;
            end
          endcase
        end

        dec_illegal[i] = ill;
        dec_uop[i]     = {op_cls, f3, rd, rs1, rs2, insn[31:22]};

        if (!stopped) begin
          dec_valid_cnt = dec_valid_cnt + 5'd1;
          if (((opc == 7'b0110011) || (opc == 7'b0010011)) && ((f3 == 3'b010) || (f3 == 3'b011)) && (rd != 5'd0)) begin
            dec_slt_rd_mask[rd] = 1'b1;
          end
          if ((opc == 7'b0000011) && (rd != 5'd0)) begin
            dec_load_rd_mask[rd] = 1'b1;
          end
          if (((opc == 7'b1101111) || (opc == 7'b1100111)) && ((rd == 5'd1) || (rd == 5'd5))) begin
            dec_call_valid = 1'b1;
          end
          if ((opc == 7'b1100111) && (rd == 5'd0) && ((rs1 == 5'd1) || (rs1 == 5'd5))) begin
            dec_ret_valid = 1'b1;
          end
          if (dec_is_br[i] && (br_slot < BLK_MAX_SLOTS[2:0])) begin
            dec_br_mask[br_slot] = 1'b1;
            br_slot              = br_slot + 3'd1;
          end
          if (dec_is_ctrl[i]) begin
            stopped = 1'b1; // Seal block at first JAL/JALR
          end
        end
      end
    end
  end

  // ===========================================================================
  // 2. Hardware TFB (Trace Fill Buffer) -> Auto-Commit to tc_512_rvi
  //    Captures valid L1I decoded blocks (no page fault, >=2 uops or branch)
  // ===========================================================================
  logic                       tfb_pending_q;
  logic [RVI_WORD_PC_W-1:0]   tfb_pc_w_q;
  logic [BLK_MAX_SLOTS-1:0]   tfb_br_dir_q;
  logic [BLK_MAX_SLOTS-1:0]   tfb_br_mask_q;
  logic [BLK_INST_IDX_W-1:0]  tfb_cnt_m1_q;
  logic [15:0][UOP_W-1:0]     tfb_uops_a_q;
  logic [65:0]                tfb_spe_summary_q;

  assign tc_fill_start_o       = l1i_resp_valid_i && !l1i_page_fault_i && !be_redirect_i && !predec_redirect_i && !fence_i_i;
  assign tc_fill_commit_o      = tfb_pending_q && !be_redirect_i && !predec_redirect_i && !fence_i_i;
  assign tc_fill_pc_w_o        = tfb_pc_w_q;
  assign tc_fill_br_dir_o      = tfb_br_dir_q;
  assign tc_fill_br_mask_o     = tfb_br_mask_q;
  assign tc_fill_uop_cnt_m1_o  = tfb_cnt_m1_q;
  assign tc_fill_uops_a_o      = tfb_uops_a_q;
  assign tc_fill_uops_b_o      = '0;
  assign tc_fill_spe_summary_o = tfb_spe_summary_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tfb_pending_q         <= 1'b0;
      tfb_pc_w_q            <= '0;
      tfb_br_dir_q          <= '0;
      tfb_br_mask_q         <= '0;
      tfb_cnt_m1_q          <= '0;
      tfb_uops_a_q          <= '0;
      tfb_spe_summary_q     <= '0;
      cnt_tfb_auto_commit_o <= 32'd0;
    end else if (be_redirect_i || predec_redirect_i || fence_i_i) begin
      tfb_pending_q <= 1'b0;
    end else begin
      if (tc_fill_commit_o) begin
        cnt_tfb_auto_commit_o <= cnt_tfb_auto_commit_o + 32'd1;
      end

      if (tc_fill_start_o && (dec_valid_cnt >= 5'd2 || (|dec_br_mask))) begin
        tfb_pending_q     <= 1'b1;
        tfb_pc_w_q        <= l1i_resp_pc_w_i;
        tfb_br_dir_q      <= l1i_resp_ckpt_i.pred_dir;
        tfb_br_mask_q     <= dec_br_mask;
        tfb_cnt_m1_q      <= dec_valid_cnt - 5'd1;
        tfb_uops_a_q      <= dec_uop;
        tfb_spe_summary_q <= {dec_slt_rd_mask, dec_load_rd_mask, dec_call_valid, dec_ret_valid};
      end else begin
        tfb_pending_q <= 1'b0;
      end
    end
  end

  // ===========================================================================
  // 3. 64-Entry Dual-Path Instruction Buffer (IB) -> 8-Wide Dispatch
  // ===========================================================================
  typedef struct packed {
    logic [UOP_W-1:0]          uop;
    logic [RVI_WORD_PC_W-1:0]  pc_w;
    logic [5:0]                ftq_idx;
    logic                      exc;
    logic [3:0]                exc_cause;
  } ib_entry_t;

  ib_entry_t ib_mem [0:IB_DEPTH-1];
  logic [IB_PTR_W:0] ib_wr_ptr_q;
  logic [IB_PTR_W:0] ib_rd_ptr_q;

  logic [IB_PTR_W:0] ib_count;
  assign ib_count         = ib_wr_ptr_q - ib_rd_ptr_q;
  assign ib_almost_full_o = (ib_count >= (IB_DEPTH[IB_PTR_W:0] - 7'd24)); // Reserve space for 16-uop burst

  // Select active enqueue source (TC Hit 12c > L1I Decode 13c)
  logic                   enq_active;
  logic [4:0]             enq_cnt;
  logic [15:0][UOP_W-1:0] enq_uops;
  logic [RVI_WORD_PC_W-1:0] enq_base_pc_w;
  logic [5:0]             enq_ftq_idx;
  logic [15:0]            enq_exc;
  logic [3:0]             enq_exc_cause;

  always_comb begin
    enq_active    = 1'b0;
    enq_cnt       = 5'd0;
    enq_uops      = '0;
    enq_base_pc_w = '0;
    enq_ftq_idx   = 6'd0;
    enq_exc       = '0;
    enq_exc_cause = 4'd0;

    if (tc_resp_valid_i && tc_hit_i) begin
      enq_active    = 1'b1;
      enq_cnt       = (tc_uop_cnt_m1_i < 5'd16) ? (tc_uop_cnt_m1_i + 5'd1) : 5'd16;
      enq_uops      = tc_uops_a_i;
      enq_base_pc_w = tc_pc_w_i;
      enq_ftq_idx   = tc_ftq_idx_i;
    end else if (l1i_resp_valid_i) begin
      enq_active    = 1'b1;
      enq_cnt       = l1i_page_fault_i ? 5'd1 : dec_valid_cnt;
      enq_uops      = dec_uop;
      enq_base_pc_w = l1i_resp_pc_w_i;
      enq_ftq_idx   = l1i_resp_ftq_idx_i;
      enq_exc       = l1i_page_fault_i ? 16'h0001 : dec_illegal;
      enq_exc_cause = l1i_page_fault_i ? 4'd12 : 4'd2; // 12=InstPageFault, 2=IllegalInsn
    end
  end

  // 8-Wide Dispatch Readout
  logic [3:0] disp_cnt_comb;
  always_comb begin
    disp_cnt_comb = 4'd0;
    for (int d = 0; d < DISP_WIDTH; d++) begin
      logic [IB_PTR_W-1:0] ridx;
      ridx = ib_rd_ptr_q[IB_PTR_W-1:0] + d[IB_PTR_W-1:0];
      if (d[IB_PTR_W:0] < ib_count) begin
        disp_valid_o[d]     = 1'b1;
        disp_uop_o[d]       = ib_mem[ridx].uop;
        disp_pc_w_o[d]      = ib_mem[ridx].pc_w;
        disp_ftq_idx_o[d]   = ib_mem[ridx].ftq_idx;
        disp_exc_o[d]       = ib_mem[ridx].exc;
        disp_exc_cause_o[d] = ib_mem[ridx].exc_cause;
        disp_cnt_comb       = disp_cnt_comb + 4'd1;
      end else begin
        disp_valid_o[d]     = 1'b0;
        disp_uop_o[d]       = '0;
        disp_pc_w_o[d]      = '0;
        disp_ftq_idx_o[d]   = '0;
        disp_exc_o[d]       = 1'b0;
        disp_exc_cause_o[d] = '0;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ib_wr_ptr_q     <= '0;
      ib_rd_ptr_q     <= '0;
      cnt_dec_uops_o  <= 32'd0;
      cnt_disp_uops_o <= 32'd0;
      for (int i = 0; i < IB_DEPTH; i++) begin
        ib_mem[i] <= '0;
      end
    end else if (be_redirect_i || predec_redirect_i) begin
      ib_wr_ptr_q <= '0;
      ib_rd_ptr_q <= '0;
    end else begin
      // Enqueue up to 16 decoded/TC uops
      if (enq_active && ((IB_DEPTH[IB_PTR_W:0] - ib_count) >= {2'b0, enq_cnt})) begin
        for (int k = 0; k < 16; k++) begin
          if (k[4:0] < enq_cnt) begin
            logic [IB_PTR_W-1:0] widx;
            widx = ib_wr_ptr_q[IB_PTR_W-1:0] + k[IB_PTR_W-1:0];
            ib_mem[widx].uop       <= enq_uops[k];
            ib_mem[widx].pc_w      <= enq_base_pc_w + {{(RVI_WORD_PC_W-5){1'b0}}, k[4:0]};
            ib_mem[widx].ftq_idx   <= enq_ftq_idx;
            ib_mem[widx].exc       <= enq_exc[k];
            ib_mem[widx].exc_cause <= enq_exc_cause;
          end
        end
        ib_wr_ptr_q    <= ib_wr_ptr_q + {2'b0, enq_cnt};
        cnt_dec_uops_o <= cnt_dec_uops_o + {27'd0, enq_cnt};
      end

      // Dequeue up to 8 uops when Rename/ROB is ready
      if (disp_ready_i && (disp_cnt_comb != 4'd0)) begin
        ib_rd_ptr_q     <= ib_rd_ptr_q + {3'b0, disp_cnt_comb};
        cnt_disp_uops_o <= cnt_disp_uops_o + {28'd0, disp_cnt_comb};
      end
    end
  end

endmodule : rvi_decode_tfb_ib
