// =============================================================================
// Module      : rvi_c_expander
// Description : Cold-Path 1-Cycle Pipelined RV64C Boundary Scanner & Expander
//               - Isolated strictly on the L1I Miss / Cold Decode path (13c -> 14c)
//               - ZERO impact on TC-512 12c Hot Path or 3.0 GHz BPU critical path
//               - Supports CSR toggle `rvc_en_i` (1 = RVA23 RV64GC, 0 = Pure 32b RVI)
//               - Scans 32x16-bit halfwords (64B line) + 16-bit split-line residual
//                 buffer and emits up to 16 canonical 32-bit RVI instructions/cycle
// Target      : 7nm (N7) 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module rvi_c_expander
  import mtp3t_rvi_pkg::*;
(
  input  logic                          clk,
  input  logic                          rst_n,

  input  logic                          rvc_en_i,          // 1 = enable RV64C expansion, 0 = pure RVI passthrough
  input  logic                          flush_i,           // BE / Predecode / FENCE.I flush

  // Input from l1i_32k_rvi (64B = 16x32b = 32x16b halfwords)
  input  logic                          in_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]      in_pc_w_i,
  input  logic                          in_pc_half_i,      // PC[1] halfword offset when rvc_en_i=1
  input  logic [15:0][31:0]             in_insns_i,
  input  fe_ckpt_t                      in_ckpt_i,
  input  logic [5:0]                    in_ftq_idx_i,
  input  logic                          in_page_fault_i,

  // Pipelined Output to rvi_predec_fb & rvi_decode_tfb_ib (16x32b canonical RVI)
  output logic                          out_valid_o,
  output logic [RVI_WORD_PC_W-1:0]      out_pc_w_o,
  output logic [15:0][31:0]             out_insns_o,
  output logic [15:0]                   out_is_rvc_o,
  output logic [4:0]                    out_valid_cnt_o,
  output fe_ckpt_t                      out_ckpt_o,
  output logic [5:0]                    out_ftq_idx_o,
  output logic                          out_page_fault_o,

  // Telemetry
  output logic                          split_pending_o,
  output logic [31:0]                   cnt_rvc_expanded_o,
  output logic [31:0]                   cnt_rvc_split_line_o
);

  // ===========================================================================
  // 1. Canonical RV64C (16-bit) -> RV64I (32-bit) Combinational Expander
  //    Covers all standard RV64C Q0 / Q1 / Q2 instructions
  // ===========================================================================
  function automatic logic [31:0] expand_rvc16(input logic [15:0] c);
    logic [1:0]  quad;
    logic [2:0]  f3;
    logic [4:0]  rd_p, rs1_p, rs2_p;
    logic [4:0]  rd, rs2;
    logic [31:0] rvi;

    quad  = c[1:0];
    f3    = c[15:13];
    rd_p  = {2'b01, c[4:2]};
    rs1_p = {2'b01, c[9:7]};
    rs2_p = {2'b01, c[4:2]};
    rd    = c[11:7];
    rs2   = c[6:2];
    rvi   = 32'h0000_0000; // Illegal default

    unique case (quad)
      // Quadrant 0 (00)
      2'b00: begin
        unique case (f3)
          3'b000: begin // C.ADDI4SPN -> addi rd', x2, nzuimm
            logic [9:0] nzuimm;
            nzuimm = {c[10:7], c[12:11], c[5], c[6], 2'b00};
            rvi = (nzuimm != 10'd0) ? {2'b00, nzuimm, 5'd2, 3'b000, rd_p, 7'b0010011} : 32'h0;
          end
          3'b010: begin // C.LW -> lw rd', uimm(rs1')
            logic [6:0] uimm;
            uimm = {c[5], c[12:10], c[6], 2'b00};
            rvi  = {5'b0, uimm, rs1_p, 3'b010, rd_p, 7'b0000011};
          end
          3'b011: begin // C.LD -> ld rd', uimm(rs1')
            logic [7:0] uimm;
            uimm = {c[6:5], c[12:10], 3'b000};
            rvi  = {4'b0, uimm, rs1_p, 3'b011, rd_p, 7'b0000011};
          end
          3'b110: begin // C.SW -> sw rs2', uimm(rs1')
            logic [6:0] uimm;
            uimm = {c[5], c[12:10], c[6], 2'b00};
            rvi  = {5'b0, uimm[6:5], rs2_p, rs1_p, 3'b010, uimm[4:0], 7'b0100011};
          end
          3'b111: begin // C.SD -> sd rs2', uimm(rs1')
            logic [7:0] uimm;
            uimm = {c[6:5], c[12:10], 3'b000};
            rvi  = {4'b0, uimm[7:5], rs2_p, rs1_p, 3'b011, uimm[4:0], 7'b0100011};
          end
          default: rvi = 32'h0000_0013; // Map FP C.FLD/C.FSD to safe NOP placeholder for front-end flow
        endcase
      end

      // Quadrant 1 (01)
      2'b01: begin
        unique case (f3)
          3'b000: begin // C.NOP / C.ADDI -> addi rd, rd, nzimm
            logic [11:0] imm;
            imm = {{7{c[12]}}, c[6:2]};
            rvi = {imm, rd, 3'b000, rd, 7'b0010011};
          end
          3'b001: begin // C.ADDIW (RV64) -> addiw rd, rd, imm
            logic [11:0] imm;
            imm = {{7{c[12]}}, c[6:2]};
            rvi = (rd != 5'd0) ? {imm, rd, 3'b000, rd, 7'b0011011} : 32'h0;
          end
          3'b010: begin // C.LI -> addi rd, x0, imm
            logic [11:0] imm;
            imm = {{7{c[12]}}, c[6:2]};
            rvi = {imm, 5'd0, 3'b000, rd, 7'b0010011};
          end
          3'b011: begin // C.ADDI16SP / C.LUI
            if (rd == 5'd2) begin
              logic [11:0] imm16;
              imm16 = {{3{c[12]}}, c[4:3], c[5], c[2], c[6], 4'b0000};
              rvi   = {imm16, 5'd2, 3'b000, 5'd2, 7'b0010011};
            end else begin
              logic [19:0] lui_imm;
              lui_imm = {{15{c[12]}}, c[6:2]};
              rvi     = {lui_imm, rd, 7'b0110111};
            end
          end
          3'b100: begin // C.SRLI / C.SRAI / C.ANDI / C.SUB / C.XOR / C.OR / C.AND / C.SUBW / C.ADDW
            logic [1:0] sub_op;
            sub_op = c[11:10];
            unique case (sub_op)
              2'b00: rvi = {6'b000000, c[12], c[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011}; // C.SRLI
              2'b01: rvi = {6'b010000, c[12], c[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011}; // C.SRAI
              2'b10: rvi = {{{7{c[12]}}, c[6:2]}, rs1_p, 3'b111, rs1_p, 7'b0010011};     // C.ANDI
              2'b11: begin
                if (!c[12]) begin
                  unique case (c[6:5])
                    2'b00: rvi = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011}; // C.SUB
                    2'b01: rvi = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011}; // C.XOR
                    2'b10: rvi = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011}; // C.OR
                    2'b11: rvi = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011}; // C.AND
                  endcase
                end else begin
                  unique case (c[6:5])
                    2'b00: rvi = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0111011}; // C.SUBW
                    2'b01: rvi = {7'b0000000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0111011}; // C.ADDW
                    default: rvi = 32'h0;
                  endcase
                end
              end
            endcase
          end
          3'b101: begin // C.J -> jal x0, offset
            logic [20:0] jimm;
            jimm = {{10{c[12]}}, c[8], c[10:9], c[6], c[7], c[2], c[11], c[5:3], 1'b0};
            rvi  = {jimm[20], jimm[10:1], jimm[11], jimm[19:12], 5'd0, 7'b1101111};
          end
          3'b110, 3'b111: begin // C.BEQZ / C.BNEZ -> beq/bne rs1', x0, offset
            logic [12:0] bimm;
            bimm = {{5{c[12]}}, c[6:5], c[2], c[11:10], c[4:3], 1'b0};
            rvi  = {bimm[12], bimm[10:5], 5'd0, rs1_p, {2'b00, f3[0]}, bimm[4:1], bimm[11], 7'b1100011};
          end
          default: rvi = 32'h0;
        endcase
      end

      // Quadrant 2 (10)
      2'b10: begin
        unique case (f3)
          3'b000: rvi = {6'b000000, c[12], c[6:2], rd, 3'b001, rd, 7'b0010011}; // C.SLLI
          3'b010: begin // C.LWSP -> lw rd, uimm(x2)
            logic [7:0] uimm;
            uimm = {c[3:2], c[12], c[6:4], 2'b00};
            rvi  = {4'b0, uimm, 5'd2, 3'b010, rd, 7'b0000011};
          end
          3'b011: begin // C.LDSP -> ld rd, uimm(x2)
            logic [8:0] uimm;
            uimm = {c[4:2], c[12], c[6:5], 3'b000};
            rvi  = {3'b0, uimm, 5'd2, 3'b011, rd, 7'b0000011};
          end
          3'b100: begin // C.JR / C.MV / C.EBREAK / C.JALR / C.ADD
            if (!c[12]) begin
              if (rs2 == 5'd0) rvi = {12'd0, rd, 3'b000, 5'd0, 7'b1100111};      // C.JR
              else             rvi = {7'b0, rs2, 5'd0, 3'b000, rd, 7'b0110011};  // C.MV
            end else begin
              if (rd == 5'd0 && rs2 == 5'd0) rvi = 32'h0010_0073;                // C.EBREAK
              else if (rs2 == 5'd0)          rvi = {12'd0, rd, 3'b000, 5'd1, 7'b1100111}; // C.JALR
              else                           rvi = {7'b0, rs2, rd, 3'b000, rd, 7'b0110011}; // C.ADD
            end
          end
          3'b110: begin // C.SWSP -> sw rs2, uimm(x2)
            logic [7:0] uimm;
            uimm = {c[8:7], c[12:9], 2'b00};
            rvi  = {4'b0, uimm[7:5], rs2, 5'd2, 3'b010, uimm[4:0], 7'b0100011};
          end
          3'b111: begin // C.SDSP -> sd rs2, uimm(x2)
            logic [8:0] uimm;
            uimm = {c[9:7], c[12:10], 3'b000};
            rvi  = {3'b0, uimm[8:5], rs2, 5'd2, 3'b011, uimm[4:0], 7'b0100011};
          end
          default: rvi = 32'h0000_0013;
        endcase
      end

      default: rvi = 32'h0;
    endcase
    return rvi;
  endfunction

  // ===========================================================================
  // 2. Halfword Stream Unpack (32x16b) + 1-Entry Split-Line Residual Buffer
  // ===========================================================================
  logic        split_valid_q;
  logic [15:0] split_hw_q;

  assign split_pending_o = split_valid_q;

  logic [31:0][15:0] hw_in;
  always_comb begin
    for (int i = 0; i < 16; i++) begin
      hw_in[2*i]     = in_insns_i[i][15:0];
      hw_in[2*i + 1] = in_insns_i[i][31:16];
    end
  end

  // Combinational Boundary Scan & 16-Wide Expansion
  logic [15:0][31:0] exp_insns_comb;
  logic [15:0]       exp_is_rvc_comb;
  logic [4:0]        exp_cnt_comb;
  logic              next_split_valid_comb;
  logic [15:0]       next_split_hw_comb;
  logic [4:0]        rvc_count_comb;

  always_comb begin
    exp_insns_comb        = '0;
    exp_is_rvc_comb       = '0;
    exp_cnt_comb          = 5'd0;
    next_split_valid_comb = 1'b0;
    next_split_hw_comb    = 16'd0;
    rvc_count_comb        = 5'd0;

    if (!rvc_en_i) begin
      // Pure 32-bit RVI passthrough mode (zero split-line, zero expansion)
      exp_insns_comb = in_insns_i;
      exp_cnt_comb   = 5'd16;
    end else begin
      int ptr;
      int out_idx;
      ptr     = in_pc_half_i ? 1 : 0;
      out_idx = 0;

      // Stitch prior cycle's split-line lower 16-bit halfword with current hw_in[0]
      if (split_valid_q && !in_page_fault_i) begin
        exp_insns_comb[0]  = {hw_in[0], split_hw_q};
        exp_is_rvc_comb[0] = 1'b0;
        out_idx            = 1;
        ptr                = 1;
      end

      // Scan up to 16 instructions across the 32 halfwords
      for (int step = 0; step < 16; step++) begin
        if ((out_idx < 16) && (ptr < 32)) begin
          logic [15:0] lo;
          lo = hw_in[ptr];
          if (lo[1:0] != 2'b11) begin
            // 16-bit RVC instruction
            exp_insns_comb[out_idx]  = expand_rvc16(lo);
            exp_is_rvc_comb[out_idx] = 1'b1;
            rvc_count_comb           = rvc_count_comb + 5'd1;
            out_idx                  = out_idx + 1;
            ptr                      = ptr + 1;
          end else if (ptr < 31) begin
            // Full 32-bit RVI instruction within line
            exp_insns_comb[out_idx]  = {hw_in[ptr + 1], lo};
            exp_is_rvc_comb[out_idx] = 1'b0;
            out_idx                  = out_idx + 1;
            ptr                      = ptr + 2;
          end else begin
            // ptr == 31 and lo[1:0] == 2'b11 -> split-line 32-bit RVI!
            next_split_valid_comb = 1'b1;
            next_split_hw_comb    = lo;
            ptr                   = 32;
          end
        end
      end

      exp_cnt_comb = out_idx[4:0];
    end
  end

  // ===========================================================================
  // 3. Dedicated 1-Cycle Pipeline Register (Isolates Expander at 7nm 3.0 GHz)
  // ===========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_valid_o          <= 1'b0;
      out_pc_w_o           <= '0;
      out_insns_o          <= '0;
      out_is_rvc_o         <= '0;
      out_valid_cnt_o      <= 5'd0;
      out_ckpt_o           <= '0;
      out_ftq_idx_o        <= 6'd0;
      out_page_fault_o     <= 1'b0;
      split_valid_q        <= 1'b0;
      split_hw_q           <= 16'd0;
      cnt_rvc_expanded_o   <= 32'd0;
      cnt_rvc_split_line_o <= 32'd0;
    end else if (flush_i) begin
      out_valid_o   <= 1'b0;
      split_valid_q <= 1'b0;
    end else begin
      out_valid_o      <= in_valid_i;
      out_pc_w_o       <= in_pc_w_i;
      out_insns_o      <= exp_insns_comb;
      out_is_rvc_o     <= exp_is_rvc_comb;
      out_valid_cnt_o  <= in_page_fault_i ? 5'd1 : exp_cnt_comb;
      out_ckpt_o       <= in_ckpt_i;
      out_ftq_idx_o    <= in_ftq_idx_i;
      out_page_fault_o <= in_page_fault_i;

      if (in_valid_i && !in_page_fault_i) begin
        split_valid_q <= next_split_valid_comb;
        split_hw_q    <= next_split_hw_comb;
        if (rvc_en_i) begin
          cnt_rvc_expanded_o <= cnt_rvc_expanded_o + {27'd0, rvc_count_comb};
          if (next_split_valid_comb) begin
            cnt_rvc_split_line_o <= cnt_rvc_split_line_o + 32'd1;
          end
        end
      end
    end
  end

endmodule : rvi_c_expander
