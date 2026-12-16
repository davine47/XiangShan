// =============================================================================
// Module      : semantage_mtp_arbiter
// Description : Pure Combinational S2 Multi-Taken Fetch-Block Sealer & Arbiter.
//               Enforces MPC-TwigNet At-Least 2-Taken semantics:
//                 - Scans up to MAX_COND = 4 parallel micro-branch slots
//                 - Locates 1st Taken (taken0) and 2nd Taken (taken1) in <5 levels
//                 - Seals fetch block at 2nd Taken (EXIT_2TAKEN) or Far/Indirect
//                   exit, masking out downstream slots cleanly
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_mtp_arbiter
  import semantage_mtp_pkg::*;
(
  input  logic           s2_valid_i,
  input  logic [3:0]     slot_valid_i,
  input  logic [3:0]     slot_dir_i,
  input  logic [3:0]     slot_is_far_or_ind_i,

  output logic [3:0]     masked_dir_o,
  output logic [1:0]     taken_cnt_o,
  output logic           taken0_valid_o,
  output logic [1:0]     taken0_slot_o,
  output logic           taken1_valid_o,
  output logic [1:0]     taken1_slot_o,
  output logic [1:0]     seal_slot_o,
  output mtp_exit_type_e seal_exit_type_o
);

  always_comb begin
    logic       sealed;
    logic [1:0] tcnt;

    masked_dir_o     = 4'b0000;
    taken_cnt_o      = 2'd0;
    taken0_valid_o   = 1'b0;
    taken0_slot_o    = 2'd0;
    taken1_valid_o   = 1'b0;
    taken1_slot_o    = 2'd0;
    seal_slot_o      = 2'd0;
    seal_exit_type_o = EXIT_SPAN_OR_COND;

    sealed = 1'b0;
    tcnt   = 2'd0;

    if (s2_valid_i) begin
      for (int unsigned s = 0; s < MAX_COND; s++) begin
        if (!sealed && slot_valid_i[s]) begin
          seal_slot_o = 2'(s);

          // Check far/indirect early seal
          if (slot_is_far_or_ind_i[s]) begin
            if (slot_dir_i[s]) begin
              masked_dir_o[s] = 1'b1;
              if (tcnt == 2'd0) begin
                taken0_valid_o = 1'b1;
                taken0_slot_o  = 2'(s);
                tcnt           = 2'd1;
              end else begin
                taken1_valid_o = 1'b1;
                taken1_slot_o  = 2'(s);
                tcnt           = 2'd2;
              end
            end
            seal_exit_type_o = EXIT_IND_OR_RET;
            sealed           = 1'b1;
          end else if (slot_dir_i[s]) begin
            masked_dir_o[s] = 1'b1;
            if (tcnt == 2'd0) begin
              taken0_valid_o = 1'b1;
              taken0_slot_o  = 2'(s);
              tcnt           = 2'd1;
            end else begin
              // 2nd Taken hit -> Seal Macro-Block cleanly (At-Least 2-Taken!)
              taken1_valid_o   = 1'b1;
              taken1_slot_o    = 2'(s);
              tcnt             = 2'd2;
              seal_exit_type_o = EXIT_2TAKEN;
              sealed           = 1'b1;
            end
          end
        end
      end
      taken_cnt_o = tcnt;
    end
  end

endmodule : semantage_mtp_arbiter
