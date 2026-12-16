// =============================================================================
// Module      : semantage_gehl_bank
// Description : Parameterized N-table signed-counter GEHL bank for SPE
//               subsystems (PPU, CRCU, IFFU).
//               3-Cycle High-Frequency Pipeline:
//                 S0 : Folded history index generation & 1RW SRAM read launch
//                      (Read-priority over commit update; pending updates buffer)
//                 S1 : Synchronous 1RW SRAM read return & pipeline register
//                 S2 : Balanced signed adder tree (2*ctr + 1 bias convention)
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_gehl_bank
  import semantage_pkg::*;
#(
  parameter int unsigned NUM_TABLES  = 3,
  parameter int unsigned LOG_ENTRIES = 10,
  parameter int unsigned PERC_WIDTH  = 6,
  parameter int unsigned HIST_LEN_0  = 60,
  parameter int unsigned HIST_LEN_1  = 32,
  parameter int unsigned HIST_LEN_2  = 16
) (
  input  logic               clk,
  input  logic               rst_n,

  // S0 Prediction lookup
  input  logic               s0_valid_i,
  input  logic [63:0]        s0_pc_i,
  input  logic [63:0]        s0_hist_i,

  // Backend commit update
  input  logic               upd_valid_i,
  input  logic [63:0]        upd_pc_i,
  input  logic [63:0]        upd_hist_i,
  input  logic               upd_taken_i,

  // S2 Signed weighted sum output
  output logic               s2_valid_o,
  output logic signed [10:0] s2_sum_o
);

  localparam int unsigned DEPTH = (1 << LOG_ENTRIES);

  function automatic int unsigned get_hlen(input int unsigned idx);
    case (idx)
      0:       return HIST_LEN_0;
      1:       return HIST_LEN_1;
      default: return HIST_LEN_2;
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // 1-Entry Write-Buffer per Table for Read-Priority 1RW Port Arbitration
  // (Prevents S0 fetch reads from stalling on commit updates)
  // ---------------------------------------------------------------------------
  logic                   wb_valid_q;
  logic [63:0]            wb_pc_q;
  logic [63:0]            wb_hist_q;
  logic                   wb_taken_q;

  logic                   do_write;
  logic [63:0]            wr_pc;
  logic [63:0]            wr_hist;
  logic                   wr_taken;

  always_comb begin
    // Execute SRAM write only on cycles with no S0 prediction read
    if (!s0_valid_i && (wb_valid_q || upd_valid_i)) begin
      do_write = 1'b1;
      wr_pc    = wb_valid_q ? wb_pc_q    : upd_pc_i;
      wr_hist  = wb_valid_q ? wb_hist_q  : upd_hist_i;
      wr_taken = wb_valid_q ? wb_taken_q : upd_taken_i;
    end else begin
      do_write = 1'b0;
      wr_pc    = '0;
      wr_hist  = '0;
      wr_taken = 1'b0;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wb_valid_q <= 1'b0;
      wb_pc_q    <= '0;
      wb_hist_q  <= '0;
      wb_taken_q <= 1'b0;
    end else begin
      if (s0_valid_i && upd_valid_i) begin
        // Buffer commit update while S0 read owns 1RW port
        wb_valid_q <= 1'b1;
        wb_pc_q    <= upd_pc_i;
        wb_hist_q  <= upd_hist_i;
        wb_taken_q <= upd_taken_i;
      end else if (!s0_valid_i && wb_valid_q) begin
        // Drain write buffer; capture incoming update if simultaneously valid
        wb_valid_q <= upd_valid_i;
        wb_pc_q    <= upd_pc_i;
        wb_hist_q  <= upd_hist_i;
        wb_taken_q <= upd_taken_i;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Pipeline Control Registers (S0 -> S1 -> S2)
  // ---------------------------------------------------------------------------
  logic s1_valid_q, s2_valid_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q <= 1'b0;
      s2_valid_q <= 1'b0;
    end else begin
      s1_valid_q <= s0_valid_i;
      s2_valid_q <= s1_valid_q;
    end
  end

  // ---------------------------------------------------------------------------
  // Per-Table 1RW SRAM + Shadow RMW Update Logic
  // ---------------------------------------------------------------------------
  logic signed [PERC_WIDTH-1:0] s1_ctr_raw [0:NUM_TABLES-1];
  logic signed [PERC_WIDTH-1:0] s2_ctr_q   [0:NUM_TABLES-1];

  genvar t;
  generate
    for (t = 0; t < NUM_TABLES; t++) begin : gen_gehl_tbl
      localparam int unsigned HLEN = get_hlen(t);

      logic [LOG_ENTRIES-1:0] s0_idx, wr_idx, sram_addr;
      logic                   sram_ce, sram_we;
      logic [PERC_WIDTH-1:0]  sram_wdata, sram_rdata;
      logic signed [7:0]      upd_next_s;

      // Shadow read-only copy for 1-cycle RMW commit update without extra SRAM read
      // (In ASIC, replace with 2-cycle RMW FSM or dual-banked 1RW SRAM)
      logic signed [PERC_WIDTH-1:0] shadow_ctr_q [0:DEPTH-1];

      always_comb begin
        s0_idx     = gehl_fold_index(s0_pc_i, s0_hist_i, HLEN, LOG_ENTRIES);
        wr_idx     = gehl_fold_index(wr_pc,   wr_hist,   HLEN, LOG_ENTRIES);
        sram_ce    = s0_valid_i | do_write;
        sram_we    = do_write;
        sram_addr  = s0_valid_i ? s0_idx : wr_idx;
        upd_next_s = sat_update_s({{(8-PERC_WIDTH){shadow_ctr_q[wr_idx][PERC_WIDTH-1]}},
                                   shadow_ctr_q[wr_idx]}, wr_taken, PERC_WIDTH);
        sram_wdata = upd_next_s[PERC_WIDTH-1:0];
      end

      semantage_sram_1rw #(
        .DEPTH      (DEPTH),
        .DATA_WIDTH (PERC_WIDTH)
      ) u_gehl_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .ce_i    (sram_ce),
        .we_i    (sram_we),
        .addr_i  (sram_addr),
        .wdata_i (sram_wdata),
        .wmask_i ({PERC_WIDTH{1'b1}}),
        .rdata_o (sram_rdata)
      );

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          s2_ctr_q[t] <= '0;
        end else begin
          if (do_write) begin
            shadow_ctr_q[wr_idx] <= sram_wdata;
          end
          if (s1_valid_q) begin
            s2_ctr_q[t] <= signed'(sram_rdata);
          end
        end
      end

      assign s1_ctr_raw[t] = signed'(sram_rdata);

`ifndef SYNTHESIS
      initial begin
        for (int unsigned k = 0; k < DEPTH; k++) begin
          shadow_ctr_q[k] = (k[0] == 1'b0) ? -1 : 0;
        end
      end
`endif
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // S2 Balanced Signed Adder Tree: sum(2 * ctr[t] + 1)
  // ---------------------------------------------------------------------------
  logic signed [10:0] sum_comb;

  always_comb begin
    sum_comb = 11'sd0;
    for (int unsigned i = 0; i < NUM_TABLES; i++) begin
      sum_comb = sum_comb + ((11'(s2_ctr_q[i]) <<< 1) + 11'sd1);
    end
  end

  assign s2_valid_o = s2_valid_q;
  assign s2_sum_o   = sum_comb;

endmodule : semantage_gehl_bank
