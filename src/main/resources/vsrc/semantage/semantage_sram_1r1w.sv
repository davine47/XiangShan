// =============================================================================
// Module      : semantage_sram_1r1w
// Description : Technology-independent synchronous 1R1W two-port SRAM wrapper
//               with bit-level write mask and deterministic write-to-read
//               same-address forwarding (bypass) for zero-stall 3.0 GHz BPU
//               arrays (e.g., 512x28b S1 Mini-TAGE banks).
//               Swap behavioral array with foundry 1R1W SRAM compiler macro
//               (e.g., TSMC N5/N3 1R1W RF/SRAM) during physical synthesis.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_sram_1r1w #(
  parameter int unsigned DEPTH       = 512,
  parameter int unsigned DATA_WIDTH  = 28,
  parameter bit          FWD_ON_COLL = 1'b1,
  parameter int unsigned ADDR_WIDTH  = $clog2(DEPTH)
) (
  input  logic                  clk,
  input  logic                  rst_n,
  // Read Port (S0 -> S1 synchronous 1-cycle latency)
  input  logic                  re_i,
  input  logic [ADDR_WIDTH-1:0] raddr_i,
  output logic [DATA_WIDTH-1:0] rdata_o,
  // Write Port (S3 / Commit update)
  input  logic                  we_i,
  input  logic [ADDR_WIDTH-1:0] waddr_i,
  input  logic [DATA_WIDTH-1:0] wdata_i,
  input  logic [DATA_WIDTH-1:0] wmask_i
);

  logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];
  logic [DATA_WIDTH-1:0] rdata_q;

  // Same-cycle read/write collision bypass registers
  logic                  coll_q;
  logic [DATA_WIDTH-1:0] fwd_data_q;
  logic [DATA_WIDTH-1:0] fwd_mask_q;

  // Synchronous Write Port
  always_ff @(posedge clk) begin
    if (we_i) begin
      for (int unsigned b = 0; b < DATA_WIDTH; b++) begin
        if (wmask_i[b]) begin
          mem[waddr_i][b] <= wdata_i[b];
        end
      end
    end
  end

  // Synchronous Read Port + Collision Bypass Latch
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rdata_q    <= '0;
      coll_q     <= 1'b0;
      fwd_data_q <= '0;
      fwd_mask_q <= '0;
    end else if (re_i) begin
      rdata_q <= mem[raddr_i];
      if (FWD_ON_COLL && we_i && (raddr_i == waddr_i)) begin
        coll_q     <= 1'b1;
        fwd_data_q <= wdata_i;
        fwd_mask_q <= wmask_i;
      end else begin
        coll_q     <= 1'b0;
        fwd_data_q <= '0;
        fwd_mask_q <= '0;
      end
    end else begin
      coll_q <= 1'b0;
    end
  end

  // Bit-level Read/Write Forwarding Mux
  always_comb begin
    if (FWD_ON_COLL && coll_q) begin
      rdata_o = (rdata_q & ~fwd_mask_q) | (fwd_data_q & fwd_mask_q);
    end else begin
      rdata_o = rdata_q;
    end
  end

`ifndef SYNTHESIS
  initial begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      mem[i] = '0;
    end
  end
`endif

endmodule : semantage_sram_1r1w
