// =============================================================================
// Module      : semantage_sram_1rw
// Description : Technology-independent synchronous 1RW single-port SRAM wrapper
//               with bit/sub-word write enable and optional read-priority port
//               arbitration. Replace behavioral array with foundry SRAM macro
//               (e.g., TSMC N5/N3 1RW compiler instance) during physical synth.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_sram_1rw #(
  parameter int unsigned DEPTH      = 1024,
  parameter int unsigned DATA_WIDTH = 32,
  parameter int unsigned ADDR_WIDTH = $clog2(DEPTH)
) (
  input  logic                  clk,
  input  logic                  rst_n,
  // Chip enable & Read/Write control
  input  logic                  ce_i,      // Active-high chip enable
  input  logic                  we_i,      // 1 = Write, 0 = Read
  input  logic [ADDR_WIDTH-1:0] addr_i,
  input  logic [DATA_WIDTH-1:0] wdata_i,
  input  logic [DATA_WIDTH-1:0] wmask_i,   // Bit-level write mask (1=write)
  output logic [DATA_WIDTH-1:0] rdata_o
);

  // Behavioral SRAM array (synthesizes to BRAM on FPGA; swap with foundry macro for ASIC)
  logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];
  logic [DATA_WIDTH-1:0] rdata_q;

  // Synchronous 1-cycle read / bit-masked write
  always_ff @(posedge clk) begin
    if (ce_i) begin
      if (we_i) begin
        for (int unsigned b = 0; b < DATA_WIDTH; b++) begin
          if (wmask_i[b]) begin
            mem[addr_i][b] <= wdata_i[b];
          end
        end
      end else begin
        rdata_q <= mem[addr_i];
      end
    end
  end

  assign rdata_o = rdata_q;

  // Optional simulation initialization (non-synthesizable guard)
`ifndef SYNTHESIS
  initial begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      mem[i] = '0;
    end
    rdata_q = '0;
  end
`endif

endmodule : semantage_sram_1rw
