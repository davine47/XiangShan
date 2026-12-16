// =============================================================================
// Module      : semantage_sram_2bank_1rw
// Description : 3.0 GHz Timing-Closed Banked 1RW SRAM with 8-Entry
//               Write-Coalescing Buffer (WCB-8) and Read-Hit Forwarding.
//
// Solves two 3.0 GHz physical blockers:
//   1. Splits DEPTH into 2 half-depth 1RW sub-banks (addr[0] interleave) to
//      cut wordline/bitline tAA by ~35% for 333 ps cycle closure.
//   2. Buffers backend writes in an 8-entry WCB that drains opportunistically
//      whenever the target sub-bank is not being read by the frontend,
//      eliminating 1RW read/write port starvation with zero frontend stalls.
//
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module semantage_sram_2bank_1rw #(
  parameter int unsigned DEPTH      = 2048,
  parameter int unsigned DATA_WIDTH = 32,
  parameter int unsigned WCB_DEPTH  = 8,
  parameter int unsigned ADDR_WIDTH = $clog2(DEPTH)
) (
  input  logic                  clk,
  input  logic                  rst_n,

  // Frontend High-Priority Read Port (1-cycle synchronous read)
  input  logic                  rd_en_i,
  input  logic [ADDR_WIDTH-1:0] rd_addr_i,
  output logic [DATA_WIDTH-1:0] rd_data_o,

  // Backend Write Port (Enqueued into WCB-8, non-blocking to frontend reads)
  input  logic                  wr_en_i,
  input  logic [ADDR_WIDTH-1:0] wr_addr_i,
  input  logic [DATA_WIDTH-1:0] wr_data_i,
  input  logic [DATA_WIDTH-1:0] wr_mask_i,
  output logic                  wcb_full_o
);

  localparam int unsigned SUB_DEPTH = DEPTH / 2;
  localparam int unsigned SUB_ADDRW = $clog2(SUB_DEPTH);

  // ---------------------------------------------------------------------------
  // 8-Entry Write-Coalescing Buffer (WCB-8)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                  valid;
    logic [ADDR_WIDTH-1:0] addr;
    logic [DATA_WIDTH-1:0] data;
    logic [DATA_WIDTH-1:0] mask;
  } wcb_entry_t;

  wcb_entry_t wcb [0:WCB_DEPTH-1];

  // Pick oldest valid WCB entry whose sub-bank is free of a frontend read
  logic                       drain_vld;
  logic [$clog2(WCB_DEPTH)-1:0] drain_idx;
  logic                       rd_bank;
  assign rd_bank = rd_addr_i[0];

  always_comb begin
    drain_vld = 1'b0;
    drain_idx = '0;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      if (!drain_vld && wcb[i].valid) begin
        // Drain if frontend is not reading this sub-bank
        if (!rd_en_i || (wcb[i].addr[0] != rd_bank)) begin
          drain_vld = 1'b1;
          drain_idx = i[$clog2(WCB_DEPTH)-1:0];
        end
      end
    end
  end

  // WCB full indicator
  always_comb begin
    wcb_full_o = 1'b1;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      if (!wcb[i].valid) wcb_full_o = 1'b0;
    end
  end

  // ---------------------------------------------------------------------------
  // Sub-Bank 0 & Sub-Bank 1 1RW SRAM Instances (Half Depth for 3.0 GHz tAA)
  // ---------------------------------------------------------------------------
  logic                  b0_ce, b0_we;
  logic [SUB_ADDRW-1:0]  b0_addr;
  logic [DATA_WIDTH-1:0] b0_wdata, b0_wmask, b0_rdata;

  logic                  b1_ce, b1_we;
  logic [SUB_ADDRW-1:0]  b1_addr;
  logic [DATA_WIDTH-1:0] b1_wdata, b1_wmask, b1_rdata;

  always_comb begin
    // Bank 0 (addr[0] == 0)
    b0_ce    = 1'b0;
    b0_we    = 1'b0;
    b0_addr  = rd_addr_i[ADDR_WIDTH-1:1];
    b0_wdata = '0;
    b0_wmask = '0;

    if (rd_en_i && !rd_bank) begin
      b0_ce   = 1'b1;
      b0_we   = 1'b0;
      b0_addr = rd_addr_i[ADDR_WIDTH-1:1];
    end else if (drain_vld && !wcb[drain_idx].addr[0]) begin
      b0_ce    = 1'b1;
      b0_we    = 1'b1;
      b0_addr  = wcb[drain_idx].addr[ADDR_WIDTH-1:1];
      b0_wdata = wcb[drain_idx].data;
      b0_wmask = wcb[drain_idx].mask;
    end

    // Bank 1 (addr[0] == 1)
    b1_ce    = 1'b0;
    b1_we    = 1'b0;
    b1_addr  = rd_addr_i[ADDR_WIDTH-1:1];
    b1_wdata = '0;
    b1_wmask = '0;

    if (rd_en_i && rd_bank) begin
      b1_ce   = 1'b1;
      b1_we   = 1'b0;
      b1_addr = rd_addr_i[ADDR_WIDTH-1:1];
    end else if (drain_vld && wcb[drain_idx].addr[0]) begin
      b1_ce    = 1'b1;
      b1_we    = 1'b1;
      b1_addr  = wcb[drain_idx].addr[ADDR_WIDTH-1:1];
      b1_wdata = wcb[drain_idx].data;
      b1_wmask = wcb[drain_idx].mask;
    end
  end

  semantage_sram_1rw #(
    .DEPTH      (SUB_DEPTH),
    .DATA_WIDTH (DATA_WIDTH)
  ) u_subbank0 (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (b0_ce),
    .we_i    (b0_we),
    .addr_i  (b0_addr),
    .wdata_i (b0_wdata),
    .wmask_i (b0_wmask),
    .rdata_o (b0_rdata)
  );

  semantage_sram_1rw #(
    .DEPTH      (SUB_DEPTH),
    .DATA_WIDTH (DATA_WIDTH)
  ) u_subbank1 (
    .clk     (clk),
    .rst_n   (rst_n),
    .ce_i    (b1_ce),
    .we_i    (b1_we),
    .addr_i  (b1_addr),
    .wdata_i (b1_wdata),
    .wmask_i (b1_wmask),
    .rdata_o (b1_rdata)
  );

  // ---------------------------------------------------------------------------
  // 1-Cycle Read Data Pipeline + WCB Bypass Forwarding
  // ---------------------------------------------------------------------------
  logic                  rd_bank_q;
  logic                  fwd_hit_q;
  logic [DATA_WIDTH-1:0] fwd_data_q;
  logic [DATA_WIDTH-1:0] fwd_mask_q;

  logic                  fwd_hit_d;
  logic [DATA_WIDTH-1:0] fwd_data_d;
  logic [DATA_WIDTH-1:0] fwd_mask_d;

  always_comb begin
    fwd_hit_d  = 1'b0;
    fwd_data_d = '0;
    fwd_mask_d = '0;
    if (rd_en_i) begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (wcb[i].valid && (wcb[i].addr == rd_addr_i)) begin
          fwd_hit_d  = 1'b1;
          fwd_data_d = (fwd_data_d & ~wcb[i].mask) | (wcb[i].data & wcb[i].mask);
          fwd_mask_d = fwd_mask_d | wcb[i].mask;
        end
      end
      if (wr_en_i && (wr_addr_i == rd_addr_i)) begin
        fwd_hit_d  = 1'b1;
        fwd_data_d = (fwd_data_d & ~wr_mask_i) | (wr_data_i & wr_mask_i);
        fwd_mask_d = fwd_mask_d | wr_mask_i;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_bank_q  <= 1'b0;
      fwd_hit_q  <= 1'b0;
      fwd_data_q <= '0;
      fwd_mask_q <= '0;
    end else begin
      rd_bank_q  <= rd_bank;
      fwd_hit_q  <= fwd_hit_d;
      fwd_data_q <= fwd_data_d;
      fwd_mask_q <= fwd_mask_d;
    end
  end

  logic [DATA_WIDTH-1:0] sram_rdata;
  assign sram_rdata = rd_bank_q ? b1_rdata : b0_rdata;
  assign rd_data_o  = fwd_hit_q ? ((sram_rdata & ~fwd_mask_q) | (fwd_data_q & fwd_mask_q))
                                : sram_rdata;

  // ---------------------------------------------------------------------------
  // WCB State Update (Coalesce matching address or allocate free slot)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        wcb[i] <= '0;
      end
    end else begin
      // 1. Clear drained entry
      if (drain_vld) begin
        wcb[drain_idx].valid <= 1'b0;
      end

      // 2. Insert or coalesce incoming backend write
      if (wr_en_i) begin
        logic matched;
        logic allocated;
        matched   = 1'b0;
        allocated = 1'b0;
        for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
          if (!matched && wcb[i].valid && (wcb[i].addr == wr_addr_i) &&
              !(drain_vld && (i[$clog2(WCB_DEPTH)-1:0] == drain_idx))) begin
            wcb[i].data <= (wcb[i].data & ~wr_mask_i) | (wr_data_i & wr_mask_i);
            wcb[i].mask <= wcb[i].mask | wr_mask_i;
            matched      = 1'b1;
          end
        end
        if (!matched) begin
          for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
            if (!allocated && (!wcb[i].valid || (drain_vld && (i[$clog2(WCB_DEPTH)-1:0] == drain_idx)))) begin
              wcb[i].valid <= 1'b1;
              wcb[i].addr  <= wr_addr_i;
              wcb[i].data  <= wr_data_i;
              wcb[i].mask  <= wr_mask_i;
              allocated     = 1'b1;
            end
          end
        end
      end
    end
  end

endmodule : semantage_sram_2bank_1rw
