// =============================================================================
// Module      : uftb_512_rvi
// Description : Zero-Bubble S1 uFTB-512 (256 Sets x 2 Ways) for MTP-3T-TC-3G+
//               Pure 32-bit RVI Granularity (pc_w = pc[63:2], zero is_rvc,
//               32I/6C macro-block, pure 4B-word fallthrough addition).
//               Runs strictly in parallel with 3.5 KiB s1_minitage in S0->S1.
// Standard    : SystemVerilog-2012/2017 (Synthesizable)
// =============================================================================

module uftb_512_rvi
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned UFTB_SETS      = 256,
  parameter int unsigned UFTB_WAYS      = 2,
  parameter int unsigned UFTB_SET_W     = $clog2(UFTB_SETS), // 8 bits
  parameter int unsigned UFTB_TAG_W     = 18,
  parameter bit          S1_FWD_ON_COLL = 1'b1               // Set 0 for 3.0GHz RF sign-off
) (
  input  logic                       clk,
  input  logic                       rst_n,

  // S0 Lookup Request (Pure 32-bit RVI Word PC[63:2])
  input  logic                       s0_valid_i,
  input  logic                       s0_stall_i,
  input  logic [RVI_WORD_PC_W-1:0]   s0_pc_w_i,

  // S1 Outputs (Parallel with s1_minitage)
  output logic                       s1_valid_o,
  output logic                       s1_hit_o,
  output logic [BLK_MAX_SLOTS-1:0]   s1_slot_mask_o,
  output logic [BLK_MAX_SLOTS-1:0]   s1_base_dir_o,    // Fed to s1_minitage as base bimodal
  output logic [RVI_WORD_PC_W-1:0]   s1_taken_tgt_w_o, // Dominant taken target PC[63:2]
  output logic [RVI_WORD_PC_W-1:0]   s1_fallthru_w_o,  // Pure RVI pc_w + len + 1

  // Training / Allocation Port (from S2/S3/Commit)
  input  logic                       upd_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]   upd_pc_w_i,
  input  logic [BLK_MAX_SLOTS-1:0]   upd_slot_mask_i,
  input  logic [BLK_MAX_SLOTS-1:0]   upd_dom_mask_i,
  input  logic [RVI_WORD_PC_W-1:0]   upd_taken_tgt_w_i,
  input  logic [BLK_INST_IDX_W-1:0]  upd_len_m1_i      // 0..31 -> 1..32 RVI insns
);

  typedef struct packed {
    logic                       valid;
    logic [UFTB_TAG_W-1:0]      tag;
    logic [BLK_MAX_SLOTS-1:0]   slot_mask;
    logic [BLK_MAX_SLOTS-1:0]   dom_mask;
    logic [BLK_INST_IDX_W-1:0]  len_m1;
    logic [RVI_WORD_PC_W-1:0]   taken_tgt_w;
  } uftb_entry_t;

  localparam int unsigned UFTB_ENTRY_W = $bits(uftb_entry_t);

  function automatic logic [UFTB_SET_W-1:0] calc_set(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[UFTB_SET_W-1:0] ^ pc_w[2*UFTB_SET_W-1:UFTB_SET_W];
  endfunction

  function automatic logic [UFTB_TAG_W-1:0] calc_tag(input logic [RVI_WORD_PC_W-1:0] pc_w);
    return pc_w[UFTB_SET_W+UFTB_TAG_W-1:UFTB_SET_W];
  endfunction

  // S0 -> S1 Pipeline
  logic [UFTB_SET_W-1:0]    s0_set;
  logic [UFTB_TAG_W-1:0]    s0_tag;
  logic                     s1_valid_q;
  logic [UFTB_SET_W-1:0]    s1_set_q;
  logic [UFTB_TAG_W-1:0]    s1_tag_q;
  logic [RVI_WORD_PC_W-1:0] s1_pc_w_q;

  // 1-bit PLRU per set
  logic [UFTB_SETS-1:0]     plru_q;

  assign s0_set = calc_set(s0_pc_w_i);
  assign s0_tag = calc_tag(s0_pc_w_i);

  // Update write control
  logic [UFTB_SET_W-1:0] upd_set;
  logic                  upd_way;
  uftb_entry_t           upd_entry;

  always_comb begin
    upd_set               = calc_set(upd_pc_w_i);
    upd_way               = plru_q[upd_set];
    upd_entry.valid       = 1'b1;
    upd_entry.tag         = calc_tag(upd_pc_w_i);
    upd_entry.slot_mask   = upd_slot_mask_i;
    upd_entry.dom_mask    = upd_dom_mask_i;
    upd_entry.len_m1      = upd_len_m1_i;
    upd_entry.taken_tgt_w = upd_taken_tgt_w_i;
  end

  // 2-Way 1R1W SRAM / High-Speed RF Array
  logic [UFTB_ENTRY_W-1:0] s1_rdata [0:UFTB_WAYS-1];
  uftb_entry_t             s1_way   [0:UFTB_WAYS-1];

  genvar w;
  generate
    for (w = 0; w < UFTB_WAYS; w++) begin : gen_uftb_ways
      semantage_sram_1r1w #(
        .DEPTH       (UFTB_SETS),
        .DATA_WIDTH  (UFTB_ENTRY_W),
        .FWD_ON_COLL (S1_FWD_ON_COLL)
      ) u_uftb_sram (
        .clk     (clk),
        .rst_n   (rst_n),
        .re_i    (s0_valid_i && !s0_stall_i),
        .raddr_i (s0_set),
        .rdata_o (s1_rdata[w]),
        .we_i    (upd_valid_i && (upd_way == w[0])),
        .waddr_i (upd_set),
        .wdata_i (upd_entry),
        .wmask_i ({UFTB_ENTRY_W{1'b1}})
      );
      assign s1_way[w] = uftb_entry_t'(s1_rdata[w]);
    end
  endgenerate

  // S1 Hit & Output Selection
  logic hit0, hit1;
  always_comb begin
    hit0       = s1_valid_q && s1_way[0].valid && (s1_way[0].tag == s1_tag_q);
    hit1       = s1_valid_q && s1_way[1].valid && (s1_way[1].tag == s1_tag_q);
    s1_valid_o = s1_valid_q;
    s1_hit_o   = hit0 || hit1;

    if (hit0) begin
      s1_slot_mask_o   = s1_way[0].slot_mask;
      s1_base_dir_o    = s1_way[0].dom_mask;
      s1_taken_tgt_w_o = s1_way[0].taken_tgt_w;
      s1_fallthru_w_o  = s1_pc_w_q + {{(RVI_WORD_PC_W-BLK_INST_IDX_W){1'b0}}, s1_way[0].len_m1} + 62'd1;
    end else if (hit1) begin
      s1_slot_mask_o   = s1_way[1].slot_mask;
      s1_base_dir_o    = s1_way[1].dom_mask;
      s1_taken_tgt_w_o = s1_way[1].taken_tgt_w;
      s1_fallthru_w_o  = s1_pc_w_q + {{(RVI_WORD_PC_W-BLK_INST_IDX_W){1'b0}}, s1_way[1].len_m1} + 62'd1;
    end else begin
      // Miss fallback: 16 pure-RVI instructions (1 full 64B cache line)
      s1_slot_mask_o   = '0;
      s1_base_dir_o    = '0;
      s1_taken_tgt_w_o = s1_pc_w_q + 62'd16;
      s1_fallthru_w_o  = s1_pc_w_q + 62'd16;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid_q <= 1'b0;
      s1_set_q   <= '0;
      s1_tag_q   <= '0;
      s1_pc_w_q  <= '0;
      plru_q     <= '0;
    end else begin
      if (!s0_stall_i) begin
        s1_valid_q <= s0_valid_i;
        s1_set_q   <= s0_set;
        s1_tag_q   <= s0_tag;
        s1_pc_w_q  <= s0_pc_w_i;
        if (hit0) begin
          plru_q[s1_set_q] <= 1'b1;
        end else if (hit1) begin
          plru_q[s1_set_q] <= 1'b0;
        end
      end
      if (upd_valid_i) begin
        plru_q[upd_set] <= ~upd_way;
      end
    end
  end

endmodule : uftb_512_rvi
