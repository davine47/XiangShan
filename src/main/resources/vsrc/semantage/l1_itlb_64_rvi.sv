// =============================================================================
// Module      : l1_itlb_64_rvi
// Description : 64-Entry Fully-Associative Sv39 L1 ITLB (Rev 4.0 Upgrade)
//               - Upgraded from 16x4 set-associative to 64-entry FA CAM + 63-bit Tree-PLRU
//               - Eliminates cloud large-footprint set-conflict ITLB misses
//               - Supports 1-cycle SFENCE.VMA invalidation
//               - Supports Mode C Shadow Prefetcher gated L1 ITLB prefetch
//               - Standard Ready/Valid PTW miss refill interface
// Target      : 7nm (N7) 3.0 GHz (333 ps), Synthesizable SystemVerilog-2012/2017
// =============================================================================

module l1_itlb_64_rvi
  import mtp3t_rvi_pkg::*;
#(
  parameter int unsigned ENTRIES = 64
) (
  input  logic                      clk,
  input  logic                      rst_n,

  input  logic                      sfence_vma_i,       // 1-cycle flush
  input  logic                      vm_en_i,            // 0 = bare metal (identity map), 1 = Sv39

  // Demand Fetch Translation Request
  input  logic                      req_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]  req_pc_w_i,
  output logic                      resp_valid_o,
  output logic                      resp_hit_o,
  output logic [RVI_WORD_PC_W-1:0]  resp_paddr_w_o,
  output logic                      resp_page_fault_o,

  // Mode C Gated L1 ITLB Prefetch Request
  input  logic                      pf_itlb_valid_i,
  input  logic [RVI_WORD_PC_W-1:0]  pf_itlb_pc_w_i,

  // Page Table Walker (PTW) Refill Interface
  output logic                      ptw_req_valid_o,
  input  logic                      ptw_req_ready_i,
  output logic [26:0]               ptw_req_vpn_o,
  output logic                      ptw_req_is_pf_o,

  input  logic                      ptw_resp_valid_i,
  input  logic [26:0]               ptw_resp_vpn_i,
  input  logic [43:0]               ptw_resp_ppn_i,
  input  logic                      ptw_resp_fault_i,

  // Telemetry
  output logic [31:0]               cnt_itlb_hit_o,
  output logic [31:0]               cnt_itlb_miss_o
);

  localparam int unsigned VPN_W = 27;
  localparam int unsigned IDX_W = $clog2(ENTRIES); // 6

  typedef struct packed {
    logic               valid;
    logic [VPN_W-1:0]   vpn;
    logic [43:0]        ppn;
    logic               fault;
  } itlb_entry_t;

  itlb_entry_t tlb_cam [0:ENTRIES-1];

  // 63-bit Binary Tree-PLRU state (node 0 = root; left = 2*n+1, right = 2*n+2)
  logic [ENTRIES-2:0] plru_tree_q;

  // Outstanding PTW tracking
  logic        ptw_busy_q;
  logic [26:0] ptw_vpn_q;
  logic        ptw_is_pf_q;

  // Lookup VPN extraction (4 KiB page -> pc_w[9:0] word offset, pc_w[36:10] = 27b VPN)
  logic [VPN_W-1:0] req_vpn, pf_vpn;
  assign req_vpn = req_pc_w_i[36:10];
  assign pf_vpn  = pf_itlb_pc_w_i[36:10];

  // 64-Way Parallel Fully-Associative CAM Match
  logic [ENTRIES-1:0] hit_vec, pf_hit_vec;
  logic               hit_comb, pf_hit_comb;
  logic [IDX_W-1:0]   hit_idx_comb;
  logic [43:0]        hit_ppn_comb;
  logic               hit_fault_comb;

  always_comb begin
    hit_vec        = '0;
    pf_hit_vec     = '0;
    hit_comb       = 1'b0;
    pf_hit_comb    = 1'b0;
    hit_idx_comb   = '0;
    hit_ppn_comb   = '0;
    hit_fault_comb = 1'b0;

    for (int e = 0; e < ENTRIES; e++) begin
      if (tlb_cam[e].valid && (tlb_cam[e].vpn == req_vpn)) begin
        hit_vec[e]     = 1'b1;
        hit_comb       = 1'b1;
        hit_idx_comb   = e[IDX_W-1:0];
        hit_ppn_comb   = tlb_cam[e].ppn;
        hit_fault_comb = tlb_cam[e].fault;
      end
      if (tlb_cam[e].valid && (tlb_cam[e].vpn == pf_vpn)) begin
        pf_hit_vec[e]  = 1'b1;
        pf_hit_comb    = 1'b1;
      end
    end
  end

  // Victim selection: prefer first invalid entry, else Tree-PLRU walk
  logic             has_inv_comb;
  logic [IDX_W-1:0] first_inv_comb;
  logic [IDX_W-1:0] plru_vic_comb;
  logic [IDX_W-1:0] fill_idx_comb;

  always_comb begin
    has_inv_comb   = 1'b0;
    first_inv_comb = '0;
    for (int e = ENTRIES - 1; e >= 0; e--) begin
      if (!tlb_cam[e].valid) begin
        has_inv_comb   = 1'b1;
        first_inv_comb = e[IDX_W-1:0];
      end
    end

    // Walk 6-level binary PLRU tree
    begin
      int node;
      node = 0;
      plru_vic_comb = '0;
      for (int lvl = 0; lvl < IDX_W; lvl++) begin
        logic dir;
        dir = plru_tree_q[node];
        plru_vic_comb[IDX_W - 1 - lvl] = dir;
        node = dir ? (2 * node + 2) : (2 * node + 1);
      end
    end

    fill_idx_comb = has_inv_comb ? first_inv_comb : plru_vic_comb;
  end

  // Helper: update 63-bit Tree-PLRU along path to accessed entry `idx`
  function automatic logic [ENTRIES-2:0] plru_touch(
    input logic [ENTRIES-2:0] tree_in,
    input logic [IDX_W-1:0]   idx
  );
    logic [ENTRIES-2:0] t;
    int node;
    t    = tree_in;
    node = 0;
    for (int lvl = 0; lvl < IDX_W; lvl++) begin
      logic bit_dir;
      bit_dir = idx[IDX_W - 1 - lvl];
      // Point away from the recently used subtree
      t[node] = ~bit_dir;
      node    = bit_dir ? (2 * node + 2) : (2 * node + 1);
    end
    return t;
  endfunction

  // Combinational translation response (or identity map when vm_en_i == 0)
  assign resp_valid_o      = req_valid_i && !sfence_vma_i;
  assign resp_hit_o        = !vm_en_i ? 1'b1 : hit_comb;
  assign resp_paddr_w_o    = !vm_en_i ? req_pc_w_i : {8'd0, hit_ppn_comb, req_pc_w_i[9:0]};
  assign resp_page_fault_o = vm_en_i && hit_comb && hit_fault_comb;

  assign ptw_req_valid_o   = ptw_busy_q;
  assign ptw_req_vpn_o     = ptw_vpn_q;
  assign ptw_req_is_pf_o   = ptw_is_pf_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ptw_busy_q      <= 1'b0;
      ptw_vpn_q       <= '0;
      ptw_is_pf_q     <= 1'b0;
      plru_tree_q     <= '0;
      cnt_itlb_hit_o  <= 32'd0;
      cnt_itlb_miss_o <= 32'd0;
      for (int e = 0; e < ENTRIES; e++) begin
        tlb_cam[e] <= '0;
      end
    end else if (sfence_vma_i) begin
      ptw_busy_q  <= 1'b0;
      plru_tree_q <= '0;
      for (int e = 0; e < ENTRIES; e++) begin
        tlb_cam[e].valid <= 1'b0;
      end
    end else begin
      logic [ENTRIES-2:0] next_plru;
      next_plru = plru_tree_q;

      // Telemetry & Tree-PLRU update on hit
      if (req_valid_i && vm_en_i) begin
        if (hit_comb) begin
          cnt_itlb_hit_o <= cnt_itlb_hit_o + 32'd1;
          next_plru       = plru_touch(next_plru, hit_idx_comb);
        end else begin
          cnt_itlb_miss_o <= cnt_itlb_miss_o + 32'd1;
        end
      end

      // Launch PTW request (Demand priority > Mode C Prefetch)
      if (!ptw_busy_q && vm_en_i) begin
        if (req_valid_i && !hit_comb) begin
          ptw_busy_q  <= 1'b1;
          ptw_vpn_q   <= req_vpn;
          ptw_is_pf_q <= 1'b0;
        end else if (pf_itlb_valid_i && !pf_hit_comb) begin
          ptw_busy_q  <= 1'b1;
          ptw_vpn_q   <= pf_vpn;
          ptw_is_pf_q <= 1'b1;
        end
      end else if (ptw_resp_valid_i) begin
        ptw_busy_q <= 1'b0;
      end

      // Refill FA CAM on PTW response (avoid duplicate VPN allocation)
      if (ptw_resp_valid_i) begin
        logic             dup_found;
        logic [IDX_W-1:0] dup_idx;
        logic [IDX_W-1:0] wr_idx;
        dup_found = 1'b0;
        dup_idx   = '0;
        for (int e = 0; e < ENTRIES; e++) begin
          if (tlb_cam[e].valid && (tlb_cam[e].vpn == ptw_resp_vpn_i)) begin
            dup_found = 1'b1;
            dup_idx   = e[IDX_W-1:0];
          end
        end
        wr_idx = dup_found ? dup_idx : fill_idx_comb;

        tlb_cam[wr_idx].valid <= 1'b1;
        tlb_cam[wr_idx].vpn   <= ptw_resp_vpn_i;
        tlb_cam[wr_idx].ppn   <= ptw_resp_ppn_i;
        tlb_cam[wr_idx].fault <= ptw_resp_fault_i;
        next_plru              = plru_touch(next_plru, wr_idx);
      end

      plru_tree_q <= next_plru;
    end
  end

endmodule : l1_itlb_64_rvi
