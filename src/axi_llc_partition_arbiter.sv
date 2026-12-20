// Copyright 2022 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

/// Per-partition fair round-robin arbiter for LLC descriptor streams.
///
/// Incoming descriptors are steered into one of `NoPartitions` per-partition
/// FIFOs (depth `FifoDepth`) based on `desc_i.patid`, then served to the
/// single output in round-robin order across non-empty FIFOs.
///
/// When `MaxPartition == 0` (partitioning disabled) the module degenerates to
/// a single FIFO of depth `FifoDepth` with no arbitration overhead.
///
/// Optional extensions (all off by default, which is the original behaviour):
/// * `NumQueues` (Patch 11): number of partition FIFOs; partition ids >=
///   NumQueues-1 share the last FIFO. 0 = one FIFO per partition id.
/// * `PrioArb` (Patch 10): strict priority, lowest queue index first, with the
///   selection locked while the output is valid and not accepted.
/// * `EnCredits` (Patch 9): a queue is only served while fewer than `Credits` of
///   its descriptors are in flight downstream. A descriptor counts from its
///   output handshake (unless it is a flush descriptor, which is destroyed
///   downstream) until `crd_ret_valid_i` returns a credit for its partition.
module axi_llc_partition_arbiter #(
  /// Max partition index (matches MaxPartition in axi_llc_top).
  parameter int unsigned MaxPartition = 0,
  /// Depth of each per-partition FIFO.
  parameter int unsigned FifoDepth    = 2,
  /// Descriptor type — must contain a `patid` field carrying the partition ID.
  parameter type         desc_t       = logic,
  /// Number of partition FIFOs (0 = MaxPartition+1, one per partition id).
  parameter int unsigned NumQueues    = 0,
  /// Strict priority (lowest queue index first) instead of round-robin.
  parameter bit          PrioArb      = 1'b0,
  /// Limit the descriptors of each queue in flight downstream to `Credits`.
  parameter bit          EnCredits    = 1'b0,
  /// Descriptors in flight per queue when `EnCredits` is set (>= 1).
  parameter int unsigned Credits      = 2,
  /// Width of the partition id used for credit returns.
  parameter int unsigned PatidWidth   = 8
) (
  input  logic   clk_i,
  input  logic   rst_ni,
  input  logic   test_i,
  // Input stream
  input  desc_t  desc_i,
  input  logic   valid_i,
  output logic   ready_o,
  // Output stream (round-robin arbitrated across non-empty partition FIFOs)
  output desc_t  desc_o,
  output logic   valid_o,
  input  logic   ready_i,
  // Credit return (EnCredits): one descriptor of partition `crd_ret_patid_i` left
  // the downstream path this cycle
  input  logic                  crd_ret_valid_i,
  input  logic [PatidWidth-1:0] crd_ret_patid_i
);
  `include "common_cells/registers.svh"

  localparam int unsigned AllPartitions = (MaxPartition == 0) ? 1 : (MaxPartition + 1);
  localparam int unsigned NoPartitions  = ((NumQueues == 0) || (NumQueues > AllPartitions)) ?
                                          AllPartitions : NumQueues;
  localparam int unsigned PIDWidth      = (NoPartitions <= 1) ? 1 : $clog2(NoPartitions);
  localparam int unsigned CntWidth      = $clog2(Credits + 1);

  // queue index of a partition id: ids beyond the last queue share the last queue
  function automatic logic [PIDWidth-1:0] queue_of(input logic [PatidWidth-1:0] patid);
    return (patid >= PatidWidth'(NoPartitions - 1)) ? PIDWidth'(NoPartitions - 1) :
                                                      PIDWidth'(patid);
  endfunction

  logic [PIDWidth-1:0] in_queue;
  assign in_queue = queue_of(PatidWidth'(desc_i.patid));

  // Push-side signals per FIFO (stream_fifo input handshake)
  logic  [NoPartitions-1:0] fifo_push;     // valid to each FIFO (only one active per cycle)
  logic  [NoPartitions-1:0] fifo_push_rdy; // ready_o of each FIFO (~full)

  // Pop-side signals per FIFO (stream_fifo output handshake)
  desc_t [NoPartitions-1:0] fifo_data_out;
  logic  [NoPartitions-1:0] fifo_pop_vld;  // valid_o of each FIFO (~empty)
  logic  [NoPartitions-1:0] fifo_pop;      // pop grant from arbiter
  logic  [NoPartitions-1:0] arb_req;       // FIFOs allowed to compete this cycle

  // Demux: steer the input descriptor to the partition's FIFO.
  // We propagate valid only to the selected FIFO; data is shared (all FIFOs
  // receive desc_i but only the selected one is pushed).
  always_comb begin
    fifo_push = '0;
    fifo_push[in_queue] = valid_i;
  end
  // Input ready: back-pressure from the selected partition FIFO
  assign ready_o = fifo_push_rdy[in_queue];

  // Per-partition FIFOs
  for (genvar p = 0; unsigned'(p) < NoPartitions; p++) begin : gen_part_fifo
    stream_fifo #(
      .FALL_THROUGH ( 1'b1      ),
      .DEPTH        ( FifoDepth ),
      .T            ( desc_t    )
    ) i_part_fifo (
      .clk_i,
      .rst_ni,
      .flush_i    ( 1'b0               ),
      .testmode_i ( test_i             ),
      .usage_o    ( /* unused */       ),
      // push side
      .data_i     ( desc_i             ),
      .valid_i    ( fifo_push[p]       ),
      .ready_o    ( fifo_push_rdy[p]   ),
      // pop side
      .data_o     ( fifo_data_out[p]   ),
      .valid_o    ( fifo_pop_vld[p]    ),
      .ready_i    ( fifo_pop[p]        )
    );
  end

  // Patch 9: per-queue in-flight counters gate the requests
  if (EnCredits) begin : gen_credits
    logic [NoPartitions-1:0][CntWidth-1:0] in_flight_d, in_flight_q;
    logic [PIDWidth-1:0]                   ret_queue;
    assign ret_queue = queue_of(crd_ret_patid_i);

    always_comb begin
      in_flight_d = in_flight_q;
      for (int unsigned p = 0; p < NoPartitions; p++) begin
        // a credit is taken when a non-flush descriptor of queue p is handed on
        if (fifo_pop[p] && !fifo_data_out[p].flush) begin
          in_flight_d[p] = in_flight_d[p] + 1;
        end
        if (crd_ret_valid_i && (ret_queue == PIDWidth'(p)) && (in_flight_q[p] != '0)) begin
          in_flight_d[p] = in_flight_d[p] - 1;
        end
        // only a queue with a free credit may compete; requests never drop
        // while unserved: the count of queue p only rises when p is served
        arb_req[p] = fifo_pop_vld[p] && (in_flight_q[p] < CntWidth'(Credits));
      end
    end
    `FF(in_flight_q, in_flight_d, '0, clk_i, rst_ni)
  end else begin : gen_no_credits
    assign arb_req = fifo_pop_vld;
  end

  if (!PrioArb) begin : gen_rr_arb
    // Round-robin arbiter: select among non-empty FIFOs
    rr_arb_tree #(
      .NumIn     ( NoPartitions ),
      .DataType  ( desc_t       ),
      .AxiVldRdy ( 1'b1         ),
      .LockIn    ( 1'b1         )
    ) i_rr_arb (
      .clk_i,
      .rst_ni,
      .flush_i ( '0             ),
      .rr_i    ( '0             ),
      .req_i   ( arb_req        ),
      .gnt_o   ( fifo_pop       ),
      .data_i  ( fifo_data_out  ),
      .gnt_i   ( ready_i        ),
      .req_o   ( valid_o        ),
      .data_o  ( desc_o         ),
      .idx_o   ( /* unused */   )
    );
  end else begin : gen_prio_arb
    // Patch 10: strict priority (lowest index first), locked while the output is
    // valid and not yet accepted so the presented descriptor stays stable.
    logic [PIDWidth-1:0] prio_idx, sel_idx, sel_q;
    logic                lock_q;

    always_comb begin
      prio_idx = '0;
      for (int p = NoPartitions - 1; p >= 0; p--) begin
        if (arb_req[p]) prio_idx = PIDWidth'(p);
      end
    end
    assign sel_idx  = lock_q ? sel_q : prio_idx;
    assign valid_o  = lock_q ? 1'b1 : |arb_req;
    assign desc_o   = fifo_data_out[sel_idx];
    always_comb begin
      fifo_pop = '0;
      fifo_pop[sel_idx] = valid_o & ready_i;
    end
    `FF(lock_q, valid_o & ~ready_i, 1'b0, clk_i, rst_ni)
    `FF(sel_q,  sel_idx,            '0,   clk_i, rst_ni)
  end

endmodule
