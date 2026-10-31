// Copyright 2022 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Wolfgang Roenninger <wroennin@iis.ee.ethz.ch>
// Date:   27.05.2019

/// This unit waits for refill R bursts on the AXI master port to put them towards the
/// data storage. It uses a void function to encapsulate the loading of a new descriptor
/// in its control always comb block.
module axi_llc_r_master #(
  /// Static LLC parameter configuration.
  parameter axi_llc_pkg::llc_cfg_t Cfg = axi_llc_pkg::llc_cfg_t'{default: '0},
  /// Give the exact AXI parameters in struct form. This is passed down from
  /// [`axi_llc_top`](module.axi_llc_top).
  ///
  /// Required struct definition in: `axi_llc_pkg`.
  parameter axi_llc_pkg::llc_axi_cfg_t AxiCfg = axi_llc_pkg::llc_axi_cfg_t'{default: '0},
  /// Cache partitioning enabling parameter
  parameter logic CachePartition              = 1,
  /// LLC descriptor type definition.
  parameter type desc_t = logic,
  /// Data way request payload definition.
  parameter type way_inp_t = logic,
  /// AXI R channel payload type definition.
  parameter type r_chan_t  = logic
) (
  /// Clock, positive edge triggered.
  input logic clk_i,
  /// Asynchronous reset, active low.
  input logic rst_ni,
  /// Input descriptor payload.
  input desc_t desc_i,
  /// Input descriptor is valid.
  input logic desc_valid_i,
  /// Unit is ready to accept a new descriptor.
  output logic desc_ready_o,
  /// Output descriptor payload.
  output desc_t desc_o,
  /// The descriptor is valid to be transferred to the next unit.
  output logic desc_valid_o,
  /// The next unit is ready to accept the output descriptor.
  input logic desc_ready_i,
  /// AXI R master channel payload.
  input r_chan_t r_chan_mst_i,
  /// AXI R channel is valid.
  input logic r_chan_valid_i,
  /// AXI R channel is ready.
  output logic r_chan_ready_o,
  /// Data way request payload. (Write data).
  output way_inp_t way_inp_o,
  /// Data way request is valid.
  output logic way_inp_valid_o,
  /// Data way is ready to accept a request.
  input logic way_inp_ready_i
);
  `include "common_cells/registers.svh"

  typedef logic [Cfg.BlockOffsetLength-1:0] offset_t;

  // flipflops for state
  desc_t   desc_d,       desc_q;               // descriptor flipflop
  logic    busy_d,       busy_q;               // unit busy flag
  logic    load_desc,    load_busy;            // load flipflop signals
  // offset counter signals
  offset_t block_offset;
  logic    en_cnt,       load_cnt;

  // way_inp assignments
  assign way_inp_o.cache_unit   = axi_llc_pkg::RefilUnit;
  assign way_inp_o.way_ind      = desc_q.way_ind;
  assign way_inp_o.line_addr    = CachePartition ? desc_q.index_partition : 
                                                   desc_q.a_x_addr[(Cfg.ByteOffsetLength+Cfg.BlockOffsetLength) +: Cfg.IndexLength];
  assign way_inp_o.blk_offset   = block_offset;
  assign way_inp_o.we           = 1'b1;
  assign way_inp_o.data         = r_chan_mst_i.data;
  assign way_inp_o.strb         = '1; // all bytes have to be written to the macros

  // =========================================================================
  // gen_single_slot: EnMultilaneHardwareUnits == 0 (default). This is the
  // original, pre-patch implementation, preserved byte-for-byte in its own
  // generate branch so the default configuration is provably unaffected.
  // =========================================================================
  if (!axi_llc_pkg::EnMultilaneHardwareUnits) begin : gen_single_slot
    logic send_d, send_q, load_send;

    assign desc_o = desc_q;

    // unit control
    always_comb begin
      // default assignments registers
      desc_d    = desc_q;
      load_desc = 1'b0;
      busy_d    = busy_q;
      load_busy = 1'b0;
      send_d    = send_q;
      load_send = 1'b0;
      // handshaking signals
      desc_ready_o    = 1'b0;
      r_chan_ready_o  = 1'b0;
      way_inp_valid_o = 1'b0;
      desc_valid_o    = 1'b0;
      // offset counter enable and load
      en_cnt   = 1'b0;
      load_cnt = 1'b0;

      // do different things depending on the state of the two flipflops `busy_q` and `send_q`
      case ({busy_q, send_q})
        2'b00 : begin // idle, be ready to get a new descriptor
          load_new_desc();
        end
        2'b01 : begin // send the descriptor further
          desc_valid_o = 1'b1;
          // transaction
          if (desc_ready_i) begin
            // update to idle state, gets overridden by the task if necessary
            send_d    = 1'b0;
            load_send = 1'b1;
            load_new_desc();
          end
        end
        2'b10 : begin // the unit puts for R beats towards the ways
          // connect the r channel handshaking
          way_inp_valid_o = r_chan_valid_i;
          r_chan_ready_o  = way_inp_ready_i;
          // transfer occurs
          if (r_chan_valid_i && way_inp_ready_i) begin
            if (r_chan_mst_i.last == 1'b1) begin
              // the last refill transfer send descriptor further and potentially load a new one
              desc_valid_o = 1'b1;
              // transaction
              // update to idle state, gets overridden by the task if necessary
              busy_d    = 1'b0;
              load_busy = 1'b1;
              if (desc_ready_i) begin
                load_new_desc();
              end else begin
                // go to send state on no transaction
                send_d    = 1'b1;
                load_send = 1'b1;
              end
            end else begin
              // more R beats are coming, update the offset counter
              en_cnt = 1'b1;
            end
          end
        end
        default : begin // go to idle, so that it is not stuck in a strange state
          busy_d    = 1'b0;
          load_busy = 1'b1;
          send_d    = 1'b0;
          load_send = 1'b1;
        end
      endcase
    end

    // this function sets the input descriptor handshaking and loads a new descriptor
    // sets both the busy and send flipflop depending on the input refill flag
    // intended for use only in the always_comb block above
    // the function can here be used, as the sensitivity list is inferred automatically
    function void load_new_desc();
      desc_ready_o = 1'b1;
      // new descriptor at the input
      if (desc_valid_i) begin
        desc_d    = desc_i;
        load_desc = 1'b1;
        if (desc_i.refill) begin
          // prepare for refill r beats from the AXI channel, load the offset counter
          busy_d    = 1'b1;
          load_busy = 1'b1;
          // load in the line address as we are refilling one line at a time
          load_cnt  = 1'b1;
        end else begin
          // load the new descriptor to send further in next cycle
          send_d    = 1'b1;
          load_send = 1'b1;
        end
      end
    endfunction : load_new_desc

    `FFLARN(send_q, send_d, load_send, '0, clk_i, rst_ni) // send descriptor along

  // =========================================================================
  // gen_multi_lane: EnMultilaneHardwareUnits == 1. EXPERIMENTAL, see
  // axi_llc_pkg.sv and cheshire/CLAUDE.md ("EnMultilaneHardwareUnits") for the
  // design rationale. The core REFILL sequence below (way-writes driven by R
  // beats) is IDENTICAL to gen_single_slot's state 2'b10 -- still fully
  // serialized, since the AXI R channel is inherently ordered here (shared
  // AxReqId). The only change: once the last R beat is consumed (or
  // immediately at admission, for a descriptor needing no refill), the
  // descriptor is pushed into an output FIFO instead of occupying the unit
  // until downstream is ready, freeing `busy_q` for the next admission
  // right away. No unlock coupling here (unlike write_unit/read_unit) --
  // r_master doesn't touch the lock mechanism at all.
  // =========================================================================
  end else begin : gen_multi_lane
    logic  out_fifo_ready, out_push;
    desc_t out_push_data;
    logic  is_last, can_finish;

    always_comb begin
      desc_d    = desc_q;
      load_desc = 1'b0;
      busy_d    = busy_q;
      load_busy = 1'b0;
      desc_ready_o    = 1'b0;
      r_chan_ready_o  = 1'b0;
      way_inp_valid_o = 1'b0;
      en_cnt   = 1'b0;
      load_cnt = 1'b0;
      out_push      = 1'b0;
      out_push_data = desc_q;
      is_last    = 1'b0;
      can_finish = 1'b0;

      if (busy_q) begin
        is_last    = r_chan_mst_i.last;
        can_finish = ~is_last | out_fifo_ready;
        way_inp_valid_o = r_chan_valid_i & can_finish;
        r_chan_ready_o  = way_inp_ready_i & can_finish;
        if (r_chan_valid_i && way_inp_ready_i && can_finish) begin
          if (is_last) begin
            busy_d    = 1'b0;
            load_busy = 1'b1;
            out_push      = 1'b1;
            out_push_data = desc_q;
          end else begin
            en_cnt = 1'b1;
          end
        end
      end else begin
        // admission
        desc_ready_o = 1'b1; // tentative, overridden below for the non-refill path
        if (desc_valid_i) begin
          if (desc_i.refill) begin
            desc_d    = desc_i;
            load_desc = 1'b1;
            busy_d    = 1'b1;
            load_busy = 1'b1;
            load_cnt  = 1'b1;
          end else begin
            // no refill needed: push straight to the output FIFO, needs room now
            desc_ready_o = out_fifo_ready;
            if (out_fifo_ready) begin
              out_push      = 1'b1;
              out_push_data = desc_i;
            end
          end
        end
      end
    end

    // Output FIFO: decouples "core work done" from "downstream handoff
    // accepted". Order-preserving by construction (plain FIFO), which is
    // exactly what's needed here since R beats (and therefore completions)
    // are already strictly ordered by the AXI channel itself -- no
    // arbiter/reordering logic required, unlike EnMultilaneFilter's lanes.
    // No `test_i` port on this module (unlike w_master's), so testmode_i is
    // tied off.
    stream_fifo #(
      .FALL_THROUGH ( 1'b1                        ),
      .DEPTH        ( axi_llc_pkg::NumHwUnitLanes ),
      .T            ( desc_t                      )
    ) i_out_fifo (
      .clk_i,
      .rst_ni,
      .flush_i    ( 1'b0           ),
      .testmode_i ( 1'b0           ),
      .usage_o    ( /*not used*/   ),
      .data_i     ( out_push_data  ),
      .valid_i    ( out_push       ),
      .ready_o    ( out_fifo_ready ),
      .data_o     ( desc_o         ),
      .valid_o    ( desc_valid_o   ),
      .ready_i    ( desc_ready_i   )
    );
  end

  // counter to count up the block offset, as the refill will always be all blocks
  counter #(
    .WIDTH        ( Cfg.BlockOffsetLength ) // maximum AXI x_len signal width
  ) i_block_offset_counter (
    .clk_i        ( clk_i        ),
    .rst_ni       ( rst_ni       ),
    .clear_i      ( 1'b0         ), // counter do not get cleared
    .en_i         ( en_cnt       ),
    .load_i       ( load_cnt     ),
    .down_i       ( 1'b0         ),
    .d_i          ( '0           ), // we evict always the whole line, start @ block 0
    .q_o          ( block_offset ), // the block offset sent towards the macros
    .overflow_o   ( /*not used*/ )  // listen on the last signal for when to stop counting
  );

  // Flip Flops
  `FFLARN(desc_q, desc_d, load_desc, '0, clk_i, rst_ni) // descriptor
  `FFLARN(busy_q, busy_d, load_busy, '0, clk_i, rst_ni) // unit busy flag
endmodule
