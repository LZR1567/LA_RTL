// =============================================================================
// ring_oscillator.v  -  Single Ring Oscillator Primitive
//
// FOR FPGA SYNTHESIS ONLY. Not usable in Verilator behavioral simulation
// (analog oscillation cannot be modeled in synchronous RTL).
//
// Implements a 5-stage inverter ring using Xilinx LUT1 primitives. The
// odd number of inversions ensures sustained oscillation. All cells are
// annotated with KEEP / DONT_TOUCH attributes to prevent synthesis
// optimization from eliminating or restructuring the ring.
//
// The oscillation frequency is determined by the propagation delay of each
// LUT1, which varies due to manufacturing process, voltage, and temperature.
// Two identically-sized ring oscillators on the same FPGA will have slightly
// different frequencies — this frequency difference is the PUF entropy source.
//
// Enable Gate
// -----------
// The enable input is logically ANDed into stage 0 (implemented as a NAND
// via LUT2). When enable=0, chain[0] is forced high; all downstream
// inverter stages settle to a static pattern, so the ring is frozen
// (osc_out stays high), preventing power consumption and EMI.
//
// Placement Note
// --------------
// For best PUF performance, paired ring oscillators should be placed in
// adjacent LUT slices (same or neighboring CLBs) to equalize routing delays.
// Use LOC constraints or Vivado Tcl placement commands, e.g.:
//
//   set_property LOC SLICE_X0Y0 [get_cells {u_ro_a/stage0}]
//   set_property LOC SLICE_X0Y1 [get_cells {u_ro_b/stage0}]
//
// Security Note
// -------------
// This module should be instantiated inside a protected clock region. The
// enable signal should only be asserted under PUF controller supervision to
// prevent side-channel frequency analysis by adversaries with physical access.
//
// References:
//   Suh, G. E., & Devadas, S. (2007). Physical unclonable functions for
//   device authentication and secret key generation. DAC 2007.
//   Guajardo, J. et al. (2007). FPGA intrinsic PUFs and their use for IP
//   protection. CHES 2007.
// =============================================================================

`timescale 1ns / 1ps

module ring_oscillator (
    input  wire enable,   // Enable oscillation (active high)
    output wire osc_out   // Oscillator output (async signal)
);

    // 5-stage inverter chain. All wires are marked KEEP to prevent re-routing.
    (* KEEP = "TRUE" *) wire [4:0] chain;

    // Stage 0: gated entry — implements NOT(enable AND chain[4])
    // Using LUT2 with INIT=4'b0111 (NAND), which inverts when enable=1.
    // When enable=0: output=1 (ring frozen), when enable=1: output=NOT(chain[4]).
    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    LUT2 #(.INIT(4'b0111)) stage0 (
        .I0 (enable),
        .I1 (chain[4]),
        .O  (chain[0])
    );

    // Stages 1-4: pure inverters
    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    LUT1 #(.INIT(2'b01)) stage1 (.I0(chain[0]), .O(chain[1]));

    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    LUT1 #(.INIT(2'b01)) stage2 (.I0(chain[1]), .O(chain[2]));

    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    LUT1 #(.INIT(2'b01)) stage3 (.I0(chain[2]), .O(chain[3]));

    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    LUT1 #(.INIT(2'b01)) stage4 (.I0(chain[3]), .O(chain[4]));

    assign osc_out = chain[4];

endmodule
