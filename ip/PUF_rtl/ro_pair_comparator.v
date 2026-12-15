// =============================================================================
// ro_pair_comparator.v  -  RO Pair Counter, Comparator, and Vote Accumulator
//
// FOR FPGA SYNTHESIS ONLY. Instantiated N_PAIRS times in ro_puf_top.v.
//
// Each instance manages one comparison pair (RO_A vs RO_B):
//   - Two asynchronous counters, each clocked by its respective RO output.
//   - Counters are reset by an async clear pulse (clear_i) every round.
//   - On each `latch_i`, one bit (cnt_a >= cnt_b) is added to a vote
//     accumulator in the system clock domain.
//   - On `vote_done_i`, the majority vote (vote_cnt > REP_COUNT/2) is
//     latched into result_o as the final response bit for this pair.
//
// Clock Domain Architecture
// -------------------------
//                       sys_clk
//                          │
//        ┌─────────────────┼──────────────────────────────────────┐
//        │                 │                                      │
//   [clear/latch logic]    │                  [vote_cnt + result]
//        │                 │                          ▲
//        │                 │                          │
//   ro_clk_a ──> [cnt_a : COUNTER_WIDTH-bit counter]  │ vote_cnt += round_bit
//   ro_clk_b ──> [cnt_b : COUNTER_WIDTH-bit counter]  │  on latch_i
//                                                     │
//                            (cnt_a >= cnt_b) → round_bit
//
// Temporal Majority Voting (TMV)
// ------------------------------
// Each PUF measurement performs REP_COUNT rounds. Pseudocode:
//   on vote_clear_i:        vote_cnt <= 0
//   on each latch_i:        vote_cnt <= vote_cnt + (cnt_a >= cnt_b)
//   on vote_done_i:         result_o <= (vote_cnt > REP_COUNT/2)
// Marginal pairs (whose cnt_a / cnt_b are nearly equal) flip on individual
// rounds but settle to a stable majority bit. This reduces raw response BER
// and lets the downstream fuzzy extractor use a smaller BCH error budget.
//
// Counter Reset Mechanism
// -----------------------
// Both counters use an async clear driven by `clear_i`. The clear is asserted
// for one full sys_clk cycle by puf_controller.v at the start of every round.
// Because the counters run on RO clocks (async to system), an async clear is
// required to reliably zero them before the next measurement window.
//
// Reading Counter Values (CDC)
// ----------------------------
// `latch_i` is asserted while the ROs are disabled (ctrl_ro_enable=0); the
// counters are frozen, so reading them in the sys_clk domain is safe with
// at most a one-RO-period metastability window per counter bit. Marginal
// bits caught in metastability simply contribute a noisy round vote, which
// the majority filter absorbs.
//
// Parameters
// ----------
//   COUNTER_WIDTH:  Counter bit width. The window must be shorter than
//                   2^COUNTER_WIDTH / f_ro cycles to avoid rollover.
//                   For f_ro ≈ 300 MHz and COUNTER_WIDTH=20:
//                   max window ≈ 2^20 / 300e6 ≈ 3.5 ms (default is safe).
//   REP_COUNT:      Number of TMV rounds. Must be odd and >= 1. The vote
//                   accumulator is $clog2(REP_COUNT+1) bits wide.
// =============================================================================

`timescale 1ns / 1ps

module ro_pair_comparator #(
    parameter COUNTER_WIDTH = 20,
    parameter REP_COUNT     = 7    // Temporal Majority Voting rounds (odd >= 1)
) (
    // System clock domain
    input  wire sys_clk,     // System reference clock
    input  wire rst_n,       // Async reset, active low

    input  wire clear_i,        // Sync 1-cycle pulse: zero RO counters (per round)
    input  wire ro_enable_i,    // Enable RO inputs (gate the count)
    input  wire latch_i,        // 1-cycle pulse: accumulate one round's vote
    input  wire vote_clear_i,   // 1-cycle pulse: zero the vote accumulator
    input  wire vote_done_i,    // 1-cycle pulse: latch majority into result_o

    // RO inputs (async to sys_clk)
    input  wire ro_a_i,      // Ring oscillator A output
    input  wire ro_b_i,      // Ring oscillator B output

    // Output (sys_clk domain, valid after vote_done_i)
    output reg  result_o     // 1 if RO_A faster (majority of REP_COUNT rounds)
);

    // ------------------------------------------------------------------
    // Async counters in RO clock domains
    // ------------------------------------------------------------------
    (* KEEP = "TRUE" *)
    reg [COUNTER_WIDTH-1:0] cnt_a;
    (* KEEP = "TRUE" *)
    reg [COUNTER_WIDTH-1:0] cnt_b;

    always @(posedge ro_a_i or posedge clear_i) begin
        if (clear_i)
            cnt_a <= {COUNTER_WIDTH{1'b0}};
        else if (ro_enable_i)
            cnt_a <= cnt_a + 1'b1;
    end

    always @(posedge ro_b_i or posedge clear_i) begin
        if (clear_i)
            cnt_b <= {COUNTER_WIDTH{1'b0}};
        else if (ro_enable_i)
            cnt_b <= cnt_b + 1'b1;
    end

    // ------------------------------------------------------------------
    // Per-round comparison and vote accumulator (sys_clk domain)
    // ------------------------------------------------------------------
    // round_bit is registered through latch_i, so cnt_a/cnt_b only need to
    // be stable for the one sys_clk edge where latch_i = 1 — the controller
    // guarantees ro_enable_i = 0 at that moment.
    wire round_bit = (cnt_a >= cnt_b);

    // Width of vote_cnt: must hold 0 .. REP_COUNT
    localparam integer VOTE_W_RAW = $clog2(REP_COUNT + 1);
    localparam integer VOTE_W     = (VOTE_W_RAW == 0) ? 1 : VOTE_W_RAW;
    localparam [VOTE_W-1:0] VOTE_THR = REP_COUNT >> 1;   // for REP=7 → 3

    reg [VOTE_W-1:0] vote_cnt;

    always @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) begin
            vote_cnt <= {VOTE_W{1'b0}};
            result_o <= 1'b0;
        end else begin
            if (vote_clear_i)
                vote_cnt <= {VOTE_W{1'b0}};
            else if (latch_i)
                vote_cnt <= vote_cnt + {{(VOTE_W-1){1'b0}}, round_bit};

            if (vote_done_i)
                // Strict greater-than against floor(REP_COUNT/2):
                //   REP_COUNT=7  → vote >  3 → at least 4 wins
                //   REP_COUNT=3  → vote >  1 → at least 2 wins
                result_o <= (vote_cnt > VOTE_THR);
        end
    end

endmodule
