// =============================================================================
// puf_controller.v  -  RO-PUF Measurement Control FSM (with Rep-N TMV)
//
// Controls the measurement sequence for synthesis-mode RO-PUF (ro_puf_top.v
// with SIMULATION=0). Drives the ro_pair_comparator instances via:
//   clear_o      - single-cycle pulse to zero all RO counters (each round)
//   ro_enable_o  - level: enable all ROs for the measurement window
//   latch_o      - single-cycle pulse: comparators accumulate one vote
//   vote_clear_o - single-cycle pulse before round 0: zero vote accumulators
//   vote_done_o  - single-cycle pulse after the last round: latch majority
//
// Temporal Majority Voting (Rep-N)
// --------------------------------
// To suppress per-measurement noise, the FSM repeats CLEAR/MEASURE/LATCH
// REP_COUNT times. Each round contributes one bit to a per-pair vote
// accumulator inside ro_pair_comparator.v. After the final round, vote_done_o
// fires and each pair latches its majority-voted result.
//
// Choosing REP_COUNT:
//   - Must be odd to avoid ties (3, 5, 7, 9, 15, ...).
//   - Default 7 lets the comparator correct up to 3 rounds of disagreement.
//   - Higher REP_COUNT linearly stretches measurement latency (no area cost
//     beyond a wider vote_cnt; ~$clog2(REP_COUNT+1) FF per pair).
//
// State Machine
// -------------
//
//   IDLE ──start──▶ VOTE_INIT ──▶ CLEAR ──▶ MEASURE ──timer==W──▶ LATCH
//    ▲                                                              │
//    │                                  rep_cnt < REP-1: rep++,─────┘
//    │                                                  goto CLEAR
//    │                                  rep_cnt == REP-1: goto VOTE_FINAL
//    │                                                              │
//    │                                                       VOTE_FINAL
//    │                                                              │
//    └──────────────────────── DONE ◀───────────────────────────────┘
//
// Measurement Window (per round)
// ------------------------------
// Length is window_cycles_i system-clock cycles (or 1 if input is zero).
// Total active time ≈ REP_COUNT × window_cycles_i (plus ~3 control overheads
// per round and 3 cycles of voting init/finalization).
// =============================================================================

`timescale 1ns / 1ps

module puf_controller #(
    parameter WINDOW_WIDTH = 16,  // Measurement window bits
    parameter REP_COUNT    = 7    // Temporal Majority Voting rounds (odd >=1)
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Control input from register interface
    input  wire                    start_i,         // Pulse: begin measurement
    input  wire [WINDOW_WIDTH-1:0] window_cycles_i, // Measurement window length

    // Outputs to RO pair comparators
    output reg                     clear_o,      // Pulse: clear RO counters (per round)
    output reg                     ro_enable_o,  // Level: enable all ROs
    output reg                     latch_o,      // Pulse: accumulate one vote
    output reg                     vote_clear_o, // Pulse: zero vote accumulators
    output reg                     vote_done_o,  // Pulse: latch majority result

    // Status to register interface
    output reg                     busy_o,       // High during measurement
    output reg                     done_o        // High when results valid
);

    // -------------------------------------------------------------------------
    // State encoding
    // -------------------------------------------------------------------------
    localparam [3:0]
        S_IDLE       = 4'd0,
        S_VOTE_INIT  = 4'd1,
        S_CLEAR      = 4'd2,
        S_MEASURE    = 4'd3,
        S_LATCH      = 4'd4,
        S_VOTE_FINAL = 4'd5,
        S_DONE       = 4'd6;

    reg [3:0]            state;
    reg [WINDOW_WIDTH:0] timer;   // One extra bit so timer == window safely fits

    // Width of the rep counter must hold values 0 .. REP_COUNT-1.
    // $clog2(1) = 0, so guard so the reg is at least 1 bit wide.
    localparam integer REP_CNT_W_RAW = $clog2(REP_COUNT);
    localparam integer REP_CNT_W     = (REP_CNT_W_RAW == 0) ? 1 : REP_CNT_W_RAW;
    reg [REP_CNT_W-1:0] rep_cnt;

    // Clamp zero-length window to 1 cycle (prevents timer underflow / hang)
    wire [WINDOW_WIDTH-1:0] window_eff = (window_cycles_i == {WINDOW_WIDTH{1'b0}})
                                          ? {{(WINDOW_WIDTH-1){1'b0}}, 1'b1}
                                          : window_cycles_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            timer        <= {(WINDOW_WIDTH+1){1'b0}};
            rep_cnt      <= {REP_CNT_W{1'b0}};
            clear_o      <= 1'b0;
            ro_enable_o  <= 1'b0;
            latch_o      <= 1'b0;
            vote_clear_o <= 1'b0;
            vote_done_o  <= 1'b0;
            busy_o       <= 1'b0;
            done_o       <= 1'b0;
        end else begin
            // Default: pulses self-clear; level signals retain their state
            clear_o      <= 1'b0;
            latch_o      <= 1'b0;
            vote_clear_o <= 1'b0;
            vote_done_o  <= 1'b0;

            case (state)
                // -------------------------------------------------------
                S_IDLE: begin
                    if (start_i) begin
                        rep_cnt <= {REP_CNT_W{1'b0}};
                        busy_o  <= 1'b1;
                        done_o  <= 1'b0;
                        state   <= S_VOTE_INIT;
                    end
                end

                // -------------------------------------------------------
                S_VOTE_INIT: begin
                    // One sys-clk cycle before round 0: zero vote accumulators
                    vote_clear_o <= 1'b1;
                    state        <= S_CLEAR;
                end

                // -------------------------------------------------------
                S_CLEAR: begin
                    clear_o <= 1'b1;     // Zero RO counters for this round
                    timer   <= {(WINDOW_WIDTH+1){1'b0}};
                    state   <= S_MEASURE;
                end

                // -------------------------------------------------------
                S_MEASURE: begin
                    ro_enable_o <= 1'b1;
                    timer       <= timer + 1'b1;
                    if (timer == {1'b0, window_eff} - 1'b1) begin
                        ro_enable_o <= 1'b0;
                        state       <= S_LATCH;
                    end
                end

                // -------------------------------------------------------
                S_LATCH: begin
                    latch_o <= 1'b1;     // Accumulate one vote per pair
                    if (rep_cnt == REP_COUNT - 1) begin
                        state <= S_VOTE_FINAL;
                    end else begin
                        rep_cnt <= rep_cnt + 1'b1;
                        state   <= S_CLEAR;   // Next round
                    end
                end

                // -------------------------------------------------------
                S_VOTE_FINAL: begin
                    // One sys-clk cycle after the final LATCH: each pair has
                    // already accumulated REP_COUNT votes; latch the majority.
                    vote_done_o <= 1'b1;
                    state       <= S_DONE;
                end

                // -------------------------------------------------------
                S_DONE: begin
                    busy_o <= 1'b0;
                    done_o <= 1'b1;
                    if (start_i) begin
                        // Re-trigger
                        rep_cnt <= {REP_CNT_W{1'b0}};
                        busy_o  <= 1'b1;
                        done_o  <= 1'b0;
                        state   <= S_VOTE_INIT;
                    end
                end

                // -------------------------------------------------------
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
