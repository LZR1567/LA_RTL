// =============================================================================
// confreg_puf.v  -  RO-PUF wrapper embedded in CONFREG
//
// Exposes the four signals confreg needs (start/busy/done/response) and picks
// one of two implementations via the SIMULATION parameter:
//
//   SIMULATION = 1  (RTL simulation)
//     Behavioural model — LFSR noise XOR'd into a fixed fingerprint.
//     Same algorithm as the inline PUF that used to live in confreg.v.
//
//   SIMULATION = 0  (Vivado synthesis / bitstream)
//     Real RO-PUF core from IP/PUF/ — puf_controller + 128 ring-oscillator
//     pairs + per-pair counter/comparators. Requires puf_loc.xdc to pin the
//     ROs to fixed SLICEs for uniqueness.
//
// The bus-side register decode (PUF_CTRL / PUF_STATUS / PUF_DATA0..3 / DEVID)
// stays in confreg.v; this module only produces the raw signals.
// =============================================================================
`timescale 1ns / 1ps

module confreg_puf #(
    parameter                SIMULATION      = 1'b0,
    parameter                REAL_RO_PUF     = 1'b0,
    // Simulation-only parameters (ignored when SIMULATION=0)
    parameter [127:0]        PUF_FINGERPRINT = 128'hdeadbeef_cafebabe_12345678_abcdef01,
    parameter [127:0]        PUF_NOISE_MASK  = 128'h0,
    parameter [7:0]          PUF_WIN_CYCLES  = 8'd16,
    // Synthesis-only parameters (ignored when SIMULATION=1)
    parameter integer        N_PAIRS         = 128,
    parameter integer        WINDOW_WIDTH    = 16,
    parameter integer        COUNTER_WIDTH   = 20,
    parameter integer        REP_COUNT       = 7    // Temporal Majority Voting rounds
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         start,         // 1-cycle pulse from CONFREG (PUF_CTRL[0])
    output wire         busy,          // measurement in progress
    output wire         done,          // response valid
    output wire [127:0] response
);

// A real RO-PUF is built from intentional zero-delay feedback loops in RTL.
// That is meaningful after FPGA placement, but it can make event simulators
// hang or flood the design with X values. Keep normal RTL simulation on the
// behavioral model even if an upper-level test accidentally leaves
// SIMULATION=0; Vivado synthesis still sees the real RO implementation.
`ifdef SYNTHESIS
localparam USE_REAL_RO_PUF = (SIMULATION == 1'b0) && REAL_RO_PUF;
`else
localparam USE_REAL_RO_PUF = 1'b0;
`endif

generate
if (!USE_REAL_RO_PUF) begin : g_puf_sim
    // -------------------------------------------------------------------
    // Behavioural model (was the inline PUF in confreg.v)
    // -------------------------------------------------------------------
    localparam [1:0] PUF_IDLE    = 2'd0;
    localparam [1:0] PUF_MEASURE = 2'd1;
    localparam [1:0] PUF_DONE    = 2'd2;

    reg  [1:0]   puf_state;
    reg  [31:0]  puf_lfsr;
    reg  [7:0]   puf_timer;
    reg  [127:0] puf_response_r;
    reg          puf_busy_r;
    reg          puf_done_r;

    function [31:0] lfsr_next;
        input [31:0] s;
        begin
            lfsr_next = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    function [127:0] gen_noise;
        input [31:0] s;
        reg   [31:0] t0, t1, t2, t3;
        begin
            t0 = lfsr_next(s);
            t1 = lfsr_next(t0);
            t2 = lfsr_next(t1);
            t3 = lfsr_next(t2);
            gen_noise = {t3, t2, t1, t0};
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            puf_state      <= PUF_IDLE;
            puf_lfsr       <= 32'hdeadbeef;
            puf_timer      <= 8'd0;
            puf_response_r <= 128'd0;
            puf_busy_r     <= 1'b0;
            puf_done_r     <= 1'b0;
        end else begin
            case (puf_state)
                PUF_IDLE: begin
                    if (start) begin
                        puf_busy_r <= 1'b1;
                        puf_done_r <= 1'b0;
                        puf_timer  <= 8'd0;
                        puf_lfsr   <= lfsr_next(puf_lfsr);
                        puf_state  <= PUF_MEASURE;
                    end
                end
                PUF_MEASURE: begin
                    puf_timer <= puf_timer + 1'b1;
                    if (puf_timer == PUF_WIN_CYCLES - 8'd1) begin
                        puf_response_r <= PUF_FINGERPRINT ^
                                          (gen_noise(puf_lfsr) & PUF_NOISE_MASK);
                        puf_busy_r <= 1'b0;
                        puf_done_r <= 1'b1;
                        puf_state  <= PUF_DONE;
                    end
                end
                PUF_DONE: begin
                    if (start) begin
                        puf_busy_r <= 1'b1;
                        puf_done_r <= 1'b0;
                        puf_timer  <= 8'd0;
                        puf_lfsr   <= lfsr_next(puf_lfsr);
                        puf_state  <= PUF_MEASURE;
                    end
                end
                default: puf_state <= PUF_IDLE;
            endcase
        end
    end

    assign response = puf_response_r;
    assign busy     = puf_busy_r;
    assign done     = puf_done_r;

end else begin : g_puf_rtl
    // -------------------------------------------------------------------
    // Real RO-PUF core (synthesis only)
    // -------------------------------------------------------------------
    // Gate the start pulse so a second trigger during a measurement is
    // ignored (same semantics as the AXI wrapper in IP/PUF/ro_puf_top.v).
    wire                    ctrl_clear;
    wire                    ctrl_ro_enable;
    wire                    ctrl_latch;
    wire                    ctrl_vote_clear;
    wire                    ctrl_vote_done;
    wire                    ctrl_busy_w;
    wire                    ctrl_done_w;
    wire [N_PAIRS-1:0]      ro_a_out;
    wire [N_PAIRS-1:0]      ro_b_out;
    wire [N_PAIRS-1:0]      pair_result;
    reg                     busy_r;
    reg                     done_r;

    wire start_gated = start & ~ctrl_busy_w;

    puf_controller #(
        .WINDOW_WIDTH (WINDOW_WIDTH),
        .REP_COUNT    (REP_COUNT)
    ) u_ctrl (
        .clk             (clk),
        .rst_n           (rst_n),
        .start_i         (start_gated),
        .window_cycles_i ({WINDOW_WIDTH{1'b1}}),   // max window
        .clear_o         (ctrl_clear),
        .ro_enable_o     (ctrl_ro_enable),
        .latch_o         (ctrl_latch),
        .vote_clear_o    (ctrl_vote_clear),
        .vote_done_o     (ctrl_vote_done),
        .busy_o          (ctrl_busy_w),
        .done_o          (ctrl_done_w)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            busy_r <= 1'b0;
            done_r <= 1'b0;
        end else begin
            busy_r <= ctrl_busy_w;
            done_r <= ctrl_done_w;
        end
    end

    genvar k;
    for (k = 0; k < N_PAIRS; k = k + 1) begin : g_pairs
        ring_oscillator u_ro_a (
            .enable  (ctrl_ro_enable),
            .osc_out (ro_a_out[k])
        );
        ring_oscillator u_ro_b (
            .enable  (ctrl_ro_enable),
            .osc_out (ro_b_out[k])
        );
        ro_pair_comparator #(
            .COUNTER_WIDTH (COUNTER_WIDTH),
            .REP_COUNT     (REP_COUNT)
        ) u_cmp (
            .sys_clk      (clk),
            .rst_n        (rst_n),
            .clear_i      (ctrl_clear),
            .ro_enable_i  (ctrl_ro_enable),
            .latch_i      (ctrl_latch),
            .vote_clear_i (ctrl_vote_clear),
            .vote_done_i  (ctrl_vote_done),
            .ro_a_i       (ro_a_out[k]),
            .ro_b_i       (ro_b_out[k]),
            .result_o     (pair_result[k])
        );
    end

    // pair_result[k] is the registered result_o of each comparator and only
    // updates atomically on vote_done — re-registering here would either
    // require a delayed enable or duplicate flops, so drive response
    // combinationally from pair_result.
    assign response = {{(128-N_PAIRS){1'b0}}, pair_result};
    assign busy     = busy_r;
    assign done     = done_r;
end
endgenerate

endmodule
