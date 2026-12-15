// =============================================================================
// ro_puf_top.v  -  RO-PUF Top-Level Module with AXI4-Lite Slave Interface
//
// Supports two modes via the SIMULATION parameter:
//
//   SIMULATION=0  [FPGA synthesis]
//     Instantiates N_PAIRS ring_oscillator pairs + puf_controller.
//     Ring oscillators are real LUT-based circuits; their frequency difference
//     due to manufacturing variation produces the PUF response bits.
//
//   SIMULATION=1  [Verilator behavioral simulation]
//     No ring oscillators. Uses a 32-bit LFSR to model measurement noise.
//     PUF response = SIM_DEVICE_FINGERPRINT XOR (lfsr_noise AND SIM_NOISE_MASK)
//     Stable bits: those NOT in SIM_NOISE_MASK (identical across measurements).
//     Unstable bits: those IN SIM_NOISE_MASK (vary per measurement via LFSR).
//
// Register Map (AXI4-Lite, byte address)
// ----------------------------------------
//  Addr | Name   | R/W | Bits
//  -----|--------|-----|----------------------------------------------
//  0x00 | CTRL   |  W  | [0]=start (self-clearing, ignored if busy)
//  0x04 | STATUS |  R  | [0]=busy  [1]=done
//  0x08 | DATA0  |  R  | response[31:0]   (valid when STATUS.done=1)
//  0x0C | DATA1  |  R  | response[63:32]
//  0x10 | DATA2  |  R  | response[95:64]
//  0x14 | DATA3  |  R  | response[127:96]
//  0x18 | DEVID  |  R  | SIM_DEVICE_FINGERPRINT[31:0] (simulation debug)
//
// Software Boot Sequence
// -----------------------
//   1. Write 0x1 to CTRL          (start measurement)
//   2. Poll STATUS until [1]==1   (done)
//   3. Read DATA0..DATA3          (128-bit PUF response)
//   4. [SW] apply stable_mask     (from stored helper data)
//   5. [SW] SHA-256(stable bits)  → Root Key
//   6. [SW] zero Root Key after use
//
// =============================================================================

`timescale 1ns / 1ps

module ro_puf_top #(
    // -----------------------------------------------------------------------
    // Common
    // -----------------------------------------------------------------------
    parameter integer N_PAIRS           = 128,  // response bits

    // -----------------------------------------------------------------------
    // Synthesis (SIMULATION=0)
    // -----------------------------------------------------------------------
    parameter integer WINDOW_WIDTH      = 16,   // measurement window = 2^N sys-clk cycles
    parameter integer COUNTER_WIDTH     = 20,   // RO counter width
    parameter integer REP_COUNT         = 7,    // Temporal Majority Voting rounds (odd)

    // -----------------------------------------------------------------------
    // Simulation (SIMULATION=1)
    // -----------------------------------------------------------------------
    parameter integer SIMULATION        = 0,
    parameter integer SIM_WINDOW_WIDTH  = 8,    // sim window = 2^N cycles (keep small)
    parameter [127:0] SIM_DEVICE_FINGERPRINT =  // "manufacturing variation"
                      128'hDEAD_BEEF_CAFE_BABE_1234_5678_ABCD_EF01,
    parameter [127:0] SIM_NOISE_MASK    = 128'h0,  // 0 = deterministic, ~0 = all noisy
    parameter [31:0]  SIM_LFSR_SEED     = 32'hACE1_2357
) (
    // AXI4-Lite slave
    input  wire        aclk,
    input  wire        aresetn,

    input  wire [7:0]  s_axil_awaddr,
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,

    input  wire [31:0] s_axil_wdata,
    input  wire [3:0]  s_axil_wstrb,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,

    output reg  [1:0]  s_axil_bresp,
    output reg         s_axil_bvalid,
    input  wire        s_axil_bready,

    input  wire [7:0]  s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output reg  [31:0] s_axil_rdata,
    output reg  [1:0]  s_axil_rresp,
    output reg         s_axil_rvalid,
    input  wire        s_axil_rready,

    output wire        puf_active   // high during measurement
);

    // =========================================================================
    // Register address constants
    // =========================================================================
    localparam [7:0] ADDR_CTRL   = 8'h00;
    localparam [7:0] ADDR_STATUS = 8'h04;
    localparam [7:0] ADDR_DATA0  = 8'h08;
    localparam [7:0] ADDR_DATA1  = 8'h0C;
    localparam [7:0] ADDR_DATA2  = 8'h10;
    localparam [7:0] ADDR_DATA3  = 8'h14;
    localparam [7:0] ADDR_DEVID  = 8'h18;

    // =========================================================================
    // Signals shared between AXI interface and PUF core
    // =========================================================================
    reg               puf_start;     // one-cycle trigger (self-clearing)
    reg               puf_busy;      // high while measurement in progress
    reg               puf_done;      // high when results are valid
    reg [N_PAIRS-1:0] puf_response;  // latched 128-bit response

    assign puf_active = puf_busy;

    // =========================================================================
    // Helper functions (simulation path only, harmless in synthesis)
    //
    // LFSR polynomial: x^32 + x^22 + x^2 + x + 1 (maximal-length, period 2^32-1)
    // f_lfsr_next: advance LFSR by one step
    // f_gen_noise: produce 128 pseudo-random bits from a given LFSR state
    // =========================================================================
    function [31:0] f_lfsr_next;
        input [31:0] s;
        begin
            f_lfsr_next = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    function [127:0] f_gen_noise;
        input [31:0] s;
        reg [31:0] t0, t1, t2, t3;
        begin
            t0 = f_lfsr_next(s);
            t1 = f_lfsr_next(t0);
            t2 = f_lfsr_next(t1);
            t3 = f_lfsr_next(t2);
            // Pack: t0 in [31:0], t1 in [63:32], t2 in [95:64], t3 in [127:96]
            f_gen_noise = {t3, t2, t1, t0};
        end
    endfunction

    // =========================================================================
    // AXI4-Lite Write Path
    // =========================================================================
    // Both AWREADY and WREADY are permanently asserted.
    // A write is processed when both address and data have been received.
    // =========================================================================
    assign s_axil_awready = 1'b1;
    assign s_axil_wready  = 1'b1;

    reg  [7:0]  wr_addr_lat;
    reg  [31:0] wr_data_lat;
    reg         aw_got;       // write address channel received
    reg         w_got;        // write data channel received
    wire        wr_fire;      // both channels ready → execute write this cycle

    // Effective address/data: use latched value if already received,
    // else use the current cycle's channel value
    wire [7:0]  wr_addr_eff = aw_got ? wr_addr_lat : s_axil_awaddr;
    wire [31:0] wr_data_eff = w_got  ? wr_data_lat : s_axil_wdata;

    assign wr_fire = (aw_got || s_axil_awvalid) && (w_got || s_axil_wvalid);

    always @(posedge aclk) begin
        puf_start <= 1'b0;   // default: self-clear

        if (!aresetn) begin
            aw_got        <= 1'b0;
            w_got         <= 1'b0;
            wr_addr_lat   <= 8'h0;
            wr_data_lat   <= 32'h0;
            s_axil_bvalid <= 1'b0;
            s_axil_bresp  <= 2'b00;
        end else begin
            // Latch address when it arrives
            if (s_axil_awvalid && !aw_got) begin
                wr_addr_lat <= s_axil_awaddr;
                aw_got      <= 1'b1;
            end
            // Latch data when it arrives
            if (s_axil_wvalid && !w_got) begin
                wr_data_lat <= s_axil_wdata;
                w_got       <= 1'b1;
            end

            // Execute write when both are ready
            if (wr_fire && !(s_axil_bvalid && !s_axil_bready)) begin
                aw_got        <= 1'b0;
                w_got         <= 1'b0;
                s_axil_bvalid <= 1'b1;

                // Decode: use latched values (set this same cycle or earlier)
                // Mux to a local wire via the combinational block (wr_addr_eff/wr_data_eff)
                if (wr_addr_eff[7:2] == ADDR_CTRL[7:2]) begin
                    // CTRL register: bit[0] = start
                    if (wr_data_eff[0] && !puf_busy)
                        puf_start <= 1'b1;
                    s_axil_bresp <= 2'b00;  // OKAY
                end else begin
                    s_axil_bresp <= 2'b10;  // SLVERR: unknown / read-only address
                end
            end

            // Deassert BVALID after handshake
            if (s_axil_bvalid && s_axil_bready)
                s_axil_bvalid <= 1'b0;
        end
    end

    // =========================================================================
    // AXI4-Lite Read Path
    // =========================================================================
    assign s_axil_arready = 1'b1;   // always ready

    always @(posedge aclk) begin
        if (!aresetn) begin
            s_axil_rvalid <= 1'b0;
            s_axil_rresp  <= 2'b00;
            s_axil_rdata  <= 32'h0;
        end else begin
            // Deassert RVALID after handshake
            if (s_axil_rvalid && s_axil_rready)
                s_axil_rvalid <= 1'b0;

            // Accept read address (back-pressure if RVALID still asserted)
            if (s_axil_arvalid && s_axil_arready && !s_axil_rvalid) begin
                s_axil_rvalid <= 1'b1;
                case (s_axil_araddr[7:2])
                    ADDR_CTRL  [7:2]: begin s_axil_rdata <= 32'h0;                          s_axil_rresp <= 2'b00; end
                    ADDR_STATUS[7:2]: begin s_axil_rdata <= {30'h0, puf_done, puf_busy};    s_axil_rresp <= 2'b00; end
                    ADDR_DATA0 [7:2]: begin s_axil_rdata <= puf_response[31:0];             s_axil_rresp <= 2'b00; end
                    ADDR_DATA1 [7:2]: begin s_axil_rdata <= puf_response[63:32];            s_axil_rresp <= 2'b00; end
                    ADDR_DATA2 [7:2]: begin s_axil_rdata <= puf_response[95:64];            s_axil_rresp <= 2'b00; end
                    ADDR_DATA3 [7:2]: begin s_axil_rdata <= puf_response[127:96];           s_axil_rresp <= 2'b00; end
                    ADDR_DEVID [7:2]: begin s_axil_rdata <= SIM_DEVICE_FINGERPRINT[31:0];   s_axil_rresp <= 2'b00; end
                    default:          begin s_axil_rdata <= 32'hDEAD_BEEF;                  s_axil_rresp <= 2'b10; end  // SLVERR
                endcase
            end
        end
    end

    // =========================================================================
    // PUF Core: conditional generate
    // =========================================================================
    generate
    if (SIMULATION == 1) begin : g_sim

        // -----------------------------------------------------------------
        // Behavioral simulation model
        // -----------------------------------------------------------------
        // FSM states
        localparam [1:0]
            SS_IDLE    = 2'd0,
            SS_MEASURE = 2'd1,
            SS_DONE    = 2'd2;

        reg [1:0]                  sim_state;
        reg [SIM_WINDOW_WIDTH-1:0] sim_timer;
        reg [31:0]                 lfsr;

        always @(posedge aclk) begin
            if (!aresetn) begin
                sim_state    <= SS_IDLE;
                sim_timer    <= {SIM_WINDOW_WIDTH{1'b0}};
                lfsr         <= SIM_LFSR_SEED;
                puf_busy     <= 1'b0;
                puf_done     <= 1'b0;
                puf_response <= {N_PAIRS{1'b0}};
            end else begin
                // LFSR advances every cycle for noise diversity
                lfsr <= f_lfsr_next(lfsr);

                case (sim_state)
                    SS_IDLE: begin
                        if (puf_start) begin
                            sim_state <= SS_MEASURE;
                            sim_timer <= {SIM_WINDOW_WIDTH{1'b0}};
                            puf_busy  <= 1'b1;
                            puf_done  <= 1'b0;
                        end
                    end

                    SS_MEASURE: begin
                        sim_timer <= sim_timer + 1'b1;
                        // Transition when timer wraps to all-ones
                        if (&sim_timer) begin
                            // Compute noisy response at end of window
                            // Stable bits (NOISE_MASK=0): always equal FINGERPRINT
                            // Unstable bits (NOISE_MASK=1): XOR with LFSR noise
                            puf_response <= SIM_DEVICE_FINGERPRINT ^
                                            (f_gen_noise(lfsr) & SIM_NOISE_MASK);
                            puf_busy  <= 1'b0;
                            puf_done  <= 1'b1;
                            sim_state <= SS_DONE;
                        end
                    end

                    SS_DONE: begin
                        // Stay done until re-triggered
                        if (puf_start) begin
                            sim_state <= SS_MEASURE;
                            sim_timer <= {SIM_WINDOW_WIDTH{1'b0}};
                            puf_busy  <= 1'b1;
                            puf_done  <= 1'b0;
                        end
                    end

                    default: sim_state <= SS_IDLE;
                endcase
            end
        end

    end else begin : g_synth

        // -----------------------------------------------------------------
        // Synthesis path: real ring oscillators
        // -----------------------------------------------------------------
        // Use intermediate wires for controller outputs, then register into
        // the system clock domain via always blocks (avoids reg/wire conflict).
        wire ctrl_clear, ctrl_ro_enable, ctrl_latch;
        wire ctrl_vote_clear, ctrl_vote_done;
        wire ctrl_busy_w, ctrl_done_w;

        puf_controller #(
            .WINDOW_WIDTH (WINDOW_WIDTH),
            .REP_COUNT    (REP_COUNT)
        ) u_ctrl (
            .clk             (aclk),
            .rst_n           (aresetn),
            .start_i         (puf_start),
            .window_cycles_i ({WINDOW_WIDTH{1'b1}}),   // max window
            .clear_o         (ctrl_clear),
            .ro_enable_o     (ctrl_ro_enable),
            .latch_o         (ctrl_latch),
            .vote_clear_o    (ctrl_vote_clear),
            .vote_done_o     (ctrl_vote_done),
            .busy_o          (ctrl_busy_w),
            .done_o          (ctrl_done_w)
        );

        // Register controller status (avoids direct wire-to-reg drive)
        always @(posedge aclk) begin
            if (!aresetn) begin
                puf_busy <= 1'b0;
                puf_done <= 1'b0;
            end else begin
                puf_busy <= ctrl_busy_w;
                puf_done <= ctrl_done_w;
            end
        end

        // N_PAIRS ring oscillator pairs and comparators
        wire [N_PAIRS-1:0] ro_a_out, ro_b_out, pair_result;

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
                .sys_clk      (aclk),
                .rst_n        (aresetn),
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

        // pair_result[*] = ro_pair_comparator.result_o, which is itself a
        // registered output that only changes on vote_done. Re-registering
        // it here would either need a one-cycle delayed enable or duplicate
        // the existing flop — instead the wrapper drives puf_response
        // combinationally from pair_result.
        always @(*) puf_response = pair_result;

    end
    endgenerate

endmodule
