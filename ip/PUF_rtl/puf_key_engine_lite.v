`timescale 1ns / 1ps
// ============================================================================
// puf_key_engine_lite.v
// ----------------------------------------------------------------------------
// Lightweight PUF post-processing / secure-boot demo engine.
//
// Purpose:
//   Connects to existing confreg_puf and implements a simplified hardware
//   version of the software flow:
//     ENROLL    : multi-sample PUF -> stable-bit mask -> root key -> stored MAC
//     REPRODUCE : re-measure PUF -> helper-integrity check -> root key
//     VERIFY    : recompute MAC over MSG[255:0] and compare with stored MAC
//     HMAC      : compute MAC over MSG[255:0] with current root key
//     ZEROIZE   : clear secrets and status
//
// IMPORTANT SECURITY NOTE:
//   The hash/HMAC/KDF below is a lightweight demonstrator mixer, NOT standard
//   SHA-256/HMAC-SHA256.  It is synthesizable and useful for function-level
//   FPGA/TEE demos.  For real security, replace lite_hash512()/lite_hmac256()
//   with a certified SHA-256/HMAC-SHA256/KDF core.
//
// Integration idea in confreg:
//   wire        pufkey_hit;
//   wire [31:0] pufkey_rdata;
//   puf_key_engine_lite #(...) u_puf_key_engine (...);
//
//   In read mux/case, give pufkey_hit priority or add these addresses.
// ============================================================================

`ifndef PUF_KEY_ENGINE_LITE_DEFS
`define PUF_KEY_ENGINE_LITE_DEFS

// Original PUF-compatible registers
`define PUF_CTRL_ADDR          16'hd000
`define PUF_STATUS_ADDR        16'hd010
`define PUF_DATA0_ADDR         16'hd020
`define PUF_DATA1_ADDR         16'hd030
`define PUF_DATA2_ADDR         16'hd040
`define PUF_DATA3_ADDR         16'hd050
`define PUF_DEVID_ADDR         16'hd060

// Extended secure-boot / key-engine registers
`define PUF_ROOTKEY0_ADDR      16'hd070
`define PUF_ROOTKEY1_ADDR      16'hd080
`define PUF_ROOTKEY2_ADDR      16'hd090
`define PUF_ROOTKEY3_ADDR      16'hd0a0
`define PUF_ROOTKEY4_ADDR      16'hd0b0
`define PUF_ROOTKEY5_ADDR      16'hd0c0
`define PUF_ROOTKEY6_ADDR      16'hd0d0
`define PUF_ROOTKEY7_ADDR      16'hd0e0

// 256-bit message/image-digest/challenge input, word0 = [31:0]
`define PUF_MSG0_ADDR          16'hd100
`define PUF_MSG1_ADDR          16'hd110
`define PUF_MSG2_ADDR          16'hd120
`define PUF_MSG3_ADDR          16'hd130
`define PUF_MSG4_ADDR          16'hd140
`define PUF_MSG5_ADDR          16'hd150
`define PUF_MSG6_ADDR          16'hd160
`define PUF_MSG7_ADDR          16'hd170

// Enrollment-time stored MAC over MSG using enrolled root key
`define PUF_STOREDMAC0_ADDR    16'hd180
`define PUF_STOREDMAC1_ADDR    16'hd190
`define PUF_STOREDMAC2_ADDR    16'hd1a0
`define PUF_STOREDMAC3_ADDR    16'hd1b0
`define PUF_STOREDMAC4_ADDR    16'hd1c0
`define PUF_STOREDMAC5_ADDR    16'hd1d0
`define PUF_STOREDMAC6_ADDR    16'hd1e0
`define PUF_STOREDMAC7_ADDR    16'hd1f0

// Last computed MAC result
`define PUF_LASTMAC0_ADDR      16'hd200
`define PUF_LASTMAC1_ADDR      16'hd210
`define PUF_LASTMAC2_ADDR      16'hd220
`define PUF_LASTMAC3_ADDR      16'hd230
`define PUF_LASTMAC4_ADDR      16'hd240
`define PUF_LASTMAC5_ADDR      16'hd250
`define PUF_LASTMAC6_ADDR      16'hd260
`define PUF_LASTMAC7_ADDR      16'hd270

// Helper data: stable mask and reference response.  For this lightweight demo,
// REF_RESP is kept in registers so the same design can simulate NVM restore.
// Production designs should protect helper data integrity and avoid exposing
// raw/reference PUF material to non-secure software.
`define PUF_MASK0_ADDR         16'hd280
`define PUF_MASK1_ADDR         16'hd290
`define PUF_MASK2_ADDR         16'hd2a0
`define PUF_MASK3_ADDR         16'hd2b0
`define PUF_REF0_ADDR          16'hd2c0
`define PUF_REF1_ADDR          16'hd2d0
`define PUF_REF2_ADDR          16'hd2e0
`define PUF_REF3_ADDR          16'hd2f0

// Helper-data hash, used to detect helper-data tampering
`define PUF_HELPERHASH0_ADDR   16'hd300
`define PUF_HELPERHASH1_ADDR   16'hd310
`define PUF_HELPERHASH2_ADDR   16'hd320
`define PUF_HELPERHASH3_ADDR   16'hd330
`define PUF_HELPERHASH4_ADDR   16'hd340
`define PUF_HELPERHASH5_ADDR   16'hd350
`define PUF_HELPERHASH6_ADDR   16'hd360
`define PUF_HELPERHASH7_ADDR   16'hd370

`define PUF_FINGERPRINT        128'hdeadbeef_cafebabe_12345678_abcdef01
`define PUF_DEVID              32'habcdef01

`endif

module puf_key_engine_lite #(
    parameter SIMULATION      = 1,
    parameter [127:0] PUF_FINGERPRINT = `PUF_FINGERPRINT,
    parameter [127:0] PUF_NOISE_MASK  = 128'd0,
    parameter [7:0]   PUF_WIN_CYCLES  = 8'd16,
    parameter         REAL_RO_PUF     = 1'b0,
    parameter integer N_PAIRS         = 128,
    parameter integer WINDOW_WIDTH    = 16,
    parameter integer COUNTER_WIDTH   = 20,
    parameter integer ENROLL_SAMPLES  = 8,
    parameter [31:0]  DEVICE_ID       = `PUF_DEVID,
    parameter         ALLOW_DEBUG_READ_SECRET = 1'b1
)(
    input  wire        clk,
    input  wire        rst_n,

    // confreg-like bus side
    input  wire        conf_we,
    input  wire [31:0] conf_addr,
    input  wire [31:0] conf_wdata,
    output wire        hit,
    output reg  [31:0] rdata
);

    // --------------------------------------------------------------------
    // Command encoding written to PUF_CTRL_ADDR / PUF_CMD register
    // --------------------------------------------------------------------
    localparam [3:0] CMD_NONE      = 4'd0;
    localparam [3:0] CMD_ENROLL    = 4'd1;  // multi-sample, make helper/root/stored MAC
    localparam [3:0] CMD_REPRODUCE = 4'd2;  // measure once, check helper, derive root
    localparam [3:0] CMD_VERIFY    = 4'd3;  // compare current MAC(MSG) with stored MAC
    localparam [3:0] CMD_HMAC      = 4'd4;  // compute current MAC(MSG), no compare
    localparam [3:0] CMD_ZEROIZE   = 4'd5;  // clear secrets/status
    localparam [3:0] CMD_RAW       = 4'd6;  // raw PUF measure only

    // FSM encoding.  The post-processing states reuse one small iterative
    // hash engine instead of expanding every KDF/HMAC call into combinational
    // logic.  That keeps the PUF path routable in the full SoC.
    localparam [4:0] ST_IDLE             = 5'd0;
    localparam [4:0] ST_START_PUF        = 5'd1;
    localparam [4:0] ST_WAIT_PUF         = 5'd2;
    // Wait until old done is deasserted / busy is observed after a new start.
    // This prevents treating the previous measurement's level-done as a new result.
    localparam [4:0] ST_WAIT_PUF_ARM     = 5'd3;
    localparam [4:0] ST_ENROLL_NEXT      = 5'd4;
    localparam [4:0] ST_KDF_START        = 5'd5;
    localparam [4:0] ST_KDF_WAIT         = 5'd6;
    localparam [4:0] ST_HELPER_START     = 5'd7;
    localparam [4:0] ST_HELPER_WAIT      = 5'd8;
    localparam [4:0] ST_REPRO_HELP_START = 5'd9;
    localparam [4:0] ST_REPRO_HELP_WAIT  = 5'd10;
    localparam [4:0] ST_REPRO_KDF_START  = 5'd11;
    localparam [4:0] ST_REPRO_KDF_WAIT   = 5'd12;
    localparam [4:0] ST_HMAC_IN_START    = 5'd13;
    localparam [4:0] ST_HMAC_IN_WAIT     = 5'd14;
    localparam [4:0] ST_HMAC_OUT_START   = 5'd15;
    localparam [4:0] ST_HMAC_OUT_WAIT    = 5'd16;
    localparam [4:0] ST_DONE             = 5'd17;

    localparam [223:0] KDF_TAG =
        224'h4b44465f5055465f5445455f524f4f545f4b45595f56315f3031;
    localparam [223:0] HELPER_TAG =
        224'h48454c5045525f444154415f484153485f5055465f56315f3031;
    localparam [255:0] HMAC_IPAD = {8{32'h36363636}};
    localparam [255:0] HMAC_OPAD = {8{32'h5c5c5c5c}};

    wire [15:0] addr16 = conf_addr[15:0];

    assign hit = ((addr16 >= 16'hd000) && (addr16 <= 16'hd370));

    // --------------------------------------------------------------------
    // Internal registers
    // --------------------------------------------------------------------
    reg  [4:0]   state;
    reg  [3:0]   active_cmd;
    reg          done_r;
    reg          key_valid_r;
    reg          enrolled_r;
    reg          verify_ok_r;
    reg          verify_fail_r;
    reg          helper_bad_r;
    reg          raw_ready_r;

    reg  [7:0]   sample_count;
    reg  [127:0] raw_response_r;
    reg  [127:0] ref_response_r;
    reg  [127:0] stable_mask_r;
    reg  [255:0] msg_r;
    reg  [255:0] root_key_r;
    reg  [255:0] stored_mac_r;
    reg  [255:0] last_mac_r;
    reg  [255:0] helper_hash_r;

    reg          puf_start_r;
    wire         puf_busy_w;
    wire         puf_done_w;
    wire [127:0] puf_response_w;

    wire         busy_r = (state != ST_IDLE);

    reg          hash_start_r;
    reg  [511:0] hash_din_r;
    wire         hash_busy_w;
    wire         hash_done_w;
    wire [255:0] hash_result_w;
    reg  [255:0] hmac_inner_r;

    // --------------------------------------------------------------------
    // Existing PUF front-end
    // --------------------------------------------------------------------
    confreg_puf #(
        .SIMULATION      (SIMULATION),
        .REAL_RO_PUF     (REAL_RO_PUF),
        .PUF_FINGERPRINT (PUF_FINGERPRINT),
        .PUF_NOISE_MASK  (PUF_NOISE_MASK),
        .PUF_WIN_CYCLES  (PUF_WIN_CYCLES),
        .N_PAIRS         (N_PAIRS),
        .WINDOW_WIDTH    (WINDOW_WIDTH),
        .COUNTER_WIDTH   (COUNTER_WIDTH)
    ) u_confreg_puf (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (puf_start_r),
        .busy     (puf_busy_w),
        .done     (puf_done_w),
        .response (puf_response_w)
    );

    lite_hash512_iter u_hash (
        .clk    (clk),
        .rst_n  (rst_n),
        .start  (hash_start_r),
        .din    (hash_din_r),
        .busy   (hash_busy_w),
        .done   (hash_done_w),
        .digest (hash_result_w)
    );

    // --------------------------------------------------------------------
    // Register writes
    // --------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            active_cmd     <= CMD_NONE;
            done_r         <= 1'b0;
            key_valid_r    <= 1'b0;
            enrolled_r     <= 1'b0;
            verify_ok_r    <= 1'b0;
            verify_fail_r  <= 1'b0;
            helper_bad_r   <= 1'b0;
            raw_ready_r    <= 1'b0;
            sample_count   <= 8'd0;
            raw_response_r <= 128'd0;
            ref_response_r <= 128'd0;
            stable_mask_r  <= 128'd0;
            msg_r          <= 256'd0;
            root_key_r     <= 256'd0;
            stored_mac_r   <= 256'd0;
            last_mac_r     <= 256'd0;
            helper_hash_r  <= 256'd0;
            puf_start_r    <= 1'b0;
            hash_start_r   <= 1'b0;
            hash_din_r     <= 512'd0;
            hmac_inner_r   <= 256'd0;
        end else begin
            puf_start_r <= 1'b0; // default: one-cycle pulse
            hash_start_r <= 1'b0;

            // Data/helper registers can be written while idle.
            // This allows software/TEE to restore helper data and stored MAC
            // from non-volatile memory before CMD_REPRODUCE/CMD_VERIFY.
            if (conf_we && (state == ST_IDLE)) begin
                case (addr16)
                    `PUF_MSG0_ADDR:       msg_r[ 31:  0] <= conf_wdata;
                    `PUF_MSG1_ADDR:       msg_r[ 63: 32] <= conf_wdata;
                    `PUF_MSG2_ADDR:       msg_r[ 95: 64] <= conf_wdata;
                    `PUF_MSG3_ADDR:       msg_r[127: 96] <= conf_wdata;
                    `PUF_MSG4_ADDR:       msg_r[159:128] <= conf_wdata;
                    `PUF_MSG5_ADDR:       msg_r[191:160] <= conf_wdata;
                    `PUF_MSG6_ADDR:       msg_r[223:192] <= conf_wdata;
                    `PUF_MSG7_ADDR:       msg_r[255:224] <= conf_wdata;

                    `PUF_STOREDMAC0_ADDR: stored_mac_r[ 31:  0] <= conf_wdata;
                    `PUF_STOREDMAC1_ADDR: stored_mac_r[ 63: 32] <= conf_wdata;
                    `PUF_STOREDMAC2_ADDR: stored_mac_r[ 95: 64] <= conf_wdata;
                    `PUF_STOREDMAC3_ADDR: stored_mac_r[127: 96] <= conf_wdata;
                    `PUF_STOREDMAC4_ADDR: stored_mac_r[159:128] <= conf_wdata;
                    `PUF_STOREDMAC5_ADDR: stored_mac_r[191:160] <= conf_wdata;
                    `PUF_STOREDMAC6_ADDR: stored_mac_r[223:192] <= conf_wdata;
                    `PUF_STOREDMAC7_ADDR: stored_mac_r[255:224] <= conf_wdata;

                    `PUF_MASK0_ADDR:      stable_mask_r[ 31:  0] <= conf_wdata;
                    `PUF_MASK1_ADDR:      stable_mask_r[ 63: 32] <= conf_wdata;
                    `PUF_MASK2_ADDR:      stable_mask_r[ 95: 64] <= conf_wdata;
                    `PUF_MASK3_ADDR:      stable_mask_r[127: 96] <= conf_wdata;

                    `PUF_REF0_ADDR:       ref_response_r[ 31:  0] <= conf_wdata;
                    `PUF_REF1_ADDR:       ref_response_r[ 63: 32] <= conf_wdata;
                    `PUF_REF2_ADDR:       ref_response_r[ 95: 64] <= conf_wdata;
                    `PUF_REF3_ADDR:       ref_response_r[127: 96] <= conf_wdata;

                    `PUF_HELPERHASH0_ADDR: helper_hash_r[ 31:  0] <= conf_wdata;
                    `PUF_HELPERHASH1_ADDR: helper_hash_r[ 63: 32] <= conf_wdata;
                    `PUF_HELPERHASH2_ADDR: helper_hash_r[ 95: 64] <= conf_wdata;
                    `PUF_HELPERHASH3_ADDR: helper_hash_r[127: 96] <= conf_wdata;
                    `PUF_HELPERHASH4_ADDR: helper_hash_r[159:128] <= conf_wdata;
                    `PUF_HELPERHASH5_ADDR: helper_hash_r[191:160] <= conf_wdata;
                    `PUF_HELPERHASH6_ADDR: helper_hash_r[223:192] <= conf_wdata;
                    `PUF_HELPERHASH7_ADDR: helper_hash_r[255:224] <= conf_wdata;

                    default: ;
                endcase
            end

            case (state)
                ST_IDLE: begin
                    if (conf_we && (addr16 == `PUF_CTRL_ADDR)) begin
                        done_r        <= 1'b0;
                        verify_ok_r   <= 1'b0;
                        verify_fail_r <= 1'b0;
                        helper_bad_r  <= 1'b0;
                        raw_ready_r   <= 1'b0;

                        case (conf_wdata[3:0])
                            CMD_ENROLL: begin
                                active_cmd    <= CMD_ENROLL;
                                sample_count  <= 8'd0;
                                stable_mask_r <= {128{1'b1}};
                                state         <= ST_START_PUF;
                            end

                            CMD_REPRODUCE: begin
                                active_cmd    <= CMD_REPRODUCE;
                                state         <= ST_START_PUF;
                            end

                            CMD_VERIFY: begin
                                active_cmd    <= CMD_VERIFY;
                                state         <= ST_HMAC_IN_START;
                            end

                            CMD_HMAC: begin
                                active_cmd    <= CMD_HMAC;
                                state         <= ST_HMAC_IN_START;
                            end

                            CMD_ZEROIZE: begin
                                active_cmd     <= CMD_NONE;
                                done_r         <= 1'b1;
                                key_valid_r    <= 1'b0;
                                enrolled_r     <= 1'b0;
                                verify_ok_r    <= 1'b0;
                                verify_fail_r  <= 1'b0;
                                helper_bad_r   <= 1'b0;
                                raw_ready_r    <= 1'b0;
                                sample_count   <= 8'd0;
                                raw_response_r <= 128'd0;
                                ref_response_r <= 128'd0;
                                stable_mask_r  <= 128'd0;
                                root_key_r     <= 256'd0;
                                stored_mac_r   <= 256'd0;
                                last_mac_r     <= 256'd0;
                                helper_hash_r  <= 256'd0;
                                hmac_inner_r   <= 256'd0;
                            end

                            CMD_RAW: begin
                                active_cmd    <= CMD_RAW;
                                state         <= ST_START_PUF;
                            end

                            default: begin
                                active_cmd <= CMD_NONE;
                            end
                        endcase
                    end
                end

                ST_START_PUF: begin
                    // puf_start_r is registered, so confreg_puf sees it one clock later.
                    // Do not immediately accept puf_done_w, because confreg_puf keeps done
                    // high after the previous measurement until the next start is consumed.
                    puf_start_r <= 1'b1;
                    state       <= ST_WAIT_PUF_ARM;
                end

                ST_WAIT_PUF_ARM: begin
                    // Arm the wait logic only after the old done level has dropped or
                    // the raw PUF core has entered busy.  This makes repeated enrollment
                    // samples and REPRODUCE after ENROLL reliable.
                    if (puf_busy_w || !puf_done_w) begin
                        state <= ST_WAIT_PUF;
                    end
                end

                ST_WAIT_PUF: begin
                    if (puf_done_w) begin
                        raw_response_r <= puf_response_w;
                        raw_ready_r    <= 1'b1;

                        if (active_cmd == CMD_RAW) begin
                            done_r <= 1'b1;
                            state  <= ST_DONE;
                        end else if (active_cmd == CMD_ENROLL) begin
                            state <= ST_ENROLL_NEXT;
                        end else if (active_cmd == CMD_REPRODUCE) begin
                            state <= ST_REPRO_HELP_START;
                        end else begin
                            state <= ST_DONE;
                        end
                    end
                end

                ST_ENROLL_NEXT: begin
                    if (sample_count == 8'd0) begin
                        // First sample: reference response.
                        ref_response_r <= raw_response_r;
                        stable_mask_r  <= {128{1'b1}};
                        sample_count   <= 8'd1;

                        if (ENROLL_SAMPLES <= 1) begin
                            state <= ST_KDF_START;
                        end else begin
                            state <= ST_START_PUF;
                        end
                    end else begin
                        // Subsequent samples: keep only bits that match reference.
                        stable_mask_r <= stable_mask_r & ~(ref_response_r ^ raw_response_r);
                        sample_count  <= sample_count + 8'd1;

                        if (sample_count >= (ENROLL_SAMPLES - 1)) begin
                            state <= ST_KDF_START;
                        end else begin
                            state <= ST_START_PUF;
                        end
                    end
                end

                ST_KDF_START: begin
                    // Enrollment KDF: root = H(ref_response & stable_mask,
                    // stable_mask, DEVICE_ID, "KDF_PUF_TEE_ROOT_KEY_V1_01").
                    hash_din_r   <= {ref_response_r & stable_mask_r,
                                     stable_mask_r,
                                     DEVICE_ID,
                                     KDF_TAG};
                    hash_start_r <= 1'b1;
                    state        <= ST_KDF_WAIT;
                end

                ST_KDF_WAIT: begin
                    if (hash_done_w) begin
                        root_key_r <= hash_result_w;
                        state      <= ST_HELPER_START;
                    end
                end

                ST_HELPER_START: begin
                    hash_din_r   <= {ref_response_r,
                                     stable_mask_r,
                                     DEVICE_ID,
                                     HELPER_TAG};
                    hash_start_r <= 1'b1;
                    state        <= ST_HELPER_WAIT;
                end

                ST_HELPER_WAIT: begin
                    if (hash_done_w) begin
                        helper_hash_r <= hash_result_w;
                        state         <= ST_HMAC_IN_START;
                    end
                end

                ST_REPRO_HELP_START: begin
                    hash_din_r   <= {ref_response_r,
                                     stable_mask_r,
                                     DEVICE_ID,
                                     HELPER_TAG};
                    hash_start_r <= 1'b1;
                    state        <= ST_REPRO_HELP_WAIT;
                end

                ST_REPRO_HELP_WAIT: begin
                    if (hash_done_w) begin
                        // Check helper data integrity first.
                        if (hash_result_w != helper_hash_r) begin
                            helper_bad_r  <= 1'b1;
                            key_valid_r   <= 1'b0;
                            verify_fail_r <= 1'b1;
                            done_r        <= 1'b1;
                            state         <= ST_DONE;
                        end else begin
                            state <= ST_REPRO_KDF_START;
                        end
                    end
                end

                ST_REPRO_KDF_START: begin
                    // Lightweight reconstruction: use only stable bits.
                    // No BCH/RS ECC here; hardware PUF majority vote + stable
                    // mask provides simplified stability.
                    hash_din_r   <= {raw_response_r & stable_mask_r,
                                     stable_mask_r,
                                     DEVICE_ID,
                                     KDF_TAG};
                    hash_start_r <= 1'b1;
                    state        <= ST_REPRO_KDF_WAIT;
                end

                ST_REPRO_KDF_WAIT: begin
                    if (hash_done_w) begin
                        root_key_r  <= hash_result_w;
                        key_valid_r <= 1'b1;
                        enrolled_r  <= 1'b1; // restored helper data is now accepted
                        done_r      <= 1'b1;
                        state       <= ST_DONE;
                    end
                end

                ST_HMAC_IN_START: begin
                    if ((active_cmd != CMD_ENROLL) && !key_valid_r) begin
                        last_mac_r    <= 256'd0;
                        verify_ok_r   <= 1'b0;
                        verify_fail_r <= 1'b1;
                        done_r        <= 1'b1;
                        state         <= ST_DONE;
                    end else begin
                        hash_din_r   <= {root_key_r ^ HMAC_IPAD, msg_r};
                        hash_start_r <= 1'b1;
                        state        <= ST_HMAC_IN_WAIT;
                    end
                end

                ST_HMAC_IN_WAIT: begin
                    if (hash_done_w) begin
                        hmac_inner_r <= hash_result_w;
                        state        <= ST_HMAC_OUT_START;
                    end
                end

                ST_HMAC_OUT_START: begin
                    hash_din_r   <= {root_key_r ^ HMAC_OPAD, hmac_inner_r};
                    hash_start_r <= 1'b1;
                    state        <= ST_HMAC_OUT_WAIT;
                end

                ST_HMAC_OUT_WAIT: begin
                    if (hash_done_w) begin
                        last_mac_r <= hash_result_w;

                        if (active_cmd == CMD_ENROLL) begin
                            stored_mac_r <= hash_result_w;
                            key_valid_r  <= 1'b1;
                            enrolled_r   <= 1'b1;
                            done_r       <= 1'b1;
                            state        <= ST_DONE;
                        end else if (active_cmd == CMD_VERIFY) begin
                            verify_ok_r   <= (hash_result_w == stored_mac_r);
                            verify_fail_r <= (hash_result_w != stored_mac_r);
                            done_r        <= 1'b1;
                            state         <= ST_DONE;
                        end else begin
                            done_r <= 1'b1;
                            state  <= ST_DONE;
                        end
                    end
                end

                ST_DONE: begin
                    active_cmd <= CMD_NONE;
                    state      <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

    // --------------------------------------------------------------------
    // Reads
    // --------------------------------------------------------------------
    always @(*) begin
        case (addr16)
            `PUF_CTRL_ADDR:       rdata = {28'd0, active_cmd};
            `PUF_STATUS_ADDR:     rdata = {16'h0001,         // bit[31:16] version = 1
                                           7'd0,
                                           puf_busy_w,        // bit[8]  raw PUF core busy
                                           raw_ready_r,       // bit[7]  raw_response_r valid
                                           helper_bad_r,      // bit[6]  helper hash mismatch
                                           verify_fail_r,     // bit[5]  MAC verify failed
                                           verify_ok_r,       // bit[4]  MAC verify passed
                                           enrolled_r,        // bit[3]  enrollment data valid
                                           key_valid_r,       // bit[2]  root_key_r valid
                                           done_r,            // bit[1]  command done, compatible with old driver
                                           (busy_r | puf_busy_w)}; // bit[0] busy, compatible with old driver
            `PUF_DATA0_ADDR:      rdata = raw_response_r[ 31:  0];
            `PUF_DATA1_ADDR:      rdata = raw_response_r[ 63: 32];
            `PUF_DATA2_ADDR:      rdata = raw_response_r[ 95: 64];
            `PUF_DATA3_ADDR:      rdata = raw_response_r[127: 96];
            `PUF_DEVID_ADDR:      rdata = DEVICE_ID;

            `PUF_ROOTKEY0_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[ 31:  0] : 32'd0;
            `PUF_ROOTKEY1_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[ 63: 32] : 32'd0;
            `PUF_ROOTKEY2_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[ 95: 64] : 32'd0;
            `PUF_ROOTKEY3_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[127: 96] : 32'd0;
            `PUF_ROOTKEY4_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[159:128] : 32'd0;
            `PUF_ROOTKEY5_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[191:160] : 32'd0;
            `PUF_ROOTKEY6_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[223:192] : 32'd0;
            `PUF_ROOTKEY7_ADDR:   rdata = ALLOW_DEBUG_READ_SECRET ? root_key_r[255:224] : 32'd0;

            `PUF_MSG0_ADDR:       rdata = msg_r[ 31:  0];
            `PUF_MSG1_ADDR:       rdata = msg_r[ 63: 32];
            `PUF_MSG2_ADDR:       rdata = msg_r[ 95: 64];
            `PUF_MSG3_ADDR:       rdata = msg_r[127: 96];
            `PUF_MSG4_ADDR:       rdata = msg_r[159:128];
            `PUF_MSG5_ADDR:       rdata = msg_r[191:160];
            `PUF_MSG6_ADDR:       rdata = msg_r[223:192];
            `PUF_MSG7_ADDR:       rdata = msg_r[255:224];

            `PUF_STOREDMAC0_ADDR: rdata = stored_mac_r[ 31:  0];
            `PUF_STOREDMAC1_ADDR: rdata = stored_mac_r[ 63: 32];
            `PUF_STOREDMAC2_ADDR: rdata = stored_mac_r[ 95: 64];
            `PUF_STOREDMAC3_ADDR: rdata = stored_mac_r[127: 96];
            `PUF_STOREDMAC4_ADDR: rdata = stored_mac_r[159:128];
            `PUF_STOREDMAC5_ADDR: rdata = stored_mac_r[191:160];
            `PUF_STOREDMAC6_ADDR: rdata = stored_mac_r[223:192];
            `PUF_STOREDMAC7_ADDR: rdata = stored_mac_r[255:224];

            `PUF_LASTMAC0_ADDR:   rdata = last_mac_r[ 31:  0];
            `PUF_LASTMAC1_ADDR:   rdata = last_mac_r[ 63: 32];
            `PUF_LASTMAC2_ADDR:   rdata = last_mac_r[ 95: 64];
            `PUF_LASTMAC3_ADDR:   rdata = last_mac_r[127: 96];
            `PUF_LASTMAC4_ADDR:   rdata = last_mac_r[159:128];
            `PUF_LASTMAC5_ADDR:   rdata = last_mac_r[191:160];
            `PUF_LASTMAC6_ADDR:   rdata = last_mac_r[223:192];
            `PUF_LASTMAC7_ADDR:   rdata = last_mac_r[255:224];

            `PUF_MASK0_ADDR:      rdata = stable_mask_r[ 31:  0];
            `PUF_MASK1_ADDR:      rdata = stable_mask_r[ 63: 32];
            `PUF_MASK2_ADDR:      rdata = stable_mask_r[ 95: 64];
            `PUF_MASK3_ADDR:      rdata = stable_mask_r[127: 96];

            `PUF_REF0_ADDR:       rdata = ALLOW_DEBUG_READ_SECRET ? ref_response_r[ 31:  0] : 32'd0;
            `PUF_REF1_ADDR:       rdata = ALLOW_DEBUG_READ_SECRET ? ref_response_r[ 63: 32] : 32'd0;
            `PUF_REF2_ADDR:       rdata = ALLOW_DEBUG_READ_SECRET ? ref_response_r[ 95: 64] : 32'd0;
            `PUF_REF3_ADDR:       rdata = ALLOW_DEBUG_READ_SECRET ? ref_response_r[127: 96] : 32'd0;

            `PUF_HELPERHASH0_ADDR: rdata = helper_hash_r[ 31:  0];
            `PUF_HELPERHASH1_ADDR: rdata = helper_hash_r[ 63: 32];
            `PUF_HELPERHASH2_ADDR: rdata = helper_hash_r[ 95: 64];
            `PUF_HELPERHASH3_ADDR: rdata = helper_hash_r[127: 96];
            `PUF_HELPERHASH4_ADDR: rdata = helper_hash_r[159:128];
            `PUF_HELPERHASH5_ADDR: rdata = helper_hash_r[191:160];
            `PUF_HELPERHASH6_ADDR: rdata = helper_hash_r[223:192];
            `PUF_HELPERHASH7_ADDR: rdata = helper_hash_r[255:224];

            default:              rdata = 32'd0;
        endcase
    end

endmodule

// ---------------------------------------------------------------------------
// Iterative version of the previous lite_hash512() function.
// One 32-bit mixing round is evaluated per clock, replacing a large unrolled
// combinational network with a compact shared datapath.
// ---------------------------------------------------------------------------
module lite_hash512_iter (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         start,
    input  wire [511:0] din,
    output reg          busy,
    output reg          done,
    output reg  [255:0] digest
);
    reg [5:0]  round_r;
    reg [31:0] h0, h1, h2, h3, h4, h5, h6, h7;
    reg [31:0] w [0:15];

    reg [3:0]  wi;
    reg [31:0] t1;
    reg [31:0] t2;
    reg [31:0] nh0, nh1, nh2, nh3, nh4, nh5, nh6, nh7;
    reg [31:0] nw;
    integer i;

    function [31:0] rol32;
        input [31:0] x;
        input [4:0]  n;
        begin
            if (n == 5'd0)
                rol32 = x;
            else
                rol32 = (x << n) | (x >> (6'd32 - {1'b0, n}));
        end
    endfunction

    always @(*) begin
        wi = round_r[3:0];

        t1 = h7
           + (rol32(h4, 5'd6) ^ rol32(h4, 5'd11) ^ rol32(h4, 5'd25))
           + ((h4 & h5) ^ ((~h4) & h6))
           + w[wi]
           + (32'h9e3779b9 ^ {26'd0, round_r});

        t2 = (rol32(h0, 5'd2) ^ rol32(h0, 5'd13) ^ rol32(h0, 5'd22))
           + ((h0 & h1) ^ (h0 & h2) ^ (h1 & h2));

        nh7 = h6;
        nh6 = h5;
        nh5 = h4;
        nh4 = h3 + t1;
        nh3 = h2;
        nh2 = h1;
        nh1 = h0;
        nh0 = t1 + t2;

        nw = w[wi]
           + (rol32(w[(round_r + 6'd1)  & 6'h0f], 5'd7)
           ^  rol32(w[(round_r + 6'd14) & 6'h0f], 5'd18)
           ^  {26'd0, round_r});
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy    <= 1'b0;
            done    <= 1'b0;
            digest  <= 256'd0;
            round_r <= 6'd0;
            h0 <= 32'd0; h1 <= 32'd0; h2 <= 32'd0; h3 <= 32'd0;
            h4 <= 32'd0; h5 <= 32'd0; h6 <= 32'd0; h7 <= 32'd0;
            for (i = 0; i < 16; i = i + 1) begin
                w[i] <= 32'd0;
            end
        end else begin
            done <= 1'b0;

            if (start && !busy) begin
                busy    <= 1'b1;
                round_r <= 6'd0;
                h0 <= 32'h6a09e667; h1 <= 32'hbb67ae85;
                h2 <= 32'h3c6ef372; h3 <= 32'ha54ff53a;
                h4 <= 32'h510e527f; h5 <= 32'h9b05688c;
                h6 <= 32'h1f83d9ab; h7 <= 32'h5be0cd19;
                for (i = 0; i < 16; i = i + 1) begin
                    w[i] <= din[i*32 +: 32];
                end
            end else if (busy) begin
                h0 <= nh0; h1 <= nh1; h2 <= nh2; h3 <= nh3;
                h4 <= nh4; h5 <= nh5; h6 <= nh6; h7 <= nh7;
                w[wi] <= nw;

                if (round_r == 6'd31) begin
                    digest <= {nh7 ^ 32'hc1059ed8,
                               nh6 ^ 32'h367cd507,
                               nh5 ^ 32'h3070dd17,
                               nh4 ^ 32'hf70e5939,
                               nh3 ^ 32'hffc00b31,
                               nh2 ^ 32'h68581511,
                               nh1 ^ 32'h64f98fa7,
                               nh0 ^ 32'hbefa4fa4};
                    busy <= 1'b0;
                    done <= 1'b1;
                end else begin
                    round_r <= round_r + 6'd1;
                end
            end
        end
    end
endmodule
