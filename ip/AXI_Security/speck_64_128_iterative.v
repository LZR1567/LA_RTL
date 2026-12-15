module speck_64_128_iterative (
  input  wire        clk,
  input  wire        resetn,
  // Control
  input  wire        start,           // Start encryption (1-cycle pulse)
  output reg         done,            // Encryption complete (1-cycle pulse)
  // Data
  input  wire [127:0] key_in,         // 128-bit Device Key
  input  wire [63:0]  pt_in,          // 64-bit Plaintext (Padded Address)
  output wire [63:0]  ct_out          // 64-bit Ciphertext
);

  localparam ROUNDS = 27;

  //==========================================================================
  // Rotation Functions (32-bit)
  //==========================================================================
  function [31:0] ROTR_32;
    input [31:0] x;
    input [4:0]  s;
    begin
      ROTR_32 = (x >> s) | (x << (32 - s));
    end
  endfunction

  function [31:0] ROTL_32;
    input [31:0] x;
    input [4:0]  s;
    begin
      ROTL_32 = (x << s) | (x >> (32 - s));
    end
  endfunction

  //==========================================================================
  // State Machine
  //==========================================================================
  localparam S_IDLE = 2'd0;
  localparam S_RUN  = 2'd1;
  localparam S_DONE = 2'd2;

  reg [1:0] state, state_next;
  reg [4:0] round_cnt;

  //==========================================================================
  // Datapath Registers
  //==========================================================================
  reg [31:0] x_reg, y_reg;  // 64-bit data block (x=upper, y=lower)

  //==========================================================================
  // Key Schedule Registers (for m=4)
  //==========================================================================
  reg [31:0] k_reg;      // Current round key
  reg [31:0] l0_reg;     // Key schedule state l[0]
  reg [31:0] l1_reg;     // Key schedule state l[1]
  reg [31:0] l2_reg;     // Key schedule state l[2]

  //==========================================================================
  // Round Function (Data Path)
  //==========================================================================
  wire [31:0] x_next;
  wire [31:0] y_next;

  assign x_next = (ROTR_32(x_reg, 8) + y_reg) ^ k_reg;
  assign y_next = ROTL_32(y_reg, 3) ^ x_next;

  //==========================================================================
  // SPECK-64/128 Key Schedule (m=4)
  //==========================================================================
  wire [31:0] l_next;
  wire [31:0] k_next;
  wire [31:0] l0_next, l1_next, l2_next;

  assign l_next = (k_reg + ROTR_32(l0_reg, 8)) ^ {27'd0, round_cnt};
  assign k_next = ROTL_32(k_reg, 3) ^ l_next;

  assign l0_next = l1_reg;
  assign l1_next = l2_reg;
  assign l2_next = l_next;

  assign ct_out = {x_reg, y_reg};

  //==========================================================================
  // State Machine Register
  //==========================================================================
  always @(posedge clk or negedge resetn) begin
    if (!resetn)
      state <= S_IDLE;
    else
      state <= state_next;
  end

  //==========================================================================
  // State Machine Combinational Logic
  //==========================================================================
  always @(*) begin
    state_next = state;
    done       = 1'b0;
    
    case (state)
      S_IDLE: begin
        if (start)
          state_next = S_RUN;
      end
      
      S_RUN: begin
        if (round_cnt == (ROUNDS - 1))
          state_next = S_DONE;
      end
      
      S_DONE: begin
        done       = 1'b1;
        state_next = S_IDLE;
      end
      
      default: state_next = S_IDLE;
    endcase
  end

  //==========================================================================
  // Datapath & Key Schedule Sequential Logic
  //==========================================================================
  always @(posedge clk or negedge resetn) begin
    if (!resetn) begin
      round_cnt <= 5'd0;
      x_reg     <= 32'd0;
      y_reg     <= 32'd0;
      k_reg     <= 32'd0;
      l0_reg    <= 32'd0;
      l1_reg    <= 32'd0;
      l2_reg    <= 32'd0;
    end else begin
      case (state)
        S_IDLE: begin
          if (start) begin
            x_reg     <= pt_in[63:32];
            y_reg     <= pt_in[31:0];
            k_reg     <= key_in[31:0];
            l0_reg    <= key_in[63:32];
            l1_reg    <= key_in[95:64];
            l2_reg    <= key_in[127:96];
            round_cnt <= 5'd0;
          end
        end
        
        S_RUN: begin
          x_reg     <= x_next;
          y_reg     <= y_next;
          k_reg     <= k_next;
          l0_reg    <= l0_next;
          l1_reg    <= l1_next;
          l2_reg    <= l2_next;
          round_cnt <= round_cnt + 1'b1;
        end
        
        S_DONE: begin

        end
      endcase
    end
  end

endmodule