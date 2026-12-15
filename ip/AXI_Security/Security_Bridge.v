module Security_Bridge 
#(parameter SIMULATION=1'b0)
(
  input  wire          sys_clk      ,
  input  wire          sys_resetn   ,
  
  input  wire [31:0]   secure_start_addr  ,     //Security
  input  wire [31:0]   secure_end_addr    ,     
  output wire          integrity_error_from_checker,
  output wire          secure_boot_success,
  output wire          secure_boot_failure,
  
  
  input  wire          cpu_sync_awvalid ,
  output wire          cpu_sync_awready ,
  input  wire [31:0]   cpu_sync_awaddr  ,
  input  wire [3:0]    cpu_sync_awid    ,
  input  wire [7:0]    cpu_sync_awlen   ,
  input  wire [2:0]    cpu_sync_awsize  ,
  input  wire [1:0]    cpu_sync_awburst ,
  input  wire [0:0]    cpu_sync_awlock  ,
  input  wire [3:0]    cpu_sync_awcache ,
  input  wire [2:0]    cpu_sync_awprot  ,
  input  wire          cpu_sync_wvalid  ,
  output wire          cpu_sync_wready  ,
  input  wire [31:0]   cpu_sync_wdata   ,
  input  wire [3:0]    cpu_sync_wstrb   ,
  input  wire          cpu_sync_wlast   ,
  output wire          cpu_sync_bvalid  ,
  input  wire          cpu_sync_bready  ,
  output wire [3:0]    cpu_sync_bid     ,
  output wire [1:0]    cpu_sync_bresp   ,
  input  wire          cpu_sync_arvalid ,
  output wire          cpu_sync_arready ,
  input  wire [31:0]   cpu_sync_araddr  ,
  input  wire [3:0]    cpu_sync_arid    ,
  input  wire [7:0]    cpu_sync_arlen   ,
  input  wire [2:0]    cpu_sync_arsize  ,
  input  wire [1:0]    cpu_sync_arburst ,
  input  wire [0:0]    cpu_sync_arlock  ,
  input  wire [3:0]    cpu_sync_arcache ,
  input  wire [2:0]    cpu_sync_arprot  ,
  output wire          cpu_sync_rvalid  ,
  input  wire          cpu_sync_rready  ,
  output wire [31:0]   cpu_sync_rdata   ,
  output wire [3:0]    cpu_sync_rid     ,
  output wire [1:0]    cpu_sync_rresp   ,
  output wire          cpu_sync_rlast   ,
  
  output wire          security_awvalid ,
  input  wire          security_awready ,
  output wire [31:0]   security_awaddr  ,
  output wire [3:0]    security_awid    ,
  output wire [7:0]    security_awlen   ,
  output wire [2:0]    security_awsize  ,
  output wire [1:0]    security_awburst ,
  output wire [0:0]    security_awlock  ,
  output wire [3:0]    security_awcache ,
  output wire [2:0]    security_awprot  ,
  output wire          security_wvalid  ,
  input  wire          security_wready  ,
  output wire [31:0]   security_wdata   ,
  output wire [3:0]    security_wstrb   ,
  output wire          security_wlast   ,
  input  wire          security_bvalid  ,
  output wire          security_bready  ,
  input  wire [3:0]    security_bid     ,
  input  wire [1:0]    security_bresp   ,
  output wire          security_arvalid ,
  input  wire          security_arready ,
  output wire [31:0]   security_araddr  ,
  output wire [3:0]    security_arid    ,
  output wire [7:0]    security_arlen   ,
  output wire [2:0]    security_arsize  ,
  output wire [1:0]    security_arburst ,
  output wire [0:0]    security_arlock  ,
  output wire [3:0]    security_arcache ,
  output wire [2:0]    security_arprot  ,
  input  wire          security_rvalid  ,
  output wire          security_rready  ,
  input  wire [31:0]   security_rdata   ,
  input  wire [3:0]    security_rid     ,
  input  wire [1:0]    security_rresp   ,
  input  wire          security_rlast           
);
/**********************1、Data Confidentiality Protection ****************************************/
//============================================================================
// Security Region Check Functions
//============================================================================
//localparam [31:0] SECURE_REGION_START = (SIMULATION == 1'b1) ? 32'h1c08_0000 : 32'h7ffc_0000;
//localparam [31:0] SECURE_REGION_END   = (SIMULATION == 1'b1) ? 32'h1c10_0000 : 32'h7ffe_0000;

// 定义一个寄存器，使用 generate 语句在不同条件下赋值
wire [31:0] SECURE_REGION_START;
wire [31:0] SECURE_REGION_END;

generate 
    if (SIMULATION == 1'b1) begin : sim_mode
        assign SECURE_REGION_START = secure_start_addr;
        assign SECURE_REGION_END   = secure_end_addr;
    end else begin : real_mode    
        assign SECURE_REGION_START = 32'h7ffc_0000;
        assign SECURE_REGION_END   = 32'h7ffe_0000;
    end
endgenerate

/*
function is_secure_addr;
  input [31:0] addr;
  begin
    is_secure_addr = (addr >= SECURE_REGION_START) && (addr < SECURE_REGION_END);
  end
endfunction
*/
function is_secure_addr;
  input [31:0] addr;
  input [31:0] start_addr; // 将边界作为输入
  input [31:0] end_addr;
  begin
    is_secure_addr = (addr >= start_addr) && (addr < end_addr);
  end
endfunction


//============================================================================
// Write Read Channel State Machine  
//============================================================================
localparam W_IDLE       = 3'd0;    //等待写地址
localparam W_KEY_GEN    = 3'd1;    //生成加密密钥
localparam W_ADDR_WAIT  = 3'd2;    //等待下游 AW 通道 ready
localparam W_DATA_TRANS = 3'd3;    //进行写数据传输
localparam W_RESP       = 3'd4;    //等待写响应
reg [2:0] w_state, w_state_next;

localparam R_IDLE       = 3'd0;    // 等待读地址 
localparam R_KEY_GEN    = 3'd1;    // 生成解密密钥 
localparam R_ADDR_WAIT  = 3'd2;    // 等待下游 AR 通道 ready 
localparam R_DATA_TRANS = 3'd3;    // 进行读数据传输 
reg [2:0] r_state, r_state_next;
//============================================================================
//Key Generation (SPECK) Wires and Instantiation
//============================================================================
localparam [127:0] DEVICE_KEY = 128'h0F0E_0D0C_0B0A_0908_0706_0504_0302_0100; //可接PUF
wire        w_key_gen_start;
wire [63:0] w_speck_pt_in;
wire [63:0] w_speck_ct_out;
wire        w_key_gen_done;
wire        r_key_gen_start;
wire [63:0] r_speck_pt_in;
wire [63:0] r_speck_ct_out;
wire        r_key_gen_done;

assign w_key_gen_start = (w_state == W_KEY_GEN);
assign r_key_gen_start = (r_state == R_KEY_GEN);
assign w_speck_pt_in = {32'd0, w_base_addr[31:4], 4'd0};
assign r_speck_pt_in = {32'd0, r_base_addr[31:4], 4'd0};
speck_64_128_iterative w_speck_gen (
  .clk        (sys_clk),
  .resetn     (sys_resetn),
  .start      (w_key_gen_start),
  .key_in     (DEVICE_KEY),
  .pt_in      (w_speck_pt_in),
  .ct_out     (w_speck_ct_out),
  .done       (w_key_gen_done)
);
speck_64_128_iterative r_speck_gen (
  .clk        (sys_clk),
  .resetn     (sys_resetn),
  .start      (r_key_gen_start),
  .key_in     (DEVICE_KEY),
  .pt_in      (r_speck_pt_in),
  .ct_out     (r_speck_ct_out),
  .done       (r_key_gen_done)
);

//============================================================================
// Write Channel State Machine
//============================================================================
always @(posedge sys_clk or negedge sys_resetn) begin
  if (!sys_resetn)
    w_state <= W_IDLE;
  else
    w_state <= w_state_next;
end

always @(*) begin
  w_state_next = w_state;
  case (w_state)
    W_IDLE:begin
      if (cpu_sync_awvalid) begin
        if (is_secure_addr(cpu_sync_awaddr, SECURE_REGION_START, SECURE_REGION_END))
          w_state_next = W_KEY_GEN  ;  
        else
          w_state_next = W_ADDR_WAIT;
      end
    end
    
    W_KEY_GEN: begin
        if (w_key_gen_done)
        w_state_next = W_ADDR_WAIT;
        else
        w_state_next = W_KEY_GEN; // Stay in this state
    end
    
    W_ADDR_WAIT: begin
      if (security_awready)
        w_state_next = W_DATA_TRANS;
    end
    
    W_DATA_TRANS: begin
      if (cpu_sync_wvalid && security_wready && cpu_sync_wlast)
        w_state_next = W_RESP;
    end
    
    W_RESP: begin
      if (security_bvalid && cpu_sync_bready)
        w_state_next = W_IDLE;
    end
    
    default: w_state_next = W_IDLE;
  endcase
end


reg [31:0] w_base_addr;
reg [31:0] w_key;
reg        w_need_encrypt;
reg [7:0]  w_beat_cnt;
reg        w_addr_sent;
// Write channel control logic
always @(posedge sys_clk or negedge sys_resetn) begin
  if (!sys_resetn) begin
    w_base_addr    <= 32'd0;
    w_key          <= 32'd0;
    w_need_encrypt <= 1'b0;
    w_beat_cnt     <= 8'd0;
    w_addr_sent    <= 1'b0;
  end else begin
    case (w_state)
      W_IDLE: begin
        if (cpu_sync_awvalid) begin
          w_base_addr    <= cpu_sync_awaddr;
          w_need_encrypt <= is_secure_addr(cpu_sync_awaddr, SECURE_REGION_START, SECURE_REGION_END);
          w_beat_cnt     <= cpu_sync_awlen;
          w_addr_sent    <= 1'b0;
          if (!is_secure_addr(cpu_sync_awaddr, SECURE_REGION_START, SECURE_REGION_END))
          w_key          <= 32'd0;
        end
      end
      
      W_KEY_GEN: begin
        if (w_key_gen_done) begin         
          w_key <= w_speck_ct_out[31:0]; 
        end
      end
      
      W_ADDR_WAIT: begin
        if (security_awready)
          w_addr_sent <= 1'b1;
      end
      
      W_DATA_TRANS: begin
        if (cpu_sync_wvalid && security_wready) begin
          if (w_beat_cnt > 0)
            w_beat_cnt <= w_beat_cnt - 1'b1;
        end
      end
      
      W_RESP: begin
        if (security_bvalid && cpu_sync_bready) begin
          w_addr_sent <= 1'b0;
        end
      end
    endcase
  end
end

//============================================================================
// Read Channel State Machine
//============================================================================
always @(posedge sys_clk or negedge sys_resetn) begin
  if (!sys_resetn)
    r_state <= R_IDLE;
  else
    r_state <= r_state_next;
end

always @(*) begin
  r_state_next = r_state;
  case (r_state)
    R_IDLE: begin
      if (cpu_sync_arvalid) begin
        if (is_secure_addr(cpu_sync_araddr, SECURE_REGION_START, SECURE_REGION_END))
          r_state_next = R_KEY_GEN;  
        else
          r_state_next = R_ADDR_WAIT;
      end
    end
    
    R_KEY_GEN: begin
      if (r_key_gen_done)
        r_state_next = R_ADDR_WAIT;
      else
        r_state_next = R_KEY_GEN; 
    end
    
    R_ADDR_WAIT: begin
      if (security_arready)
        r_state_next = R_DATA_TRANS; 
    end
    
    R_DATA_TRANS: begin
      if (security_rvalid && cpu_sync_rready && security_rlast)
        r_state_next = R_IDLE;
    end
    
    default: r_state_next = R_IDLE;
  endcase
end

// Read channel  
reg [31:0] r_base_addr;
reg [31:0] r_key;
reg        r_need_decrypt;
reg [7:0]  r_beat_cnt;
reg        r_addr_sent;
// Read channel control logic
always @(posedge sys_clk or negedge sys_resetn) begin
  if (!sys_resetn) begin
    r_base_addr    <= 32'd0;
    r_key          <= 32'd0;
    r_need_decrypt <= 1'b0;
    r_beat_cnt     <= 8'd0;
    r_addr_sent    <= 1'b0;
  end else begin
    case (r_state)
      R_IDLE: begin
        if (cpu_sync_arvalid) begin
          r_base_addr    <= cpu_sync_araddr;
          r_need_decrypt <= is_secure_addr(cpu_sync_araddr, SECURE_REGION_START, SECURE_REGION_END);
          r_beat_cnt     <= cpu_sync_arlen;
          r_addr_sent    <= 1'b0;
          if (!is_secure_addr(cpu_sync_araddr, SECURE_REGION_START, SECURE_REGION_END))
          r_key <= 32'd0;
        end
      end
      
      R_KEY_GEN: begin       
          if (r_key_gen_done) begin          
          r_key <= r_speck_ct_out[31:0];
          end
      end
      
      R_ADDR_WAIT: begin
        if (security_arready)
          r_addr_sent <= 1'b1;
      end
      
      R_DATA_TRANS: begin
        if (security_rvalid && cpu_sync_rready) begin
          if (r_beat_cnt > 0)
            r_beat_cnt <= r_beat_cnt - 1'b1;
        end
      end
    endcase
  end
end

//============================================================================
// Write Address Channel (AW) Output
//============================================================================
assign security_awvalid = (w_state == W_ADDR_WAIT) && !w_addr_sent;
assign cpu_sync_awready = (w_state == W_ADDR_WAIT) && security_awready;
assign security_awaddr  = w_base_addr;
assign security_awid    = cpu_sync_awid;
assign security_awlen   = cpu_sync_awlen;
assign security_awsize  = cpu_sync_awsize;
assign security_awburst = cpu_sync_awburst;
assign security_awlock  = cpu_sync_awlock;
assign security_awcache = cpu_sync_awcache; 
assign security_awprot  = cpu_sync_awprot;
//============================================================================
// Write Data Channel (W) Output
//============================================================================
assign security_wvalid = (w_state == W_DATA_TRANS) && cpu_sync_wvalid;
assign cpu_sync_wready = (w_state == W_DATA_TRANS) && security_wready;
// Encrypt data if in secure region
assign security_wdata = w_need_encrypt ? (cpu_sync_wdata ^ w_key) : cpu_sync_wdata;
assign security_wstrb = cpu_sync_wstrb;
assign security_wlast = cpu_sync_wlast;
//============================================================================
// Write Response Channel (B) Output
//============================================================================
assign cpu_sync_bvalid = (w_state == W_RESP) && security_bvalid;
assign security_bready = (w_state == W_RESP) && cpu_sync_bready;
assign cpu_sync_bid    = security_bid; 
assign cpu_sync_bresp  = security_bresp;
//============================================================================
// Read Address Channel (AR) Output
//============================================================================
assign security_arvalid = (r_state == R_ADDR_WAIT) && !r_addr_sent;
assign cpu_sync_arready = (r_state == R_ADDR_WAIT) && security_arready;
assign security_araddr  = r_base_addr;
assign security_arid    = cpu_sync_arid;
assign security_arlen   = cpu_sync_arlen;
assign security_arsize  = cpu_sync_arsize;
assign security_arburst = cpu_sync_arburst;
assign security_arlock  = cpu_sync_arlock;
assign security_arcache = cpu_sync_arcache; 
assign security_arprot  = cpu_sync_arprot;
//============================================================================
// Read Data Channel (R) Output
//============================================================================
assign cpu_sync_rvalid = (r_state == R_DATA_TRANS) && security_rvalid;
assign security_rready = (r_state == R_DATA_TRANS) && cpu_sync_rready;
// Decrypt data if in secure region
assign cpu_sync_rdata = r_need_decrypt ? (security_rdata ^ r_key) : security_rdata;
assign cpu_sync_rid   = security_rid;
assign cpu_sync_rresp = security_rresp;
assign cpu_sync_rlast = security_rlast;

/**********************2、Data Integrity Protection  ****************************************/
wire integrity_check_w_start_en;
wire integrity_check_w_fire;
wire integrity_check_r_start_en;
wire integrity_check_r_fire;

// 当一次新的安全写地址被接收时，触发 w_start_en
assign integrity_check_w_start_en = (w_state == W_IDLE) && cpu_sync_awvalid && is_secure_addr(cpu_sync_awaddr, SECURE_REGION_START, SECURE_REGION_END);
// 当一拍安全写数据传输完成时，触发 w_fire
assign integrity_check_w_fire = (w_state == W_DATA_TRANS) && cpu_sync_wvalid && security_wready && w_need_encrypt;
// 当一次新的安全读地址被接收时，触发 r_start_en
assign integrity_check_r_start_en = (r_state == R_IDLE) && cpu_sync_arvalid && is_secure_addr(cpu_sync_araddr, SECURE_REGION_START, SECURE_REGION_END);
// 当一拍安全读数据传输完成时，触发 r_fire
assign integrity_check_r_fire = (r_state == R_DATA_TRANS) && security_rvalid && cpu_sync_rready && r_need_decrypt;
axi_integrity_checker integrity_checker (
    .clk            (sys_clk),
    .resetn         (sys_resetn),
    .w_start_en     (integrity_check_w_start_en),
    .w_start_addr   (cpu_sync_awaddr),
    .w_len          (cpu_sync_awlen),   
    .w_size         (cpu_sync_awsize),  
    .w_burst        (cpu_sync_awburst), 
    .w_fire         (integrity_check_w_fire),
    .w_data         (cpu_sync_wdata), 
    .r_start_en     (integrity_check_r_start_en),
    .r_start_addr   (cpu_sync_araddr),
    .r_len          (cpu_sync_arlen),   
    .r_size         (cpu_sync_arsize),  
    .r_burst        (cpu_sync_arburst), 
    .r_fire         (integrity_check_r_fire),
    .r_data         (cpu_sync_rdata),
    .integrity_error(integrity_error_from_checker)
);

reg integrity_error_latched;
always @(posedge sys_clk or negedge sys_resetn) begin
    if(!sys_resetn) begin
        integrity_error_latched <= 1'b0;
    end else begin
        if(integrity_check_r_start_en) // 在新的读事务开始时清除
            integrity_error_latched <= 1'b0;
        else if(integrity_error_from_checker) // 在突发期间的任何错误都会锁存
            integrity_error_latched <= 1'b1;
    end
end
//assign cpu_sync_rresp = (r_need_decrypt && integrity_error_latched) ? 2'b10 : security_rresp; // 2'b10 is SLVERR

/**********************3、Secure boot verification ****************************************/
// 定义启动代码地址范围，用于产生启动信号 SIM/FPGA
localparam [31:0] BOOT_START_ADDR = (SIMULATION == 1'b1) ? 32'h1c000000 : 32'h1c000000;
localparam [31:0] BOOT_END_ADDR   = (SIMULATION == 1'b1) ? 32'h1c0001c4 : 32'h1c00013c;

wire secure_boot_r_start_en;
wire secure_boot_r_fire;
// 当一次新的读地址在启动代码范围内时，触发 r_start_en
assign secure_boot_r_start_en = (r_state == R_IDLE) && cpu_sync_arvalid &&
                                (cpu_sync_araddr >= BOOT_START_ADDR) && (cpu_sync_araddr <= BOOT_END_ADDR);

// 当一拍读数据传输完成时，触发 r_fire
assign secure_boot_r_fire = (r_state == R_DATA_TRANS) && security_rvalid && cpu_sync_rready;

// 例化安全启动验证模块
secure_boot_verifier #(.SIMULATION(SIMULATION))
u_secure_boot_verifier (
    .clk            (sys_clk),
    .resetn         (sys_resetn),
    .r_start_en     (secure_boot_r_start_en),
    .r_start_addr   (cpu_sync_araddr),
    .r_len          (cpu_sync_arlen),
    .r_size         (cpu_sync_arsize),
    .r_burst        (cpu_sync_arburst),
    .r_fire         (secure_boot_r_fire),
    .r_data         (cpu_sync_rdata), 
    .secure_boot_success (secure_boot_success),
    .secure_boot_failure (secure_boot_failure)
);




endmodule