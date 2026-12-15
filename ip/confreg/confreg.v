`include "config.h"
`define RANDOM_SEED {7'b1010101,16'h00FF}

`define CR0_ADDR       16'h8000   //32'h1f20_8000
`define CR1_ADDR       16'h8010   //32'h1f20_8010
`define CR2_ADDR       16'h8020   //32'h1f20_8020
`define CR3_ADDR       16'h8030   //32'h1f20_8030
`define CR4_ADDR       16'h8040   //32'h1f20_8040
`define CR5_ADDR       16'h8050   //32'h1f20_8050
`define CR6_ADDR       16'h8060   //32'h1f20_8060
`define CR7_ADDR       16'h8070   //32'h1f20_8070

`define CONFREG_INT_ADDR    16'hf000 //1f20_f000

`define LED_ADDR       16'hf020   //32'h1f20_f020
`define LED_RG0_ADDR   16'hf030   //32'h1f20_f030
`define LED_RG1_ADDR   16'hf040   //32'h1f20_f040
`define NUM_ADDR       16'hf050   //32'h1f20_f050
`define SWITCH_ADDR    16'hf060   //32'h1f20_f060
`define BTN_KEY_ADDR   16'hf070   //32'h1f20_f070
`define BTN_STEP_ADDR  16'hf080   //32'h1f20_f080
`define SW_INTER_ADDR  16'hf090   //32'h1f20_f090

`define TIMER_ADDR     16'he000   //32'h1f20_e000
`define TIMER_CNT_ADDR  `TIMER_ADDR + 16'h0
`define TIMER_CMP_ADDR  `TIMER_ADDR + 16'h4
`define TIMER_EN_ADDR   `TIMER_ADDR + 16'h8

`define IO_SIMU_ADDR      16'hff00  //32'h1f20_ff00
`define VIRTUAL_UART_ADDR 16'hff10  //32'h1f20_ff10
`define SIMU_FLAG_ADDR    16'hff20  //32'h1f20_ff20
`define OPEN_TRACE_ADDR   16'hff30  //32'h1f20_ff30
`define NUM_MONITOR_ADDR  16'hff40  //32'h1f20_ff40

//======================================================
// 新增：安全异常寄存器地址定义（建议放在CONFREG_INT之后，避免冲突）
//======================================================
`define SECURE_EXCP_ADDR      16'hf100   // 安全异常寄存器基地址
`define SECURE_CAUSE_ADDR     `SECURE_EXCP_ADDR + 16'h0   // 1f20_f100
`define SECURE_PC_ADDR        `SECURE_EXCP_ADDR + 16'h4   // 1f20_f104

module confreg
#(parameter SIMULATION=1'b0)
(                     
    input  wire        aclk,          
    input  wire        cpu_clk,
    input  wire        aresetn,
    input  wire        cpu_resetn,     
    // read and write from cpu
    //ar
    input  wire [3 :0] arid   ,
    input  wire [31:0] araddr ,
    input  wire [7 :0] arlen  ,
    input  wire [2 :0] arsize ,
    input  wire [1 :0] arburst,
    input  wire        arlock ,
    input  wire [3 :0] arcache,
    input  wire [2 :0] arprot ,
    input  wire        arvalid,
    output wire        arready,
    //r
    output wire [3 :0] rid    ,
    output wire [31:0] rdata  ,
    output wire [1 :0] rresp  ,
    output wire        rlast  ,
    output wire        rvalid ,
    input  wire        rready ,
    //aw
    input  wire [3 :0] awid   ,
    input  wire [31:0] awaddr ,
    input  wire [7 :0] awlen  ,
    input  wire [2 :0] awsize ,
    input  wire [1 :0] awburst,
    input  wire        awlock ,
    input  wire [3 :0] awcache,
    input  wire [2 :0] awprot ,
    input  wire        awvalid,
    output wire        awready,
    //w
    input  wire [31:0] wdata  ,
    input  wire [3 :0] wstrb  ,
    input  wire        wlast  ,
    input  wire        wvalid ,
    output wire        wready ,
    //b
    output wire [3 :0] bid    ,
    output wire [1 :0] bresp  ,
    output wire        bvalid ,
    input  wire        bready ,
                                          
    input  wire  [2:0]  excp_secure_cause ,
    input  wire  [31:0] excp_secure_pc    ,
    // Interrupt output
    output wire        confreg_int,
    // read and write to device on board
    output wire [15:0] led,          
    output wire [1 :0] led_rg0,      
    output wire [1 :0] led_rg1,      
    output reg  [7 :0] num_csn,      
    output reg  [6 :0] num_a_g,      
    output reg  [31:0] num_data,
    input  wire [7 :0] switch,       
    output wire [3 :0] btn_key_col,  
    input  wire [3 :0] btn_key_row,  
    input  wire [1 :0] btn_step      
);
    //for lab6
    wire [4 :0] ram_random_mask;

    reg  [31:0] cr0;
    reg  [31:0] cr1;
    reg  [31:0] cr2;
    reg  [31:0] cr3;
    reg  [31:0] cr4;
    reg  [31:0] cr5;
    reg  [31:0] cr6;
    reg  [31:0] cr7;
    reg  [31:0] led_data;
    reg  [31:0] led_rg0_data;
    reg  [31:0] led_rg1_data;
    wire [31:0] switch_data;
    wire [31:0] sw_inter_data; //switch interleave
    wire [31:0] btn_key_data;
    wire [31:0] btn_step_data;
    reg  [31:0] simu_flag;
    reg  [31:0] io_simu;
    reg  [7 :0] virtual_uart_data;
    reg         open_trace;
    reg         num_monitor;    
    //TIMER
    reg [31:0] sys_timer,sys_timer_cmp;
    reg sys_timer_en;
    reg timer_int;
    //Interrupt
    reg [31:0] confreg_int_en,confreg_int_edge,confreg_int_pol,confreg_int_clr,confreg_int_set;
    wire [31:0] confreg_int_state;

//======================================================
// 新增：confreg内部寄存器定义
//======================================================
    reg [31:0] secure_cause_reg;
    reg [31:0] secure_pc_reg;
    
//--------------------------{axi interface}begin-------------------------//
    reg busy,write,R_or_W;
    reg s_wready;

    wire ar_enter = arvalid & arready;
    wire r_retire = rvalid  & rready & rlast;
    wire aw_enter = awvalid & awready;
    wire w_enter  = wvalid  & wready & wlast;
    wire b_retire = bvalid  & bready;

    assign arready = ~busy & (!R_or_W| !awvalid);
    assign awready = ~busy & ( R_or_W| !arvalid);

    reg [3 :0] buf_id;
    reg [31:0] buf_addr;
    reg [7 :0] buf_len;
    reg [2 :0] buf_size;
    
    always @(posedge aclk)
    begin
        if(~aresetn) busy <= 1'b0;
        else if(ar_enter|aw_enter) busy <= 1'b1;
        else if(r_retire|b_retire) busy <= 1'b0;
    end
    
    always @(posedge aclk)
    begin
        if(~aresetn)
        begin
            R_or_W      <= 1'b0;
            buf_id      <= 4'b0;
            buf_addr    <= 32'b0;
            buf_len     <= 8'b0;
            buf_size    <= 3'b0;
        end
        else
        if(ar_enter | aw_enter)
        begin
            R_or_W      <= ar_enter;
            buf_id      <= ar_enter ? arid   : awid   ;
            buf_addr    <= ar_enter ? araddr : awaddr ;
            buf_len     <= ar_enter ? arlen  : awlen  ;
            buf_size    <= ar_enter ? arsize : awsize ;
        end
    end
    
    reg conf_wready_reg;
    assign wready = conf_wready_reg;
    always@(posedge aclk)
    begin
        if     (~aresetn       ) conf_wready_reg <= 1'b0;
        else if(aw_enter       ) conf_wready_reg <= 1'b1;
        else if(w_enter & wlast) conf_wready_reg <= 1'b0;
    end
    
    // read data has one cycle delay
    reg [31:0] conf_rdata_reg;
    reg        conf_rvalid_reg;
    reg        conf_rlast_reg;
    assign rdata  = conf_rdata_reg;
    assign rvalid = conf_rvalid_reg;
    assign rlast  = conf_rlast_reg;
    always @(posedge aclk)
    begin
        if(~aresetn)
        begin
            conf_rdata_reg  <= 32'd0;
            conf_rvalid_reg <= 1'd0;
            conf_rlast_reg  <= 1'd0;
        end
        else if(busy & R_or_W & !r_retire)
        begin
            conf_rvalid_reg <= 1'd1;
            conf_rlast_reg  <= 1'd1;
            // PUF  0x1f20_d000 ~ 0x1f20_d370.
            // 现在不要接入读通道，后续在接入    
            //if (pufkey_hit)   conf_rdata_reg <= pufkey_rdata;
         
  
            case (buf_addr[15:0])
                `CR0_ADDR      : conf_rdata_reg <= cr0          ;
                `CR1_ADDR      : conf_rdata_reg <= cr1          ;
                `CR2_ADDR      : conf_rdata_reg <= cr2          ;
                `CR3_ADDR      : conf_rdata_reg <= cr3          ;
                `CR4_ADDR      : conf_rdata_reg <= cr4          ;
                `CR5_ADDR      : conf_rdata_reg <= cr5          ;
                `CR6_ADDR      : conf_rdata_reg <= cr6          ;
                `CR7_ADDR      : conf_rdata_reg <= cr7          ;
                `LED_ADDR      : conf_rdata_reg <= led_data     ;
                `LED_RG0_ADDR  : conf_rdata_reg <= led_rg0_data ;
                `LED_RG1_ADDR  : conf_rdata_reg <= led_rg1_data ;
                `NUM_ADDR      : conf_rdata_reg <= num_data     ;
                `SWITCH_ADDR   : conf_rdata_reg <= switch_data  ;
                `BTN_KEY_ADDR  : conf_rdata_reg <= btn_key_data ;
                `BTN_STEP_ADDR : conf_rdata_reg <= btn_step_data;
                `SW_INTER_ADDR : conf_rdata_reg <= sw_inter_data;
                               
                `CONFREG_INT_ADDR + 16'h0  : conf_rdata_reg <= confreg_int_en    ;
                `CONFREG_INT_ADDR + 16'h4  : conf_rdata_reg <= confreg_int_edge  ;
                `CONFREG_INT_ADDR + 16'h8  : conf_rdata_reg <= confreg_int_pol   ;
                `CONFREG_INT_ADDR + 16'hc  : conf_rdata_reg <= confreg_int_clr   ;
                `CONFREG_INT_ADDR + 16'h10 : conf_rdata_reg <= confreg_int_set   ;
                `CONFREG_INT_ADDR + 16'h14 : conf_rdata_reg <= confreg_int_state ;                               
                `TIMER_CNT_ADDR: conf_rdata_reg <= sys_timer;         
                `TIMER_CMP_ADDR: conf_rdata_reg <= sys_timer_cmp;     
                `TIMER_EN_ADDR : conf_rdata_reg <= sys_timer_en; 
                
                `SIMU_FLAG_ADDR: conf_rdata_reg <= simu_flag    ;
                `IO_SIMU_ADDR  : conf_rdata_reg <= io_simu      ;
                `VIRTUAL_UART_ADDR : conf_rdata_reg <= {24'd0,virtual_uart_data} ;
                `OPEN_TRACE_ADDR : conf_rdata_reg <= {31'd0,open_trace} ;
                `NUM_MONITOR_ADDR: conf_rdata_reg <= {31'd0,num_monitor} ;
                //SECURE
                `SECURE_CAUSE_ADDR : conf_rdata_reg <= secure_cause_reg;
                `SECURE_PC_ADDR    : conf_rdata_reg <= secure_pc_reg;
                default        : conf_rdata_reg <= 32'd0;
            endcase
        end
        else if(r_retire)
        begin
            conf_rvalid_reg <= 1'b0;
        end
    end

    //conf write, only support a word write
    wire        conf_we;
    wire [31:0] conf_addr;
    wire [31:0] conf_wdata;
    assign conf_we   = w_enter;
    assign conf_addr = buf_addr;
    assign conf_wdata= wdata;

    reg conf_bvalid_reg;
    assign bvalid = conf_bvalid_reg;
    always @(posedge aclk)   
    begin
        if     (~aresetn) conf_bvalid_reg <= 1'b0;
        else if(w_enter ) conf_bvalid_reg <= 1'b1;
        else if(b_retire) conf_bvalid_reg <= 1'b0;
    end

    assign rid   = buf_id;
    assign bid   = buf_id;
    assign bresp = 2'b0;
    assign rresp = 2'b0;
//---------------------------{axi interface}end--------------------------//

//-------------------------{confreg register}begin-----------------------//
wire write_cr0 = conf_we & (conf_addr[15:0]==`CR0_ADDR);
wire write_cr1 = conf_we & (conf_addr[15:0]==`CR1_ADDR);
wire write_cr2 = conf_we & (conf_addr[15:0]==`CR2_ADDR);
wire write_cr3 = conf_we & (conf_addr[15:0]==`CR3_ADDR);
wire write_cr4 = conf_we & (conf_addr[15:0]==`CR4_ADDR);
wire write_cr5 = conf_we & (conf_addr[15:0]==`CR5_ADDR);
wire write_cr6 = conf_we & (conf_addr[15:0]==`CR6_ADDR);
wire write_cr7 = conf_we & (conf_addr[15:0]==`CR7_ADDR);
always @(posedge aclk)
begin
    cr0 <= !aresetn    ? 32'd0      :
           write_cr0 ? conf_wdata : cr0;
    cr1 <= !aresetn    ? 32'd0      :
           write_cr1 ? conf_wdata : cr1;
    cr2 <= !aresetn    ? 32'd0      :
           write_cr2 ? conf_wdata : cr2;
    cr3 <= !aresetn    ? 32'd0      :
           write_cr3 ? conf_wdata : cr3;
    cr4 <= !aresetn    ? 32'd0      :
           write_cr4 ? conf_wdata : cr4;
    cr5 <= !aresetn    ? 32'd0      :
           write_cr5 ? conf_wdata : cr5;
    cr6 <= !aresetn    ? 32'd0      :
           write_cr6 ? conf_wdata : cr6;
    cr7 <= !aresetn    ? 32'd0      :
           write_cr7 ? conf_wdata : cr7;
end
//--------------------------{confreg register}end------------------------//
//-------------------------------{int_ctrl}begin----------------------------//
wire write_confreg_int_en        = conf_we & (conf_addr[15:0]==`CONFREG_INT_ADDR + 16'h0); 
wire write_confreg_int_edge_en   = conf_we & (conf_addr[15:0]==`CONFREG_INT_ADDR + 16'h4); 
wire write_confreg_int_pol_en    = conf_we & (conf_addr[15:0]==`CONFREG_INT_ADDR + 16'h8); 
wire write_confreg_int_clr_en    = conf_we & (conf_addr[15:0]==`CONFREG_INT_ADDR + 16'hc); 

 always @(posedge aclk) begin
    if(!aresetn) begin
        confreg_int_en <= 32'd0;
    end
    else if (write_confreg_int_en) begin
        confreg_int_en <= conf_wdata;
    end
end
always @(posedge aclk) begin
    if(!aresetn) begin
        confreg_int_edge <= 32'd0;
    end
    else if (write_confreg_int_edge_en) begin
        confreg_int_edge <= conf_wdata;
    end
end
always @(posedge aclk) begin
    if(!aresetn) begin
        confreg_int_pol <= 32'd0;
    end
    else if (write_confreg_int_pol_en) begin
        confreg_int_pol <= conf_wdata;
    end
end
always @(posedge aclk) begin
    if(!aresetn) begin
        confreg_int_clr <= 32'd0;
    end
    else if (write_confreg_int_clr_en) begin
        confreg_int_clr <= conf_wdata;
    end
    else
       confreg_int_clr <= 32'd0;
end

int_ctrl    U_int_ctrl (
            .sys_clk      (aclk),
            .sys_resetn   (aresetn),
            .cpu_clk      (cpu_clk),
            .cpu_resetn   (cpu_resetn),
            .int_in       ({timer_int,switch_data[3:0]}),   //touch_btn_data[3:0]按键中断信号，上升沿触发 timer_int高电平触发
            .int_en       (confreg_int_en[4:0]),
            .int_edge     (confreg_int_edge[4:0]),
            .int_pol      (confreg_int_pol[4:0]),
            .int_clr      (confreg_int_clr[4:0]),
            .int_state    (confreg_int_state),
            .int_out      (confreg_int)         //confreg_int->intrpt[0](CPU)
            );
//--------------------------------{int_ctrl}end-----------------------------//

//-------------------------------{timer}begin----------------------------//
wire write_timer_cmp = conf_we & (conf_addr[15:0] == `TIMER_CMP_ADDR);
wire write_timer_en  = conf_we & (conf_addr[15:0] == `TIMER_EN_ADDR); 
    always @(posedge aclk) begin
        if(!aresetn) begin
            sys_timer_cmp <= 32'h0;
        end
        else if (write_timer_cmp) begin
            sys_timer_cmp <= conf_wdata;  // 写入比较值
        end
    end
    always @(posedge aclk) begin
        if(!aresetn) begin
            sys_timer_en <= 1'b0;
        end
        else if (write_timer_en) begin
            sys_timer_en <= conf_wdata[0];  // 使能信号由写入数据最低位控制
        end
    end

    always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            sys_timer <= 32'h0;
            timer_int <= 1'b0;
        end
        else if (sys_timer_en) begin  // 使能时计数
            if (sys_timer >= sys_timer_cmp - 1) begin  // 达到比较值-1时复位
                sys_timer <= 32'h0;
                timer_int <= 1'b1;  // 触发中断
            end else begin
                sys_timer <= sys_timer + 1'b1;  // 递增计数           
            end
        end
        else begin  // 不使能时复位
            sys_timer <= 32'h0;
            timer_int <= 1'b0;
        end
    end    
//--------------------------------{timer}end-----------------------------//

//--------------------------{simulation flag}begin-----------------------//
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        simu_flag <= {32{SIMULATION}};
    end
end
//---------------------------{simulation flag}end------------------------//

//---------------------------{io simulation}begin------------------------//
wire write_io_simu = conf_we & (conf_addr[15:0]==`IO_SIMU_ADDR);
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        io_simu <= 32'd0;
    end
    else if(write_io_simu)
    begin
        io_simu <= {conf_wdata[15:0],conf_wdata[31:16]};
    end
end
//----------------------------{io simulation}end-------------------------//

//-----------------------------{open trace}begin-------------------------//
wire write_open_trace = conf_we & (conf_addr[15:0]==`OPEN_TRACE_ADDR);
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        open_trace <= 1'b1;
    end
    else if(write_open_trace)
    begin
        open_trace <= |conf_wdata;
    end
end
//-----------------------------{open trace}end---------------------------//

//----------------------------{num monitor}begin-------------------------//
wire write_num_monitor = conf_we & (conf_addr[15:0]==`NUM_MONITOR_ADDR);
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        num_monitor <= 1'b1;
    end
    else if(write_num_monitor)
    begin
        num_monitor <= conf_wdata[0];
    end
end
//----------------------------{num monitor}end---------------------------//

//---------------------------{virtual uart}begin-------------------------//
wire [7:0] write_uart_data;
wire write_uart_valid  = conf_we & (conf_addr[15:0]==`VIRTUAL_UART_ADDR);
assign write_uart_data = conf_wdata[7:0];
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        virtual_uart_data <= 8'd0;
    end
    else if(write_uart_valid)
    begin
        virtual_uart_data <= write_uart_data;
    end
end
//----------------------------{virtual uart}end--------------------------//

//--------------------------{axirandom mask}begin------------------------//
wire [15:0] switch_led;
wire [15:0] led_r_n;
assign led_r_n = ~switch_led;

reg [22:0] pseudo_random_23;
reg        no_mask;     //if led_r_n[7:0] is all 1, no mask 
reg        short_delay; //memory short delay
always @ (posedge aclk)
begin
   if (!aresetn)
       pseudo_random_23 <= simu_flag[0] ? `RANDOM_SEED : {7'b1010101,led_r_n};
   else
       pseudo_random_23 <= {pseudo_random_23[21:0],pseudo_random_23[22] ^ pseudo_random_23[17]};

   if(!aresetn)
       no_mask <= pseudo_random_23[15:0]==16'h00FF;

   if(!aresetn)
       short_delay <= pseudo_random_23[7:0]==8'hFF;
end
assign ram_random_mask[0] = (pseudo_random_23[10]&pseudo_random_23[20]) & (short_delay|(pseudo_random_23[11]^pseudo_random_23[5]))
                          | no_mask;
assign ram_random_mask[1] = (pseudo_random_23[ 9]&pseudo_random_23[17]) & (short_delay|(pseudo_random_23[12]^pseudo_random_23[4]))
                          | no_mask;
assign ram_random_mask[2] = (pseudo_random_23[ 8]^pseudo_random_23[22]) & (short_delay|(pseudo_random_23[13]^pseudo_random_23[3]))
                          | no_mask;
assign ram_random_mask[3] = (pseudo_random_23[ 7]&pseudo_random_23[19]) & (short_delay|(pseudo_random_23[14]^pseudo_random_23[2]))
                          | no_mask;
assign ram_random_mask[4] = (pseudo_random_23[ 6]^pseudo_random_23[16]) & (short_delay|(pseudo_random_23[15]^pseudo_random_23[1]))
                          | no_mask;

//---------------------------{axirandom mask}end-------------------------//

//--------------------------------{led}begin-----------------------------//
//led display
//led_data[31:0]
wire write_led = conf_we & (conf_addr[15:0]==`LED_ADDR);

assign led = led_data[15:0];

assign switch_led = {{2{switch[7]}},{2{switch[6]}},{2{switch[5]}},{2{switch[4]}},
                    {2{switch[3]}},{2{switch[2]}},{2{switch[1]}},{2{switch[0]}}};
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        led_data <= {16'h0,switch_led};
    end
    else if(write_led)
    begin
        led_data <= conf_wdata[31:0];
    end
end
//---------------------------------{led}end------------------------------//

//-------------------------------{switch}begin---------------------------//
//switch data
//switch_data[7:0]
assign switch_data   = {24'd0,switch};
assign sw_inter_data = {16'd0,
                        switch[7],1'b0,switch[6],1'b0,
                        switch[5],1'b0,switch[4],1'b0,
                        switch[3],1'b0,switch[2],1'b0,
                        switch[1],1'b0,switch[0],1'b0};
//--------------------------------{switch}end----------------------------//

//------------------------------{btn key}begin---------------------------//
//btn key data
reg [15:0] btn_key_r;
assign btn_key_data = {16'd0,btn_key_r};

//state machine
reg  [2:0] state;
wire [2:0] next_state;

//eliminate jitter
reg        key_flag;
reg [19:0] key_count;
reg [ 3:0] state_count;
wire key_start = (state==3'b000) && !(&btn_key_row);
wire key_end   = (state==3'b111) &&  (&btn_key_row);
wire key_sample= key_count[19];
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        key_flag <= 1'd0;
    end
    else if (key_sample && state_count[3]) 
    begin
        key_flag <= 1'b0;
    end
    else if( key_start || key_end )
    begin
        key_flag <= 1'b1;
    end

    if(!aresetn || !key_flag)
    begin
        key_count <= 20'd0;
    end
    else
    begin
        key_count <= key_count + 1'b1;
    end
end

always @(posedge aclk)
begin
    if(!aresetn || state_count[3])
    begin
        state_count <= 4'd0;
    end
    else
    begin
        state_count <= state_count + 1'b1;
    end
end

always @(posedge aclk)
begin
    if(!aresetn)
    begin
        state <= 3'b000;
    end
    else if (state_count[3])
    begin
        state <= next_state;
    end
end

assign next_state = (state == 3'b000) ? ( (key_sample && !(&btn_key_row)) ? 3'b001 : 3'b000 ) :
                    (state == 3'b001) ? (                !(&btn_key_row)  ? 3'b111 : 3'b010 ) :
                    (state == 3'b010) ? (                !(&btn_key_row)  ? 3'b111 : 3'b011 ) :
                    (state == 3'b011) ? (                !(&btn_key_row)  ? 3'b111 : 3'b100 ) :
                    (state == 3'b100) ? (                !(&btn_key_row)  ? 3'b111 : 3'b000 ) :
                    (state == 3'b111) ? ( (key_sample &&  (&btn_key_row)) ? 3'b000 : 3'b111 ) :
                                                                                        3'b000;
assign btn_key_col = (state == 3'b000) ? 4'b0000:
                     (state == 3'b001) ? 4'b1110:
                     (state == 3'b010) ? 4'b1101:
                     (state == 3'b011) ? 4'b1011:
                     (state == 3'b100) ? 4'b0111:
                                         4'b0000;
wire [15:0] btn_key_tmp;
always @(posedge aclk) begin
    if(!aresetn) begin
        btn_key_r   <= 16'd0;
    end
    else if(next_state==3'b000)
    begin
        btn_key_r   <=16'd0;
    end
    else if(next_state == 3'b111 && state != 3'b111 && state_count[3]) begin
        btn_key_r   <= btn_key_tmp;
    end
end

assign btn_key_tmp = (state == 3'b001)&(btn_key_row == 4'b1110) ? 16'h0001:
                     (state == 3'b001)&(btn_key_row == 4'b1101) ? 16'h0010:
                     (state == 3'b001)&(btn_key_row == 4'b1011) ? 16'h0100:
                     (state == 3'b001)&(btn_key_row == 4'b0111) ? 16'h1000:
                     (state == 3'b010)&(btn_key_row == 4'b1110) ? 16'h0002:
                     (state == 3'b010)&(btn_key_row == 4'b1101) ? 16'h0020:
                     (state == 3'b010)&(btn_key_row == 4'b1011) ? 16'h0200:
                     (state == 3'b010)&(btn_key_row == 4'b0111) ? 16'h2000:
                     (state == 3'b011)&(btn_key_row == 4'b1110) ? 16'h0004:
                     (state == 3'b011)&(btn_key_row == 4'b1101) ? 16'h0040:
                     (state == 3'b011)&(btn_key_row == 4'b1011) ? 16'h0400:
                     (state == 3'b011)&(btn_key_row == 4'b0111) ? 16'h4000:
                     (state == 3'b100)&(btn_key_row == 4'b1110) ? 16'h0008:
                     (state == 3'b100)&(btn_key_row == 4'b1101) ? 16'h0080:
                     (state == 3'b100)&(btn_key_row == 4'b1011) ? 16'h0800:
                     (state == 3'b100)&(btn_key_row == 4'b0111) ? 16'h8000:16'h0000;
//-------------------------------{btn key}end----------------------------//

//-----------------------------{btn step}begin---------------------------//
//btn step data
reg btn_step0_r; //0:press
reg btn_step1_r; //0:press
assign btn_step_data = {30'd0,~btn_step0_r,~btn_step1_r}; //1:press

//-----step0
//eliminate jitter
reg        step0_flag;
reg [19:0] step0_count;
wire step0_start = btn_step0_r && !btn_step[0];
wire step0_end   = !btn_step0_r && btn_step[0];
wire step0_sample= step0_count[19];
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        step0_flag <= 1'd0;
    end
    else if (step0_sample) 
    begin
        step0_flag <= 1'b0;
    end
    else if( step0_start || step0_end )
    begin
        step0_flag <= 1'b1;
    end

    if(!aresetn || !step0_flag)
    begin
        step0_count <= 20'd0;
    end
    else
    begin
        step0_count <= step0_count + 1'b1;
    end

    if(!aresetn)
    begin
        btn_step0_r <= 1'b1;
    end
    else if(step0_sample)
    begin
        btn_step0_r <= btn_step[0];
    end
end

//-----step1
//eliminate jitter
reg        step1_flag;
reg [19:0] step1_count;
wire step1_start = btn_step1_r && !btn_step[1];
wire step1_end   = !btn_step1_r && btn_step[1];
wire step1_sample= step1_count[19];
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        step1_flag <= 1'd0;
    end
    else if (step1_sample) 
    begin
        step1_flag <= 1'b0;
    end
    else if( step1_start || step1_end )
    begin
        step1_flag <= 1'b1;
    end

    if(!aresetn || !step1_flag)
    begin
        step1_count <= 20'd0;
    end
    else
    begin
        step1_count <= step1_count + 1'b1;
    end

    if(!aresetn)
    begin
        btn_step1_r <= 1'b1;
    end
    else if(step1_sample)
    begin
        btn_step1_r <= btn_step[1];
    end
end
//------------------------------{btn step}end----------------------------//

//-------------------------------{led rg}begin---------------------------//
//led_rg0_data[31:0]  led_rg0_data[31:0]
//bfd0_f010           bfd0_f014
wire write_led_rg0 = conf_we & (conf_addr[15:0]==`LED_RG0_ADDR);
wire write_led_rg1 = conf_we & (conf_addr[15:0]==`LED_RG1_ADDR);
assign led_rg0 = led_rg0_data[1:0];
assign led_rg1 = led_rg1_data[1:0];
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        led_rg0_data <= 32'h0;
    end
    else if(write_led_rg0)
    begin
        led_rg0_data <= conf_wdata[31:0];
    end

    if(!aresetn)
    begin
        led_rg1_data <= 32'h0;
    end
    else if(write_led_rg1)
    begin
        led_rg1_data <= conf_wdata[31:0];
    end
end
//--------------------------------{led rg}end----------------------------//

//---------------------------{digital number}begin-----------------------//
//digital number display
//num_data[31:0]
wire write_num = conf_we & (conf_addr[15:0]==`NUM_ADDR);
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        num_data <= 32'h0;
    end
    else if(write_num)
    begin
        num_data <= conf_wdata[31:0];
    end
end


reg [19:0] count;
always @(posedge aclk)
begin
    if(!aresetn)
    begin
        count <= 20'd0;
    end
    else
    begin
        count <= count + 1'b1;
    end
end
//scan data
reg [3:0] scan_data;
always @ ( posedge aclk )  
begin
    if ( !aresetn )
    begin
        scan_data <= 32'd0;  
        num_csn   <= 8'b1111_1111;
    end
    else
    begin
        case(count[19:17])
            3'b000 : scan_data <= num_data[31:28];
            3'b001 : scan_data <= num_data[27:24];
            3'b010 : scan_data <= num_data[23:20];
            3'b011 : scan_data <= num_data[19:16];
            3'b100 : scan_data <= num_data[15:12];
            3'b101 : scan_data <= num_data[11: 8];
            3'b110 : scan_data <= num_data[7 : 4];
            3'b111 : scan_data <= num_data[3 : 0];
        endcase

        case(count[19:17])
            3'b000 : num_csn <= 8'b0111_1111;
            3'b001 : num_csn <= 8'b1011_1111;
            3'b010 : num_csn <= 8'b1101_1111;
            3'b011 : num_csn <= 8'b1110_1111;
            3'b100 : num_csn <= 8'b1111_0111;
            3'b101 : num_csn <= 8'b1111_1011;
            3'b110 : num_csn <= 8'b1111_1101;
            3'b111 : num_csn <= 8'b1111_1110;
        endcase
    end
end

always @(posedge aclk)
begin
    if ( !aresetn )
    begin
        num_a_g <= 7'b0000000;
    end
    else
    begin
        case ( scan_data )
            4'd0 : num_a_g <= 7'b1111110;   //0
            4'd1 : num_a_g <= 7'b0110000;   //1
            4'd2 : num_a_g <= 7'b1101101;   //2
            4'd3 : num_a_g <= 7'b1111001;   //3
            4'd4 : num_a_g <= 7'b0110011;   //4
            4'd5 : num_a_g <= 7'b1011011;   //5
            4'd6 : num_a_g <= 7'b1011111;   //6
            4'd7 : num_a_g <= 7'b1110000;   //7
            4'd8 : num_a_g <= 7'b1111111;   //8
            4'd9 : num_a_g <= 7'b1111011;   //9
            4'd10: num_a_g <= 7'b1110111;   //a
            4'd11: num_a_g <= 7'b0011111;   //b
            4'd12: num_a_g <= 7'b1001110;   //c
            4'd13: num_a_g <= 7'b0111101;   //d
            4'd14: num_a_g <= 7'b1001111;   //e
            4'd15: num_a_g <= 7'b1000111;   //f
        endcase
    end
end
//----------------------------{digital number}end------------------------//

//======================================================
// 新增：同步tee_ctrl输入到confreg寄存器
// 用于中断处理程序直接MMIO读取
//======================================================
always @(posedge aclk) begin
    if(!aresetn) begin
        secure_cause_reg <= 32'd0;
        secure_pc_reg    <= 32'd0;
    end
    else begin
        secure_cause_reg <= {29'd0, excp_secure_cause}; // 低3位保存原因
        secure_pc_reg    <= excp_secure_pc;             // 完整PC
    end
end

//================================{PUF KEY ENGINE}begin=============================//
// 原来的 confreg_puf 原始响应外设已替换为 puf_key_engine_lite。
// puf_key_engine_lite 内部会实例化 confreg_puf，并在硬件中完成：
//   CMD_ENROLL    : 多次采样 PUF，生成 stable_mask / root_key / stored_mac
//   CMD_REPRODUCE : 重新采样 PUF，检查 helper_hash，重构 root_key
//   CMD_VERIFY    : 使用 root_key 对 MSG[255:0] 计算 MAC 并与 stored_mac 比较
//   CMD_HMAC      : 只计算 MAC
//   CMD_ZEROIZE   : 清除密钥和状态
//   CMD_RAW       : 仅采集一次原始 PUF，兼容调试
//
// 地址段：0x1f20_d000 ~ 0x1f20_d370
// 读通路：上面的 conf_rdata_reg 逻辑中已对 pufkey_hit 做优先选择。
wire        pufkey_hit;
wire [31:0] pufkey_rdata;

`ifdef PUF_USE_REAL_RO
localparam CONFREG_PUF_USE_REAL_RO = 1'b1;
`else
localparam CONFREG_PUF_USE_REAL_RO = 1'b0;
`endif

puf_key_engine_lite #(
    .SIMULATION      (SIMULATION),
    .PUF_FINGERPRINT (128'hdeadbeef_cafebabe_12345678_abcdef01),
    .PUF_NOISE_MASK  (128'd0),
    .PUF_WIN_CYCLES  (8'd16),
    .REAL_RO_PUF     (CONFREG_PUF_USE_REAL_RO),
    .N_PAIRS         (128),
    .WINDOW_WIDTH    (16),
    .COUNTER_WIDTH   (20),
    .ENROLL_SAMPLES  (8),
    .DEVICE_ID       (32'habcdef01)
,
    // 调试阶段可置 1 读取 raw/root/ref；生产或论文安全版建议置 0。
    .ALLOW_DEBUG_READ_SECRET(1'b1)
) u_puf_key_engine_lite (
    .clk        (aclk),
    .rst_n      (aresetn),
    .conf_we    (conf_we),
    .conf_addr  (conf_addr),
    .conf_wdata (conf_wdata),
    .hit        (pufkey_hit),
    .rdata      (pufkey_rdata)
);
//=================================={PUF KEY ENGINE}end=============================//

endmodule
