`include "config.h"
module soc_top #(parameter SIMULATION=1'b0)
(
    input           clk,                //100MHz
    input           resetn,             
    //------confreg-------
    output [15:0] led,
    output [1 :0] led_rg0,
    output [1 :0] led_rg1,
    output [7 :0] num_csn,
    output [6 :0] num_a_g,
    input  [7 :0] switch, 
    output [3 :0] btn_key_col,
    input  [3 :0] btn_key_row,
    input  [1 :0] btn_step,
    //------DDR3 interface------
    inout  [15:0] ddr3_dq,
    output [12:0] ddr3_addr,
    output [2 :0] ddr3_ba,
    output        ddr3_ras_n,
    output        ddr3_cas_n,
    output        ddr3_we_n,
    output        ddr3_odt,
    output        ddr3_reset_n,
    output        ddr3_cke,
    output [1:0]  ddr3_dm,
    inout  [1:0]  ddr3_dqs_p,
    inout  [1:0]  ddr3_dqs_n,
    output        ddr3_ck_p,
    output        ddr3_ck_n,
    //------spi flash-------
    output        SPI_CLK   ,
    output        SPI_CS    ,
    inout         SPI_MISO  ,
    inout         SPI_MOSI  ,    
    //------uart-------
    inout           UART_RX,            //串口RX接收
    inout           UART_TX             //串口TX发送
);
wire cpu_clk;
wire cpu_resetn;
wire sys_clk;
wire sys_resetn;
//DDR
wire ddr_clk_ref;
wire pll_locked_ddr;
wire ddr_aresetn;
wire ddr_data_init;             //ONLY SIMULATION_TB

generate if(SIMULATION) begin: sim_clk
    //simulation clk.
    reg  clk_sim;
    reg  clk_200m;           //SIMULATION
    initial begin
        clk_sim  = 1'b0;
        clk_200m = 1'b0;
    end
    always #15  clk_sim  = ~clk_sim ;
    always #2.5 clk_200m = ~clk_200m;

    assign cpu_clk = clk_sim;
    assign sys_clk = clk;
    assign ddr_clk_ref = clk_200m;
    
    rst_sync u_rst_sys(
        .clk(sys_clk),
        .rst_n_in(resetn ),             //& ddr_data_init(SIMU_USE_DDR ==1)
        .rst_n_out(sys_resetn)
    );
    rst_sync u_rst_cpu(
        .clk(cpu_clk),
        .rst_n_in(sys_resetn),
        .rst_n_out(cpu_resetn)
    );
end
else begin: pll_clk
    clk_pll u_clk_pll(
        .cpu_clk    (cpu_clk),
        .sys_clk    (sys_clk),
        .resetn     (resetn),
        .locked     (pll_locked),
        .clk_in1    (clk)
    );
//DDR
    clk_pll_ddr u_clk_pll_ddr(
        .ddr_clk    (ddr_clk_ref),
        .resetn     (resetn),
        .locked     (pll_locked_ddr),
        .clk_in1    (clk)
    );
    
    rst_sync u_rst_sys(
        .clk(sys_clk),
        .rst_n_in(pll_locked & pll_locked_ddr & ddr_aresetn),   //DDR
        .rst_n_out(sys_resetn)
    );
    rst_sync u_rst_cpu(
        .clk(cpu_clk),
        .rst_n_in(sys_resetn),
        .rst_n_out(cpu_resetn)
    );
end
endgenerate

//CPU
wire     [ 3:0]   cpu_arid             ;
wire     [31:0]   cpu_araddr           ;
wire     [ 7:0]   cpu_arlen            ;
wire     [ 2:0]   cpu_arsize           ;
wire     [ 1:0]   cpu_arburst          ;
wire     [ 1:0]   cpu_arlock           ;
wire     [ 3:0]   cpu_arcache          ;
wire     [ 2:0]   cpu_arprot           ;
wire              cpu_arvalid          ;
wire              cpu_arready          ;  
wire     [ 3:0]   cpu_rid              ;
wire     [31:0]   cpu_rdata            ;
wire     [ 1:0]   cpu_rresp            ;
wire              cpu_rlast            ;
wire              cpu_rvalid           ;
wire              cpu_rready           ;  
wire     [ 3:0]   cpu_awid             ;
wire     [31:0]   cpu_awaddr           ;
wire     [ 7:0]   cpu_awlen            ;
wire     [ 2:0]   cpu_awsize           ;
wire     [ 1:0]   cpu_awburst          ;
wire     [ 1:0]   cpu_awlock           ;
wire     [ 3:0]   cpu_awcache          ;
wire     [ 2:0]   cpu_awprot           ;
wire              cpu_awvalid          ;
wire              cpu_awready          ; 
wire     [ 3:0]   cpu_wid              ;
wire     [31:0]   cpu_wdata            ;
wire     [ 3:0]   cpu_wstrb            ;
wire              cpu_wlast            ;
wire              cpu_wvalid           ;
wire              cpu_wready           ; 
wire     [ 3:0]   cpu_bid              ;
wire     [ 1:0]   cpu_bresp            ;
wire              cpu_bvalid           ;
wire              cpu_bready           ; 
wire     [31:0]   debug_wb_pc          ;
wire     [ 3:0]   debug_wb_rf_wen      ;
wire     [ 4:0]   debug_wb_rf_wnum     ;
wire     [31:0]   debug_wb_rf_wdata    ;
wire     [31:0]   debug_wb_inst        ;
wire              confreg_int          ;     //外部中断
wire     [31:0]   secure_start_addr    ;     //Security
wire     [31:0]   secure_end_addr      ;

//AXI CDC
wire              cpu_sync_awvalid    ;
wire              cpu_sync_awready    ;
wire     [31:0]   cpu_sync_awaddr     ;
wire     [3:0]    cpu_sync_awid       ;
wire     [7:0]    cpu_sync_awlen      ;
wire     [2:0]    cpu_sync_awsize     ;
wire     [1:0]    cpu_sync_awburst    ;
wire     [0:0]    cpu_sync_awlock     ;
wire     [3:0]    cpu_sync_awcache    ;
wire     [2:0]    cpu_sync_awprot     ;
wire              cpu_sync_wvalid     ;
wire              cpu_sync_wready     ;
wire     [31:0]   cpu_sync_wdata      ;
wire     [3:0]    cpu_sync_wstrb      ;
wire              cpu_sync_wlast      ;
wire              cpu_sync_bvalid     ;
wire              cpu_sync_bready     ;
wire     [3:0]    cpu_sync_bid        ;
wire     [1:0]    cpu_sync_bresp      ;
wire              cpu_sync_arvalid    ;
wire              cpu_sync_arready    ;
wire     [31:0]   cpu_sync_araddr     ;
wire     [3:0]    cpu_sync_arid       ;
wire     [7:0]    cpu_sync_arlen      ;
wire     [2:0]    cpu_sync_arsize     ;
wire     [1:0]    cpu_sync_arburst    ;
wire     [0:0]    cpu_sync_arlock     ;
wire     [3:0]    cpu_sync_arcache    ;
wire     [2:0]    cpu_sync_arprot     ;
wire              cpu_sync_rvalid     ;
wire              cpu_sync_rready     ;
wire     [31:0]   cpu_sync_rdata      ;
wire     [3:0]    cpu_sync_rid        ;
wire     [1:0]    cpu_sync_rresp      ;
wire              cpu_sync_rlast      ;
//Security_Bridge
wire              security_awvalid    ;
wire              security_awready    ;
wire     [31:0]   security_awaddr     ;
wire     [3:0]    security_awid       ;
wire     [7:0]    security_awlen      ;
wire     [2:0]    security_awsize     ;
wire     [1:0]    security_awburst    ;
wire     [0:0]    security_awlock     ;
wire     [3:0]    security_awcache    ;
wire     [2:0]    security_awprot     ;
wire              security_wvalid     ;
wire              security_wready     ;
wire     [31:0]   security_wdata      ;
wire     [3:0]    security_wstrb      ;
wire              security_wlast      ;
wire              security_bvalid     ;
wire              security_bready     ;
wire     [3:0]    security_bid        ;
wire     [1:0]    security_bresp      ;
wire              security_arvalid    ;
wire              security_arready    ;
wire     [31:0]   security_araddr     ;
wire     [3:0]    security_arid       ;
wire     [7:0]    security_arlen      ;
wire     [2:0]    security_arsize     ;
wire     [1:0]    security_arburst    ;
wire     [0:0]    security_arlock     ;
wire     [3:0]    security_arcache    ;
wire     [2:0]    security_arprot     ;
wire              security_rvalid     ;
wire              security_rready     ;
wire     [31:0]   security_rdata      ;
wire     [3:0]    security_rid        ;
wire     [1:0]    security_rresp      ;
wire              security_rlast      ;

wire integrity_error_from_checker  ;
wire secure_boot_success           ;
wire secure_boot_failure           ;
//Crossbar 1X4
//SPI_FLASH
wire              flash_awvalid         ;
wire              flash_awready         ;
wire     [31:0]   flash_awaddr          ;
wire     [4:0]    flash_awid            ;
wire     [7:0]    flash_awlen           ;
wire     [2:0]    flash_awsize          ;
wire     [1:0]    flash_awburst         ;
wire     [0:0]    flash_awlock          ;
wire     [3:0]    flash_awcache         ;
wire     [2:0]    flash_awprot          ;
wire              flash_wvalid          ;
wire              flash_wready          ;
wire     [31:0]   flash_wdata           ;
wire     [3:0]    flash_wstrb           ;
wire              flash_wlast           ;
wire              flash_bvalid          ;
wire              flash_bready          ;
wire     [4:0]    flash_bid             ;
wire     [1:0]    flash_bresp           ;
wire              flash_arvalid         ;
wire              flash_arready         ;
wire     [31:0]   flash_araddr          ;
wire     [4:0]    flash_arid            ;
wire     [7:0]    flash_arlen           ;
wire     [2:0]    flash_arsize          ;
wire     [1:0]    flash_arburst         ;
wire     [0:0]    flash_arlock          ;
wire     [3:0]    flash_arcache         ;
wire     [2:0]    flash_arprot          ;
wire              flash_rvalid          ;
wire              flash_rready          ;
wire     [31:0]   flash_rdata           ;
wire     [4:0]    flash_rid             ;
wire     [1:0]    flash_rresp           ;
wire              flash_rlast           ;
wire [3:0]spi_csn_o ;
wire [3:0]spi_csn_en;
wire spi_sck_o      ;
wire spi_sdo_i      ;
wire spi_sdo_o      ;
wire spi_sdo_en     ;
wire spi_sdi_i      ;
wire spi_sdi_o      ;
wire spi_sdi_en     ;
wire spi_inta_o     ;
assign     SPI_CLK = spi_sck_o;
assign     SPI_CS  = ~spi_csn_en[0] & spi_csn_o[0];
assign     SPI_MOSI = spi_sdo_en ? 1'bz : spi_sdo_o ;
assign     SPI_MISO = spi_sdi_en ? 1'bz : spi_sdi_o ;
assign     spi_sdo_i = SPI_MOSI;
assign     spi_sdi_i = SPI_MISO;
//UART
wire              uart_awvalid         ;
wire              uart_awready         ;
wire     [31:0]   uart_awaddr          ;
wire     [4:0]    uart_awid            ;
wire     [7:0]    uart_awlen           ;
wire     [2:0]    uart_awsize          ;
wire     [1:0]    uart_awburst         ;
wire     [0:0]    uart_awlock          ;
wire     [3:0]    uart_awcache         ;
wire     [2:0]    uart_awprot          ;
wire              uart_wvalid          ;
wire              uart_wready          ;
wire     [31:0]   uart_wdata           ;
wire     [3:0]    uart_wstrb           ;
wire              uart_wlast           ;
wire              uart_bvalid          ;
wire              uart_bready          ;
wire     [4:0]    uart_bid             ;
wire     [1:0]    uart_bresp           ;
wire              uart_arvalid         ;
wire              uart_arready         ;
wire     [31:0]   uart_araddr          ;
wire     [4:0]    uart_arid            ;
wire     [7:0]    uart_arlen           ;
wire     [2:0]    uart_arsize          ;
wire     [1:0]    uart_arburst         ;
wire     [0:0]    uart_arlock          ;
wire     [3:0]    uart_arcache         ;
wire     [2:0]    uart_arprot          ;
wire              uart_rvalid          ;
wire              uart_rready          ;
wire     [31:0]   uart_rdata           ;
wire     [4:0]    uart_rid             ;
wire     [1:0]    uart_rresp           ;
wire              uart_rlast           ;
wire UART_CTS, UART_RTS;
wire UART_DTR, UART_DSR;
wire UART_RI, UART_DCD;
assign UART_CTS = 1'b0;
assign UART_DSR = 1'b0;
assign UART_DCD = 1'b0;
assign UART_RI = 1'b0;
wire uart0_int ;
wire uart0_txd_o ;
wire uart0_txd_i ;
wire uart0_txd_oe;
wire uart0_rxd_o ;
wire uart0_rxd_i ;
wire uart0_rxd_oe;
wire uart0_rts_o ;
wire uart0_cts_i ;
wire uart0_dsr_i ;
wire uart0_dcd_i ;
wire uart0_dtr_o ;
wire uart0_ri_i ;
assign UART_RX = uart0_rxd_oe ? 1'bz : uart0_rxd_o ;
assign UART_TX = uart0_txd_oe ? 1'bz : uart0_txd_o ;
assign UART_RTS = uart0_rts_o ;
assign UART_DTR = uart0_dtr_o ;
assign uart0_txd_i = UART_TX;
assign uart0_rxd_i = UART_RX;
assign uart0_cts_i = UART_CTS;
assign uart0_dcd_i = UART_DCD;
assign uart0_dsr_i = UART_DSR;
assign uart0_ri_i = UART_RI ;
//DDR(SIM_RAM)
wire              ddr_awvalid         ;
wire              ddr_awready         ;
wire     [31:0]   ddr_awaddr          ;
wire     [4:0]    ddr_awid            ;
wire     [7:0]    ddr_awlen           ;
wire     [2:0]    ddr_awsize          ;
wire     [1:0]    ddr_awburst         ;
wire     [0:0]    ddr_awlock          ;
wire     [3:0]    ddr_awcache         ;
wire     [2:0]    ddr_awprot          ;
wire              ddr_wvalid          ;
wire              ddr_wready          ;
wire     [31:0]   ddr_wdata           ;
wire     [3:0]    ddr_wstrb           ;
wire              ddr_wlast           ;
wire              ddr_bvalid          ;
wire              ddr_bready          ;
wire     [4:0]    ddr_bid             ;
wire     [1:0]    ddr_bresp           ;
wire              ddr_arvalid         ;
wire              ddr_arready         ;
wire     [31:0]   ddr_araddr          ;
wire     [4:0]    ddr_arid            ;
wire     [7:0]    ddr_arlen           ;
wire     [2:0]    ddr_arsize          ;
wire     [1:0]    ddr_arburst         ;
wire     [0:0]    ddr_arlock          ;
wire     [3:0]    ddr_arcache         ;
wire     [2:0]    ddr_arprot          ;
wire              ddr_rvalid          ;
wire              ddr_rready          ;
wire     [31:0]   ddr_rdata           ;
wire     [4:0]    ddr_rid             ;
wire     [1:0]    ddr_rresp           ;
wire              ddr_rlast           ;
//CONFREG
wire              confreg_awvalid         ;
wire              confreg_awready         ;
wire     [31:0]   confreg_awaddr          ;
wire     [4:0]    confreg_awid            ;
wire     [7:0]    confreg_awlen           ;
wire     [2:0]    confreg_awsize          ;
wire     [1:0]    confreg_awburst         ;
wire     [0:0]    confreg_awlock          ;
wire     [3:0]    confreg_awcache         ;
wire     [2:0]    confreg_awprot          ;
wire              confreg_wvalid          ;
wire              confreg_wready          ;
wire     [31:0]   confreg_wdata           ;
wire     [3:0]    confreg_wstrb           ;
wire              confreg_wlast           ;
wire              confreg_bvalid          ;
wire              confreg_bready          ;
wire     [4:0]    confreg_bid             ;
wire     [1:0]    confreg_bresp           ;
wire              confreg_arvalid         ;
wire              confreg_arready         ;
wire     [31:0]   confreg_araddr          ;
wire     [4:0]    confreg_arid            ;
wire     [7:0]    confreg_arlen           ;
wire     [2:0]    confreg_arsize          ;
wire     [1:0]    confreg_arburst         ;
wire     [0:0]    confreg_arlock          ;
wire     [3:0]    confreg_arcache         ;
wire     [2:0]    confreg_arprot          ;
wire              confreg_rvalid          ;
wire              confreg_rready          ;
wire     [31:0]   confreg_rdata           ;
wire     [4:0]    confreg_rid             ;
wire     [1:0]    confreg_rresp           ;
wire              confreg_rlast           ;

//EXCP
wire     [2:0]  excp_secure_cause          ;   //引到Confreg
wire     [31:0] excp_secure_pc             ;   //引到Confreg
//Instance
core_top u_cpu
(
   .aclk      (cpu_clk),
   .aresetn   (cpu_resetn),
   .intrpt    ({7'h0,confreg_int}),
   .arid      (cpu_arid   ),
   .araddr    (cpu_araddr ),
   .arlen     (cpu_arlen  ),
   .arsize    (cpu_arsize ),
   .arburst   (cpu_arburst),
   .arlock    (cpu_arlock ),
   .arcache   (cpu_arcache),
   .arprot    (cpu_arprot ),
   .arvalid   (cpu_arvalid),
   .arready   (cpu_arready),
   .rid       (cpu_rid    ),
   .rdata     (cpu_rdata  ),
   .rresp     (cpu_rresp  ),
   .rlast     (cpu_rlast  ),
   .rvalid    (cpu_rvalid ),
   .rready    (cpu_rready ),
   .awid      (cpu_awid   ),
   .awaddr    (cpu_awaddr ),
   .awlen     (cpu_awlen  ),
   .awsize    (cpu_awsize ),
   .awburst   (cpu_awburst),
   .awlock    (cpu_awlock ),
   .awcache   (cpu_awcache),
   .awprot    (cpu_awprot ),
   .awvalid   (cpu_awvalid),
   .awready   (cpu_awready),
   .wid       (cpu_wid    ),                
   .wdata     (cpu_wdata  ),
   .wstrb     (cpu_wstrb  ),
   .wlast     (cpu_wlast  ),
   .wvalid    (cpu_wvalid ),
   .wready    (cpu_wready ),
   .bid       (cpu_bid    ),
   .bresp     (cpu_bresp  ),
   .bvalid    (cpu_bvalid ),
   .bready    (cpu_bready ),
   
  //.integrity_error_from_checker (integrity_error_from_checker),
   .integrity_error_from_checker (led[0]                      ),   
   .secure_boot_failure          (1'b0                        ),
   .secure_start_addr            (secure_start_addr           ),
   .secure_end_addr              (secure_end_addr             ),
   .excp_secure_cause            (excp_secure_cause           ),   //引到Confreg
   .excp_secure_pc               (excp_secure_pc              ),   //引到Confreg
   
   .break_point  (1'h0),
   .infor_flag   (1'b0),
   .reg_num      (5'b0),
   .ws_valid     (),
   .rf_rdata     (),  
   .debug0_wb_pc       (debug_wb_pc      ),
   .debug0_wb_rf_wen   (debug_wb_rf_wen  ),
   .debug0_wb_rf_wnum  (debug_wb_rf_wnum ),
   .debug0_wb_rf_wdata (debug_wb_rf_wdata),
   .debug0_wb_inst     (debug_wb_inst    )
);
Axi_CDC u_Axi_CDC (
   .axiInClk       (cpu_clk),
   .axiInRst       (cpu_resetn),
   .axiOutClk      (sys_clk),
   .axiOutRst      (sys_resetn),
   .axiIn_awvalid  (cpu_awvalid),
   .axiIn_awready  (cpu_awready),
   .axiIn_awaddr   (cpu_awaddr ),
   .axiIn_awid     (cpu_awid   ),
   .axiIn_awlen    (cpu_awlen  ),
   .axiIn_awsize   (cpu_awsize ),
   .axiIn_awburst  (cpu_awburst),
   .axiIn_awlock   (cpu_awlock ),
   .axiIn_awcache  (cpu_awcache),
   .axiIn_awprot   (cpu_awprot ),
   .axiIn_wvalid   (cpu_wvalid ),
   .axiIn_wready   (cpu_wready ),
   .axiIn_wdata    (cpu_wdata  ),
   .axiIn_wstrb    (cpu_wstrb  ),
   .axiIn_wlast    (cpu_wlast  ),
   .axiIn_bvalid   (cpu_bvalid ),
   .axiIn_bready   (cpu_bready ),
   .axiIn_bid      (cpu_bid    ),
   .axiIn_bresp    (cpu_bresp  ),
   .axiIn_arvalid  (cpu_arvalid),
   .axiIn_arready  (cpu_arready),
   .axiIn_araddr   (cpu_araddr ),
   .axiIn_arid     (cpu_arid   ),
   .axiIn_arlen    (cpu_arlen  ),
   .axiIn_arsize   (cpu_arsize ),
   .axiIn_arburst  (cpu_arburst),
   .axiIn_arlock   (cpu_arlock ),
   .axiIn_arcache  (cpu_arcache),
   .axiIn_arprot   (cpu_arprot ),
   .axiIn_rvalid   (cpu_rvalid ),
   .axiIn_rready   (cpu_rready ),
   .axiIn_rdata    (cpu_rdata  ),
   .axiIn_rid      (cpu_rid    ),
   .axiIn_rresp    (cpu_rresp  ),
   .axiIn_rlast    (cpu_rlast  ),
   .axiOut_awvalid (cpu_sync_awvalid),
   .axiOut_awready (cpu_sync_awready),
   .axiOut_awaddr  (cpu_sync_awaddr ),
   .axiOut_awid    (cpu_sync_awid   ),
   .axiOut_awlen   (cpu_sync_awlen  ),
   .axiOut_awsize  (cpu_sync_awsize ),
   .axiOut_awburst (cpu_sync_awburst),
   .axiOut_awlock  (cpu_sync_awlock ),
   .axiOut_awcache (cpu_sync_awcache),
   .axiOut_awprot  (cpu_sync_awprot ),
   .axiOut_wvalid  (cpu_sync_wvalid ),
   .axiOut_wready  (cpu_sync_wready ),
   .axiOut_wdata   (cpu_sync_wdata  ),
   .axiOut_wstrb   (cpu_sync_wstrb  ),
   .axiOut_wlast   (cpu_sync_wlast  ),
   .axiOut_bvalid  (cpu_sync_bvalid ),
   .axiOut_bready  (cpu_sync_bready ),
   .axiOut_bid     (cpu_sync_bid    ),
   .axiOut_bresp   (cpu_sync_bresp  ),
   .axiOut_arvalid (cpu_sync_arvalid),
   .axiOut_arready (cpu_sync_arready),
   .axiOut_araddr  (cpu_sync_araddr ),
   .axiOut_arid    (cpu_sync_arid   ),
   .axiOut_arlen   (cpu_sync_arlen  ),
   .axiOut_arsize  (cpu_sync_arsize ),
   .axiOut_arburst (cpu_sync_arburst),
   .axiOut_arlock  (cpu_sync_arlock ),
   .axiOut_arcache (cpu_sync_arcache),
   .axiOut_arprot  (cpu_sync_arprot ),
   .axiOut_rvalid  (cpu_sync_rvalid ),
   .axiOut_rready  (cpu_sync_rready ),
   .axiOut_rdata   (cpu_sync_rdata  ),
   .axiOut_rid     (cpu_sync_rid    ),
   .axiOut_rresp   (cpu_sync_rresp  ),
   .axiOut_rlast   (cpu_sync_rlast  )
);

Security_Bridge #(.SIMULATION(SIMULATION))
U_Security_Bridge (
  .sys_clk          (sys_clk     ) ,
  .sys_resetn       (sys_resetn  ) ,
  
  .secure_start_addr            (secure_start_addr           ),
  .secure_end_addr              (secure_end_addr             ),
  .integrity_error_from_checker (integrity_error_from_checker),
  .secure_boot_success          (secure_boot_success         ),
  .secure_boot_failure          (secure_boot_failure         ),
  
  .cpu_sync_awvalid (cpu_sync_awvalid ),
  .cpu_sync_awready (cpu_sync_awready ),
  .cpu_sync_awaddr  (cpu_sync_awaddr  ),
  .cpu_sync_awid    (cpu_sync_awid    ),
  .cpu_sync_awlen   (cpu_sync_awlen   ),
  .cpu_sync_awsize  (cpu_sync_awsize  ),
  .cpu_sync_awburst (cpu_sync_awburst ),
  .cpu_sync_awlock  (cpu_sync_awlock  ),
  .cpu_sync_awcache (cpu_sync_awcache ),
  .cpu_sync_awprot  (cpu_sync_awprot  ),
  .cpu_sync_wvalid  (cpu_sync_wvalid  ),
  .cpu_sync_wready  (cpu_sync_wready  ),
  .cpu_sync_wdata   (cpu_sync_wdata   ),
  .cpu_sync_wstrb   (cpu_sync_wstrb   ),
  .cpu_sync_wlast   (cpu_sync_wlast   ),
  .cpu_sync_bvalid  (cpu_sync_bvalid  ),
  .cpu_sync_bready  (cpu_sync_bready  ),
  .cpu_sync_bid     (cpu_sync_bid     ),
  .cpu_sync_bresp   (cpu_sync_bresp   ),
  .cpu_sync_arvalid (cpu_sync_arvalid ),
  .cpu_sync_arready (cpu_sync_arready ),
  .cpu_sync_araddr  (cpu_sync_araddr  ),
  .cpu_sync_arid    (cpu_sync_arid    ),
  .cpu_sync_arlen   (cpu_sync_arlen   ),
  .cpu_sync_arsize  (cpu_sync_arsize  ),
  .cpu_sync_arburst (cpu_sync_arburst ),
  .cpu_sync_arlock  (cpu_sync_arlock  ),
  .cpu_sync_arcache (cpu_sync_arcache ),
  .cpu_sync_arprot  (cpu_sync_arprot  ),
  .cpu_sync_rvalid  (cpu_sync_rvalid  ),
  .cpu_sync_rready  (cpu_sync_rready  ),
  .cpu_sync_rdata   (cpu_sync_rdata   ),
  .cpu_sync_rid     (cpu_sync_rid     ),
  .cpu_sync_rresp   (cpu_sync_rresp   ),
  .cpu_sync_rlast   (cpu_sync_rlast   ),
  
  .security_awvalid(security_awvalid),
  .security_awready(security_awready),
  .security_awaddr (security_awaddr ),
  .security_awid   (security_awid   ),
  .security_awlen  (security_awlen  ),
  .security_awsize (security_awsize ),
  .security_awburst(security_awburst),
  .security_awlock (security_awlock ),
  .security_awcache(security_awcache),
  .security_awprot (security_awprot ),
  .security_wvalid (security_wvalid ),
  .security_wready (security_wready ),
  .security_wdata  (security_wdata  ),
  .security_wstrb  (security_wstrb  ),
  .security_wlast  (security_wlast  ),
  .security_bvalid (security_bvalid ),
  .security_bready (security_bready ),
  .security_bid    (security_bid    ),
  .security_bresp  (security_bresp  ),
  .security_arvalid(security_arvalid),
  .security_arready(security_arready),
  .security_araddr (security_araddr ),
  .security_arid   (security_arid   ),
  .security_arlen  (security_arlen  ),
  .security_arsize (security_arsize ),
  .security_arburst(security_arburst),
  .security_arlock (security_arlock ),
  .security_arcache(security_arcache),
  .security_arprot (security_arprot ),
  .security_rvalid (security_rvalid ),
  .security_rready (security_rready ),
  .security_rdata  (security_rdata  ),
  .security_rid    (security_rid    ),
  .security_rresp  (security_rresp  ),
  .security_rlast  (security_rlast  )        
);
assign led_rg0 = integrity_error_from_checker ? 2'b10 : 2'b01;
assign led_rg1 = secure_boot_success          ? 2'b01 : 2'b10;


generate if(SIMULATION) begin :sim_Crossbar
AxiCrossbar_1x4 u_AxiCrossbar_1x4 (
        .axiIn_awvalid            (security_awvalid ),
        .axiIn_awready            (security_awready ),
        .axiIn_awaddr             (security_awaddr  ),
        .axiIn_awid               (security_awid    ),
        .axiIn_awlen              (security_awlen   ),
        .axiIn_awsize             (security_awsize  ),
        .axiIn_awburst            (security_awburst ),
        .axiIn_awlock             (security_awlock  ),
        .axiIn_awcache            (security_awcache ),
        .axiIn_awprot             (security_awprot  ),
        .axiIn_wvalid             (security_wvalid  ),
        .axiIn_wready             (security_wready  ),
        .axiIn_wdata              (security_wdata   ),
        .axiIn_wstrb              (security_wstrb   ),
        .axiIn_wlast              (security_wlast   ),
        .axiIn_bvalid             (security_bvalid  ),
        .axiIn_bready             (security_bready  ),
        .axiIn_bid                (security_bid     ),
        .axiIn_bresp              (security_bresp   ),
        .axiIn_arvalid            (security_arvalid ),
        .axiIn_arready            (security_arready ),
        .axiIn_araddr             (security_araddr  ),
        .axiIn_arid               (security_arid    ),
        .axiIn_arlen              (security_arlen   ),
        .axiIn_arsize             (security_arsize  ),
        .axiIn_arburst            (security_arburst ),
        .axiIn_arlock             (security_arlock  ),
        .axiIn_arcache            (security_arcache ),
        .axiIn_arprot             (security_arprot  ),
        .axiIn_rvalid             (security_rvalid  ),
        .axiIn_rready             (security_rready  ),
        .axiIn_rdata              (security_rdata   ),
        .axiIn_rid                (security_rid     ),
        .axiIn_rresp              (security_rresp   ),
        .axiIn_rlast              (security_rlast   ),
        .axiOut_0_awvalid         (ddr_awvalid ),
        .axiOut_0_awready         (ddr_awready ),
        .axiOut_0_awaddr          (ddr_awaddr  ),
        .axiOut_0_awid            (ddr_awid    ),
        .axiOut_0_awlen           (ddr_awlen   ),
        .axiOut_0_awsize          (ddr_awsize  ),
        .axiOut_0_awburst         (ddr_awburst ),
        .axiOut_0_awlock          (ddr_awlock  ),
        .axiOut_0_awcache         (ddr_awcache ),
        .axiOut_0_awprot          (ddr_awprot  ),
        .axiOut_0_wvalid          (ddr_wvalid  ),
        .axiOut_0_wready          (ddr_wready  ),
        .axiOut_0_wdata           (ddr_wdata   ),
        .axiOut_0_wstrb           (ddr_wstrb   ),
        .axiOut_0_wlast           (ddr_wlast   ),
        .axiOut_0_bvalid          (ddr_bvalid  ),
        .axiOut_0_bready          (ddr_bready  ),
        .axiOut_0_bid             (ddr_bid     ),
        .axiOut_0_bresp           (ddr_bresp   ),
        .axiOut_0_arvalid         (ddr_arvalid ),
        .axiOut_0_arready         (ddr_arready ),
        .axiOut_0_araddr          (ddr_araddr  ),
        .axiOut_0_arid            (ddr_arid    ),
        .axiOut_0_arlen           (ddr_arlen   ),
        .axiOut_0_arsize          (ddr_arsize  ),
        .axiOut_0_arburst         (ddr_arburst ),
        .axiOut_0_arlock          (ddr_arlock  ),
        .axiOut_0_arcache         (ddr_arcache ),
        .axiOut_0_arprot          (ddr_arprot  ),
        .axiOut_0_rvalid          (ddr_rvalid  ),
        .axiOut_0_rready          (ddr_rready  ),
        .axiOut_0_rdata           (ddr_rdata   ),
        .axiOut_0_rid             (ddr_rid     ),
        .axiOut_0_rresp           (ddr_rresp   ),
        .axiOut_0_rlast           (ddr_rlast   ),
        .axiOut_1_awvalid         (uart_awvalid ),
        .axiOut_1_awready         (uart_awready ),
        .axiOut_1_awaddr          (uart_awaddr  ),
        .axiOut_1_awid            (uart_awid    ),
        .axiOut_1_awlen           (uart_awlen   ),
        .axiOut_1_awsize          (uart_awsize  ),
        .axiOut_1_awburst         (uart_awburst ),
        .axiOut_1_awlock          (uart_awlock  ),
        .axiOut_1_awcache         (uart_awcache ),
        .axiOut_1_awprot          (uart_awprot  ),
        .axiOut_1_wvalid          (uart_wvalid  ),
        .axiOut_1_wready          (uart_wready  ),
        .axiOut_1_wdata           (uart_wdata   ),
        .axiOut_1_wstrb           (uart_wstrb   ),
        .axiOut_1_wlast           (uart_wlast   ),
        .axiOut_1_bvalid          (uart_bvalid  ),
        .axiOut_1_bready          (uart_bready  ),
        .axiOut_1_bid             (uart_bid     ),
        .axiOut_1_bresp           (uart_bresp   ),
        .axiOut_1_arvalid         (uart_arvalid ),
        .axiOut_1_arready         (uart_arready ),
        .axiOut_1_araddr          (uart_araddr  ),
        .axiOut_1_arid            (uart_arid    ),
        .axiOut_1_arlen           (uart_arlen   ),
        .axiOut_1_arsize          (uart_arsize  ),
        .axiOut_1_arburst         (uart_arburst ),
        .axiOut_1_arlock          (uart_arlock  ),
        .axiOut_1_arcache         (uart_arcache ),
        .axiOut_1_arprot          (uart_arprot  ),
        .axiOut_1_rvalid          (uart_rvalid  ),
        .axiOut_1_rready          (uart_rready  ),
        .axiOut_1_rdata           (uart_rdata   ),
        .axiOut_1_rid             (uart_rid     ),
        .axiOut_1_rresp           (uart_rresp   ),
        .axiOut_1_rlast           (uart_rlast   ),
        .axiOut_2_awvalid         (flash_awvalid   ),
        .axiOut_2_awready         (flash_awready   ),
        .axiOut_2_awaddr          (flash_awaddr    ),
        .axiOut_2_awid            (flash_awid      ),
        .axiOut_2_awlen           (flash_awlen     ),
        .axiOut_2_awsize          (flash_awsize    ),
        .axiOut_2_awburst         (flash_awburst   ),
        .axiOut_2_awlock          (flash_awlock    ),
        .axiOut_2_awcache         (flash_awcache   ),
        .axiOut_2_awprot          (flash_awprot    ),
        .axiOut_2_wvalid          (flash_wvalid    ),
        .axiOut_2_wready          (flash_wready    ),
        .axiOut_2_wdata           (flash_wdata     ),
        .axiOut_2_wstrb           (flash_wstrb     ),
        .axiOut_2_wlast           (flash_wlast     ),
        .axiOut_2_bvalid          (flash_bvalid    ),
        .axiOut_2_bready          (flash_bready    ),
        .axiOut_2_bid             (flash_bid       ),
        .axiOut_2_bresp           (flash_bresp     ),
        .axiOut_2_arvalid         (flash_arvalid   ),
        .axiOut_2_arready         (flash_arready   ),
        .axiOut_2_araddr          (flash_araddr    ),
        .axiOut_2_arid            (flash_arid      ),
        .axiOut_2_arlen           (flash_arlen     ),
        .axiOut_2_arsize          (flash_arsize    ),
        .axiOut_2_arburst         (flash_arburst   ),
        .axiOut_2_arlock          (flash_arlock    ),
        .axiOut_2_arcache         (flash_arcache   ),
        .axiOut_2_arprot          (flash_arprot    ),
        .axiOut_2_rvalid          (flash_rvalid    ),
        .axiOut_2_rready          (flash_rready    ),
        .axiOut_2_rdata           (flash_rdata     ),
        .axiOut_2_rid             (flash_rid       ),
        .axiOut_2_rresp           (flash_rresp     ),
        .axiOut_2_rlast           (flash_rlast     ),
        .axiOut_3_awvalid         (confreg_awvalid ),
        .axiOut_3_awready         (confreg_awready ),
        .axiOut_3_awaddr          (confreg_awaddr  ),
        .axiOut_3_awid            (confreg_awid    ),
        .axiOut_3_awlen           (confreg_awlen   ),
        .axiOut_3_awsize          (confreg_awsize  ),
        .axiOut_3_awburst         (confreg_awburst ),
        .axiOut_3_awlock          (confreg_awlock  ),
        .axiOut_3_awcache         (confreg_awcache ),
        .axiOut_3_awprot          (confreg_awprot  ),
        .axiOut_3_wvalid          (confreg_wvalid  ),
        .axiOut_3_wready          (confreg_wready  ),
        .axiOut_3_wdata           (confreg_wdata   ),
        .axiOut_3_wstrb           (confreg_wstrb   ),
        .axiOut_3_wlast           (confreg_wlast   ),
        .axiOut_3_bvalid          (confreg_bvalid  ),
        .axiOut_3_bready          (confreg_bready  ),
        .axiOut_3_bid             (confreg_bid     ),
        .axiOut_3_bresp           (confreg_bresp   ),
        .axiOut_3_arvalid         (confreg_arvalid ),
        .axiOut_3_arready         (confreg_arready ),
        .axiOut_3_araddr          (confreg_araddr  ),
        .axiOut_3_arid            (confreg_arid    ),
        .axiOut_3_arlen           (confreg_arlen   ),
        .axiOut_3_arsize          (confreg_arsize  ),
        .axiOut_3_arburst         (confreg_arburst ),
        .axiOut_3_arlock          (confreg_arlock  ),
        .axiOut_3_arcache         (confreg_arcache ),
        .axiOut_3_arprot          (confreg_arprot  ),
        .axiOut_3_rvalid          (confreg_rvalid  ),
        .axiOut_3_rready          (confreg_rready  ),
        .axiOut_3_rdata           (confreg_rdata   ),
        .axiOut_3_rid             (confreg_rid     ),
        .axiOut_3_rresp           (confreg_rresp   ),
        .axiOut_3_rlast           (confreg_rlast   ),
        .clk                      (sys_clk),
        .resetn                   (sys_resetn)
);
end
else begin : FPGA_Crossbar
AxiCrossbar_1x4 u_AxiCrossbar_1x4 (
        .axiIn_awvalid            (security_awvalid ),
        .axiIn_awready            (security_awready ),
        .axiIn_awaddr             (security_awaddr  ),
        .axiIn_awid               (security_awid    ),
        .axiIn_awlen              (security_awlen   ),
        .axiIn_awsize             (security_awsize  ),
        .axiIn_awburst            (security_awburst ),
        .axiIn_awlock             (security_awlock  ),
        .axiIn_awcache            (security_awcache ),
        .axiIn_awprot             (security_awprot  ),
        .axiIn_wvalid             (security_wvalid  ),
        .axiIn_wready             (security_wready  ),
        .axiIn_wdata              (security_wdata   ),
        .axiIn_wstrb              (security_wstrb   ),
        .axiIn_wlast              (security_wlast   ),
        .axiIn_bvalid             (security_bvalid  ),
        .axiIn_bready             (security_bready  ),
        .axiIn_bid                (security_bid     ),
        .axiIn_bresp              (security_bresp   ),
        .axiIn_arvalid            (security_arvalid ),
        .axiIn_arready            (security_arready ),
        .axiIn_araddr             (security_araddr  ),
        .axiIn_arid               (security_arid    ),
        .axiIn_arlen              (security_arlen   ),
        .axiIn_arsize             (security_arsize  ),
        .axiIn_arburst            (security_arburst ),
        .axiIn_arlock             (security_arlock  ),
        .axiIn_arcache            (security_arcache ),
        .axiIn_arprot             (security_arprot  ),
        .axiIn_rvalid             (security_rvalid  ),
        .axiIn_rready             (security_rready  ),
        .axiIn_rdata              (security_rdata   ),
        .axiIn_rid                (security_rid     ),
        .axiIn_rresp              (security_rresp   ),
        .axiIn_rlast              (security_rlast   ),
        .axiOut_0_awvalid         (flash_awvalid   ),
        .axiOut_0_awready         (flash_awready   ),
        .axiOut_0_awaddr          (flash_awaddr    ),
        .axiOut_0_awid            (flash_awid      ),
        .axiOut_0_awlen           (flash_awlen     ),
        .axiOut_0_awsize          (flash_awsize    ),
        .axiOut_0_awburst         (flash_awburst   ),
        .axiOut_0_awlock          (flash_awlock    ),
        .axiOut_0_awcache         (flash_awcache   ),
        .axiOut_0_awprot          (flash_awprot    ),
        .axiOut_0_wvalid          (flash_wvalid    ),
        .axiOut_0_wready          (flash_wready    ),
        .axiOut_0_wdata           (flash_wdata     ),
        .axiOut_0_wstrb           (flash_wstrb     ),
        .axiOut_0_wlast           (flash_wlast     ),
        .axiOut_0_bvalid          (flash_bvalid    ),
        .axiOut_0_bready          (flash_bready    ),
        .axiOut_0_bid             (flash_bid       ),
        .axiOut_0_bresp           (flash_bresp     ),
        .axiOut_0_arvalid         (flash_arvalid   ),
        .axiOut_0_arready         (flash_arready   ),
        .axiOut_0_araddr          (flash_araddr    ),
        .axiOut_0_arid            (flash_arid      ),
        .axiOut_0_arlen           (flash_arlen     ),
        .axiOut_0_arsize          (flash_arsize    ),
        .axiOut_0_arburst         (flash_arburst   ),
        .axiOut_0_arlock          (flash_arlock    ),
        .axiOut_0_arcache         (flash_arcache   ),
        .axiOut_0_arprot          (flash_arprot    ),
        .axiOut_0_rvalid          (flash_rvalid    ),
        .axiOut_0_rready          (flash_rready    ),
        .axiOut_0_rdata           (flash_rdata     ),
        .axiOut_0_rid             (flash_rid       ),
        .axiOut_0_rresp           (flash_rresp     ),
        .axiOut_0_rlast           (flash_rlast     ),
        .axiOut_1_awvalid         (uart_awvalid ),
        .axiOut_1_awready         (uart_awready ),
        .axiOut_1_awaddr          (uart_awaddr  ),
        .axiOut_1_awid            (uart_awid    ),
        .axiOut_1_awlen           (uart_awlen   ),
        .axiOut_1_awsize          (uart_awsize  ),
        .axiOut_1_awburst         (uart_awburst ),
        .axiOut_1_awlock          (uart_awlock  ),
        .axiOut_1_awcache         (uart_awcache ),
        .axiOut_1_awprot          (uart_awprot  ),
        .axiOut_1_wvalid          (uart_wvalid  ),
        .axiOut_1_wready          (uart_wready  ),
        .axiOut_1_wdata           (uart_wdata   ),
        .axiOut_1_wstrb           (uart_wstrb   ),
        .axiOut_1_wlast           (uart_wlast   ),
        .axiOut_1_bvalid          (uart_bvalid  ),
        .axiOut_1_bready          (uart_bready  ),
        .axiOut_1_bid             (uart_bid     ),
        .axiOut_1_bresp           (uart_bresp   ),
        .axiOut_1_arvalid         (uart_arvalid ),
        .axiOut_1_arready         (uart_arready ),
        .axiOut_1_araddr          (uart_araddr  ),
        .axiOut_1_arid            (uart_arid    ),
        .axiOut_1_arlen           (uart_arlen   ),
        .axiOut_1_arsize          (uart_arsize  ),
        .axiOut_1_arburst         (uart_arburst ),
        .axiOut_1_arlock          (uart_arlock  ),
        .axiOut_1_arcache         (uart_arcache ),
        .axiOut_1_arprot          (uart_arprot  ),
        .axiOut_1_rvalid          (uart_rvalid  ),
        .axiOut_1_rready          (uart_rready  ),
        .axiOut_1_rdata           (uart_rdata   ),
        .axiOut_1_rid             (uart_rid     ),
        .axiOut_1_rresp           (uart_rresp   ),
        .axiOut_1_rlast           (uart_rlast   ),
        .axiOut_2_awvalid         (ddr_awvalid ),
        .axiOut_2_awready         (ddr_awready ),
        .axiOut_2_awaddr          (ddr_awaddr  ),
        .axiOut_2_awid            (ddr_awid    ),
        .axiOut_2_awlen           (ddr_awlen   ),
        .axiOut_2_awsize          (ddr_awsize  ),
        .axiOut_2_awburst         (ddr_awburst ),
        .axiOut_2_awlock          (ddr_awlock  ),
        .axiOut_2_awcache         (ddr_awcache ),
        .axiOut_2_awprot          (ddr_awprot  ),
        .axiOut_2_wvalid          (ddr_wvalid  ),
        .axiOut_2_wready          (ddr_wready  ),
        .axiOut_2_wdata           (ddr_wdata   ),
        .axiOut_2_wstrb           (ddr_wstrb   ),
        .axiOut_2_wlast           (ddr_wlast   ),
        .axiOut_2_bvalid          (ddr_bvalid  ),
        .axiOut_2_bready          (ddr_bready  ),
        .axiOut_2_bid             (ddr_bid     ),
        .axiOut_2_bresp           (ddr_bresp   ),
        .axiOut_2_arvalid         (ddr_arvalid ),
        .axiOut_2_arready         (ddr_arready ),
        .axiOut_2_araddr          (ddr_araddr  ),
        .axiOut_2_arid            (ddr_arid    ),
        .axiOut_2_arlen           (ddr_arlen   ),
        .axiOut_2_arsize          (ddr_arsize  ),
        .axiOut_2_arburst         (ddr_arburst ),
        .axiOut_2_arlock          (ddr_arlock  ),
        .axiOut_2_arcache         (ddr_arcache ),
        .axiOut_2_arprot          (ddr_arprot  ),
        .axiOut_2_rvalid          (ddr_rvalid  ),
        .axiOut_2_rready          (ddr_rready  ),
        .axiOut_2_rdata           (ddr_rdata   ),
        .axiOut_2_rid             (ddr_rid     ),
        .axiOut_2_rresp           (ddr_rresp   ),
        .axiOut_2_rlast           (ddr_rlast   ),
        .axiOut_3_awvalid         (confreg_awvalid ),
        .axiOut_3_awready         (confreg_awready ),
        .axiOut_3_awaddr          (confreg_awaddr  ),
        .axiOut_3_awid            (confreg_awid    ),
        .axiOut_3_awlen           (confreg_awlen   ),
        .axiOut_3_awsize          (confreg_awsize  ),
        .axiOut_3_awburst         (confreg_awburst ),
        .axiOut_3_awlock          (confreg_awlock  ),
        .axiOut_3_awcache         (confreg_awcache ),
        .axiOut_3_awprot          (confreg_awprot  ),
        .axiOut_3_wvalid          (confreg_wvalid  ),
        .axiOut_3_wready          (confreg_wready  ),
        .axiOut_3_wdata           (confreg_wdata   ),
        .axiOut_3_wstrb           (confreg_wstrb   ),
        .axiOut_3_wlast           (confreg_wlast   ),
        .axiOut_3_bvalid          (confreg_bvalid  ),
        .axiOut_3_bready          (confreg_bready  ),
        .axiOut_3_bid             (confreg_bid     ),
        .axiOut_3_bresp           (confreg_bresp   ),
        .axiOut_3_arvalid         (confreg_arvalid ),
        .axiOut_3_arready         (confreg_arready ),
        .axiOut_3_araddr          (confreg_araddr  ),
        .axiOut_3_arid            (confreg_arid    ),
        .axiOut_3_arlen           (confreg_arlen   ),
        .axiOut_3_arsize          (confreg_arsize  ),
        .axiOut_3_arburst         (confreg_arburst ),
        .axiOut_3_arlock          (confreg_arlock  ),
        .axiOut_3_arcache         (confreg_arcache ),
        .axiOut_3_arprot          (confreg_arprot  ),
        .axiOut_3_rvalid          (confreg_rvalid  ),
        .axiOut_3_rready          (confreg_rready  ),
        .axiOut_3_rdata           (confreg_rdata   ),
        .axiOut_3_rid             (confreg_rid     ),
        .axiOut_3_rresp           (confreg_rresp   ),
        .axiOut_3_rlast           (confreg_rlast   ),
        .clk                      (sys_clk),
        .resetn                   (sys_resetn)
);
end
endgenerate


generate if(SIMULATION) begin :sim_FLASH
//SIM:FLASH_RAM:0x4000_0000 – 0x407F_FFFF FLASH_REG 0x4FE80000 - 0x4FE8FFFF 
spi_flash_ctrl U_FLASH                    
(                                         
        .aclk           (sys_clk           ),       
        .aresetn        (sys_resetn        ),       
        .spi_addr       (16'h4fe8          ),   
        .fast_startup   (1'b0              ),
        .power_down_req (1'b0              ),
        .power_down_ack (                  ),
        .s_awid         (flash_awid        ),
        .s_awaddr       (flash_awaddr      ),
        .s_awlen        (flash_awlen       ),
        .s_awsize       (flash_awsize      ),
        .s_awburst      (flash_awburst     ),
        .s_awlock       (flash_awlock      ),
        .s_awcache      (flash_awcache     ),
        .s_awprot       (flash_awprot      ),
        .s_awvalid      (flash_awvalid     ),
        .s_awready      (flash_awready     ),
        .s_wready       (flash_wready      ),
        .s_wid          (flash_wid         ),
        .s_wdata        (flash_wdata       ),
        .s_wstrb        (flash_wstrb       ),
        .s_wlast        (flash_wlast       ),
        .s_wvalid       (flash_wvalid      ),
        .s_bid          (flash_bid         ),
        .s_bresp        (flash_bresp       ),
        .s_bvalid       (flash_bvalid      ),
        .s_bready       (flash_bready      ),
        .s_arid         (flash_arid        ),
        .s_araddr       (flash_araddr      ),
        .s_arlen        (flash_arlen       ),
        .s_arsize       (flash_arsize      ),
        .s_arburst      (flash_arburst     ),
        .s_arlock       (flash_arlock      ),
        .s_arcache      (flash_arcache     ),
        .s_arprot       (flash_arprot      ),
        .s_arvalid      (flash_arvalid     ),
        .s_arready      (flash_arready     ),
        .s_rready       (flash_rready      ),
        .s_rid          (flash_rid         ),
        .s_rdata        (flash_rdata       ),
        .s_rresp        (flash_rresp       ),
        .s_rlast        (flash_rlast       ),
        .s_rvalid       (flash_rvalid      ),       
        .csn_o          (spi_csn_o         ),
        .csn_en         (spi_csn_en        ), 
        .sck_o          (spi_sck_o         ),
        .sdo_i          (spi_sdo_i         ),
        .sdo_o          (spi_sdo_o         ),
        .sdo_en         (spi_sdo_en        ), 
        .sdi_i          (spi_sdi_i         ),
        .sdi_o          (spi_sdi_o         ),
        .sdi_en         (spi_sdi_en        ),
        .inta_o         (spi_inta_o        )
);
end
else begin : FPGA_FLASH
//FPGA:FLASH_RAM:0x1C00_0000 – 0x1C7F_FFFF FLASH_REG 0x1FE80000 - 0x1FE8FFFF 
spi_flash_ctrl U_FLASH                    
(                                         
        .aclk           (sys_clk           ),       
        .aresetn        (sys_resetn        ),       
        .spi_addr       (16'h1fe8          ),   
        .fast_startup   (1'b0              ),
        .power_down_req (1'b0              ),
        .power_down_ack (                  ),
        .s_awid         (flash_awid        ),
        .s_awaddr       (flash_awaddr      ),
        .s_awlen        (flash_awlen       ),
        .s_awsize       (flash_awsize      ),
        .s_awburst      (flash_awburst     ),
        .s_awlock       (flash_awlock      ),
        .s_awcache      (flash_awcache     ),
        .s_awprot       (flash_awprot      ),
        .s_awvalid      (flash_awvalid     ),
        .s_awready      (flash_awready     ),
        .s_wready       (flash_wready      ),
        .s_wid          (flash_wid         ),
        .s_wdata        (flash_wdata       ),
        .s_wstrb        (flash_wstrb       ),
        .s_wlast        (flash_wlast       ),
        .s_wvalid       (flash_wvalid      ),
        .s_bid          (flash_bid         ),
        .s_bresp        (flash_bresp       ),
        .s_bvalid       (flash_bvalid      ),
        .s_bready       (flash_bready      ),
        .s_arid         (flash_arid        ),
        .s_araddr       (flash_araddr      ),
        .s_arlen        (flash_arlen       ),
        .s_arsize       (flash_arsize      ),
        .s_arburst      (flash_arburst     ),
        .s_arlock       (flash_arlock      ),
        .s_arcache      (flash_arcache     ),
        .s_arprot       (flash_arprot      ),
        .s_arvalid      (flash_arvalid     ),
        .s_arready      (flash_arready     ),
        .s_rready       (flash_rready      ),
        .s_rid          (flash_rid         ),
        .s_rdata        (flash_rdata       ),
        .s_rresp        (flash_rresp       ),
        .s_rlast        (flash_rlast       ),
        .s_rvalid       (flash_rvalid      ),        
        .csn_o          (spi_csn_o         ),
        .csn_en         (spi_csn_en        ), 
        .sck_o          (spi_sck_o         ),
        .sdo_i          (spi_sdo_i         ),
        .sdo_o          (spi_sdo_o         ),
        .sdo_en         (spi_sdo_en        ), 
        .sdi_i          (spi_sdi_i         ),
        .sdi_o          (spi_sdi_o         ),
        .sdi_en         (spi_sdi_en        ),
        .inta_o         (spi_inta_o        )
);
end
endgenerate
//UART
axi_uart_controller u_axi_uart_controller
(
        .clk           (sys_clk),
        .rst_n         (sys_resetn),
        .axi_s_awid    (uart_awid   ),
        .axi_s_awaddr  (uart_awaddr ),
        .axi_s_awlen   (uart_awlen  ),
        .axi_s_awsize  (uart_awsize ),
        .axi_s_awburst (uart_awburst),
        .axi_s_awlock  (uart_awlock ),
        .axi_s_awcache (uart_awcache),
        .axi_s_awprot  (uart_awprot ),
        .axi_s_awvalid (uart_awvalid),
        .axi_s_awready (uart_awready),
        .axi_s_wid     (5'h0    ),      
        .axi_s_wdata   (uart_wdata  ),
        .axi_s_wstrb   (uart_wstrb  ),
        .axi_s_wlast   (uart_wlast  ),
        .axi_s_wvalid  (uart_wvalid ),
        .axi_s_wready  (uart_wready ),
        .axi_s_bid     (uart_bid    ),
        .axi_s_bresp   (uart_bresp  ),
        .axi_s_bvalid  (uart_bvalid ),
        .axi_s_bready  (uart_bready ),
        .axi_s_arid    (uart_arid   ),
        .axi_s_araddr  (uart_araddr ),
        .axi_s_arlen   (uart_arlen  ),
        .axi_s_arsize  (uart_arsize ),
        .axi_s_arburst (uart_arburst),
        .axi_s_arlock  (uart_arlock ),
        .axi_s_arcache (uart_arcache),
        .axi_s_arprot  (uart_arprot ),
        .axi_s_arvalid (uart_arvalid),
        .axi_s_arready (uart_arready),
        .axi_s_rid     (uart_rid    ),
        .axi_s_rdata   (uart_rdata  ),
        .axi_s_rresp   (uart_rresp  ),
        .axi_s_rlast   (uart_rlast  ),
        .axi_s_rvalid  (uart_rvalid ),
        .axi_s_rready  (uart_rready ),
        .apb_rw_dma    (1'b0),
        .apb_psel_dma  (1'b0),
        .apb_enab_dma  (1'b0),
        .apb_addr_dma  (20'b0),
        .apb_valid_dma (1'b0),
        .apb_wdata_dma (32'b0),
        .apb_rdata_dma (),
        .apb_ready_dma (),
        .dma_grant     (),
        .dma_req_o     (),
        .dma_ack_i     (1'b0),
        .uart0_txd_i   (uart0_txd_i  ),
        .uart0_txd_o   (uart0_txd_o  ),
        .uart0_txd_oe  (uart0_txd_oe ),
        .uart0_rxd_i   (uart0_rxd_i  ),
        .uart0_rxd_o   (uart0_rxd_o  ),
        .uart0_rxd_oe  (uart0_rxd_oe ),
        .uart0_rts_o   (uart0_rts_o  ),
        .uart0_dtr_o   (uart0_dtr_o  ),
        .uart0_cts_i   (uart0_cts_i  ),
        .uart0_dsr_i   (uart0_dsr_i  ),
        .uart0_dcd_i   (uart0_dcd_i  ),
        .uart0_ri_i    (uart0_ri_i   ),
        .uart0_int     (uart0_int    )
);
generate if(SIMULATION && `SIMU_USE_DDR==0) begin: sim_ram
//axi ram
axi_wrap_ram_sp  #(  
        .Init_File(`SRAM_Init_File))
    u_axi_wrap_ram_sp(
        .aclk         (sys_clk),
        .aresetn      (sys_resetn),
        .axi_arid     (ddr_arid   ),
        .axi_araddr   (ddr_araddr ),
        .axi_arlen    (ddr_arlen  ),
        .axi_arsize   (ddr_arsize ),
        .axi_arburst  (ddr_arburst),
        .axi_arlock   (ddr_arlock ),
        .axi_arcache  (ddr_arcache),
        .axi_arprot   (ddr_arprot ),
        .axi_arvalid  (ddr_arvalid),
        .axi_arready  (ddr_arready),  
        .axi_rid      (ddr_rid    ),
        .axi_rdata    (ddr_rdata  ),
        .axi_rresp    (ddr_rresp  ),
        .axi_rlast    (ddr_rlast  ),
        .axi_rvalid   (ddr_rvalid ),
        .axi_rready   (ddr_rready ),   
        .axi_awid     (ddr_awid   ),
        .axi_awaddr   (ddr_awaddr ),
        .axi_awlen    (ddr_awlen  ),
        .axi_awsize   (ddr_awsize ),
        .axi_awburst  (ddr_awburst),
        .axi_awlock   (ddr_awlock ),
        .axi_awcache  (ddr_awcache),
        .axi_awprot   (ddr_awprot ),
        .axi_awvalid  (ddr_awvalid),
        .axi_awready  (ddr_awready),
        .axi_wdata    (ddr_wdata  ),
        .axi_wstrb    (ddr_wstrb  ),
        .axi_wlast    (ddr_wlast  ),
        .axi_wvalid   (ddr_wvalid ),
        .axi_wready   (ddr_wready ),   
        .axi_bid      (ddr_bid    ),
        .axi_bresp    (ddr_bresp  ),
        .axi_bvalid   (ddr_bvalid ),
        .axi_bready   (ddr_bready )
);
end
else begin : ddr3
//DDR
axi_wrap_ddr  u_axi_wrap_ddr (
    .aclk                    ( sys_clk           ), //50MHZ
    .aresetn                 ( sys_resetn        ),
    .xtal_clk                ( clk               ), //100MHZ
    .button_resetn           ( resetn            ),
    .ddr_clk_ref             ( ddr_clk_ref       ), //200MHZ
    .ddr_aresetn             ( ddr_aresetn       ),
      
    .axi_arid                ( ddr_arid          ),
    .axi_araddr              ( ddr_araddr        ),
    .axi_arlen               ( ddr_arlen         ),
    .axi_arsize              ( ddr_arsize        ),
    .axi_arburst             ( ddr_arburst       ),
    .axi_arlock              ( ddr_arlock        ),
    .axi_arcache             ( ddr_arcache       ),
    .axi_arprot              ( ddr_arprot        ),
    .axi_arvalid             ( ddr_arvalid       ),
    .axi_rready              ( ddr_rready        ),
    .axi_awid                ( ddr_awid          ),
    .axi_awaddr              ( ddr_awaddr        ),
    .axi_awlen               ( ddr_awlen         ),
    .axi_awsize              ( ddr_awsize        ),
    .axi_awburst             ( ddr_awburst       ),
    .axi_awlock              ( ddr_awlock        ),
    .axi_awcache             ( ddr_awcache       ),
    .axi_awprot              ( ddr_awprot        ),
    .axi_awvalid             ( ddr_awvalid       ),
    .axi_wdata               ( ddr_wdata         ),
    .axi_wstrb               ( ddr_wstrb         ),
    .axi_wlast               ( ddr_wlast         ),
    .axi_wvalid              ( ddr_wvalid        ),
    .axi_bready              ( ddr_bready        ),
    .axi_arready             ( ddr_arready       ),
    .axi_rid                 ( ddr_rid           ),
    .axi_rdata               ( ddr_rdata         ),
    .axi_rresp               ( ddr_rresp         ),
    .axi_rlast               ( ddr_rlast         ),
    .axi_rvalid              ( ddr_rvalid        ),
    .axi_awready             ( ddr_awready       ),
    .axi_wready              ( ddr_wready        ),
    .axi_bid                 ( ddr_bid           ),
    .axi_bresp               ( ddr_bresp         ),
    .axi_bvalid              ( ddr_bvalid        ),
    
    .ddr3_addr               ( ddr3_addr         ),
    .ddr3_ba                 ( ddr3_ba           ),
    .ddr3_ras_n              ( ddr3_ras_n        ),
    .ddr3_cas_n              ( ddr3_cas_n        ),
    .ddr3_we_n               ( ddr3_we_n         ),
    .ddr3_odt                ( ddr3_odt          ),
    .ddr3_reset_n            ( ddr3_reset_n      ),
    .ddr3_cke                ( ddr3_cke          ),
    .ddr3_dm                 ( ddr3_dm           ),
    .ddr3_ck_p               ( ddr3_ck_p         ),
    .ddr3_ck_n               ( ddr3_ck_n         ),
    .ddr3_dq                 ( ddr3_dq           ),
    .ddr3_dqs_p              ( ddr3_dqs_p        ),
    .ddr3_dqs_n              ( ddr3_dqs_n        )
);
end
endgenerate

//Confreg


confreg #(.SIMULATION(SIMULATION)) u_confreg
(
    .cpu_clk     ( cpu_clk          ),     
    .aclk        ( sys_clk          ),     
    .aresetn     ( sys_resetn       ),     
    .cpu_resetn  ( cpu_resetn       ),    

    .arid        (confreg_arid[3:0]     ),
    .araddr      (confreg_araddr        ),
    .arlen       (confreg_arlen         ),
    .arsize      (confreg_arsize        ),
    .arburst     (confreg_arburst       ),
    .arlock      (confreg_arlock        ),
    .arcache     (confreg_arcache       ),
    .arprot      (confreg_arprot        ),
    .arvalid     (confreg_arvalid       ),
    .arready     (confreg_arready       ),
    .rid         (confreg_rid[3:0]      ),
    .rdata       (confreg_rdata         ),
    .rresp       (confreg_rresp         ),
    .rlast       (confreg_rlast         ),
    .rvalid      (confreg_rvalid        ),
    .rready      (confreg_rready        ),
    .awid        (confreg_awid[3:0]     ),
    .awaddr      (confreg_awaddr        ),
    .awlen       (confreg_awlen         ),
    .awsize      (confreg_awsize        ),
    .awburst     (confreg_awburst       ),
    .awlock      (confreg_awlock        ),
    .awcache     (confreg_awcache       ),
    .awprot      (confreg_awprot        ),
    .awvalid     (confreg_awvalid       ),
    .awready     (confreg_awready       ),
    .wdata       (confreg_wdata         ),
    .wstrb       (confreg_wstrb         ),
    .wlast       (confreg_wlast         ),
    .wvalid      (confreg_wvalid        ),
    .wready      (confreg_wready        ),
    .bid         (confreg_bid[3:0]      ),
    .bresp       (confreg_bresp         ),
    .bvalid      (confreg_bvalid        ),
    .bready      (confreg_bready        ), 
    
    .excp_secure_cause   (excp_secure_cause)         ,
    .excp_secure_pc      (excp_secure_pc   )         ,
    .confreg_int (confreg_int ),
    .led         ( led        ),   
   // .led_rg0     ( led_rg0    ),          //Security
   // .led_rg1     ( led_rg1    ),          //Security
    .num_csn     ( num_csn    ),     
    .num_a_g     ( num_a_g    ),  
    .num_data    ( num_data   ),      
    .switch      ( switch     ),    
    .btn_key_col ( btn_key_col),         
    .btn_key_row ( btn_key_row),          
    .btn_step    ( btn_step   )   
);

endmodule
