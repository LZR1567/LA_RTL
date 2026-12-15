module int_ctrl_one (
    input  wire clk,        
    input  wire resetn,     
    input  wire int_in,     
    input  wire int_en,     
    input  wire int_edge,   
    input  wire int_pol,    
    input  wire int_clr,    
    output reg  int_state   
);

reg int_in_r;  // 用于边沿检测的输入寄存器

always @(posedge clk or negedge resetn) begin
    if (!resetn) begin
        int_in_r  <= 1'b0;
        int_state <= 1'b0;
    end
    else begin
        int_in_r <= int_in;  // 寄存输入信号用于边沿检测
        
        if (int_edge) begin  // 边沿触发模式
            // 清除中断优先
            if (int_clr) begin
                int_state <= 1'b0;
            end
            // 检测有效边沿
            else if (int_en) begin
                if (int_pol) begin  // 上升沿检测
                    if (int_in & ~int_in_r) 
                        int_state <= 1'b1;
                end
                else begin  // 下降沿检测
                    if (~int_in & int_in_r) 
                        int_state <= 1'b1;
                end
            end
        end
        else begin  // 电平触发模式
            if (int_pol)  // 高电平有效
                int_state <= int_en & int_in;
            else          // 低电平有效
                int_state <= int_en & ~int_in;
        end
    end
end

endmodule



module  int_ctrl #(parameter N=5)(
    input           sys_clk     ,
    input           sys_resetn  ,
    input           cpu_clk     ,            //用于跨时钟域处理，int_out将输出给处理器核
    input           cpu_resetn  ,
    input  [N-1:0]  int_in      ,            //输入的中断信号int_in[3:0]：touch_btn_data int_in[4]：timer_int
    input  [N-1:0]  int_en      ,            //为1表示使能比特位对应设备中断
    input  [N-1:0]  int_edge    ,            //为1表示边沿触发中断,为 0 表示电平触发
    input  [N-1:0]  int_pol     ,            //1：高电平/上升沿 0:低电平/下降沿
    input  [N-1:0]  int_clr     ,            //为1表示清除中断（针对边沿触发的中断）
    output [N-1:0]  int_state   ,            //为1表示对应位的中断有效
    output          int_out                  //输出给处理器核的中断信号 int_out->confreg_int->intrpt[0](CPU)
);
    genvar  i;
    generate   for(i=0;i<N;i=i+1) begin
        int_ctrl_one    U_int_ctrl_one(
                .clk        (sys_clk)    ,
                .resetn     (sys_resetn) ,
                .int_in     (int_in[i])  ,
                .int_en     (int_en[i])  ,  
                .int_edge   (int_edge[i]),
                .int_pol    (int_pol [i]),
                .int_clr    (int_clr [i]),
                .int_state  (int_state[i])
        );  
    end
    endgenerate
    
    reg int_valid;                          
    always@(posedge sys_clk or negedge  sys_resetn) begin
        if(~sys_resetn) begin
            int_valid <=1'b0;
        end
        else begin
            int_valid <= |int_state;                //有一个中断源为高，就表示有中断到来。
        end       
    end
//跨时钟域处理 int_valid变成CPU需要的int_out  int_valid打两拍
    reg   [1:0]    int_valid_r;
    always@(posedge cpu_clk or negedge  cpu_resetn) begin
        if(~cpu_resetn) begin
            int_valid_r <=2'b0;
        end
        else begin
            int_valid_r <= {int_valid_r[0],int_valid};                
        end       
    end    
    assign   int_out    = int_valid_r[1];
     

endmodule