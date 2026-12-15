module tee_ctrl (
    input                           clk,
    input                           reset,
    // CSR inputs
    input           pg_out,
    input           da_out,
    input [31:0]    dmw0_out,
    input [31:0]    dmw1_out,
    input [1:0]     datf_out,
    input [1:0]     datm_out,
    input [1:0]     plv_out,
 //安全寄存器   
    input [31:0]    csr_securitycsr,                 
 //异常处理信息     
    input           integrity_error_from_checker ,   //安全风险异常触发
    input           secure_boot_failure          ,   //安全风险异常触发
    input [31:0]    current_pc                   ,   //当前PC值
    // Access info from axi_bridge
    input           access_valid, 
    input [31:0]    access_addr,

    // Outputs
    output             excp_secure,         //风险异常触发信号
    output reg  [2:0]  excp_secure_cause,   //异常原因编码 (供软件读取)   
    output reg [31:0]  excp_secure_pc,      //PC寄存器 SECPC
    
    output [31:0]   secure_start_addr,       //Security_Bridge用于加解密
    output [31:0]   secure_end_addr,         //Security_Bridge用于加解密
    output          access_forbidden,        //给axi_bridge输出错误响应       
    output          secure_nc_da_mode,       //给axi_bridge反映在ID  
    output          secure_nc_dmw_mode       //给axi_bridge反映在ID  
);
    // --------------------------
    // 1、异常原因编码定义 (参数化)
    // --------------------------
    localparam CAUSE_NONE               = 3'b000;
    localparam CAUSE_ACCESS_FORBIDDEN   = 3'b001; // 访问权限违规
    localparam CAUSE_INTEGRITY_ERR      = 3'b010; // 完整性检查错误
    localparam CAUSE_BOOT_FAIL          = 3'b100; // 安全启动失败
    
    // --------------------------
    // 2、安全区域逻辑 
    // --------------------------
    // -------- 安全区域地址扩展 --------
    assign secure_start_addr = 32'h1c00_0000 | (csr_securitycsr[7:0]  << 16);
    assign secure_end_addr   = 32'h1c00_0000 | (csr_securitycsr[15:8] << 16);
    // -------- 是否在安全区 --------
    wire in_secure_region;
    assign in_secure_region =
        (access_addr >= secure_start_addr) &&
        (access_addr <  secure_end_addr);
    // -------- 禁止访问 --------
    assign access_forbidden =
        access_valid &&
        in_secure_region &&
        (plv_out != csr_securitycsr[17:16]);
    // -------- 直接地址翻译非缓存 --------
    assign secure_nc_da_mode =
        access_valid &&
        in_secure_region &&
        da_out && !pg_out &&
        (datm_out == 2'b00);
    // -------- 映射地址翻译非缓存 --------
    wire dmw0_hit = (dmw0_out[31:29] == access_addr[31:29]);
    wire dmw1_hit = (dmw1_out[31:29] == access_addr[31:29]);
    assign secure_nc_dmw_mode =
        access_valid &&
        in_secure_region &&
        !da_out && pg_out &&
        (
            (dmw0_hit && dmw0_out[5:4] == 2'b00) ||
            (dmw1_hit && dmw1_out[5:4] == 2'b00)
        );
    // --------------------------
    // 3.、异常触发源脉冲检测 (防抖动)
    // --------------------------
    // 对输入信号打拍，检测上升沿 (假设输入是异步的)
    reg integrity_error_r1, integrity_error_r2;
    reg secure_boot_failure_r1, secure_boot_failure_r2;
    reg access_forbidden_r1, access_forbidden_r2;

    always @(posedge clk) begin
        if (reset) begin
            integrity_error_r1 <= 1'b0;
            integrity_error_r2 <= 1'b0;
            secure_boot_failure_r1 <= 1'b0;
            secure_boot_failure_r2 <= 1'b0;
            access_forbidden_r1 <= 1'b0;
            access_forbidden_r2 <= 1'b0;
        end else begin
            integrity_error_r1 <= integrity_error_from_checker;
            integrity_error_r2 <= integrity_error_r1;
            secure_boot_failure_r1 <= secure_boot_failure;
            secure_boot_failure_r2 <= secure_boot_failure_r1;
            access_forbidden_r1 <= access_forbidden;
            access_forbidden_r2 <= access_forbidden_r1;
        end
    end

    // 检测上升沿 (脉冲捕获)
    wire integrity_err_pulse  = integrity_error_r1 && !integrity_error_r2;
    wire boot_fail_pulse       = secure_boot_failure_r1 && !secure_boot_failure_r2;
    wire access_forbid_pulse   = access_forbidden_r1 && !access_forbidden_r2;

    // --------------------------
    // 4. 异常状态与原因锁存
    // --------------------------
    reg excp_secure_pending; // 异常挂起状态寄存器
    
  //========================================================
    // 5. 安全异常锁存
    //    - SECCAUSE：异常原因
    //    - SECPC   ：异常PC
    //========================================================
    always @(posedge clk) begin
        if (reset) begin
            excp_secure_pending <= 1'b0;
            excp_secure_cause   <= CAUSE_NONE;
            excp_secure_pc      <= 32'b0;
        end
        // 仅记录第一个异常
        else if (!excp_secure_pending) begin
            // Boot Fail最高优先级
            if (boot_fail_pulse) begin
                excp_secure_pending <= 1'b1;
                excp_secure_cause   <= CAUSE_BOOT_FAIL;
                excp_secure_pc      <= current_pc;
            end

            // Integrity次高
            else if (integrity_err_pulse) begin
                excp_secure_pending <= 1'b1;
                excp_secure_cause   <= CAUSE_INTEGRITY_ERR;
                excp_secure_pc      <= current_pc;
            end

            // Access最低
            else if (access_forbid_pulse) begin
                excp_secure_pending <= 1'b1;
                excp_secure_cause   <= CAUSE_ACCESS_FORBIDDEN;
                excp_secure_pc      <= current_pc;
            end
        end
    end    
    

    // --------------------------
    // 6. 输出驱动
    // --------------------------   
    assign excp_secure = excp_secure_pending;        
        

endmodule
