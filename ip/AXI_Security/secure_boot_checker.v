module secure_boot_verifier
#(parameter SIMULATION=1'b0) 
(
    // 系统信号
    input  wire        clk,
    input  wire        resetn,
    // AXI 读通道信号
    input  wire        r_start_en,      // 启动区读事务开始信号
    input  wire [31:0] r_start_addr,    // 启动区读事务的起始地址
    input  wire [7:0]  r_len,           // 突发长度
    input  wire [2:0]  r_size,          // 突发大小
    input  wire [1:0]  r_burst,         // 突发类型 (仅支持 INCR)
    input  wire        r_fire,          // 读数据传输有效信号 (rvalid && rready)
    input  wire [31:0] r_data,          // 读数据
    // 验证结果输出
    output wire        secure_boot_success,
    output wire        secure_boot_failure
);
 
//============================================================================
// 参数定义
//============================================================================
localparam [31:0] BOOT_START_ADDR        = (SIMULATION == 1'b1) ? 32'h1c000000 : 32'h1c000000;
localparam [31:0] BOOT_END_ADDR          = (SIMULATION == 1'b1) ? 32'h1c0001c4 : 32'h1c00013c;
localparam        BOOT_CODE_WORD_COUNT   = (BOOT_END_ADDR - BOOT_START_ADDR) / 4 + 1;
localparam [31:0] EXPECTED_BOOT_CHECKSUM = (SIMULATION == 1'b1) ? 32'hacdb41a9 : 32'h22f7b8d3;  //PYTHON
localparam [31:0] CRC32_POLY = 32'hEDB88320;

//============================================================================
// 状态机定义
//============================================================================
localparam SBV_IDLE           = 2'd0; // 空闲状态，等待启动代码读取
localparam SBV_CHECKSUM_CALC  = 2'd1; // 正在计算校验和
localparam SBV_VERIFY_SUCCESS = 2'd2; // 验证成功
localparam SBV_VERIFY_FAILURE = 2'd3; // 验证失败
reg [1:0] sbv_state;

//============================================================================
// CRC32 计算函数
//============================================================================

// 单字节CRC计算函数 (保持不变)
function automatic [31:0] crc32_byte(input [31:0] crc, input [7:0] data); 
    integer i;
    reg [31:0] temp_crc; 
    begin          
        temp_crc = crc ^ {24'b0, data};
        for (i = 0; i < 8; i = i + 1) begin
            if (temp_crc[0]) begin
                temp_crc = (temp_crc >> 1) ^ CRC32_POLY;
            end else begin
                temp_crc = temp_crc >> 1;
            end
        end
        crc32_byte = temp_crc;
    end
endfunction

// **新增**: 单周期32位字CRC计算函数
// 它通过串联调用4次单字节函数来实现并行计算
function automatic [31:0] crc32_word(input [31:0] crc, input [31:0] data);
    reg [31:0] temp_crc;
    begin
        // 注意字节顺序，通常CRC计算遵循小端字节序 (Little-Endian)
        temp_crc = crc32_byte(crc,      data[7:0]);   // Byte 0
        temp_crc = crc32_byte(temp_crc, data[15:8]);  // Byte 1
        temp_crc = crc32_byte(temp_crc, data[23:16]); // Byte 2
        temp_crc = crc32_byte(temp_crc, data[31:24]); // Byte 3
        crc32_word = temp_crc;
    end
endfunction

//============================================================================
// 内部寄存器和逻辑
//============================================================================
reg [31:0] boot_checksum;         // 存储实时计算的CRC32值
reg [31:0] words_processed_count; // 已处理的唯一数据字计数
reg [31:0] current_burst_addr;    // 当前突发传输的地址
reg [7:0]  current_burst_len;     // 当前突发传输的剩余长度
reg [BOOT_CODE_WORD_COUNT-1:0] address_tracker;

//============================================================================
// 状态机和数据处理逻辑
//============================================================================
integer word_index;
always @(posedge clk or negedge resetn) begin
    if (!resetn) begin
        sbv_state             <= SBV_IDLE;
        boot_checksum         <= 32'hFFFFFFFF; // CRC32 初始值
        address_tracker       <= 0;
        words_processed_count <= 0;
        current_burst_addr    <= 32'd0;
        current_burst_len     <= 8'd0;
    end else begin
        case (sbv_state)
            SBV_IDLE: begin
                if (r_start_en) begin
                    sbv_state          <= SBV_CHECKSUM_CALC;
                    current_burst_addr <= r_start_addr;
                    current_burst_len  <= r_len;
                end
            end

            SBV_CHECKSUM_CALC: begin
                // 当一个新的读事务开始时，更新地址和长度
                if (r_start_en) begin
                    current_burst_addr <= r_start_addr;
                    current_burst_len  <= r_len;
                end

                // **核心修改**: 在每个r_fire有效的周期，计算一个完整的32位字
                if (r_fire) begin
                    // 确保当前地址在启动代码范围内
                    if (current_burst_addr >= BOOT_START_ADDR && current_burst_addr <= BOOT_END_ADDR) begin
                        word_index = (current_burst_addr - BOOT_START_ADDR) / 4;
                        // 检查该地址的数据是否已被计算过
                        if (word_index < BOOT_CODE_WORD_COUNT && !address_tracker[word_index]) begin
                            // 使用新的单周期函数进行计算
                            boot_checksum         <= crc32_word(boot_checksum, r_data);
                            address_tracker[word_index] <= 1'b1;
                            words_processed_count <= words_processed_count + 1;
                        end
                    end

                    // 更新下一次突发传输的地址
                    if (current_burst_len > 0) begin
                        current_burst_addr <= current_burst_addr + 4; // 假设为32位数据宽度
                        current_burst_len  <= current_burst_len - 1;
                    end
                end

                if (words_processed_count == BOOT_CODE_WORD_COUNT) begin
                    if ((boot_checksum ^ 32'hFFFFFFFF) == EXPECTED_BOOT_CHECKSUM) begin
                        sbv_state <= SBV_VERIFY_SUCCESS;
                    end else begin
                        sbv_state <= SBV_VERIFY_FAILURE;
                    end
                end  
            end            

            SBV_VERIFY_SUCCESS: begin
              
            end

            SBV_VERIFY_FAILURE: begin
             
            end
        endcase
    end
end

//============================================================================
// 输出信号赋值
//============================================================================
assign secure_boot_success = (sbv_state == SBV_VERIFY_SUCCESS);
assign secure_boot_failure = (sbv_state == SBV_VERIFY_FAILURE);

endmodule