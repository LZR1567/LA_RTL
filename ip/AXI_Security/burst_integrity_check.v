module axi_integrity_checker #(
    parameter CACHE_LINES = 1024,      // 缓存深度
    parameter INDEX_BITS = 10          // 对应 1024
)(
    input                   clk,
    input                   resetn,   
    input                   w_start_en,     
    input       [31:0]      w_start_addr,   
    input       [7:0]       w_len,          
    input       [2:0]       w_size,         
    input       [1:0]       w_burst,        
    input                   w_fire,         
    input       [31:0]      w_data,         
    
    input                   r_start_en,     
    input       [31:0]      r_start_addr,   
    input       [7:0]       r_len,          
    input       [2:0]       r_size,         
    input       [1:0]       r_burst,        
    input                   r_fire,         
    input       [31:0]      r_data,         

    output  reg             integrity_error 
);

// 片内缓存结构
reg [31:0] cache_addr  [0:CACHE_LINES-1]; // 记录保存的完整地址
reg [15:0] cache_tag   [0:CACHE_LINES-1]; // 记录 Hash
reg        cache_valid [0:CACHE_LINES-1]; // 有效位

// ------------------------ 轻量级单周期 ARX Hash 函数 -------------------------
// 使用 Add-Rotate-XOR (ARX) 结构，纯组合逻辑，延迟极低，面积极小。
// 能够在 1 个时钟周期内充分混合地址和数据，产生强雪崩效应的 16-bit 标签。
function [15:0] arx_hash(input [31:0] addr, input [31:0] data);
    reg [15:0] v0, v1;
    begin
        // 初始混合：拆分 32 位数据并与地址异或
        v0 = data[15:0] ^ addr[15:0];
        v1 = data[31:16] ^ addr[31:16];
        
        // 第 1 轮 ARX 混淆
        v0 = v0 + v1;
        v1 = {v1[10:0], v1[15:11]} ^ v0; // 循环左移 5 位
        
        // 第 2 轮 ARX 混淆
        v0 = {v0[7:0], v0[15:8]} + v1;   // 循环左移 8 位
        v1 = {v1[13:0], v1[15:14]} ^ v0; // 循环左移 2 位
        
        arx_hash = v0 ^ v1;
    end
endfunction

reg [31:0] w_addr_beat;
reg [2:0]  w_size_reg;
reg [1:0]  w_burst_reg;
reg [31:0] r_addr_beat;
reg [2:0]  r_size_reg;
reg [1:0]  r_burst_reg;

//不再截取固定位，而是用地址的哈希折叠来生成均匀的缓存索引
wire [INDEX_BITS-1:0] w_idx = (w_addr_beat[31:16] ^ w_addr_beat[15:0]) % CACHE_LINES;
wire [INDEX_BITS-1:0] r_idx = (r_addr_beat[31:16] ^ r_addr_beat[15:0]) % CACHE_LINES;

wire [15:0] current_w_hash = arx_hash(w_addr_beat, w_data);
wire [15:0] current_r_hash = arx_hash(r_addr_beat, r_data);

// ------------------------ 主逻辑：时序与完整性检查 -------------------------
integer i;
always @(posedge clk or negedge resetn) begin
    if (!resetn) begin
        integrity_error <= 1'b0;
        w_addr_beat    <= 32'd0;
        w_size_reg     <= 3'd0;
        w_burst_reg    <= 2'd0;
        r_addr_beat    <= 32'd0;
        r_size_reg     <= 3'd0;
        r_burst_reg    <= 2'd0;        
    end 
    else begin
        integrity_error <= 1'b0; // 默认拉低
        
        // ------------------ 写通道逻辑 ------------------
        if (w_start_en) begin
            w_addr_beat <= w_start_addr;
            w_size_reg  <= w_size;
            w_burst_reg <= w_burst;
        end
        else if (w_fire) begin
            // 写入 Cache：保存地址、保存 Tag、置有效位
            cache_addr[w_idx]  <= w_addr_beat;
            cache_tag[w_idx]   <= current_w_hash;
            cache_valid[w_idx] <= 1'b1;
            
            // 计算下一拍的写地址
            case (w_burst_reg)
                2'b00: w_addr_beat <= w_addr_beat; // FIXED
                2'b01: w_addr_beat <= w_addr_beat + (1 << w_size_reg); // INCR
                2'b10: w_addr_beat <= w_addr_beat + (1 << w_size_reg); // WRAP
                default: w_addr_beat <= w_addr_beat + (1 << w_size_reg);
            endcase
        end

        // ------------------ 读通道逻辑 ------------------
        if (r_start_en) begin
            r_addr_beat <= r_start_addr;
            r_size_reg  <= r_size;
            r_burst_reg <= r_burst;
        end
        else if (r_fire) begin            
            // 【核心防碰撞检查】：只有地址完全匹配，且 Valid 为 1，才进行严苛的 Tag 对比
            if (cache_valid[r_idx] && (cache_addr[r_idx] == r_addr_beat)) begin
                if (current_r_hash != cache_tag[r_idx]) begin
                    integrity_error <= 1'b1; // 抓到篡改/重放！
                end
            end
            
            // 计算下一拍的读地址
            case (r_burst_reg)
                2'b00: r_addr_beat <= r_addr_beat; // FIXED
                2'b01: r_addr_beat <= r_addr_beat + (1 << r_size_reg); // INCR
                2'b10: r_addr_beat <= r_addr_beat + (1 << r_size_reg); // WRAP
                default: r_addr_beat <= r_addr_beat + (1 << r_size_reg);
            endcase
        end
    end
end

endmodule