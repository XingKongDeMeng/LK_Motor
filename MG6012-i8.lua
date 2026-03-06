-------------------------------------------------- 
-- 瓴控电机 MG6012-i8 V3
-------------------------------------------------- 
-- 读取当前角度命令 
local READ_CMD = {0x3E, 0x94, 0x01, 0x00, 0xD3} 
-- 读取返回帧命令（固定） 
local READ_RESP_CMD = {0x3E, 0x94, 0x01, 0x04, 0xD7} 
-- 旋转命令帧头 
local ROTATE_CMD = {0x3E, 0xA6, 0x01, 0x08, 0xED} 

-------------------------------------------------- 
-- 全局变量
-------------------------------------------------- 
local Angle = -1 
local GEAR_RATIO = 8  -- 减速比
local ROTATION_SPEED = 3000  -- 旋转速度 (dps/LSB)，可修改此值调整速度

-- 按位与运算的替代实现（如果没有bit库）
local function bitand(a, b)
    local result = 0
    local bitval = 1
    while a > 0 and b > 0 do
        if a % 2 == 1 and b % 2 == 1 then
            result = result + bitval
        end
        bitval = bitval * 2
        a = math.floor(a / 2)
        b = math.floor(b / 2)
    end
    return result
end

-- 角度归一化到 0~359 
local function normalize_angle(angle) 
    angle = angle % 360 
    if angle < 0 then 
        angle = angle + 360 
    end 
    return angle 
end 

-------------------------------------------------- 
-- 校验和计算（帧数据累加后 & 0xFF） 
-------------------------------------------------- 
local function calc_checksum(data) 
    local sum = 0 
    for i = 1, #data do 
        sum = sum + data[i] 
    end 
    -- 使用 bitand 替代 & 运算符
    return bitand(sum, 0xFF)
end 

-------------------------------------------------- 
-- 解析读取到的当前角度 
-- frame_data = {b0, b1, b2, b3, checksum} 
-------------------------------------------------- 
local function parse_current_angle(frame_data) 
    local value = frame_data[1] + frame_data[2] * 256 + frame_data[3] * 65536
    -- 除以减速比得到实际角度
    local angle = value / 100 / GEAR_RATIO
    return angle 
end 

-------------------------------------------------- 
-- 速度值转换为4字节小端序
-- speed: 速度值 (dps/LSB)
-- 返回: {byte0, byte1, byte2, byte3} (小端序)
-------------------------------------------------- 
local function speed_to_bytes(speed)
    local value = math.floor(speed * 100)
    
    local byte0 = value % 256                          -- 最低字节
    local byte1 = math.floor(value / 256) % 256        -- 第2字节
    local byte2 = math.floor(value / 65536) % 256      -- 第3字节
    local byte3 = math.floor(value / 16777216) % 256   -- 最高字节
    
    return byte0, byte1, byte2, byte3
end

-------------------------------------------------- 
-- 发送读取当前角度命令 & 更新 current_angle 
-------------------------------------------------- 
function motor_read_current_angle() 
    -- 清空缓冲
    serial_port_recv(1, 20)

    -- 发送读取命令
    serial_port_send(1, READ_CMD)
    
    -- 等待并接收返回帧
    wait_ms(20)  -- 等待电机响应

    -- 接收返回帧
    local resp_frame = serial_port_recv(1, 10)
    
    -- 检查是否成功接收数据
    if not resp_frame or #resp_frame < 10 then
        info("Error: 未能接收到完整的返回帧")
        return nil
    end

    -- 打印接收到的原始数据用于调试
    local raw_data = {}
    for i = 1, #resp_frame do
        raw_data[#raw_data + 1] = string.format("%02X", resp_frame[i])
    end
    info("Recv: " .. table.concat(raw_data, " "))
    
    -- 验证帧命令部分校验和 (CMD[0]~CMD[3] 之和 == CMD[4])
    local cmd_data = {resp_frame[1], resp_frame[2], resp_frame[3], resp_frame[4]}

    if calc_checksum(cmd_data) ~= resp_frame[5] then
        info("Error: 帧命令校验和验证失败，丢弃数据")
        return nil
    end
    
    -- 帧数据部分：第6~10字节 
    local frame_data = {resp_frame[6], resp_frame[7], resp_frame[8], resp_frame[9]} 
    
    -- 验证帧数据部分校验和 (DATA[0]~DATA[3] 之和 == DATA[4])
    if calc_checksum(frame_data) ~= resp_frame[10] then
        info("Error: 帧数据校验和验证失败，丢弃数据")
        return nil
    end
    
    -- 解析角度 
    local current_angle = parse_current_angle(frame_data)
    info(string.format("Current angle = %.2f°", current_angle)) 
    
    return current_angle 
end 

-------------------------------------------------- 
-- 计算最短路径的方向和目标角度
-------------------------------------------------- 
local function calc_shortest_path(target, current)
    target = normalize_angle(target)
    current = normalize_angle(current)
    
    -- 计算顺时针和逆时针的角度差
    local cw_delta = (target - current) % 360  -- 顺时针
    local ccw_delta = (current - target) % 360  -- 逆时针
    
    local direction
    local delta
    if cw_delta <= ccw_delta then
        direction = 0x00  -- 顺时针更短
        delta = cw_delta
    else
        direction = 0x01  -- 逆时针更短
        delta = ccw_delta
    end
    
    return direction, target, delta
end

-------------------------------------------------- 
-- 构建绝对位置旋转帧（带方向和速度）
-------------------------------------------------- 
local function build_rotate_frame_absolute(direction, target_angle, speed)
    -- 乘以减速比，再乘以100转换为电机内部单位
    local value = math.floor(target_angle * 100 * GEAR_RATIO)
    
    -- 24位角度值分解为3个字节
    local angle_l = value % 256                           -- 低字节
    local angle_m = math.floor(value / 256) % 256         -- 中字节
    local angle_h = math.floor(value / 65536) % 256       -- 高字节
    
    -- 将速度转换为4字节小端序
    local speed_b0, speed_b1, speed_b2, speed_b3 = speed_to_bytes(speed)
    
    local frame_data = {
        direction,  -- 0 方向（0x00=顺时针, 0x01=逆时针）
        angle_l,    -- 1 目标角度低字节
        angle_m,    -- 2 目标角度中字节
        angle_h,    -- 3 目标角度高字节
        speed_b0,   -- 4 速度最低字节 (小端序)
        speed_b1,   -- 5 速度第2字节
        speed_b2,   -- 6 速度第3字节
        speed_b3    -- 7 速度最高字节
    }
    
    -- 计算校验和（0~7累加后 & 0xFF）
    local checksum = calc_checksum(frame_data)
    frame_data[9] = checksum
    
    return frame_data
end

-------------------------------------------------- 
-- info 打印完整发送帧 
-------------------------------------------------- 
local function print_frame(cmd, data) 
    local out = {} 
    for _, v in ipairs(cmd) do 
        out[#out + 1] = string.format("%02X", v) 
    end 
    for _, v in ipairs(data) do 
        out[#out + 1] = string.format("%02X", v) 
    end 
    info("Send: " .. table.concat(out, " ")) 
end 

-------------------------------------------------- 
-- 对外接口:旋转到目标角度（最短路径，使用传入的当前角度） 
-------------------------------------------------- 
function motor_rotate_to(target_angle, current_angle) 
    if current_angle == nil then
        info("Error: 当前角度无效，放弃旋转")
        return
    end
    
    target_angle = normalize_angle(target_angle) 
    
    -- 1. 计算最短路径方向
    local direction, abs_target, delta = calc_shortest_path(target_angle, current_angle)
    
    -- 2. 生成并发送旋转指令（绝对位置+方向+速度）
    local frame_data = build_rotate_frame_absolute(direction, abs_target, ROTATION_SPEED)
    print_frame(ROTATE_CMD, frame_data)
    
    -- 3. 发送命令
    local full_cmd = {}
    for _, v in ipairs(ROTATE_CMD) do
        full_cmd[#full_cmd + 1] = v
    end
    for _, v in ipairs(frame_data) do
        full_cmd[#full_cmd + 1] = v
    end
    serial_port_send(1, full_cmd)
end 

-------------------------------------------------- 
-- 主程序
-------------------------------------------------- 
if get_system_state('isServoOn') == true then
    if serial_port_open(1, 'flexiv_wib', 115200, 0, 8, 1) then
        
        -- 持续读取直到成功，才进入主循环
        local current_angle = nil
        while current_angle == nil do
            current_angle = motor_read_current_angle()
            if current_angle == nil then
                info("读取角度失败，500ms 后重试...")
                wait_ms(500)
            end
        end

         -- 读取成功，进入主循环
        while get_system_state('isServoOn') do
            local target = -get_global_var('Sucker_angle')
            if Angle ~= target then
                motor_rotate_to(target, current_angle)
                current_angle = normalize_angle(target)
                Angle = target
            end
            wait_ms(50)  
        end 
    end
end
