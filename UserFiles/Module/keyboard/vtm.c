//
// Created by supernova on 25-11-27.
// VTM键盘/鼠标输入模块 - 处理虚拟遥控模块的报文解码、按键检测和鼠标滤波
//

#include "vtm.h"
#include "bsp_log.h"
#include "string.h"

/** @defgroup VTM_Filters 鼠标值滤波缓冲区
 *  @brief 存储最近8次鼠标采样值，用于均值/去抖滤波
 *  @{
 */
int16_t value_x[8] ={0};  ///< X轴鼠标值历史缓冲
int16_t value_y[8] ={0};  ///< Y轴鼠标值历史缓冲
int16_t value_z[8] ={0};  ///< Z轴鼠标值历史缓冲
/** @} */

/* 前向声明 */
static void Vtm_Decode(UartInstance_s *uart_instance);
static bool Detect_key(key *Key, uint16_t key_value);
static void Clear_KeyBoard(keyboard_control_instance *keyboard);
static int16_t filter_mouse_value(int16_t mouse_value , int16_t *value);

/**
 * @brief 键盘控制状态更新函数
 * @details
 *   - 检测串口接收计数是否更新（判断连接状态）
 *   - 若无数据更新超过300次，清除键盘状态并输出错误日志
 *   - 逐一检测各个键盘按键和鼠标按钮状态
 *   - 对鼠标XYZ轴进行均值滤波处理
 *
 * @param Vtm VTM实例指针
 * @note 该函数在 Vtm_Decode() 中被调用
 */
static void Keyboard_Control_Update(VtmInstance_s *Vtm)
{
    // 指针有效性检查
    if (Vtm == NULL || Vtm->keyboard_instance== NULL)
    {
        return;
    }

    // 检测键盘与上位机通信是否正常
    if (Vtm->keyboard_instance->vtm_last_cnt == Vtm->uart_instance->rx_cnt)
    {
        // 串口无新数据到达，错误计数递增
        Vtm->keyboard_instance->vtm_error_cnt++;
        if (Vtm->keyboard_instance->vtm_error_cnt >= 300)
        {
            // 超过300次无数据则判定连接丢失，清除所有按键状态
            Log_Error("keyboard connection lost !");
            Clear_KeyBoard(Vtm->keyboard_instance);
            Vtm->keyboard_instance->vtm_error_cnt = 0;
        }
        return;
    }

    // 有新数据到达，重置错误计数
    Vtm->keyboard_instance->vtm_error_cnt = 0;
    Vtm->keyboard_instance->vtm_last_cnt = Vtm->uart_instance->rx_cnt;

    // 逐一检测有名键状态并存储到键盘实例
    Vtm->keyboard_instance->keys_state.W.state = Detect_key(&Vtm->keyboard_instance->keys_state.W, Vtm->Keyboard.w);
    Vtm->keyboard_instance->keys_state.A.state = Detect_key(&Vtm->keyboard_instance->keys_state.A, Vtm->Keyboard.a);
    Vtm->keyboard_instance->keys_state.S.state = Detect_key(&Vtm->keyboard_instance->keys_state.S, Vtm->Keyboard.s);
    Vtm->keyboard_instance->keys_state.D.state = Detect_key(&Vtm->keyboard_instance->keys_state.D, Vtm->Keyboard.d);
    Vtm->keyboard_instance->keys_state.SHIFT.state = Detect_key(&Vtm->keyboard_instance->keys_state.SHIFT, Vtm->Keyboard.shift);
    Vtm->keyboard_instance->keys_state.CTRL.state = Detect_key(&Vtm->keyboard_instance->keys_state.CTRL, Vtm->Keyboard.ctrl);
    Vtm->keyboard_instance->keys_state.Q.state = Detect_key(&Vtm->keyboard_instance->keys_state.Q, Vtm->Keyboard.q);
    Vtm->keyboard_instance->keys_state.E.state = Detect_key(&Vtm->keyboard_instance->keys_state.E, Vtm->Keyboard.e);
    Vtm->keyboard_instance->keys_state.R.state = Detect_key(&Vtm->keyboard_instance->keys_state.R, Vtm->Keyboard.r);
    Vtm->keyboard_instance->keys_state.F.state = Detect_key(&Vtm->keyboard_instance->keys_state.F, Vtm->Keyboard.f);
    Vtm->keyboard_instance->keys_state.G.state = Detect_key(&Vtm->keyboard_instance->keys_state.G, Vtm->Keyboard.g);
    Vtm->keyboard_instance->keys_state.Z.state = Detect_key(&Vtm->keyboard_instance->keys_state.Z, Vtm->Keyboard.z);
    Vtm->keyboard_instance->keys_state.X.state = Detect_key(&Vtm->keyboard_instance->keys_state.X, Vtm->Keyboard.x);
    Vtm->keyboard_instance->keys_state.C.state = Detect_key(&Vtm->keyboard_instance->keys_state.C, Vtm->Keyboard.c);
    Vtm->keyboard_instance->keys_state.V.state = Detect_key(&Vtm->keyboard_instance->keys_state.V, Vtm->Keyboard.v);
    Vtm->keyboard_instance->keys_state.B.state = Detect_key(&Vtm->keyboard_instance->keys_state.B, Vtm->Keyboard.b);

    // 检测鼠标按钮状态
    Vtm->keyboard_instance->keys_state.LEFT_MOUSE.state = Detect_key(&Vtm->keyboard_instance->keys_state.LEFT_MOUSE, Vtm->Mouse.left_button);
    Vtm->keyboard_instance->keys_state.RIGHT_MOUSE.state = Detect_key(&Vtm->keyboard_instance->keys_state.RIGHT_MOUSE, Vtm->Mouse.right_button);
    Vtm->keyboard_instance->keys_state.MIDDLE_MOUSE.state = Detect_key(&Vtm->keyboard_instance->keys_state.MIDDLE_MOUSE, Vtm->Mouse.middle_button);

    // 对鼠标三轴值进行滤波处理（均值滤波+去抖）
    Vtm->keyboard_instance->keys_state.mouse_x = filter_mouse_value(Vtm->Mouse.x,value_x);
    Vtm->keyboard_instance->keys_state.mouse_y = filter_mouse_value(Vtm->Mouse.y,value_y);
}

/**
 * @brief 按键状态检测函数
 * @details 支持三种按键工作模式：
 *   - continuous: 连续模式 - 按住时一直有效，松开有2帧的滞后时间
 *   - single: 单次模式 - 短按(2~300帧)时输出反转脉冲，长按(>300帧)无效
 *   - click: 点击模式 - 按下2~300帧时输出单次脉冲，其他情况无效
 *
 * @param Key 按键结构体指针，包含模式、计数和状态等信息
 * @param key_value 按键原始值（来自VTM协议解码的按键位）
 * @return bool 该帧该按键的输出状态
 *
 * @note 每种模式都有防抖和去抖机制，cnt用于计量按下时长
 */
static bool Detect_key(key *Key, uint16_t key_value)
{
    if (key_value)  // 按键按下
    {
        Key->cnt_lost = 0;  // 清空松开计数
        switch (Key->mode)
        {
        case continuous :
            // 连续模式：按住持续输出有效
            Key->cnt++;
            return true;
        case single :
            // 单次模式：计算按下时长
            Key->cnt++;
            return Key->state;
        case click  :
            // 点击模式：计算按下时长
            Key->cnt++;
            return false;
        default:
            return Key->state;
        }
    }
    else  // 按键松开
    {
        switch (Key->mode)
        {
        case continuous :
            // 连续模式：松开后有2帧的滞后时间
            if (Key->cnt_lost < 2)
            {
                Key->cnt_lost++;
                return true;  // 仍然输出有效
            }
            Key->cnt = 0;
            return false;
        case single :
            // 单次模式：松开后去抖处理
            if (Key->cnt_lost < 2)
            {
                Key->cnt_lost++;
                return Key->state;
            }
            // 按下时长在2~300帧范围内时输出反转脉冲（按下->松开时翻转状态）
            if (Key->cnt >= 2 && Key->cnt < 300)
            {
                Key->cnt = 0;
                return (!Key->state);  // 输出状态反转
            }
            else
            {
                // 超出时间范围或短于2帧的抖动，忽略
                Key->cnt = 0;
                return Key->state;
            }
        case click  :
            // 点击模式：松开后去抖处理
            if (Key->cnt_lost < 2)
            {
                Key->cnt_lost++;
                return Key->state;
            }
            Key->cnt_lost = 0;
            // 按下时长在2~300帧时输出单次脉冲
            if (Key->cnt > 2 && Key->cnt <300){
                Key->cnt = 0;
                return true;  // 输出单次有效
            }else{
                Key->cnt  = 0;
                return false;  // 其他情况无效
            }
        default:
            return Key->state;
        }
    }
}
/**
 * @brief 清除键盘状态函数
 * @details 当键盘连接异常或超时时，将所有按键和鼠标状态重置为默认值：
 *   - 所有按键状态置为false
 *   - 所有按键计数器清零
 *   - 鼠标XYZ轴值清零
 *
 * @param keyboard_instance 键盘实例指针
 * @note 该函数在连接超时时被调用
 */
static void Clear_KeyBoard(keyboard_control_instance *keyboard_instance)
{
    if (keyboard_instance == NULL)
    {
        return;
    }

    // 清除所有按键状态为 false
    keyboard_instance->keys_state.W.state = false;
    keyboard_instance->keys_state.A.state = false;
    keyboard_instance->keys_state.S.state = false;
    keyboard_instance->keys_state.D.state = false;
    keyboard_instance->keys_state.SHIFT.state = false;
    keyboard_instance->keys_state.CTRL.state = false;
    keyboard_instance->keys_state.Q.state = false;
    keyboard_instance->keys_state.E.state = false;
    keyboard_instance->keys_state.R.state = false;
    keyboard_instance->keys_state.F.state = false;
    keyboard_instance->keys_state.G.state = false;
    keyboard_instance->keys_state.Z.state = false;
    keyboard_instance->keys_state.X.state = false;
    keyboard_instance->keys_state.C.state = false;
    keyboard_instance->keys_state.CTRL.state = false;
    keyboard_instance->keys_state.SHIFT.state = false;
    keyboard_instance->keys_state.V.state = false;
    keyboard_instance->keys_state.B.state = false;
    keyboard_instance->keys_state.LEFT_MOUSE.state = false;
    keyboard_instance->keys_state.RIGHT_MOUSE.state = false;
    keyboard_instance->keys_state.MIDDLE_MOUSE.state = false;

    // 清除鼠标值
    keyboard_instance->keys_state.mouse_x = 0;
    keyboard_instance->keys_state.mouse_y = 0;
    keyboard_instance->keys_state.mouse_z = 0;

    // 清除所有按键计数器，用于状态机恢复
    keyboard_instance->keys_state.W.cnt = 0;
    keyboard_instance->keys_state.A.cnt = 0;
    keyboard_instance->keys_state.S.cnt = 0;
    keyboard_instance->keys_state.D.cnt = 0;
    keyboard_instance->keys_state.SHIFT.cnt = 0;
    keyboard_instance->keys_state.CTRL.cnt = 0;
    keyboard_instance->keys_state.Q.cnt = 0;
    keyboard_instance->keys_state.E.cnt = 0;
    keyboard_instance->keys_state.R.cnt = 0;
    keyboard_instance->keys_state.F.cnt = 0;
    keyboard_instance->keys_state.G.cnt = 0;
    keyboard_instance->keys_state.Z.cnt = 0;
    keyboard_instance->keys_state.X.cnt = 0;
    keyboard_instance->keys_state.C.cnt = 0;
    keyboard_instance->keys_state.V.cnt = 0;
    keyboard_instance->keys_state.B.cnt = 0;
    keyboard_instance->keys_state.LEFT_MOUSE.cnt = 0;
    keyboard_instance->keys_state.RIGHT_MOUSE.cnt = 0;
    keyboard_instance->keys_state.MIDDLE_MOUSE.cnt = 0;
}
/**
 * @brief 鼠标值滤波函数
 * @details 采用8帧均值滤波 + 去抖策略：
 *   1. 保持8个历史采样值的滑动窗口
 *   2. 对识别到的噪声值（0 或 255）进行判决：
 *      - 若该值在8帧中出现≥4次，认为是有效信号
 *      - 否则返回最近一个非噪声历史值
 *   3. 正常值直接返回
 *
 * @param mouse_value 当前帧鼠标采样值
 * @param value 8元素历史缓冲区指针 [0]=最新 [7]=最旧
 * @return int16_t 滤波后的鼠标值
 *
 * @note 该函数需要外部维护 value 数组生命周期
 */
static int16_t filter_mouse_value(int16_t mouse_value,int16_t *value)
{
    if (value == NULL)
    {
        return mouse_value;  // 缓冲区无效则直接返回
    }

    // 滑动所有采样值：[0]->[1], [1]->[2], ..., [6]->[7]
    // shift previous samples right: value[0] -> value[1], ..., value[6] -> value[7]
    for (int i = 6; i >= 0; --i)
    {
        value[i + 1] = value[i];
    }

    // 存储最新采样到value[0]
    // store newest sample at value[0]
    value[0] = mouse_value;

    // 检测是否为噪声值（0 或 255）
    // if the sample is a sentinel (possible dropouts/noise), check history
    if (mouse_value == 255 || mouse_value == 0)
    {
        // 统计该值在最近8帧中出现的次数
        uint8_t cnt = 0;
        for (uint8_t i = 0; i < 8; i++)
        {
            if (value[i] == mouse_value)
            {
                cnt++;
            }
        }
        if (cnt >= 4)
        {
            // 该值出现≥4次，认为是有效信号而非噪声
            // this sentinel appears often enough, accept it
            return mouse_value;
        }
        else
        {
            // 噪声：返回最近一个非噪声历史值，找不到则返回value[1]
            // prefer the most recent non-sentinel sample, fall back to value[1]
            for (uint8_t i = 1; i < 8; i++)
            {
                if (value[i] != 255 && value[i] != 0)
                {
                    return value[i];
                }
            }
            return value[1];  // 备选方案
        }
    }
    // 正常情况：返回最新采样值
    // normal case: return the newest sample
    return mouse_value;
}

/**
 * @brief VTM实例注册函数
 * @details
 *   1. 为VTM实例分配内存并初始化
 *   2. 配置UART为DMA接收模式，接收VTM_FRAME_SIZE大小数据帧
 *   3. 设置UART接收完成回调为 Vtm_Decode
 *   4. 为各个按键设置工作模式（continuous/single/click）
 *
 * @param config VTM初始化参数，包含UART句柄和各按键工作模式
 * @return VtmInstance_s* VTM实例指针，分配失败则返回NULL
 *
 * @note 内存使用 user_malloc 分配，需配合 user_free 释放
 */
VtmInstance_s *Vtm_Register(VtmConfig config) {
    // 为VTM实例分配内存
    VtmInstance_s *vtm_instance = (VtmInstance_s *)user_malloc(sizeof(VtmInstance_s));
    if (vtm_instance == NULL) {
        return NULL; // 内存分配失败
    }
    memset(vtm_instance, 0, sizeof(VtmInstance_s)); // 清空内存

    // 配置UART接收参数
    UartInitConfig_s uart_config;
    uart_config.uart_handle = config.husart;
    uart_config.mode = UART_DMA_MODE;  // 使用DMA模式
    uart_config.rx_len = VTM_FRAME_SIZE;  // 期望接收一帧数据
    uart_config.uart_module_callback = Vtm_Decode;  // 设置接收完成回调
    uart_config.id = vtm_instance;  // 将VTM实例作为回调参数

    // 注册UART实例
    vtm_instance->uart_instance = Uart_Register(&uart_config);
    vtm_instance->keyboard_instance = user_malloc(sizeof(keyboard_control_instance)); // 分配键盘实例内存
    memset(vtm_instance->keyboard_instance, 0, sizeof(keyboard_control_instance)); // 清空键盘实例内存
    if (vtm_instance->uart_instance == NULL) {
        user_free(vtm_instance);
        return NULL;  // UART注册失败，清理资源
    }

    // 为各个按键设置工作模式
    vtm_instance->keyboard_instance->keys_state.W.mode = config.W;
    vtm_instance->keyboard_instance->keys_state.A.mode = config.A;
    vtm_instance->keyboard_instance->keys_state.S.mode = config.S;
    vtm_instance->keyboard_instance->keys_state.D.mode = config.D;
    vtm_instance->keyboard_instance->keys_state.SHIFT.mode = config.SHIFT;
    vtm_instance->keyboard_instance->keys_state.CTRL.mode = config.CTRL;
    vtm_instance->keyboard_instance->keys_state.Q.mode = config.Q;
    vtm_instance->keyboard_instance->keys_state.E.mode = config.E;
    vtm_instance->keyboard_instance->keys_state.R.mode = config.R;
    vtm_instance->keyboard_instance->keys_state.F.mode = config.F;
    vtm_instance->keyboard_instance->keys_state.G.mode = config.G;
    vtm_instance->keyboard_instance->keys_state.Z.mode = config.Z;
    vtm_instance->keyboard_instance->keys_state.X.mode = config.X;
    vtm_instance->keyboard_instance->keys_state.C.mode = config.C;
    vtm_instance->keyboard_instance->keys_state.V.mode = config.V;
    vtm_instance->keyboard_instance->keys_state.B.mode = config.B;
    vtm_instance->keyboard_instance->keys_state.LEFT_MOUSE.mode = config.LEFT_MOUSE;
    vtm_instance->keyboard_instance->keys_state.RIGHT_MOUSE.mode = config.RIGHT_MOUSE;
    vtm_instance->keyboard_instance->keys_state.MIDDLE_MOUSE.mode = config.MIDDLE_MOUSE;

    return vtm_instance;
}

/**
 * @brief VTM协议解码函数
 * @details 这是UART DMA接收完成的中断回调函数，功能包括：
 *   1. CRC16校验：验证接收数据的完整性
 *   2. 报文头识别：检查是否为合法VTM数据包
 *   3. 位字段解析：从字节数组中按位提取各个控制数据（遥杆/按键/鼠标等）
 *   4. 按键控制更新：将解析的原始数据转换为按键状态机输出
 *
 * VTM数据帧格式（21字节)：
 *   [0-1]:   报文头(0x55AA)
 *   [2-7]:   摇杆通道数据(CH0~CH3, 11bit/个) + 按键开关
 *   [8-9]:   轮盘和触发开关
 *   [10-15]: 鼠标XYZ坐标(16bit/轴)
 *   [16]:    鼠标按钮(LMB/RMB等)
 *   [17-18]: 键盘数据(16个按键)
 *   [19-20]: CRC16校验值
 *
 * @param uart_instance UART实例指针，包含DMA接收缓冲区
 * @note 该函数被注册为UART DMA接收完成回调
 */
static void Vtm_Decode(UartInstance_s *uart_instance) {
    uint8_t data[VTM_FRAME_SIZE];
    VtmInstance_s *Vtm_instance = (VtmInstance_s *)uart_instance->id; // 获取VTM实例指针
    memcpy(data, uart_instance->rx_buff, VTM_FRAME_SIZE);  // 复制一份接收数据

    // CRC16校验：计算前19字节的校验码
    uint16_t temp_crc =CRC16_Calculate(data,VTM_FRAME_SIZE-2);

    // 提取报文头和CRC值
    Vtm_instance->header = (data[0] << 8| (data[1] ));  // 报文头应为0x55AA
    Vtm_instance->crc = (data[19]  | (data[20] << 8 ));  // 接收到的CRC值

    // 提取暂停按钮状态(data[7]的bit6)
    Vtm_instance->Handle.pause_button = (data[7] >> 6) & 0x0001;

    Vtm_instance->crc_state = true;

    // CRC校验和报文头检查
    if (Vtm_instance->header != VTM_HEADER_SOF  ) {
        if (temp_crc != Vtm_instance->crc){
            // 校验失败：输出错误日志，重启DMA接收
            Log_Error("English : Vtm occurred Packet Loss.\n Chinese : TuChuan DiuBao Le.");
            Vtm_instance->crc_state = false;
            HAL_UART_DMAStop(uart_instance->uart_handle);
            memset(uart_instance->rx_buff, 0, uart_instance->rx_len);
            HAL_UART_Receive_DMA(uart_instance->uart_handle, uart_instance->rx_buff, uart_instance->rx_len);
            return;
        }
    }

    // ===== 遥杆通道解析(11bit无符号，中心1024) =====
    // CH0: data[2:3] bit0-10
    Vtm_instance->Handle.channel_0 = ((int16_t)data[2] | ((int16_t)data[3] << 8) & 0x07FF) - 1024;
    // CH1: data[3:4] bit3-13
    Vtm_instance->Handle.channel_1 = (((int16_t)data[3] >> 3) | ((int16_t)data[4] << 5) & 0x07FF) - 1024;
    // CH2: data[4:6] bit6-16
    Vtm_instance->Handle.channel_2 = (((int16_t)data[4] >> 6) | ((int16_t)data[5] << 2) | ((int16_t)data[6] << 10) & 0x07FF) - 1024;
    // CH3: data[6:7] bit1-11
    Vtm_instance->Handle.channel_3 = (((int16_t)data[6] >> 1) | ((int16_t)data[7] << 7) & 0x07FF) - 1024;

    // ===== 开关和按钮解析 =====
    Vtm_instance->Handle.switch_1 = ((data[7] >> 4) & 0x0003);  // data[7] bit4:5
    Vtm_instance->Handle.self_left_button = (data[7] >> 7) & 0x0001;  // data[7] bit7
    Vtm_instance->Handle.self_right_button = data[8] & 0x0001;  // data[8] bit0
    Vtm_instance->Handle.wheel = ((((int16_t)data[8] >> 1) | ((int16_t)data[9] << 7)) & 0x07FF) - 1024;  // 轮盘
    Vtm_instance->Handle.trigger = (data[9] >> 4) & 0x0001;  // 触发

    // ===== 鼠标数据解析(X/Y/Z为16bit有符号整数) =====
    Vtm_instance->Mouse.x = ((int16_t)data[10]) | ((int16_t)data[11] << 8);
    Vtm_instance->Mouse.y = ((int16_t)data[12]) | ((int16_t)data[13] << 8);
    Vtm_instance->Mouse.z = ((int16_t)data[14]) | ((int16_t)data[15] << 8);

    // ===== 鼠标按钮解析 =====
    Vtm_instance->Mouse.left_button = data[16] & 0x0003;  // data[16] bit0:1
    Vtm_instance->Mouse.right_button = (data[16] >> 2) & 0x0003;  // data[16] bit2:3
    Vtm_instance->Mouse.middle_button = (data[16] >> 4) & 0x0003;  // data[16] bit4:5

    // ===== 键盘数据解析(按位提取) =====
    // data[17] 中存放 W/S/A/D/SHIFT/CTRL/Q/E 各1 bit
    Vtm_instance->Keyboard.w = data[17] & 0x0001;
    Vtm_instance->Keyboard.s = (data[17] >> 1) & 0x0001;
    Vtm_instance->Keyboard.a = (data[17] >> 2) & 0x0001;
    Vtm_instance->Keyboard.d = (data[17] >> 3) & 0x0001;
    Vtm_instance->Keyboard.shift = (data[17] >> 4) & 0x0001;
    Vtm_instance->Keyboard.ctrl = (data[17] >> 5) & 0x0001;
    Vtm_instance->Keyboard.q = (data[17] >> 6) & 0x0001;
    Vtm_instance->Keyboard.e = (data[17] >> 7) & 0x0001;

    // data[18] 中存放 R/F/G/Z/X/C/V/B 各1 bit
    Vtm_instance->Keyboard.r = data[18] & 0x0001;
    Vtm_instance->Keyboard.f = (data[18] >> 1) & 0x0001;
    Vtm_instance->Keyboard.g = (data[18] >> 2) & 0x0001;
    Vtm_instance->Keyboard.z = (data[18] >> 3) & 0x0001;
    Vtm_instance->Keyboard.x = (data[18] >> 4) & 0x0001;
    Vtm_instance->Keyboard.c = (data[18] >> 5) & 0x0001;
    Vtm_instance->Keyboard.v = (data[18] >> 6) & 0x0001;
    Vtm_instance->Keyboard.b = (data[18] >> 7) & 0x0001;

    // 调用键盘状态机，生成最终输出
    Keyboard_Control_Update(Vtm_instance);
}