//
// Created by supernova on 25-11-27.
// VTM(通过USB虚拟遥控设备) 头文件 - 定义键盘/鼠标/遥杆的数据结构和接口
//

#ifndef VTM_H
#define VTM_H

/** @defgroup VTM_Protocol VTM协议配置
 *  @brief 虚拟遥控模块的通信协议参数
 *  @{
 */
#define VTM_FRAME_SIZE 21          ///< VTM数据帧大小(字节数)：所有数据+CRC
#define VTM_HEADER_SOF 0xA953      ///< VTM报文开始符(Start Of Frame)
#define VTM_CRC_INIT 0xFFFF        ///< CRC16初始值
#define VTM_CRC_POLY 0x1021        ///< CRC16多项式系数
/** @} */



#include "bsp_uart.h"
#include "alg_crc.h"


#pragma pack(1)

/** @struct VtmKeyboardData_t
 *  @brief VTM键盘数据结构 - 16个按键的原始状态
 *  @details 从VTM协议解码得到，每个按键占1 bit的位字段结构
 *  @note 这是解码后的原始状态，不经过状态机处理
 */
typedef struct {
    uint16_t w     : 1;    ///< W键(前进)
    uint16_t s     : 1;    ///< S键(后退)
    uint16_t a     : 1;    ///< A键(左转)
    uint16_t d     : 1;    ///< D键(右转)
    uint16_t shift : 1;    ///< SHIFT键(加速)
    uint16_t ctrl  : 1;    ///< CTRL键(控制)
    uint16_t q     : 1;    ///< Q键(功能键)
    uint16_t e     : 1;    ///< E键(功能键)
    uint16_t r     : 1;    ///< R键(功能键)
    uint16_t f     : 1;    ///< F键(功能键)
    uint16_t g     : 1;    ///< G键(功能键)
    uint16_t z     : 1;    ///< Z键(功能键)
    uint16_t x     : 1;    ///< X键(功能键)
    uint16_t c     : 1;    ///< C键(功能键)
    uint16_t v     : 1;    ///< V键(功能键)
    uint16_t b     : 1;    ///< B键(功能键)
}VtmKeyboardData_t;

/** @struct VtmMouseData_t
 *  @brief VTM鼠标数据结构 - XYZ位移和三个按钮状态
 *  @details 包含鼠标绝对坐标值和三个按钮的原始状态
 */
typedef struct {
    int16_t x;                     ///< 鼠标X轴坐标(16bit有符号，范围~±32k)
    int16_t y;                     ///< 鼠标Y轴坐标(16bit有符号，范围~±32k)
    int16_t z;                     ///< 鼠标Z轴坐标/滚轮(16bit有符号，范围~±32k)
    uint16_t left_button    : 2;   ///< 左键状态(2 bit，0/1/2/3)
    uint16_t middle_button  : 2;   ///< 中键状态(2 bit，0/1/2/3)
    uint16_t right_button   : 2;   ///< 右键状态(2 bit，0/1/2/3)
}VtmMouseData_t;

/** @struct VtmHandleData_t
 *  @brief VTM遥杆数据结构 - 四个通道 + 开关和按钮
 *  @details 包含遥杆的4个模拟通道和各个按钮的原始状态
 */
typedef struct {
    int16_t channel_0;             ///< CH0通道(11bit，中心1024，范围0~2047)
    int16_t channel_1;             ///< CH1通道(11bit，中心1024，范围0~2047)
    int16_t channel_2;             ///< CH2通道(11bit，中心1024，范围0~2047)
    int16_t channel_3;             ///< CH3通道(11bit，中心1024，范围0~2047)
    uint8_t switch_1;              ///< 开关1状态(2 bit)
    uint8_t pause_button;          ///< 暂停按钮(1 bit)
    uint16_t self_left_button  : 1;    ///< 遥杆自定义左按钮(1 bit)
    uint16_t self_right_button : 1;    ///< 遥杆自定义右按钮(1 bit)
    uint16_t wheel             : 11;   ///< 轮盘/拨杆(11 bit，中心1024)
    uint16_t trigger           : 1;    ///< 触发器(1 bit)
}VtmHandleData_t;

/** @enum trigger_way
 *  @brief 按键工作模式枚举
 *  @details 定义按键的三种触发方式(状态机的处理方式)
 */
typedef enum {
    continuous = 0,   ///< 连续模式：按住时持续有效，松开有2帧滞后
    single = 1,       ///< 单次反转模式：短按(2~300帧)时输出反向脉冲
    click = 2,        ///< 点击模式：按下2~300帧时输出单次脉冲
}trigger_way;

/** @struct key
 *  @brief 单个按键的状态机结构 - 用于实现复杂的按键逻辑
 *  @details 为每个按键维护一个独立的状态机，记录计数、模式和状态
 */
typedef struct {
    uint16_t cnt;           ///< 按键按下计时计数器(用于判断短按/长按)
    trigger_way mode : 2;   ///< 按键的工作模式(连续/单次/点击)
    bool state : 1;         ///< 按键当前输出状态
    uint16_t cnt_lost;      ///< 按键松开后的恢复计数(用于防抖)
}key;

/** @struct Keys_state
 *  @brief 键盘完整状态结构 - 整合所有按键和鼠标轴的处理结果
 *  @details 包含19个按键对象(WASD等+鼠标按钮)和3个鼠标轴值
 *  @note 这是Detect_key()处理后的最终输出状态，可直接用于控制逻辑
 */
typedef struct {
    key W;                 ///< W键对象(状态机实例)
    key A;                 ///< A键对象(状态机实例)
    key S;                 ///< S键对象(状态机实例)
    key D;                 ///< D键对象(状态机实例)
    key SHIFT;             ///< SHIFT键对象(状态机实例)
    key CTRL;              ///< CTRL键对象(状态机实例)
    key Q;                 ///< Q键对象(状态机实例)
    key E;                 ///< E键对象(状态机实例)
    key R;                 ///< R键对象(状态机实例)
    key F;                 ///< F键对象(状态机实例)
    key G;                 ///< G键对象(状态机实例)
    key Z;                 ///< Z键对象(状态机实例)
    key X;                 ///< X键对象(状态机实例)
    key C;                 ///< C键对象(状态机实例)
    key V;                 ///< V键对象(状态机实例)
    key B;                 ///< B键对象(状态机实例)
    key LEFT_MOUSE;        ///< 鼠标左键对象(状态机实例)
    key RIGHT_MOUSE;       ///< 鼠标右键对象(状态机实例)
    key MIDDLE_MOUSE;      ///< 鼠标中键对象(状态机实例)
    int16_t mouse_x;       ///< 鼠标X轴值(经过均值滤波处理)
    int16_t mouse_y;       ///< 鼠标Y轴值(经过均值滤波处理)
    int16_t mouse_z;       ///< 鼠标Z轴值(经过均值滤波处理)
}Keys_state;

/** @struct keyboard_control_instance
 *  @brief 键盘控制实例 - 集中管理键盘的状态和通信健康度
 *  @details 用于跟踪键盘连接状态和故障检测
 */
typedef struct {
    Keys_state keys_state;         ///< 所有按键和鼠标的当前状态(最终输出)
    uint16_t vtm_error_cnt;        ///< 数据接收错误计数(超过300则判定连接丢失)
    uint16_t vtm_last_cnt;         ///< 上一次UART接收计数(用于检测连接状态)
}keyboard_control_instance;

/** @struct VtmInstance_s
 *  @brief VTM主实例结构 - 封装所有VTM设备的数据和接口
 *  @details 这是应用层与VTM模块的核心交互接口，维护了：
 *           协议数据(键盘/鼠标/遥杆)、通信接口(UART)、处理状态机结果
 */
typedef struct {
    uint16_t header;                       ///< 接收到的报文头(应为VTM_HEADER_SOF=0xA953)
    VtmKeyboardData_t Keyboard;            ///< 键盘原始数据(解码后，未经状态机处理)
    VtmHandleData_t Handle;                ///< 遥杆原始数据(解码后，未经状态机处理)
    VtmMouseData_t Mouse;                  ///< 鼠标原始数据(解码后，未经滤波处理)
    uint16_t crc;                          ///< 接收到的CRC16校验值
    bool crc_state;                        ///< CRC校验状态(true=通过，false=失败)
    keyboard_control_instance *keyboard_instance;   ///< 键盘控制实例指针(包含最终的状态机输出)
    UartInstance_s *uart_instance;         ///< UART通信实例指针(管理DMA接收)
}VtmInstance_s;

/** @struct VtmConfig
 *  @brief VTM初始化配置结构 - 用于Vtm_Register()的参数
 *  @details 在注册VTM时指定UART句柄和各个按键的工作模式
 */
typedef struct {
    UART_HandleTypeDef *husart;    ///< HAL库的UART句柄(用于DMA接收VTM数据)
    trigger_way W;                 ///< W键的工作模式(continuous/single/click)
    trigger_way A;                 ///< A键的工作模式
    trigger_way S;                 ///< S键的工作模式
    trigger_way D;                 ///< D键的工作模式
    trigger_way SHIFT;             ///< SHIFT键的工作模式
    trigger_way CTRL;              ///< CTRL键的工作模式
    trigger_way Q;                 ///< Q键的工作模式
    trigger_way E;                 ///< E键的工作模式
    trigger_way R;                 ///< R键的工作模式
    trigger_way F;                 ///< F键的工作模式
    trigger_way G;                 ///< G键的工作模式
    trigger_way Z;                 ///< Z键的工作模式
    trigger_way X;                 ///< X键的工作模式
    trigger_way C;                 ///< C键的工作模式
    trigger_way V;                 ///< V键的工作模式
    trigger_way B;                 ///< B键的工作模式
    trigger_way LEFT_MOUSE;        ///< 鼠标左键的工作模式
    trigger_way RIGHT_MOUSE;       ///< 鼠标右键的工作模式
    trigger_way MIDDLE_MOUSE;      ///< 鼠标中键的工作模式
}VtmConfig;
#pragma pack()

/**
 * @brief VTM模块初始化和注册函数
 * @details
 *   1. 为VTM实例分配内存并初始化
 *   2. 配置UART为DMA接收模式，设置接收完成回调 Vtm_Decode()
 *   3. 按照config参数为各个按键设置工作模式(连续/单次/点击)
 *   4. 启动UART DMA接收，等待VTM硬件的数据到达
 *
 * @param config VTM初始化应该包含的参数，包括UART句柄和各按键模式配置
 * @return VtmInstance_s* 返回VTM实例指针；若内存分配或UART注册失败则返回NULL
 *
 * @note
 *   - 该函数必须在main.c的初始化阶段调用
 *   - 内存通过 user_malloc() 分配，与 user_free() 配对
 *   - 返回的实例指针需保存在全局或static变量中便于后续访问
 *
 * @example
 * @code
 * VtmConfig vtm_config = {
 *     .husart = &huart6,
 *     .W = continuous,
 *     .A = continuous,
 *     .S = continuous,
 *     .D = continuous,
 *     // ... 其他按键配置
 * };
 * VtmInstance_s *vtm_instance = Vtm_Register(vtm_config);
 * if (vtm_instance != NULL) {
 *     // 可以通过 vtm_instance->keyboard_instance->keys_state 访问按键状态
 * }
 * @endcode
 */
VtmInstance_s *Vtm_Register(VtmConfig config);

#endif //VTM_H
