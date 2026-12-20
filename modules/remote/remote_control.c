#include "remote_control.h"
#include "crtc_remote.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#ifdef USART_VT13

#define REMOTE_CONTROL_FRAME_SIZE 21u

#elif defined(SBUS)

#define REMOTE_CONTROL_FRAME_SIZE 25u

#else

#define REMOTE_CONTROL_FRAME_SIZE 18u

#endif
// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/* SBUS 失败保护: 发射机关机/失联时接收机仍持续发帧但置位 failsafe(byte23 bit3)
 * 或 frame-lost(bit2)。只看"是否收到帧"会把关机误判成在线, 必须按离线处理。 */
static uint8_t rc_failsafe = 0U;
static volatile uint8_t rc_raw_frame[25];
static volatile uint32_t rc_rx_count = 0U;
static volatile uint32_t rc_failsafe_count = 0U;

uint8_t sbus_rx_sta = 0;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
static void RectifyRCjoystick()
{
    for (uint8_t i = 0; i < 5; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void sbus_to_rc(const uint8_t *sbus_buf)
{
#ifdef DBUS // DBUS通信协议
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.z = (int16_t)(sbus_buf[10] | (sbus_buf[11] << 8)); //!< Mouse Z / wheel
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
#endif

#ifdef SBUS // SBUS通信协议

    if ((sbus_buf[0] == 0x0F) && sbus_buf[24] == 0x00)
    {
        sbus_rx_sta = 1;
    }
    else
    {
        sbus_rx_sta = 0;
    }

    if (sbus_rx_sta == 1)
    {
        rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[1] | (sbus_buf[2] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
        rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[2] >> 3) | (sbus_buf[3] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
        rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[3] >> 6) | (sbus_buf[4] << 2) | (sbus_buf[5] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
        rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[5] >> 1) | (sbus_buf[6] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
        rc_ctrl[TEMP].rc.a[4] = (((sbus_buf[7] << 4) | (sbus_buf[6] >> 4)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[5] = (((sbus_buf[9] << 9) | (sbus_buf[8] << 1) | (sbus_buf[7] >> 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[6] = (((sbus_buf[10] << 6) | (sbus_buf[9] >> 2)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[7] = (((sbus_buf[11] << 3) | (sbus_buf[10] >> 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[8] = (((sbus_buf[13] << 8) | (sbus_buf[12])) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[9] = (((sbus_buf[14] << 5) | (sbus_buf[13] >> 3)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[10] = (((sbus_buf[16] << 10) | (sbus_buf[15] << 2) | (sbus_buf[14] >> 6)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[11] = (((sbus_buf[17] << 7) | (sbus_buf[16] >> 1)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[12] = (((sbus_buf[18] << 4) | (sbus_buf[17] >> 4)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[13] = (((sbus_buf[20] << 9) | (sbus_buf[19] << 1) | (sbus_buf[18] >> 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[14] = (((sbus_buf[21] << 6) | (sbus_buf[20] >> 2)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        rc_ctrl[TEMP].rc.a[15] = (((sbus_buf[22] << 3) | (sbus_buf[21] >> 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;
        /* SBUS 开关通道直接由 robot_cmd.c 使用 a[4..12] 解析, 不再按旧
         * 通道阈值伪造 switch_left/right/dial (会与 SA/SB/SD/SF/SH 冲突)。 */
        memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
    }
#endif
#ifdef USART_VT13  //USART_VT13(和sbus差不多)通信协议

    if ((sbus_buf[0] == 0xA9)&&sbus_buf[1]==0x53)
	{
        if(verify_crc16_check_sum(sbus_buf,21)==1)
		    sbus_rx_sta = 1;
        else
            sbus_rx_sta = 1;
	}
	else
	{
		sbus_rx_sta=0;
	}

	if(sbus_rx_sta==1)
    {
        // 使用结构体解析（最简洁可靠）
        remote_data_t *remote = (remote_data_t *)sbus_buf;
        // 1. 解析摇杆（注意：11位数据，范围0-2047，减去1024得到-1024~1023）
        rc_ctrl[TEMP].rc.rocker_r_ = remote->ch_0 - RC_CH_VALUE_OFFSET;   // 右摇杆X
        rc_ctrl[TEMP].rc.rocker_r1 = remote->ch_1 - RC_CH_VALUE_OFFSET;  // 右摇杆Y
        rc_ctrl[TEMP].rc.rocker_l_ = remote->ch_2 - RC_CH_VALUE_OFFSET;  // 左摇杆X
        rc_ctrl[TEMP].rc.rocker_l1 = remote->ch_3 - RC_CH_VALUE_OFFSET;  // 左摇杆Y
            
        // 2. 解析开关按钮
        rc_ctrl[TEMP].rc.switch_m = remote->mode_sw;        // 2位模式开关
        rc_ctrl[TEMP].rc.button_stop = remote->pause;       // 暂停按钮
        rc_ctrl[TEMP].rc.button_l = remote->fn_1;           // 左功能键
        rc_ctrl[TEMP].rc.button_r = remote->fn_2;           // 右功能键
        rc_ctrl[TEMP].rc.dial = remote->wheel - 1024;       // 滚轮
        rc_ctrl[TEMP].rc.trigger_cutton = remote->trigger;  // 扳机键
            
        // 3. 解析鼠标
        rc_ctrl[TEMP].mouse.x = remote->mouse_x;            // X轴
        rc_ctrl[TEMP].mouse.y = remote->mouse_y;            // Y轴
        rc_ctrl[TEMP].mouse.z = remote->mouse_z;            // Z轴
        rc_ctrl[TEMP].mouse.press_l = remote->mouse_left;   // 左键
        rc_ctrl[TEMP].mouse.press_r = remote->mouse_right;  // 右键
        rc_ctrl[TEMP].mouse.press_m = remote->mouse_middle; // 中键
            
        // 4. 解析键盘（直接拷贝16位按键状态）
        rc_ctrl[TEMP].key[KEY_PRESS].keys = remote->key;
            
        // 5. 处理组合键
        if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl)
            rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
        else
            memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
            
        if (rc_ctrl[TEMP].key[KEY_PRESS].shift)
            rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
        else
            memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));
            
        // 6. 更新按键计数
        uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys;
        uint16_t key_last = rc_ctrl[LAST].key[KEY_PRESS].keys;
        uint16_t key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys;
        uint16_t key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys;
        uint16_t key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys;
        uint16_t key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys;
            
        for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
        {
            if (i == 4 || i == 5) // ctrl和shift键
                 continue;
                
            if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
                rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
                
            if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
                rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
                
            if ((key_with_shift & j) && !(key_last_with_shift & j))
                rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
        }
            
        // 保存上一次数据
        memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
    }
#endif
}
/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    uint8_t failsafe = 0U;
    uint8_t link_frame_ok = 1U;
    const uint8_t *buf = rc_usart_instance->recv_buff;
    rc_rx_count++;
    if (buf != 0)
    {
        uint8_t i;
        for (i = 0; i < 25U; i++)
            rc_raw_frame[i] = buf[i];
    }
#if defined(SBUS)
    /* 只有帧头/帧尾合法且未置 failsafe 位的 SBUS 帧才喂狗; 发射机关机时
     * 接收机仍发 failsafe 帧, 线路噪声也可能产生伪帧, 两者都必须判离线,
     * 否则遥控失能/失联保护会被错误地保持在线。 */
    if (buf == 0 || buf[0] != 0x0FU || buf[24] != 0x00U)
    {
        link_frame_ok = 0U;
    }
    else if (buf[23] & 0x08U)
    {
        failsafe = 1U;
        link_frame_ok = 0U;
    }
#endif
    if (failsafe) rc_failsafe_count++;
    rc_failsafe = failsafe;
    if (link_frame_ok)
        DaemonReload(rc_daemon_instance);     // 有效在线帧才喂狗
    sbus_to_rc(buf);                          // 进行协议解析
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);
    /* 上电即判离线, 必须收到第一帧有效遥控数据后才上线; 否则无遥控器
     * 上电的前 100ms 会被当成在线并允许云台进入 GYRO 模式使能电机。 */
    rc_daemon_instance->temp_count = 0;

    rc_init_flag = 1;
    return rc_ctrl;
}

const RC_ctrl_t *RemoteControlGetData(void)
{
    return &rc_ctrl[TEMP];
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return (DaemonIsOnline(rc_daemon_instance) && !rc_failsafe);
    return 0;
}
uint32_t RemoteControlGetRxCount(void)
{
    return rc_rx_count;
}

uint32_t RemoteControlGetFailsafeCount(void)
{
    return rc_failsafe_count;
}

void RemoteControlGetRawFrame(uint8_t out[25])
{
    uint8_t i;
    if (out == 0) return;
    for (i = 0; i < 25U; i++)
        out[i] = rc_raw_frame[i];
}
