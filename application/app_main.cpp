/**
 * @file app_main.cpp
 * @brief 应用层 C++ 入口（RT-Thread 版本）
 */
#include "app_main.h"
#include "main.h"
#include "rtthread.h"
#include "bsp/usart/bsp_usart.h"
#include "bsp/can/bsp_fdcan.h"
#include "task/motor_task.h"
#include "task/chassis/chassis_task.h"
#include "task/usart/usart_task.h"
#include "modules/daemon/daemon.h"
#include "task/micro_ros/micro_ros_task.h"
#include "usbd_cdc_if.h"
#include "modules/vofa+/vofa.h"
#include "modules/algorithm/controller/pid_tune.h"

// --- 全局对象 ---

Uart_Instance uart_log(&huart7, true);

// --- 辅助宏 ---

#define THREAD_START(name, entry, stack, prio) \
    do { \
        rt_thread_t _t = rt_thread_create((name), (entry), RT_NULL, (stack), (prio), 5); \
        RT_ASSERT(_t != RT_NULL); \
        rt_thread_startup(_t); \
    } while (0)

// --- 线程入口 ---

static void motor_thread_entry(void *param){
    (void)param;
    motor_task_init();
    while (1) {
        motor_task_proc();
        rt_thread_mdelay(1); // 1ms 电机控制周期
    }
}

static void unitree_thread_entry(void *param){
    (void)param;
    unitree_task_init();
    while (1) {
        unitree_task_proc();
        rt_thread_mdelay(2); // 2ms 周期 (~500Hz)
    }
}

static void uart_thread_entry(void *param){
    (void)param;
    while (1) {
        usart_task_proc();
        rt_thread_mdelay(5);
    }
}

// --- BSP 初始化 ---

void app_main_init(void){
    rt_thread_mdelay(100);

    uart_log.init();
    uart_log.printf("\r\n[rtt] System BSP Init.\r\n");

    bsp_can_init();

    uart_ringbuffer_init();
    RemoteInit();
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, uart5_rx_dma_buffer, sizeof(uart5_rx_dma_buffer));
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
}

// --- 线程创建（由 RT-Thread main 线程调用） ---

extern "C" void rtt_app_threads_init(void){
    DaemonStart();

    vofa_init();
    vofa_register_cmd_handler([](const char *cmd) {
        chassis_cmd_parse(cmd);       // stop / free / rotate / pid:Kp,Ki,Kd / eis:10
        PID_UpdateFromCommand(&PID_Test, cmd);  // Kp:1.5 等旧格式兼容
    });

    THREAD_START("motor",   motor_thread_entry,   2048, 10);  // 1ms，最高优先级
    THREAD_START("unitree", unitree_thread_entry,  2048, 11);  // 2ms，宇树电机
    THREAD_START("uart",    uart_thread_entry,     2048, 12);
#ifdef MICRO_ROS_ENABLED
    THREAD_START("microros", micro_ros_thread_entry, 8192, 15);
#endif

    uart_log.printf("[rtt] All threads started.\r\n");
    usb_printf("[usb] All threads started.\r\n");
}

void app_main_run(void) {}
