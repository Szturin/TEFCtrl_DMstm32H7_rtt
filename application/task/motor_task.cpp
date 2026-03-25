#include "motor_task.h"
#include "bsp/usart/bsp_usart.h"
#include <math.h>
#include "motor/dji_motor/dji_motor.h"
#include "motor/dm_motor/dm_motor.h"
#include "algorithm/controller/pid.h"
#include "vofa+/vofa.h"
#include "usbd_cdc_if.h"
#include "daemon/daemon.h"
#include "powermeter/powermeter.h"
#include "chassis/chassis_task.h"
#include "shoot/shoot_task.h"
#include "gimbal/gimbal_task.h"

extern Uart_Instance uart_log;

// DM 电机实例（工程机器人两轴，暂时禁用）
static DMMotor dm_motor1({
    .motor_id = 0x01,
    .set_mode = DMMotor::POS_MODE,
    .hcan     = &hfdcan1,
    .p_max    = 12.5f,
    .v_max    = 500.0f,
    .t_max    = 10.0f
});

static DMMotor dm_motor2({
    .motor_id = 0x02,
    .set_mode = DMMotor::POS_MODE,
    .hcan     = &hfdcan1,
    .p_max    = 12.5f,
    .v_max    = 500.0f,
    .t_max    = 10.0f
});

void motor_task_init(void) {
    chassis_task_init();
    // gimbal_task_init();
    // shoot_task_init();
    uart_log.printf("Motor task init done.\r\n");
}

void motor_task_proc(void) {
    chassis_task_proc();
    // gimbal_task_proc();
    // shoot_task_proc();

    DJIMotor::sendAll();
}

// ==============================================================================
// 宇树电机（独立线程，2ms 周期）
// ==============================================================================
#include "motor/unitree_motor/unitree_motor.h"

static UnitreeMotor unitree_motor({
    .type     = UnitreeMotor::GO_M8010_6,
    .huart    = &huart3,
    .motor_id = 0
});

void unitree_task_init(void) {
    HAL_Delay(500);
    unitree_motor.enable();
    uart_log.printf("Unitree motor enabled.\r\n");
}

void unitree_task_proc(void) {
    UnitreeMotor::Command cmd = {
        .T   = 0.0f,
        .W   = 0.0f,
        .Pos = 0.0f,
        .K_P = 0.0f,
        .K_W = 0.0f,
    };

    bool ok = unitree_motor.sendRecv(cmd);
    const auto &fb = unitree_motor.getFeedback();

    static uint32_t cnt = 0;
    if (++cnt % 100 == 0) {
        uart_log.printf("UT: ok=%d valid=%d T=%.2f W=%.2f Pos=%.2f Temp=%d Err=%d\r\n",
            ok, fb.valid, fb.T, fb.W, fb.Pos, fb.Temp, fb.MError);
    }
}
