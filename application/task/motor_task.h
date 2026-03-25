#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

void motor_task_init(void);
void motor_task_proc(void);

// 宇树电机独立线程
void unitree_task_init(void);
void unitree_task_proc(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_TASK_H
