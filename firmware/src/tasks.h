#pragma once
void task_imu(void *arg);
void task_control(void *arg);
void task_supervisor(void *arg);
void task_sensors(void *arg);
void task_display(void *arg);
void task_comm(void *arg);
void diag_run(void);
