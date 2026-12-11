#ifndef BT_CONTROL_H_
#define BT_CONTROL_H_

#include <stdint.h>

void bt_control_init(void);
void bt_control_task(void);

/* 任意任务可调用的状态推送 (尾加 CRLF, 发送队列满时丢弃) —
 * 供控制任务推送抓取流程进度 (APPROACH/GRASP/... 等) */
void bt_notify(const char *text);

#endif /* BT_CONTROL_H_ */
