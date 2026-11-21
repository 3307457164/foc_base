#ifndef __CMD_H__
#define __CMD_H__

#include "main.h"
#include "cmd_parser.h"

#define CMD_RX_MAX_LEN   32
#define CMD_LINE_MAX     32
#define CMD_RPM_LIMIT    3000     /* 速度命令最大3000rpm速度*/
#define CMD_POS_LIMIT_DEG 3600    /* 位置命令单次最多走 10 圈 */

/* 命令处理函数统一类型 */
typedef void (*CmdHandler_t)(const Cmd_t *cmd);

/* 命令编号与处理函数的映射 */
typedef struct
{
    CmdId_t id;
    CmdHandler_t handler;
} CmdItem_t;


void cmd_init(void);
void cmd_task(void);

#endif