#include "pid_comms.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "loop_registry.h"

/*
 * 上位机 PID 在线调试的实现。
 * 纯文本指令解析，不依赖具体串口/芯片，仅通过已绑定的 tx 回调输出回显。
 */

/* 串口写回调(未绑定时静默) */
static pid_comms_tx_fn g_tx = NULL;

/* 写一行回显(带换行)，未绑定 tx 时忽略 */
static void emit(const char *s)
{
    if (g_tx != NULL)
    {
        g_tx(s);
    }
}

/* 按名字在注册表里查找环，找到返回指针，否则返回 NULL */
static control_loop_t *find_loop(const char *name)
{
    int i;
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        if (g_loop_table[i] != NULL &&
            g_loop_table[i]->name != NULL &&
            strcmp(g_loop_table[i]->name, name) == 0)
        {
            return g_loop_table[i];
        }
    }
    return NULL;
}

/* 返回 PID 某个系数的指针，按参数名(kp/ki/kd) 匹配，否则 NULL */
static float *pid_field(pid_param_t *p, const char *f)
{
    if (strcmp(f, "kp") == 0) return &p->kp;
    if (strcmp(f, "ki") == 0) return &p->ki;
    if (strcmp(f, "kd") == 0) return &p->kd;
    return NULL;
}

/* set 指令：set <环名> kp|ki|kd <数值> */
static void do_set(const char *name, const char *field, const char *val)
{
    control_loop_t *lp = find_loop(name);
    char buf[64];
    if (lp == NULL)
    {
        sprintf(buf, "ERR: no such loop '%s'\r\n", name);
        emit(buf);
        return;
    }
    float *pf = pid_field(&lp->pid, field);
    if (pf == NULL)
    {
        sprintf(buf, "ERR: no such field '%s'\r\n", field);
        emit(buf);
        return;
    }
    *pf = (float)strtof(val, NULL);
    sprintf(buf, "OK: %s.%s=%.4f\r\n", name, field, (double)*pf);
    emit(buf);
}

/* get 指令：get <环名> */
static void do_get(const char *name)
{
    control_loop_t *lp = find_loop(name);
    char buf[96];
    if (lp == NULL)
    {
        sprintf(buf, "ERR: no such loop '%s'\r\n", name);
        emit(buf);
        return;
    }
    sprintf(buf, "%s kp=%.4f ki=%.4f kd=%.4f\r\n",
            name,
            (double)lp->pid.kp,
            (double)lp->pid.ki,
            (double)lp->pid.kd);
    emit(buf);
}

/* list 指令：列出全部环 */
static void do_list(void)
{
    char buf[96];
    int i;
    emit("loops:\r\n");
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        if (g_loop_table[i] != NULL && g_loop_table[i]->name != NULL)
        {
            sprintf(buf, "  %s\r\n", g_loop_table[i]->name);
            emit(buf);
        }
    }
}

/* help 指令 */
static void do_help(void)
{
    emit("commands:\r\n");
    emit("  set <loop> kp|ki|kd <value>\r\n");
    emit("  get <loop>\r\n");
    emit("  list\r\n");
    emit("  help\r\n");
    emit("loops: use 'list'\r\n");
}

/* 一行指令的入口 */
void pid_comms_process_line(const char *line)
{
    char cmd[16];
    char arg1[32];
    char arg2[16];
    char arg3[24];
    int n = sscanf(line, "%15s %31s %15s %23s", cmd, arg1, arg2, arg3);

    if (strcmp(cmd, "set") == 0)
    {
        if (n >= 4)
        {
            do_set(arg1, arg2, arg3);
        }
        else
        {
            emit("ERR: usage set <loop> kp|ki|kd <value>\r\n");
        }
    }
    else if (strcmp(cmd, "get") == 0)
    {
        if (n >= 2)
        {
            do_get(arg1);
        }
        else
        {
            emit("ERR: usage get <loop>\r\n");
        }
    }
    else if (strcmp(cmd, "list") == 0)
    {
        do_list();
    }
    else if (strcmp(cmd, "help") == 0)
    {
        do_help();
    }
    else
    {
        emit("ERR: unknown command, type 'help'\r\n");
    }
}

void pid_comms_bind_tx(pid_comms_tx_fn tx)
{
    g_tx = tx;
}