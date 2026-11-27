#ifndef RX_RING_H
#define RX_RING_H

#include <stdint.h>

/*
 * rx_ring.h —— 串口接收的"中断 → 主循环"解耦(header-only)
 *
 * 修的是评审里的 U04 / U05:
 *   U04 原代码: ISR 直接往"当前行"数组里写, 主循环又在解析同一个数组
 *        -> STOP\nGO\n 只看到 GO; STOP\nG 变成 GTOP; 清长度后 O\n 变成 O。
 *   U05 原代码: 超长行只清长度, 同一行的后半截会被当成一条新命令执行。
 *
 * 现在的结构:
 *   中断: 只把字节塞进环形缓冲(满则丢字节并计数), 不碰行缓冲。
 *   主循环: 在自己的行缓冲里组帧, 只在 CR/LF 时交付一整行。
 *   溢出/超长: 置 discard, 一直丢到下一个行尾, 残缺行绝不交给解析器。
 *
 * 并发约定: 一个环只有一个生产者(ISR)和一个消费者(主循环);
 *           head 只由 ISR 写, tail 只由主循环写, uint16_t 访问在 Cortex-M 上原子。
 *           所以不需要关中断, 也不需要 volatile 数组。
 */

typedef struct
{
    uint8_t          *buf;     /* 字节环 */
    uint16_t          size;    /* 环长度(建议 2 的幂, 但取模实现任意长度均可) */
    volatile uint16_t head;    /* 生产者(ISR)写 */
    volatile uint16_t tail;    /* 消费者(主循环)写 */
    volatile uint16_t ovf;     /* ISR: 因环满而丢弃的字节数 */
} rx_ring_t;

static inline void rx_ring_init(rx_ring_t *r, uint8_t *buf, uint16_t size)
{
    r->buf  = buf;
    r->size = size;
    r->head = 0;
    r->tail = 0;
    r->ovf  = 0;
}

/* ISR 调用: 环满则丢字节并计数(主循环看到会丢弃到行尾) */
static inline void rx_ring_push(rx_ring_t *r, uint8_t b)
{
    uint16_t next;

    if ((r == 0) || (r->buf == 0) || (r->size < 2U))
        return;                      /* 尚未 rx_ring_init: 直接丢弃, 不能除零/写空指针 */

    next = (uint16_t)((r->head + 1U) % r->size);

    if (next == r->tail)
    {
        r->ovf++;
        return;
    }

    r->buf[r->head] = b;
    r->head = next;
}

/* 主循环调用: 取一个字节, 空则返回 0 */
static inline uint8_t rx_ring_pop(rx_ring_t *r, uint8_t *b)
{
    if (r->head == r->tail)
        return 0;

    *b = r->buf[r->tail];
    r->tail = (uint16_t)((r->tail + 1U) % r->size);
    return 1;
}

/* 组帧器: 主循环私有, 与 ISR 无共享可写区 */
typedef struct
{
    rx_ring_t *ring;
    char      *line;      /* 行缓冲(调用方提供, 主循环私有) */
    uint16_t   cap;       /* 行缓冲总容量(含结尾 NUL) */
    uint16_t   len;
    uint8_t    discard;   /* 1 = 正在丢弃到行尾 */
    uint32_t   n_line;    /* 成功交付的行数 */
    uint32_t   n_bad;     /* 超长/溢出而丢弃的行数 */
} line_rx_t;

static inline void line_rx_init(line_rx_t *l, rx_ring_t *r, char *line, uint16_t cap)
{
    l->ring    = r;
    l->line    = line;
    l->cap     = cap;
    l->len     = 0;
    l->discard = 0;
    l->n_line  = 0;
    l->n_bad   = 0;
}

/*
 * 主循环调用: 最多从环里取 budget 个字节组帧。
 * 返回 1 = 交付了一整行(*out 指向已 NUL 结尾的行缓冲), 调用方可立刻解析;
 * 返回 0 = 暂时没有完整行(调用方下次再来)。
 * 一次只交付一行, 便于调用方控制每拍的解析预算。
 */
static inline uint8_t line_rx_poll(line_rx_t *l, uint16_t budget, char **out)
{
    uint8_t b;

    if ((l == 0) || (l->ring == 0) || (l->line == 0) || (l->cap < 2U) || (out == 0))
        return 0;                    /* 尚未 line_rx_init: 什么都不做 */

    /* ISR 溢出过: 当前半帧已不可信, 直接丢到下一个行尾 */
    if (l->ring->ovf != 0U)
    {
        l->ring->ovf = 0;
        l->len       = 0;
        l->discard   = 1;
        l->n_bad++;
    }

    while (budget-- > 0U)
    {
        if (!rx_ring_pop(l->ring, &b))
            return 0;

        if ((b == '\r') || (b == '\n'))
        {
            if ((l->discard == 0U) && (l->len > 0U))
            {
                l->line[l->len] = '\0';
                l->len          = 0;
                l->n_line++;
                *out = l->line;
                return 1;
            }

            /* 空行 / CRLF 的第二个字符 / 丢弃中的行尾 */
            l->len     = 0;
            l->discard = 0;
            continue;
        }

        if (l->discard != 0U)
            continue;

        if (l->len < (uint16_t)(l->cap - 1U))
        {
            l->line[l->len++] = (char)b;
        }
        else
        {
            /* 超长行: 整条剩余部分丢弃, 绝不把后缀当成新命令 */
            l->len     = 0;
            l->discard = 1;
            l->n_bad++;
        }
    }

    return 0;
}

#endif /* RX_RING_H */
