#ifndef FLIGHT_TEST_RTTHREAD_H
#define FLIGHT_TEST_RTTHREAD_H
#include <stddef.h>
#include <stdint.h>
typedef uint8_t rt_uint8_t;
typedef uint16_t rt_uint16_t;
typedef uint32_t rt_uint32_t;
typedef int32_t rt_int32_t;
typedef int rt_err_t;
typedef uint32_t rt_tick_t;
typedef intptr_t rt_base_t;
typedef long rt_ssize_t;
typedef long rt_off_t;
typedef size_t rt_size_t;
struct rt_thread;
typedef struct rt_thread *rt_thread_t;
typedef void (*rt_thread_cleanup_t)(struct rt_thread *tid);
struct rt_thread {
    rt_thread_cleanup_t cleanup;
    const char *name;
    int initialized;
    int started;
    int detached;
    int cleanup_done;
};
struct rt_mutex { unsigned count; int initialized; const char *name; };
struct rt_semaphore { unsigned count; int initialized; const char *name; };
struct rt_messagequeue { unsigned count; int initialized; const char *name; };
#define RT_ALIGN_SIZE 4u
#define RT_MQ_BUF_SIZE(size, count) ((size) * (count))
#define rt_align(n) __attribute__((aligned(n)))
#define RT_EOK 0
#define RT_EBUSY 1
#define RT_ERROR (-1)
#define RT_EIO (-5)
#define RT_EINVAL (-6)
#define RT_ENOSYS (-7)
#define RT_IPC_FLAG_FIFO 0u
#define RT_IPC_FLAG_PRIO 1u
#define RT_IPC_CMD_SET_VLIMIT 1
#define RT_IPC_CMD_RESET 2
#define RT_NULL ((void *)0)
#define RT_WAITING_FOREVER (-1)
rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name, unsigned value, unsigned flag);
rt_err_t rt_sem_release(struct rt_semaphore *sem);
rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t wait);
rt_err_t rt_sem_control(struct rt_semaphore *sem, int cmd, void *arg);
rt_err_t rt_sem_detach(struct rt_semaphore *sem);
rt_err_t rt_mutex_init(struct rt_mutex *mutex, const char *name, unsigned flag);
rt_err_t rt_mutex_detach(struct rt_mutex *mutex);
rt_err_t rt_mutex_take(struct rt_mutex *mutex, rt_int32_t wait);
rt_err_t rt_mutex_release(struct rt_mutex *mutex);
rt_err_t rt_mq_init(struct rt_messagequeue *mq, const char *name, void *pool,
                    rt_size_t msg_size, rt_size_t pool_size, unsigned flag);
rt_err_t rt_mq_detach(struct rt_messagequeue *mq);
rt_err_t rt_mq_control(struct rt_messagequeue *mq, int cmd, void *arg);
rt_err_t rt_mq_send(struct rt_messagequeue *mq, const void *buffer, rt_size_t size);
rt_ssize_t rt_mq_recv(struct rt_messagequeue *mq, void *buffer, rt_size_t size, rt_int32_t timeout);
int rt_kprintf(const char *format, ...);
rt_err_t rt_thread_init(struct rt_thread *thread, const char *name,
                        void (*entry)(void *), void *parameter, void *stack,
                        rt_uint32_t stack_size, rt_uint8_t priority, rt_uint32_t tick);
rt_err_t rt_thread_startup(rt_thread_t thread);
rt_err_t rt_thread_detach(rt_thread_t thread);
rt_thread_t rt_thread_self(void);
rt_uint8_t rt_interrupt_get_nest(void);
rt_base_t rt_enter_critical(void);
void rt_exit_critical(void);
rt_base_t rt_hw_interrupt_disable(void);
void rt_hw_interrupt_enable(rt_base_t level);
void rt_hw_cpu_reset(void);
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms);
rt_tick_t rt_tick_get(void);
rt_err_t rt_thread_delay_until(rt_tick_t *tick, rt_tick_t inc_tick);
rt_err_t rt_thread_mdelay(rt_int32_t milliseconds);
#endif
