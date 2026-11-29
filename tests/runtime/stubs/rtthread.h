#ifndef FLIGHT_TEST_RTTHREAD_H
#define FLIGHT_TEST_RTTHREAD_H
#include <stdint.h>

typedef uint8_t rt_uint8_t;
typedef uint32_t rt_uint32_t;
typedef int32_t rt_int32_t;
typedef int rt_err_t;
typedef uint32_t rt_tick_t;
typedef intptr_t rt_base_t;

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

struct rt_semaphore {
    unsigned count;
    int initialized;
    const char *name;
};

#define RT_EOK 0
#define RT_EBUSY 1
#define RT_IPC_FLAG_FIFO 0u
#define RT_NULL ((void *)0)

rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name,
                     unsigned value, unsigned flag);
rt_err_t rt_sem_release(struct rt_semaphore *sem);
rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t wait);
rt_err_t rt_sem_detach(struct rt_semaphore *sem);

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
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms);
rt_tick_t rt_tick_get(void);

#endif
