#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <errno.h>
#include <string.h>
#define BIT(n) (1U << (n))
#define ARG_UNUSED(x) (void)(x)
/* the same trick as Zephyr: an undefined option counts as disabled */
#define IS_ENABLED(config_macro) Z_IS_ENABLED1(config_macro)
#define Z_IS_ENABLED1(config_macro) Z_IS_ENABLED2(_XXXX##config_macro)
#define _XXXX1 _YYYY,
#define Z_IS_ENABLED2(one_or_two_args) Z_IS_ENABLED3(one_or_two_args 1, 0)
#define Z_IS_ENABLED3(ignore_this, val, ...) val
#define K_KERNEL_STACK_MEMBER(name, size) uint8_t name[size]
#define K_PRIO_PREEMPT(x) (x)
#define K_PRIO_COOP(x) (-(x))
#define K_NO_WAIT 0
#define K_FOREVER (-1)
#define K_SECONDS(x) ((x) * 1000)
#define K_MSEC(x) (x)
#define BUILD_ASSERT(...)
struct k_thread { int x; };
struct k_msgq { uint8_t *buf; size_t sz; int cap, head, cnt; };
typedef long atomic_t; typedef long atomic_val_t;
static inline atomic_val_t atomic_set(atomic_t *a, atomic_val_t v) { atomic_val_t o = *a; *a = v; return o; }
static inline atomic_val_t atomic_get(const atomic_t *a) { return *a; }
static inline bool atomic_cas(atomic_t *a, atomic_val_t o, atomic_val_t n) { if (*a != o) return false; *a = n; return true; }
uint32_t k_uptime_get_32(void);
int k_msleep(int);
int k_sleep(int);
void k_msgq_init(struct k_msgq *q, char *buf, size_t sz, int cap);
int k_msgq_put(struct k_msgq *q, const void *d, int to);
int k_msgq_get(struct k_msgq *q, void *d, int to);
static inline uint32_t k_msgq_num_used_get(struct k_msgq *q) { return q->cnt; }
typedef void (*k_thread_entry_t)(void *, void *, void *);
int k_thread_create(struct k_thread *t, uint8_t *stk, size_t sz, k_thread_entry_t e, void *a, void *b, void *c, int prio, int opt, int delay);
#define K_LOWEST_APPLICATION_THREAD_PRIO 14
uint32_t k_cycle_get_32(void); uint32_t k_cyc_to_us_floor32(uint32_t); void k_busy_wait(uint32_t);
#define GPIO_DT_SPEC_INST_GET(n, p) {0}
#define DEVICE_DT_INST_DEFINE(...)
#define DT_NUM_INST_STATUS_OKAY(x) 1
#define POST_KERNEL 0
struct k_sem { int c; };
#define K_SEM_DEFINE(n, i, l) struct k_sem n = {i}
int k_sem_take(struct k_sem *, int); void k_sem_give(struct k_sem *); void k_sem_reset(struct k_sem *);
#define SYS_INIT(fn, lvl, prio) static int (*const sys_init_##fn)(void) = fn;
#define APPLICATION 0
#define CONFIG_ZMK_USB_HID_INIT_PRIORITY 95

#define DT_INST_PROP_OR(n, p, d) (d)
#define DT_INST_FOREACH_STATUS_OKAY(fn) fn(0)

struct k_work { void (*handler)(struct k_work *); };
struct k_work_delayable { struct k_work work; };
#define CONTAINER_OF(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
void k_work_init_delayable(struct k_work_delayable *w, void (*h)(struct k_work *));
struct k_work_delayable *k_work_delayable_from_work(struct k_work *w);
int k_work_reschedule(struct k_work_delayable *w, int delay);
int k_work_cancel_delayable(struct k_work_delayable *w);
#define DT_INST(i, c) 0
#define DT_PROP_OR(n, p, d) (d)
struct k_mutex { int x; };
#define K_MUTEX_DEFINE(n) struct k_mutex n
static inline int k_mutex_lock(struct k_mutex *m, int t) { (void)m; (void)t; return 0; }
static inline int k_mutex_unlock(struct k_mutex *m) { (void)m; return 0; }
static inline int k_thread_name_set(struct k_thread *t, const char *n) { (void)t; (void)n; return 0; }
