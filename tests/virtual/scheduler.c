/* SPDX-License-Identifier: Apache-2.0
 * A single baton preserves task stacks across sleeps without wall-clock timers.
 * The controller of the test owns it except while a selected worker runs. */
#include "zephyr_host.h"
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t controller = PTHREAD_COND_INITIALIZER;
static k_tid_t tasks[16], running;
static int count;
static bool shutdown_requested;
static _Thread_local k_tid_t self;
uint64_t vp_us;
static void wait_turn(void)
{
    while (running != self && !shutdown_requested)
        pthread_cond_wait(&self->cv, &lock);
    if (shutdown_requested) {
        pthread_mutex_unlock(&lock);
        pthread_exit(NULL);
    }
}
static void *task(void *t)
{
    self = t;
    pthread_mutex_lock(&lock);
    wait_turn();
    self->entry(NULL, NULL, NULL);
    fprintf(stderr, "Unexpected task exit: %s\n", self->name);
    abort();
}
k_tid_t vp_start(k_tid_t t, size_t n, vp_entry fn, int priority)
{
    assert(count < (int)ARRAY_SIZE(tasks));
    tasks[count++] = t;
    t->priority = priority;
    t->stack_info.size = n;
    t->entry = fn;
    t->due = vp_us;
    assert(!pthread_cond_init(&t->cv, NULL));
    assert(!pthread_create(&t->worker, NULL, task, t));
    return t;
}
void k_thread_foreach(void (*cb)(const struct k_thread *, void *), void *ptr)
{
    for (int i = 0; i < count; i++)
        cb(tasks[i], ptr);
}
void k_sleep(int64_t delay)
{
    if (!self) {
        if (delay > 0)
            vp_advance((int)((delay + 999) / 1000));
        return;
    }
    self->due = delay == K_FOREVER ? UINT64_MAX : vp_us + (uint64_t)MAX(0, delay);
    self->cycles += 10;
    running = NULL;
    pthread_cond_signal(&controller);
    wait_turn();
}
void vp_advance(int ms)
{
    assert(ms >= 0 && ms <= 120000);
    uint64_t end = vp_us + K_MSEC(ms);
    pthread_mutex_lock(&lock);
    unsigned iterations = 0;
    for (;;) {
        k_tid_t t = NULL;
        uint64_t when = end;
        for (int i = 0; i < count; i++) {
            k_tid_t q = tasks[i];
            if (q->suspended)
                continue;
            uint64_t due = MAX(vp_us, q->due);
            if (due < when || (due == when && (!t || q->priority < t->priority))) {
                t = q;
                when = due;
            }
        }
        vp_physics(when - vp_us);
        vp_us = when;
        if (!t)
            break;
        assert(++iterations < 1000000);
        running = t;
        pthread_cond_signal(&t->cv);
        while (running)
            pthread_cond_wait(&controller, &lock);
    }
    pthread_mutex_unlock(&lock);
}
void vp_shutdown(void)
{
    pthread_mutex_lock(&lock);
    shutdown_requested = true;
    for (int i = 0; i < count; i++)
        pthread_cond_signal(&tasks[i]->cv);
    pthread_mutex_unlock(&lock);
    for (int i = 0; i < count; i++)
        pthread_join(tasks[i]->worker, NULL);
}
int k_msgq_put(struct k_msgq *q, const void *p, int64_t delay)
{
    assert(delay == 0);
    if (q->count == q->capacity)
        return -ENOMSG;
    memcpy(q->data + ((q->head + q->count) % q->capacity) * q->len, p, q->len);
    q->count++;
    for (int i = 0; i < count; i++)
        if (tasks[i]->waiting == q)
            tasks[i]->due = vp_us;
    return 0;
}
int k_msgq_get(struct k_msgq *q, void *p, int64_t delay)
{
    if (!q->count && delay) {
        assert(self);
        self->waiting = q;
        k_sleep(delay);
        self->waiting = NULL;
    }
    if (!q->count)
        return -EAGAIN;
    memcpy(p, q->data + q->head * q->len, q->len);
    q->head = (q->head + 1) % q->capacity;
    q->count--;
    return 0;
}
void k_msgq_purge(struct k_msgq *q) { q->count = 0; }
