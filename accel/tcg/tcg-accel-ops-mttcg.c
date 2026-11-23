/*
 * QEMU TCG Multi Threaded vCPUs implementation
 *
 * Copyright (c) 2003-2008 Fabrice Bellard
 * Copyright (c) 2014 Red Hat Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "qemu/osdep.h"
#include "exec/cpu-common.h"
#include "system/tcg.h"
#include "system/replay.h"
#include "exec/icount.h"
#include "qemu/main-loop.h"
#include "qemu/notify.h"
#include "qemu/guest-random.h"
#include "hw/core/boards.h"
#include "accel/tcg/cpu-loop.h"
#include "tcg/startup.h"
#include "tcg-accel-ops.h"
#include "tcg-accel-ops-mttcg.h"

typedef struct MttcgForceRcuNotifier {
    Notifier notifier;
    CPUState *cpu;
} MttcgForceRcuNotifier;

/*
 * Serialized turns for the psp2 machine's cores (psp2_tcg_rules_enable()): while
 * they are active each -smp vCPU runs one instruction a turn, in order.
 */
static QemuMutex psp2_mttcg_delay_lock;
static QemuCond psp2_mttcg_delay_cond;
static uint64_t psp2_mttcg_delay_rounds;
static uint64_t psp2_mttcg_delay_done;
static unsigned psp2_mttcg_delay_turn;
static int psp2_mttcg_delay_active;
static unsigned psp2_mttcg_delay_sleepers;     /* under psp2_mttcg_delay_lock */
static bool psp2_mttcg_delay_initialized;
static bool psp2_mttcg_turns;
/*
 * The exit from the Secure world: from the first core's entry to the non-secure
 * world until the last core's, the cores take turns (psp2_mttcg_hold_until_ns()).
 */
static bool psp2_mttcg_hold_ns;
static uint64_t psp2_mttcg_hold_extra;
#define PSP2_MTTCG_HOLD_STEP 1000
#define PSP2_MTTCG_HOLD_CAP 20000

/* Whether every core has entered the non-secure world (target/arm/tcg/op_helper.c). */
bool __attribute__((weak)) psp2_mttcg_all_entered_ns(void)
{
    return true;
}

/* The boot starts over from reset: every core is Secure again. */
void __attribute__((weak)) psp2_mttcg_prefix_started(void)
{
}

bool psp2_mttcg_prefix_active(void)
{
    return qatomic_read(&psp2_mttcg_delay_active);
}

/*
 * A serialized window.  Every -smp vCPU is kicked out of its free run and comes
 * to take turns; a vCPU whose host thread is descheduled holds the others up
 * when its turn comes, which is the point: from the first full round on no core
 * runs an instruction ahead of another.
 */
void psp2_mttcg_serialize(uint64_t rounds)
{
    CPUState *cs;
    bool start;

    if (!psp2_mttcg_turns || !rounds) {
        return;
    }
    qemu_mutex_lock(&psp2_mttcg_delay_lock);
    start = !qatomic_read(&psp2_mttcg_delay_active);
    if (start) {
        psp2_mttcg_delay_done = 0;
        psp2_mttcg_delay_rounds = rounds;
        qatomic_set(&psp2_mttcg_delay_active, 1);
    } else if (psp2_mttcg_delay_rounds - psp2_mttcg_delay_done < rounds) {
        psp2_mttcg_delay_rounds = psp2_mttcg_delay_done + rounds;
    }
    qemu_mutex_unlock(&psp2_mttcg_delay_lock);
    if (start) {
        CPU_FOREACH(cs) {
            if (cs->cpu_index < current_machine->smp.cpus) {
                cpu_exit(cs);
            }
        }
    }
}

static void psp2_mttcg_delay_init(void)
{
    if (psp2_mttcg_delay_initialized) {
        return;
    }
    psp2_mttcg_delay_initialized = true;
    if (!psp2_tcg_rules_enabled()) {
        return;
    }
    psp2_mttcg_turns = true;
    qemu_mutex_init(&psp2_mttcg_delay_lock);
    qemu_cond_init(&psp2_mttcg_delay_cond);
    psp2_mttcg_prefix_started();
}

/*
 * A restart of the SoC: a resume from the Syscon power-off boots the loaders and
 * the SKBL from reset, so every core is Secure again.  Called from the machine's
 * reset handler with every vCPU stopped.
 */
void psp2_mttcg_restart_prefix(void)
{
    if (psp2_mttcg_turns) {
        psp2_mttcg_prefix_started();
    }
}

/*
 * A core has entered the non-secure world for the first time since reset while
 * another is still Secure.  The SKBL hands each core to NSKBL from a barrier
 * through an eight-instruction stub, and the TZ kernel later unmaps the SKBL: a
 * core whose host thread is preempted inside the stub while the others run
 * freely wakes up to an unmapped page.  So the cores
 * take turns until the last of them is through, for at most
 * PSP2_MTTCG_HOLD_CAP rounds in case one never leaves.
 */
void psp2_mttcg_hold_until_ns(void)
{
    if (!psp2_mttcg_turns) {
        return;
    }
    psp2_mttcg_serialize(PSP2_MTTCG_HOLD_STEP);
    qemu_mutex_lock(&psp2_mttcg_delay_lock);
    if (!psp2_mttcg_hold_ns) {
        psp2_mttcg_hold_ns = true;
        psp2_mttcg_hold_extra = 0;
    }
    qemu_mutex_unlock(&psp2_mttcg_delay_lock);
}

/* Work the main loop or another vCPU waits on must not wait for a turn. */
static bool psp2_mttcg_delay_service(CPUState *cpu)
{
    return qatomic_read(&cpu->stop) || !cpu_work_list_empty(cpu);
}

/*
 * True when it is this vCPU's turn. False either because the vCPUs run freely
 * or, with *service set, because the vCPU has work to do before it may wait:
 * a run_on_cpu() from a thread that holds the BQL would otherwise block the
 * turn's holder at its next device access, and with it every turn.
 */
static bool psp2_mttcg_delay_wait(CPUState *cpu, bool *service)
{
    bool active;

    *service = false;
    /*
     * The prefix takes turns between the -smp CPUs.  CPUs added beside them,
     * such as the DevKit CP board's ARM1176, run outside it.
     */
    if (cpu->cpu_index >= current_machine->smp.cpus ||
        !qatomic_read(&psp2_mttcg_delay_active)) {
        return false;
    }
    /*
     * A turn is one instruction, so it comes round in well under a microsecond
     * when the peers' threads are running: poll for it before sleeping.
     */
    for (unsigned spins = 0; spins < 4000; spins++) {
        if (!qatomic_read(&psp2_mttcg_delay_active) ||
            qatomic_read(&psp2_mttcg_delay_turn) == (unsigned)cpu->cpu_index) {
            break;
        }
        if (psp2_mttcg_delay_service(cpu)) {
            *service = true;
            return false;
        }
        cpu_relax();
    }
    qemu_mutex_lock(&psp2_mttcg_delay_lock);
    while (qatomic_read(&psp2_mttcg_delay_active) && psp2_mttcg_delay_turn !=
           (unsigned)cpu->cpu_index) {
        if (psp2_mttcg_delay_service(cpu)) {
            *service = true;
            qemu_mutex_unlock(&psp2_mttcg_delay_lock);
            return false;
        }
        psp2_mttcg_delay_sleepers++;
        /* Queued work kicks the vCPU's own condition, not this one. */
        qemu_cond_timedwait(&psp2_mttcg_delay_cond, &psp2_mttcg_delay_lock, 1);
        psp2_mttcg_delay_sleepers--;
    }
    active = qatomic_read(&psp2_mttcg_delay_active);
    qemu_mutex_unlock(&psp2_mttcg_delay_lock);
    return active;
}

static void psp2_mttcg_delay_advance(CPUState *cpu)
{
    qemu_mutex_lock(&psp2_mttcg_delay_lock);
    if (qatomic_read(&psp2_mttcg_delay_active) && psp2_mttcg_delay_turn ==
        (unsigned)cpu->cpu_index) {
        psp2_mttcg_delay_done++;
        /* psp2_mttcg_hold_until_ns(): take turns until every core is through. */
        if (psp2_mttcg_hold_ns && psp2_mttcg_delay_done >= psp2_mttcg_delay_rounds &&
            psp2_mttcg_hold_extra < PSP2_MTTCG_HOLD_CAP &&
            !psp2_mttcg_all_entered_ns()) {
            psp2_mttcg_delay_rounds += PSP2_MTTCG_HOLD_STEP;
            psp2_mttcg_hold_extra += PSP2_MTTCG_HOLD_STEP;
        }
        if (psp2_mttcg_delay_done >= psp2_mttcg_delay_rounds) {
            psp2_mttcg_hold_ns = false;
            qatomic_set(&psp2_mttcg_delay_active, 0);
        } else {
            qatomic_set(&psp2_mttcg_delay_turn,
                        (psp2_mttcg_delay_turn + 1) % current_machine->smp.cpus);
        }
        if (psp2_mttcg_delay_sleepers || !qatomic_read(&psp2_mttcg_delay_active)) {
            qemu_cond_broadcast(&psp2_mttcg_delay_cond);
        }
    }
    qemu_mutex_unlock(&psp2_mttcg_delay_lock);
}

static void do_nothing(CPUState *cpu, run_on_cpu_data d)
{
}

static void mttcg_force_rcu(Notifier *notify, void *data)
{
    CPUState *cpu = container_of(notify, MttcgForceRcuNotifier, notifier)->cpu;

    /*
     * Called with rcu_registry_lock held, using async_run_on_cpu() ensures
     * that there are no deadlocks.
     */
    async_run_on_cpu(cpu, do_nothing, RUN_ON_CPU_NULL);
}

/*
 * In the multi-threaded case each vCPU has its own thread. The TLS
 * variable current_cpu can be used deep in the code to find the
 * current CPUState for a given thread.
 */

static void *mttcg_cpu_thread_fn(void *arg)
{
    MttcgForceRcuNotifier force_rcu;
    CPUState *cpu = arg;

    assert(tcg_enabled());
    g_assert(!icount_enabled());

    rcu_register_thread();
    force_rcu.notifier.notify = mttcg_force_rcu;
    force_rcu.cpu = cpu;
    rcu_add_force_rcu_notifier(&force_rcu.notifier);
    tcg_register_thread();

    bql_lock();
    qemu_thread_get_self(cpu->thread);

    cpu->thread_id = qemu_get_thread_id();
    cpu->neg.can_do_io = true;
    current_cpu = cpu;
    cpu_thread_signal_created(cpu);
    qemu_guest_random_seed_thread_part2(cpu->random_seed);

    do {
        bool delayed = false, service = false;

        if (qatomic_read(&psp2_mttcg_delay_active)) {
            bql_unlock();
            delayed = psp2_mttcg_delay_wait(cpu, &service);
            bql_lock();
            if (service) {
                qemu_process_cpu_events(cpu);
                continue;
            }
            if (delayed && !cpu_single_stepping(cpu)) {
                cpu_single_step(cpu, SSTEP_ENABLE);
            }
        } else if (psp2_mttcg_turns && cpu_single_stepping(cpu)) {
            /* The turns are over: the single step they set goes. */
            cpu_single_step(cpu, 0);
        }
        qemu_process_cpu_events(cpu);
        /*
         * qemu_process_cpu_events() clears exit_request, and with it the kick of a
         * window that opened after the check above: look again, or this vCPU runs
         * freely while the others wait for it to take its turn.
         */
        if (!delayed && qatomic_read(&psp2_mttcg_delay_active) &&
            cpu->cpu_index < current_machine->smp.cpus) {
            continue;
        }

        if (cpu_can_run(cpu)) {
            int r;
            bql_unlock();
            r = tcg_cpu_exec(cpu);
            /*
             * Serialized turns stay out of the BQL, which four threads would
             * otherwise pass around once an instruction. Anything but a plain
             * single step goes round the outer loop, as does pending work.
             */
            for (unsigned turns = 0; delayed && r == EXCP_DEBUG && turns < 256 &&
                 !qatomic_read(&cpu->stop) && cpu_work_list_empty(cpu) &&
                 cpu_can_run(cpu); turns++) {
                psp2_mttcg_delay_advance(cpu);
                delayed = psp2_mttcg_delay_wait(cpu, &service);
                if (!delayed) {
                    break;
                }
                r = tcg_cpu_exec(cpu);
            }
            bql_lock();
            switch (r) {
            case EXCP_DEBUG:
                /*
                 * Under the psp2 turns a single step is the scheduler's, whether or not
                 * this turn is still delayed, not a debugger's.
                 */
                if (!psp2_mttcg_turns) {
                    cpu_handle_guest_debug(cpu);
                }
                break;
            case EXCP_HALTED:
                /*
                 * Usually cpu->halted is set, but may have already been
                 * reset by another thread by the time we arrive here.
                 */
                break;
            case EXCP_ATOMIC:
                bql_unlock();
                cpu_exec_step_atomic(cpu);
                bql_lock();
            default:
                /* Ignore everything else? */
                break;
            }
        }
        if (delayed) {
            bql_unlock();
            psp2_mttcg_delay_advance(cpu);
            bql_lock();
        }
    } while (!cpu->unplug || cpu_can_run(cpu));

    tcg_cpu_destroy(cpu);
    bql_unlock();
    rcu_remove_force_rcu_notifier(&force_rcu.notifier);
    rcu_unregister_thread();
    return NULL;
}

void mttcg_start_vcpu_thread(CPUState *cpu)
{
    char thread_name[VCPU_THREAD_NAME_SIZE];

    g_assert(tcg_enabled());
    psp2_mttcg_delay_init();
    if (qatomic_read(&psp2_mttcg_delay_active) &&
        cpu->cpu_index < current_machine->smp.cpus) {
        cpu_single_step(cpu, SSTEP_ENABLE);
    }
    tcg_cpu_init_cflags(cpu, current_machine->smp.max_cpus > 1);

    /* create a thread per vCPU with TCG (MTTCG) */
    snprintf(thread_name, VCPU_THREAD_NAME_SIZE, "CPU %d/TCG",
             cpu->cpu_index);

    qemu_thread_create(cpu->thread, thread_name, mttcg_cpu_thread_fn,
                       cpu, QEMU_THREAD_JOINABLE);
}
