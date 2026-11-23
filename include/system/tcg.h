/*
 * QEMU TCG support
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

/* header to be included in non-TCG-specific code */

#ifndef SYSTEM_TCG_H
#define SYSTEM_TCG_H

#ifdef CONFIG_TCG
extern bool tcg_allowed;
#define tcg_enabled() (tcg_allowed)
#else
#define tcg_enabled() 0
#endif

/**
 * qemu_tcg_mttcg_enabled:
 * Check whether we are running MultiThread TCG or not.
 *
 * Returns: %true if we are in MTTCG mode %false otherwise.
 */
bool qemu_tcg_mttcg_enabled(void);

/*
 * The psp2 (PS Vita) machine's TCG rules: serialized turns for its cores while
 * they leave the Secure world, WFE that keeps waiting for its event, the SEV
 * progress rule and an exclusive monitor for LDREX/STREX.  The machine turns
 * them on before it creates its CPUs; no other machine uses them.
 */
void psp2_tcg_rules_enable(void);
bool psp2_tcg_rules_enabled(void);

/* Whether the PSP2 vCPUs are taking serialized single-instruction turns. */
bool psp2_mttcg_prefix_active(void);

/* Take serialized turns for at least the next @rounds single-instruction turns. */
void psp2_mttcg_serialize(uint64_t rounds);
/*
 * The cores take turns from the first core's entry to the non-secure world until
 * the last core's; the ARM target says when each core enters.
 */
bool psp2_mttcg_all_entered_ns(void);
void psp2_mttcg_prefix_started(void);
void psp2_mttcg_hold_until_ns(void);
void psp2_mttcg_restart_prefix(void);
/* Whether translated blocks count themselves in neg.tb_progress (translator.c). */
bool psp2_tb_progress_enabled(void);
/* Turn the SEV progress rule on or off. */
void psp2_tb_progress_set(bool on);
/* Whether LDREX/STREX follow an exclusive monitor, not a value compare (op_helper.c). */
bool psp2_llsc_enabled(void);

#endif
