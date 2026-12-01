/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: boots the decrypted non-secure kernel boot loader
 * (slb2/nsbl.bin from the 3.65 firmware dump) on a 4-core Cortex-A9 with the state the
 * secure bootloader (SBL) leaves behind.
 *
 *   qemu-system-arm -M psp2 -bios nsbl.bin -serial stdio [-drive if=sd,format=raw,file=emmc.img]
 *
 * What SBL leaves and this machine reproduces:
 *   - NSKBL at physical 0x51000000, all four cores released at its reset vector
 *   - kbl_param (SceBootArgs, 0x200 bytes) at physical 0x40200100
 *   - VFP/NEON enabled (CPACR cp10/cp11, FPEXC.EN), CPUs in non-secure state
 *   - direct-NSKBL fallback only: an SMC trampoline at MVBAR into psp2.secmon
 *
 * Hardware modelled includes the Cortex-A9 MPCore private block at 0x1A000000 and PL310 at
 * +0x2000, the documented SRAM/scratch/VRAM banks, and the peripheral models registered below.
 * Unimplemented holes in 0xE0000000..0xEFFFFFFF read as zero and log with -d unimp.
 */


#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "exec/icount.h"
#include "exec/tb-flush.h"
#include "chardev/char-fe.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/boot.h"
#include "hw/cpu/a9mpcore.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"
#include "system/tcg.h"
#include "qemu/timer.h"
#include "qemu/lockable.h"
#include "qemu/guest-random.h"
#include "system/memory.h"
#include "system/address-spaces.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/cpregs.h"
#include "psp2.h"
#include "psp2-frame-stream.h"
#include "psp2-sgx-internal.h"

/*
 * Console type, as it lands in kbl_param + 0xa2.  Byte-swapped this is the
 * "product code" the aimgr predicates compare against - see psp2_build_kbl_param.
 * The names are Sony's own, from the SceSblAIMgr exports in SceSysmem.
 */
static const struct { const char *name; uint16_t dtype; } psp2_kits[] = {
    { "testkit", 0x0201 },      /* ksceSblAimgrIsDEX  - PTEL, a handheld     */
    { "dex",     0x0201 },
    { "devkit",  0x0101 },      /* ksceSblAimgrIsTool - PDEL/DEM-3000        */
    { "tool",    0x0101 },
    { "cex",     0x0301 },      /* ksceSblAimgrIsCEX  - retail               */
    { "retail",  0x0301 },
    { "test",    0x0001 },      /* ksceSblAimgrIsTest                        */
};
static uint16_t psp2_dtype = 0x0101;    /* the firmware booted is the DevKit build */
static bool psp2_retail, psp2_pch2000, psp2_vte1000;

uint32_t psp2_hardware_info(void)
{
    return psp2_vte1000 ? PSP2_VTE1000_HARDWARE_INFO :
           psp2_pch2000 ? PSP2_PCH2000_HARDWARE_INFO :
           psp2_retail ? PSP2_PCH1000_HARDWARE_INFO : PSP2_DEVKIT_HARDWARE_INFO;
}

uint32_t psp2_hardware_info2(void)
{
    return psp2_vte1000 ? PSP2_VTE1000_HARDWARE_INFO2 :
           psp2_pch2000 ? PSP2_PCH2000_HARDWARE_INFO2 : 0;
}

bool psp2_is_dolce(void)
{
    return psp2_vte1000;
}

uint16_t psp2_product_sub_code(void)
{
    return psp2_vte1000 ? PSP2_VTE1000_SUB_CODE : 0;
}

static const char *psp2_model_name(void)
{
    return psp2_vte1000 ? "VTE-1000" : psp2_pch2000 ? "PCH-2000" :
           psp2_retail ? "PCH-1000" : "DevKit";
}
/*
 * Optional full ARM secure boot.  This names the common prefix of the four
 * files produced when kernel_boot_loader.self is decrypted, for example
 * "/dump/SLB2_dec/kernel_boot_loader.self".  The normal path starts at the
 * already-decoded non-secure loader while this path starts at the reset vector
 * installed by Second Loader and lets Sony's SKBL build the TrustZone world.
 */
static char *skbl_prefix;
static char *skbl_self;
static char *skbl_auth_self;
static char *skbl_prog_rvk;
static char *syscon_nvs_path;
static char *syscon_input;
/* The chardev id the Robin's Bluetooth function talks H4 over */
static char *robin_bt;
static char *syscon_touch;
/*
 * The booted firmware's system version, major and minor as BCD (0x03650000 for
 * 3.65): First Loader's keyring slot 0x50e, which secure_kernel checks before it
 * accepts the scheduler mailbox, and the KBL param's versions. skbl-self's
 * application info carries it; fw-version overrides it.
 */
static uint32_t psp2_fw_version = 0x03650000;
static bool psp2_fw_version_set;
static char *second_loader_path;
static char *qaf_root_path;
static char *npdrm_rsa_root_path;
bool psp2_npdrm_rsa_root_set;
uint8_t psp2_npdrm_rsa_root[0x100];
static char *secure_nvs_keys_path;
bool psp2_secure_nvs_keys_set;
uint8_t psp2_secure_nvs_keys[2][PSP2_SECURE_NVS_KEY_SIZE];
uint8_t psp2_ernie_session_key[16];
static char *msif_ecdsa_root_path;
bool psp2_msif_ecdsa_root_set;
uint8_t psp2_msif_ecdsa_root[PSP2_MSIF_ECDSA_TABLE_SIZE];
static char *msif_media_key_path;
bool psp2_msif_media_key_set;
uint8_t psp2_msif_media_key[PSP2_MSIF_MEDIA_KEY_SIZE];
static char *msif_auth_key_path;
bool psp2_msif_auth_key_set;
uint8_t psp2_msif_auth_key[PSP2_MSIF_AUTH_KEY_SIZE];
static char *msif_card_cert_path;
bool psp2_msif_card_cert_set;
uint8_t psp2_msif_card_cert[PSP2_MSIF_CARD_CERT_SIZE];
static uint8_t psp2_qa_flags[PSP2_QA_FLAGS_SIZE];
bool psp2_syscon_rtc_lost;
bool psp2_genuine_boot_chain;
static Psp2Maika *psp2_maika_dev;
static uint8_t psp2_kbl_param_template[0x200];
static char *cmep_firmware;
static char *cmep_auth_firmware;
static char *cp_usb;
static char *usb_host;
static char *usb_ip;
static uint32_t usb_bus = 1;
static uint32_t usb_ip_bus;    /* 0: usb-bus */

/* --------------------------------------------------------------------------------------
 * kbl_param: SceBootArgs as SBL leaves it (layout: vitasdk psp2kern/kernel/kbl/kbl.h, enso_ex
 * core/nskbl.h).
 */
/*
 * The QA flags of this console: zero unless the Syscon NVS holds a Qaf token that verifies
 * under the qaf-root key (psp2-qaf.c). Computed once, for the KBL param and the key ring.
 */
static void psp2_derive_qa_flags(void)
{
    g_autofree char *nvs = NULL, *loader = NULL, *root = NULL;
    gsize nvs_len = 0, loader_len = 0, root_len = 0;
    uint8_t console_id[0x10] = { 0 }, dipsw[PSP2_CP_DIPSW_SIZE] = { 0 };
    const char *why = NULL;

    memset(psp2_qa_flags, 0, sizeof(psp2_qa_flags));
    if (!qaf_root_path) {
        return;
    }
    if (!syscon_nvs_path || !second_loader_path) {
        error_report("psp2: qaf-root needs syscon-nvs and second-loader");
        exit(EXIT_FAILURE);
    }
    if (!g_file_get_contents(syscon_nvs_path, &nvs, &nvs_len, NULL) ||
        !g_file_get_contents(second_loader_path, &loader, &loader_len, NULL) ||
        !g_file_get_contents(qaf_root_path, &root, &root_len, NULL) || root_len != 0x100) {
        error_report("psp2: cannot read syscon-nvs, second-loader, or a 0x100-byte qaf-root");
        exit(EXIT_FAILURE);
    }
    /* What the handoff leaves in slot 0x509, and the DIP switches Second Loader consults. */
    console_id[4] = psp2_dtype;
    console_id[5] = psp2_dtype >> 8;
    stw_be_p(console_id + 6, psp2_product_sub_code());
    if (psp2_dtype == 0x0101) {
        psp2_cp_dipsw(dipsw);
    }
    if (psp2_qaf_derive((const uint8_t *)nvs, nvs_len, (const uint8_t *)loader, loader_len,
                        (const uint8_t *)root, console_id, dipsw, psp2_qa_flags, &why)) {
        info_report("psp2: Qaf token accepted under the qaf-root key");
    } else {
        warn_report("psp2: no QA flags: %s", why);
    }
}

/* Syscon NVS 0x486, or 0xff (not set) when no image reaches that far. */
static uint8_t psp2_nvs_mc_emulation(void)
{
    g_autofree char *nvs = NULL;
    gsize nvs_len = 0;

    if (!syscon_nvs_path || !g_file_get_contents(syscon_nvs_path, &nvs, &nvs_len, NULL) ||
        nvs_len <= 0x486) {
        return 0xff;
    }
    return nvs[0x486];
}

static void psp2_build_kbl_param(uint8_t *b)
{
    memset(b, 0, 0x200);
    stw_le_p(b + 0x00, 1);                 /* version */
    stw_le_p(b + 0x02, 0x200);             /* size */
    stl_le_p(b + 0x04, psp2_fw_version);   /* fw_version */
    stl_le_p(b + 0x08, psp2_fw_version);   /* minimum firmware version (IdStorage SMI leaf) */
    /* +0x20: the QA flags, which Second Loader writes here and to keyring slot 0x50A. */
    memcpy(b + 0x20, psp2_qa_flags, PSP2_QA_FLAGS_SIZE);
    b[0x2d] |= 1;                          /* debug_flags[1] bit 0: verbose boot messages */
    /*
     * DIP switch area (+0x40): Second Loader copies it from Syscon scratch pad +0xe0,
     * where a DevKit's Communication Processor leaves it; other kits have no CP and
     * keep it zero, so SKBL applies its fallback switches instead.  A DevKit needs the
     * CP clock at +0x48: post_ss_mgr answers the Tool secure-clock query from it and
     * fails with 0x800f1329 while it is zero.  The CP area carries its own DIP
     * switches; claiming a CP without them boots in release mode.
     */
    if (psp2_dtype == 0x0101) {
        psp2_cp_dipsw(b + 0x40);
    }
    b[0x40 + (0xc4 >> 3)] |= 1 << (0xc4 & 7); /* dip switch 0xc4: UART debug output on */
    /* NSKBL selects 0x3fe00000 rather than 0x1fe00000 usable DRAM
     * through SCE_DIPSW_ENABLE_TOOL_PHYMEMPART, independently of +0x64. */
    if (!psp2_retail) {
        b[0x40 + (0xd2 >> 3)] |= 1 << (0xd2 & 7);
    }
    stl_le_p(b + 0x60, 0x40200000);        /* dram_base */
    stl_le_p(b + 0x64, (psp2_retail ? PSP2_RETAIL_DRAM_SIZE :
                        PSP2_DRAM_SIZE) - 2 * MiB);
    stl_le_p(b + 0x80, 0x40000000);        /* secure_kernel_enp_addr (handed to F00D, unused) */
    stl_le_p(b + 0x84, 0x8400);
    stl_le_p(b + 0x90, 0x40010000);        /* kprx_auth_sm_self_addr */
    stl_le_p(b + 0x94, 0x9c00);
    stl_le_p(b + 0x98, 0x40020000);        /* prog_rvk_srvk_addr */
    stl_le_p(b + 0x9c, 0x780);
    stw_le_p(b + 0xa0, 0x0100);            /* pscode: model */
    /*
     * Device type, read as a big-endian halfword: SceSblAIMgr inside SceSysmem
     * loads the word at +0xa0 and byte-swaps its upper half into
     * ksceSblAimgrGetProductCode(), then compares - 0x100 IsTest, 0x101 IsTool,
     * 0x102 IsDEX, 0x103..0x111 IsCEX.  The firmware is the 3.65 DevKit build, so 0x0101.
     * enso_ex's lv0 type-spoof patch uses the same stored constants and also
     * rewrites Cmep key slot 0x509, which is where the value comes from on
     * hardware; that slot is First Loader's and is in no dump.
     * Left at zero this reads as no console type at all, and
     * ksceSblAimgrIsGenuineVITA() answers false.
     */
    stw_le_p(b + 0xa2, psp2_dtype);        /* device type, -M psp2,kit=... */
    /*
     * The product sub code (+0xa4, big-endian): ksceSblAimgrIsGenuineDolce (sysmem.skprx
     * 0x8101f2bc) answers true where its bit 0x200 is set, and SceSysStateMgr then loads
     * psp2config_dolce. On retail the SKBL takes it from key slot 0x509 instead.
     */
    stw_be_p(b + 0xa4, psp2_product_sub_code());
    /*
     * hardware_info (vitasdk SceKblParam +0xd4) is the captured PDEL value in
     * PSP2_HARDWARE_INFO. Keep this and Syscon command 0x0005 on one constant.
     */
    /* What the boot chain copies out of Syscon, with the values a cold boot gives */
    /*
     * boot_flags (+0x30): Syscon NVS 0x4A0 (update mode), 0x481 (extra UART), -, 0x483 (safe
     * mode), 0x487, 0x486 (memory card emulation). 0xFF means not set, and a cold boot gives
     * FF FF 00 FF FF FF. Left at zero, ksceSysrootIsSafeMode
     * (+0x33 != 0xFF) and ksceSysrootIsUpdateMode (+0x30) both answer true, and psp2config
     * spawns os0:ue/safemode.self instead of the shell. The extra UART flag stays set (0x00), a
     * debug choice like dip switch 0xc4: SceSysmem reads it (0x81018e34, through
     * SceSysrootForKernel_AE7A8F1D), and a boot with 0xFF printed nothing after the NSKBL-stage
     * modules.
     */
    static const uint8_t boot_flags[] = { 0xff, 0x00, 0x00, 0xff, 0xff, 0xff };
    memcpy(b + 0x30, boot_flags, sizeof(boot_flags));
    /*
     * The memory card emulation flag is the one the NVS image decides, as on hardware: with
     * bit 0 clear ksceSysrootIsNonRemovableCardMode answers true and SceIofilemgr mounts ux0:
     * from the eMMC's int-lp-ign-userext partition instead of the memory card's.
     */
    b[0x35] = psp2_nvs_mc_emulation();
    stl_le_p(b + 0xa8, 0x1d3a5b7f);        /* __stack_chk_guard, re-exported by SceSysmem */
    stl_le_p(b + 0xc0, 0x00000010);        /* sleep factor */
    stl_le_p(b + 0xc4, 0x0000ff14);        /* wakeup factor: cold boot */
    stl_le_p(b + 0xc8, psp2_vte1000 ? 0x60 : 0x40); /* USB info: 0x60 on a PS TV */
    stl_le_p(b + 0xcc, 0x74ffbfff);        /* controls: no button held */
    stl_le_p(b + 0xd4, psp2_hardware_info());
    /* power info: started by the power button, no charger; a PS TV runs on its adapter */
    stl_le_p(b + 0xd8, psp2_vte1000 ? 0x0000000c : 0x00000004);
    stl_le_p(b + 0xe8, psp2_hardware_info2());
    stl_le_p(b + 0xfc, 0xcbac03aa);        /* magic */
}

/*
 * Second Loader's per-boot work, as a reset handler so that a Syscon reset edge
 * (suspend, soft or cold reset) runs the same chain as a cold boot: First Loader
 * (the Cmep boot ROM, in no dump: psp2-maika's handoff), Second Loader (its Cmep
 * image is in the dump, but the keys it needs come from First Loader), then the
 * genuine SKBL from its reset vector.  Second Loader copies scratch word 0x0c into
 * KBL param +0xd0 (0x00801fc0) and the wakeup factor into +0xc4, and leaves the
 * handoff copy in SPAD32K at 0x1f000100 (the boot alias at 0x100) and the secure
 * DRAM copy at 0x40073570.  SKBL alone decides between cold boot and resume
 * (0x40021d86) and installs its own trampoline at 0x1f000000.  ROM blobs (SKBL
 * segments) are rewritten by rom_reset before this handler runs.
 */
static void psp2_write_skbl_pieces(void);

static void psp2_second_loader_reset(void *opaque)
{
    uint8_t b[0x200], saved[0x200], vectors[0x100], tz[0x1000];
    uint32_t context_pa, wakeup_factor;
    bool resume;

    psp2_syscon_boot_state(&context_pa, &wakeup_factor);
    /* The Vita OS boots again after a reset from Linux: its barrier needs the rule. */
    psp2_tb_progress_set(true);
    if (psp2_maika_dev && cmep_firmware) {
        psp2_maika_apply_first_loader_handoff(psp2_maika_dev,
            bswap16(psp2_dtype), psp2_qa_flags, MACHINE(opaque)->ram_size,
            psp2_fw_version);
    }
    /*
     * Second Loader (3.65 at 0x00801c36, wiki "Second Loader" 4.6 and
     * 4.12): a resume boot, wakeup factor bit 7 with the TrustZone magic
     * 0x9e3199b7 present, keeps secure DRAM, copies the ARM reset vectors SKBL
     * left at 0x40000000 to 0x1f000000, rebuilds the KBL param with
     * boot_type_indicator_1 (+0x6c) bit 17 set, +0xe0 cleared and +0x4c taken
     * from the copy it saved at 0x4001fd00 on the cold boot.  SKBL's entry
     * (0x400202dc) requires that +0x6c bit before it restores its own .data
     * from the copy at 0x40057470; a cold-boot param there makes it re-seed
     * its heap cookie and the resumed SceSysmem panics on the first
     * allocation.  Without the magic it falls back to a cold boot, which
     * reloads kernel_boot_loader.self and saves the param to 0x4001fd00.
     */
    resume = (wakeup_factor & 0x80) && context_pa;
    address_space_read(&address_space_memory, 0x40000000, MEMTXATTRS_UNSPECIFIED,
                       tz, sizeof(tz));
    address_space_read(&address_space_memory, 0x4001fd00, MEMTXATTRS_UNSPECIFIED,
                       saved, sizeof(saved));
    if (resume) {
        unsigned magic_at = sizeof(tz);

        for (unsigned off = 0; off + 4 <= sizeof(tz); off += 4) {
            if (ldl_le_p(tz + off) == 0x9e3199b7) {
                magic_at = off;
                break;
            }
        }
        if (ldl_le_p(tz) != 0xe59ff018 || magic_at != 0xa0) {
            resume = false;
        }
    }
    memcpy(b, psp2_kbl_param_template, sizeof(b));
    stl_le_p(b + 0xc4, wakeup_factor);
    stl_le_p(b + 0xd0, context_pa);
    if (resume) {
        memcpy(vectors, tz, sizeof(vectors));
        address_space_write(&address_space_memory, 0x00000000, MEMTXATTRS_UNSPECIFIED,
                            vectors, sizeof(vectors));
        stl_le_p(b + 0x6c, ldl_le_p(b + 0x6c) | 0x20000);
        stl_le_p(b + 0xe0, 0);
        if (ldl_le_p(saved + 0xfc) == 0xcbac03aa) {
            stl_le_p(b + 0x4c, ldl_le_p(saved + 0x4c));
        }
    } else {
        psp2_write_skbl_pieces();
    }
    address_space_write(&address_space_memory, 0x00000100, MEMTXATTRS_UNSPECIFIED,
                        b, sizeof(b));
    if (!resume) {
        address_space_write(&address_space_memory, 0x40073570, MEMTXATTRS_UNSPECIFIED,
                            b, sizeof(b));
        address_space_write(&address_space_memory, 0x4001fd00, MEMTXATTRS_UNSPECIFIED,
                            b, sizeof(b));
    }
    if (resume) {
        /* The loaders and the SKBL run their corelock barriers again. */
        psp2_mttcg_restart_prefix();
    }
}

bool psp2_resetting_vita_only;
static bool psp2_vita_reset_pending;
static bool psp2_vita_unpowered;

void psp2_vita_power(bool on)
{
    psp2_vita_unpowered = !on;
    psp2_vita_reset_pending = true;
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

bool psp2_vita_powered(void)
{
    return !psp2_vita_unpowered;
}

/*
 * A reset psp2_vita_power() asked for resets the Vita side only (the CP board
 * passes it by); any other reset, such as system_reset, is the whole DevKit
 * powering up, with the Vita on.  Without power the Vita's cores stay off.
 */
static void psp2_machine_reset(MachineState *machine, ResetType type)
{
    CPUState *cs;

    psp2_resetting_vita_only = psp2_vita_reset_pending && type == RESET_TYPE_COLD;
    psp2_vita_reset_pending = false;
    if (!psp2_resetting_vita_only) {
        psp2_vita_unpowered = false;
    }
    if (psp2_resetting_vita_only && psp2_vita_unpowered) {
        /*
         * Without power the DRAM loses its contents (a suspend keeps it in
         * self-refresh and never gets here).  Left over, the SKBL corelock
         * word at 0x40057404 still reads held on the next cold boot, and
         * cores 1-3 wait on it forever.
         */
        memset(memory_region_get_ram_ptr(machine->ram), 0,
               memory_region_size(machine->ram));
        queue_tb_flush(first_cpu);
    }
    qemu_devices_reset(type);
    psp2_resetting_vita_only = false;
    if (psp2_vita_unpowered) {
        CPU_FOREACH(cs) {
            if (cs->cpu_index < PSP2_NCPUS) {
                /* as arm_set_cpu_power_state(): arm_cpu_has_work() asserts the pair */
                ARM_CPU(cs)->power_state = PSCI_OFF;
                ARM_CPU(cs)->env.halt_reason = HALT_PSCI;
                cs->halted = 1;
            }
        }
    }
}

static void psp2_cpu_reset(void *opaque)
{
    ARMCPU *cpu = opaque;
    CPUARMState *env = &cpu->env;

    cpu_reset(CPU(cpu));

    if (skbl_prefix) {
        /* Real ARM reset enters Secure SVC with the MMU off through the vector
         * copied into scratch RAM by Second Loader. SKBL later installs its
         * own MVBAR table; this reset value only makes the pre-install state
         * well-defined. */
        env->cp15.mvbar = PSP2_MONITOR_STUB;
        cpu_set_pc(CPU(cpu), 0);
        return;
    }

    /* SBL hands NSKBL a non-secure CPU with VFP/NEON usable and a monitor behind SMC. */
    /* non-secure, FIQs to monitor mode as SKBL leaves it (NSKBL never sets up an FIQ stack) */
    env->cp15.scr_el3 |= SCR_NS | SCR_FIQ | SCR_AW | SCR_FW;
    env->cp15.mvbar = PSP2_MONITOR_STUB;
    env->cp15.nsacr |= 3u << 10;                    /* cp10, cp11 usable from non-secure */
    env->cp15.cpacr_el1 |= 0x00F00000;             /* cp10, cp11 full access */
    env->vfp.xregs[ARM_VFP_FPEXC] = 1u << 30;      /* FPEXC.EN */
    cpu_set_pc(CPU(cpu), PSP2_NSBL_BASE);
}

/*
 * The Cortex-A9 CoreSight debug blocks, one per core 0x2000 apart from 0xE3310000 (the PMU in
 * the page after each, not modelled). Only the external view a sampler needs: DBGPCSR, the
 * identification registers and DBGAUTHSTATUS. DBGPCSR is "a recent PC" of its core, the
 * instruction's address plus 8 in ARM state and plus 4 with bit 0 set in Thumb state, and
 * 0xFFFFFFFF while the core is in the secure world (secure non-invasive debug disabled).
 *
 * A running vCPU's env->regs[15] is only written on unchained TB exits, so another thread
 * reading it can see a PC from long ago. A read instead returns the PC the core had at the
 * previous read and queues work on it: the work runs after the core leaves its TB with an
 * exact PC, a sampling period behind, which is what a sampler polling at a fixed rate sees.
 */
#define PSP2_DBG_BASE        0xE3310000
#define PSP2_DBG_STRIDE      0x2000
#define PSP2_DBGPCSR_IDLE    0xFFFFFFFFu
/* Non-secure invasive and non-invasive debug enabled, secure both implemented but disabled. */
#define PSP2_DBGAUTHSTATUS   0xAF

static uint32_t psp2_dbg_pcsr[PSP2_NCPUS];
static bool psp2_dbg_pending[PSP2_NCPUS];

static void psp2_dbg_sample(CPUState *cs, run_on_cpu_data data)
{
    CPUARMState *env = &ARM_CPU(cs)->env;
    uint32_t pc = env->regs[15];

    qatomic_set(&psp2_dbg_pcsr[cs->cpu_index],
                arm_is_secure(env) ? PSP2_DBGPCSR_IDLE : env->thumb ? (pc + 4) | 1 : pc + 8);
    qatomic_set(&psp2_dbg_pending[cs->cpu_index], false);
}

static uint64_t psp2_dbg_read(void *opaque, hwaddr addr, unsigned size)
{
    unsigned n = addr / PSP2_DBG_STRIDE;
    hwaddr offset = addr % PSP2_DBG_STRIDE;
    CPUState *cs = qemu_get_cpu(n);
    static const uint8_t cidr[4] = { 0x0d, 0x90, 0x05, 0xb1 };  /* a CoreSight component */

    if (!cs || offset >= 0x1000) {
        return 0;
    }
    switch (offset) {
    case 0x000:     /* DBGDIDR */
        return ARM_CPU(cs)->isar.dbgdidr;
    case 0x084: {   /* DBGPCSR */
        uint32_t value = qatomic_read(&psp2_dbg_pcsr[n]);

        if (!qatomic_xchg(&psp2_dbg_pending[n], true)) {
            async_run_on_cpu(cs, psp2_dbg_sample, RUN_ON_CPU_NULL);
        }
        return value;
    }
    case 0xfb4:     /* DBGLSR: lock implemented, locked */
        return 3;
    case 0xfb8:
        return PSP2_DBGAUTHSTATUS;
    case 0xff0 ... 0xffc:
        return cidr[(offset - 0xff0) / 4];
    default:
        return 0;
    }
}

static void psp2_dbg_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
}

static const MemoryRegionOps psp2_dbg_ops = {
    .read = psp2_dbg_read,
    .write = psp2_dbg_write,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void psp2_add_coresight(MemoryRegion *sysmem)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    for (unsigned n = 0; n < PSP2_NCPUS; n++) {
        psp2_dbg_pcsr[n] = PSP2_DBGPCSR_IDLE;
    }
    memory_region_init_io(mr, NULL, &psp2_dbg_ops, NULL, "psp2.coresight-debug",
                          PSP2_NCPUS * PSP2_DBG_STRIDE);
    memory_region_add_subregion(sysmem, PSP2_DBG_BASE, mr);
}

/*
 * The Performance Analyzer (ScePfmReg, 0xE50D0000, interrupt 0xF4), driven
 * by ScePamgr. Modelled from pamgr's use of it and from what SceRazorHud's decoder reads out of
 * the trace (0x81008ffc, 0x81008680), nothing from hardware:
 *   +0x80       1 starts and 0 stops collection (+0x1100 does the same for a capture)
 *   +0x84       status: bit 0 running, bit 1 the buffer holds trace data, bit 2 it filled up;
 *               pamgr's start and stop poll it and sceKernelPaGetTraceBufferStatus returns it
 *   +0x88/+0x8c 64-bit timebase, sceKernelPaGetTimebaseFrequency's 333 MHz; every pamgr
 *               timeout counts on it
 *   +0x1080     trace selection, bit 3 the GPU trace
 *   +0x1084     trace buffer (physical), +0x1088 write pointer, +0x108c size
 *   +0x1140+4n / +0x1150+4n  GPU core n's counter selects (_sceKernelPaAddGpuTraceByKey)
 *   +0x1194     low half: the GPU sample period in timebase ticks
 *   +0x10bc     bit 0 "claimed", set by pamgr's init
 *
 * With the GPU trace selected, collection writes one sample per period into the buffer in
 * 128-byte blocks: a u16 sequence number, seven u16 entry tags (high byte the type, 0x61 a GPU
 * sample, low byte the entry's index within its sample) and seven 16-byte entries. A sample's
 * first entry holds the 48-bit timebase at the start of its period and the first five
 * counters, each further entry eight more: every core's counters in turn, the +0x1140
 * selects' bits from low to high, then the +0x1150 selects'. A counter counts GPU clocks (at the
 * rate BaseClk +0x10 selects, psp2_pervasive_gpu_hz) in the
 * period. The selects Razor uses for job intervals are modelled: +0x1150 bit 24 counts the TA
 * (vertex) busy, bit 25 the 3D (fragment) busy, bit 26 the firmware busy, which stays 0. The
 * TA runs on core 0 and a render on every core; the others count 0. A full buffer stops the
 * writes; the write pointer stays at its end.
 */
#define PSP2_PA_BASE         0xE50D0000
#define PSP2_PA_SIZE         0x2000
#define PSP2_PA_TIMEBASE_MHZ 333
#define PSP2_PA_STATUS_RUNNING 1
#define PSP2_PA_STATUS_DATA    2
#define PSP2_PA_STATUS_FULL    4
#define PSP2_PA_GPU_TRACE    8
#define PSP2_PA_ENTRY_GPU    0x61
#define PSP2_PA_GPU_CORES    4

static uint32_t psp2_pa_regs[PSP2_PA_SIZE / 4];
static QEMUTimer *psp2_pa_timer;
static QemuMutex psp2_pa_lock;
/* What the SGX is busy with (psp2_pa_gpu_busy), and the busy time in the current period. */
static bool psp2_pa_busy[2];
static int64_t psp2_pa_busy_since[2], psp2_pa_busy_ns[2], psp2_pa_period_start;
static uint8_t psp2_pa_block[128];
static unsigned psp2_pa_entries;
static uint16_t psp2_pa_sequence;

static uint64_t psp2_pa_timebase(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), PSP2_PA_TIMEBASE_MHZ, 1000);
}

static bool psp2_pa_gpu_tracing(void)
{
    return (psp2_pa_regs[0x80 / 4] & 1) && (psp2_pa_regs[0x1080 / 4] & PSP2_PA_GPU_TRACE);
}

static int64_t psp2_pa_period_ns(void)
{
    return MAX(psp2_pa_regs[0x1194 / 4] & 0xffff, 0x20) * 1000 / PSP2_PA_TIMEBASE_MHZ;
}

void psp2_pa_gpu_busy(unsigned unit, bool busy)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    QEMU_LOCK_GUARD(&psp2_pa_lock);
    if (psp2_pa_busy[unit] == busy) {
        return;
    }
    if (busy) {
        psp2_pa_busy_since[unit] = now;
    } else {
        psp2_pa_busy_ns[unit] += now - MAX(psp2_pa_busy_since[unit], psp2_pa_period_start);
    }
    psp2_pa_busy[unit] = busy;
}

/* Write the block out once its seven entries are used, or at the end with what it holds. */
static void psp2_pa_flush(bool partial)
{
    uint32_t base = psp2_pa_regs[0x1084 / 4], *wp = &psp2_pa_regs[0x1088 / 4];

    if (!psp2_pa_entries || (psp2_pa_entries < 7 && !partial)) {
        return;
    }
    if (*wp - base + sizeof(psp2_pa_block) > psp2_pa_regs[0x108c / 4]) {
        psp2_pa_regs[0x84 / 4] |= PSP2_PA_STATUS_FULL;
    } else {
        stw_le_p(psp2_pa_block, psp2_pa_sequence++);
        address_space_write(&address_space_memory, *wp, MEMTXATTRS_UNSPECIFIED, psp2_pa_block,
                            sizeof(psp2_pa_block));
        *wp += sizeof(psp2_pa_block);
        psp2_pa_regs[0x84 / 4] |= PSP2_PA_STATUS_DATA;
    }
    memset(psp2_pa_block, 0, sizeof(psp2_pa_block));
    psp2_pa_entries = 0;
}

static void psp2_pa_entry(uint8_t index, const uint8_t *entry)
{
    stw_le_p(psp2_pa_block + 2 + psp2_pa_entries * 2, PSP2_PA_ENTRY_GPU << 8 | index);
    memcpy(psp2_pa_block + 16 + psp2_pa_entries * 16, entry, 16);
    psp2_pa_entries++;
    psp2_pa_flush(false);
}

/* One GPU sample: the counters of the period that started at @start (timebase ticks). */
static void psp2_pa_sample(uint64_t start, const int64_t *busy_ns)
{
    uint16_t counters[PSP2_PA_GPU_CORES * 64];
    uint32_t gpu_hz = psp2_pervasive_gpu_hz();
    unsigned n = 0;
    uint8_t entry[16] = { 0 };

    for (unsigned core = 0; core < PSP2_PA_GPU_CORES; core++) {
        uint64_t selects = psp2_pa_regs[0x1140 / 4 + core] |
                           (uint64_t)psp2_pa_regs[0x1150 / 4 + core] << 32;

        for (unsigned bit = 0; bit < 64; bit++) {
            int64_t ns = 0;

            if (!(selects >> bit & 1)) {
                continue;
            }
            if (bit == 32 + 24 && core == 0) {
                ns = busy_ns[PSP2_PA_GPU_TA];
            } else if (bit == 32 + 25) {
                ns = busy_ns[PSP2_PA_GPU_3D];
            }
            counters[n++] = MIN(muldiv64(ns, gpu_hz, NANOSECONDS_PER_SECOND), 0xffff);
        }
    }
    stl_le_p(entry, start);
    stw_le_p(entry + 4, start >> 32);
    for (unsigned i = 0; i < 5; i++) {
        stw_le_p(entry + 6 + i * 2, i < n ? counters[i] : 0);
    }
    psp2_pa_entry(0, entry);
    for (unsigned i = 5, index = 1; i < n; i += 8, index++) {
        memset(entry, 0, sizeof(entry));
        for (unsigned j = 0; j < 8 && i + j < n; j++) {
            stw_le_p(entry + j * 2, counters[i + j]);
        }
        psp2_pa_entry(index, entry);
    }
}

/* The end of a sample period: sample it and start the next. */
static void psp2_pa_tick(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), busy_ns[2];
    uint64_t start;

    if (!psp2_pa_gpu_tracing()) {
        return;
    }
    WITH_QEMU_LOCK_GUARD(&psp2_pa_lock) {
        for (unsigned unit = 0; unit < 2; unit++) {
            busy_ns[unit] = psp2_pa_busy_ns[unit];
            if (psp2_pa_busy[unit]) {
                busy_ns[unit] += now - MAX(psp2_pa_busy_since[unit], psp2_pa_period_start);
            }
            psp2_pa_busy_ns[unit] = 0;
        }
        start = muldiv64(psp2_pa_period_start, PSP2_PA_TIMEBASE_MHZ, 1000);
        psp2_pa_period_start = now;
    }
    if (!(psp2_pa_regs[0x84 / 4] & PSP2_PA_STATUS_FULL)) {
        psp2_pa_sample(start, busy_ns);
    }
    timer_mod(psp2_pa_timer, now + psp2_pa_period_ns());
}

static uint64_t psp2_pa_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr) {
    case 0x84:
        return psp2_pa_regs[0x84 / 4] |
               ((psp2_pa_regs[0x80 / 4] | psp2_pa_regs[0x1100 / 4]) & PSP2_PA_STATUS_RUNNING);
    case 0x88:
        return (uint32_t)psp2_pa_timebase();
    case 0x8c:
        return psp2_pa_timebase() >> 32;
    default:
        return psp2_pa_regs[addr / 4];
    }
}

static void psp2_pa_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    bool was_tracing = psp2_pa_gpu_tracing();

    qemu_log_mask(LOG_UNIMP, "psp2.pa: write +0x%04" HWADDR_PRIx " = 0x%08" PRIx64 "\n",
                  addr, value);
    switch (addr) {
    case 0x84:
        return;
    case 0x1084:
        /* A new trace buffer starts out empty. */
        psp2_pa_regs[0x84 / 4] &= ~(PSP2_PA_STATUS_DATA | PSP2_PA_STATUS_FULL);
        psp2_pa_entries = 0;
        memset(psp2_pa_block, 0, sizeof(psp2_pa_block));
        break;
    }
    psp2_pa_regs[addr / 4] = value;
    if (!was_tracing && psp2_pa_gpu_tracing()) {
        WITH_QEMU_LOCK_GUARD(&psp2_pa_lock) {
            psp2_pa_period_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            psp2_pa_busy_ns[0] = psp2_pa_busy_ns[1] = 0;
        }
        timer_mod(psp2_pa_timer, psp2_pa_period_start + psp2_pa_period_ns());
    } else if (was_tracing && !psp2_pa_gpu_tracing()) {
        timer_del(psp2_pa_timer);
        psp2_pa_flush(true);
    }
}

static const MemoryRegionOps psp2_pa_ops = {
    .read = psp2_pa_read,
    .write = psp2_pa_write,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* A reset clears the block: pamgr's init refuses a PA that still reads claimed (+0x10bc). */
static void psp2_pa_reset(void *opaque)
{
    timer_del(psp2_pa_timer);
    memset(psp2_pa_regs, 0, sizeof(psp2_pa_regs));
    memset(psp2_pa_block, 0, sizeof(psp2_pa_block));
    psp2_pa_entries = 0;
    psp2_pa_sequence = 0;
}

static void psp2_add_pa(MemoryRegion *sysmem)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    qemu_mutex_init(&psp2_pa_lock);
    psp2_pa_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_pa_tick, NULL);
    qemu_register_reset(psp2_pa_reset, NULL);
    memory_region_init_io(mr, NULL, &psp2_pa_ops, NULL, "psp2.pa", PSP2_PA_SIZE);
    memory_region_add_subregion(sysmem, PSP2_PA_BASE, mr);
}

static void psp2_add_sdhci(hwaddr base, qemu_irq irq, DriveInfo *dinfo,
                           bool emmc, bool robin)
{
    DeviceState *dev = qdev_new(TYPE_SYSBUS_SDHCI);

    qdev_prop_set_uint8(dev, "sd-spec-version", 2);
    /*
     * NSKBL powers the eMMC slot at 1.8V (PWRCON = 0x0b); the SDHCI model drops SD bus power
     * (and every command with it) unless the capabilities advertise that voltage, so claim
     * 3.3V/3.0V/1.8V (bits 24..26).
     */
    qdev_prop_set_uint64(dev, "capareg", 0x6fec0080);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, irq);

    if (dinfo || robin) {
        DeviceState *card = qdev_new(robin ? TYPE_PSP2_ROBIN :
                                    (emmc ? TYPE_EMMC : TYPE_SD_CARD));
        if (dinfo) {
            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(dinfo),
                                    &error_fatal);
        }
        if (robin && robin_bt) {
            Chardev *chr = qemu_chr_find(robin_bt);

            if (!chr) {
                error_report("psp2: robin-bt: no chardev '%s'", robin_bt);
                exit(1);
            }
            qdev_prop_set_chr(card, "bt-hci", chr);
        }
        qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"), &error_fatal);
        if (robin) {
            qdev_connect_gpio_out_named(card, "sdio-irq", 0,
                                        qdev_get_gpio_in_named(dev, "card-irq", 0));
        }
    }
}


/* Cortex-A9 Preload Engine User Accessibility Register.  SKBL clears it on
 * every core before enabling caches.  The preload engine is only a cache
 * performance hint, so a timing-independent emulator may implement it as
 * read-as-zero/write-ignore. */
static const ARMCPRegInfo psp2_cp_reginfo[] = {
    { .name = "PLEUAR", .cp = 15, .opc1 = 0, .crn = 11, .crm = 1,
      .opc2 = 0, .access = PL1_RW, .type = ARM_CP_NOP },
    { .name = "PLECNR", .cp = 15, .opc1 = 0, .crn = 11, .crm = 2,
      .opc2 = 1, .access = PL1_RW, .type = ARM_CP_NOP },
    { .name = "PLECR", .cp = 15, .opc1 = 0, .crn = 11, .crm = 3,
      .opc2 = 2, .access = PL1_RW, .type = ARM_CP_NOP },
    { .name = "PLEIDR", .cp = 15, .opc1 = 0, .crn = 11, .crm = 0,
      .opc2 = 2, .access = PL1_R, .type = ARM_CP_CONST,
      .resetvalue = 0 },
};

/*
 * The decrypted kernel_boot_loader.self segments, written by the Second Loader
 * stand-in on a cold boot only: a resume boot keeps the resident SKBL. The
 * N-th loadable program header of the original SELF (skbl-self, whose headers
 * are plaintext) places segNN; the layout differs between firmware versions
 * (the data segment starts at 0x40057400 on 3.65, at 0x40057100 on 3.60).
 */
#define PSP2_SKBL_PIECES 4

typedef struct Psp2SkblPiece {
    hwaddr pa;
    GBytes *data;
} Psp2SkblPiece;

static Psp2SkblPiece psp2_skbl_pieces[PSP2_SKBL_PIECES];
static unsigned psp2_skbl_piece_count;

static void psp2_read_skbl_pieces(void)
{
    g_autofree char *self = NULL;
    gsize len = 0;
    g_autoptr(GError) error = NULL;
    uint64_t elf, phdr;
    unsigned phnum;

    if (!skbl_self || !g_file_get_contents(skbl_self, &self, &len, &error)) {
        error_report("psp2: skbl needs skbl-self, the original kernel_boot_loader.self: %s",
                     error ? error->message : "not given");
        exit(1);
    }
    /* The SCE header gives the ELF header's and the program headers' offsets. */
    elf = len >= 0x50 ? ldq_le_p(self + 0x40) : 0;
    phdr = len >= 0x50 ? ldq_le_p(self + 0x48) : 0;
    if (len < 0x50 || memcmp(self, "SCE\0", 4) || elf > len - 0x34 ||
        memcmp(self + elf, "\x7f" "ELF", 4) || phdr > len) {
        error_report("psp2: skbl-self '%s' is not a SELF with an ELF header", skbl_self);
        exit(1);
    }
    /* The application info (+0x38): its version (+0x10) is the firmware's, 0x36000000000 for
     * 3.60's SKBL. */
    if (!psp2_fw_version_set) {
        const uint64_t info = ldq_le_p(self + 0x38);

        if (info > len - 0x18 || !(ldq_le_p(self + info + 0x10) >> 16)) {
            error_report("psp2: skbl-self '%s' has no application info version", skbl_self);
            exit(1);
        }
        psp2_fw_version = ldq_le_p(self + info + 0x10) >> 16;
    }
    phnum = lduw_le_p(self + elf + 0x2c);
    if (phnum > (len - phdr) / 0x20) {
        error_report("psp2: skbl-self '%s': program headers out of range", skbl_self);
        exit(1);
    }
    for (unsigned i = 0; i < phnum; i++) {
        const char *ph = self + phdr + i * 0x20;
        const uint32_t filesz = ldl_le_p(ph + 0x10);
        g_autofree char *path = NULL;
        g_autoptr(GMappedFile) file = NULL;
        Psp2SkblPiece *piece;

        if (ldl_le_p(ph) != 1) {        /* PT_LOAD only */
            continue;
        }
        if (psp2_skbl_piece_count == PSP2_SKBL_PIECES) {
            error_report("psp2: skbl-self '%s' has more than %u loadable segments",
                         skbl_self, PSP2_SKBL_PIECES);
            exit(1);
        }
        piece = &psp2_skbl_pieces[psp2_skbl_piece_count];
        path = g_strdup_printf("%s.seg%02u", skbl_prefix, psp2_skbl_piece_count);
        file = g_mapped_file_new(path, false, &error);
        if (!file || g_mapped_file_get_length(file) != filesz) {
            error_report("psp2: cannot load SKBL segment '%s': %s", path,
                         error ? error->message : "its size is not the SELF's");
            exit(1);
        }
        piece->pa = ldl_le_p(ph + 0x0c);
        piece->data = g_mapped_file_get_bytes(file);
        psp2_skbl_piece_count++;
    }
    if (psp2_skbl_piece_count != PSP2_SKBL_PIECES) {
        error_report("psp2: skbl-self '%s' has %u loadable segments, not %u", skbl_self,
                     psp2_skbl_piece_count, PSP2_SKBL_PIECES);
        exit(1);
    }
}

static void psp2_write_skbl_pieces(void)
{
    for (unsigned i = 0; i < psp2_skbl_piece_count; i++) {
        Psp2SkblPiece *piece = &psp2_skbl_pieces[i];
        gsize len;
        const void *data = g_bytes_get_data(piece->data, &len);

        address_space_write(&address_space_memory, piece->pa, MEMTXATTRS_UNSPECIFIED,
                            data, len);
    }
}

static ssize_t psp2_load_secure_blob(const char *what, const char *path,
                                     hwaddr pa, hwaddr max)
{
    ssize_t size = load_image_targphys(path, pa, max, NULL);

    if (size < 0) {
        error_report("psp2: cannot load %s '%s'", what, path);
        exit(1);
    }
    return size;
}

static void psp2_init(MachineState *machine)
{
    DeviceState *cmep;
    Psp2Maika *maika;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *lowram = g_new(MemoryRegion, 1);
    MemoryRegion *sram = g_new(MemoryRegion, 1);
    MemoryRegion *spad32 = g_new(MemoryRegion, 1);
    MemoryRegion *spad128 = g_new(MemoryRegion, 1);
    DeviceState *mpcore, *dev;
    DeviceState *debug_sdio[2];
    qemu_irq pic[PSP2_GIC_EXT_IRQS];
    uint8_t kbl_param[0x200];
    int n;

    psp2_derive_qa_flags();
    if (skbl_prefix) {
        /* Before the keyring handoff and the KBL param, which take the firmware's version. */
        psp2_read_skbl_pieces();
    }
    /*
     * The firmware's core barriers and spinlocks need TCG's psp2 rules (serialized
     * turns out of the Secure world, waiting WFEs, the SEV progress rule and an
     * exclusive monitor), before the CPUs exist.
     */
    if (tcg_enabled()) {
        psp2_tcg_rules_enable();
    }
    if (machine->smp.cpus != PSP2_NCPUS) {
        error_report("psp2: this machine has exactly %d CPUs (use -smp %d)", PSP2_NCPUS, PSP2_NCPUS);
        exit(1);
    }
    if (!machine->firmware && !skbl_prefix) {
        error_report("psp2: -bios nsbl.bin or -M psp2,skbl=<kernel_boot_loader.self prefix> is required");
        exit(1);
    }

    /* Memory */
    uint64_t expected_ram = psp2_retail ? PSP2_RETAIL_DRAM_SIZE :
                                         PSP2_DRAM_SIZE;

    if (machine->ram_size != expected_ram) {
        error_report("psp2: %s requires %" PRIu64 " MiB RAM",
                     psp2_model_name(),
                     expected_ram / MiB);
        exit(1);
    }
    if (psp2_retail && (psp2_dtype != 0x0301 || drive_get(IF_SD, 0, 3) ||
                        cp_usb || (usb_host && usb_bus != 2))) {
        error_report("psp2: %s requires retail identity and has no "
                     "CP board or mini-USB port; use usb-bus=2", psp2_model_name());
        exit(1);
    }
    memory_region_add_subregion(sysmem, PSP2_DRAM_BASE, machine->ram);
    memory_region_init_ram(lowram, NULL, "psp2.lowram", PSP2_LOWRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0, lowram);
    memory_region_init_ram(sram, NULL, "psp2.sram", PSP2_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, PSP2_SRAM_BASE, sram);
    memory_region_init_alias(spad32, NULL, "psp2.spad32", lowram, 0,
                             PSP2_SPAD32_SIZE);
    memory_region_add_subregion(sysmem, PSP2_SPAD32_BASE, spad32);
    memory_region_init_ram(spad128, NULL, "psp2.spad128", PSP2_SPAD128_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, PSP2_SPAD128_BASE, spad128);
    {
        MemoryRegion *vram = g_new(MemoryRegion, 1);
        memory_region_init_ram(vram, NULL, "psp2.vram", PSP2_VRAM_SIZE, &error_fatal);
        memory_region_add_subregion(sysmem, PSP2_VRAM_BASE, vram);
    }

    /* Instructions a Cortex-A9 still runs from its fetch pipeline after an SCTLR
     * write without an ISB; the SKBL resume trampoline needs five. */
    psp2_sctlr_prefetch_insns = 8;
    /* CPUs: four Cortex-A9, EL3 kept so SMC has somewhere to go, periphbase 0x1A000000 */
    for (n = 0; n < PSP2_NCPUS; n++) {
        Object *cpuobj = object_new(machine->cpu_type);

        object_property_set_int(cpuobj, "reset-cbar", PSP2_MPCORE_BASE, &error_abort);
        /*
         * The Vita's cores are Cortex-A9 r2p10, MIDR and REVIDR 0x412FC09A (wiki Main
         * Processor); QEMU's cortex-a9 is r0p0. Linux takes the global timer only from r2p0.
         */
        object_property_set_uint(cpuobj, "midr", 0x412fc09a, &error_abort);
        ARM_CPU(cpuobj)->revidr = 0x412fc09a;
        qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
        define_arm_cp_regs(ARM_CPU(cpuobj), psp2_cp_reginfo);
        qemu_register_reset(psp2_cpu_reset, ARM_CPU(cpuobj));
    }

    mpcore = qdev_new(TYPE_A9MPCORE_PRIV);
    qdev_prop_set_uint32(mpcore, "num-cpu", PSP2_NCPUS);
    qdev_prop_set_uint32(mpcore, "num-irq", PSP2_GIC_EXT_IRQS + GIC_INTERNAL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(mpcore), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(mpcore), 0, PSP2_MPCORE_BASE);
    for (n = 0; n < PSP2_GIC_EXT_IRQS; n++) {
        pic[n] = qdev_get_gpio_in(mpcore, n);
    }
    for (n = 0; n < PSP2_NCPUS; n++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(n));

        sysbus_connect_irq(SYS_BUS_DEVICE(mpcore), n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(mpcore), n + PSP2_NCPUS, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
    }

    /* PL310 L2 cache controller */
    dev = qdev_new("l2x0");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, PSP2_L2CC_BASE);

    /* Peripheral space: unknown registers read as zero and are logged with -d unimp */
    create_unimplemented_device("psp2.mmio", PSP2_MMIO_BASE, PSP2_MMIO_SIZE);

    psp2_add_secmon(sysmem);
    psp2_add_vfpint(pic);
    psp2_add_coresight(sysmem);
    psp2_add_pa(sysmem);
    psp2_add_io(sysmem, pic, syscon_nvs_path, syscon_input, syscon_touch,
                psp2_dtype == 0x0101, !psp2_retail);
    psp2_add_udcs(sysmem, pic);
    if (usb_host || usb_ip) {
        unsigned ip_bus = usb_ip_bus ? usb_ip_bus : usb_bus;
        Chardev *chr = NULL;

        if (usb_host && usb_ip && ip_bus == usb_bus) {
            error_report("psp2: usb-host and usb-ip both take the far end of the "
                         "same USB cable; put usb-ip on the other port with usb-ip-bus");
            exit(1);
        }
        if (usb_host) {
            chr = qemu_chr_find(usb_host);
            if (!chr) {
                error_report("psp2: usb-host names no chardev '%s'", usb_host);
                exit(1);
            }
        }
        /*
         * Bus 1 by default: SceDbgUsb, DfMgr's USB transport for host0:, runs there.
         * Bus 2 is the multi-connector that SceUdcd and Linux's vita-udc drive.
         * With both hosts, DECI keeps its port and USB/IP takes the other one.
         */
        if (usb_host && usb_ip) {
            psp2_add_usb_host(usb_bus, chr, NULL);
            psp2_add_usb_host(ip_bus, NULL, usb_ip);
        } else {
            psp2_add_usb_host(usb_ip ? ip_bus : usb_bus, chr, usb_ip);
        }
    }
    psp2_add_lpddr(sysmem, !psp2_retail);
    /* With the CP board below, the board hosts the debug SDIO cards. */
    psp2_add_debug_sdio(sysmem, pic, drive_get(IF_SD, 0, 3) != NULL, debug_sdio);
    psp2_add_dmacs(sysmem, pic);
    /* After the DMACs: SceAudio's samples reach the mixer as DMAC4 writes. */
    psp2_add_audio(sysmem, pic);
    psp2_add_camera(sysmem, pic);
    psp2_add_display(sysmem, pic);
    psp2_add_sgx(sysmem, pic);
    /*
     * The Cmep security processor and the MAIKA register file it shares with
     * the ARM.  With -M psp2,cmep=slb2/secure_kernel.bin the core is loaded and
     * released here, standing in for First Loader - the Cmep boot ROM, which is
     * in no dump - so that Sony's own secure kernel runs.  Without it the core
     * stays in reset and psp2-secmon's HLE answers the ARM as before.
     */
    cmep = psp2_add_cmep(cmep_firmware, cmep_auth_firmware);
    maika = psp2_add_maika(sysmem, pic, cmep);
    psp2_maika_dev = maika;
    if (cmep_firmware) {
        /* HLE the state left by the unavailable on-chip MeP boot ROM before
         * entering the injected plaintext secure kernel. */
        psp2_maika_apply_first_loader_handoff(maika, bswap16(psp2_dtype),
                                            psp2_qa_flags, machine->ram_size,
                                            psp2_fw_version);
    }
    if (!skbl_prefix) {
        psp2_secmon_connect_maika(maika);
    }

    /*
     * Venezia stays in reset until ScePervasive releases it; without a firmware
     * path it is instantiated anyway so the release is still observable.
     */
    psp2_io_set_venezia(psp2_add_venezia());
    psp2_io_set_vip(psp2_add_vip());
    psp2_add_timers(sysmem, pic);

    /* UARTs */
    for (n = 0; n < PSP2_NUARTS; n++) {
        dev = qdev_new(TYPE_PSP2_UART);
        qdev_prop_set_chr(dev, "chardev", serial_hd(n));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, PSP2_UART_BASE + n * PSP2_UART_STRIDE);
    }

    /*
     * SDIF hosts: SDIF0 carries the eMMC (-drive if=sd,index=0), SDIF1 the game card slot,
     * SDIF2 the WLAN/Bluetooth SDIO function, SDIF3 is enumerated by the driver but unused.
     */
    psp2_add_sdhci(0xE0B00000, PSP2_IRQ(pic, PSP2_IRQ_SDIF0),
                   drive_get(IF_SD, 0, 0), true, false);
    psp2_add_sdhci(0xE0C00000, PSP2_IRQ(pic, PSP2_IRQ_SDIF1),
                   drive_get(IF_SD, 0, 1), false, false);
    psp2_add_sdhci(0xE0C10000, PSP2_IRQ(pic, PSP2_IRQ_SDIF2),
                   NULL, false, true);
    psp2_add_sdhci(0xE0C20000, PSP2_IRQ(pic, PSP2_IRQ_SDIF3),
                   NULL, false, false);
    /* The removable Vita memory card is MSIF, not another eMMC partition.
     * Keep it opt-in through the third legacy SD drive: index 0 is eMMC,
     * index 1 game-card and index 2 is the physical memory-card backing. */
    psp2_add_msif(sysmem, PSP2_IRQ(pic, PSP2_IRQ_MSIF_INS),
                  PSP2_IRQ(pic, PSP2_IRQ_MSIF_SMSHC),
                  drive_get(IF_SD, 0, 2));

    /*
     * The DevKit communication processor board, when the fourth SD drive holds
     * its eMMC (tools/mkcpemmc.py).  Its UARTs take the serial ports after the
     * Vita's.
     */
    if (drive_get(IF_SD, 0, 3)) {
        Chardev *cp_uart[3];
        DeviceState *cp;

        if (machine->smp.max_cpus <= PSP2_NCPUS) {
            error_report("psp2: the CP board's CPU needs -smp %d,maxcpus=%d",
                         PSP2_NCPUS, PSP2_NCPUS + 1);
            exit(1);
        }
        for (n = 0; n < ARRAY_SIZE(cp_uart); n++) {
            cp_uart[n] = serial_hd(PSP2_NUARTS + n);
        }
        if (cp_usb && !qemu_chr_find(cp_usb)) {
            error_report("psp2: cp-usb names no chardev '%s'", cp_usb);
            exit(1);
        }
        /* UART2 is the board's line to Ernie; its serial port only logs it. */
        cp_uart[2] = psp2_syscon_cp_link(cp_uart[2]);
        cp = psp2_add_cp(drive_get(IF_SD, 0, 3), cp_uart, debug_sdio,
                         cp_usb ? qemu_chr_find(cp_usb) : NULL);
        psp2_syscon_cp_wire(cp);
    }


    /* Boot state */
    psp2_build_kbl_param(kbl_param);
    if (skbl_prefix) {
        const hwaddr auth_pa = 0x40000500;
        hwaddr rvk_pa;
        ssize_t auth_size, rvk_size;

        if (!skbl_auth_self || !skbl_prog_rvk) {
            error_report("psp2: skbl-auth-self and skbl-prog-rvk are required "
                         "with skbl");
            exit(1);
        }
        /* Second Loader places the SLB2 payloads consecutively in secure
         * DRAM, rounding each file up to an eMMC sector.  SceSblSmsched turns
         * these addresses into the page list consumed by secure_kernel. */
        auth_size = psp2_load_secure_blob("kprx_auth SELF", skbl_auth_self,
                                          auth_pa, 0x4001fd00 - auth_pa);
        rvk_pa = QEMU_ALIGN_UP(auth_pa + auth_size, 0x200);
        rvk_size = psp2_load_secure_blob("program revoke list", skbl_prog_rvk,
                                         rvk_pa, 0x4001fd00 - rvk_pa);
        stl_le_p(kbl_param + 0x90, auth_pa);
        stl_le_p(kbl_param + 0x94, auth_size);
        stl_le_p(kbl_param + 0x98, rvk_pa);
        stl_le_p(kbl_param + 0x9c, rvk_size);

        /* The handoff copies are written at every reset by
         * psp2_second_loader_reset, after rom_reset has restored the segments. */
        memcpy(psp2_kbl_param_template, kbl_param, sizeof(kbl_param));
        psp2_genuine_boot_chain = true;
        qemu_register_reset(psp2_second_loader_reset, machine);
    } else {
        if (load_image_targphys(machine->firmware, PSP2_NSBL_BASE,
                                PSP2_NSBL_MAX, NULL) < 0) {
            error_report("psp2: cannot load '%s'", machine->firmware);
            exit(1);
        }
        rom_add_blob_fixed("psp2.kbl_param", kbl_param, sizeof(kbl_param),
                           PSP2_KBL_PARAM);
    }
}

static char *psp2_get_skbl(Object *obj, Error **errp)
{
    return g_strdup(skbl_prefix);
}

static void psp2_set_skbl(Object *obj, const char *value, Error **errp)
{
    g_free(skbl_prefix);
    skbl_prefix = g_strdup(value);
}

static char *psp2_get_skbl_self(Object *obj, Error **errp)
{
    return g_strdup(skbl_self);
}

static void psp2_set_skbl_self(Object *obj, const char *value, Error **errp)
{
    g_free(skbl_self);
    skbl_self = g_strdup(value);
}

static char *psp2_get_skbl_auth_self(Object *obj, Error **errp)
{
    return g_strdup(skbl_auth_self);
}

static void psp2_set_skbl_auth_self(Object *obj, const char *value, Error **errp)
{
    g_free(skbl_auth_self);
    skbl_auth_self = g_strdup(value);
}

static char *psp2_get_skbl_prog_rvk(Object *obj, Error **errp)
{
    return g_strdup(skbl_prog_rvk);
}

static void psp2_set_skbl_prog_rvk(Object *obj, const char *value, Error **errp)
{
    g_free(skbl_prog_rvk);
    skbl_prog_rvk = g_strdup(value);
}

static char *psp2_get_syscon_nvs(Object *obj, Error **errp)
{
    return g_strdup(syscon_nvs_path);
}

static void psp2_set_syscon_nvs(Object *obj, const char *value, Error **errp)
{
    g_free(syscon_nvs_path);
    syscon_nvs_path = g_strdup(value);
}

static char *psp2_get_syscon_input(Object *obj, Error **errp)
{
    return g_strdup(syscon_input);
}

static void psp2_set_syscon_input(Object *obj, const char *value, Error **errp)
{
    g_free(syscon_input);
    syscon_input = g_strdup(value);
}

static char *psp2_get_robin_bt(Object *obj, Error **errp)
{
    return g_strdup(robin_bt);
}

static void psp2_set_robin_bt(Object *obj, const char *value, Error **errp)
{
    g_free(robin_bt);
    robin_bt = g_strdup(value);
}

static bool psp2_get_headset_mic(Object *obj, Error **errp)
{
    return psp2_headset_mic;
}

static void psp2_set_headset_mic(Object *obj, bool value, Error **errp)
{
    psp2_headset_mic = value;
}

static bool psp2_get_ac_power(Object *obj, Error **errp)
{
    return psp2_ac_power;
}

static void psp2_set_ac_power(Object *obj, bool value, Error **errp)
{
    psp2_ac_power = value;
}

static void psp2_get_battery_level(Object *obj, Visitor *v, const char *name, void *opaque,
                                   Error **errp)
{
    int32_t value = psp2_battery_level;

    visit_type_int32(v, name, &value, errp);
}

static void psp2_set_battery_level(Object *obj, Visitor *v, const char *name, void *opaque,
                                   Error **errp)
{
    int32_t value;

    if (!visit_type_int32(v, name, &value, errp)) {
        return;
    }
    if (value < 0 || value > 100) {
        error_setg(errp, "battery-level is a percentage, 0 to 100");
        return;
    }
    psp2_battery_level = value;
}

static bool psp2_get_hdmi(Object *obj, Error **errp)
{
    return psp2_hdmi_connected;
}

static void psp2_set_hdmi(Object *obj, bool value, Error **errp)
{
    psp2_hdmi_connected = value;
}

static char *psp2_get_frame_stream(Object *obj, Error **errp)
{
    return g_strdup(psp2_frame_stream_path);
}

static void psp2_set_frame_stream(Object *obj, const char *value, Error **errp)
{
    g_free(psp2_frame_stream_path);
    psp2_frame_stream_path = g_strdup(value);
}

static void psp2_get_frame_stream_fps(Object *obj, Visitor *visitor, const char *name,
                                      void *opaque, Error **errp)
{
    uint32_t fps = psp2_frame_stream_fps;

    visit_type_uint32(visitor, name, &fps, errp);
}

static void psp2_set_frame_stream_fps(Object *obj, Visitor *visitor, const char *name,
                                      void *opaque, Error **errp)
{
    uint32_t fps;

    if (!visit_type_uint32(visitor, name, &fps, errp)) {
        return;
    }
    if (fps < 1 || fps > 60) {
        error_setg(errp, "frame-stream-fps must be 1..60");
        return;
    }
    psp2_frame_stream_fps = fps;
}

static char *psp2_get_audio_stream(Object *obj, Error **errp)
{
    return g_strdup(psp2_audio_stream_path);
}

static void psp2_set_audio_stream(Object *obj, const char *value, Error **errp)
{
    g_free(psp2_audio_stream_path);
    psp2_audio_stream_path = g_strdup(value);
}

static char *psp2_get_camera_back(Object *obj, Error **errp)
{
    return g_strdup(psp2_camera_input[0]);
}

static void psp2_set_camera_back(Object *obj, const char *value, Error **errp)
{
    g_free(psp2_camera_input[0]);
    psp2_camera_input[0] = g_strdup(value);
}

static char *psp2_get_camera_front(Object *obj, Error **errp)
{
    return g_strdup(psp2_camera_input[1]);
}

static void psp2_set_camera_front(Object *obj, const char *value, Error **errp)
{
    g_free(psp2_camera_input[1]);
    psp2_camera_input[1] = g_strdup(value);
}

static char *psp2_get_sgx_renderer(Object *obj, Error **errp)
{
    return g_strdup(psp2_sgx_vulkan ? "vulkan" : "software");
}

static void psp2_set_sgx_renderer(Object *obj, const char *value, Error **errp)
{
    if (strcmp(value, "software") && strcmp(value, "vulkan")) {
        error_setg(errp, "sgx-renderer must be software or vulkan");
        return;
    }
    psp2_sgx_vulkan = !strcmp(value, "vulkan");
}

static bool psp2_get_sgx_slc(Object *obj, Error **errp)
{
    return !psp2_sgx_slc_off;
}

static void psp2_set_sgx_slc(Object *obj, bool value, Error **errp)
{
    psp2_sgx_slc_off = !value;
}

static bool psp2_get_syscon_rtc_lost(Object *obj, Error **errp)
{
    return psp2_syscon_rtc_lost;
}

static void psp2_set_syscon_rtc_lost(Object *obj, bool value, Error **errp)
{
    psp2_syscon_rtc_lost = value;
}

static char *psp2_get_second_loader(Object *obj, Error **errp)
{
    return g_strdup(second_loader_path);
}

static void psp2_set_second_loader(Object *obj, const char *value, Error **errp)
{
    g_free(second_loader_path);
    second_loader_path = g_strdup(value);
}

static char *psp2_get_qaf_root(Object *obj, Error **errp)
{
    return g_strdup(qaf_root_path);
}

static void psp2_set_qaf_root(Object *obj, const char *value, Error **errp)
{
    g_free(qaf_root_path);
    qaf_root_path = g_strdup(value);
}

static char *psp2_get_npdrm_rsa_root(Object *obj, Error **errp)
{
    return g_strdup(npdrm_rsa_root_path);
}

static void psp2_set_npdrm_rsa_root(Object *obj, const char *value, Error **errp)
{
    g_autofree char *key = NULL;
    gsize len = 0;

    g_free(npdrm_rsa_root_path);
    psp2_npdrm_rsa_root_set = false;
    npdrm_rsa_root_path = g_strdup(value);
    if (!npdrm_rsa_root_path) {
        return;
    }
    if (!g_file_get_contents(npdrm_rsa_root_path, &key, &len, NULL) || len != 0x100) {
        error_setg(errp, "psp2: npdrm-rsa-root needs a 0x100-byte file");
        return;
    }
    memcpy(psp2_npdrm_rsa_root, key, 0x100);
    psp2_npdrm_rsa_root_set = true;
}

static char *psp2_get_secure_nvs_keys(Object *obj, Error **errp)
{
    return g_strdup(secure_nvs_keys_path);
}

static void psp2_set_secure_nvs_keys(Object *obj, const char *value,
                                     Error **errp)
{
    g_autofree char *keys = NULL;
    gsize len = 0;

    g_free(secure_nvs_keys_path);
    psp2_secure_nvs_keys_set = false;
    secure_nvs_keys_path = g_strdup(value);
    if (!secure_nvs_keys_path) {
        return;
    }
    if (!g_file_get_contents(secure_nvs_keys_path, &keys, &len, NULL) ||
        len != sizeof(psp2_secure_nvs_keys)) {
        error_setg(errp, "psp2: secure-nvs-keys needs a 32-byte file");
        return;
    }
    memcpy(psp2_secure_nvs_keys, keys, sizeof(psp2_secure_nvs_keys));
    GChecksum *checksum = g_checksum_new(G_CHECKSUM_SHA256);
    uint8_t digest[32];
    gsize digest_size = sizeof(digest);
    const char purpose[] = "psp2 Ernie session";
    g_checksum_update(checksum, (const guchar *)keys, len);
    g_checksum_update(checksum, (const guchar *)purpose, sizeof(purpose) - 1);
    g_checksum_get_digest(checksum, digest, &digest_size);
    g_checksum_free(checksum);
    memcpy(psp2_ernie_session_key, digest, sizeof(psp2_ernie_session_key));
    psp2_secure_nvs_keys_set = true;
}

static char *psp2_get_msif_ecdsa_root(Object *obj, Error **errp)
{
    return g_strdup(msif_ecdsa_root_path);
}

static void psp2_set_msif_ecdsa_root(Object *obj, const char *value,
                                     Error **errp)
{
    g_autofree char *table = NULL;
    gsize len = 0;

    g_free(msif_ecdsa_root_path);
    psp2_msif_ecdsa_root_set = false;
    msif_ecdsa_root_path = g_strdup(value);
    if (!msif_ecdsa_root_path) {
        return;
    }
    if (!g_file_get_contents(msif_ecdsa_root_path, &table, &len, NULL) ||
        len != PSP2_MSIF_ECDSA_TABLE_SIZE) {
        error_setg(errp, "psp2: msif-ecdsa-root needs a 0x%x-byte file",
                   PSP2_MSIF_ECDSA_TABLE_SIZE);
        return;
    }
    memcpy(psp2_msif_ecdsa_root, table, PSP2_MSIF_ECDSA_TABLE_SIZE);
    psp2_msif_ecdsa_root_set = true;
}

static char *psp2_get_msif_media_key(Object *obj, Error **errp)
{
    return g_strdup(msif_media_key_path);
}

static void psp2_set_msif_media_key(Object *obj, const char *value,
                                    Error **errp)
{
    g_autofree char *key = NULL;
    gsize len = 0;

    g_free(msif_media_key_path);
    psp2_msif_media_key_set = false;
    msif_media_key_path = g_strdup(value);
    if (!msif_media_key_path) {
        return;
    }
    if (!g_file_get_contents(msif_media_key_path, &key, &len, NULL) ||
        len != PSP2_MSIF_MEDIA_KEY_SIZE) {
        error_setg(errp, "psp2: msif-media-key needs a %u-byte file",
                   PSP2_MSIF_MEDIA_KEY_SIZE);
        return;
    }
    memcpy(psp2_msif_media_key, key, sizeof(psp2_msif_media_key));
    psp2_msif_media_key_set = true;
}

static char *psp2_get_msif_auth_key(Object *obj, Error **errp)
{
    return g_strdup(msif_auth_key_path);
}

static void psp2_set_msif_auth_key(Object *obj, const char *value,
                                   Error **errp)
{
    g_autofree char *key = NULL;
    gsize len = 0;

    g_free(msif_auth_key_path);
    psp2_msif_auth_key_set = false;
    msif_auth_key_path = g_strdup(value);
    if (!msif_auth_key_path) {
        return;
    }
    if (!g_file_get_contents(msif_auth_key_path, &key, &len, NULL) ||
        len != PSP2_MSIF_AUTH_KEY_SIZE) {
        error_setg(errp, "psp2: msif-auth-key needs a %u-byte file",
                   PSP2_MSIF_AUTH_KEY_SIZE);
        return;
    }
    memcpy(psp2_msif_auth_key, key, sizeof(psp2_msif_auth_key));
    psp2_msif_auth_key_set = true;
}

static char *psp2_get_msif_card_cert(Object *obj, Error **errp)
{
    return g_strdup(msif_card_cert_path);
}

static void psp2_set_msif_card_cert(Object *obj, const char *value,
                                    Error **errp)
{
    g_autofree char *certificate = NULL;
    gsize len = 0;

    g_free(msif_card_cert_path);
    psp2_msif_card_cert_set = false;
    msif_card_cert_path = g_strdup(value);
    if (!msif_card_cert_path) {
        return;
    }
    if (!g_file_get_contents(msif_card_cert_path, &certificate, &len, NULL) ||
        len != PSP2_MSIF_CARD_CERT_SIZE) {
        error_setg(errp, "psp2: msif-card-certificate needs a %u-byte file",
                   PSP2_MSIF_CARD_CERT_SIZE);
        return;
    }
    memcpy(psp2_msif_card_cert, certificate, sizeof(psp2_msif_card_cert));
    psp2_msif_card_cert_set = true;
}

static char *psp2_get_syscon_touch(Object *obj, Error **errp)
{
    return g_strdup(syscon_touch);
}

static void psp2_set_syscon_touch(Object *obj, const char *value, Error **errp)
{
    g_free(syscon_touch);
    syscon_touch = g_strdup(value);
}

static char *psp2_get_cp_usb(Object *obj, Error **errp)
{
    return g_strdup(cp_usb);
}

static void psp2_set_cp_usb(Object *obj, const char *value, Error **errp)
{
    g_free(cp_usb);
    cp_usb = g_strdup(value);
}

static char *psp2_get_usb_host(Object *obj, Error **errp)
{
    return g_strdup(usb_host);
}

static void psp2_set_usb_host(Object *obj, const char *value, Error **errp)
{
    g_free(usb_host);
    usb_host = g_strdup(value);
}

static char *psp2_get_usb_ip(Object *obj, Error **errp)
{
    return g_strdup(usb_ip);
}

static void psp2_set_usb_ip(Object *obj, const char *value, Error **errp)
{
    g_free(usb_ip);
    usb_ip = g_strdup(value);
}

static void psp2_get_usb_bus(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &usb_bus, errp);
}

static void psp2_set_usb_bus(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value != 1 && value != 2) {
        error_setg(errp, "usb-bus must be 1 (DevKit mini-USB) or 2 (multi-connector)");
        return;
    }
    usb_bus = value;
}

static void psp2_get_usb_ip_bus(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &usb_ip_bus, errp);
}

static void psp2_set_usb_ip_bus(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value != 1 && value != 2) {
        error_setg(errp, "usb-ip-bus must be 1 (DevKit mini-USB) or 2 (multi-connector)");
        return;
    }
    usb_ip_bus = value;
}

static void psp2_get_fw_version(Object *obj, Visitor *visitor,
                                const char *name, void *opaque, Error **errp)
{
    visit_type_uint32(visitor, name, &psp2_fw_version, errp);
}

static void psp2_set_fw_version(Object *obj, Visitor *visitor,
                                const char *name, void *opaque, Error **errp)
{
    uint32_t version;

    if (!visit_type_uint32(visitor, name, &version, errp)) {
        return;
    }
    if (!version) {
        error_setg(errp, "fw-version must be the firmware's version, such as 0x03600000");
        return;
    }
    psp2_fw_version = version;
    psp2_fw_version_set = true;
}

static char *psp2_get_cmep(Object *obj, Error **errp)
{
    return g_strdup(cmep_firmware);
}

static void psp2_set_cmep(Object *obj, const char *value, Error **errp)
{
    g_free(cmep_firmware);
    cmep_firmware = g_strdup(value);
}

static char *psp2_get_cmep_auth(Object *obj, Error **errp)
{
    return g_strdup(cmep_auth_firmware);
}

static void psp2_set_cmep_auth(Object *obj, const char *value, Error **errp)
{
    g_free(cmep_auth_firmware);
    cmep_auth_firmware = g_strdup(value);
}

static char *psp2_get_kit(Object *obj, Error **errp)
{
    for (unsigned i = 0; i < ARRAY_SIZE(psp2_kits); i++) {
        if (psp2_kits[i].dtype == psp2_dtype) {
            return g_strdup(psp2_kits[i].name);
        }
    }
    return g_strdup_printf("0x%04x", psp2_dtype);
}

static void psp2_set_kit(Object *obj, const char *value, Error **errp)
{
    for (unsigned i = 0; i < ARRAY_SIZE(psp2_kits); i++) {
        if (!strcmp(value, psp2_kits[i].name)) {
            psp2_dtype = psp2_kits[i].dtype;
            return;
        }
    }
    error_setg(errp, "psp2: unknown kit '%s'", value);
    error_append_hint(errp, "one of devkit, testkit, cex, test\n");
}

/* Read-only diagnostic clocks. Unlike guest MMIO reads, these cannot
 * acknowledge an IRQ or depend on the selected ARM CPU's register bank.
 * They describe virtual time, not whole-machine progress or MeP ordering.
 */
static void psp2_get_virtual_time(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    int64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    visit_type_int64(v, name, &ns, errp);
}

static void psp2_get_arm_instruction_count(Object *obj, Visitor *v,
                                           const char *name, void *opaque,
                                           Error **errp)
{
    int64_t count = icount_enabled() ? icount_get_raw() : -1;

    visit_type_int64(v, name, &count, errp);
}

static void psp2_get_virtual_event_delay(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    int64_t ns = qemu_clock_deadline_ns_all(QEMU_CLOCK_VIRTUAL,
                                            QEMU_TIMER_ATTR_ALL);

    visit_type_int64(v, name, &ns, errp);
}

static void psp2_machine_class_init(ObjectClass *oc, const void *data)
{
    static const char * const valid_cpu_types[] = { ARM_CPU_TYPE_NAME("cortex-a9"), NULL };
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PlayStation Vita (4x Cortex-A9, boots the non-secure kernel boot loader)";
    mc->init = psp2_init;
    mc->reset = psp2_machine_reset;
    mc->min_cpus = PSP2_NCPUS;
    /* The DevKit CP board's CPU needs one TCG thread more: -smp 4,maxcpus=5 */
    mc->max_cpus = PSP2_NCPUS + 2;
    mc->default_cpus = PSP2_NCPUS;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a9");
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_size = PSP2_DRAM_SIZE;
    mc->default_ram_id = "psp2.dram";
    mc->ignore_memory_transaction_failures = true;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;

    object_class_property_add(oc, "fw-version", "uint32",
        psp2_get_fw_version, psp2_set_fw_version, NULL, NULL);
    object_class_property_set_description(oc, "fw-version",
        "the booted firmware's system version, such as 0x03600000 (3.60), for keyring "
        "slot 0x50e and the KBL param; by default skbl-self's, else 0x03650000");
    object_class_property_add(oc, "virtual-time-ns", "int64",
        psp2_get_virtual_time, NULL, NULL, NULL);
    object_class_property_set_description(oc, "virtual-time-ns",
        "Read-only QEMU virtual clock in nanoseconds");
    object_class_property_add(oc, "arm-instruction-count", "int64",
        psp2_get_arm_instruction_count, NULL, NULL, NULL);
    object_class_property_set_description(oc, "arm-instruction-count",
        "Accounted aggregate ARM instructions; excludes MeP, -1 without icount");
    object_class_property_add(oc, "next-virtual-event-delay-ns", "int64",
        psp2_get_virtual_event_delay, NULL, NULL, NULL);
    object_class_property_set_description(oc, "next-virtual-event-delay-ns",
        "Read-only delay to the next virtual timer, -1 when none is scheduled");

    object_class_property_add_str(oc, "kit", psp2_get_kit, psp2_set_kit);
    object_class_property_set_description(oc, "kit",
        "console type reported through kbl_param+0xa2: devkit (default, the "
        "firmware this machine boots), testkit, cex or test.  A devkit os0 "
        "additionally loads the deci4p modules and hdmi.skprx");

    object_class_property_add_str(oc, "cmep", psp2_get_cmep, psp2_set_cmep);
    object_class_property_set_description(oc, "cmep",
        "flat Cmep image to load at 0x00800000 and start, "
        "normally slb2/secure_kernel.bin");
    object_class_property_add_str(oc, "cmep-auth", psp2_get_cmep_auth,
                                  psp2_set_cmep_auth);
    object_class_property_set_description(oc, "cmep-auth",
        "MeP ELF left resident at 0x0080b000 by Second Loader, normally "
        "slb2/kprx_auth_sm.elf");
    object_class_property_add_str(oc, "skbl", psp2_get_skbl, psp2_set_skbl);
    object_class_property_set_description(oc, "skbl",
        "common prefix of decrypted kernel_boot_loader.self.seg00..seg03; "
        "boot Sony's ARM Secure Kernel Boot Loader from its reset vector");
    object_class_property_add_str(oc, "skbl-self", psp2_get_skbl_self,
                                  psp2_set_skbl_self);
    object_class_property_set_description(oc, "skbl-self",
        "original SLB2 kernel_boot_loader.self, whose program headers place "
        "the decrypted segments");
    object_class_property_add_str(oc, "skbl-auth-self",
                                  psp2_get_skbl_auth_self,
                                  psp2_set_skbl_auth_self);
    object_class_property_set_description(oc, "skbl-auth-self",
        "original SLB2 kprx_auth_sm.self placed in secure DRAM by Second Loader");
    object_class_property_add_str(oc, "skbl-prog-rvk",
                                  psp2_get_skbl_prog_rvk,
                                  psp2_set_skbl_prog_rvk);
    object_class_property_set_description(oc, "skbl-prog-rvk",
        "original SLB2 prog_rvk.srvk placed after kprx_auth_sm.self");
    object_class_property_add_str(oc, "syscon-nvs",
                                  psp2_get_syscon_nvs,
                                  psp2_set_syscon_nvs);
    object_class_property_set_description(oc, "syscon-nvs",
        "raw 0x400-byte secure or 0xb60-byte complete Syscon NVS image; "
        "writes remain local to the running machine and snapshots");
    object_class_property_add_str(oc, "robin-bt", psp2_get_robin_bt, psp2_set_robin_bt);
    object_class_property_set_description(oc, "robin-bt",
        "id of a chardev the WLAN/BT module's Bluetooth function talks H4 over; "
        "without it the function has no radio");
    object_class_property_add_str(oc, "syscon-input",
                                  psp2_get_syscon_input,
                                  psp2_set_syscon_input);
    object_class_property_set_description(oc, "syscon-input",
        "HLE controls schedule SECONDS:BUTTONS[;SECONDS:BUTTONS...]: from each "
        "guest virtual second on, Syscon reports those SceCtrl button bits held");
    object_class_property_add_str(oc, "syscon-touch",
                                  psp2_get_syscon_touch,
                                  psp2_set_syscon_touch);
    object_class_property_set_description(oc, "syscon-touch",
        "HLE front panel schedule SECONDS:X/Y[/FORCE][;SECONDS:none...]: from each "
        "guest virtual second on, Syscon reports a contact there, in the panel's "
        "0..0x77f by 0..0x43f units, until a 'none' step lifts it");
    object_class_property_add_str(oc, "second-loader", psp2_get_second_loader,
                                  psp2_set_second_loader);
    object_class_property_set_description(oc, "second-loader",
        "decrypted SLB2 second_loader.bin; only the Qaf token key and IV are read from it");
    object_class_property_add_str(oc, "qaf-root", psp2_get_qaf_root, psp2_set_qaf_root);
    object_class_property_set_description(oc, "qaf-root",
        "0x100-byte big-endian RSA modulus that stands in for Sony's Qaf signing key; a token "
        "in syscon-nvs signed under it (tools/mkqaf.py) yields the console's QA flags");
    object_class_property_add_str(oc, "npdrm-rsa-root", psp2_get_npdrm_rsa_root,
                                  psp2_set_npdrm_rsa_root);
    object_class_property_set_description(oc, "npdrm-rsa-root",
        "0x100-byte RSA modulus standing in for Sony's rif signing key: the four rif "
        "moduli in SceNpDrm's text are replaced with it as the module loads, so the "
        "genuine rif verify accepts licences signed by tools/mkrif.py's private key");
    object_class_property_add_str(oc, "secure-nvs-keys",
                                  psp2_get_secure_nvs_keys,
                                  psp2_set_secure_nvs_keys);
    object_class_property_set_description(oc, "secure-nvs-keys",
        "32-byte AES-XTS data/tweak key pair provisioned in CMeP keyrings 0x502/0x503; "
        "tools/mkqaf.py encrypts the matching secure Syscon NVS records");
    object_class_property_add_str(oc, "msif-ecdsa-root",
                                  psp2_get_msif_ecdsa_root,
                                  psp2_set_msif_ecdsa_root);
    object_class_property_set_description(oc, "msif-ecdsa-root",
        "0xe0-byte encrypted SceMsif ECDSA table from tools/mkmsif.py: substitutes an "
        "owned public memory-card root while preserving the genuine curve and verifier");
    object_class_property_add_str(oc, "msif-media-key",
                                  psp2_get_msif_media_key,
                                  psp2_set_msif_media_key);
    object_class_property_set_description(oc, "msif-media-key",
        "16-byte memory-card value disclosed by command 0x49 and certified by 0x4b");
    object_class_property_add_str(oc, "msif-auth-key",
                                  psp2_get_msif_auth_key,
                                  psp2_set_msif_auth_key);
    object_class_property_set_description(oc, "msif-auth-key",
        "24-byte 3DES authentication key derived by rmauth from msif-media-key");
    object_class_property_add_str(oc, "msif-card-certificate",
                                  psp2_get_msif_card_cert,
                                  psp2_set_msif_card_cert);
    object_class_property_set_description(oc, "msif-card-certificate",
        "60-byte ECDSA memory-card certificate from tools/mkmsif.py");
    object_class_property_add_bool(oc, "headset-mic", psp2_get_headset_mic, psp2_set_headset_mic);
    object_class_property_set_description(oc, "headset-mic",
        "a plug in the headphone jack carries a microphone (the codec's detection finds one)");
    object_class_property_add_bool(oc, "ac-power", psp2_get_ac_power, psp2_set_ac_power);
    object_class_property_set_description(oc, "ac-power",
        "an AC adapter on the multi connector: Syscon's power-online bit (default on)");
    object_class_property_add(oc, "battery-level", "int", psp2_get_battery_level,
                              psp2_set_battery_level, NULL, NULL);
    object_class_property_set_description(oc, "battery-level",
        "the battery's charge in percent, what Syscon's gauge reports (default 100)");
    object_class_property_add_bool(oc, "hdmi", psp2_get_hdmi, psp2_set_hdmi);
    object_class_property_set_description(oc, "hdmi",
        "a TV on the HDMI port: the ADV7533 bridge answers SceHdmi (default off)");
    object_class_property_add_str(oc, "frame-stream", psp2_get_frame_stream,
                                  psp2_set_frame_stream);
    object_class_property_set_description(oc, "frame-stream",
        "file to record the display and every SGX render to, on the guest clock");
    object_class_property_add(oc, "frame-stream-fps", "uint32", psp2_get_frame_stream_fps,
                              psp2_set_frame_stream_fps, NULL, NULL);
    object_class_property_set_description(oc, "frame-stream-fps",
        "how often the display is sampled for the frame stream (1..60, default 30)");
    object_class_property_add_str(oc, "audio-stream", psp2_get_audio_stream,
                                  psp2_set_audio_stream);
    object_class_property_set_description(oc, "audio-stream",
        "file to record the PCM written to the audio ports to, with guest timestamps");
    object_class_property_add_str(oc, "camera-back", psp2_get_camera_back,
                                  psp2_set_camera_back);
    object_class_property_set_description(oc, "camera-back",
        "framed YUV422 input for the back camera, a file or a FIFO");
    object_class_property_add_str(oc, "camera-front", psp2_get_camera_front,
                                  psp2_set_camera_front);
    object_class_property_set_description(oc, "camera-front",
        "framed YUV422 input for the front camera, a file or a FIFO");
    object_class_property_add_str(oc, "sgx-renderer", psp2_get_sgx_renderer,
                                  psp2_set_sgx_renderer);
    object_class_property_set_description(oc, "sgx-renderer",
        "software (default, accurate) or vulkan (faster, not pixel-equivalent)");
    object_class_property_add_bool(oc, "sgx-slc", psp2_get_sgx_slc, psp2_set_sgx_slc);
    object_class_property_set_description(oc, "sgx-slc",
        "model the system-level cache (default on); off makes GPU stores visible at once");
    object_class_property_add_bool(oc, "syscon-rtc-lost",
                                   psp2_get_syscon_rtc_lost,
                                   psp2_set_syscon_rtc_lost);
    object_class_property_set_description(oc, "syscon-rtc-lost",
        "power on with the Syscon's battery-backed date lost, as a console whose "
        "backup ran flat: the firmware then runs its first-boot setup");
    object_class_property_add_str(oc, "cp-usb", psp2_get_cp_usb, psp2_set_cp_usb);
    object_class_property_set_description(oc, "cp-usb",
        "chardev id for the PC at the far end of the DevKit CP board's USB cable: an "
        "HLE USB host enumerates the board's gadget and carries its bulk endpoints");
    object_class_property_add_str(oc, "usb-host", psp2_get_usb_host, psp2_set_usb_host);
    object_class_property_set_description(oc, "usb-host",
        "chardev id for a PC on the Vita's own USB port: an HLE USB host plugs in the "
        "cable, enumerates the device and carries its bulk endpoints as DECI4p packets");
    object_class_property_add_str(oc, "usb-ip", psp2_get_usb_ip, psp2_set_usb_ip);
    object_class_property_set_description(oc, "usb-ip",
        "socket address, such as tcp:127.0.0.1:3240, to offer the Vita's own USB port "
        "on over USB/IP: once the device has enumerated, 'usbip attach' gives it to "
        "this machine's kernel, which drives it as a real USB device");
    object_class_property_add(oc, "usb-bus", "uint32", psp2_get_usb_bus,
                              psp2_set_usb_bus, NULL, NULL);
    object_class_property_set_description(oc, "usb-bus",
        "the Vita USB port that usb-host or usb-ip plugs into: 1, the DevKit's "
        "mini-USB (default), or 2, the multi-connector");
    object_class_property_add(oc, "usb-ip-bus", "uint32", psp2_get_usb_ip_bus,
                              psp2_set_usb_ip_bus, NULL, NULL);
    object_class_property_set_description(oc, "usb-ip-bus",
        "the Vita USB port that usb-ip plugs into when it differs from usb-bus; "
        "usb-host and usb-ip can then both be given, one on each port");
}

static const TypeInfo psp2_machine_type = {
    .name = MACHINE_TYPE_NAME("psp2"),
    .parent = TYPE_MACHINE,
    .class_init = psp2_machine_class_init,
    .interfaces = arm_machine_interfaces,
};

static void psp2_pch1000_instance_init(Object *obj)
{
    psp2_retail = true;
    psp2_dtype = 0x0301;
    usb_bus = 2;
}

static void psp2_pch1000_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PlayStation Vita PCH-1000 OLED (retail)";
    mc->default_ram_size = PSP2_RETAIL_DRAM_SIZE;
}

static const TypeInfo psp2_pch1000_machine_type = {
    .name = MACHINE_TYPE_NAME("psp2-pch1000"),
    .parent = MACHINE_TYPE_NAME("psp2"),
    .instance_init = psp2_pch1000_instance_init,
    .class_init = psp2_pch1000_class_init,
};

/*
 * The PCH-2000: an LCD on the OLED's SPI2 command link and DSI0, its backlight on I2C
 * bus 1, and the same RAM as the PCH-1000. Hardware info type 0x80 selects SceLcd
 * instead of SceOled.
 */
static void psp2_pch2000_instance_init(Object *obj)
{
    psp2_pch1000_instance_init(obj);
    psp2_pch2000 = true;
}

static void psp2_pch2000_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PlayStation Vita PCH-2000 LCD (retail)";
    mc->default_ram_size = PSP2_RETAIL_DRAM_SIZE;
}

static const TypeInfo psp2_pch2000_machine_type = {
    .name = MACHINE_TYPE_NAME("psp2-pch2000"),
    .parent = MACHINE_TYPE_NAME("psp2"),
    .instance_init = psp2_pch2000_instance_init,
    .class_init = psp2_pch2000_class_init,
};

/*
 * The PS TV (VTE-1000, DOL-1002): the PCH-1000's RAM, no panel, its picture on HDMI alone
 * through DSI1, IFTU1 and the ADV7533 (a TV connected), and the Dolce identity.
 */
static void psp2_vte1000_instance_init(Object *obj)
{
    psp2_pch1000_instance_init(obj);
    psp2_vte1000 = true;
    psp2_hdmi_connected = true;
}

static void psp2_vte1000_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PlayStation TV VTE-1000 (retail, HDMI)";
    mc->default_ram_size = PSP2_RETAIL_DRAM_SIZE;
}

static const TypeInfo psp2_vte1000_machine_type = {
    .name = MACHINE_TYPE_NAME("psp2-vte1000"),
    .parent = MACHINE_TYPE_NAME("psp2"),
    .instance_init = psp2_vte1000_instance_init,
    .class_init = psp2_vte1000_class_init,
};

static void psp2_register_types(void)
{
    type_register_static(&psp2_machine_type);
    type_register_static(&psp2_pch1000_machine_type);
    type_register_static(&psp2_pch2000_machine_type);
    type_register_static(&psp2_vte1000_machine_type);
}

type_init(psp2_register_types)
