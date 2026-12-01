/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: shared definitions.
 *
 * The machine lives in psp2.c; the device models are split by subsystem into psp2-secmon.c
 * (the secure world behind SMC), psp2-timer.c, psp2-io.c (UART, SPI, GPIO, the Syscon MCU and
 * the pervasive clock block), psp2-display.c (DSI and IFTU) and psp2-dmac.c.
 */
#ifndef HW_ARM_PSP2_H
#define HW_ARM_PSP2_H

#include "system/memory.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "migration/vmstate.h"

typedef struct DriveInfo DriveInfo;

#define PSP2_NCPUS          4
#define PSP2_NSBL_BASE      0x51000000
#define PSP2_NSBL_MAX       0x00100000
#define PSP2_DRAM_BASE      0x40000000
#define PSP2_DRAM_SIZE      (1 * GiB) /* Devkit: 40000000..7fffffff. */
#define PSP2_RETAIL_DRAM_SIZE (512 * MiB)
#define PSP2_LOWRAM_SIZE    (16 * MiB)
#define PSP2_VRAM_BASE      0x20000000
#define PSP2_VRAM_SIZE      (128 * MiB)
#define PSP2_SRAM_BASE      0x1C000000
#define PSP2_SRAM_SIZE      (2 * MiB)
#define PSP2_SPAD32_BASE    0x1F000000
#define PSP2_SPAD32_SIZE    0x8000
#define PSP2_SPAD128_BASE   0x1F840000
#define PSP2_SPAD128_SIZE   0x20000
#define PSP2_MPCORE_BASE    0x1A000000
#define PSP2_L2CC_BASE      0x1A002000
#define PSP2_KBL_PARAM      0x40200100
#define PSP2_MONITOR_STUB   0x00F00000
/*
 * Hardware info as Syscon reports it and the boot chain copies into kbl_param. The physical
 * PDEL DevKit capture in hardware.bin reports 0x00416000; advertise that identity consistently
 * instead of the former retail PCH-1000 value 0x00406000.
 */
#define PSP2_DEVKIT_HARDWARE_INFO 0x00416000
#define PSP2_PCH1000_HARDWARE_INFO 0x00406000
/* USS-1001, the first PCH-2000 board; its hardware info 2 is 7 (the wiki's KBL_Param). */
#define PSP2_PCH2000_HARDWARE_INFO 0x00805038
#define PSP2_PCH2000_HARDWARE_INFO2 7
/*
 * DOL-1002, the PS TV (docs/boot/kbl-param.md): type 0x72, hardware information 2 present
 * (byte 0 bit 5). Its hardware information 2 is not known here: 0, no Conexant codec bit.
 */
#define PSP2_VTE1000_HARDWARE_INFO 0x00723030
#define PSP2_VTE1000_HARDWARE_INFO2 0
/*
 * The PS TV's product sub code (big-endian at PS code +4, console ID +6): bit 0x200
 * is what ksceSblAimgrIsGenuineDolce tests. The rest of a PS TV's value is not known.
 */
#define PSP2_VTE1000_SUB_CODE 0x0201
uint32_t psp2_hardware_info(void);
/* The PS TV: no panel, display 0 is the HDMI head (DSI1 on IFTU1). */
bool psp2_is_dolce(void);
uint16_t psp2_product_sub_code(void);
/* Syscon command 6 and the KBL parameters' +0xe8: 0 on a PCH-1000 (IRS-002). */
uint32_t psp2_hardware_info2(void);
#define PSP2_UART_BASE      0xE2030000
#define PSP2_UART_STRIDE    0x10000
#define PSP2_NUARTS         7
#define PSP2_MMIO_BASE      0xE0000000
#define PSP2_MMIO_SIZE      0x10000000

#define GIC_INTERNAL        32
#define PSP2_GIC_EXT_IRQS   224     /* the kernel enables IRQs up to 255 */

/* GIC SPI numbers: not yet read from the drivers; placeholders until intrmgr is reached. */
/* SceSdif registers its handlers on 0xdc + controller index (verified in sdif.skprx) */
#define PSP2_IRQ_SDIF0      220
#define PSP2_IRQ_SDIF1      221
#define PSP2_IRQ_SDIF2      222
#define PSP2_IRQ_SDIF3      223
#define PSP2_IRQ_UART0      110
#define PSP2_IRQ_I2C0       142
/* SceMsif registers these directly as INTID 60/61 in msif.skprx. */
#define PSP2_IRQ_MSIF_INS   60
#define PSP2_IRQ_MSIF_SMSHC 61

#define PSP2_MSIF_MEDIA_KEY_SIZE 16
#define PSP2_MSIF_AUTH_KEY_SIZE 24
#define PSP2_MSIF_CARD_CERT_SIZE 60

/* The GIC's first 32 interrupts are per-CPU, so pic[] is indexed by external number - 32. */
#define PSP2_GIC_INTERNAL   32
#define PSP2_IRQ(pic, n)    ((pic)[(n) - PSP2_GIC_INTERNAL])

#define TYPE_PSP2_UART      "psp2-uart"

/* The machine's syscon-rtc-lost property: leave the scratch pad's stored date unset. */
extern bool psp2_syscon_rtc_lost;
/* The machine's hdmi property: a TV on the HDMI port, where the ADV7533 bridge answers. */
extern bool psp2_hdmi_connected;
/* The jack's plug carries a microphone (a headset, not headphones) */
extern bool psp2_headset_mic;
/*
 * The machine's ac-power and battery-level properties: an AC adapter on the multi connector
 * (the power-online bit of every Syscon reply) and the battery's charge in percent.
 */
extern bool psp2_ac_power;
extern int psp2_battery_level;
/* The machine's audio-stream property: the file the speaker output is recorded to. */
extern char *psp2_audio_stream_path;
/* The machine's camera-back and camera-front properties: framed sensor input files. */
extern char *psp2_camera_input[2];
/* Full SKBL boot: Syscon reset commands restart the machine through Second Loader's
 * handoff and SKBL instead of the direct resume callback of the NSKBL fallback. */
extern bool psp2_genuine_boot_chain;
/* What Second Loader copies out of Syscon at each boot: scratch word 0x0c and the wakeup factor. */
void psp2_syscon_boot_state(uint32_t *context_pa, uint32_t *wakeup_factor);
bool psp2_gpu_in_reset(void);
/* The GPU domain entered reset: the SGX model resets (psp2-sgx.c). */
void psp2_sgx_domain_reset(void);
/*
 * The PA's GPU trace (psp2.c) counts the SGX's busy time: the TA or the 3D unit starting
 * (busy) or finishing work. Callable from any thread.
 */
enum { PSP2_PA_GPU_TA, PSP2_PA_GPU_3D };
void psp2_pa_gpu_busy(unsigned unit, bool busy);

/* Legacy direct-NSKBL fallback: an SMC trampoline into the C stand-in device.
 * Full SKBL installs and owns its own MVBAR table. */
void psp2_add_secmon(MemoryRegion *sysmem);
/* Four per-CPU VFP/NEON exception capture banks, GIC INTIDs 36..39. */
void psp2_add_vfpint(qemu_irq *pic);
/* Long-range and word timers; unit 5 of the long-range block is the system time. */
void psp2_add_timers(MemoryRegion *sysmem, qemu_irq *pic);
/*
 * The debug SDIO controllers at 0xE5800000 and 0xE5810000 (psp2-debug-sdio.c),
 * returned in @units.  With @cp_link the DevKit CP board hosts their SDIO
 * cards; without it a capture sink consumes what the Vita transmits.
 */
void psp2_add_debug_sdio(MemoryRegion *sysmem, qemu_irq *pic, bool cp_link,
                         DeviceState **units);
void psp2_add_lpddr(MemoryRegion *sysmem, bool sub_memory);
/*
 * SPI0..2 with the Syscon MCU and the OLED panel, GPIO0/1, and the pervasive registers.
 * has_cp:a DevKit Communication Processor left psp2_cp_dipsw() in the Syscon scratch pad.
 * syscon_input: the machine's syscon-input button schedule, or NULL.
 * syscon_touch: the machine's syscon-touch front panel contact schedule, or NULL.
 */
void psp2_add_io(MemoryRegion *sysmem, qemu_irq *pic, const char *syscon_nvs_path,
                 const char *syscon_input, const char *syscon_touch, bool has_cp,
                 bool sub_memory);
/*
 * DevKit Communication Processor DIP switch area: CP clock, CP version and board ID,
 * ASLR seed, then the SceDIPSW words for switches 0x80-0xff.  Second Loader copies it
 * from Syscon scratch pad +0xe0 into key ring slot 0x510 and kbl_param +0x40.
 */
#define PSP2_CP_DIPSW_SIZE 0x20
void psp2_cp_dipsw(uint8_t *out);
/* Memory-card presence feeds ScePervasive2 and SceMsif's insertion input. */
void psp2_io_set_msif_present(bool present);
/* Pervasive's MSIF reset and clock gate determine whether transactions run. */
void psp2_msif_set_enabled(bool enabled);
void psp2_msif_set_devnull_enabled(bool enabled);
extern bool psp2_msif_media_key_set;
extern uint8_t psp2_msif_media_key[PSP2_MSIF_MEDIA_KEY_SIZE];
extern bool psp2_msif_auth_key_set;
extern uint8_t psp2_msif_auth_key[PSP2_MSIF_AUTH_KEY_SIZE];
extern bool psp2_msif_card_cert_set;
extern uint8_t psp2_msif_card_cert[PSP2_MSIF_CARD_CERT_SIZE];
/* MSIF removable-memory controller.  A third legacy SD drive is its card backend. */
void psp2_add_msif(MemoryRegion *sysmem, qemu_irq ins_irq, qemu_irq smshc_irq,
                   DriveInfo *dinfo);
/* Toshiba UDC2 cores at Kermit's two USB device-controller ports. */
void psp2_add_udcs(MemoryRegion *sysmem, qemu_irq *pic);
void psp2_udc_set_reset(unsigned bus, bool asserted);
/*
 * The cable side of UDC bus @bus, for an HLE USB host.
 * psp2_udc_host_connected() is true once the driver has pulled DP up with
 * USB_Ready.  psp2_udc_host_in() and psp2_udc_host_out() move data through
 * endpoint @ep: on EP0 one packet of the FIFO, on a direct-access endpoint
 * the armed DMA transfer, IN up to @length bytes and OUT @length bytes that
 * end the transfer with a short or zero-length packet unless they are a whole
 * number of packets.  psp2_udc_host_status() runs a control transfer's status
 * stage.  They return the bytes moved (0 for the status stage), -EAGAIN while
 * the endpoint would NAK and -EPIPE while it is stalled or points the other way.
 */
bool psp2_udc_host_connected(unsigned bus);
void psp2_udc_host_bus_reset(unsigned bus, bool asserted, bool high_speed);
int psp2_udc_host_setup(unsigned bus, const uint8_t setup[8]);
int psp2_udc_host_out(unsigned bus, unsigned ep, const uint8_t *data,
                      size_t length);
int psp2_udc_host_in(unsigned bus, unsigned ep, uint8_t *data,
                     size_t length);
int psp2_udc_host_status(unsigned bus);
/* A cable on USB port @port: ScePervasive2 reports its VBUS. */
void psp2_io_set_usb_cable(unsigned port, bool present);
/*
 * An HLE PC USB host on UDC bus @bus (psp2-usb-host.c): it plugs in the cable,
 * enumerates the device and then either carries its bulk endpoints to and from
 * @chr, or, when @usbip names a socket address, hands the enumerated device to
 * the host's own kernel over USB/IP (psp2-usbip.c).
 */
void psp2_add_usb_host(unsigned bus, Chardev *chr, const char *usbip);
/*
 * A USB/IP server offering UDC bus @bus's device on @addr, as usbip-host does
 * on a PC.  psp2_usbip_export() offers the device and describes it from the
 * @device and @config descriptors the enumeration read, psp2_usbip_unexport()
 * withdraws it when the cable goes away, and psp2_usbip_pump() moves the
 * transfers the importing kernel has queued.
 */
typedef struct Psp2Usbip Psp2Usbip;
Psp2Usbip *psp2_usbip_new(const char *addr, unsigned bus, Error **errp);
void psp2_usbip_export(Psp2Usbip *u, const uint8_t *device,
                       const uint8_t *config, size_t config_len);
void psp2_usbip_unexport(Psp2Usbip *u);
void psp2_usbip_pump(Psp2Usbip *u);
/* IFTU0/1 with their control blocks, the IFTU2 blitter and DSI0. */
void psp2_add_display(MemoryRegion *sysmem, qemu_irq *pic);
/* DMAC0..DMAC5 and the DMAC5 key ring. */
void psp2_add_dmacs(MemoryRegion *sysmem, qemu_irq *pic);
/* I2S0..7, the SrcMix rate converters, SPDIF and the audio clock generator. */
void psp2_add_audio(MemoryRegion *sysmem, qemu_irq *pic);
int psp2_audio_dma_rate(hwaddr address);
void psp2_dmac_audio_clock_changed(void);
bool psp2_pervasive_srcmix_clocked(unsigned unit);
/*
 * The two cameras (psp2-camera.c): CSI receivers, CIF capture engines and the
 * OmniVision sensors, which answer on I2C through the psp2_camera_i2c_* calls.
 */
void psp2_add_camera(MemoryRegion *sysmem, qemu_irq *pic);
void psp2_camera_domain_reset(unsigned port);
bool psp2_camera_i2c_present(int bus, uint8_t addr);
void psp2_camera_i2c_write(int bus, uint8_t addr, const uint8_t *data, unsigned n);
void psp2_camera_i2c_read(int bus, uint8_t addr, uint8_t *data, unsigned n);

/*
 * The Cmep ("F00D") MeP security processor, in psp2-cmep.c.  Off by default:
 * the secure world is answered by the psp2-secmon HLE until the MAIKA mailbox
 * and key ring are modelled well enough to run Sony's secure_kernel for real.
 */
DeviceState *psp2_add_cmep(const char *firmware, const char *auth_firmware);
MemoryRegion *psp2_cmep_container(DeviceState *dev);
bool psp2_cmep_dma_read(DeviceState *dev, uint32_t addr, void *buf,
                        size_t len);
bool psp2_cmep_dma_write(DeviceState *dev, uint32_t addr, const void *buf,
                         size_t len);
bool psp2_hle_update_service(hwaddr ctx);
/*
 * Own-root RSA modulus for the rif signature check: when the machine is given
 * an npdrm-rsa-root file, psp2_npdrm_patch_moduli substitutes it for the four
 * rif moduli in SceNpDrm's text (triggered from the UART banner once the module
 * has loaded; the genuine RSA verify then runs against our key).
 */
extern bool psp2_npdrm_rsa_root_set;
extern uint8_t psp2_npdrm_rsa_root[0x100];
/* Emulator-owned AES-XTS data/tweak keys provisioned as keyring 0x502/0x503. */
#define PSP2_SECURE_NVS_KEY_SIZE 16
extern bool psp2_secure_nvs_keys_set;
extern uint8_t psp2_secure_nvs_keys[2][PSP2_SECURE_NVS_KEY_SIZE];
extern uint8_t psp2_ernie_session_key[16];
void psp2_npdrm_patch_moduli(uint32_t text_va);
/*
 * Encrypted SceMsif ECDSA table produced by tools/mkmsif.py.  The table keeps
 * the firmware's curve and substitutes only a public root whose private half
 * is locally owned; SceMsif's genuine portability decrypt and verifier run.
 */
#define PSP2_MSIF_ECDSA_TABLE_SIZE 0xe0
extern bool psp2_msif_ecdsa_root_set;
extern uint8_t psp2_msif_ecdsa_root[PSP2_MSIF_ECDSA_TABLE_SIZE];
void psp2_msif_patch_ecdsa_root(uint32_t text_va);
/* The MAIKA register file at 0xE0000000 that the ARM and the Cmep share. */
typedef struct Psp2Maika Psp2Maika;
typedef void (*Psp2MaikaCry2ArmNotify)(void *opaque, unsigned channel,
                                      uint32_t value);
Psp2Maika *psp2_add_maika(MemoryRegion *sysmem, qemu_irq *pic,
                          DeviceState *cmep);
void psp2_maika_set_arm_notify(Psp2Maika *s,
                               Psp2MaikaCry2ArmNotify notify,
                               void *opaque);
void psp2_maika_arm_write(Psp2Maika *s, hwaddr mailbox_offset,
                          uint32_t value);
#define PSP2_QA_FLAGS_SIZE 0x10
void psp2_maika_apply_first_loader_handoff(Psp2Maika *s,
                                            uint16_t device_type,
                                            const uint8_t *qa_flags,
                                            uint32_t dram_size,
                                            uint32_t system_version);
bool psp2_modexp(uint32_t *result, const uint32_t *base, uint32_t exponent,
                 const uint32_t *mod, unsigned n);
/* Second Loader's QA flag derivation under our own root key (psp2-qaf.c). */
bool psp2_qaf_derive(const uint8_t *nvs, size_t nvs_len,
                     const uint8_t *second_loader, size_t second_loader_len,
                     const uint8_t *root_modulus, const uint8_t *console_id,
                     const uint8_t *dipsw, uint8_t *flags, const char **why);
void psp2_secmon_connect_maika(Psp2Maika *maika);
void psp2_cmep_set_reset(DeviceState *dev, bool assert_reset);

/* Venezia, the MeP media processor (psp2-venezia.c). */
DeviceState *psp2_add_venezia(void);
DeviceState *psp2_add_vip(void);
void psp2_vip_set_reset(DeviceState *dev, bool assert_reset);
void psp2_vip_mailbox_irq(DeviceState *dev, unsigned pu, bool asserted);
void psp2_vip_trace(DeviceState *dev, const char *what, unsigned n, uint32_t value);
void psp2_venezia_set_reset(DeviceState *dev, bool assert_reset);
/* The mailbox interrupt into Venezia (source 15), a level: see psp2-venezia.c. */
void psp2_venezia_mailbox_irq(DeviceState *dev, bool asserted);
/* Window n of Venezia's public (0xC0000000) or 0xF0000000 mirror, set by ScePervasive2Reg. */
void psp2_venezia_set_window(DeviceState *dev, bool public_memory, unsigned n,
                             bool enabled, uint32_t pa);
void psp2_io_set_venezia(DeviceState *dev);
void psp2_io_set_vip(DeviceState *dev);
/* The SGX543MP4+ GPU and its microkernel (psp2-sgx.c). */
void psp2_add_sgx(MemoryRegion *sysmem, qemu_irq *pic);
bool psp2_cmep_is_running(DeviceState *dev);
uint32_t psp2_cmep_pc(DeviceState *dev);
/*
 * The DevKit communication processor board (psp2-cp.c), booting from its own
 * eMMC, with UART0-2 on @uart and the SDIO cards of the debug SDIO controllers
 * @debug_sdio[0] and [1] on its SDIA and SDIB hosts.  With @usb, an HLE USB
 * host at the far end of the board's USB cable carries the gadget's bulk
 * endpoints to and from that chardev.
 */
DeviceState *psp2_add_cp(DriveInfo *emmc, Chardev **uart, DeviceState **debug_sdio,
                         Chardev *usb);
/* GIO pin @pin of the CP board: the input the board drives, and where its output goes. */
qemu_irq psp2_cp_gio_input(DeviceState *cp, unsigned pin);
void psp2_cp_gio_output(DeviceState *cp, unsigned pin, qemu_irq irq);
/* CP GIO pins wired to the Vita side */
#define PSP2_CP_GIO_VITA_RESET          49      /* F0021: low resets Ernie */
#define PSP2_CP_GIO_VITA_POWER_SENSE    50      /* F0006: high while the Vita is on */
#define PSP2_CP_GIO_VITA_POWER_KEY      75      /* F0023: a high pulse powers the Vita on */

/*
 * A DevKit's CP board has its own supply: the Vita's resets and power cuts go
 * through psp2_vita_power(), which resets the Vita side only.  While such a
 * reset runs, psp2_resetting_vita_only is set and the CP board skips it.
 * psp2_vita_power(false) leaves the Vita's cores held off until
 * psp2_vita_power(true) starts them from reset.
 */
extern bool psp2_resetting_vita_only;
void psp2_vita_power(bool on);
bool psp2_vita_powered(void);
/*
 * Ernie's UART to the CP board (psp2-io.c): the chardev that stands for the CP
 * UART2's far end, copying what crosses to @tap if it is set, and the CP pins
 * it answers to.
 */
Chardev *psp2_syscon_cp_link(Chardev *tap);
void psp2_syscon_cp_wire(DeviceState *cp);

/* One MeP core (hw/arm/mep/mep-core.h), migrated by both the Cmep and Venezia. */
extern const VMStateDescription vmstate_psp2_mep_cpu;

bool psp2_oled_visible(void);
/* The ADV7533 answers on the HDMI port and its transmitter is powered up. */
bool psp2_hdmi_visible(void);
/* DSI head @head's Pervasive gate, reset and PLL are set up for it to run. */
bool psp2_pervasive_dsi_clocked(int head);
bool psp2_pervasive_csi_clocked(unsigned port);
bool psp2_pervasive_csi_in_reset(unsigned port);
/* The SGX core clock BaseClk +0x10 selects, in Hz. */
uint32_t psp2_pervasive_gpu_hz(void);

#endif /* HW_ARM_PSP2_H */
