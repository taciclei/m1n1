/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"
#include "../build/build_tag.h"

#include "../config.h"

#include "adt.h"
#include "aic.h"
#include "cpufreq.h"
#include "display.h"
#include "exception.h"
#include "fb.h"
#include "firmware.h"
#include "gxf.h"
#include "heapblock.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "payload.h"
#include "pcie.h"
#include "pmgr.h"
#include "sep.h"
#include "smc.h"
#include "smp.h"
#include "string.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

struct vector_args next_stage;

const char version_tag[] = "##m1n1_ver##" BUILD_TAG;
const char *const m1n1_version = version_tag + 12;

u32 board_id = ~0, chip_id = ~0;

void get_device_info(void)
{
    const char *model = (const char *)adt_getprop(adt, 0, "model", NULL);
    const char *target = (const char *)adt_getprop(adt, 0, "target-type", NULL);

    printf("Device info:\n");

    if (model)
        printf("  Model: %s\n", model);

    if (target)
        printf("  Target: %s\n", target);

    is_mac = !!strstr(model, "Mac");

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen > 0) {
        if (ADT_GETPROP(adt, chosen, "board-id", &board_id) < 0)
            printf("Failed to find board-id\n");
        if (ADT_GETPROP(adt, chosen, "chip-id", &chip_id) < 0)
            printf("Failed to find chip-id\n");

        printf("  Board-ID: 0x%x\n", board_id);
        printf("  Chip-ID: 0x%x\n", chip_id);
    } else {
        printf("No chosen node!\n");
    }

    printf("\n");
}

void run_actions(void)
{
    bool usb_up = false;

#ifndef BRINGUP
#ifdef EARLY_PROXY_TIMEOUT
    int node = adt_path_offset(adt, "/chosen/asmb");
    u64 lp_sip0 = 0;

    if (node >= 0) {
        ADT_GETPROP(adt, node, "lp-sip0", &lp_sip0);
        printf("Boot policy: sip0 = %ld\n", lp_sip0);
    }

    if (!cur_boot_args.video.display && lp_sip0 == 127) {
        printf("Bringing up USB for early debug...\n");

        usb_init();
        usb_iodev_init();

        usb_up = true;

        printf("Waiting for proxy connection... ");
        for (int i = 0; i < EARLY_PROXY_TIMEOUT * 100; i++) {
            for (int j = 0; j < USB_IODEV_COUNT; j++) {
                iodev_id_t iodev = IODEV_USB0 + j;

                if (!(iodev_get_usage(iodev) & USAGE_UARTPROXY))
                    continue;

                usb_iodev_vuart_setup(iodev);
                iodev_handle_events(iodev);
                if (iodev_can_write(iodev) || iodev_can_write(IODEV_USB_VUART)) {
                    printf(" Connected!\n");
                    uartproxy_run(NULL);
                    return;
                }
            }

            mdelay(10);
            if (i % 100 == 99)
                printf(".");
        }
        printf(" Timed out\n");
    }
#endif
#endif

    printf("Checking for payloads...\n");

    if (payload_run() == 0) {
        printf("Valid payload found\n");
        return;
    }
    fb_set_active(true);

    printf("No valid payload found\n");

#ifndef BRINGUP
    if (!usb_up) {
        usb_init();
        usb_iodev_init();
    }
#endif

    printf("Running proxy...\n");

    uartproxy_run(NULL);
}

void m1n1_main(void)
{
    /* TRITOS 2026-07-08: the framebuffer SCREEN PROBE that used to sit here was
     * removed — it wrote ~8M pixels to cur_boot_args.video.base BEFORE mmu_init
     * (an unconfirmed mapping at that point) and, being uncached + unflushed,
     * was invisible anyway. Observability now comes from the UART: the printf
     * below is m1n1's first output byte on /arm-io/uart0 (macvdmtool serial on
     * an M1/M2 host, or the multi-HPM-patched build on the M4). If a capture
     * shows this banner, m1n1_main() was reached; if not, the crash is in
     * start.S/start.c before here. */
    printf("\n\nm1n1 %s\n", m1n1_version);
    printf("Copyright The Asahi Linux Contributors\n");
    printf("Licensed under the MIT license\n\n");

    printf("Running in EL%lu\n\n", mrs(CurrentEL) >> 2);

    firmware_init();

    heapblock_init();

#ifndef BRINGUP
    if (supports_gxf())
        gxf_init();
    mcc_init();
    mmu_init();
    aic_init();
#endif
    wdt_disable();
#ifndef BRINGUP
    pmgr_init();
#ifdef USE_FB
    display_init();
    // Kick DCP to sleep, so dodgy monitors which cause reconnect cycles don't cause us to lose the
    // framebuffer.
    display_shutdown(DCP_SLEEP_IF_EXTERNAL);
    // On idevice we need to always clear, because otherwise it looks scuffed on white devices
    fb_init(!is_mac);
    fb_display_logo();
#ifdef FB_SILENT_MODE
    fb_set_active(!cur_boot_args.video.display);
#else
    fb_set_active(true);
#endif
#endif

    cpufreq_fixup();
    sep_init();
#endif

    printf("Initialization complete.\n");

    /* TRITOS: hand the ACTIVE framebuffer (m1n1's own scanout — where this very
     * log is shown) to the chainloaded payload via a fixed DRAM word. The
     * payload's FDT parse of /chosen/framebuffer comes back empty on this path,
     * so this direct handoff is the reliable source. Layout @ 0x10030020000
     * (clear of BOOT_LOG @ ...00000 and the WiFi handoff @ ...10000):
     *   [0]=magic 'FBHO'  [1]=base  [2]=stride  [3]=width  [4]=height */
    {
        /* TRITOS 2026-07-08: keep the printf (logs the real scanout base to the
         * UART console), but GUARD the raw write to 0x10030020000 — if that high
         * DRAM address isn't mapped in m1n1's early tables on the cold coih boot
         * (iBoot-loaded, not m1n1_load.py), the write faults → m1n1 crashes →
         * Apple-logo loop. This + the disabled reset-gpios MMIO neutralises ALL
         * pre-run_actions raw writes our fork added on top of stock m1n1. */
        printf("TRITOS: FB handoff base=0x%lx stride=0x%lx %lux%lu\n",
               cur_boot_args.video.base, cur_boot_args.video.stride,
               cur_boot_args.video.width, cur_boot_args.video.height);
        if (0) {
            volatile u64 *fbho = (volatile u64 *)0x10030020000UL;
            fbho[0] = 0x4F484246UL; /* 'FBHO' */
            fbho[1] = cur_boot_args.video.base;
            fbho[2] = cur_boot_args.video.stride;
            fbho[3] = cur_boot_args.video.width;
            fbho[4] = cur_boot_args.video.height;
        }
    }

    /* TRITOS: power on the WiFi (BCM4378) + SD-reader PCIe endpoints via the
     * SMC GPIO rails before chainloading the payload.
     *
     * The Asahi apple-pcie driver normally asserts these pwren GPIOs post-init;
     * m1n1's own pcie_init() does not, and our standalone TritOS payload cannot
     * reach the SMC itself: the always-on SMC RTKit was already handshaked here
     * (display_init -> dcp_init -> smc_init), so when TritOS runs the SMC no
     * longer emits a fresh HELLO and its mailbox stays silent (HW-confirmed
     * 2026-06-21: 0 reply frames, even after an ASC CPU RUN-toggle reset).
     *
     * So do it here, while m1n1's known-good SMC transport is available. The
     * GPIO output level persists across smc_shutdown()/rtkit_quiesce() (same
     * pattern m1n1 already uses for DCP HDMI power in dcp.c). Keys are FourCCs:
     * gP0d = WiFi BCM4378 pwren (PMU GPIO 13), gP1a = SD reader pwren; value
     * 0x01000001 = drive-high (HW-validated 2026-05-06). */
    {
        /* Handoff word at a fixed free-DRAM PA TritOS also reads (just past its
         * 32 KB BOOT_LOG at 0x10030000000): [magic 'PWRE'|smc_ok|r0|r1]. Lets
         * the TritOS panel report whether this m1n1 SMC pwren actually ran. */
        volatile u32 *ho = (volatile u32 *)0x10030010000UL;

        /* Asahi pcie-apple.c order: assert PERST# (reset-gpios) BEFORE powering
         * the endpoint — PCIe devices sample strap/reset state at power-on, so
         * powering with reset already released starts them wrong (HW 2026-06-21:
         * link never trained with pwren-then-reset order). Assert the WiFi/SD
         * device reset-gpios (SoC pinctrl pin4/pin5, active-low → drive LOW) now;
         * pcie_init()'s port loop deasserts them after refclk. */
        /* TRITOS 2026-07-08: DISABLED — this raw MMIO to the PCIe/GPIO pinctrl
         * (0x39b028010) runs BEFORE run_actions/pcie_init, i.e. before that
         * power domain is brought up. On the cold coih boot (iBoot-loaded, not
         * m1n1_load.py) it faults → m1n1 crashes → endless Apple-logo loop
         * (HW 2026-07-08: both combined + stage1 coih builds looped invisibly;
         * stock Asahi m1n1 boots fine as coih — this fork-only WiFi hook was
         * the difference). WiFi is optional for bringing TritOS up; re-enable
         * only after pcie_init has powered the domain. */
        if (0) {
            volatile u32 *wifi_rst = (volatile u32 *)0x39b028010UL; /* pin 4 */
            volatile u32 *sd_rst = (volatile u32 *)0x39b028014UL;   /* pin 5 */
            u32 v = *wifi_rst;
            v &= ~0xfu;
            v |= (1u << 1);
            *wifi_rst = v;
            v = *sd_rst;
            v &= ~0xfu;
            v |= (1u << 1);
            *sd_rst = v;
        }

        /* TRITOS: smc_init() re-handshake hangs the boot (RTKit MMIO fault)
         * on T6001, freezing m1n1 before kboot → proxy fallback. Disabled for
         * the no-WiFi standalone boot; restore smc_init() for WiFi bring-up.
         * The PCIe-optional + payload big-BSS + reset-gpio patches are kept. */
        smc_dev_t *smc = NULL;
        if (smc) {
            /* 0x01000001 (Asahi CMD_OUTPUT_HIGH) ACKed but read back 0x0 —
             * the pin was NOT driven (HW 2026-06-21). m1n1's own dcp.c drives
             * HDMI power with 0x800001 and that works on real HW, so use that
             * proven encoding instead. */
            int r0 = smc_write_u32(smc, 0x67503064 /* "gP0d" */, 0x800001);
            int r1 = smc_write_u32(smc, 0x67503161 /* "gP1a" */, 0x800001);
            printf("TRITOS: SMC pwren WiFi(gP0d)=%d SD(gP1a)=%d\n", r0, r1);
            ho[0] = 0x50575245; /* "PWRE" */
            ho[1] = 1;
            ho[2] = (u32)r0;
            ho[3] = (u32)r1;
            /* Read gP0d back to confirm the pin is actually driven high (the
             * write ACKs code=0 but the BCM link never trains — is the rail
             * really powered?). Store result+value in handoff ho[7]/ho[8]. */
            u32 gp0d_val = 0xdeadbeef;
            int rr = smc_read_u32(smc, 0x67503064 /* "gP0d" */, &gp0d_val);
            printf("TRITOS: SMC readback gP0d rc=%d val=0x%x\n", rr, gp0d_val);
            ho[7] = (u32)rr;
            ho[8] = gp0d_val;
            smc_shutdown(smc);
            /* Let the BCM4378 power rail settle before kboot's pcie_init()
             * deasserts PERST# and trains the link (cold devices need a few
             * tens of ms after pwren). */
            udelay(100000);
            /* NB: the WiFi/SD device reset-gpios (SoC pinctrl pin4/pin5,
             * ACTIVE_LOW) are toggled inside pcie_init()'s per-port sequence
             * (pcie.c) at the correct point — asserted during port setup, then
             * deasserted right before PERST#/LTSSM — not here. Releasing them
             * this early (before refclk) doesn't give the chip a clean reset
             * pulse and the link stays down. */
        } else {
            printf("TRITOS: SMC init failed - WiFi pwren not asserted\n");
            ho[0] = 0x50575245;
            ho[1] = 0;
            ho[2] = 0xffffffff;
            ho[3] = 0xffffffff;
        }
    }

    run_actions();

    if (!next_stage.entry) {
        panic("Nothing to do!\n");
    }

    printf("Preparing to run next stage at %p...\n", next_stage.entry);

    nvme_shutdown();
    exception_shutdown();
#ifndef BRINGUP
    usb_iodev_shutdown();
    /* TRITOS: do NOT shut down the display/framebuffer before vectoring. The
     * chainloaded TritOS writes directly to the active scanout buffer and does
     * not re-init the DCP; if we sleep the DCP / tear down the FB here, the
     * panel freezes on m1n1's last frame and TritOS's output (console + USB-C
     * scan) is written to FB memory that is no longer scanned out = invisible.
     * Keeping the display live is exactly what proxy mode does (where TritOS
     * output WAS visible). */
    /* display_shutdown(DCP_SLEEP_IF_EXTERNAL); */
    /* fb_shutdown(next_stage.restore_logo); */
    mmu_shutdown();
#endif

    printf("Vectoring to next stage...\n");

    next_stage.entry(next_stage.args[0], next_stage.args[1], next_stage.args[2], next_stage.args[3],
                     next_stage.args[4]);

    panic("Next stage returned!\n");
}
