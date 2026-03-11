/**
 * @file main.c
 * @brief Zephyr RTOS CAN Monitor & Logger with LVGL GUI
 *
 * @details
 * This application runs on an ESP32-S3 DevKitC using Zephyr RTOS.
 * It receives CAN frames via the ESP32-S3's built-in TWAI controller
 * (connected to an external TJA1050 CAN transceiver), and displays
 * live frame data and statistics on an ST7735R 160x80 SPI LCD using
 * the LVGL graphics library.
 *
 * ## Hardware
 * - ESP32-S3 DevKitC (main MCU)
 * - TJA1050 CAN transceiver module (3.3V, GPIO1=TX, GPIO2=RX)
 * - ST7735R 160x80 SPI display (GPIO9=CS, GPIO10=MOSI, GPIO12=SCLK,
 *                                GPIO18=DC, GPIO8=RST)
 * - DSD TECH SH-C30A USB-to-CAN adapter (PC side, SocketCAN)
 *
 * ## Architecture
 * Two Zephyr threads run concurrently:
 *  - **CAN RX thread** (priority 2, high): Blocks on a message queue,
 *    processes incoming CAN frames, updates shared state.
 *  - **UI thread** (priority 7, low): Reads shared state, updates LVGL
 *    labels, calls lv_timer_handler() at ~10 Hz.
 *
 * A @c k_msgq bridges the Zephyr CAN driver (which pushes frames on
 * reception) and the CAN RX thread. A @c k_mutex protects the shared
 * "latest frame" variables between the two threads.
 *
 * ## Linux PC Setup
 * @code
 * sudo ip link set can0 type can bitrate 500000
 * sudo ip link set can0 up
 * cansend can0 123#DEADBEEF00112233
 * candump -e can0
 * @endcode
 *
 * @author Dinesh Sreekumar Panicker
 * @author Puneetpal Singh
 */

#include <zephyr/kernel.h>     ///< RTOS primitives: threads, mutex, msgq, sleep
#include <zephyr/device.h>     ///< device_is_ready(), DEVICE_DT_GET()
#include <zephyr/devicetree.h> ///< DT_ALIAS(), DT_CHOSEN() macros
#include <zephyr/sys/printk.h> ///< printk() for UART debug output

#include <zephyr/drivers/can.h>     ///< Zephyr CAN API (works for both TWAI and MCP2515)
#include <zephyr/drivers/display.h> ///< display_blanking_off()

#include <lvgl.h> ///< LVGL graphics library
#include <stdio.h>
#include <string.h>

/**
 * @defgroup can_msgq CAN Message Queue
 * @{
 *
 * @brief Thread-safe FIFO queue bridging the CAN driver and the RX thread.
 *
 * The Zephyr CAN driver calls @c can_add_rx_filter_msgq() to register this
 * queue. Whenever a matching CAN frame arrives (interrupt context), the driver
 * automatically enqueues a copy of the frame here. The CAN RX thread dequeues
 * frames using @c k_msgq_get() with K_FOREVER, so it sleeps until work arrives.
 *
 * Capacity: 64 frames — absorbs bursts without dropping frames even if the
 * RX thread is momentarily delayed by a higher-priority task.
 */
K_MSGQ_DEFINE(can_msgq, sizeof(struct can_frame), 64, 4);
/** @} */

/**
 * @defgroup shared_state Shared State (CAN RX ↔ UI thread)
 * @{
 *
 * @brief Variables shared between the CAN RX thread (writer) and UI thread (reader).
 *
 * Protected by @c latest_lock to prevent data races. The UI thread holds the
 * mutex only for the duration of the copy, keeping the critical section short.
 */

/** @brief Most recently received CAN frame. Written by CAN RX thread. */
static struct can_frame latest_frame;

/** @brief True once at least one valid CAN frame has been received. */
static bool latest_valid;

/** @brief Mutex protecting @c latest_frame and @c latest_valid. */
static struct k_mutex latest_lock;

/**
 * @brief Total number of CAN frames received since boot.
 * Written by CAN RX thread, read by UI thread. Declared volatile to
 * prevent the compiler from caching the value in a register.
 */
static volatile uint32_t rx_count;
/** @} */

/**
 * @defgroup lvgl_widgets LVGL Widget Handles
 * @{
 */
static lv_obj_t *title_label; ///< Top label: "Zephyr CAN Logger"
static lv_obj_t *frame_label; ///< Centre label: latest CAN frame content
static lv_obj_t *stats_label; ///< Bottom label: RX count and frames/sec
/** @} */

/**
 * @brief Format a CAN frame into a human-readable string.
 *
 * Produces output like:
 * @verbatim
 * ID:0x123 DLC:8
 * DATA: DE AD BE EF 00 11 22 33
 * @endverbatim
 *
 * @param[out] out     Destination buffer.
 * @param[in]  out_sz  Size of @p out in bytes.
 * @param[in]  f       Pointer to the CAN frame to format.
 */
static void format_can_frame(char *out, size_t out_sz, const struct can_frame *f)
{
    int n = snprintf(out, out_sz, "ID:0x%03X DLC:%d", f->id, f->dlc);
    n += snprintf(out + n, out_sz - (size_t)n, "\nDATA:");
    for (int i = 0; i < f->dlc && (size_t)n < out_sz; i++)
    {
        n += snprintf(out + n, out_sz - (size_t)n, " %02X", f->data[i]);
    }
}

/* ======================================================================
 * Thread 1: CAN RX processing (high priority)
 * ====================================================================== */

/** @brief Stack size for the CAN RX thread (bytes). */
#define CAN_RX_STACK 2048
K_THREAD_STACK_DEFINE(can_rx_stack, CAN_RX_STACK);
static struct k_thread can_rx_thread;

/**
 * @brief CAN receive worker thread entry point.
 *
 * Blocks indefinitely on @c can_msgq. Each time the Zephyr CAN driver
 * delivers a frame (enqueued from interrupt context via the filter installed
 * in main()), this thread:
 *  1. Increments the total frame counter.
 *  2. Updates the shared @c latest_frame under mutex protection.
 *  3. Prints the frame ID and DLC to UART for debugging.
 *
 * Runs at Zephyr priority **2** (high) so it always preempts the UI thread
 * when a new frame arrives.
 *
 * @param a Unused thread argument.
 * @param b Unused thread argument.
 * @param c Unused thread argument.
 */
static void can_rx_worker(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    printk("CAN RX thread started\n");

    while (1)
    {
        struct can_frame f;

        /* Block here until the driver enqueues a frame */
        if (k_msgq_get(&can_msgq, &f, K_FOREVER) == 0)
        {
            rx_count++;

            /* Update shared state — hold mutex only for the copy */
            k_mutex_lock(&latest_lock, K_FOREVER);
            latest_frame = f;
            latest_valid = true;
            k_mutex_unlock(&latest_lock);

            /* UART debug output */
            printk("RX id=0x%X dlc=%d\n", f.id, f.dlc);
        }
    }
}

/* ======================================================================
 * Thread 2: UI / LVGL (low priority)
 * ====================================================================== */

/** @brief Stack size for the UI thread (bytes). Larger than CAN thread
 *  because LVGL internals use more stack space. */
#define UI_STACK 4096
K_THREAD_STACK_DEFINE(ui_stack, UI_STACK);
static struct k_thread ui_thread;

/**
 * @brief UI worker thread entry point.
 *
 * Initialises the ST7735R display, creates three LVGL label widgets,
 * then enters a 100 ms loop that:
 *  1. Reads the latest CAN frame (under mutex) and updates @c frame_label.
 *  2. Every 1 s, recalculates the frame rate and updates @c stats_label.
 *  3. Calls @c lv_timer_handler() — mandatory for LVGL to flush pending
 *     draw operations to the display buffer and push pixels to the screen.
 *
 * Runs at Zephyr priority **7** (low) so CAN reception always takes
 * priority over screen updates.
 *
 * @param a Unused thread argument.
 * @param b Unused thread argument.
 * @param c Unused thread argument.
 */
static void ui_worker(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    /* Resolve display device from Devicetree chosen node:
     * chosen { zephyr,display = &st7735r_160x80; } in the overlay */
    const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
    if (!device_is_ready(display))
    {
        printk("ERROR: display not ready\n");
        return;
    }

    /* Short delay: gives the SPI display controller time to complete
     * its power-on reset sequence before we start sending commands */
    k_msleep(200);

    /* ---- Create LVGL widgets ---- */
    title_label = lv_label_create(lv_scr_act());
    lv_label_set_text(title_label, "Zephyr CAN Logger");
    lv_obj_align(title_label, LV_ALIGN_TOP_MID, 0, 2);

    frame_label = lv_label_create(lv_scr_act());
    lv_label_set_text(frame_label, "Waiting for CAN frames...");
    lv_obj_align(frame_label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_width(frame_label, 155);
    /* Wrap long lines so the full DATA field fits on the 160 px wide screen */
    lv_label_set_long_mode(frame_label, LV_LABEL_LONG_WRAP);

    stats_label = lv_label_create(lv_scr_act());
    lv_label_set_text(stats_label, "RX:0 FPS:0");
    lv_obj_align(stats_label, LV_ALIGN_BOTTOM_MID, 0, 0);

    /* Un-blank the display (many displays boot in blanked/off state) */
    display_blanking_off(display);

    uint32_t last_ms = k_uptime_get_32();
    uint32_t last_rx = 0;

    while (1)
    {
        /* --- Read latest frame under mutex (short critical section) --- */
        struct can_frame f;
        bool valid = false;

        k_mutex_lock(&latest_lock, K_FOREVER);
        if (latest_valid)
        {
            f = latest_frame; /* local copy */
            valid = true;
        }
        k_mutex_unlock(&latest_lock);

        /* Update frame label only when a frame has been received */
        if (valid)
        {
            char line[128];
            format_can_frame(line, sizeof(line), &f);
            lv_label_set_text(frame_label, line);
        }

        /* --- Update stats label once per second --- */
        uint32_t now = k_uptime_get_32();
        if (now - last_ms >= 1000U)
        {
            uint32_t fps = rx_count - last_rx; /* frames in last second */
            last_rx = rx_count;
            last_ms = now;

            char s[64];
            snprintf(s, sizeof(s), "RX:%u FPS:%u",
                     (unsigned)rx_count, (unsigned)fps);
            lv_label_set_text(stats_label, s);
        }

        /* LVGL render tick — must be called regularly to flush draw calls */
        lv_timer_handler();

        /* Sleep 100 ms → ~10 Hz UI refresh rate */
        k_msleep(100);
    }
}

/* ======================================================================
 * Application Entry Point
 * ====================================================================== */

/**
 * @brief Application main function.
 *
 * Performs the following steps in order:
 *  1. Initialises the shared mutex.
 *  2. Obtains the CAN device handle from Devicetree alias @c can0
 *     (resolved to @c &twai in the overlay — the ESP32-S3 built-in
 *     TWAI controller).
 *  3. Calls @c can_start() to put the TWAI controller into normal
 *     (active) mode — it will now ACK frames on the bus.
 *  4. Installs an accept-all RX filter that routes every incoming frame
 *     into @c can_msgq automatically.
 *  5. Spawns the CAN RX thread (priority 2) and UI thread (priority 7).
 *  6. Idles in a 5-second sleep loop — all work is done in the threads.
 *
 * @return 0 on normal exit (never reached in practice).
 */
int main(void)
{
    printk("BOOT: app started\n");

    k_mutex_init(&latest_lock);

    /* Resolve CAN device from Devicetree:
     * aliases { can0 = &twai; } in the overlay maps this to the
     * ESP32-S3 built-in TWAI controller (espressif,esp32-twai driver) */
    const struct device *can_dev = DEVICE_DT_GET(DT_ALIAS(can0));
    if (!device_is_ready(can_dev))
    {
        printk("ERROR: CAN device not ready\n");
        return 0;
    }

    /* Start the TWAI controller: transitions from STOPPED → ERROR_ACTIVE.
     * After this call the controller participates in bus arbitration and
     * will ACK frames sent by other nodes (e.g. the USB-CAN adapter). */
    int err = can_start(can_dev);
    if (err)
    {
        printk("ERROR: can_start failed (%d)\n", err);
        return 0;
    }

    /* Install an accept-all receive filter.
     * mask = 0 means "don't care about any ID bit" → accept every frame.
     * The driver will push matching frames into can_msgq automatically
     * from interrupt context whenever the TWAI controller raises an RX event. */
    struct can_filter filter = {.flags = 0, .id = 0, .mask = 0};
    int fid = can_add_rx_filter_msgq(can_dev, &can_msgq, &filter);
    if (fid < 0)
    {
        printk("ERROR: can_add_rx_filter_msgq failed (%d)\n", fid);
        return 0;
    }

    printk("CAN started, filter installed id=%d\n", fid);

    /* Spawn CAN RX thread — high priority so it always preempts the UI */
    k_thread_create(&can_rx_thread, can_rx_stack, CAN_RX_STACK,
                    can_rx_worker, NULL, NULL, NULL,
                    2 /* priority */, 0, K_NO_WAIT);

    /* Spawn UI thread — low priority, runs when CAN thread is idle */
    k_thread_create(&ui_thread, ui_stack, UI_STACK,
                    ui_worker, NULL, NULL, NULL,
                    7 /* priority */, 0, K_NO_WAIT);

    /* main() idles — all application logic runs in the two threads above */
    while (1)
    {
        k_sleep(K_SECONDS(5));
    }

    return 0;
}