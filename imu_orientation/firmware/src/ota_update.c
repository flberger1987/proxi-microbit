/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BLE OTA Firmware Update Module
 *
 * Implements block-by-block firmware transfer with:
 * - CRC16 per-block validation
 * - Resume capability after connection loss
 * - Full CRC32 validation before commit
 * - Firmware backup to host
 * - Boot pointer switch (A/B slot)
 */

#include "fft_service.h"
#include "mag_fft.h"
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/sys/crc.h>
#include <string.h>
#include <stdlib.h>

#include "ota_update.h"
#include "boot_control.h"
#include "robot_state.h"
#include "ble_central.h"
#include "motor_driver.h"
#include "sensors.h"
#include "version.h"
#include <zephyr/sys/reboot.h>

/* Thread ID getters from other modules */
extern k_tid_t sensors_get_thread_id(void);
extern k_tid_t telemetry_get_thread_id(void);

/* Track if threads are suspended */
static bool threads_suspended = false;

/* Flash device */
#define FLASH_DEVICE DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller))

/* Page size for nRF52833 */
#define FLASH_PAGE_SIZE 4096

/* OTA State persistence magic */
#define OTA_PERSIST_MAGIC 0x4F544153  /* "OTAS" */
#define OTA_PERSIST_VERSION 2
/* 128 blocks = seven complete flash pages. Power loss never commits a RAM-only tail. */
#define CHECKPOINT_BLOCKS 128U
_Static_assert((CHECKPOINT_BLOCKS * OTA_BLOCK_SIZE) % FLASH_PAGE_SIZE == 0, "OTA checkpoint alignment");

/* Page buffer for accumulating blocks before flash write */
static uint8_t page_buffer[FLASH_PAGE_SIZE] __aligned(4);
static uint16_t page_buffer_offset;
static uint32_t page_buffer_addr;  /* Flash address for current page */

/* OTA context */
static struct {
    enum ota_state state;
    uint8_t target_slot;
    uint16_t last_block;
    uint16_t total_blocks;
    uint16_t write_batch;
    uint32_t firmware_size;
    uint32_t expected_crc;
    uint32_t bytes_received;
    uint32_t slot_addr;
    uint32_t slot_size;
    char version[16];

    /* Backup state */
    uint16_t backup_block;
    uint16_t backup_total_blocks;
    uint32_t backup_size;

} ota_ctx;

/* Persistent state structure (stored at OTA_STATE_ADDR) */
struct ota_persist_state {
    uint32_t magic;
    uint8_t version;
    uint8_t state;
    uint8_t target_slot;
    uint8_t reserved;
    uint16_t last_block;
    uint16_t total_blocks;
    uint32_t firmware_size;
    uint32_t expected_crc;
    uint32_t bytes_received;
    char firmware_version[16];
    uint32_t checksum;
} __packed;

/* Send callback */
static ota_send_callback_t send_callback;

/* Response buffer */
static uint8_t resp_buf[OTA_MAX_PACKET];

/* =========================================================================
 * Thread Suspend/Resume for OTA
 *
 * During OTA we suspend non-essential threads to give flash operations
 * CPU time and prevent interference. The scheduler handles blocking.
 * ========================================================================= */

/**
 * Suspend non-essential threads during OTA
 */
static void ota_suspend_threads(void)
{
    if (threads_suspended) {
        return;
    }

    k_tid_t tid;

    /* Suspend sensor thread */
    tid = sensors_get_thread_id();
    if (tid) {
        k_thread_suspend(tid);
    }

    /* Keep the disarmed motor worker running. Suspending it while holding
     * the output lock can deadlock an HID disconnect callback. */
    /* IR and navigation pause at loop boundaries. Never suspend either
     * while P12 is high or the navigation mutex is held. */
    /* Suspend telemetry thread */
    tid = telemetry_get_thread_id();
    if (tid) {
        k_thread_suspend(tid);
    }

    threads_suspended = true;
}

/**
 * Resume threads after OTA completes or aborts
 */
static void ota_resume_threads(void)
{
    robot_end_update(ble_central_is_connected());
    if (!threads_suspended) {
        return;
    }

    k_tid_t tid;

    /* Resume in reverse order */
    tid = telemetry_get_thread_id();
    if (tid) {
        k_thread_resume(tid);
    }

    tid = sensors_get_thread_id();
    if (tid) {
        k_thread_resume(tid);
    }

    threads_suspended = false;
}

/* =========================================================================
 * CRC Functions
 * ========================================================================= */

/**
 * CRC16-CCITT (polynomial 0x1021, init 0xFFFF)
 * Used for per-block validation
 */
static uint16_t ota_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}

/**
 * CRC32-IEEE (uses Zephyr's crc32_ieee)
 * Used for full firmware validation
 */
static int calc_firmware_crc32(uint32_t addr, uint32_t size, uint32_t *result)
{
    const struct device *flash_dev = FLASH_DEVICE;
    uint32_t crc = 0;
    uint8_t buf[256];
    uint32_t remaining = size;
    uint32_t offset = 0;

    while (remaining > 0) {
        size_t chunk = MIN(remaining, sizeof(buf));
        int ret = flash_read(flash_dev, addr + offset, buf, chunk);
        if (ret != 0) {
            return ret;
        }

        crc = crc32_ieee_update(crc, buf, chunk);
        offset += chunk;
        remaining -= chunk;
    }

    *result = crc;
    return 0;
}

/* =========================================================================
 * Flash Operations
 * ========================================================================= */

/* Keep the current slot intact. Inspect only one aligned destination page
 * at a time, including the 0xff padding on the last page. */
static bool erased(const uint8_t *data, size_t n)
{
    while (n--)
        if (*data++ != 0xff)
            return false;
    return true;
}

static int compare_page(bool *same, bool *blank)
{
    uint8_t part[256];
    *same = *blank = true;
    for (size_t pos = 0; pos < FLASH_PAGE_SIZE; pos += sizeof(part)) {
        int rc = flash_read(FLASH_DEVICE, page_buffer_addr + pos, part, sizeof(part));
        if (rc)
            return rc;
        if (*same && memcmp(part, page_buffer + pos, sizeof(part)))
            *same = false;
        if (*blank && !erased(part, sizeof(part)))
            *blank = false;
    }
    return 0;
}

/* A single 4096-byte write on nRF52833 overran a peripheral event
 * during OTA (lll_peripheral.c, LL_ASSERT_OVERHEAD). Limit the work per
 * driver call even with the radio ticker enabled. Keep the 4 KiB compare,
 * on-demand erase and readback, and leave the radio time between batches. */
#ifdef CONFIG_SOC_FLASH_NRF_RADIO_SYNC_TICKER
#define ERASE_GAP_MS 15
#define WRITE_GAP_MS 5
#else
#define ERASE_GAP_MS 50
#define WRITE_GAP_MS 30
#endif

static int flush_page_buffer(void)
{
    if (!page_buffer_offset)
        return 0;

    const struct device *dev = FLASH_DEVICE;
    if (!device_is_ready(dev) || page_buffer_addr % FLASH_PAGE_SIZE ||
        ota_ctx.target_slot != boot_control_get_inactive_slot() ||
        page_buffer_addr < ota_ctx.slot_addr ||
        page_buffer_addr - ota_ctx.slot_addr > ota_ctx.slot_size - FLASH_PAGE_SIZE)
        return -EINVAL;

    bool same, blank;
    int rc = compare_page(&same, &blank);
    if (rc)
        return rc;
    if (!same) {
        /* Erase on demand, after receiving the replacement page. A reboot
         * can leave any mix of old, blank and programmed pages in the tail. */
        if (!blank) {
            rc = flash_erase(dev, page_buffer_addr, FLASH_PAGE_SIZE);
            if (rc)
                return rc;
            k_sleep(K_MSEC(ERASE_GAP_MS));
        }

        size_t length = (page_buffer_offset + 3u) & ~3u;
        /* Always stop at the current page end, including for 384-byte batches. */
        const size_t batch = ota_ctx.write_batch;
        for (size_t pos = 0; pos < length; pos += batch) {
            size_t n = MIN(batch, length - pos);
            if (erased(page_buffer + pos, n))
                continue;
            rc = flash_write(dev, page_buffer_addr + pos, page_buffer + pos, n);
            if (rc)
                return rc;
            k_sleep(K_MSEC(pos + n < length ? 5 : WRITE_GAP_MS));
        }

        rc = compare_page(&same, &blank);
        if (rc || !same)
            return -EIO;
    }

    page_buffer_addr += FLASH_PAGE_SIZE;
    page_buffer_offset = 0;
    memset(page_buffer, 0xff, sizeof(page_buffer));
    return 0;
}

/**
 * Add data to page buffer, flush when full
 */
static int buffer_write(const uint8_t *data, size_t len)
{
    while (len > 0) {
        size_t space = FLASH_PAGE_SIZE - page_buffer_offset;
        size_t copy = MIN(len, space);

        memcpy(&page_buffer[page_buffer_offset], data, copy);
        page_buffer_offset += copy;
        data += copy;
        len -= copy;

        if (page_buffer_offset >= FLASH_PAGE_SIZE) {
            int ret = flush_page_buffer();
            if (ret != 0) {
                return ret;
            }
        }
    }

    return 0;
}

/* =========================================================================
 * State Persistence
 * ========================================================================= */

/**
 * Calculate checksum for persist state
 */
static uint32_t calc_persist_checksum(const struct ota_persist_state *ps)
{
    size_t len = sizeof(*ps) - sizeof(ps->checksum);
    return crc32_ieee((const uint8_t *)ps, len);
}

/* Append complete, checksummed v2 records within the existing page. Keep
 * the previous durable position if power fails during a checkpoint write. */
static uint32_t checkpoint_offset;
_Static_assert(sizeof(struct ota_persist_state) % 4 == 0, "aligned OTA checkpoint");
_Static_assert((2 + SLOT_A_SIZE / (OTA_BLOCK_SIZE * CHECKPOINT_BLOCKS)) *
               sizeof(struct ota_persist_state) <= OTA_STATE_SIZE, "OTA checkpoint capacity");

/**
 * Save OTA state to flash for resume capability
 */
static int save_ota_state(void)
{
    const struct device *flash_dev = FLASH_DEVICE;
    struct ota_persist_state ps;

    if (!device_is_ready(flash_dev)) {
        return -ENODEV;
    }

    ps.magic = OTA_PERSIST_MAGIC;
    ps.version = OTA_PERSIST_VERSION;
    /* The BLE disconnect callback may already have marked the live session
     * suspended. Persist the completed operation, not that transient state. */
    ps.state = ota_ctx.last_block == ota_ctx.total_blocks ? OTA_STATE_VALIDATE : OTA_STATE_TRANSFER;
    ps.target_slot = ota_ctx.target_slot;
    ps.reserved = 0;
    ps.last_block = ota_ctx.last_block;
    ps.total_blocks = ota_ctx.total_blocks;
    ps.firmware_size = ota_ctx.firmware_size;
    ps.expected_crc = ota_ctx.expected_crc;
    ps.bytes_received = ota_ctx.bytes_received;
    memcpy(ps.firmware_version, ota_ctx.version, sizeof(ps.firmware_version));
    ps.checksum = calc_persist_checksum(&ps);

    if (checkpoint_offset > OTA_STATE_SIZE - sizeof(ps))
        return -ENOSPC;
    uint32_t addr = OTA_STATE_ADDR + checkpoint_offset;
    struct ota_persist_state check;
    int rc = flash_write(flash_dev, addr, &ps, sizeof(ps));
    if (rc)
        return rc;
    rc = flash_read(flash_dev, addr, &check, sizeof(check));
    if (rc || memcmp(&ps, &check, sizeof(ps)))
        return -EIO;
    checkpoint_offset += sizeof(ps);
    return 0;
}

static int load_ota_state(void)
{
    const struct device *dev = FLASH_DEVICE;
    if (!device_is_ready(dev))
        return -ENODEV;

    struct ota_persist_state ps = {0};
    checkpoint_offset = 0;
    while (checkpoint_offset <= OTA_STATE_SIZE - sizeof(ps)) {
        struct ota_persist_state item;
        int ret = flash_read(dev, OTA_STATE_ADDR + checkpoint_offset, &item, sizeof(item));
        if (ret)
            return ret;
        if (erased((const uint8_t *)&item, sizeof(item)))
            break;
        checkpoint_offset += sizeof(item);
        if (item.magic != OTA_PERSIST_MAGIC || item.version != OTA_PERSIST_VERSION ||
            item.checksum != calc_persist_checksum(&item)) {
            if (!ps.magic)
                return -EINVAL;
            continue; /* Never write over a torn record. */
        }
        if (ps.magic && (item.target_slot != ps.target_slot ||
                         item.expected_crc != ps.expected_crc ||
                         item.firmware_size != ps.firmware_size ||
                         memcmp(item.firmware_version, ps.firmware_version, sizeof(ps.firmware_version)) ||
                         item.last_block <= ps.last_block))
            return -EINVAL;
        ps = item;
    }
    if (!ps.magic)
        return -ENOENT;

    bool complete = ps.state == OTA_STATE_VALIDATE;
    if (ps.target_slot != boot_control_get_inactive_slot() ||
        boot_control_is_slot_valid(ps.target_slot) ||
        ps.firmware_size < 8 || ps.firmware_size > boot_control_get_slot_size(ps.target_slot) ||
        ps.total_blocks != (ps.firmware_size + OTA_BLOCK_SIZE - 1) / OTA_BLOCK_SIZE ||
        (complete ? (ps.last_block != ps.total_blocks || ps.bytes_received != ps.firmware_size)
                  : (ps.state != OTA_STATE_TRANSFER || ps.last_block >= ps.total_blocks ||
                     ps.last_block % CHECKPOINT_BLOCKS ||
                     ps.bytes_received != ps.last_block * OTA_BLOCK_SIZE))) return -EINVAL;

    memcpy(ota_ctx.version, ps.firmware_version, sizeof(ota_ctx.version));
    ota_ctx.version[15] = 0;
    /* Restore state */
    ota_ctx.state = ps.state;
    ota_ctx.target_slot = ps.target_slot;
    ota_ctx.last_block = ps.last_block;
    ota_ctx.total_blocks = ps.total_blocks;
    ota_ctx.firmware_size = ps.firmware_size;
    ota_ctx.expected_crc = ps.expected_crc;
    ota_ctx.bytes_received = ps.bytes_received;
    ota_ctx.slot_addr = boot_control_get_slot_addr(ota_ctx.target_slot);
    ota_ctx.slot_size = boot_control_get_slot_size(ota_ctx.target_slot);

    page_buffer_addr = ota_ctx.slot_addr + ps.bytes_received;
    page_buffer_offset = 0;
    memset(page_buffer, 0xff, sizeof(page_buffer));
    return 0;
}

/**
 * Clear saved OTA state
 */
static int clear_ota_state(void)
{
    const struct device *flash_dev = FLASH_DEVICE;

    if (!device_is_ready(flash_dev)) {
        return -ENODEV;
    }

    int rc = flash_erase(flash_dev, OTA_STATE_ADDR, OTA_STATE_SIZE);
    if (!rc)
        checkpoint_offset = 0;
    return rc;
}

/* =========================================================================
 * Response Helpers
 * ========================================================================= */

/**
 * Send response packet
 */
static int send_response(const uint8_t *data, uint16_t len)
{
    if (!send_callback) {
        return -EINVAL;
    }
    return send_callback(data, len);
}

/**
 * Send simple error response
 */
static int send_error(uint8_t error_code)
{
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_ERROR;
    resp_buf[2] = error_code;
    return send_response(resp_buf, 3);
}

/**
 * Send ACK for received block
 */
static int send_ack(uint16_t block_num)
{
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_ACK;
    resp_buf[2] = block_num & 0xFF;
    resp_buf[3] = (block_num >> 8) & 0xFF;
    return send_response(resp_buf, 4);
}

/**
 * Send NAK for failed block
 */
static int send_nak(uint16_t block_num, uint8_t error)
{
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_NAK;
    resp_buf[2] = block_num & 0xFF;
    resp_buf[3] = (block_num >> 8) & 0xFF;
    resp_buf[4] = error;
    return send_response(resp_buf, 5);
}

/**
 * Send current status
 */
static int send_status(uint8_t resp_type)
{
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = resp_type;

    struct ota_status *status = (struct ota_status *)&resp_buf[2];
    status->state = ota_ctx.state;
    status->target_slot = ota_ctx.state == OTA_STATE_IDLE ?
                          boot_control_get_inactive_slot() : ota_ctx.target_slot;
    status->last_block = ota_ctx.last_block;
    status->total_blocks = ota_ctx.total_blocks;
    status->firmware_size = ota_ctx.firmware_size;
    status->expected_crc = ota_ctx.expected_crc;
    status->bytes_received = ota_ctx.bytes_received;

    return send_response(resp_buf, 2 + sizeof(struct ota_status));
}

/* =========================================================================
 * Command Handlers
 * ========================================================================= */

/**
 * Handle OTA_CMD_INIT - Start new OTA transfer
 */
static int handle_cmd_init(const uint8_t *data, uint16_t len)
{
    /* Larger writes are opt-in per new transfer. They are never persisted.
     * A reconnect or cold resume always uses the proven 256-byte path. */
    const uint16_t base = 2 + sizeof(struct ota_init_payload);
    uint16_t batch = OTA_WRITE_DEFAULT;
    if (len == base + 2 && data[1] == OTA_CMD_INIT) {
        batch = data[base] | (data[base + 1] << 8);
        if (batch > OTA_WRITE_MAX || (batch != 256 && batch != 384 && batch != 512))
            return send_error(OTA_ERR_INVALID);
    } else if (len != base) {
        return send_error(OTA_ERR_INVALID);
    }

    if (ota_ctx.state != OTA_STATE_IDLE && ota_ctx.state != OTA_STATE_SUSPENDED) {
        return send_error(OTA_ERR_STATE);
    }

    const struct ota_init_payload *init = (const struct ota_init_payload *)&data[2];

    if (boot_control_init()) return send_error(OTA_ERR_FLASH);
#if defined(CONFIG_FLASH_LOAD_OFFSET)
    /* Also protect the running image when the bootloader used a fallback slot. */
    if (boot_control_get_slot_addr(boot_control_get_active_slot()) != CONFIG_FLASH_LOAD_OFFSET)
        return send_error(OTA_ERR_STATE);
#endif
    bool resume = data[1] == OTA_CMD_RESUME;
    if (resume && (ota_ctx.state != OTA_STATE_SUSPENDED ||
                   ota_ctx.target_slot != boot_control_get_inactive_slot() ||
                   ota_ctx.firmware_size != init->size || ota_ctx.expected_crc != init->crc32 ||
                   strncmp(ota_ctx.version, init->version, 15))) {
        return send_error(OTA_ERR_STATE);
    }
    if (!resume && (init->size < 8 ||
        init->size > boot_control_get_slot_size(boot_control_get_inactive_slot()))) {
        return send_error(OTA_ERR_SIZE);
    }
    /* The interlock must precede the first flash change, including the
     * checkpoint erase and boot-control write. Status is read-only. */
    if (!robot_begin_update()) return send_error(OTA_ERR_STATE);
    if (!resume && (clear_ota_state() ||
                    boot_control_mark_slot_invalid(boot_control_get_inactive_slot()))) {
        robot_end_update(ble_central_is_connected());
        return send_error(OTA_ERR_FLASH);
    }
    ota_ctx.write_batch = batch;
    ota_ctx.target_slot = boot_control_get_inactive_slot();
    ota_ctx.slot_addr = boot_control_get_slot_addr(ota_ctx.target_slot);
    ota_ctx.slot_size = boot_control_get_slot_size(ota_ctx.target_slot);

    /* Store parameters */
    if (!resume) {
        ota_ctx.firmware_size = init->size;
        ota_ctx.expected_crc = init->crc32;
        ota_ctx.total_blocks = (init->size + OTA_BLOCK_SIZE - 1) / OTA_BLOCK_SIZE;
        ota_ctx.last_block = 0;
        ota_ctx.bytes_received = 0;
        memcpy(ota_ctx.version, init->version, sizeof(ota_ctx.version));
        ota_ctx.version[15] = 0;
        page_buffer_addr = ota_ctx.slot_addr;
        page_buffer_offset = 0;
        memset(page_buffer, 0xff, sizeof(page_buffer));
    }
    ota_display_progress(0);
    ota_suspend_threads();
    ota_ctx.state = ota_ctx.bytes_received == init->size ? OTA_STATE_VALIDATE : OTA_STATE_TRANSFER;
    if (!resume && save_ota_state()) {
        ota_ctx.state = OTA_STATE_IDLE;
        ota_resume_threads();
        return send_error(OTA_ERR_FLASH);
    }
    return send_status(OTA_RESP_READY);
}

/**
 * Handle OTA_CMD_DATA - Receive data block
 */
static int handle_cmd_data(const uint8_t *data, uint16_t len)
{
    /* Re-ack a lost final response without programming the page twice. */
    if (ota_ctx.state != OTA_STATE_TRANSFER && ota_ctx.state != OTA_STATE_VALIDATE)
        return send_error(OTA_ERR_STATE);

    /* Minimum: magic(1) + cmd(1) + block_num(2) + crc16(2) + at least 1 byte data */
    if (len < 7) {
        return send_error(OTA_ERR_INVALID);
    }

    uint16_t block_num = data[2] | (data[3] << 8);
    uint16_t block_crc = data[4] | (data[5] << 8);
    const uint8_t *block_data = &data[6];
    uint16_t block_len = len - 6;

    /* Check block number */
    uint16_t expected_block = ota_ctx.last_block + 1;

    if (block_len > OTA_BLOCK_SIZE || ota_crc16_ccitt(block_data, block_len) != block_crc)
        return send_nak(block_num, OTA_ERR_CRC);
    if (block_num && block_num == ota_ctx.last_block) {
        uint32_t accepted = ota_ctx.bytes_received - (block_num - 1U) * OTA_BLOCK_SIZE;
        if (block_len != OTA_BLOCK_SIZE && block_len != accepted)
            return send_nak(block_num, OTA_ERR_SIZE);
        return send_ack(block_num);
    }
    if (block_num != expected_block || block_num > ota_ctx.total_blocks)
        return send_nak(block_num, OTA_ERR_SEQUENCE);

    /* Check if this is the last block with padding */
    uint32_t remaining = ota_ctx.firmware_size - ota_ctx.bytes_received;
    if (block_len != OTA_BLOCK_SIZE && block_len != MIN(remaining, OTA_BLOCK_SIZE))
        return send_nak(block_num, OTA_ERR_SIZE);
    if (remaining < block_len) {
        block_len = remaining;  /* Truncate to actual firmware size */
    }

    /* Write to page buffer */
    int ret = buffer_write(block_data, block_len);
    if (ret != 0) {
        /* CRITICAL: Resume threads on flash error! */
        ota_resume_threads();
        ota_ctx.state = OTA_STATE_IDLE;
        clear_ota_state();
        return send_nak(block_num, OTA_ERR_FLASH);
    }

    ota_ctx.last_block = block_num;
    ota_ctx.bytes_received += block_len;

    /* Update progress display only every 44 blocks (~4% = 1 LED per update) */
    if ((block_num % 44) == 0 || block_num == ota_ctx.total_blocks) {
        ota_display_progress(ota_get_progress());
    }

    /* Check if transfer complete */
    if (block_num == ota_ctx.total_blocks) {
        /* Flush remaining data */
        ret = flush_page_buffer();
        if (ret != 0) {
            /* CRITICAL: Resume threads on final flush error! */
            ota_resume_threads();
            ota_ctx.state = OTA_STATE_IDLE;
            clear_ota_state();
            return send_nak(block_num, OTA_ERR_FLASH);
        }

        ota_ctx.state = OTA_STATE_VALIDATE;
    }

    if ((block_num == ota_ctx.total_blocks || block_num % CHECKPOINT_BLOCKS == 0) &&
        save_ota_state()) {
        ota_ctx.state = OTA_STATE_IDLE;
        ota_resume_threads();
        return send_nak(block_num, OTA_ERR_FLASH);
    }
    return send_ack(block_num);
}

/**
 * Handle OTA_CMD_QUERY - Return status for resume
 */
static int handle_cmd_query(const uint8_t *data, uint16_t len)
{
    ARG_UNUSED(data);
    ARG_UNUSED(len);

    /* Status reads must never arm an update or restart an interrupted transfer. */
    return send_status(OTA_RESP_STATUS);
}

/**
 * Handle OTA_CMD_ABORT - Cancel current OTA
 */
static int handle_cmd_abort(const uint8_t *data, uint16_t len)
{
    ARG_UNUSED(data);
    ARG_UNUSED(len);

    ota_ctx.state = OTA_STATE_ABORT;
    clear_ota_state();

    /* Reset context */
    memset(&ota_ctx, 0, sizeof(ota_ctx));
    ota_ctx.state = OTA_STATE_IDLE;

    /* Resume threads after OTA abort */
    ota_resume_threads();

    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_OK;
    return send_response(resp_buf, 2);
}

/**
 * Verify the same reset vector and CRC32 before staging or activation.
 */
static int handle_cmd_validate(const uint8_t *data, uint16_t len)
{
    if (len != 2 || ota_ctx.state != OTA_STATE_VALIDATE)
        return send_error(OTA_ERR_STATE);

    uint32_t vector[2], actual_crc = 0;
    if (flash_read(FLASH_DEVICE, ota_ctx.slot_addr, vector, sizeof(vector)) ||
        calc_firmware_crc32(ota_ctx.slot_addr, ota_ctx.firmware_size, &actual_crc)) {
        return send_error(OTA_ERR_FLASH);
    }
    if (ota_ctx.target_slot != boot_control_get_inactive_slot() ||
        vector[0] <= 0x20000000u || vector[0] > 0x20020000u || (vector[0] & 3u) ||
        !(vector[1] & 1u) || vector[1] < ota_ctx.slot_addr + sizeof(vector) ||
        vector[1] >= ota_ctx.slot_addr + ota_ctx.firmware_size) {
        ota_display_error();
        clear_ota_state();
        ota_ctx.state = OTA_STATE_IDLE;
        ota_resume_threads();
        return send_error(OTA_ERR_INVALID);
    }

    printk("OTA: CRC exp=0x%08X act=0x%08X\n", ota_ctx.expected_crc, actual_crc);

    if (actual_crc != ota_ctx.expected_crc) {
        printk("OTA: FAIL - CRC mismatch!\n");

        /* Show error animation */
        ota_display_error();

        resp_buf[0] = OTA_MAGIC;
        resp_buf[1] = OTA_RESP_VALID_FAIL;
        memcpy(&resp_buf[2], &ota_ctx.expected_crc, 4);
        memcpy(&resp_buf[6], &actual_crc, 4);

        ota_ctx.state = OTA_STATE_IDLE;
        clear_ota_state();

        /* Resume threads after OTA failure */
        ota_resume_threads();

        return send_response(resp_buf, 10);
    }

    if (data[1] == OTA_CMD_STAGE) {
        /* The final checkpoint is already durable. Leave the slot invalid
         * so even a power cycle cannot select it by its higher version. */
        ota_ctx.state = OTA_STATE_SUSPENDED;
        ota_resume_threads();
        resp_buf[0] = OTA_MAGIC;
        resp_buf[1] = OTA_RESP_STAGED;
        return send_response(resp_buf, 2);
    }

    /* Show success animation */
    ota_display_success();

    /* Parse build number from version string (format: "1.0.0-ble.N")
     * Find last '.' and parse the number after it */
    uint32_t build_num = 0;
    const char *last_dot = strrchr(ota_ctx.version, '.');
    if (last_dot != NULL) {
        build_num = (uint32_t)strtoul(last_dot + 1, NULL, 10);
    }

    /* Mark slot as valid with build number for version tracking */
    int ret = boot_control_mark_slot_valid(ota_ctx.target_slot,
                                           ota_ctx.firmware_size,
                                           ota_ctx.expected_crc,
                                           build_num);
    if (ret != 0) {
        /* CRITICAL: Resume threads on boot control error! */
        ota_resume_threads();
        ota_ctx.state = OTA_STATE_IDLE;
        return send_error(OTA_ERR_FLASH);
    }

    /* Switch boot pointer to new slot */
    ret = boot_control_switch_slot(ota_ctx.target_slot);
    if (ret != 0) {
        /* CRITICAL: Resume threads on boot control error! */
        ota_resume_threads();
        ota_ctx.state = OTA_STATE_IDLE;
        return send_error(OTA_ERR_FLASH);
    }

    /* Clear OTA state - transfer complete */
    clear_ota_state();

    ota_ctx.state = OTA_STATE_COMMIT;

    /* Send success response */
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_VALID_OK;
    send_response(resp_buf, 2);

    /* Give BLE time to send the response before rebooting */
    k_sleep(K_MSEC(500));

    /* Reboot to new firmware */
    sys_reboot(SYS_REBOOT_COLD);

    /* Never reached */
    return 0;
}

/**
 * Handle OTA_CMD_BACKUP_REQ - Start backup of active slot
 */
static int handle_cmd_backup_req(const uint8_t *data, uint16_t len)
{
    ARG_UNUSED(data);

    if (ota_ctx.state != OTA_STATE_IDLE) {
        return send_error(OTA_ERR_STATE);
    }

    uint8_t active_slot = boot_control_get_active_slot();
    ota_ctx.backup_size = boot_control_get_firmware_size(active_slot);

    if (ota_ctx.backup_size == 0) {
        return send_error(OTA_ERR_INVALID);
    }

    if (len != 2) return send_error(OTA_ERR_INVALID);
    if (!robot_begin_update()) return send_error(OTA_ERR_STATE);
    ota_ctx.backup_block = 0;
    ota_ctx.backup_total_blocks = (ota_ctx.backup_size + OTA_BLOCK_SIZE - 1) / OTA_BLOCK_SIZE;
    ota_ctx.slot_addr = boot_control_get_slot_addr(active_slot);
    ota_ctx.state = OTA_STATE_BACKUP;

    /* Send READY response with size and block count */
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_READY;
    memcpy(&resp_buf[2], &ota_ctx.backup_size, 4);
    memcpy(&resp_buf[6], &ota_ctx.backup_total_blocks, 2);

    return send_response(resp_buf, 8);
}

/**
 * Handle OTA_CMD_BACKUP_ACK - Send next backup block
 *
 * Block numbering is 0-based to match Python client expectations.
 * backup_block tracks the NEXT block to send (starts at 0).
 */
static int handle_cmd_backup_ack(const uint8_t *data, uint16_t len)
{
    if (ota_ctx.state != OTA_STATE_BACKUP) {
        return send_error(OTA_ERR_STATE);
    }

    if (len != 4)
        return send_error(OTA_ERR_INVALID);
    /* Permit re-reading missing responses, never skip a block. */
    uint16_t index = data[2] | (data[3] << 8);
    if (index > ota_ctx.backup_block)
        return send_error(OTA_ERR_SEQUENCE);

    /* Check if all blocks have been sent */
    if (index == ota_ctx.backup_total_blocks) {
        /* Backup complete */
        uint32_t crc;
        if (calc_firmware_crc32(ota_ctx.slot_addr, ota_ctx.backup_size, &crc)) {
            ota_ctx.state = OTA_STATE_IDLE;
            robot_end_update(ble_central_is_connected());
            return send_error(OTA_ERR_FLASH);
        }

        resp_buf[0] = OTA_MAGIC;
        resp_buf[1] = OTA_RESP_BACKUP_DONE;
        memcpy(&resp_buf[2], &ota_ctx.backup_size, 4);
        memcpy(&resp_buf[6], &crc, 4);

        ota_ctx.state = OTA_STATE_IDLE;
        robot_end_update(ble_central_is_connected());
        return send_response(resp_buf, 10);
    }

    /* Calculate block offset and length (0-based indexing) */
    uint32_t offset = index * OTA_BLOCK_SIZE;
    uint16_t block_len = OTA_BLOCK_SIZE;

    if (offset + block_len > ota_ctx.backup_size) {
        block_len = ota_ctx.backup_size - offset;
    }

    /* Read block from flash */
    const struct device *flash_dev = FLASH_DEVICE;
    uint8_t block_data[OTA_BLOCK_SIZE];

    int ret = flash_read(flash_dev, ota_ctx.slot_addr + offset, block_data, block_len);
    if (ret != 0) {
        ota_ctx.state = OTA_STATE_IDLE;
        robot_end_update(ble_central_is_connected());
        return send_error(OTA_ERR_FLASH);
    }

    /* Calculate CRC16 */
    uint16_t crc = ota_crc16_ccitt(block_data, block_len);

    /* Build response with current block number (0-based) */
    resp_buf[0] = OTA_MAGIC;
    resp_buf[1] = OTA_RESP_BACKUP_DATA;
    resp_buf[2] = index & 0xFF;
    resp_buf[3] = (index >> 8) & 0xFF;
    resp_buf[4] = crc & 0xFF;
    resp_buf[5] = (crc >> 8) & 0xFF;
    memcpy(&resp_buf[6], block_data, block_len);

    if (index == ota_ctx.backup_block)
        ota_ctx.backup_block++;

    return send_response(resp_buf, 6 + block_len);
}

/* =========================================================================
 * Public API
 * ========================================================================= */

int ota_init(void)
{
    memset(&ota_ctx, 0, sizeof(ota_ctx));
    ota_ctx.state = OTA_STATE_IDLE;

    /* Check for saved state (interrupted transfer) */
    int ret = load_ota_state();
    if (ret == 0 && (ota_ctx.state == OTA_STATE_TRANSFER ||
                     ota_ctx.state == OTA_STATE_VALIDATE)) {
        ota_ctx.state = OTA_STATE_SUSPENDED;
    } else {
        ota_ctx.state = OTA_STATE_IDLE;
    }

    return 0;
}

int ota_process_packet(const uint8_t *data, uint16_t len)
{
    if (!data || len < 2) {
        return -EINVAL;
    }

    if (data[0] != OTA_MAGIC) {
        return -EINVAL;  /* Not an OTA packet */
    }

    uint8_t cmd = data[1];

    switch (cmd) {
    case OTA_CMD_TEST: {
        /* Same link, queue and checksum as DATA. No flash, slot, session,
         * controller state or PWM modification. */
        int8_t walk, turn;
        motor_get_duty(&walk, &turn);
        if (ota_ctx.state != OTA_STATE_IDLE || walk || turn)
            return send_error(OTA_ERR_STATE);
        if (len != 6 + OTA_BLOCK_SIZE)
            return send_error(OTA_ERR_SIZE);
        if (ota_crc16_ccitt(data + 6, OTA_BLOCK_SIZE) != (data[4] | data[5] << 8))
            return send_error(OTA_ERR_CRC);
        resp_buf[0] = OTA_MAGIC;
        resp_buf[1] = OTA_RESP_TEST;
        memcpy(resp_buf + 2, data + 2, 4);
        return send_response(resp_buf, 6);
    }
    case OTA_CMD_RESUME:
    case OTA_CMD_INIT:
        return handle_cmd_init(data, len);

    case OTA_CMD_DATA:
        return handle_cmd_data(data, len);

    case OTA_CMD_QUERY:
        return handle_cmd_query(data, len);

    case OTA_CMD_ABORT:
        if (len != 2) return send_error(OTA_ERR_INVALID);
        if (ota_ctx.state == OTA_STATE_IDLE) return send_response((uint8_t[]){OTA_MAGIC, OTA_RESP_OK}, 2);
        return handle_cmd_abort(data, len);

    case OTA_CMD_STAGE:
    case OTA_CMD_VALIDATE:
        return handle_cmd_validate(data, len);

    case OTA_CMD_BACKUP_REQ:
        return handle_cmd_backup_req(data, len);

    case OTA_CMD_BACKUP_ACK:
        return handle_cmd_backup_ack(data, len);

    default:
        return send_error(OTA_ERR_INVALID);
    }
}

enum ota_state ota_get_state(void)
{
    return ota_ctx.state;
}

bool ota_is_active(void)
{
    return ota_ctx.state != OTA_STATE_IDLE;
}

void ota_on_disconnect(void)
{
    if (ota_ctx.state == OTA_STATE_TRANSFER || ota_ctx.state == OTA_STATE_VALIDATE) {
        ota_ctx.state = OTA_STATE_SUSPENDED;
    } else if (ota_ctx.state == OTA_STATE_BACKUP) {
        ota_ctx.state = OTA_STATE_IDLE;
        robot_end_update(ble_central_is_connected());
    }
}

void ota_on_connect(void)
{
    /* A lost connection can race the last flash write. Reconnects always
     * require an explicit matching RESUME, even when only validation remains. */
    if (ota_ctx.state == OTA_STATE_TRANSFER || ota_ctx.state == OTA_STATE_VALIDATE)
        ota_ctx.state = OTA_STATE_SUSPENDED;
}

int ota_abort(void)
{
    if (ota_ctx.state == OTA_STATE_IDLE) {
        return 0;  /* Nothing to abort */
    }

    return handle_cmd_abort(NULL, 0);
}

uint8_t ota_get_progress(void)
{
    if (ota_ctx.total_blocks == 0) {
        return 0;
    }

    return (uint8_t)((ota_ctx.last_block * 100) / ota_ctx.total_blocks);
}

void ota_set_send_callback(ota_send_callback_t cb)
{
    send_callback = cb;
}

const char *ota_state_name(enum ota_state state)
{
    switch (state) {
    case OTA_STATE_IDLE:      return "IDLE";
    case OTA_STATE_BACKUP:    return "BACKUP";
    case OTA_STATE_ERASE:     return "ERASE";
    case OTA_STATE_TRANSFER:  return "TRANSFER";
    case OTA_STATE_SUSPENDED: return "SUSPENDED";
    case OTA_STATE_VALIDATE:  return "VALIDATE";
    case OTA_STATE_COMMIT:    return "COMMIT";
    case OTA_STATE_ABORT:     return "ABORT";
    default:                  return "UNKNOWN";
    }
}
