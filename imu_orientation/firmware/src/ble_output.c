/*
 * SPDX-License-Identifier: Apache-2.0
 * BLE Output Thread using Nordic UART Service (NUS)
 */

#include "dance.h"
#include "bench.h"
#include "fft_service.h"
#include "mag_fft.h"
#include "ble_output.h"
#include "version.h"
#include "reset_trace.h"
#include "sensors.h"
#include "mag_service.h"
#include "audio.h"
#include "ir_sensors.h"
#include "ir_profile.h"
#include "motor_driver.h"
#include "ble_keyboard.h"
#include "robot_state.h"
#include "smp_bt.h"
#include "serial_output.h"
#include "telemetry.h"
#include "autonomous_nav.h"
#include "ble_central.h"
#include "ota_update.h"
#include "boot_control.h"

#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/services/nus.h>

#include <string.h>
#include <stdio.h>

/* Output thread configuration */
#define BLE_OUTPUT_STACK_SIZE 1536
#define BLE_OUTPUT_PRIORITY 7
#define BLE_OUTPUT_PERIOD_MS 100  /* 10 Hz */

K_THREAD_STACK_DEFINE(ble_output_stack, BLE_OUTPUT_STACK_SIZE);
static struct k_thread ble_output_thread_data;

/* NUS notification state */
static volatile bool nus_notifications_enabled;

/* OTA work queue for async processing
 * Priority 4 = higher than sensors(5), lower than BLE TX(7)
 */
#define OTA_WORKQ_PRIORITY  4
#define OTA_WORKQ_STACK_SIZE 3072
K_THREAD_STACK_DEFINE(ota_workq_stack, OTA_WORKQ_STACK_SIZE);
static struct k_work_q ota_workq;

/* Keep one spare entry for a status query while a flash page is busy.
 * The Bluetooth callback cannot wait for the worker or reuse its buffer. */
struct ota_packet {
    uint16_t length;
    uint8_t bytes[OTA_MAX_PACKET];
};
K_MSGQ_DEFINE(ota_rx, sizeof(struct ota_packet), OTA_RX_WINDOW + 1, 4);
static struct k_work ota_work;
static atomic_t ota_interval_requested;

void ble_output_drop_ota_queue(void)
{
    atomic_clear(&ota_interval_requested);
    k_msgq_purge(&ota_rx);
}

static void ota_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    struct ota_packet p;
    while (!k_msgq_get(&ota_rx, &p, K_NO_WAIT))
        ota_process_packet(p.bytes, p.length);
}

/* NUS callbacks */
static void nus_notif_enabled(bool enabled, void *ctx)
{
    ARG_UNUSED(ctx);

    nus_notifications_enabled = enabled;
    if (enabled) boot_point_record(BOOT_NOTIFY);
}

static void nus_received(struct bt_conn *conn, const void *data, uint16_t len, void *ctx)
{
    ARG_UNUSED(ctx);

    const uint8_t *byte_data = (const uint8_t *)data;

    /* Check for OTA packet (first byte is OTA_MAGIC) */
    if (len > 0 && byte_data[0] == OTA_MAGIC) {
        /* Only the Mac's maintenance connection. A central may decline or
         * adjust the 15 ms request. Neither controller link is changed. */
        const size_t manifest = 2 + sizeof(struct ota_init_payload);
        if (conn && (((len == manifest || len == manifest + 2) && byte_data[1] == OTA_CMD_INIT) ||
                     (len == manifest && byte_data[1] == OTA_CMD_RESUME) ||
                     (len == 2 && byte_data[1] == OTA_CMD_BACKUP_REQ) ||
                     (len == 6 + OTA_BLOCK_SIZE && byte_data[1] == OTA_CMD_TEST)) &&
            atomic_cas(&ota_interval_requested, 0, 1)) {
            (void)bt_conn_le_param_update(conn, BT_LE_CONN_PARAM(12, 12, 0, 400));
        }
        struct ota_packet p = {.length = len};
        if (len <= sizeof(p.bytes)) {
            memcpy(p.bytes, data, len);
            /* Overflow cannot advance the accepted block number. The sender
             * recovers from sequence errors or silence via a status query. */
            if (!k_msgq_put(&ota_rx, &p, K_NO_WAIT))
                k_work_submit_to_queue(&ota_workq, &ota_work);
        }
        return;
    }

    char cmd[172];  /* IRFIT includes two tables, endpoints and CRC. */

    /* Safety check */
    if (len == 0 || len >= sizeof(cmd)) {
        printk("NUS: Command too long (%d bytes, max %zu)\n", len, sizeof(cmd) - 1);
        return;
    }

    /* Copy and null-terminate */
    memcpy(cmd, data, len);
    cmd[len] = '\0';

    /* Remove trailing newline/carriage return */
    while (len > 0 && (cmd[len - 1] == '\n' || cmd[len - 1] == '\r')) {
        cmd[--len] = '\0';
    }

    /* Handle commands */
    if (memchr(cmd, 0, len)) return;
    if (len == 6 && !memcmp(cmd, "PAIR:", 5)) {
        if (!robot_request_pairing(cmd[5]))
            bt_nus_send(conn, "PAIR:BUSY\r\n", 11);
        return;
    }
    if (!strcmp(cmd, "LINK?")) {
        smp_bt_link_info(conn, telemetry_is_enabled() ? 'N' : 'S');
        return;
    }
    if (dance_command(conn, cmd)) return;
    if (dance_active() && (!strncmp(cmd,"FFT:",4) || !strcmp(cmd,"MTRAIN"))) {
        const char *busy = cmd[0]=='F' ? "FFT:BUSY\r\n" : "MAG:BUSY\r\n";
        bt_nus_send(conn,busy,10);
        return;
    }
    if (bench_command(conn, cmd)) return;
    if (!strcmp(cmd, "FFTX") || !strcmp(cmd, "MCANCEL")) bench_cancel();
    if (!strncmp(cmd,"IR",2) && strcmp(cmd,"IRADC") && strcmp(cmd,"IRD")) {
        int8_t walk,turn;
        motor_get_duty(&walk,&turn);
        bool idle=ble_stationary_tools_allowed() && !dance_active() && !bench_active() &&
                !walk&&!turn&&!autonav_is_enabled()&&!kb_pairing()&&!fft_busy()&&
                !mag_training()&&!sensors_is_calibrating()&&!ir_sensors_is_calibrating();
        char result[48];
        int n=ir_profile_command(cmd,idle,result,sizeof(result));
        if(n>0 && n<(int)sizeof(result)){bt_nus_send(conn,result,n);return;}
    }
    if (!strcmp(cmd,"CALSAFE")) {
        bool ok=robot_calibrate_parked();
        bt_nus_send(conn,ok?"CAL:OK\r\n":"CAL:BUSY\r\n",ok?8:10);
        return;
    }
    if (!strcmp(cmd, "HID?") || !strcmp(cmd, "BOOT?")) {
        char status[116];
        int n = cmd[0] == 'B' ? boot_report(status, sizeof(status))
                              : ble_central_status(status, sizeof(status));
        if (n > 0 && n < sizeof(status)) bt_nus_send(conn, status, n);
        return;
    }
    if (!strcmp(cmd,"RADAR?")) { autonav_radar_request(); return; }
    if (fft_command(conn,cmd)) return;
    if (audio_command(conn,cmd)) return;
    if (fft_busy() && (!strcmp(cmd,"MTRAIN") || !strcmp(cmd,"MAPPLY") ||
                       !strcmp(cmd,"MON") || !strcmp(cmd,"MOFF"))) {
        bt_nus_send(conn,"MAG:BUSY\r\n",10);
        return;
    }
    if (mag_service_command(conn, cmd)) return;
    if (strcmp(cmd, "CAL") == 0 || strcmp(cmd, "cal") == 0) {
        /* Start calibration */
        if (!fft_busy() && robot_get_state() == ROBOT_STATE_IDLE && sensors_start_calibration()) {
            bt_nus_send(conn, "CAL:OK\r\n", 8);
        } else {
            bt_nus_send(conn, "CAL:BUSY\r\n", 10);
        }
    } else if (strcmp(cmd, "VER") == 0 || strcmp(cmd, "ver") == 0) {
        boot_point_record(BOOT_VER);
        /* Send firmware version, slot, and boot info */
        extern uint32_t boot_control_get_firmware_version(uint8_t slot);
        char ver_msg[80];
        uint8_t slot = boot_control_get_active_slot();
        int ver_len = snprintf(ver_msg, sizeof(ver_msg),
            "VER:%s,SLOT:%c,A:%u,B:%u,WIN:%u,WB:%u,STAGE:1\r\n",
            FW_VERSION, slot == 0 ? 'A' : 'B',
            boot_control_get_firmware_version(SLOT_A),
            boot_control_get_firmware_version(SLOT_B), OTA_RX_WINDOW, OTA_WRITE_MAX);
        if (ver_len > 0 && ver_len < sizeof(ver_msg)) bt_nus_send(conn, ver_msg, ver_len);
    } else if (strcmp(cmd, "IMU") == 0 || strcmp(cmd, "imu") == 0) {
        /* Toggle IMU streaming */
        bool enabled = !serial_output_is_imu_enabled();
        serial_output_set_imu_enabled(enabled);
        bt_nus_send(conn, enabled ? "IMU:ON\r\n" : "IMU:OFF\r\n",
                    enabled ? 8 : 9);
    } else if (strcmp(cmd, "IMUON") == 0 || strcmp(cmd, "imuon") == 0) {
        /* Enable IMU streaming */
        serial_output_set_imu_enabled(true);
        bt_nus_send(conn, "IMU:ON\r\n", 8);
    } else if (strcmp(cmd, "IMUOFF") == 0 || strcmp(cmd, "imuoff") == 0) {
        /* Disable IMU streaming */
        serial_output_set_imu_enabled(false);
        bt_nus_send(conn, "IMU:OFF\r\n", 9);
    } else if (strcmp(cmd, "IRADC") == 0) {
        struct ir_adc_packet packet;
        ir_sensors_get_adc(&packet);
        bt_nus_send(conn, (const uint8_t *)&packet, sizeof(packet));
    } else if (strcmp(cmd, "IRD") == 0 || strcmp(cmd, "ird") == 0) {
        /* Toggle IR sensor debug output */
        static bool ir_debug_on = true;  /* Matches default in ir_sensors.c */
        ir_debug_on = !ir_debug_on;
        ir_sensors_set_debug(ir_debug_on);
        bt_nus_send(conn, ir_debug_on ? "IRD:ON\r\n" : "IRD:OFF\r\n",
                    ir_debug_on ? 8 : 9);
    } else if (strcmp(cmd, "TELE") == 0 || strcmp(cmd, "tele") == 0) {
        /* Toggle binary telemetry streaming */
        bool enabled = !telemetry_is_enabled();
        telemetry_enable(enabled);
        bt_nus_send(conn, enabled ? "TELE:ON\r\n" : "TELE:OFF\r\n",
                    enabled ? 9 : 10);
    } else if (strcmp(cmd, "TELEON") == 0 || strcmp(cmd, "teleon") == 0) {
        /* Enable binary telemetry */
        telemetry_enable(true);
        bt_nus_send(conn, "TELE:ON\r\n", 9);
    } else if (strcmp(cmd, "TELEOFF") == 0 || strcmp(cmd, "teleoff") == 0) {
        /* Disable binary telemetry */
        telemetry_enable(false);
        bt_nus_send(conn, "TELE:OFF\r\n", 10);
    } else if (strncmp(cmd, "PID:", 4) == 0) {
        /* Parse PID parameters: PID:KP=0.50,KI=0.050,KD=0.10,IMAX=5.0,DMAX=5.0,YMAX=12.0 */
        float kp, ki, kd, i_max, d_max, yaw_max;
        autonav_get_pid_params(&kp, &ki, &kd, &i_max, &d_max, &yaw_max);

        char *param = cmd + 4;
        char *saveptr;
        char *token = strtok_r(param, ",", &saveptr);

        while (token != NULL) {
            if (strncmp(token, "KP=", 3) == 0) {
                kp = strtof(token + 3, NULL);
            } else if (strncmp(token, "KI=", 3) == 0) {
                ki = strtof(token + 3, NULL);
            } else if (strncmp(token, "KD=", 3) == 0) {
                kd = strtof(token + 3, NULL);
            } else if (strncmp(token, "IMAX=", 5) == 0) {
                i_max = strtof(token + 5, NULL);
            } else if (strncmp(token, "DMAX=", 5) == 0) {
                d_max = strtof(token + 5, NULL);
            } else if (strncmp(token, "YMAX=", 5) == 0) {
                yaw_max = strtof(token + 5, NULL);
            }
            token = strtok_r(NULL, ",", &saveptr);
        }

        if (!(kp >= 0 && kp <= 100 && ki >= 0 && ki <= 100 && kd >= 0 && kd <= 100 &&
              i_max >= 0 && i_max <= 100 && d_max >= 0 && d_max <= 100 &&
              yaw_max >= 2 && yaw_max <= 100)) {
            bt_nus_send(conn, "PID:ERR\r\n", 9);
            return;
        }
        autonav_set_pid_params(kp, ki, kd, i_max, d_max, yaw_max);

        char resp[96];
        int resp_len = snprintf(resp, sizeof(resp),
            "PID:KP=%.2f,KI=%.3f,KD=%.2f,IMAX=%.1f,DMAX=%.1f,YMAX=%.1f\r\n",
            (double)kp, (double)ki, (double)kd, (double)i_max, (double)d_max, (double)yaw_max);
        if (resp_len > 0 && resp_len < sizeof(resp)) bt_nus_send(conn, resp, resp_len);
    } else if (strcmp(cmd, "PIDGET") == 0 || strcmp(cmd, "pidget") == 0) {
        /* Get current PID parameters */
        float kp, ki, kd, i_max, d_max, yaw_max;
        autonav_get_pid_params(&kp, &ki, &kd, &i_max, &d_max, &yaw_max);

        char resp[96];
        int resp_len = snprintf(resp, sizeof(resp),
            "PID:KP=%.2f,KI=%.3f,KD=%.2f,IMAX=%.1f,DMAX=%.1f,YMAX=%.1f\r\n",
            (double)kp, (double)ki, (double)kd, (double)i_max, (double)d_max, (double)yaw_max);
        if (resp_len > 0 && resp_len < sizeof(resp)) bt_nus_send(conn, resp, resp_len);
    } else if (strcmp(cmd, "PIDSAVE") == 0 || strcmp(cmd, "pidsave") == 0) {
        /* Save PID parameters to flash */
        int err = autonav_save_pid_params();
        if (err == 0) {
            bt_nus_send(conn, "PID:SAVED\r\n", 11);
        } else {
            bt_nus_send(conn, "PID:ERR\r\n", 9);
        }
    } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        /* List available commands */
        static const char help[] = "CMD:VER,RADAR?,FFT?,VOL?,SFX,CAL,MAG?,MCANCEL,MTRAIN,MAPPLY,MON,MOFF,IMU,IRD,IRADC,TELE,PID,PIDGET,PIDSAVE,HELP\r\n";
        bt_nus_send(conn, help, sizeof(help)-1);
    } else {
        /* Unknown command */
        bt_nus_send(conn, "ERR:UNKNOWN\r\n", 13);
    }
}

static struct bt_nus_cb nus_callbacks = {
    .notif_enabled = nus_notif_enabled,
    .received = nus_received,
};

/* OTA BLE send callback */
static int ota_ble_send(const uint8_t *data, uint16_t len)
{
    return bt_nus_send(NULL, data, len);
}

static void ble_output_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct orientation_data orientation;
    uint32_t last_sent = 0;
    char output_buf[64];
    int ret;
    int len;

    while (1) {
        /* The serial logger owns orientation_msgq. Sampling the snapshot here
         * avoids dividing the samples unpredictably between two consumers. */
        k_msleep(BLE_OUTPUT_PERIOD_MS);
        if (!smp_bt_is_connected() || !nus_notifications_enabled ||
            robot_get_state() == ROBOT_STATE_OTA) continue;
        sensors_get_orientation(&orientation);
        if (last_sent != orientation.timestamp_ms) {
            last_sent = orientation.timestamp_ms;
            /* Format: IMU,<timestamp>,<roll>,<pitch>,<heading>\r\n */
            len = snprintf(output_buf, sizeof(output_buf),
                          "IMU,%u,%.1f,%.1f,%.1f\r\n",
                          orientation.timestamp_ms,
                          (double)orientation.roll,
                          (double)orientation.pitch,
                          (double)orientation.heading);

            if (len > 0 && len < (int)sizeof(output_buf)) {
                ret = bt_nus_send(NULL, output_buf, len);
                if (ret && ret != -ENOTCONN) {
                    printk("NUS: Send failed (err %d)\n", ret);
                }
            }
        }
    }
}

int ble_output_init(void)
{
    int err;

    err = bt_nus_cb_register(&nus_callbacks, NULL);
    if (err) {
        printk("NUS: Failed to register callbacks (err %d)\n", err);
        return err;
    }

    /* Initialize OTA subsystem and set BLE send callback */
    err = ota_init();
    if (err) {
        printk("OTA: Init failed (err %d)\n", err);
        /* Continue anyway - OTA just won't work */
    } else {
        ota_set_send_callback(ota_ble_send);
    }

    return 0;
}

void ble_output_start_thread(void)
{
    /* Initialize dedicated OTA work queue with HIGH priority */
    k_work_queue_init(&ota_workq);
    k_work_queue_start(&ota_workq, ota_workq_stack,
                       K_THREAD_STACK_SIZEOF(ota_workq_stack),
                       OTA_WORKQ_PRIORITY, NULL);
    k_thread_name_set(&ota_workq.thread, "ota_workq");

    /* Initialize OTA work item */
    k_work_init(&ota_work, ota_work_handler);

    k_thread_create(&ble_output_thread_data, ble_output_stack,
                    K_THREAD_STACK_SIZEOF(ble_output_stack),
                    ble_output_thread_fn, NULL, NULL, NULL,
                    BLE_OUTPUT_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(&ble_output_thread_data, "ble_out");
}

bool ble_output_is_enabled(void)
{
    return nus_notifications_enabled;
}
