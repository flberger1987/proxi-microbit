/* SPDX-License-Identifier: Apache-2.0
 * stdin commands, stdout lines containing >NUS payload or a JSON snapshot.
 * Each process has its own RAM. Only an explicit test path persists flash. */
#include "world.h"
#include "autonomous_nav.h"
#include "ble_central.h"
#include "boot_control.h"
#include "motor_driver.h"
#include "ir_sensors.h"
#include "sensors.h"
#include "ota_update.h"
#include "sysid.h"
#include "yaw_controller.h"
#include "orientation.h"
#include "nav_core.h"
#include "audio.h"
extern void vp_kb(int);
extern k_tid_t motor_get_thread_id(void), ir_sensors_get_thread_id(void);
/* Defer the OTA worker to exercise multiple BLE writes during a flash stall. */
static bool defer_ota;
static struct k_work *deferred_work;
void vp_submit_work(struct k_work *w)
{
    if (defer_ota)
        deferred_work = w;
    else
        w->fn(w);
}

static int decode(const char *s, uint8_t *dst)
{
    size_t n = strlen(s);
    if (n % 2 || n > 512)
        return -1;
    for (size_t i = 0; i < n; i += 2) {
        unsigned int b;
        if (sscanf(s + i, "%2x", &b) != 1)
            return -1;
        dst[i / 2] = b;
    }
    return (int)n / 2;
}
static void state(void)
{
    struct nav_input in = {0};
    ir_navigation_sample(&in);
    sensors_navigation_sample(&in);
    int8_t a, b;
    motor_get_duty(&a, &b);
    printf("{\"leds\":%u,\"ms\":%u,\"x\":%.3f,\"y\":%.3f,\"angle\":%.3f,\"heading\":%.3f,"
           "\"walk\":%d,\"turn\":%d,\"enabled\":%d,\"nav\":%d,\"stop_icon\":\"%c\",\"connected\":%d,"
           "\"ir\":[%u,%u],\"fast\":[%u,%u],\"valid\":[%d,%d],\"gain\":[%d,%d],"
           "\"collisions\":%d,\"speaker\":%d,\"queue\":%zu,\"pwm\":[%d,%d],"
           "\"slot\":%u,\"slots\":[%d,%d],\"versions\":[%u,%u],\"ota\":%u,\"progress\":%u,"
           "\"flash_ops\":[%u,%u,%u,%u],"
           "\"reboot\":%d,\"robot\":%d,\"calibrating\":%d}\n",
           mb_display_get()->leds, k_uptime_get_32(), sim.x, sim.y, sim.heading, in.heading, sim.walk, sim.turn,
           motor_is_active(), autonav_get_state(),
           autonav_get_state() == AUTONAV_BLOCKED ? autonav_stop_symbol() : '-',
           ble_central_is_connected(), in.left, in.right,
           in.fast_left, in.fast_right, in.ir_ok, in.imu_ok, sim.range[0], sim.range[1],
           sim.contacts, sim.speaker, motor_cmd_q.count, a, b, boot_control_get_active_slot(),
           boot_control_is_slot_valid(0), boot_control_is_slot_valid(1),
           boot_control_get_firmware_version(0), boot_control_get_firmware_version(1),
           ota_get_state(), ota_get_progress(), sim.page_erases, sim.page_writes,
           sim.journal_erases, sim.journal_writes, vp_reboot, robot_get_state(),
           sensors_is_calibrating());
    fflush(stdout);
}
extern int vp_load_mag_cal(const char *, size_t, settings_read_cb, void *);
static int bench_profile(void *arg, void *out, size_t n)
{
    assert(n == sizeof(struct mag_calibration));
    struct mag_calibration c = {.valid=true, .version=MAG_CAL_VERSION,
                                .scale_x=1,.scale_y=1,.scale_z=1};
    memcpy(out, &c, n);
    return (int)n;
}
static struct k_thread main_task = {.name = "main"};

static void command(char *s)
{
    int a, b;
    uint8_t bytes[256];
    if (sscanf(s, "step %d", &a) == 1)
        vp_advance(a);
    else if (sscanf(s, "turn_threshold %d", &a) == 1) {
        /* Synthetic load. The turn motor produces no torque below this duty. */
        assert(a >= 0 && a <= 100);
        sim.turn_threshold = a;
    } else if (sscanf(s, "drive_tau %d", &a) == 1) {
        assert(a >= 20 && a <= 1000);
        sim.drive_tau = a * .001;
    } else if (sscanf(s, "response %d %d", &a, &b) == 2) {
        /* Relative yaw gain in percent and time constant of free deceleration in ms. */
        assert(a >= 25 && a <= 400 && b >= 50 && b <= 800);
        sim.turn_gain = a * .01;
        sim.coast = b * .001;
    } else if (sscanf(s, "world %d", &a) == 1) {
        vp_place(a);
        printf("={\"wall\":%d,\"posts\":[", sim.wall);
        for (int i = 0; i < sim.posts; i++)
            printf("%s[%.4f,%.4f]", i ? "," : "", sim.post[i][0], sim.post[i][1]);
        puts("]}");
    } else if (sscanf(s, "fault %d", &a) == 1)
        sim.fault = a;
    else if (sscanf(s, "seed %d", &a) == 1)
        sim.seed = (uint32_t)a;
    else if (sscanf(s, "link %d", &a) == 1)
        vp_link(a != 0);
    else if (sscanf(s,"kb %d",&a)==1)vp_kb(a);
    else if (sscanf(s, "pad %d", &a) == 1)
        vp_pad(a != 0);
    else if (sscanf(s, "key %d %d", &a, &b) == 2)
        vp_key(a, b);
    else if (!strncmp(s, "hid ", 4)) {
        int n = decode(s + 4, bytes);
        if (n > 0)
            vp_notify(bytes, n);
    } else if (!strncmp(s, "nus ", 4)) {
        int n = decode(s + 4, bytes);
        if (sim.online && n > 0)
            vp_nus->received(NULL, bytes, n, NULL);
    } else if (sscanf(s, "pause_ota %d", &a) == 1) {
        defer_ota = a;
        if (!defer_ota && deferred_work) {
            struct k_work *w = deferred_work;
            deferred_work = NULL;
            w->fn(w);
        }
    } else if (!strcmp(s, "motor_missing")) {
        assert(!motor_is_active() && !sim.walk && !sim.turn);
        vp_motor_missing = true;
        assert(motor_driver_init() == -ENODEV);
    } else if (!strcmp(s, "full")) {
        for (int i = 0; i < 4; i++)
            motor_set_velocity(85, 0);
    } else if (sscanf(s, "suspend %d", &a) == 1)
        motor_get_thread_id()->suspended = a;
    else if (sscanf(s, "pause_main %d", &a) == 1)
        main_task.suspended = a;
    else if (sscanf(s, "pause_sensor %d", &a) == 1)
        sensors_get_thread_id()->suspended = a;
    else if (sscanf(s, "pause_ir %d", &a) == 1)
        ir_sensors_get_thread_id()->suspended = a;
    else if (sscanf(s,"echo %d %d",&a,&b)==2) {
        assert(a>=0 && a<=3600000 && b>=0 && b<=3600000);
        sim.echo_uv[0] = a;
        sim.echo_uv[1] = b;
    }
    else if (!strcmp(s, "fixture")) {
        sim.fixed_bench = true;
        assert(!vp_load_mag_cal("data",sizeof(struct mag_calibration),bench_profile,NULL));
    }
    else if (!strcmp(s, "ircal"))
        ir_sensors_start_calibration();
    else if (!strcmp(s, "irend"))
        ir_sensors_stop_calibration();
    else if (!strcmp(s, "emergency"))
        motor_emergency_stop();
    else if (sscanf(s, "disturb %d", &a) == 1)
        sim.heading += a;
    else if (!strcmp(s, "pid_save"))
        assert(!vp_save_pid(settings_save_one));
    else if (!strcmp(s, "diagnostics")) {
        assert(!motor_is_active() && !robot_is_controller_connected());
        ir_sensors_get_thread_id()->suspended = true;
        ir_sensors_gpio_test_init();
        assert(ir_sensors_gpio_test_active());
        for (int i = 0; i < 6; i++)
            ir_sensors_gpio_test_next();
        ir_sensors_gpio_test_stop();
        assert(!ir_sensors_gpio_test_active() && !sim.led);
        ir_sensors_get_thread_id()->suspended = false;
        ir_sensors_set_threshold(27);
        struct ir_calibration cal;
        ir_sensors_get_calibration(&cal);
        assert(cal.threshold_pct == 27);
        vp_advance(900);
        bool l, r;
        uint16_t left, right;
        ir_sensors_get_raw(&left, &right);
        ir_sensors_get_obstacle(&l, &r);
        assert(left > 1000 && right > 1000 && l && r);
        motor_enable(true);
        motor_set_speeds(-60, 60);
        vp_advance(50);
        assert(!sim.walk && sim.turn > 0);
        struct motor_cmd e = {.emergency_stop = true};
        assert(!motor_submit(&e));
        vp_advance(10);
        assert(!sim.walk && !sim.turn);
        motor_enable(false);
        motor_set_speeds(90, 90);
        vp_advance(25);
        assert(!sim.walk);
    } else if (!strcmp(s, "sysid")) {
        assert(!motor_is_active() && !robot_is_controller_connected());
        sysid_run_full_test();
        assert(!sysid_is_running() && !motor_is_active());
    } else if (!strcmp(s, "state"))
        return;
    else {
        fprintf(stderr, "Unknown input: %.80s\n", s);
        exit(2);
    }
}
int main(int argc, char **argv)
{
    bool early = argc > 1 && !strcmp(argv[1], "--early-boot");
    if (early) {
        ++argv;
        --argc;
    }
    memset(memory, 255, sizeof memory);
    if (argc == 2) {
        FILE *in = fopen(argv[1], "rb");
        if (in) {
            assert(fread(memory, 1, sizeof memory, in) == sizeof memory);
            fclose(in);
        }
    }
    vp_start(&main_task, 8192, vp_run_main, 10);
    vp_advance(early ? 100 : 10000);
    assert(vp_nus);
    vp_link(true);
    state();
    char s[560];
    while (fgets(s, sizeof s, stdin)) {
        s[strcspn(s, "\r\n")] = 0;
        if (!strcmp(s, "quit"))
            break;
        command(s);
        state();
    }
    vp_shutdown();
    if (argc == 2) {
        FILE *out = fopen(argv[1], "wb");
        assert(out);
        assert(fwrite(memory, 1, sizeof memory, out) == sizeof memory);
        fclose(out);
    }
    return 0;
}
