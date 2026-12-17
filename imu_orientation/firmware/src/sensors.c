/*
 * SPDX-License-Identifier: Apache-2.0
 * Sensor reading implementation
 */

#include "sensors.h"
#include "orientation.h"
#include "heading_filter.h"
#include "nav_core.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/printk.h>
#include "mag_service.h"
#include "fft_service.h"
#include "mag_fft.h"
#include <zephyr/drivers/i2c.h>

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* Sensor devices */
static const struct device *accel_dev;
static const struct device *magn_dev;

static struct heading_filter filter;
static volatile float current_motor_cmd;
static volatile float filtered_yaw_rate;
static volatile uint32_t last_observation_ms;
static struct k_spinlock nav_lock;
static struct {
    uint32_t timestamp;
    float heading, magnetic, yaw, gravity;
    bool valid;
} nav_sensor;

void sensors_navigation_sample(struct nav_input *out)
{
    k_spinlock_key_t key = k_spin_lock(&nav_lock);
    out->imu_ms=nav_sensor.timestamp;
    out->heading=nav_sensor.heading;
    out->magnetic=nav_sensor.magnetic;
    out->yaw=nav_sensor.yaw;
    out->gravity=nav_sensor.gravity;
    out->imu_ok=nav_sensor.valid;
    k_spin_unlock(&nav_lock,key);
    if (sensors_is_calibrating()) out->imu_ok=false;
}

static void invalidate_nav(void)
{
    k_spinlock_key_t key = k_spin_lock(&nav_lock);
    nav_sensor.valid=false;
    k_spin_unlock(&nav_lock,key);
}


void sensors_set_motor_cmd(float pwm_percent)
{
    current_motor_cmd = pwm_percent;
}

/* Sensor thread */
#define SENSOR_STACK_SIZE 4096
#define SENSOR_PRIORITY 5
#define SENSOR_PERIOD_MS 50

K_THREAD_STACK_DEFINE(sensor_stack, SENSOR_STACK_SIZE);
static struct k_thread sensor_thread_data;
static k_tid_t sensor_thread_id;

/* Message queue for orientation data */
K_MSGQ_DEFINE(orientation_msgq, sizeof(struct sensor_msg), 10, 4);

/* Current orientation (updated by sensor thread, read by other modules) */
static volatile struct orientation_data current_orientation;

/* Current raw sensor values (for telemetry) */
static volatile int16_t current_raw_ax, current_raw_ay, current_raw_az;
static volatile int16_t current_raw_mx, current_raw_my, current_raw_mz;

bool sensors_heading_fresh(void)
{
    uint32_t timestamp = last_observation_ms;
    return timestamp && !sensors_is_calibrating() && (k_uptime_get_32() - timestamp <= 250);
}

float sensors_get_heading(void)
{
    return current_orientation.heading;
}

float sensors_get_yaw_rate(void)
{
    /* Return yaw rate in MOTOR convention:
     *   positive = CW (turn right) = heading decreasing
     *   negative = CCW (turn left) = heading increasing
     *
     * Kalman internally uses PHYSICS convention (positive = CCW).
     * We negate to convert to motor convention for the yaw controller.
     */
    return -filtered_yaw_rate;
}

void sensors_get_orientation(struct orientation_data *out)
{
    if (out) {
        out->roll = current_orientation.roll;
        out->pitch = current_orientation.pitch;
        out->heading = current_orientation.heading;
        out->timestamp_ms = current_orientation.timestamp_ms;
    }
}

int sensors_init(void)
{
    struct sensor_value odr;
    int ret;

    /* Get accelerometer device (LSM303AGR accelerometer on micro:bit v2) */
    accel_dev = DEVICE_DT_GET_ONE(st_lis2dh);
    if (!device_is_ready(accel_dev)) {
        printk("ERROR: Accelerometer device not ready\n");
        return -ENODEV;
    }

    /* Get magnetometer device (LSM303AGR magnetometer on micro:bit v2) */
    magn_dev = DEVICE_DT_GET_ONE(st_lis2mdl);
    if (!device_is_ready(magn_dev)) {
        printk("ERROR: Magnetometer device not ready\n");
        return -ENODEV;
    }

    /* Configure magnetometer ODR to 100 Hz for fast updates */
    odr.val1 = 100;
    odr.val2 = 0;
    ret = sensor_attr_set(accel_dev, SENSOR_CHAN_ACCEL_XYZ,
                          SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
    if (ret < 0) return ret;
    ret = sensor_attr_set(magn_dev, SENSOR_CHAN_MAGN_XYZ,
                          SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
    if (ret < 0) return ret;
    mag_service_start();
    return 0;
}

/* LSM303AGR STATUS_REG_M, Zyxda bit 3 and Zyxor bit 7. One reader owns
 * the I2C device. The ODR clock defines the samples, not the BLE schedule. */
static bool next_magnetic_sample(uint32_t *timestamp_us, bool *overrun)
{
    static const struct i2c_dt_spec bus = I2C_DT_SPEC_GET(DT_NODELABEL(lsm303agr_magn));
    int64_t end = k_uptime_get()+32;
    k_usleep(4500);
    while (fft_acquiring() && k_uptime_get()<end) {
        uint8_t reg;
        if (i2c_reg_read_byte_dt(&bus,0x67,&reg)) break;
        if (reg & BIT(3)) {
            *timestamp_us=k_ticks_to_us_floor32(k_uptime_ticks());
            *overrun=(reg & BIT(7)) != 0;
            return true;
        }
        k_usleep(600);
    }
    return false;
}

static void sensor_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct sensor_value accel[3];
    struct sensor_value magn[3];
    struct sensor_msg msg;
    int ret;
    int64_t next_sample = k_uptime_get();
    float roll = 0, pitch = 0;
    /* Do not latch the first transient magnetometer conversion as the
     * field reference for the entire session. Three 50 ms samples. */
    unsigned warmup = 3;

    while (1) {
        bool fast=fft_acquiring(), overrun=false;
        uint32_t capture_us=0;
        if (fast) {
            if (!next_magnetic_sample(&capture_us,&overrun)) {
                if (fft_acquiring()) fft_abort(FFT_SENSOR);
                continue;
            }
        } else {
            k_sleep(K_TIMEOUT_ABS_MS(next_sample));
        }
        /* Read the magnetic vector immediately after checking its ready flag. */
        ret = sensor_sample_fetch_chan(magn_dev, SENSOR_CHAN_MAGN_XYZ);
        if (!ret) ret = sensor_channel_get(magn_dev, SENSOR_CHAN_MAGN_XYZ, magn);
        if (!ret) ret = sensor_sample_fetch(accel_dev);
        if (!ret) ret = sensor_channel_get(accel_dev, SENSOR_CHAN_ACCEL_XYZ, accel);
        int64_t now = k_uptime_get();
        bool normal = !fast || now>=next_sample;
        if (normal) {
            next_sample=MAX(next_sample+SENSOR_PERIOD_MS,now+1);
            mag_service_tick();
        }
        if (ret < 0) {
            if (fast) fft_abort(FFT_SENSOR);
            invalidate_nav();
            printk("Sensor fetch error: %d\n",ret);
            continue;
        }

        /* Convert to float (raw sensor values in m/s² and Gauss) */
        float ax_raw = (float)sensor_value_to_double(&accel[0]);
        float ay_raw = (float)sensor_value_to_double(&accel[1]);
        float az_raw = (float)sensor_value_to_double(&accel[2]);

        float mx_raw = (float)sensor_value_to_double(&magn[0]);
        float my_raw = (float)sensor_value_to_double(&magn[1]);
        float mz_raw = (float)sensor_value_to_double(&magn[2]);

        /* Transform axes for micro:bit v2 LSM303AGR
         *
         * USER COORDINATE SYSTEM (measured via calibration):
         *   - Z+ = USB connector direction (up when USB points to ceiling)
         *   - X+ = away from user when display faces away
         *   - Y+ = left (right-hand system, toward Button A)
         *
         * ACCELEROMETER (measured sensor behavior):
         *   - Z+ up (USB up): Sensor-Y = -1g
         *   - Y+ up (Btn A up): Sensor-X = +1g
         *   - X+ up (Display up): Sensor-Z = -1g
         *
         * Transformation matrix (Accelerometer):
         *   User-X = -Sensor-Z
         *   User-Y = -Sensor-X
         *   User-Z = -Sensor-Y
         */
        float ax = -az_raw;   /* User-X = -Sensor-Z */
        float ay = -ax_raw;   /* User-Y = -Sensor-X (inverted for correct roll sign) */
        float az = -ay_raw;   /* User-Z = -Sensor-Y */

        /* MAGNETOMETER (different orientation than accelerometer!)
         *
         * Measured: When rotating around Z (USB up), Sensor-X and Sensor-Z change,
         * while Sensor-Y stays constant. This means:
         *   - Sensor-Y = vertical axis (User-Z)
         *   - Sensor-X, Sensor-Z = horizontal plane (User-X, User-Y)
         *
         * Transformation matrix (Magnetometer):
         *   User-X = -Sensor-Z (horizontal, changes with Z-rotation)
         *   User-Y = -Sensor-X (horizontal, changes with Z-rotation)
         *   User-Z = -Sensor-Y (vertical, constant during Z-rotation)
         */
        float mx = -mz_raw;   /* User-X = -Sensor-Z */
        float my = -mx_raw;   /* User-Y = -Sensor-X */
        float mz = -my_raw;   /* User-Z = -Sensor-Y */
        /* Do not wrap a saturated / invalid measurement into an apparent field. */
        if (!isfinite(mx) || !isfinite(my) || !isfinite(mz) ||
            fabsf(mx)>32.0f || fabsf(my)>32.0f || fabsf(mz)>32.0f) {
            if (fast) fft_abort(FFT_SENSOR);
            invalidate_nav();
            mag_service_invalid();
            continue;
        }

        /* Store TRANSFORMED values as integers (milli-g and milli-Gauss)
         * These are in USER coordinates, not sensor coordinates */
        msg.raw_ax = (int16_t)(ax * 1000.0f / 9.81f);  /* m/s² to milli-g */
        msg.raw_ay = (int16_t)(ay * 1000.0f / 9.81f);
        msg.raw_az = (int16_t)(az * 1000.0f / 9.81f);
        msg.raw_mx = (int16_t)(mx * 1000.0f);  /* Gauss to milli-Gauss */
        msg.raw_my = (int16_t)(my * 1000.0f);
        msg.raw_mz = (int16_t)(mz * 1000.0f);

        if (fast) {
            const float m[] = {mx,my,mz};
            const int16_t a[] = {msg.raw_ax,msg.raw_ay,msg.raw_az};
            fft_sample(capture_us,m,a,overrun);
            if (!normal) continue;
        }
        /* Store for telemetry access */
        current_raw_ax = msg.raw_ax;
        current_raw_ay = msg.raw_ay;
        current_raw_az = msg.raw_az;
        current_raw_mx = msg.raw_mx;
        current_raw_my = msg.raw_my;
        current_raw_mz = msg.raw_mz;

        float acceleration[] = {ax, ay, az};
        float field[] = {mx, my, mz};
        int16_t gravity_mg[] = {msg.raw_ax, msg.raw_ay, msg.raw_az};
        if (mag_service_sample(field, gravity_mg)) {
            filter = (struct heading_filter){0};
            last_observation_ms = 0;
        }
        if (warmup) {
            warmup--;
            continue;
        }
        uint32_t timestamp = k_uptime_get_32();
        bool first = !filter.initialized;
        bool observed = heading_step(&filter, &heading_defaults, timestamp,
                                     current_motor_cmd, acceleration, field);
        float norm_g=sqrtf(ax*ax+ay*ay+az*az)/9.80665f;
        k_spinlock_key_t key = k_spin_lock(&nav_lock);
        nav_sensor.timestamp=timestamp;
        nav_sensor.valid=observed;
        nav_sensor.heading=filter.theta;
        nav_sensor.magnetic=filter.observation;
        nav_sensor.yaw=-filter.omega;
        nav_sensor.gravity=norm_g;
        k_spin_unlock(&nav_lock,key);
        if (!filter.initialized) continue;
        float alpha = first ? 1.0f : 0.078f;  /* preserve the former 10 Hz time constant */
        float roll_raw = atan2f(ay, az) * (180.0f / M_PI);
        float pitch_raw = atan2f(-ax, sqrtf(ay*ay + az*az)) * (180.0f / M_PI);
        roll += alpha * (roll_raw - roll);
        pitch += alpha * (pitch_raw - pitch);
        msg.orientation = (struct orientation_data){roll, pitch, filter.theta, timestamp};
        msg.yaw_rate = filter.omega;
        filtered_yaw_rate = filter.omega;
        current_orientation = msg.orientation;
        if (observed) last_observation_ms = timestamp;

        /* Send to output thread (non-blocking, drop if queue full) */
        k_msgq_put(&orientation_msgq, &msg, K_NO_WAIT);

    }
}

void sensors_start_thread(void)
{
    sensor_thread_id = k_thread_create(&sensor_thread_data, sensor_stack,
                                       K_THREAD_STACK_SIZEOF(sensor_stack),
                                       sensor_thread_fn, NULL, NULL, NULL,
                                       SENSOR_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(sensor_thread_id, "sensor");
}

k_tid_t sensors_get_thread_id(void)
{
    return sensor_thread_id;
}

void sensors_get_raw_accel(int16_t *ax, int16_t *ay, int16_t *az)
{
    if (ax) *ax = current_raw_ax;
    if (ay) *ay = current_raw_ay;
    if (az) *az = current_raw_az;
}

void sensors_get_raw_mag(int16_t *mx, int16_t *my, int16_t *mz)
{
    if (mx) *mx = current_raw_mx;
    if (my) *my = current_raw_my;
    if (mz) *mz = current_raw_mz;
}
