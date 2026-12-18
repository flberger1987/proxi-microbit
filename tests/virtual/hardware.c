/* SPDX-License-Identifier: Apache-2.0 */
#include "world.h"
#include "boot_control.h"
struct world sim = {.nearest = 10000, .seed = 1, .turn_gain = 1.0, .coast = .20, .drive_tau = .60};
struct device vp_device = {"virtual"};
struct device vp_motor_device = {"virtual motor PWM"};
bool vp_motor_missing;
struct bt_nus_cb *vp_nus;
static struct bt_conn remote = {9};
static struct mb_display screen;
struct mb_display *mb_display_get(void) { return &screen; }
static int duty[5];
int pwm_set_dt(const struct pwm_dt_spec *s, uint32_t period, uint32_t pulse)
{
    assert(pulse <= period && s->port >= 0 && s->port < 5);
    duty[s->port] = period ? 100ull * pulse / period : 0;
    assert(!(duty[0] && duty[1]) && !(duty[2] && duty[3]));
    sim.walk = duty[0] - duty[1];
    sim.turn = duty[3] - duty[2];
    if (s->port == VP_pwm_led0)
        sim.speaker = pulse ? 1000000000U / period : 0;
    return 0;
}
static double radians(double a) { return a * M_PI / 180.; }
/* A ring of circular posts with an opening, or a single wall. World positions
 * are independent ground truth. The firmware receives only simulated voltages. */
void vp_place(int scene)
{
    sim.scene = scene;
    sim.posts = 0;
    sim.wall = (scene == WALL || scene == DARK) ? 700 : 0;
    if (sim.wall || scene == CLEAR)
        return;
    int gap = scene == LEFT ? 2 : scene == RIGHT ? 16 : 9;
    for (int j = 0; j < 18; j++) {
        if (scene != CLOSED && (j + 19 - gap) % 18 <= 2)
            continue;
        sim.post[sim.posts][0] = 272 * cos(radians(20 * j));
        sim.post[sim.posts++][1] = 272 * sin(radians(20 * j));
    }
}
static double distance_to_surface(double angle, bool ray)
{
    double dx = cos(radians(angle)), dy = sin(radians(angle)), best = 5000;
    if (sim.wall) {
        if (!ray)
            return fabs(sim.wall - sim.x);
        return dx > 0.00001 && sim.x < sim.wall ? (sim.wall - sim.x) / dx : best;
    }
    if (sim.scene == CLEAR)
        return best;
    for (int j = 0; j < sim.posts; j++) {
        double x = sim.post[j][0] - sim.x, y = sim.post[j][1] - sim.y;
        double d = x * dx + y * dy, cross = x * dy - y * dx;
        if (!ray)
            best = fmin(best, hypot(x, y) - 56);
        else if (d > 0 && fabs(cross) <= 56)
            best = fmin(best, d - sqrt(56 * 56 - cross * cross));
    }
    return best;
}
static double from_duty(int v) { return v > 0 ? (v - 20) * 1.25 : v < 0 ? (v + 20) * 1.25 : 0; }
void vp_physics(uint64_t delta)
{
    if (!delta || sim.fixed_bench)
        return;
    double dt = delta / 1e6;
    double rotation = sim.fault == JAM || abs(sim.turn) < sim.turn_threshold ? 0 :
                      -.4 * sim.turn_gain * from_duty(sim.turn);
    sim.omega += (rotation - sim.omega) * (1 - exp(-dt / (rotation ? sim.drive_tau : sim.coast)));
    sim.heading = remainder(sim.heading + dt * sim.omega, 360.);
    sim.speed += (1.2 * from_duty(sim.walk) - sim.speed) * (1 - exp(-dt / .12));
    if (fabs(sim.speed) < .001)
        return;
    double x = sim.x, y = sim.y;
    sim.x += dt * sim.speed * cos(radians(sim.heading));
    sim.y += dt * sim.speed * sin(radians(sim.heading));
    double free_mm = distance_to_surface(0, false);
    sim.nearest = fmin(sim.nearest, free_mm);
    if (free_mm < 80) {
        if (!sim.contact)
            sim.contacts++;
        sim.contact = true;
        sim.x = x;
        sim.y = y;
        sim.speed = 0;
    } else if (free_mm > 81)
        sim.contact = false;
}
/* Data-ready flag for the 100 Hz magnetometer during FFT acquisition. */
int i2c_reg_read_byte_dt(const struct i2c_dt_spec *bus, int reg, uint8_t *value)
{
    static uint64_t previous;
    assert(reg == 0x67);
    uint64_t sample = vp_us / 10000;
    *value = sample != previous ? 8 : 0;
    previous = sample;
    return sim.fault == MAG_LOSS ? -EIO : 0;
}
int sensor_channel_get(const struct device *d, int channel, struct sensor_value *v)
{
    double a = radians(sim.heading);
    if (channel == SENSOR_CHAN_ACCEL_XYZ) {
        v[0].value = 0;
        v[1].value = -9.80665 * (sim.fault == 10 ? 1.45 : sim.fault == 11 ? 2.0 : 1.0);
        v[2].value = 0;
    } else {
        if (sim.fault == MAG_LOSS)
            return -EIO;
        v[0].value = .22 * sin(a);
        v[1].value = -.41;
        v[2].value = sim.fault == MAG_DISTURBANCE ? 1.8 : -.22 * cos(a);
        if (sim.fixed_bench) {
            v[2].value += sim.walk * .00048;
            v[0].value += sim.turn * .00055;
        }
    }
    return 0;
}
int gpio_pin_set(const struct device *d, int pin, int value)
{
    if (pin == 12)
        sim.led = value;
    return 0;
}
int adc_channel_setup(const struct device *d, const struct adc_channel_cfg *cfg)
{
    sim.range[cfg->channel_id] = cfg->gain;
    return 0;
}
static double reflection(double mm)
{
    /* Provisional piecewise inverse of the robot's distance table. */
    const double ranges[] = {100, 180, 250, 350, 550, 650};
    const double echo[] = {4000, 3000, 1050, 350, 100, 0};
    if (mm <= 100)
        return echo[0];
    for (int i = 1; i < 6; i++)
        if (mm <= ranges[i])
            return echo[i - 1] +
                   (echo[i] - echo[i - 1]) * (mm - ranges[i - 1]) / (ranges[i] - ranges[i - 1]);
    return 0;
}
int adc_read(const struct device *d, const struct adc_sequence *q)
{
    int i = q->channels == 1 ? 0 : 1;
    if (sim.fault == ADC_LOSS && i == 1)
        return -EIO;
    double mm = sim.fault == CLOSE ? 100 : distance_to_surface(sim.heading + (i ? -3 : 3), true);
    if (sim.echo_uv[i]) {
        double uv = 4500 + (sim.led ? sim.echo_uv[i] : 0);
        *(int16_t *)q->buffer = (int16_t)fmin(4095, round(uv * 4096 / 150000 / sim.range[i]));
        return 0;
    }
    double echo = reflection(mm) * (sim.scene == DARK ? .035 : 1);
    sim.seed = 1664525u * sim.seed + 1013904223u;
    double ambient = (sim.fault == BRIGHT ? 20000 : 600) + 6 * sin(vp_us * .000314159);
    double mv = ambient + (sim.led ? 18 + echo : 0) + (int)(sim.seed >> 30) - 1;
    *(int16_t *)q->buffer = (int16_t)fmin(4095, round(mv / sim.range[i]));
    return 0;
}
void vp_link(bool on)
{
    if (sim.online == on)
        return;
    sim.online = on;
    if (on)
        conn_callbacks.connected(&remote, 0);
    vp_nus->notif_enabled(on, NULL);
    if (!on)
        conn_callbacks.disconnected(&remote, 8);
}
int bt_nus_send(struct bt_conn *c, const void *data, uint16_t n)
{
    if (!sim.online)
        return -ENOTCONN;
    const uint8_t *p = data;
    putchar('>');
    for (int i = 0; i < n; i++)
        printf("%02x", p[i]);
    putchar('\n');
    return 0;
}
ssize_t settings_load_one(const char *key,void *buf,size_t len){
    if (!strcmp(key, "proxi/ir2")) {
        uint16_t size;
        memcpy(&size,memory+SETTINGS_ADDR+128,2);
        if (len != size) return 0;
        memcpy(buf,memory+SETTINGS_ADDR+130,len);
        return len;
    }
    if(strcmp(key,"proxi/ir1") || memory[SETTINGS_ADDR+128]!=len)return 0;
    assert(len<128);
    memcpy(buf,memory+SETTINGS_ADDR+129,len);return len;
}
int settings_save_one(const char *key, const void *buf, size_t len)
{
    if (sim.fault == FLASH_WRITE)
        return -EIO;
    if (!strcmp(key,"proxi/ir2")) {
        assert(len < 512);
        uint16_t size = len;
        memcpy(memory+SETTINGS_ADDR+128,&size,2);
        memcpy(memory+SETTINGS_ADDR+130,buf,len);
    }
    if(!strcmp(key,"proxi/ir1")){
        assert(len<128);
        memory[SETTINGS_ADDR+128]=len;
        memcpy(memory+SETTINGS_ADDR+129,buf,len);
    }
    if (!strcmp(key, "pid/data")) {
        assert(len <= 64);
        memory[SETTINGS_ADDR] = len;
        memcpy(memory + SETTINGS_ADDR + 1, buf, len);
    }
    return 0;
}
uint8_t memory[512 * 1024] = {0};
static int load_result(void *arg, void *dst, size_t cap)
{
    size_t n = MIN(memory[SETTINGS_ADDR], cap);
    memcpy(dst, memory + SETTINGS_ADDR + 1, n);
    return (int)n;
}
int settings_load(void)
{
    if (memory[SETTINGS_ADDR] == 255)
        return 0;
    return vp_load_pid("data", memory[SETTINGS_ADDR], load_result, NULL);
}
bool vp_reboot;
uint32_t crc32_ieee_update(uint32_t crc, const uint8_t *p, size_t n)
{
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}
static void check_range(uint32_t address, size_t n)
{
    assert(address >= SLOT_A_ADDR && address <= SETTINGS_ADDR && n <= SETTINGS_ADDR - address);
}
int flash_read(const struct device *d, uint32_t addr, void *buf, size_t n)
{
    check_range(addr, n);
    if (sim.fault == FLASH_READ)
        return -EIO;
    memcpy(buf, memory + addr, n);
    return 0;
}
int flash_write(const struct device *d, uint32_t addr, const void *buf, size_t n)
{
    check_range(addr, n);
    if (sim.fault == FLASH_WRITE || addr % 4 || n % 4)
        return -EIO;
    if (addr >= OTA_STATE_ADDR) {
        if (sim.fault == CHECKPOINT_WRITE)
            return -EIO;
        ++sim.journal_writes;
    } else if (addr < BOOT_CTRL_ADDR) {
        ++sim.page_writes;
    }
    const uint8_t *p = buf;
    for (size_t i = 0; i < n; i++) {
        if ((memory[addr + i] & p[i]) != p[i])
            return -EIO;
        memory[addr + i] = p[i];
    }
    if (sim.fault == CORRUPT_PAGE_TAIL && addr < BOOT_CTRL_ADDR)
        memory[addr + n - 1] ^= 1;
    return 0;
}
int flash_erase(const struct device *d, uint32_t addr, size_t n)
{
    check_range(addr, n);
    assert(!(addr % 4096) && !(n % 4096));
    if (sim.fault == FLASH_ERASE)
        return -EIO;
    if (addr >= OTA_STATE_ADDR)
        ++sim.journal_erases;
    else if (addr < BOOT_CTRL_ADDR)
        ++sim.page_erases;
    memset(memory + addr, 255, n);
    return 0;
}
