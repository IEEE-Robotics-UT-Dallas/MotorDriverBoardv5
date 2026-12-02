/*
 * Host-side unit tests for the hardware-independent firmware modules:
 * battery_guard, pid, kinematics/odometry.
 *
 *   make -C Tests        (needs a native gcc, e.g. in WSL)
 */

#include <math.h>
#include <stdio.h>

#include "battery_guard.h"
#include "config.h"
#include "faults.h"
#include "kinematics.h"
#include "pid.h"

static int g_failures = 0, g_checks = 0;

#define CHECK(cond) do { g_checks++; if (!(cond)) { g_failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

/* Feed a constant voltage for ms milliseconds at 1 ms steps. */
static void feed(BatteryGuard *g, float v, int ms)
{
    for (int i = 0; i < ms; i++) battery_guard_update(g, v, 1);
}

static void test_battery_absent(void)
{
    puts("battery: absent pack (USB-only power) keeps motors off without a fault");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 0.0f, 1000);
    CHECK(!battery_guard_outputs_allowed(&g));
    CHECK(battery_guard_flags(&g) & STATUS_BATT_ABSENT);
    CHECK((battery_guard_flags(&g) & FAULT_LATCHED_MASK) == 0);
}

static void test_battery_settle(void)
{
    puts("battery: healthy pack enables only after the settle time");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, BATT_PRESENT_SETTLE_MS - 10);
    CHECK(!battery_guard_outputs_allowed(&g));
    feed(&g, 15.5f, 20);
    CHECK(battery_guard_outputs_allowed(&g));
    CHECK(battery_guard_flags(&g) == 0);
}

static void test_battery_sag_tolerated(void)
{
    puts("battery: short sag below the UV threshold is tolerated");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, 500);
    feed(&g, 13.0f, 800);          /* under 13.2 V but < 1 s */
    feed(&g, 15.0f, 200);
    CHECK(battery_guard_outputs_allowed(&g));
}

static void test_battery_undervoltage_latches(void)
{
    puts("battery: sustained undervoltage latches until cleared at a healthy voltage");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, 500);
    feed(&g, 13.0f, 1200);
    CHECK(battery_guard_flags(&g) & FAULT_BATT_UNDERVOLTAGE);
    CHECK(!battery_guard_outputs_allowed(&g));

    feed(&g, 13.6f, 500);          /* rested pack rebounds a little */
    CHECK(!battery_guard_outputs_allowed(&g));
    CHECK(!battery_guard_clear(&g));   /* below BATT_CLEAR_MIN_V: refused */
    CHECK(!battery_guard_outputs_allowed(&g));

    feed(&g, 15.0f, 500);
    CHECK(!battery_guard_outputs_allowed(&g));   /* still latched */
    CHECK(battery_guard_clear(&g));
    CHECK(battery_guard_outputs_allowed(&g));
}

static void test_battery_critical(void)
{
    puts("battery: critical undervoltage trips fast");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, 500);
    feed(&g, 11.5f, 150);
    CHECK(battery_guard_flags(&g) & FAULT_BATT_CRITICAL);
    CHECK(!battery_guard_outputs_allowed(&g));
}

static void test_battery_overvoltage(void)
{
    puts("battery: overvoltage / pegged ADC reading trips");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, 500);
    feed(&g, 3.3f * BATT_DIVIDER_RATIO, 150);   /* ADC stuck at full scale */
    CHECK(battery_guard_flags(&g) & FAULT_BATT_OVERVOLTAGE);
    CHECK(!battery_guard_outputs_allowed(&g));
    CHECK(!battery_guard_clear(&g));
}

static void test_battery_pack_swap(void)
{
    puts("battery: unplugging the pack clears latched faults; no false trip on the way down");
    BatteryGuard g; battery_guard_init(&g);
    feed(&g, 15.5f, 500);
    feed(&g, 13.0f, 1200);
    CHECK(battery_guard_flags(&g) & FAULT_BATT_UNDERVOLTAGE);

    feed(&g, 0.0f, 200);
    CHECK(battery_guard_flags(&g) & STATUS_BATT_ABSENT);
    CHECK((battery_guard_flags(&g) & FAULT_LATCHED_MASK) == 0);

    feed(&g, 16.4f, BATT_PRESENT_SETTLE_MS + 10);
    CHECK(battery_guard_outputs_allowed(&g));

    /* Pull a healthy pack: the filtered voltage passes through the critical
     * band on the way to zero but must not latch a fault. */
    feed(&g, 0.0f, 200);
    feed(&g, 16.4f, BATT_PRESENT_SETTLE_MS + 10);
    CHECK(battery_guard_outputs_allowed(&g));
}

static void test_pid(void)
{
    puts("pid: feedforward, integral clamp, derivative on measurement");
    PidGains g = { .kp = 0, .ki = 0, .kd = 0, .kf = 0.5f, .i_limit = 1.0f };
    PidState s; pid_reset(&s);
    CHECK_NEAR(pid_update(&s, &g, 10.0f, 0.0f, 0.001f), 5.0f, 1e-5f);

    g = (PidGains){ .kp = 0, .ki = 1.0f, .kd = 0, .kf = 0, .i_limit = 0.5f };
    pid_reset(&s);
    float out = 0;
    for (int i = 0; i < 10000; i++) out = pid_update(&s, &g, 100.0f, 0.0f, 0.001f);
    CHECK_NEAR(out, 0.5f, 1e-5f);

    g = (PidGains){ .kp = 0, .ki = 0, .kd = 1.0f, .kf = 0, .i_limit = 1 };
    pid_reset(&s);
    pid_update(&s, &g, 0.0f, 0.0f, 0.001f);
    CHECK_NEAR(pid_update(&s, &g, 5.0f, 0.0f, 0.001f), 0.0f, 1e-6f);   /* setpoint step: no kick */
    CHECK_NEAR(pid_update(&s, &g, 5.0f, 0.001f, 0.001f), -1.0f, 1e-4f);
}

static const MecanumGeometry k_geo = { WHEEL_RADIUS_M, HALF_WHEELBASE_M, HALF_TRACK_M };

static void test_kinematics_roundtrip(void)
{
    puts("kinematics: inverse then forward returns the commanded twist");
    BodyVelocity cases[] = { {0.5f, 0, 0}, {0, 0.3f, 0}, {0, 0, 1.2f}, {0.2f, -0.1f, 0.7f} };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        float w[NUM_WHEELS];
        mecanum_inverse(&k_geo, cases[i], w);
        BodyVelocity b = mecanum_forward(&k_geo, w);
        CHECK_NEAR(b.vx, cases[i].vx, 1e-5f);
        CHECK_NEAR(b.vy, cases[i].vy, 1e-5f);
        CHECK_NEAR(b.wz, cases[i].wz, 1e-4f);
    }

    float w[NUM_WHEELS];
    mecanum_inverse(&k_geo, (BodyVelocity){1.0f, 0, 0}, w);
    for (int i = 0; i < NUM_WHEELS; i++) CHECK_NEAR(w[i], 1.0f / WHEEL_RADIUS_M, 1e-3f);
}

static void test_saturate(void)
{
    puts("kinematics: saturation keeps wheel ratios");
    float w[NUM_WHEELS] = { 40.0f, -20.0f, 10.0f, 5.0f };
    wheel_speeds_saturate(w, 20.0f);
    CHECK_NEAR(w[0], 20.0f, 1e-5f);
    CHECK_NEAR(w[1], -10.0f, 1e-5f);
    CHECK_NEAR(w[2], 5.0f, 1e-5f);
    CHECK_NEAR(w[3], 2.5f, 1e-5f);
}

static void test_odometry(void)
{
    puts("odometry: straight line, and no heading jump when the IMU appears");
    Odometry o; odometry_reset(&o);
    for (int i = 0; i < 1000; i++)
        odometry_update(&o, (BodyVelocity){1.0f, 0, 0}, false, 0, 0.001f);
    CHECK_NEAR(o.x, 1.0f, 1e-3f);
    CHECK_NEAR(o.y, 0.0f, 1e-5f);

    odometry_reset(&o);
    for (int i = 0; i < 500; i++)
        odometry_update(&o, (BodyVelocity){0, 0, 1.0f}, false, 0, 0.001f);
    CHECK_NEAR(o.yaw, 0.5f, 1e-3f);
    /* IMU comes online reporting an unrelated absolute heading. */
    odometry_update(&o, (BodyVelocity){0, 0, 0}, true, 2.0f, 0.001f);
    CHECK_NEAR(o.yaw, 0.5f, 1e-4f);
    CHECK(o.yaw_from_imu);
    odometry_update(&o, (BodyVelocity){0, 0, 0}, true, 2.1f, 0.001f);
    CHECK_NEAR(o.yaw, 0.6f, 1e-4f);

    CHECK_NEAR(wrap_angle(3.5f), 3.5f - 2.0f * 3.14159265f, 1e-5f);
    odometry_reset(&o);
    odometry_update(&o, (BodyVelocity){0}, true, 3.1f, 0.001f);
    odometry_update(&o, (BodyVelocity){0}, true, -3.1f, 0.001f);   /* crosses +-pi */
    CHECK_NEAR(o.yaw, 2.0f * 3.14159265f - 6.2f, 1e-4f);
}

int main(void)
{
    test_battery_absent();
    test_battery_settle();
    test_battery_sag_tolerated();
    test_battery_undervoltage_latches();
    test_battery_critical();
    test_battery_overvoltage();
    test_battery_pack_swap();
    test_pid();
    test_kinematics_roundtrip();
    test_saturate();
    test_odometry();

    printf("\n%d/%d checks passed\n", g_checks - g_failures, g_checks);
    return g_failures ? 1 : 0;
}
