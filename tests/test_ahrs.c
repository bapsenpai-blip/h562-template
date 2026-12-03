#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "biquadfilter.h"
#include "mahony.h"
#include "quaternion.h"

#define PI_F 3.141592653589793f

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (cond) {                                                           \
            g_pass++;                                                         \
        } else {                                                              \
            g_fail++;                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        }                                                                     \
    } while (0)

#define CHECK_NEAR(actual, expected, tol, msg)                                       \
    do {                                                                             \
        float _a = (actual);                                                         \
        float _e = (expected);                                                       \
        float _t = (tol);                                                            \
        if (isfinite(_a) && fabsf(_a - _e) <= _t) {                                  \
            g_pass++;                                                                \
        } else {                                                                     \
            g_fail++;                                                                \
            fprintf(stderr, "FAIL [%s:%d]: %s (got=%.6f exp=%.6f tol=%.6f)\n",       \
                    __FILE__, __LINE__, (msg), _a, _e, _t);                          \
        }                                                                            \
    } while (0)

static void test_quaternion(void) {
    Quaternion q;
    Quaternion_Init(&q);
    CHECK_NEAR(q.w, 1.0f, 1e-6f, "quat init w");
    CHECK_NEAR(q.x, 0.0f, 1e-6f, "quat init x");
    CHECK_NEAR(q.y, 0.0f, 1e-6f, "quat init y");
    CHECK_NEAR(q.z, 0.0f, 1e-6f, "quat init z");

    /* Normalize arbitrary and zero quaternion */
    Quaternion q2 = {2.0f, 3.0f, 4.0f, 5.0f};
    Quaternion_Normalize(&q2);
    float norm = sqrtf(q2.w * q2.w + q2.x * q2.x + q2.y * q2.y + q2.z * q2.z);
    CHECK_NEAR(norm, 1.0f, 1e-5f, "quat normalize unit norm");

    Quaternion qz = {0.0f, 0.0f, 0.0f, 0.0f};
    Quaternion_Normalize(&qz);
    CHECK_NEAR(qz.w, 1.0f, 1e-6f, "quat normalize zero -> identity");

    /* Euler <-> Quaternion round-trip */
    float r_in = 0.35f, p_in = -0.42f, y_in = 1.15f;
    Quaternion qe = Euler_To_Quaternion(r_in, p_in, y_in);
    float r_out = 0.0f, p_out = 0.0f, y_out = 0.0f;
    Quaternion_To_Euler(&qe, &r_out, &p_out, &y_out);
    CHECK_NEAR(r_out, r_in, 1e-4f, "euler round-trip roll");
    CHECK_NEAR(p_out, p_in, 1e-4f, "euler round-trip pitch");
    CHECK_NEAR(y_out, y_in, 1e-4f, "euler round-trip yaw");

    /* Gimbal lock pitch clamp (+90 deg) must stay finite */
    Quaternion qg = Euler_To_Quaternion(0.0f, PI_F / 2.0f, 0.0f);
    Quaternion_To_Euler(&qg, &r_out, &p_out, &y_out);
    CHECK_NEAR(p_out, PI_F / 2.0f, 1e-3f, "gimbal lock pitch +90 deg");
    CHECK(isfinite(r_out) && isfinite(y_out), "gimbal lock finite roll/yaw");

    /* Integrate 1 rad/s roll for 1.0s at 1000 Hz */
    Quaternion qi;
    Quaternion_Init(&qi);
    for (int i = 0; i < 1000; i++) {
        Quaternion_Integrate(&qi, 1.0f, 0.0f, 0.0f, 0.001f);
        Quaternion_Normalize(&qi);
    }
    Quaternion_To_Euler(&qi, &r_out, &p_out, &y_out);
    CHECK_NEAR(r_out, 1.0f, 1e-2f, "quat integrate 1 rad/s roll for 1s");
    CHECK_NEAR(p_out, 0.0f, 1e-3f, "quat integrate pitch stays 0");
}

static void test_biquad(void) {
    Biquad lp;
    Biquad_Init(&lp);
    CHECK_NEAR(Biquad_Update(&lp, 2.5f), 2.5f, 1e-6f, "biquad init passthrough");

    /* Low-pass 30 Hz @ 1600 Hz */
    Biquad_Init(&lp);
    Biquad_LowPassSetup(&lp, 30.0f, 0.7071f, 1600.0f);
    float dc_out = 0.0f;
    for (int i = 0; i < 1600; i++) {
        dc_out = Biquad_Update(&lp, 1.0f);
    }
    CHECK_NEAR(dc_out, 1.0f, 1e-3f, "biquad LP DC gain = 1");

    Biquad_Init(&lp);
    Biquad_LowPassSetup(&lp, 30.0f, 0.7071f, 1600.0f);
    float peak_hf = 0.0f;
    for (int i = 0; i < 1600; i++) {
        float x = sinf(2.0f * PI_F * 400.0f * ((float)i / 1600.0f));
        float y = Biquad_Update(&lp, x);
        if (i >= 400 && fabsf(y) > peak_hf) {
            peak_hf = fabsf(y);
        }
    }
    CHECK(peak_hf < 0.05f, "biquad LP attenuates 400 Hz > 26 dB");

    /* Notch 100 Hz @ 1600 Hz */
    Biquad notch;
    Biquad_Init(&notch);
    Biquad_NotchSetup(&notch, 100.0f, 5.0f, 1600.0f);
    float peak_notch = 0.0f;
    for (int i = 0; i < 1600; i++) {
        float x = sinf(2.0f * PI_F * 100.0f * ((float)i / 1600.0f));
        float y = Biquad_Update(&notch, x);
        if (i >= 800 && fabsf(y) > peak_notch) {
            peak_notch = fabsf(y);
        }
    }
    CHECK_NEAR(peak_notch, 0.0f, 0.05f, "biquad notch attenuates 100 Hz");
}

static void test_mahony(void) {
    Mahony_t m;
    Mahony_Init(&m);

    /* Level static accel (0, 0, 1g) */
    const float dt = 1.0f / 1600.0f;
    for (int i = 0; i < 1600; i++) {
        Mahony_UpdateIMU(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, dt);
    }
    CHECK_NEAR(Mahony_GetRoll(&m), 0.0f, 0.1f, "mahony level roll");
    CHECK_NEAR(Mahony_GetPitch(&m), 0.0f, 0.1f, "mahony level pitch");

    /* Static +30 deg roll (ay = sin(30), az = cos(30)) */
    Mahony_Init(&m);
    m.Kp = 2.0f;
    float target_rad = 30.0f * (PI_F / 180.0f);
    for (int i = 0; i < 8000; i++) {
        Mahony_UpdateIMU(&m, 0.0f, 0.0f, 0.0f, 0.0f, sinf(target_rad), cosf(target_rad), dt);
    }
    CHECK_NEAR(Mahony_GetRoll(&m), 30.0f, 0.5f, "mahony converges to +30 deg roll");
    CHECK_NEAR(Mahony_GetPitch(&m), 0.0f, 0.5f, "mahony pitch stays ~0 deg");

    /* Zero accel / zero mag must stay finite */
    Mahony_UpdateIMU(&m, 0.1f, -0.1f, 0.05f, 0.0f, 0.0f, 0.0f, dt);
    Mahony_Update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, dt);
    Mahony_Update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, dt);
    CHECK(isfinite(Mahony_GetRoll(&m)) && isfinite(Mahony_GetPitch(&m)) && isfinite(Mahony_GetYaw(&m)),
          "mahony outputs finite on zero-accel and mag updates");
}

int main(void) {
    test_quaternion();
    test_biquad();
    test_mahony();

    printf("h562 host tests: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
