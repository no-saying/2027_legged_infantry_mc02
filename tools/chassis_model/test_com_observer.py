"""Host behavioral checks for the online CoM/mass observer."""
import subprocess
import tempfile
import unittest
from pathlib import Path


C_TEST = r'''
#include "com_observer.h"
#include "leg_gravity_ff.h"
#include "gas_spring.h"
#include "leg_geometry.h"
#include "model_generated.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define G 9.81f
#define M_NOM ((MODEL_M_BODY) + 2.0f * (MODEL_M_LEG_L + MODEL_M_WHEEL))

static int failures;
#define CHECK(cond, msg) do { if (!(cond)) { \
    printf("FAIL: %s\n", msg); failures++; } } while (0)

static void setup(ChassisState_t *st, JointState_t *j, SupportForce_t *sup,
                  IMUState_t *imu, float total_mass, float extra_moment_total,
                  float n_left, float n_right)
{
    int i;
    memset(st, 0, sizeof(*st));
    memset(j, 0, sizeof(*j));
    memset(sup, 0, sizeof(*sup));
    memset(imu, 0, sizeof(*imu));
    imu->valid = 1U;
    imu->accel_n[2] = 0.0f;
    sup->valid = 1U;
    sup->force[LEG_SIDE_LEFT] = n_left;
    sup->force[LEG_SIDE_RIGHT] = n_right;
    (void)total_mass;
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        LegState_t *lg = &j->leg[i];
        GasSpring_t gs;
        LegGravityFF_t gff;
        float th_w = 0.0f;
        float load_n = 0.5f * total_mass * G;
        lg->valid = 1U;
        lg->length = 0.19f;
        lg->swing = 0.0f;
        GasSpring_Eval(lg->length, th_w, &gs);
        LegGravityFeedforward(lg->length, th_w, load_n, &gff);
        lg->force_l = gff.force_l - gs.force_l;
        lg->moment_theta = gff.moment_theta - gs.moment_theta +
                           0.5f * extra_moment_total;
    }
}

static void run(ComObserver_t *o, ChassisState_t *st, JointState_t *j,
                SupportForce_t *sup, IMUState_t *imu, int ticks)
{
    for (int k = 0; k < ticks; ++k)
        ComObserver_Update(o, st, j, sup, imu, 0.95f, 0.001f);
}

int main(void)
{
    ComObserver_t o;
    ChassisState_t st;
    JointState_t j;
    SupportForce_t sup;
    IMUState_t imu;

    LegGeometry_Init();
    ComObserver_Init(&o);

    /* 1. Nominal centered mass: estimates ~M_NOM, no trim. */
    setup(&st, &j, &sup, &imu, M_NOM, 0.0f,
          0.5f * M_NOM * G, 0.5f * M_NOM * G);
    run(&o, &st, &j, &sup, &imu, 2000);
    CHECK(fabsf(o.mass - M_NOM) < 0.4f, "nominal mass estimate");
    CHECK(fabsf(o.x_com) < 0.002f, "nominal x_com ~ 0");
    CHECK(fabsf(o.pitch_trim) < 0.02f, "nominal pitch trim ~ 0");
    CHECK(o.valid == 1U && o.confidence > 0.7f, "nominal confidence");
    CHECK(fabsf(o.leg_force_diff) < 1.0f, "nominal roll force diff ~ 0");

    /* 2. +2 kg payload: fast mass convergence (< 0.5 s). */
    {
        float m2 = M_NOM + 2.0f;
        setup(&st, &j, &sup, &imu, m2, 0.0f,
              0.5f * m2 * G, 0.5f * m2 * G);
        run(&o, &st, &j, &sup, &imu, 500);
        CHECK(fabsf(o.mass - m2) < 0.35f, "mass fast convergence +2kg in 0.5s");
        CHECK(o.mass_scale > 1.05f, "mass_scale follows payload");
    }

    /* 3. Longitudinal CoM step: fast approach to new equilibrium trim. */
    {
        float m2 = M_NOM + 2.0f;
        /* Forward (+x) CoM reduces the gravity residual moment (verified in
         * MuJoCo with a large fore/aft payload), hence negative residual. */
        float res_total = -m2 * G * 0.010f; /* implies x_com = +0.01 m */
        setup(&st, &j, &sup, &imu, m2, res_total,
              0.5f * m2 * G, 0.5f * m2 * G);
        run(&o, &st, &j, &sup, &imu, 800);
        CHECK(o.x_com > 0.0060f, "x_com low-bandwidth approach in 0.8s");
        CHECK(o.pitch_trim > 0.010f, "pitch trim follows CoM after filtering");
        run(&o, &st, &j, &sup, &imu, 1200);
        CHECK(fabsf(o.x_com - 0.010f) < 0.0015f, "x_com slow fine convergence");
        CHECK(o.swing_trim < 0.0f, "swing trim sign follows x_com");
    }

    /* 4. Lateral CoM: support force imbalance -> y_com and leg force diff. */
    {
        float m2 = M_NOM + 2.0f;
        float nl = 0.5f * m2 * G + 12.0f;
        float nr = 0.5f * m2 * G - 12.0f;
        setup(&st, &j, &sup, &imu, m2, 0.0f, nl, nr);
        run(&o, &st, &j, &sup, &imu, 1500);
        CHECK(o.y_com > 0.005f, "y_com from support imbalance");
        CHECK(o.leg_force_diff > 5.0f, "leg force diff from y_com");
    }

    /* 5. Invalid joint torque feedback (e.g. offline/zero): outputs decay. */
    {
        j.leg[0].force_l = 0.0f;
        j.leg[1].force_l = 0.0f;
        run(&o, &st, &j, &sup, &imu, 1500);
        CHECK(o.valid == 0U, "invalid data clears validity");
        CHECK(fabsf(o.pitch_trim) < 0.005f, "invalid data decays trim");
        CHECK(fabsf(o.mass_scale - 1.0f) < 0.02f, "invalid data decays mass_scale");
    }

    if (failures) return 1;
    printf("com_observer tests passed\n");
    return 0;
}
'''


class ComObserverTests(unittest.TestCase):
    def test_online_com_mass_fast_slow_and_gating(self):
        root = Path(__file__).resolve().parents[2]
        chassis = root / 'application/chassis'
        sources = [
            chassis / 'sense_algorithm/com_observer/com_observer.c',
            chassis / 'balance_task/leg_gravity_ff/leg_gravity_ff.c',
            chassis / 'balance_task/gas_spring/gas_spring.c',
            chassis / 'model/leg_geometry/leg_geometry.c',
            chassis / 'model/model_generated/model_generated.c',
        ]
        with tempfile.TemporaryDirectory(prefix='com_observer_test_') as d:
            d = Path(d)
            src = d / 'test.c'
            exe = d / 'test'
            src.write_text(C_TEST)
            includes = sorted({str(p.parent) for p in chassis.rglob('*.h')
                               if 'rk3568' not in p.parts})
            cmd = ['cc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-O2',
                   str(src)] + [str(p) for p in sources]
            for inc in includes:
                cmd += ['-I', inc]
            cmd += ['-lm', '-o', str(exe)]
            subprocess.run(cmd, check=True)
            out = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, out.stdout + out.stderr)


if __name__ == '__main__':
    unittest.main()
