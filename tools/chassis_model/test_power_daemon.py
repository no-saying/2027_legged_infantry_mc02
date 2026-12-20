"""Real Daemon -> sensor snapshot -> power FSM, with hardware inputs stubbed."""
import ctypes as ct
from pathlib import Path
import subprocess
import tempfile
import unittest


class PowerDaemonTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[2]
        chassis = root/'application/chassis'
        cls.directory = tempfile.TemporaryDirectory(prefix='power_daemon_')
        temp = Path(cls.directory.name)
        # Only peripheral types/readers are replaced. All watchdog, snapshot,
        # aggregation and power transitions execute the actual firmware C.
        headers = {
            'bsp_dwt.h': '#include <stdint.h>\nuint32_t HAL_GetTick(void);\n',
            'buzzer.h': '',
            'dmmotor.h': '''#include "daemon.h"
typedef struct {
    struct { float position, velocity, torque; int total_round; } measure;
    struct { float p_max, v_max, t_max; } limits;
    unsigned feedback_count, last_feedback_ms;
    unsigned char feedback_online;
    DaemonInstance *motor_daemon;
} DMMotorInstance;
static inline float DMMotorGetUnwrappedPosition(const DMMotorInstance *m) {
    return m->measure.position + (float)m->measure.total_round * (2.0f * m->limits.p_max);
}
''',
            'dji_motor.h': '''#include "daemon.h"
typedef struct {
    struct { float speed_aps, real_current; } measure;
    DaemonInstance *daemon;
} DJIMotorInstance;
float DJIMotorOutputReductionRatio(const DJIMotorInstance *motor);
''',
            'CAN_supercap_communication.h': '''float get_battery_voltage_from_supercap(void);
unsigned get_supercap_energy(void);
unsigned get_supercap_online_state(void);
''',
        }
        for name, source in headers.items():
            (temp/name).write_text(source)
        host = temp/'host.c'
        host.write_text('''
#include "sensor_snapshot.h"
#include "fsm_power.h"
#include "dmmotor.h"
#include "dji_motor.h"
static DMMotorInstance legs[4];
static DJIMotorInstance wheels[2];
static DaemonInstance *dogs[6];
static SensorSnapshotConfig_t cfg;
static SensorRaw_t raw;
static FsmPower_t power;
static unsigned now;
static int imu_valid = 1;
unsigned HAL_GetTick(void) { return now; }
float DJIMotorOutputReductionRatio(const DJIMotorInstance *motor) { (void)motor; return 20.f; }
float get_battery_voltage_from_supercap(void) { return 24.f; }
unsigned get_supercap_energy(void) { return 50; }
unsigned get_supercap_online_state(void) { return 1; }
int IMUAttitude_Update(IMUState_t *out) { out->valid = imu_valid; return imu_valid ? 0 : -1; }

void HostInit(void) {
    for (int i=0; i<6; ++i) {
        Daemon_Init_Config_s c = {.reload_count=i<4 ? 20 : 2};
        dogs[i] = DaemonRegister(&c);
        if (i<4) legs[i].motor_daemon = dogs[i];
        else wheels[i-4].daemon = dogs[i];
    }
}
void HostReset(void) {
    now = 0; imu_valid = 1;
    FsmPower_Init(&power);
    for (int i=0; i<6; ++i) {
        dogs[i]->temp_count = 0;
        if (i<4) {
            legs[i].feedback_count = 0;
            legs[i].feedback_online = 0;
            legs[i].last_feedback_ms = 0;
            legs[i].motor_daemon = dogs[i];
            cfg.leg_motors[i] = &legs[i];
        } else {
            wheels[i-4].daemon = dogs[i];
            cfg.wheel_motors[i-4] = &wheels[i-4];
        }
    }
    SensorSnapshot_Init(&cfg);
}
void HostReceive(int i) {
    DaemonReload(dogs[i]);
    if (i<4) {
        legs[i].feedback_count++;
        legs[i].feedback_online = 1;
        legs[i].last_feedback_ms = now;
        legs[i].measure.position = .2f + i*.1f;
    }
}
void HostTick10(int skip) {
    for (int i=0; i<6; ++i) if (i != skip) HostReceive(i);
    now += 10;
    DaemonTask();
}
int HostStep(int forced) {
    SensorSnapshot_Update(&raw);
    return FsmPower_Step(&power, SensorSnapshot_PowerReady(&raw), forced,
                         .001f, now, power.state);
}
int HostReady(void) { return SensorSnapshot_PowerReady(&raw); }
int HostOnline(int i) { return i<4 ? raw.leg_online[i] : raw.wheel_online[i-4]; }
float HostAngle(int i) { return raw.e_id[i]; }
int HostLegacyOnline(int i) { return legs[i].feedback_online; }
int HostImuValid(void) { return raw.imu.valid; }
void HostImu(int valid) { imu_valid = valid; }
void HostTime(unsigned value) { now = value; }
void HostCounter(int i, int count) { dogs[i]->temp_count = count; }
void HostMissing(int i, int instance) {
    if (i<4) {
        if (instance) cfg.leg_motors[i] = 0;
        else legs[i].motor_daemon = 0;
    } else {
        if (instance) cfg.wheel_motors[i-4] = 0;
        else wheels[i-4].daemon = 0;
    }
    SensorSnapshot_Init(&cfg);
}
int HostNullReady(void) { return SensorSnapshot_PowerReady(0); }
''')
        command = ['cc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC']
        inc_dirs = sorted({p.parent for p in chassis.rglob('*.h') if 'rk3568' not in p.parts})
        for directory in [temp, root/'modules/daemon'] + inc_dirs:
            command += ['-I', str(directory)]
        command += [str(host), str(root/'modules/daemon/daemon.c'),
                    str(chassis/'sense_algorithm/sensor_snapshot/sensor_snapshot.c'),
                    str(chassis/'state_machine/fsm_power/fsm_power.c'), '-lm', '-o', str(temp/'power.so')]
        subprocess.run(command, check=True)
        cls.lib = ct.CDLL(str(temp/'power.so'))
        for name in ('HostReceive', 'HostTick10', 'HostStep', 'HostOnline',
                     'HostAngle', 'HostLegacyOnline', 'HostImu'):
            getattr(cls.lib, name).argtypes = [ct.c_int]
        cls.lib.HostTime.argtypes = [ct.c_uint]
        cls.lib.HostAngle.restype = ct.c_float
        cls.lib.HostCounter.argtypes = cls.lib.HostMissing.argtypes = [ct.c_int, ct.c_int]
        cls.lib.HostInit()

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def setUp(self):
        self.lib.HostReset()

    def receive_all(self):
        for i in range(6):
            self.lib.HostReceive(i)

    def tick(self, skip=-1):
        self.lib.HostTick10(skip)
        return self.lib.HostStep(0)

    def test_startup_without_feedback_is_dead(self):
        self.assertEqual(self.lib.HostStep(0), 0)
        self.assertEqual(self.lib.HostReady(), 0)
        # Registration/grace alone must not manufacture a DM angle sample.
        for i in range(6):
            self.lib.HostCounter(i, 2)
        self.assertEqual(self.lib.HostStep(0), 0)
        self.assertEqual(self.lib.HostNullReady(), 0)

    def test_all_online_requires_100ms_and_uses_real_time(self):
        self.receive_all()
        self.assertEqual(self.lib.HostStep(0), 1)
        # Repeated calls without elapsed time return immediately and cannot
        # advance the stable interval, even with the nominal dt=.001.
        for _ in range(1000):
            self.assertEqual(self.lib.HostStep(0), 1)
        for _ in range(9):
            self.assertEqual(self.tick(), 1)
        self.lib.HostTime(99)
        self.assertEqual(self.lib.HostStep(0), 1)
        self.lib.HostTime(100)
        self.assertEqual(self.lib.HostStep(0), 2)
        self.assertEqual(self.tick(), 2)

    def test_each_motor_expiry_is_immediately_dead_and_old_angles_remain(self):
        for motor in range(6):
            with self.subTest(motor=motor):
                self.lib.HostReset()
                self.receive_all()
                self.lib.HostStep(0)
                ticks = 20 if motor<4 else 2
                for tick in range(1, ticks):
                    self.assertEqual(self.tick(motor), 1 if tick < 10 else 2)
                    self.assertEqual(self.lib.HostOnline(motor), 1)
                self.assertEqual(self.tick(motor), 0)
                self.assertEqual(self.lib.HostOnline(motor), 0)
                self.assertEqual(self.lib.HostImuValid(), 1)
                if motor<4:
                    # No callback has cleared the legacy flag. The snapshot
                    # must already see expiry through DaemonIsOnline itself.
                    self.assertEqual(self.lib.HostLegacyOnline(motor), 1)
                    self.assertAlmostEqual(self.lib.HostAngle(motor), .2+motor*.1, places=6)

    def test_reconnection_and_another_dropout_restart_the_full_stable_time(self):
        self.receive_all()
        self.lib.HostStep(0)
        self.assertEqual(self.tick(4), 1)
        self.assertEqual(self.tick(4), 0)
        self.lib.HostReceive(4)
        self.assertEqual(self.lib.HostStep(0), 1)
        for _ in range(9):
            self.assertEqual(self.tick(), 1)
        # A second failed heartbeat discards the almost-complete interval.
        self.lib.HostCounter(1, 0)
        self.assertEqual(self.lib.HostStep(0), 0)
        self.lib.HostReceive(1)
        self.assertEqual(self.lib.HostStep(0), 1)
        for _ in range(9):
            self.assertEqual(self.tick(), 1)
        self.assertEqual(self.tick(), 2)

    def test_snapshot_uses_daemon_instead_of_a_second_timestamp_timeout(self):
        self.receive_all()
        self.lib.HostTime(10000)
        self.assertEqual(self.lib.HostStep(0), 1)
        self.assertEqual(self.lib.HostReady(), 1)

    def test_missing_motor_or_daemon_cannot_pass_power_readiness(self):
        for motor in range(6):
            for instance in (0, 1):
                self.lib.HostReset()
                self.receive_all()
                self.lib.HostMissing(motor, instance)
                self.assertEqual(self.lib.HostStep(0), 0)

    def test_imu_validity_and_forced_stop_keep_their_existing_roles(self):
        self.receive_all()
        self.lib.HostImu(0)
        self.assertEqual(self.lib.HostStep(0), 0)
        self.lib.HostImu(1)
        self.assertEqual(self.lib.HostStep(0), 1)
        self.assertEqual(self.lib.HostStep(1), 0)


if __name__ == '__main__':
    unittest.main()
