// Evaluates the original conversions and CRCs (included unchanged by generate.sh) on fixed inputs.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "consts.inc"
#include "types.inc"
#include "pvtypes.inc"
#include "crc8.cc"
#include "crc16.cc"
#include "conversions.inc"

int main() {
    const float values[] = {0.0f, 1e-4f, -1e-4f, 0.5f, -0.5f, 1.0f, 1.5708f, -1.5708f, 3.14159f, -3.14159f, 2.2f,
                            -2.7f, 6.28318530717f, 7.5f, -9.1f, 12.345f, 0.001f, 0.6f, 30.0f, 55.0f, 100.0f, 0.05f};
    const motor_type types[] = {m3536_32, m4538_19, m5046_20, m5047_09, m5047_36, m4438_30, m4438_32, m6056_36,
                                m5043_20, m7256_35, m60sg_35, m60bm_35, m5047_36_2, mGeneral};
    for (float v : values) {
        printf("pos %.9g %d\n", v, pos_float2int(v, radian_2pi));
        printf("vel %.9g %d\n", v, vel_float2int(v, radian_2pi));
        for (motor_type t : types) {
            printf("tqe %d %.9g %d\n", (int)t, v, tqe_float2int(v, t));
            printf("kp %d %.9g %d\n", (int)t, v, kp_float2int(v, radian_2pi, t));
        }
    }
    const int16_t raws[] = {0, 1, -1, 43, 1234, -1234, 2500, -2500, 5000, -5000, 9999, -9999, 32767, -32768};
    for (int16_t r : raws) {
        printf("posr %d %.9g\n", r, pos_int2float(r, radian_2pi));
        printf("velr %d %.9g\n", r, vel_int2float(r, radian_2pi));
        for (motor_type t : types) printf("tqer %d %d %.9g\n", (int)t, r, tqe_int2float(r, t));
    }
    unsigned char buf[64];
    srand(42);
    for (int n = 0; n <= 64; n += 7) {
        for (int i = 0; i < n; i++) buf[i] = (unsigned char)(rand() & 0xff);
        printf("crc %d", n);
        for (int i = 0; i < n; i++) printf(" %02x", buf[i]);
        printf(" | %02x %04x\n", Get_CRC8_Check_Sum(buf, n, 0xFF), crc_ccitt(0xFFFF, buf, n));
    }
    return 0;
}
