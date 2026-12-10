/*
 * ORBIT-ZERO — 12-Byte CubeSat ADCS & 3-Axis Reaction Wheel Core
 * Architecture: Single-File, Zero-Allocation (Zero-GC), Dual-ECU Radiation-Safe
 * Lead Architect: jk
 *
 * Exact 12-Byte Packed Layout (sizeof == 12 Bytes):
 *   Pipe 1 [4B - Attitude]  : uint32_t packed_omega_mode (3x 10-bit signed wx,wy,wz + 2-bit mode)
 *   Pipe 2 [4B - RW Torque] : uint32_t packed_torque_desat (3x 10-bit signed Tx,Ty,Tz + 2-bit desat/ecu)
 *   Pipe 3 [4B - Power/SEU] : uint16_t solar_bus_mV + uint16_t crc16
 * Downlink Bandwidth @ 8 Hz: 12 B * 8 Hz = 96 B/s = 0.09375 KB/s
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define MODE_DETUMBLE       0U
#define MODE_NADIR_POINT    1U
#define MODE_SAFE_SUN       2U

#define RW_SAT_RPM          6000.0f /* Reaction wheel saturation guard */
#define SEU_TIMEOUT_MS      50U     /* Dual-ECU failover threshold */

#pragma pack(push, 1)
typedef struct {
    uint32_t pipe1_attitude;    /* 3x 10-bit signed omega + 2-bit mode */
    uint32_t pipe2_rw_torque;   /* 3x 10-bit signed torque + bit30 desat + bit31 ecu_b */
    uint16_t solar_bus_mV;
    uint16_t crc16;
} OrbitZero_12B_Packet;
#pragma pack(pop)

typedef char assert_orbit_12b[(sizeof(OrbitZero_12B_Packet) == 12U) ? 1 : -1];

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint32_t pack_s10(int32_t v) {
    if (v > 511) v = 511;
    if (v < -512) v = -512;
    return (uint32_t)(v & 0x3FF);
}

static void orbit_adcs_step(
    OrbitZero_12B_Packet *pkt,
    float err_deg[3],
    float omega_deg_s[3],
    float rw_rpm[3],
    uint32_t seu_fault_ms,
    uint8_t *ecu_b_active,
    uint8_t *desat_active
) {
    /* 1. Radiation SEU / Dual-ECU Hot-Standby Watchdog (> 50 ms -> ECU-B Safe Sun-Pointing) */
    uint8_t mode = MODE_NADIR_POINT;
    if (seu_fault_ms > SEU_TIMEOUT_MS) {
        *ecu_b_active = 1U;
        mode = MODE_SAFE_SUN;
    }

    /* 2. Reaction Wheel Saturation Guard (> 6,000 RPM -> Magnetorquer Desaturation) */
    *desat_active = 0U;
    for (int i = 0; i < 3; i++) {
        if (fabsf(rw_rpm[i]) > RW_SAT_RPM) {
            *desat_active = 1U;
            rw_rpm[i] *= 0.92f; /* Magnetorquer momentum dump */
        }
    }

    /* 3. PD Attitude Control Law (Detumble / Nadir Pointing / Safe Sun) */
    float torque_mNm[3];
    for (int i = 0; i < 3; i++) {
        float kp = (mode == MODE_DETUMBLE) ? 0.0f : 0.45f;
        float kd = 0.85f;
        torque_mNm[i] = -(kp * err_deg[i] + kd * omega_deg_s[i]);
        /* Apply torque to spacecraft & conserve angular momentum on reaction wheel */
        omega_deg_s[i] += torque_mNm[i] * 0.12f;
        err_deg[i] += omega_deg_s[i] * 0.10f;
        rw_rpm[i] -= torque_mNm[i] * 18.0f;
    }

    /* 4. Pack strictly into 12-Byte Triple-Conduit Packet (Zero-Allocation) */
    pkt->pipe1_attitude =
        (pack_s10((int32_t)(omega_deg_s[0] * 20.0f)) << 0) |
        (pack_s10((int32_t)(omega_deg_s[1] * 20.0f)) << 10) |
        (pack_s10((int32_t)(omega_deg_s[2] * 20.0f)) << 20) |
        ((uint32_t)(mode & 0x03U) << 30);

    pkt->pipe2_rw_torque =
        (pack_s10((int32_t)(torque_mNm[0] * 10.0f)) << 0) |
        (pack_s10((int32_t)(torque_mNm[1] * 10.0f)) << 10) |
        (pack_s10((int32_t)(torque_mNm[2] * 10.0f)) << 20) |
        ((uint32_t)(*desat_active & 1U) << 30) |
        ((uint32_t)(*ecu_b_active & 1U) << 31);

    pkt->solar_bus_mV = 12400U;
    pkt->crc16 = crc16_ccitt((const uint8_t *)pkt, 10U);
}

int main(void) {
    printf("ORBIT-ZERO 12-Byte ADCS (sizeof = %u Bytes)\n", (unsigned)sizeof(OrbitZero_12B_Packet));
    return 0;
}
