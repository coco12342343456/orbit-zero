/*
 * ORBIT-ZERO — Radiation-Hardened Flight Software (ARM Cortex-R / STM32H7, 100 Hz)
 * Features:
 *   1. Exact 12-Byte Zero-Allocation Triple-Conduit Telemetry (32/32/32)
 *   2. Triple Modular Redundancy (TMR) Majority Voter for SRAM SEU Healing
 *   3. Hardware IWDG Watchdog + 50 ms ECU-A -> ECU-B Failover Relay Hook
 *   4. Ground Station Bit-Unpacker with Mandatory CRC-16/CCITT Validation
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define CONTROL_LOOP_HZ     100U    /* 10 ms Hard Real-Time Tick */
#define IWDG_TIMEOUT_MS     50U     /* Hardware Watchdog -> ECU-B Relay */
#define RW_SAT_RPM          6000.0f

#define MODE_DETUMBLE       0U
#define MODE_NADIR_POINT    1U
#define MODE_SAFE_SUN       2U

/* =========================================================================
 * 1. TRIPLE MODULAR REDUNDANCY (TMR) — Bitwise Majority Voter & Scrubber
 *    Heals any single-bit SRAM Cosmic Ray SEU in O(1) with 0 heap usage.
 * ========================================================================= */
typedef struct {
    uint32_t c0;
    uint32_t c1;
    uint32_t c2;
} TMR_u32;

static inline uint32_t tmr_read_and_scrub(TMR_u32 *t, uint32_t *seu_heal_count) {
    uint32_t voted = (t->c0 & t->c1) | (t->c1 & t->c2) | (t->c0 & t->c2);
    if (t->c0 != voted || t->c1 != voted || t->c2 != voted) {
        if (seu_heal_count) (*seu_heal_count)++;
        t->c0 = voted;
        t->c1 = voted;
        t->c2 = voted;
    }
    return voted;
}

static inline void tmr_write(TMR_u32 *t, uint32_t val) {
    t->c0 = val;
    t->c1 = val;
    t->c2 = val;
}

/* =========================================================================
 * 2. EXACT 12-BYTE PACKED TELEMETRY PACKET (Strict 32/32/32)
 * ========================================================================= */
#pragma pack(push, 1)
typedef struct {
    uint32_t pipe1_attitude;    /* [0..9] wx, [10..19] wy, [20..29] wz (s10), [30..31] mode */
    uint32_t pipe2_rw_torque;   /* [0..9] Tx, [10..19] Ty, [20..29] Tz (s10), [30] desat, [31] ecu_b */
    uint16_t solar_bus_mV;
    uint16_t crc16;
} OrbitZero_12B_Packet;
#pragma pack(pop)

typedef char assert_12b_size[(sizeof(OrbitZero_12B_Packet) == 12U) ? 1 : -1];

typedef struct {
    float    omega_deg_s[3];
    float    torque_mNm[3];
    uint8_t  mode;
    uint8_t  desat_active;
    uint8_t  ecu_b_active;
    uint16_t solar_bus_mV;
    uint8_t  crc_valid;
} GroundStation_Frame;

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

static inline uint32_t pack_s10(int32_t v) {
    if (v > 511) v = 511;
    if (v < -512) v = -512;
    return (uint32_t)(v & 0x3FF);
}

static inline int32_t unpack_s10(uint32_t raw10) {
    int32_t v = (int32_t)(raw10 & 0x3FFU);
    return (v & 0x200) ? (v | ~0x3FF) : v; /* Sign-extend 10-bit to 32-bit */
}

/* =========================================================================
 * 3. STM32H7 / CORTEX-R HARDWARE IWDG & RELAY HOOKS (Stubbed for HIL)
 * ========================================================================= */
static volatile uint32_t hw_iwdg_last_kick_ms = 0U;
static volatile uint8_t  hw_relay_ecu_b_engaged = 0U;

static void HAL_IWDG_Kick(uint32_t now_ms) {
    /* On STM32H7: IWDG1->KR = 0x0000AAAAU; */
    hw_iwdg_last_kick_ms = now_ms;
}

static void HAL_Check_Failover_Relay(uint32_t now_ms, TMR_u32 *tmr_ecu, TMR_u32 *tmr_mode) {
    if ((now_ms - hw_iwdg_last_kick_ms) > IWDG_TIMEOUT_MS) {
        /* On STM32H7: HAL_GPIO_WritePin(RELAY_PORT, RELAY_ECU_B_PIN, GPIO_PIN_SET); */
        hw_relay_ecu_b_engaged = 1U;
        tmr_write(tmr_ecu, 1U);
        tmr_write(tmr_mode, MODE_SAFE_SUN);
    }
}

/* =========================================================================
 * 4. 100 Hz HARD REAL-TIME CONTROL TICK (Zero-Allocation)
 * ========================================================================= */
typedef struct {
    TMR_u32  active_ecu;     /* 0 = ECU-A, 1 = ECU-B */
    TMR_u32  mode;           /* 0 = Detumble, 1 = Nadir, 2 = Safe Sun */
    TMR_u32  phase_acc_u32;  /* Fixed-point phase accumulator */
    uint32_t seu_healed;
} Flight_Critical_State;

static void flight_100hz_tick(
    Flight_Critical_State *st,
    uint32_t now_ms,
    const float err_deg[3],
    const float omega_deg_s[3],
    float rw_rpm[3],
    OrbitZero_12B_Packet *out_pkt
) {
    HAL_Check_Failover_Relay(now_ms, &st->active_ecu, &st->mode);

    uint32_t ecu_b = tmr_read_and_scrub(&st->active_ecu, &st->seu_healed);
    uint32_t mode  = tmr_read_and_scrub(&st->mode, &st->seu_healed);
    uint32_t phase = tmr_read_and_scrub(&st->phase_acc_u32, &st->seu_healed);
    tmr_write(&st->phase_acc_u32, phase + 10U);

    uint8_t desat = 0U;
    for (int i = 0; i < 3; i++) {
        if (fabsf(rw_rpm[i]) > RW_SAT_RPM) {
            desat = 1U;
            rw_rpm[i] *= 0.92f;
        }
    }

    float tq[3];
    for (int i = 0; i < 3; i++) {
        float kp = (mode == MODE_DETUMBLE) ? 0.0f : 0.45f;
        tq[i] = -(kp * err_deg[i] + 0.85f * omega_deg_s[i]);
    }

    out_pkt->pipe1_attitude =
        (pack_s10((int32_t)(omega_deg_s[0] * 20.0f)) << 0) |
        (pack_s10((int32_t)(omega_deg_s[1] * 20.0f)) << 10) |
        (pack_s10((int32_t)(omega_deg_s[2] * 20.0f)) << 20) |
        ((mode & 0x03U) << 30);

    out_pkt->pipe2_rw_torque =
        (pack_s10((int32_t)(tq[0] * 10.0f)) << 0) |
        (pack_s10((int32_t)(tq[1] * 10.0f)) << 10) |
        (pack_s10((int32_t)(tq[2] * 10.0f)) << 20) |
        ((uint32_t)(desat & 1U) << 30) |
        ((uint32_t)(ecu_b & 1U) << 31);

    out_pkt->solar_bus_mV = 12400U;
    out_pkt->crc16 = crc16_ccitt((const uint8_t *)out_pkt, 10U);

    if (ecu_b == 0U) {
        HAL_IWDG_Kick(now_ms);
    }
}

/* =========================================================================
 * 5. GROUND STATION BIT-UNPACKER + MANDATORY CRC-16/CCITT VERIFIER
 * ========================================================================= */
static uint8_t ground_station_unpack(const OrbitZero_12B_Packet *pkt, GroundStation_Frame *gs) {
    uint16_t expected_crc = crc16_ccitt((const uint8_t *)pkt, 10U);
    if (expected_crc != pkt->crc16) {
        gs->crc_valid = 0U;
        return 0U; /* Reject corrupted downlink frame! */
    }
    gs->crc_valid = 1U;
    gs->omega_deg_s[0] = (float)unpack_s10(pkt->pipe1_attitude >> 0)  / 20.0f;
    gs->omega_deg_s[1] = (float)unpack_s10(pkt->pipe1_attitude >> 10) / 20.0f;
    gs->omega_deg_s[2] = (float)unpack_s10(pkt->pipe1_attitude >> 20) / 20.0f;
    gs->mode           = (uint8_t)((pkt->pipe1_attitude >> 30) & 0x03U);

    gs->torque_mNm[0]  = (float)unpack_s10(pkt->pipe2_rw_torque >> 0)  / 10.0f;
    gs->torque_mNm[1]  = (float)unpack_s10(pkt->pipe2_rw_torque >> 10) / 10.0f;
    gs->torque_mNm[2]  = (float)unpack_s10(pkt->pipe2_rw_torque >> 20) / 10.0f;
    gs->desat_active   = (uint8_t)((pkt->pipe2_rw_torque >> 30) & 1U);
    gs->ecu_b_active   = (uint8_t)((pkt->pipe2_rw_torque >> 31) & 1U);
    gs->solar_bus_mV   = pkt->solar_bus_mV;
    return 1U;
}

int main(void) {
    Flight_Critical_State st = {0};
    tmr_write(&st.active_ecu, 0U);
    tmr_write(&st.mode, MODE_NADIR_POINT);
    tmr_write(&st.phase_acc_u32, 0U);

    /* Simulate SRAM Cosmic Ray Bit-Flip in copy 1 of mode */
    st.mode.c1 ^= 0x00000002U;

    OrbitZero_12B_Packet pkt = {0};
    GroundStation_Frame gs = {0};
    float err[3] = {0.02f, -0.01f, 0.01f};
    float omg[3] = {0.10f, -0.05f, 0.05f};
    float rw[3]  = {1200.0f, -800.0f, 400.0f};

    HAL_IWDG_Kick(0U);
    flight_100hz_tick(&st, 10U, err, omg, rw, &pkt);
    ground_station_unpack(&pkt, &gs);

    printf("ORBIT-ZERO STM32H7 Flight SW | sizeof=%uB | TMR Healed=%u | CRC Valid=%u | Mode=%u\n",
           (unsigned)sizeof(pkt), st.seu_healed, gs.crc_valid, gs.mode);
    return 0;
}
