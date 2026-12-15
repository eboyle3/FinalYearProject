#ifndef INTERMITTENT_CONFIG_H
#define INTERMITTENT_CONFIG_H

#include <Arduino.h>
#include <stdint.h>

/*
 * ============================================================================
 * OPERATING PROFILE SELECTION
 * ============================================================================
 * Set BENCH_DEMO_MODE to 0 for field physiological thresholds derived from
 * ISO 9886:2004 & ACGIH TLVs for firefighters and underground miners.
 *
 * Set BENCH_DEMO_MODE to 1 for rapid lab-bench validation (finger-warming the
 * TMP117 above 26.0 C accumulates a 15 C*s dose budget in ~15-30 seconds so
 * power-interruption recovery can be demonstrated live on the LaunchPad).
 */
#define BENCH_DEMO_MODE                 0

/* Enable passive external RC remanence timekeeper (CusTARD) on P1.5 -> P1.4 */
#define ENABLE_CUSTARD_RC_TIMEKEEPER    1

/* Enable diagnostic UART output at 115200 baud ONLY when V_cap >= 2.85 V */
#define ENABLE_ENERGY_GATED_UART        1

/*
 * ============================================================================
 * HARDWARE PIN MAPPING (MSP-EXP430FR5994 LaunchPad)
 * ============================================================================
 */
#define TMP_I2C_MODULE                  1       // eUSCI_B1: P5.0 = SDA, P5.1 = SCL
#define SDA_PIN                         P5_0    // SparkFun TMP117 SDA
#define SCL_PIN                         P5_1    // SparkFun TMP117 SCL
#define TMP_INT_PIN                     P6_2    // TMP117 open-drain ALERT pin
#define BUZZER_PIN                      P8_1    // Piezo speaker / driver pin

/* Optional CusTARD passive RC remanence timekeeper pins */
#define REM_ADC_PIN                     P1_4    // Analog channel A4 (ADC12INCH_4)
#define REM_ADC_INCH                    ADC12INCH_4
#define REM_CHG_PIN                     P1_5    // Charges C_rem via BAS70 Schottky

/*
 * ============================================================================
 * FIXED-POINT Q8.7 TEMPERATURE REPRESENTATION
 * ============================================================================
 * TMP117 native register resolution is 1/128 C (0.0078125 C/LSB).
 * Operating directly in signed Q8.7 integers avoids all software IEEE-754
 * floating-point routines on the FPU-less MSP430 CPU, minimizing atomic task
 * energy and execution time.
 */
#define Q7_SCALE                        128L
#define CELSIUS_TO_Q7(degC_x100)        ((int16_t)(((int32_t)(degC_x100) * Q7_SCALE) / 100L))

#define TEMP_BUFFER_SIZE                5       // Rolling history size in FRAM

#if (BENCH_DEMO_MODE == 0)
/*
 * FIELD PHYSIOLOGICAL PROFILE (ISO 9886:2004 & ACGIH Heat-Strain TLVs)
 * - In-ear (occluded auditory canal) tracks hypothalamic blood temperature
 *   with an average steady-state offset of ~ -0.40 C relative to deep core.
 * - Strain integrates above T_warn = 38.00 C relative to T_base = 37.50 C:
 *     * At 38.00 C core (excess 0.50 C): 450 C*s budget -> 15.0 min limit
 *     * At 38.50 C core (ACGIH acclimatized TLV, excess 1.00 C) -> 7.5 min
 *     * At 39.00 C core (ISO 9886 acute ceiling) -> immediate evacuation alarm
 */
#define EAR_TO_CORE_OFFSET_Q7           CELSIUS_TO_Q7(40)     // +0.40 C (+51 LSB)
#define TEMP_BASE_Q7                    CELSIUS_TO_Q7(3750)   // 37.50 C
#define TEMP_COOL_HYST_Q7               CELSIUS_TO_Q7(3780)   // 37.80 C recovery band
#define TEMP_WARN_HIGH_Q7               CELSIUS_TO_Q7(3800)   // 38.00 C strain onset
#define TEMP_ACGIH_TLV_Q7               CELSIUS_TO_Q7(3850)   // 38.50 C acclimatized TLV
#define TEMP_ACUTE_CRIT_Q7              CELSIUS_TO_Q7(3900)   // 39.00 C immediate alarm

/* 450 C*s cumulative thermal dose budget = 450 * 128 = 57,600 Q7*s */
#define THERMAL_DOSE_LIMIT_Q7_SEC       (450L * Q7_SCALE)

/* Recovery cooling decay when T_core < 37.80 C: 0.25 C*s per second (32 Q7*s/s) */
#define COOLING_DECAY_Q7_PER_SEC        32L

/* Nominal LPM3 sensing period in seconds */
#define SAMPLE_INTERVAL_SEC             5U

#else
/*
 * LAB BENCH DEMO PROFILE (Finger-warmed TMP117 testbed validation)
 */
#define EAR_TO_CORE_OFFSET_Q7           0
#define TEMP_BASE_Q7                    CELSIUS_TO_Q7(2500)   // 25.00 C
#define TEMP_COOL_HYST_Q7               CELSIUS_TO_Q7(2550)   // 25.50 C
#define TEMP_WARN_HIGH_Q7               CELSIUS_TO_Q7(2600)   // 26.00 C
#define TEMP_ACGIH_TLV_Q7               CELSIUS_TO_Q7(2750)   // 27.50 C
#define TEMP_ACUTE_CRIT_Q7              CELSIUS_TO_Q7(3000)   // 30.00 C
#define THERMAL_DOSE_LIMIT_Q7_SEC       (20L * Q7_SCALE)      // 20 C*s (~20s @ 26C)
#define COOLING_DECAY_Q7_PER_SEC        64L                   // 0.50 C*s/s recovery
#define SAMPLE_INTERVAL_SEC             2U
#endif

/*
 * ============================================================================
 * SUPERCAPACITOR FEDERATED ENERGY-GATING THRESHOLDS (mV)
 * ============================================================================
 * MSP430FR5994 + TMP117 operate down to 1.80 V (SVSH brownout ~1.80 V).
 * Gating task quanta by available supercapacitor voltage prevents high-current
 * piezo actuation from collapsing V_cap mid-task (actuator livelock).
 */
#define VCAP_MIN_SENSE_MV               1950U   // Gate for TMP117 1-shot + FRAM commit
#define VCAP_MIN_REM_CHARGE_MV          2300U   // Gate for topping up C_rem timekeeper
#define VCAP_MIN_BUZZ_MV                2650U   // Gate for 1 atomic 80 ms piezo chirp
#define VCAP_MIN_UART_MV                2850U   // Gate for optional 115200-baud UART log

/*
 * ============================================================================
 * CUSTARD RC REMANENCE TIMEKEEPER PARAMETERS
 * ============================================================================
 * External passive network: C_rem = 10 uF, R_rem = 10 MOhm -> tau = 100 s.
 * Usable estimation range ~ 1 s to 5*tau (500 s). Outages exceeding
 * MAX_UNPOWERED_HORIZON_SEC assume worker exited the hot zone & cooled down.
 */
#define CUSTARD_TAU_SEC                 100UL
#define CUSTARD_MIN_VALID_MV            80U     // Noise floor below which cap is depleted
#define FALLBACK_BLACKOUT_SEC           5UL     // Conservative estimate if RC unwired
#define MAX_UNPOWERED_HORIZON_SEC       1800UL  // 30 min full cool-down horizon

/*
 * ============================================================================
 * ATOMIC PIEZO ALARM PARAMETERS
 * ============================================================================
 * Small piezo elements exhibit acoustic resonance around 2.5 - 3.0 kHz.
 * Breaking a multi-beep alarm into 80 ms atomic chirp quanta bounds per-task
 * energy to ~1.5 mJ and allows chirps to pace across recharge cycles.
 */
#define BUZZER_RESONANT_HZ              2700U
#define BUZZER_CHIRP_MS                 80U
#define BUZZER_INTER_CHIRP_MS           120U
#define ALERT_CHIRPS_DOSE               6U      // Chirps queued on cumulative dose limit
#define ALERT_CHIRPS_CRITICAL           10U     // Chirps queued on acute 39.0 C ceiling
#define ALERT_REARM_COOLDOWN_SEC        60U     // Minimum interval before re-queuing alarm

#endif /* INTERMITTENT_CONFIG_H */
