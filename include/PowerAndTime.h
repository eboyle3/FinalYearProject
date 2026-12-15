#ifndef POWER_AND_TIME_H
#define POWER_AND_TIME_H

#include <Arduino.h>
#include <stdint.h>
#include "IntermittentConfig.h"

/*
 * ============================================================================
 * RESET CLASSIFICATION, ADC12_B ENERGY MONITOR, CUSTARD RC TIMEKEEPER & LPM3
 * ============================================================================
 */

enum BootCause {
  BOOT_POWER_LOSS_BOR = 0,   // Cold start or SVSH brownout (< 1.80 V)
  BOOT_LPM5_WAKEUP    = 1,   // Wakeup from LPM3.5 / LPM4.5
  BOOT_WARM_RESET     = 2    // External RST pin or software reset
};

extern volatile uint16_t g_aclkHz;
extern volatile bool     g_timerA2Wake;

/* Forward declaration of Energia internal watchdog interval restoration */
extern "C" void enableWatchDogIntervalMode(void);

/*
 * Drains SYSRSTIV generator to classify whether volatile clocks survived or
 * if a full power-loss brownout occurred.
 */
inline BootCause classifyBootCause(uint16_t &primaryVectorOut) {
  BootCause cause = BOOT_WARM_RESET;
  primaryVectorOut = 0U;

  for (uint8_t guard = 0; guard < 16U; ++guard) {
    uint16_t iv = SYSRSTIV;
    if (iv == SYSRSTIV__NONE) {
      break;
    }
    if (primaryVectorOut == 0U) {
      primaryVectorOut = iv;
    }
    if (iv == SYSRSTIV__BOR || iv == SYSRSTIV__SVSHIFG) {
      cause = BOOT_POWER_LOSS_BOR;
    } else if (iv == SYSRSTIV__LPM5WU && cause != BOOT_POWER_LOSS_BOR) {
      cause = BOOT_LPM5_WAKEUP;
    }
  }
  return cause;
}

/*
 * Terminate unused GPIO ports as driven-low outputs so floating CMOS input
 * buffers do not draw 10-100 uA of shoot-through current during LPM3 sleep.
 * Preserves active pins:
 * - P1.0/P1.1 (LaunchPad LEDs, driven LOW), P1.4 (A4 CusTARD), P1.5 (Chg)
 * - P2.0/P2.1 (ezFET UART TX/RX)
 * - P5.0/P5.1 (eUSCI_B1 I2C SDA/SCL)
 * - P6.2 (TMP117 ALERT input)
 * - P8.1 (Piezo buzzer output, driven LOW)
 * - PJ.4/PJ.5 (32.768 kHz LFXT crystal)
 */
inline void configureLowPowerPins() {
  P3OUT = 0x00; P3DIR = 0xFF;
  P4OUT = 0x00; P4DIR = 0xFF;
  P7OUT = 0x00; P7DIR = 0xFF;

  // Unused pins on active ports driven low
  P1OUT &= ~(BIT0 | BIT1 | BIT2 | BIT3 | BIT6 | BIT7);
  P1DIR |=  (BIT0 | BIT1 | BIT2 | BIT3 | BIT6 | BIT7);

  P2OUT &= ~(BIT2 | BIT3 | BIT4 | BIT5 | BIT6 | BIT7);
  P2DIR |=  (BIT2 | BIT3 | BIT4 | BIT5 | BIT6 | BIT7);

  P5OUT &= ~(BIT2 | BIT3 | BIT4 | BIT7);
  P5DIR |=  (BIT2 | BIT3 | BIT4 | BIT7);
  // LaunchPad buttons P5.5 / P5.6 pulled up cleanly so inputs never float
  P5DIR &= ~(BIT5 | BIT6);
  P5OUT |=  (BIT5 | BIT6);
  P5REN |=  (BIT5 | BIT6);

  P6OUT &= ~(BIT0 | BIT1 | BIT3 | BIT4 | BIT5 | BIT6 | BIT7);
  P6DIR |=  (BIT0 | BIT1 | BIT3 | BIT4 | BIT5 | BIT6 | BIT7);

  P8OUT = 0x00;
  P8DIR = 0xFF; // Includes P8.1 buzzer initialized LOW

#if ENABLE_CUSTARD_RC_TIMEKEEPER
  // Put P1.4 (A4) in ternary analog mode immediately so digital buffer is off
  P1DIR  &= ~BIT4;
  P1REN  &= ~BIT4;
  P1SEL0 |=  BIT4;
  P1SEL1 |=  BIT4;

  // Put P1.5 (charge pin) in high-Z / low state until explicit top-up
  P1OUT  &= ~BIT5;
  P1DIR  |=  BIT5;
#endif
}

/*
 * Low-level single-shot 12-bit ADC12_B conversion against internal REF_A.
 * Automatically shuts down both ADC12_B and REF_A immediately after sampling
 * so quiescent draw returns to 0 nA (< 15 nJ per conversion).
 */
inline uint16_t sampleAdc12InternalRef(uint16_t inch,
                                       uint16_t refVselBits,
                                       bool     enableBatMap,
                                       uint16_t shtBits) {
  uint16_t guard = 2000U;
  while ((REFCTL0 & REFGENBUSY) && --guard) {}

  REFCTL0 = refVselBits | REFON | REFTCOFF;

  guard = 4000U;
  while (!(REFCTL0 & REFGENRDY) && --guard) {}
  // Brief settling allowance (~30 us at 16 MHz)
  __delay_cycles(480);

  ADC12CTL0 &= ~ADC12ENC;
  ADC12CTL0  = shtBits | ADC12ON;
  ADC12CTL1  = ADC12SHP;                      // MODOSC (~4.8 MHz), single conversion
  ADC12CTL2  = ADC12RES__12BIT;
  ADC12CTL3  = enableBatMap ? ADC12BATMAP : 0U;
  ADC12MCTL0 = ADC12VRSEL_1 | (inch & 0x001FU);
  ADC12IFGR0 = 0U;

  ADC12CTL0 |= (ADC12ENC | ADC12SC);

  guard = 4000U;
  while (!(ADC12IFGR0 & ADC12IFG0) && --guard) {}
  uint16_t raw = ADC12MEM0;

  // Power down ADC12_B and internal voltage reference immediately
  ADC12CTL0 &= ~ADC12ENC;
  ADC12CTL0  = 0U;
  ADC12CTL3  = 0U;

  guard = 2000U;
  while ((REFCTL0 & REFGENBUSY) && --guard) {}
  REFCTL0 = REFTCOFF;

  return raw;
}

/*
 * Zero-external-component supercapacitor voltage measurement (in mV) across
 * the full 1.80 V - 3.60 V operating envelope of the MSP430FR5994:
 * - Stage 1 samples AVCC/2 (ADC12BATMAP on A31) against 1.2 V ref (valid down
 *   to 1.80 V). If V_cap < 2.28 V (raw < 3890), returns exact mV directly.
 * - Stage 2 switches to 2.0 V ref (valid >= 2.20 V, full-scale 4.00 V) when
 *   V_cap >= 2.28 V so readings above 2.40 V never saturate.
 */
inline uint16_t readSupercapMv() {
  uint16_t raw1v2 = sampleAdc12InternalRef(ADC12INCH_31,
                                           REFVSEL_0,
                                           true,
                                           ADC12SHT0_4);
  if (raw1v2 < 3890U) {
    return (uint16_t)(((uint32_t)raw1v2 * 2400UL) / 4095UL);
  }

  uint16_t raw2v0 = sampleAdc12InternalRef(ADC12INCH_31,
                                           REFVSEL_1,
                                           true,
                                           ADC12SHT0_4);
  return (uint16_t)(((uint32_t)raw2v0 * 4000UL) / 4095UL);
}

/*
 * Samples residual voltage (mV) on external CusTARD remanence capacitor (A4).
 * Uses 256-cycle sample-and-hold window (ADC12SHT0_8) to accommodate the
 * high-impedance isolation resistor R_iso without charge-sharing droop.
 */
inline uint16_t sampleRemanenceCapMv(uint16_t currentVcapMv) {
#if ENABLE_CUSTARD_RC_TIMEKEEPER
  P1DIR  &= ~BIT4;
  P1REN  &= ~BIT4;
  P1SEL0 |=  BIT4;
  P1SEL1 |=  BIT4;

  if (currentVcapMv >= 2280U) {
    uint16_t raw2v0 = sampleAdc12InternalRef(REM_ADC_INCH,
                                             REFVSEL_1,
                                             false,
                                             ADC12SHT0_8);
    if (raw2v0 < 4050U) {
      return (uint16_t)(((uint32_t)raw2v0 * 2000UL) / 4095UL);
    }
  } else {
    uint16_t raw1v2 = sampleAdc12InternalRef(REM_ADC_INCH,
                                             REFVSEL_0,
                                             false,
                                             ADC12SHT0_8);
    if (raw1v2 < 4050U) {
      return (uint16_t)(((uint32_t)raw1v2 * 1200UL) / 4095UL);
    }
  }

  // Fallback ratiometric to AVCC when V_rem > 2.0 V (freshly charged cap)
  ADC12CTL0 &= ~ADC12ENC;
  ADC12CTL0  = ADC12SHT0_8 | ADC12ON;
  ADC12CTL1  = ADC12SHP;
  ADC12CTL2  = ADC12RES__12BIT;
  ADC12CTL3  = 0U;
  ADC12MCTL0 = ADC12VRSEL_0 | REM_ADC_INCH;   // VR+ = AVCC
  ADC12IFGR0 = 0U;
  ADC12CTL0 |= (ADC12ENC | ADC12SC);

  uint16_t guard = 4000U;
  while (!(ADC12IFGR0 & ADC12IFG0) && --guard) {}
  uint16_t rawAvcc = ADC12MEM0;

  ADC12CTL0 &= ~ADC12ENC;
  ADC12CTL0  = 0U;
  return (uint16_t)(((uint32_t)rawAvcc * (uint32_t)currentVcapMv) / 4095UL);
#else
  (void)currentVcapMv;
  return 0U;
#endif
}

/*
 * Tops up external CusTARD capacitor via P1.5 -> BAS70 Schottky diode and
 * measures the actual stored reference V_0 (mV) to save in FRAM.
 * Returns 0 if the external RC circuit is unconnected on the testbed.
 */
inline uint16_t chargeRemanenceCap(uint16_t currentVcapMv) {
#if ENABLE_CUSTARD_RC_TIMEKEEPER
  P1DIR |= BIT5;
  P1OUT |= BIT5;
  // ~3 ms charge pulse through 100 Ohm into 10 uF (3 * R_lim * C_rem = 3 ms)
  delay(3);
  P1OUT &= ~BIT5;

  uint16_t measuredV0 = sampleRemanenceCapMv(currentVcapMv);
  // Sanity check: if external C_rem is wired, V_0 will be >= 1400 mV
  if (measuredV0 < 1400U) {
    return 0U;
  }
  return measuredV0;
#else
  (void)currentVcapMv;
  return 0U;
#endif
}

/*
 * Pure-integer fixed-point natural logarithm estimator for CusTARD blackout
 * duration:
 *     dt_off = tau * ln(V_0 / V_rem)
 * Normalizes V_0 / V_rem into [1, 2) by power-of-2 bit shifts and applies a
 * 3rd-order Pade approximant in Q10 fixed-point (< 0.2% error, zero floats).
 */
inline uint32_t estimateBlackoutSeconds(uint16_t vRemMv, uint16_t v0SavedMv) {
  if (v0SavedMv < 1400U) {
    // External CusTARD RC circuit not detected/charged prior to power loss
    return FALLBACK_BLACKOUT_SEC;
  }
  if (vRemMv < CUSTARD_MIN_VALID_MV) {
    // Capacitor fully discharged (> 5*tau outage)
    return MAX_UNPOWERED_HORIZON_SEC;
  }
  if (vRemMv >= v0SavedMv) {
    return 1UL;
  }

  uint32_t num   = (uint32_t)v0SavedMv;
  uint32_t denom = (uint32_t)vRemMv;
  uint32_t shifts = 0UL;

  while ((denom << 1) <= num && shifts < 12UL) {
    denom <<= 1;
    shifts++;
  }

  // ln(2) in Q10 = 710 (1024 * 0.693147 = 709.78)
  uint32_t lnQ10 = shifts * 710UL;

  // u = num / denom in [1, 2); y = (num - denom) / (num + denom) in [0, 1/3)
  uint32_t yQ10  = ((num - denom) << 10) / (num + denom);
  uint32_t y3Term = (2UL * yQ10 * yQ10 * yQ10) / (3UL * 1024UL * 1024UL);
  lnQ10 += (2UL * yQ10) + y3Term;

  uint32_t dtSec = (CUSTARD_TAU_SEC * lnQ10 + 512UL) >> 10;
  if (dtSec == 0UL) {
    dtSec = 1UL;
  }
  if (dtSec > MAX_UNPOWERED_HORIZON_SEC) {
    dtSec = MAX_UNPOWERED_HORIZON_SEC;
  }
  return dtSec;
}

/*
 * Opportunistically promotes ACLK from internal VLO (~9.4 kHz) to the
 * 32.768 kHz LFXT crystal once crystal oscillations have stabilized in the
 * background (zero startup blocking penalty).
 */
inline void tryPromoteAclkToLfxt() {
  if (g_aclkHz == 32768U) {
    return;
  }
  CSCTL0_H = CSKEY_H;
  CSCTL5  &= ~LFXTOFFG;
  SFRIFG1 &= ~OFIFG;
  __delay_cycles(64);
  if (!(CSCTL5 & LFXTOFFG)) {
    CSCTL2   = (CSCTL2 & ~SELA_7) | SELA__LFXTCLK;
    g_aclkHz = 32768U;
  }
  CSCTL0_H = 0;
}

/*
 * True sub-microamp LPM3 sleep using Timer_A2 on ACLK/8.
 * Suspends Energia's SMCLK-sourced Watchdog interval timer during sleep so
 * the 16 MHz DCO and SMCLK shut down completely (~0.7 uA vs ~700 uA).
 * Returns actual elapsed milliseconds (accounting for early P6.2 TMP117 wake).
 */
inline uint32_t sleepLpm3Ms(uint32_t targetMs) {
  tryPromoteAclkToLfxt();

  const uint32_t tickHz = (uint32_t)g_aclkHz / 8UL; // 4096 Hz (LFXT) or 1175 Hz (VLO)
  uint32_t remainingTicks = (targetMs * tickHz) / 1000UL;
  if (remainingTicks == 0UL) {
    remainingTicks = 1UL;
  }

  uint32_t elapsedTicks = 0UL;

  // Hold SMCLK watchdog so SMCLK + 16 MHz DCO turn off in LPM3
  WDTCTL = WDTPW | WDTHOLD;

  while (remainingTicks > 0UL) {
    uint16_t chunk = (remainingTicks > 60000UL) ? 60000U : (uint16_t)remainingTicks;

    g_timerA2Wake = false;
    stay_asleep   = true;

    TA2CTL   = TASSEL__ACLK | ID__8 | TACLR;
    TA2CCR0  = chunk;
    TA2CCTL0 = CCIE;
    TA2CTL  |= MC__UP;

    __bis_SR_register(LPM3_bits | GIE);
    __no_operation();

    uint16_t captured = TA2R;
    TA2CTL   = MC__STOP;
    TA2CCTL0 = 0U;

    if (g_timerA2Wake) {
      elapsedTicks   += chunk;
      remainingTicks -= chunk;
    } else {
      // Woken early by external asynchronous interrupt (TMP117 ALERT on P6.2)
      elapsedTicks += (captured <= chunk) ? captured : chunk;
      break;
    }
  }

  stay_asleep = false;
  enableWatchDogIntervalMode();

  return (elapsedTicks * 1000UL) / tickHz;
}

#endif /* POWER_AND_TIME_H */
