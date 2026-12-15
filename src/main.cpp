#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_TMP117.h>

#include "IntermittentConfig.h"
#include "PersistentState.h"
#include "PowerAndTime.h"

/*
 * ============================================================================
 * NON-VOLATILE FRAM PERSISTENT STORE (.infomem, 0x1800 - 0x19FF)
 * ============================================================================
 * Placed in Information FRAM so crt0 (.init4) never zeroes it on power-loss
 * brownout resets. Uses double-buffered shadow paging with CCITT CRC-16 and
 * a single-word 16-bit activeIdx flip for lock-free atomic task commits.
 */
__attribute__((section(".infomem"), aligned(2)))
PersistentStore g_framStore;

/*
 * ============================================================================
 * VOLATILE RUNTIME STATE (SRAM - reconstructed cleanly on every reboot)
 * ============================================================================
 */
TMP117 sensor;

volatile uint16_t g_aclkHz         = 9400U;  // VLO (~9.4 kHz) until LFXT settles
volatile bool     g_timerA2Wake    = false;
volatile bool     g_alertPinFired  = false;

static bool       g_sensorReady    = false;
static bool       g_serialReady    = false;
static uint32_t   g_pendingDtSec   = SAMPLE_INTERVAL_SEC;

/*
 * ============================================================================
 * ENERGIA COLD-BOOT OVERRIDE: NON-BLOCKING LFXT STARTUP
 * ============================================================================
 * Overrides Energia's weak enableXtal() in wiring.c, which otherwise executes
 * up to 4 x 500 ms active-CPU busy-waits at 16 MHz (~1.8 - 7.2 mJ) on EVERY
 * power-loss reboot before setup() runs. Instead, we start LFXT oscillation
 * asynchronously and use internal VLOCLK (~9.4 kHz) immediately until LFXT
 * clears its fault flag in the background.
 */
extern "C" void enableXtal(void) {
  PJOUT   = 0x00;
  PJDIR   = 0xFF;
  PJSEL0 |= (BIT4 | BIT5);
  PJSEL1 &= ~(BIT4 | BIT5);

  CSCTL0_H = CSKEY_H;
  CSCTL4  &= ~LFXTOFF;
  CSCTL5  &= ~LFXTOFFG;
  SFRIFG1 &= ~OFIFG;

  if (CSCTL5 & LFXTOFFG) {
    // Cold crystal still starting: run ACLK on ultra-low-power VLO immediately
    CSCTL2   = (CSCTL2 & ~SELA_7) | SELA__VLOCLK;
    g_aclkHz = 9400U;
  } else {
    CSCTL2   = (CSCTL2 & ~SELA_7) | SELA__LFXTCLK;
    g_aclkHz = 32768U;
  }
  CSCTL0_H = 0;
}

/*
 * Timer_A2 CCR0 ISR for sub-microamp LPM3 sleep wakeups.
 */
__attribute__((interrupt(TIMER2_A0_VECTOR)))
void timer2A0Isr(void) {
  g_timerA2Wake = true;
  __bic_SR_register_on_exit(LPM4_bits);
}

/*
 * TMP117 open-drain ALERT pin ISR (P6.2, active-low).
 * Calls Energia's wakeup() macro so Port_6 ISR clears LPM bits on exit.
 */
void onTmp117AlertPin(void) {
  g_alertPinFired = true;
  wakeup();
}

/*
 * ============================================================================
 * HELPER FUNCTIONS & ATOMIC INTERMITTENT TASKS
 * ============================================================================
 */

/*
 * Integrates excess thermal strain or recovery cooling over elapsed dtSec
 * into state `st` using pure Q8.7 integer arithmetic (1 LSB = 1/128 C).
 */
static void integrateThermalDose(PersistentState &st,
                                 int16_t          effectiveCoreQ7,
                                 uint32_t         dtSec) {
  if (dtSec == 0UL) {
    dtSec = 1UL;
  }

  // Long unpowered blackout (> 30 min): assume worker exited hot environment
  if (dtSec >= MAX_UNPOWERED_HORIZON_SEC) {
    st.thermalDoseQ7Sec    = 0L;
    st.exposureDurationSec = 0U;
    st.alertState          = ALERT_NONE;
    st.chirpsRemaining     = 0U;
    return;
  }

  if (effectiveCoreQ7 >= TEMP_WARN_HIGH_Q7) {
    // Accumulate excess degree-seconds above baseline (37.50 C field / 25.0 C bench)
    int32_t excessQ7 = (int32_t)(effectiveCoreQ7 - TEMP_BASE_Q7);
    int32_t addedDose = excessQ7 * (int32_t)dtSec;

    // Clamp upper accumulation to 4x limit to prevent windup while sustaining alarm
    const int32_t maxClamp = THERMAL_DOSE_LIMIT_Q7_SEC * 4L;
    if (st.thermalDoseQ7Sec + addedDose > maxClamp) {
      st.thermalDoseQ7Sec = maxClamp;
    } else {
      st.thermalDoseQ7Sec += addedDose;
    }

    uint32_t newDur = (uint32_t)st.exposureDurationSec + dtSec;
    st.exposureDurationSec = (newDur > 65535UL) ? 65535U : (uint16_t)newDur;

  } else if (effectiveCoreQ7 < TEMP_COOL_HYST_Q7) {
    // Below hysteresis band: apply gradual physiological rest-recovery decay
    int32_t cooled = (int32_t)COOLING_DECAY_Q7_PER_SEC * (int32_t)dtSec;
    if (cooled >= st.thermalDoseQ7Sec) {
      st.thermalDoseQ7Sec    = 0L;
      st.exposureDurationSec = 0U;
      st.alertState          = ALERT_NONE;
    } else {
      st.thermalDoseQ7Sec -= cooled;
      if (st.thermalDoseQ7Sec < (THERMAL_DOSE_LIMIT_Q7_SEC / 2L)) {
        st.alertState = ALERT_NONE;
      }
    }
  }
  // Between [TEMP_COOL_HYST_Q7, TEMP_WARN_HIGH_Q7): hysteresis deadband holds dose
}

/*
 * Configures SparkFun TMP117 on eUSCI_B1 (P5.0 SDA / P5.1 SCL) at 400 kHz I2C
 * in Shutdown Mode (0.15 uA idle) with hardware alert thresholds programmed.
 * Never blocks in while(1) so transient brownouts cannot cause boot livelock.
 */
static bool ensureTmp117Configured(void) {
  if (g_sensorReady) {
    return true;
  }

  Wire.setModule(TMP_I2C_MODULE);
  Wire.begin();
  Wire.setClock(400000UL);

  if (!sensor.begin(0x48, Wire)) {
    return false;
  }

  // Program hardware high/low limits directly in raw Q8.7 sensor units
  const int16_t rawHighLimitQ7 = (int16_t)(TEMP_WARN_HIGH_Q7 - EAR_TO_CORE_OFFSET_Q7);
  const int16_t rawLowLimitQ7  = (int16_t)(TEMP_COOL_HYST_Q7 - EAR_TO_CORE_OFFSET_Q7);
  sensor.writeRegister(TMP117_T_HIGH_LIMIT, (uint16_t)rawHighLimitQ7);
  sensor.writeRegister(TMP117_T_LOW_LIMIT,  (uint16_t)rawLowLimitQ7);

  // Alert mode (0), no averaging (0 -> fastest 15.5 ms 1-shot conversion = 2.1 uC),
  // and Shutdown Mode (0.15 uA static draw between one-shot triggers).
  sensor.setAlertFunctionMode(0);
  sensor.setConversionAverageMode(0);
  sensor.setShutdownMode();

  // Clear any latched alert status in TMP117 before arming P6.2 interrupt
  sensor.getHighLowAlert();

  pinMode(TMP_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TMP_INT_PIN), onTmp117AlertPin, FALLING);

  g_sensorReady = true;
  return true;
}

static void clearTmp117AlertLatch(void) {
  if (g_sensorReady) {
    sensor.getHighLowAlert();
  }
}

/*
 * TASK 1 (Cold-Boot Recovery):
 * Classifies reset vector, samples CusTARD RC capacitor BEFORE recharging any
 * rails, recovers the highest-sequence valid FRAM shadow slot, and reconstructs
 * missed blackout time & thermal dose.
 */
static void taskBootAndRecover(void) {
  // Disable FRAM Memory Protection Unit write-lock so .infomem is writable
  MPUCTL0 = MPUPW;

  uint16_t rawRstIv = 0U;
  BootCause bootCause = classifyBootCause(rawRstIv);

  configureLowPowerPins();

  // Sample supercap and residual CusTARD RC voltage IMMEDIATELY before top-up
  uint16_t bootVcapMv = readSupercapMv();
  uint16_t bootVremMv = sampleRemanenceCapMv(bootVcapMv);

  recoverOrInitStore(g_framStore);
  PersistentState next = g_framStore.slots[g_framStore.activeIdx];

  next.bootCount++;

  uint32_t outageSec = 0UL;
  if (bootCause == BOOT_POWER_LOSS_BOR && next.bootCount > 1U) {
    next.brownoutCount++;
    outageSec = estimateBlackoutSeconds(bootVremMv, next.lastRemanenceRefMv);
    next.logicalTimeSec += outageSec;

    // Reconstruct thermal strain across blackout using pre-outage core temp
    integrateThermalDose(next, next.lastCoreTempQ7, outageSec);
  }

  // Consume remanence reference so a rapid double-brownout never double-counts
  next.lastRemanenceRefMv = 0U;
  atomicCommitState(g_framStore, next);

  // Immediately schedule a fresh temperature measurement on first loop pass
  g_pendingDtSec = 1UL;

#if ENABLE_ENERGY_GATED_UART
  if (bootVcapMv >= VCAP_MIN_UART_MV) {
    Serial.begin(115200);
    g_serialReady = true;
    Serial.print("[BOOT #");
    Serial.print(next.bootCount);
    Serial.print(" | BORs=");
    Serial.print(next.brownoutCount);
    Serial.print(" | rstIV=0x");
    Serial.print(rawRstIv, HEX);
    Serial.print(" | Vcap=");
    Serial.print(bootVcapMv);
    Serial.print("mV | Vrem=");
    Serial.print(bootVremMv);
    Serial.print("mV | dt_off=");
    Serial.print(outageSec);
    Serial.print("s | Dose=");
    Serial.print(next.thermalDoseQ7Sec / Q7_SCALE);
    Serial.println(" C*s]");
    while (UCA0STATW & UCBUSY) {}
  }
#endif
}

/*
 * TASK 2 (Atomic Sense & Thermal-Dose Evaluation):
 * Triggers a 15.5 ms TMP117 one-shot conversion while sleeping the MCU in LPM3,
 * reads raw Q8.7 temperature, applies in-ear offset & ring-buffer smoothing,
 * evaluates ISO 9886 / ACGIH dose & acute limits, and commits atomically.
 */
static bool taskSenseAndEvaluate(uint32_t dtSec) {
  if (!ensureTmp117Configured()) {
    return false;
  }

  // Trigger single 15.5 ms conversion; TMP117 auto-returns to 0.15 uA shutdown
  sensor.setOneShotMode();

  // Sleep MCU in sub-uA LPM3 while TMP117 converts (no active polling waste!)
  sleepLpm3Ms(18UL);

  int16_t rawEarQ7  = (int16_t)sensor.readRegister(TMP117_TEMP_RESULT);
  int16_t coreNowQ7 = (int16_t)(rawEarQ7 + EAR_TO_CORE_OFFSET_Q7);

  if (g_alertPinFired) {
    g_alertPinFired = false;
    clearTmp117AlertLatch();
  }

  // Read committed FRAM state (read-only input -> zero WAR hazards)
  PersistentState next = g_framStore.slots[g_framStore.activeIdx];

  next.logicalTimeSec += dtSec;
  next.lastCoreTempQ7  = coreNowQ7;
  if (coreNowQ7 > next.peakCoreTempQ7) {
    next.peakCoreTempQ7 = coreNowQ7;
  }

  next.history.insertReading(coreNowQ7, next.logicalTimeSec);
  int16_t avgCoreQ7 = next.history.getAverageTemperatureQ7();

  // Integrate thermal dose using ring-buffer average to reject brief ear drafts
  integrateThermalDose(next, avgCoreQ7, dtSec);

  // Check alarm conditions (Acute 39.0 C ceiling OR Cumulative 450 C*s dose)
  bool cooldownElapsed = (next.lastAlertTimeSec == 0UL) ||
                         ((next.logicalTimeSec - next.lastAlertTimeSec) >= ALERT_REARM_COOLDOWN_SEC);

  if (coreNowQ7 >= TEMP_ACUTE_CRIT_Q7) {
    if (next.alertState != ALERT_ACUTE_CEILING || (cooldownElapsed && next.chirpsRemaining == 0U)) {
      next.alertState       = ALERT_ACUTE_CEILING;
      next.chirpsRemaining  = ALERT_CHIRPS_CRITICAL;
      next.lastAlertTimeSec = next.logicalTimeSec;
    }
  } else if (next.thermalDoseQ7Sec >= THERMAL_DOSE_LIMIT_Q7_SEC) {
    if (next.alertState == ALERT_NONE || (cooldownElapsed && next.chirpsRemaining == 0U)) {
      next.alertState       = ALERT_DOSE_EXCEEDED;
      next.chirpsRemaining  = ALERT_CHIRPS_DOSE;
      next.lastAlertTimeSec = next.logicalTimeSec;
    }
  }

  // Two-phase lock-free atomic commit to Information FRAM
  atomicCommitState(g_framStore, next);
  return true;
}

/*
 * TASK 3 (Energy-Gated Atomic Piezo Chirp Quantum):
 * Emits at most ONE bounded 80 ms resonant (2.7 kHz) chirp per energy check
 * and commits the decremented chirp counter to FRAM immediately. Prevents
 * actuator livelock if the supercapacitor sags under piezo load.
 */
static void taskExecutePendingChirps(void) {
  while (g_framStore.slots[g_framStore.activeIdx].chirpsRemaining > 0U) {
    uint16_t vcapMv = readSupercapMv();
    if (vcapMv < VCAP_MIN_BUZZ_MV) {
      // Insufficient energy cushion for actuation: defer remaining chirps!
      break;
    }

    // Drive resonant 2.7 kHz square wave via Timer_A0 ISR while CPU rests in LPM0
    tone(BUZZER_PIN, BUZZER_RESONANT_HZ, BUZZER_CHIRP_MS);
    delay(BUZZER_CHIRP_MS + 5U);
    noTone(BUZZER_PIN);
    digitalWrite(BUZZER_PIN, LOW);

    // Atomically commit completion of this single chirp quantum to FRAM
    PersistentState next = g_framStore.slots[g_framStore.activeIdx];
    if (next.chirpsRemaining > 0U) {
      next.chirpsRemaining--;
    }
    atomicCommitState(g_framStore, next);

    if (next.chirpsRemaining > 0U) {
      // Low-power LPM3 inter-chirp gap lets supercapacitor recover ESR drop
      sleepLpm3Ms(BUZZER_INTER_CHIRP_MS);
    }
  }
}

/*
 * Optional diagnostic telemetry task: only runs when supercapacitor energy is
 * abundant (V_cap >= 2.85 V) so UART never compromises batteryless survival.
 */
static void taskLogTelemetryIfAbundant(uint16_t vcapMv) {
#if ENABLE_ENERGY_GATED_UART
  if (vcapMv < VCAP_MIN_UART_MV) {
    return;
  }
  if (!g_serialReady) {
    Serial.begin(115200);
    g_serialReady = true;
  }

  const PersistentState &st = g_framStore.slots[g_framStore.activeIdx];
  int32_t centiC    = ((int32_t)st.lastCoreTempQ7 * 100L) / Q7_SCALE;
  int32_t avgCentiC = ((int32_t)st.history.getAverageTemperatureQ7() * 100L) / Q7_SCALE;
  int32_t doseInt   = st.thermalDoseQ7Sec / Q7_SCALE;

  Serial.print("t=");
  Serial.print(st.logicalTimeSec);
  Serial.print("s | Tcore=");
  Serial.print(centiC / 100L);
  Serial.print(".");
  int32_t frac = centiC % 100L;
  if (frac < 0) frac = -frac;
  if (frac < 10) Serial.print("0");
  Serial.print(frac);
  Serial.print("C (avg ");
  Serial.print(avgCentiC / 100L);
  Serial.print(".");
  int32_t avgFrac = avgCentiC % 100L;
  if (avgFrac < 0) avgFrac = -avgFrac;
  if (avgFrac < 10) Serial.print("0");
  Serial.print(avgFrac);
  Serial.print("C) | Dose=");
  Serial.print(doseInt);
  Serial.print("/");
  Serial.print(THERMAL_DOSE_LIMIT_Q7_SEC / Q7_SCALE);
  Serial.print(" C*s | Vcap=");
  Serial.print(vcapMv);
  Serial.print("mV | Alert=");
  Serial.print(st.alertState);
  Serial.print(" (chirps=");
  Serial.print(st.chirpsRemaining);
  Serial.println(")");

  // Wait for eUSCI_A0 UART shift register to finish before entering LPM3
  while (UCA0STATW & UCBUSY) {}
#else
  (void)vcapMv;
#endif
}

/*
 * ============================================================================
 * ARDUINO / ENERGIA ENTRY POINTS
 * ============================================================================
 */
void setup() {
  taskBootAndRecover();
}

void loop() {
  // 1. Federated Energy Check via zero-leakage internal ADC12BATMAP
  uint16_t vcapMv = readSupercapMv();

  if (vcapMv >= VCAP_MIN_SENSE_MV) {
    // 2. Atomic Sense + Physiological Thermal-Dose Evaluation Task
    if (taskSenseAndEvaluate(g_pendingDtSec)) {
      g_pendingDtSec = 0UL;
    }

    // 3. Energy-Gated Atomic Buzzer Actuation Task (if alarm chirps pending)
    if (g_framStore.slots[g_framStore.activeIdx].chirpsRemaining > 0U) {
      taskExecutePendingChirps();
      vcapMv = readSupercapMv();
    }

    // 4. Top-up external CusTARD RC remanence timekeeper capacitor if healthy
    if (vcapMv >= VCAP_MIN_REM_CHARGE_MV) {
      uint16_t newV0 = chargeRemanenceCap(vcapMv);
      if (newV0 > 0U) {
        PersistentState next = g_framStore.slots[g_framStore.activeIdx];
        next.lastRemanenceRefMv = newV0;
        atomicCommitState(g_framStore, next);
      }
    }

    // 5. Optional diagnostic UART output ONLY when supercapacitor is abundant
    taskLogTelemetryIfAbundant(vcapMv);
  }

  // 6. Sub-microamp LPM3 harvest-sleep until next sample or TMP117 ALERT wake
  uint32_t sleptMs = sleepLpm3Ms((uint32_t)SAMPLE_INTERVAL_SEC * 1000UL);
  uint32_t sleptSec = (sleptMs + 500UL) / 1000UL;
  if (sleptSec == 0UL) {
    sleptSec = 1UL;
  }
  g_pendingDtSec += sleptSec;
}
