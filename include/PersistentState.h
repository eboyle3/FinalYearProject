#ifndef PERSISTENT_STATE_H
#define PERSISTENT_STATE_H

#include <Arduino.h>
#include <stdint.h>
#include "IntermittentConfig.h"

/*
 * ============================================================================
 * POD CONSTRAINT FOR MSP430 FRAM INTERMITTENT COMPUTING
 * ============================================================================
 * CRITICAL: Structures placed in non-volatile FRAM (.infomem) MUST be Plain
 * Old Data (POD) types with NO user-defined C++ constructors. Otherwise, the
 * C++ runtime startup (.init6 __ctors_start) executes constructors on EVERY
 * brownout reboot and overwrites non-volatile FRAM state back to zero!
 */

enum AlertStatus {
  ALERT_NONE           = 0,
  ALERT_DOSE_EXCEEDED  = 1,
  ALERT_ACUTE_CEILING  = 2
};

/*
 * Fixed-point Q8.7 temperature & timestamp ring buffer (POD-safe).
 * Fixes forward-declaration, extra-qualification, latest-index, and software
 * floating-point overhead issues from the initial prototype RingBuffer.
 */
struct RingBufferQ7 {
  uint8_t  writeIdx;                        // Next slot to overwrite [0..TEMP_BUFFER_SIZE-1]
  uint8_t  count;                           // Valid entries stored [0..TEMP_BUFFER_SIZE]
  int16_t  tempQ7[TEMP_BUFFER_SIZE];        // Compensated core temperatures (1/128 C)
  uint32_t timestampSec[TEMP_BUFFER_SIZE];  // Monotonic logical timestamps (seconds)

  void clear() {
    writeIdx = 0;
    count = 0;
    for (uint8_t i = 0; i < TEMP_BUFFER_SIZE; ++i) {
      tempQ7[i] = 0;
      timestampSec[i] = 0;
    }
  }

  bool isBufferFull() const {
    return count >= TEMP_BUFFER_SIZE;
  }

  void insertReading(int16_t readingQ7, uint32_t logicalSec) {
    tempQ7[writeIdx] = readingQ7;
    timestampSec[writeIdx] = logicalSec;
    writeIdx = (uint8_t)((writeIdx + 1U) % TEMP_BUFFER_SIZE);
    if (count < TEMP_BUFFER_SIZE) {
      count++;
    }
  }

  int16_t getLatestReadingQ7() const {
    if (count == 0) {
      return 0;
    }
    uint8_t latestIdx = (uint8_t)((writeIdx + TEMP_BUFFER_SIZE - 1U) % TEMP_BUFFER_SIZE);
    return tempQ7[latestIdx];
  }

  int16_t getAverageTemperatureQ7() const {
    if (count == 0) {
      return 0;
    }
    int32_t sum = 0;
    for (uint8_t i = 0; i < count; ++i) {
      sum += tempQ7[i];
    }
    return (int16_t)(sum / (int32_t)count);
  }
};

/*
 * Application checkpoint-free state slot (64 bytes, 2-byte aligned).
 * Committed atomically via double-buffered shadow paging in Information FRAM.
 */
struct PersistentState {
  uint32_t     seq;                   // Monotonic atomic commit sequence number
  int32_t      thermalDoseQ7Sec;      // Cumulative excess heat dose (1/128 C * s)
  uint32_t     logicalTimeSec;        // Monotonic elapsed time across holdover + blackouts
  uint32_t     lastAlertTimeSec;      // Logical timestamp when alarm last triggered
  uint16_t     exposureDurationSec;   // Cumulative seconds spent >= TEMP_WARN_HIGH_Q7
  int16_t      lastCoreTempQ7;        // Most recent compensated core temp (Q8.7)
  int16_t      peakCoreTempQ7;        // Peak compensated core temp observed (Q8.7)
  RingBufferQ7 history;               // Rolling window of recent readings
  uint8_t      alertState;            // AlertStatus enum value
  uint8_t      chirpsRemaining;       // Remaining atomic buzzer chirps to emit
  uint16_t     bootCount;             // Total MCU resets since initial flash
  uint16_t     brownoutCount;         // Power-loss BOR/SVSH resets survived
  uint16_t     lastRemanenceRefMv;    // V_0 (mV) charged onto CusTARD C_rem
  uint16_t     crc16;                 // CCITT CRC-16 over all preceding fields
};

#define FRAM_STORE_MAGIC  0x5437U     // Schema tag ('T7' = TMP117 Q7 schema v1)

struct PersistentStore {
  uint16_t        magic;
  volatile uint16_t activeIdx;        // Single 16-bit word flipped for atomic commit (0 or 1)
  PersistentState slots[2];           // Shadow-paged state buffers
};

/*
 * Tableless CCITT CRC-16 (poly 0x1021, init 0xFFFF) for FRAM slot verification.
 */
inline uint16_t computeCrc16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8U; ++b) {
      if (crc & 0x8000U) {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

inline uint16_t computeStateCrc(const PersistentState &st) {
  const uint16_t payloadLen = (uint16_t)(sizeof(PersistentState) - sizeof(uint16_t));
  return computeCrc16((const uint8_t *)&st, payloadLen);
}

inline bool isSlotValid(const PersistentState &st) {
  return (st.seq > 0UL) && (computeStateCrc(st) == st.crc16);
}

/*
 * Two-Phase Lock-Free Atomic Commit into Information FRAM:
 * 1. Write complete next state + CRC-16 into inactive shadow slot (1 - activeIdx).
 * 2. Issue compiler memory barrier so FRAM writes complete in program order.
 * 3. Flip 16-bit activeIdx in a single aligned MSP430 bus write (125 ns).
 * Power failure at ANY clock cycle leaves the previously committed slot intact.
 */
inline void atomicCommitState(PersistentStore &store, PersistentState &next) {
  uint16_t currentIdx = (store.activeIdx <= 1U) ? store.activeIdx : 0U;
  uint16_t shadowIdx  = (uint16_t)(1U - currentIdx);

  next.seq   = store.slots[currentIdx].seq + 1UL;
  next.crc16 = computeStateCrc(next);

  store.slots[shadowIdx] = next;
  __asm__ __volatile__("" ::: "memory");
  store.activeIdx = shadowIdx;
  __asm__ __volatile__("" ::: "memory");
}

/*
 * Cold-boot recovery: validates both shadow slots and selects the valid slot
 * with the highest sequence number (self-healing even if power failed right
 * around the activeIdx update). Initializes store cleanly on first flash.
 */
inline void recoverOrInitStore(PersistentStore &store) {
  if (store.magic == FRAM_STORE_MAGIC) {
    bool v0 = isSlotValid(store.slots[0]);
    bool v1 = isSlotValid(store.slots[1]);

    if (v0 && v1) {
      store.activeIdx = (store.slots[1].seq >= store.slots[0].seq) ? 1U : 0U;
      return;
    }
    if (v0) {
      store.activeIdx = 0U;
      return;
    }
    if (v1) {
      store.activeIdx = 1U;
      return;
    }
  }

  // First boot after firmware upload: initialize slot 0 deterministically
  PersistentState initSlot;
  memset(&initSlot, 0, sizeof(PersistentState));
  initSlot.seq                = 1UL;
  initSlot.lastCoreTempQ7     = TEMP_BASE_Q7;
  initSlot.peakCoreTempQ7     = TEMP_BASE_Q7;
  initSlot.history.clear();
  initSlot.alertState         = ALERT_NONE;
  initSlot.crc16              = computeStateCrc(initSlot);

  store.slots[0]  = initSlot;
  store.slots[1]  = initSlot;
  __asm__ __volatile__("" ::: "memory");
  store.activeIdx = 0U;
  store.magic     = FRAM_STORE_MAGIC;
  __asm__ __volatile__("" ::: "memory");
}

#endif /* PERSISTENT_STATE_H */
