#ifndef LAB4_H
#define LAB4_H

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <semphr.h>
#include <SPI.h>
#include "mcp2515_can.h"
#include "config.h"

extern mcp2515_can CAN;
// xCanMutex guards the CAN controller and its SPI bus; xSerialMutex guards Serial.
extern SemaphoreHandle_t xCanMutex;
extern SemaphoreHandle_t xSerialMutex;
extern TaskHandle_t hControl;
extern TaskHandle_t hMonitor;
extern TaskHandle_t hFailSafe;

// Timer1 tick count.
extern volatile uint32_t cycle;

// Fault reasons; bits are only ever set.
extern volatile uint8_t faultMask;

// A byte stored together with its bitwise complement.
typedef struct
{
  volatile uint8_t v;
  volatile uint8_t inv;
} Checked;

static inline void checkedSet(Checked &c, uint8_t x)
{
  c.v = x;
  c.inv = INV(x);
}

static inline bool checkedOk(const Checked &c)
{
  return INV(c.v) == c.inv;
}

// The value recovered from the complement copy.
static inline uint8_t checkedCopy(const Checked &c)
{
  return INV(c.inv);
}

// Each validated input is stored with its bitwise complement.
extern Checked throttle, brake, onePedal, hazard;
extern volatile uint8_t onePedalSlowing;

// Raw values of the most recent rejected 0x512 frame, for the fault log.
extern volatile uint8_t rejThrottle;
extern volatile uint8_t rejBrake;
extern volatile uint8_t rejOnePedal;
extern volatile bool rejSeen;

// Worst-case execution time of each task step.
extern volatile uint32_t ctrlMaxUs;
extern volatile uint32_t monMaxUs;

#if FAULT_INJECTION
extern volatile uint8_t injectSel;
#endif

// Lamp flasher shared by the control task and the Timer3 interrupt.
typedef struct
{
  bool active;
  uint8_t count;
  bool lamp;
} Flasher;

// Advances one step and returns the lamp level. The first step after inactivity starts
// with the lamp on; the level toggles every halfPeriod steps.
static inline bool flasherStep(Flasher &f, uint8_t halfPeriod)
{
  if (!f.active)
  {
    f.active = true;
    f.count = 0;
    f.lamp = true;
  }
  else if (++f.count >= halfPeriod)
  {
    f.count = 0;
    f.lamp = !f.lamp;
  }
  return f.lamp;
}

static inline void setFault(uint8_t bit)
{
  taskENTER_CRITICAL();
  faultMask |= bit;
  taskEXIT_CRITICAL();
}

static inline uint32_t readCycle()
{
  taskENTER_CRITICAL();
  uint32_t c = cycle;
  taskEXIT_CRITICAL();
  return c;
}

static inline void writeLamp(bool on)
{
  digitalWrite(LAMP_PIN, on ? HIGH : LOW);
}

static inline void recordMax(volatile uint32_t *maxUs, uint32_t startUs)
{
  uint32_t dt = micros() - startUs;
  taskENTER_CRITICAL();
  if (dt > *maxUs)
  {
    *maxUs = dt;
  }
  taskEXIT_CRITICAL();
}

// hw_timers.cpp
void timerTick();
void watchdogExpired();
void startTimer1();
void startTimer3();
void watchdogReset();
void lampCommand(bool on);
void watchdogKick();

// control.cpp
void controlStep();
void controlReset(uint32_t now);

// failsafe.cpp
void failSafeStep();
void failSafeReset();

// monitor.cpp
void monitorStep();
void monitorReset(uint32_t now);

// logger.cpp
void logHeader();
void logHeaderLocked();
void logLine();
void logFaults();
void logReset();
#if FAULT_INJECTION
void pollInjectCommands();
#endif

// test_replay.cpp
#if TEST_MODE
void resetControllerForTest();
void TaskTestTx(void *pvParameters);
#endif

#endif
