/*
 * ELEC 471 Lab 4: brake-light controller.
 *
 * A Timer1 compare interrupt releases the control task every CONTROL_PERIOD_MS.
 * After each cycle the control task releases the fail-safe task and then the monitor
 * task; the fail-safe task also wakes by itself every FAILSAFE_POLL_TICKS, so it runs
 * when Control or Timer1 has stopped. The fail-safe task sends the failure text.
 * Timer3 is an independent watchdog countdown that the control task restarts on every
 * completed cycle; if it expires, its interrupt flags F_WATCHDOG and drives the lamp
 * itself.
 *
 * config.h        build switches and constants
 * lab4.h          shared state, prototypes and small inline helpers
 * hw_timers.cpp   Timer1 tick and Timer3 watchdog
 * control.cpp     CAN receive, input validation and lamp command
 * failsafe.cpp    failure text on the CAN bus
 * monitor.cpp     independent lamp check from the complement copies
 * logger.cpp      serial log rows and fault injection commands
 * test_replay.cpp loopback replay of CAN_data.h (TEST_MODE)
 */

#include "lab4.h"

mcp2515_can CAN(SPI_CS_PIN);

SemaphoreHandle_t xCanMutex;
SemaphoreHandle_t xSerialMutex;
TaskHandle_t hControl;
TaskHandle_t hMonitor;
TaskHandle_t hFailSafe;

volatile uint8_t faultMask;

static const uint16_t kAcceptIds[ACCEPT_ID_COUNT] = {CAN_ID_INPUTS, CAN_ID_HAZARD_ITEM, CAN_ID_HAZARD_DBC};

void TaskControl(void *pvParameters)
{
  (void)pvParameters;

  startTimer1();
  startTimer3();

  for (;;)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    controlStep();
    xTaskNotifyGive(hFailSafe);
    xTaskNotifyGive(hMonitor);
  }
}

void TaskFailSafe(void *pvParameters)
{
  (void)pvParameters;

  for (;;)
  {
    ulTaskNotifyTake(pdTRUE, FAILSAFE_POLL_TICKS);
    failSafeStep();
  }
}

void TaskMonitor(void *pvParameters)
{
  (void)pvParameters;

  for (;;)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    monitorStep();
  }
}

void TaskLogger(void *pvParameters)
{
  (void)pvParameters;

#if !TEST_MODE // TaskTestTx prints the header at the start of each test
  logHeaderLocked();
#endif

  for (;;)
  {
    vTaskDelay(LOG_PERIOD_MS / portTICK_PERIOD_MS);
    logFaults();
    logLine();
#if FAULT_INJECTION
    pollInjectCommands();
#endif
  }
}

void setup()
{
  pinMode(LAMP_PIN, OUTPUT);
  writeLamp(false);

  Serial.begin(9600);

  if (CAN.begin(CAN_500KBPS) != CAN_OK)
  {
    Serial.println(F("CAN-BUS initialization error!"));
    while (1)
      ;
  }

  // Hardware acceptance: exact match on the ids in kAcceptIds.
  byte err = 0;
  for (uint8_t i = 0; i < CAN_MASK_SLOTS; i++)
  {
    err |= CAN.init_Mask(i, 0, CAN_STD_ID_MASK);
  }
  for (uint8_t i = 0; i < CAN_FILTER_SLOTS; i++)
  {
    err |= CAN.init_Filt(i, 0, kAcceptIds[i % ACCEPT_ID_COUNT]);
  }
#if TEST_MODE
  err |= CAN.setMode(MODE_LOOPBACK);
#else
  err |= CAN.setMode(MODE_NORMAL);
#endif
  if (err != 0)
  {
    Serial.println(F("CAN-BUS filter/mode error!"));
    while (1)
      ;
  }
  Serial.println(F("CAN init ok!"));

  xCanMutex = xSemaphoreCreateMutex();
  xSerialMutex = xSemaphoreCreateMutex();

  // Priorities: FailSafe above Control above Monitor above Logger. The Logger can busy-wait
  // in Serial.print and must never delay the Monitor.
  xTaskCreate(TaskControl, "Control", 256, NULL, 2, &hControl);
  xTaskCreate(TaskMonitor, "Monitor", 160, NULL, 1, &hMonitor);
  xTaskCreate(TaskLogger, "Logger", 192, NULL, 0, NULL);
  xTaskCreate(TaskFailSafe, "FailSafe", 160, NULL, 3, &hFailSafe);
#if TEST_MODE
  xTaskCreate(TaskTestTx, "TestTx", 256, NULL, 0, NULL);
#endif
}

void loop() {}
