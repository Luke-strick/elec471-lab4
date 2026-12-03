#include "lab4.h"

#if TEST_MODE
#include "CAN_data.h"

// Return the controller to its power-on state between test cases.
void resetControllerForTest()
{
  taskENTER_CRITICAL();
  uint32_t now = cycle;
  faultMask = 0;
  controlReset(now);
  failSafeReset();
  monitorReset(now);
  watchdogReset();
  logReset();
  writeLamp(false);
  taskEXIT_CRITICAL();
}

typedef struct
{
  const CAN_Data (*rows)[NUM_COLS(data_Test_case_01)];
  uint8_t nRows;
} TestCase;

#define TEST_CASE(a) {a, NUM_ROWS(a)}
static const TestCase kTests[] = {
    TEST_CASE(data_Test_case_01),
    TEST_CASE(data_Test_case_02),
    TEST_CASE(data_Test_case_03),
    TEST_CASE(data_Test_case_04),
    TEST_CASE(data_Test_case_05),
    TEST_CASE(data_Test_case_06),
    TEST_CASE(data_Test_case_07),
    TEST_CASE(data_Test_case_08),
    TEST_CASE(data_Test_case_09),
    TEST_CASE(data_Test_case_10),
    TEST_CASE(data_Test_case_11),
    TEST_CASE(data_Test_case_12),
};

static void printTestMarker(uint8_t n, const __FlashStringHelper *what)
{
  xSemaphoreTake(xSerialMutex, portMAX_DELAY);
  Serial.print(F("TEST "));
  Serial.print(n);
  Serial.print(' ');
  Serial.println(what);
  xSemaphoreGive(xSerialMutex);
}

static void sendInputs(const byte *buf)
{
  xSemaphoreTake(xCanMutex, portMAX_DELAY);
  CAN.sendMsgBuf(CAN_ID_INPUTS, 0, 0, CAN_MAX_CHAR_IN_MESSAGE, buf, false);
  xSemaphoreGive(xCanMutex);
}

void TaskTestTx(void *pvParameters)
{
  (void)pvParameters;

  for (;;)
  {
    for (uint8_t n = 0; n < NUM_ROWS(kTests); n++)
    {
      const TestCase &tc = kTests[n];
      resetControllerForTest();
      printTestMarker(n + 1, F("START"));
      logHeaderLocked();

      for (uint8_t r = 0; r < tc.nRows; r++)
      {
        byte buf[CAN_MAX_CHAR_IN_MESSAGE] = {0};
        for (uint8_t j = 0; j < NUM_COLS(data_Test_case_01); j++)
        {
          uint8_t v = (uint8_t)(int)tc.rows[r][j].data;
          switch (tc.rows[r][j].msgType)
          {
          case CAN_MsgType::throttle:
            buf[IDX_THROTTLE] = v;
            break;
          case CAN_MsgType::brake_pedal:
            buf[IDX_BRAKE] = v;
            break;
          case CAN_MsgType::one_pedal:
            buf[IDX_ONE_PEDAL] = v;
            break;
          }
        }

        uint32_t holdMs = TEST_HOLD_MS;
        if (r + 1 < tc.nRows)
        {
          holdMs = (uint32_t)((tc.rows[r + 1][0].time - tc.rows[r][0].time) * 1000.0f + 0.5f);
        }
        uint32_t elapsedMs = 0;
        do
        {
          sendInputs(buf);
          vTaskDelay(1);
          elapsedMs += portTICK_PERIOD_MS;
        } while (elapsedMs < holdMs);
      }

      printTestMarker(n + 1, F("END"));
    }
  }
}
#endif
