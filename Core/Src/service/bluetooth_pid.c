#include "bluetooth_pid.h"
#include "balance_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RX_BUFFER_SIZE 256U
#define COMMAND_SIZE 96U

static UART_HandleTypeDef *bluetoothUart;
static uint8_t receivedByte;
static uint8_t rxBuffer[RX_BUFFER_SIZE];
static volatile uint16_t rxHead;
static volatile uint16_t rxTail;
static volatile uint8_t rxError;

static const osThreadAttr_t bluetoothTaskAttributes = {
  .name = "bluetoothPid",
  .stack_size = 2048,
  .priority = osPriorityLow,
};

static void SendText(const char *text)
{
  HAL_UART_Transmit(bluetoothUart, (const uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static void SendGains(const char *name, const BalancePidGains *gains)
{
  char response[96];
  unsigned long kp = (unsigned long)(gains->kp * 1000.0f + 0.5f);
  unsigned long ki = (unsigned long)(gains->ki * 1000.0f + 0.5f);
  unsigned long kd = (unsigned long)(gains->kd * 1000.0f + 0.5f);
  snprintf(response, sizeof(response), "%s %lu.%03lu %lu.%03lu %lu.%03lu\r\n", name,
           kp / 1000UL, kp % 1000UL, ki / 1000UL, ki % 1000UL,
           kd / 1000UL, kd % 1000UL);
  SendText(response);
}

static void ProcessCommand(char *line)
{
  BalancePidLoop loop;
  BalancePidGains gains;
  char *cursor = line;
  char *end;
  float *values[] = {&gains.kp, &gains.ki, &gains.kd};
  unsigned int index;

  if (strcmp(line, "GET") == 0)
  {
    BalanceService_GetPidGains(BALANCE_PID_UPRIGHT, &gains);
    SendGains("UPRIGHT", &gains);
    BalanceService_GetPidGains(BALANCE_PID_SPEED, &gains);
    SendGains("SPEED", &gains);
    return;
  }
  if (strcmp(line, "STOP") == 0)
  {
    BalanceService_StopMotion();
    SendText("OK\r\n");
    return;
  }
  if (strncmp(cursor, "MOVE ", 5U) == 0)
  {
    float speed;
    float turn;
    cursor += 5;
    speed = strtof(cursor, &end);
    if (end == cursor || (*end != ' ' && *end != '\t'))
    {
      SendText("ERR parameters\r\n");
      return;
    }
    cursor = end;
    while (*cursor == ' ' || *cursor == '\t') cursor++;
    turn = strtof(cursor, &end);
    if (end == cursor)
    {
      SendText("ERR parameters\r\n");
      return;
    }
    cursor = end;
    while (*cursor == ' ' || *cursor == '\t') cursor++;
    if (*cursor != '\0' || !BalanceService_SetMotion(speed, turn))
    {
      SendText("ERR motion\r\n");
      return;
    }
    SendText("OK\r\n");
    return;
  }
  if (strncmp(cursor, "UPRIGHT ", 8U) == 0)
  {
    loop = BALANCE_PID_UPRIGHT;
    cursor += 8;
  }
  else if (strncmp(cursor, "SPEED ", 6U) == 0)
  {
    loop = BALANCE_PID_SPEED;
    cursor += 6;
  }
  else
  {
    SendText("ERR command\r\n");
    return;
  }
  for (index = 0U; index < 3U; index++)
  {
    while (*cursor == ' ' || *cursor == '\t') cursor++;
    *values[index] = strtof(cursor, &end);
    if (end == cursor || (*end != '\0' && *end != ' ' && *end != '\t'))
    {
      SendText("ERR parameters\r\n");
      return;
    }
    cursor = end;
  }
  while (*cursor == ' ' || *cursor == '\t') cursor++;
  if (*cursor != '\0' || !BalanceService_SetPidGains(loop, &gains))
  {
    SendText("ERR parameters\r\n");
    return;
  }
  SendText("OK\r\n");
}

static void StartBluetoothTask(void *argument)
{
  char line[COMMAND_SIZE];
  size_t length = 0U;
  uint8_t discard = 0U;
  (void)argument;
  for (;;)
  {
    uint8_t byte = 0U;
    uint8_t available = 0U;
    uint8_t error;
    taskENTER_CRITICAL();
    error = rxError;
    if (error)
    {
      rxTail = rxHead;
      rxError = 0U;
    }
    else if (rxTail != rxHead)
    {
      byte = rxBuffer[rxTail];
      rxTail = (uint16_t)((rxTail + 1U) % RX_BUFFER_SIZE);
      available = 1U;
    }
    taskEXIT_CRITICAL();
    if (error)
    {
      length = 0U;
      discard = 1U;
      SendText("ERR receive\r\n");
    }
    else if (!available) osDelay(1U);
    else if (byte == '\n')
    {
      if (!discard && length > 0U)
      {
        if (line[length - 1U] == '\r') length--;
        line[length] = '\0';
        if (length > 0U) ProcessCommand(line);
      }
      else if (discard) SendText("ERR line\r\n");
      length = 0U;
      discard = 0U;
    }
    else if (!discard)
    {
      if ((byte < 32U && byte != '\r' && byte != '\t') || byte > 126U) discard = 1U;
      else if (length < sizeof(line) - 1U) line[length++] = (char)byte;
      else discard = 1U;
    }
  }
}

osStatus_t BluetoothPid_Start(UART_HandleTypeDef *uart)
{
  if (uart == NULL) return osErrorParameter;
  bluetoothUart = uart;
  if (osThreadNew(StartBluetoothTask, NULL, &bluetoothTaskAttributes) == NULL) return osError;
  return HAL_UART_Receive_IT(bluetoothUart, &receivedByte, 1U) == HAL_OK ? osOK : osError;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart == bluetoothUart)
  {
    uint16_t next = (uint16_t)((rxHead + 1U) % RX_BUFFER_SIZE);
    if (next == rxTail) rxError = 1U;
    else if (!rxError)
    {
      rxBuffer[rxHead] = receivedByte;
      rxHead = next;
    }
    if (HAL_UART_Receive_IT(uart, &receivedByte, 1U) != HAL_OK) rxError = 1U;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart == bluetoothUart)
  {
    rxError = 1U;
    HAL_UART_Receive_IT(uart, &receivedByte, 1U);
  }
}
