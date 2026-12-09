#include "communication.h"
#include "app_config.h"
#include "communication_config.h"
#include "car_telemetry.h"
#include "firmware_version.h"
#include "main.h"
#include "motor_control.h"
#include "fault_manager.h"
#include "power_monitor.h"
#include "vehicle_control.h"
#include "bsp_buzzer.h"
#include "bsp_input.h"
#include "nrf24l01.h"
#include <string.h>
#include <stdlib.h>

static uint8_t s_uart_rx_byte;
static volatile uint8_t s_rx_head;
static volatile uint8_t s_rx_tail;
static uint8_t s_rx_buffer[COMM_UART_RX_BUFFER_SIZE];
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;
static volatile uint16_t s_tx_chunk;
static volatile uint8_t s_tx_busy;
static uint8_t s_tx_buffer[COMM_UART_TX_BUFFER_SIZE];
static char s_command[COMM_COMMAND_BUFFER_SIZE];
static uint8_t s_command_length;
static uint8_t s_radio_ready;
static uint8_t s_radio_seen;
static uint32_t s_radio_tick;

uint8_t Communication_GetRadioAge(uint32_t *age_ms)
{
    *age_ms = HAL_GetTick() - s_radio_tick;
    return s_radio_seen;
}

typedef enum
{
    COMM_SOURCE_UART = 0,
    COMM_SOURCE_NRF
} CommSource_t;

static void Comm_TxKick(void)
{
    uint16_t length;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((s_tx_busy != 0U) || (s_tx_tail == s_tx_head))
    {
        if (primask == 0U) __enable_irq();
        return;
    }
    length = (s_tx_head > s_tx_tail) ? (uint16_t)(s_tx_head - s_tx_tail) :
                                      (uint16_t)(COMM_UART_TX_BUFFER_SIZE - s_tx_tail);
    s_tx_chunk = length;
    s_tx_busy = 1U;
    if (primask == 0U) __enable_irq();
    if (HAL_UART_Transmit_IT(&huart1, &s_tx_buffer[s_tx_tail], length) != HAL_OK) s_tx_busy = 0U;
}

void Communication_SendText(const char *text)
{
#if APP_FEATURE_UART_CLI
    while (*text != '\0')
    {
        uint16_t next;
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        next = (uint16_t)((s_tx_head + 1U) % COMM_UART_TX_BUFFER_SIZE);
        if (next == s_tx_tail)
        {
            if (primask == 0U) __enable_irq();
            break;
        }
        s_tx_buffer[s_tx_head] = (uint8_t)*text++;
        s_tx_head = next;
        if (primask == 0U) __enable_irq();
    }
    Comm_TxKick();
#else
    (void)text;
#endif
}

static void Comm_SendInt(int32_t value)
{
    char text[14];
    uint8_t index = (uint8_t)(sizeof(text) - 1U);
    uint32_t magnitude;
    text[index] = '\0';
    if (value < 0) magnitude = (uint32_t)(-(value + 1)) + 1U;
    else magnitude = (uint32_t)value;
    do
    {
        text[--index] = (char)('0' + (magnitude % 10U));
        magnitude /= 10U;
    } while (magnitude != 0U);
    if (value < 0) text[--index] = '-';
    Communication_SendText(&text[index]);
}

static MotorId_t Comm_MotorId(const char *command)
{
    return (command[1] == '2') ? MOTOR_2 : MOTOR_1;
}

static void Comm_SendMotorStatus(MotorId_t id)
{
    MotorStatus_t status;
    MotorControl_GetStatus(id, &status);
    Communication_SendText((id == MOTOR_1) ? "M1 " : "M2 ");
    Communication_SendText((status.state == MOTOR_STATE_FAULT) ? "FAULT " :
                           (status.run_requested != 0U) ? "RUN " : "STOP ");
    Communication_SendText("DUTY="); Comm_SendInt(status.duty_permille);
    Communication_SendText(" DIR="); Comm_SendInt(status.direction);
    Communication_SendText(" OUT="); Comm_SendInt(status.output_permille);
    Communication_SendText(" ENC="); Comm_SendInt(status.encoder_count);
    Communication_SendText(" RPM="); Comm_SendInt(status.speed_rpm);
    Communication_SendText("\r\n");
}

static void Comm_SendVehicleStatus(void)
{
    VehicleStatus_t status;
    VehicleControl_GetStatus(&status);
    Communication_SendText("CAR MODE=");
    Communication_SendText((status.mode == VEHICLE_MODE_REMOTE) ? "REMOTE" : "LOCAL");
    Communication_SendText(" LINK=");
    Communication_SendText(status.link_lost ? "LOST" :
                           VehicleControl_IsRemoteLinkOk() ? "OK" : "--");
    Communication_SendText(" AGE="); Comm_SendInt(status.link_age_ms);
    Communication_SendText(" THR="); Comm_SendInt(status.throttle);
    Communication_SendText(" STR="); Comm_SendInt(status.steering);
    Communication_SendText(" LEFT="); Comm_SendInt(status.left_output);
    Communication_SendText(" RIGHT="); Comm_SendInt(status.right_output);
    Communication_SendText(" LIMIT="); Comm_SendInt(status.speed_limit);
    Communication_SendText(" ESTOP="); Comm_SendInt(status.estop_latched);
    Communication_SendText("\r\n");
}

static void Comm_Uppercase(char *text)
{
    while (*text != '\0')
    {
        if ((*text >= 'a') && (*text <= 'z')) *text = (char)(*text - ('a' - 'A'));
        ++text;
    }
}

static uint8_t Comm_ParsePair(const char *text, int32_t *first, int32_t *second)
{
    char *end;
    long value;
    value = strtol(text, &end, 10);
    if (end == text) return 0U;
    *first = value;
    while (*end == ' ') ++end;
    text = end;
    value = strtol(text, &end, 10);
    if (end == text) return 0U;
    while (*end == ' ') ++end;
    if (*end != '\0') return 0U;
    *second = value;
    return 1U;
}

static void Comm_Process(char *command, CommSource_t source)
{
    MotorId_t id;
    Comm_Uppercase(command);
    if ((strcmp(command, "HELP") == 0) || (strcmp(command, "?") == 0))
    {
        Communication_SendText("HELP STATUS? CAR? DRIVE throttle steering LIMIT n MODE LOCAL STOP ESTOP [CLEAR] M1|M2 RUN|STOP|REV|DIR F|R|DUTY n FAULT? FAULT CLEAR PWR? BEEP BEEP? NRF? VER?\r\n");
    }
    else if (strcmp(command, "STATUS?") == 0)
    {
        Comm_SendMotorStatus(MOTOR_1);
        Comm_SendMotorStatus(MOTOR_2);
    }
    else if (strcmp(command, "STOP") == 0)
    {
        VehicleControl_Stop();
        Communication_SendText("OK STOP\r\n");
    }
    else if (strncmp(command, "DRIVE ", 6U) == 0)
    {
        int32_t throttle;
        int32_t steering;
        if ((Comm_ParsePair(&command[6], &throttle, &steering) == 0U) ||
            (throttle < -1000) || (throttle > 1000) ||
            (steering < -1000) || (steering > 1000))
        {
            if (source == COMM_SOURCE_UART) Communication_SendText("ERR DRIVE RANGE -1000..1000\r\n");
            return;
        }
        if (source == COMM_SOURCE_NRF) { s_radio_tick = HAL_GetTick(); s_radio_seen = 1U; }
        if (VehicleControl_SetRemoteCommand((int16_t)throttle, (int16_t)steering) == 0U)
        {
            if (source == COMM_SOURCE_UART) Communication_SendText(VehicleControl_IsEmergencyStopped() ?
                "ERR ESTOP\r\n" : (VehicleControl_InDirectionSetup() ? "ERR WHEEL SETUP\r\n" : "ERR CENTER FIRST\r\n"));
            return;
        }
        if (source == COMM_SOURCE_UART) Communication_SendText("OK DRIVE\r\n");
    }
    else if (strcmp(command, "CAR STOP") == 0)
    {
        VehicleControl_Stop();
        if (source == COMM_SOURCE_UART) Communication_SendText("OK CAR STOP\r\n");
    }
    else if (strcmp(command, "CAR?") == 0)
    {
        Comm_SendVehicleStatus();
    }
    else if (strncmp(command, "LIMIT ", 6U) == 0)
    {
        long value = strtol(&command[6], 0, 10);
        if ((value < 0) || (value > (long)APP_MOTOR_MAX_DUTY_PERMILLE))
        {
            Communication_SendText("ERR LIMIT RANGE\r\n");
            return;
        }
        VehicleControl_SetSpeedLimit((uint16_t)value);
        Communication_SendText("OK LIMIT\r\n");
    }
    else if (strcmp(command, "MODE LOCAL") == 0)
    {
        VehicleControl_EnterLocal();
        Communication_SendText("OK LOCAL\r\n");
    }
    else if (strcmp(command, "ESTOP") == 0)
    {
        VehicleControl_EmergencyStop();
        Communication_SendText("OK ESTOP\r\n");
    }
    else if (strcmp(command, "ESTOP CLEAR") == 0)
    {
        VehicleControl_ClearEmergencyStop();
        Communication_SendText("OK ESTOP CLEAR\r\n");
    }
    else if (strcmp(command, "KEYS?") == 0)
    {
        Communication_SendText("KEYS HELD="); Comm_SendInt(BspInput_GetHeld());
        Communication_SendText("\r\n");
    }
    else if ((command[0] == 'M') && ((command[1] == '1') || (command[1] == '2')) && (command[2] == ' '))
    {
        if (VehicleControl_InDirectionSetup() && strcmp(&command[3], "STOP") != 0)
        {
            Communication_SendText("ERR WHEEL SETUP\r\n");
            return;
        }
        if ((VehicleControl_IsEmergencyStopped() != 0U) && (strcmp(&command[3], "STOP") != 0))
        {
            Communication_SendText("ERR ESTOP\r\n");
            return;
        }
        VehicleControl_EnterLocal();
        id = Comm_MotorId(command);
        if (strcmp(&command[3], "RUN") == 0) MotorControl_Run(id);
        else if (strcmp(&command[3], "STOP") == 0) MotorControl_Stop(id);
        else if (strcmp(&command[3], "REV") == 0) MotorControl_Reverse(id);
        else if (strcmp(&command[3], "DIR F") == 0)
        {
            MotorStatus_t status;
            MotorControl_GetStatus(id, &status);
            if (status.direction < 0) MotorControl_Reverse(id);
        }
        else if (strcmp(&command[3], "DIR R") == 0)
        {
            MotorStatus_t status;
            MotorControl_GetStatus(id, &status);
            if (status.direction > 0) MotorControl_Reverse(id);
        }
        else if (strncmp(&command[3], "DUTY ", 5U) == 0)
        {
            long value = strtol(&command[8], 0, 10);
            if ((value < 0) || (value > 1000)) { Communication_SendText("ERR RANGE\r\n"); return; }
            MotorControl_SetDuty(id, (uint16_t)value);
        }
        else { Communication_SendText("ERR CMD\r\n"); return; }
        Communication_SendText("OK\r\n");
    }
    else if (strcmp(command, "FAULT?") == 0)
    {
        Communication_SendText("FAULT ACTIVE="); Comm_SendInt(FaultManager_GetActive());
        Communication_SendText(" LATCHED="); Comm_SendInt(FaultManager_GetLatched());
        Communication_SendText("\r\n");
    }
    else if (strcmp(command, "FAULT CLEAR") == 0)
    {
        uint8_t before = FaultManager_GetLatched();
        uint8_t cleared = FaultManager_Clear();
        if (cleared && before) VehicleControl_EnterLocal();
        Communication_SendText(cleared ? "OK\r\n" : "ERR ACTIVE\r\n");
    }
    else if (strcmp(command, "PWR?") == 0)
    {
        PowerStatus_t power;
        uint8_t i;
        PowerMonitor_GetStatus(&power);
        if (power.ready == 0U) { Communication_SendText("PWR OFFLINE\r\n"); return; }
        for (i = 0U; i < 3U; ++i)
        {
            Communication_SendText((i == 0U) ? "5V" : (i == 1U) ? "VHV" : "VMT");
            Communication_SendText(" V_MV="); Comm_SendInt(power.bus_mv[i]);
            Communication_SendText(" I_MA="); Comm_SendInt(power.current_ma[i]);
            Communication_SendText("\r\n");
        }
    }
    else if (strcmp(command, "BEEP?") == 0)
    {
        Communication_SendText("BEEP MS="); Comm_SendInt(BspBuzzer_RemainingMs());
        Communication_SendText(" PIN="); Comm_SendInt(HAL_GPIO_ReadPin(BUZZER_GPIO_Port, BUZZER_Pin));
        Communication_SendText("\r\n");
    }
    else if (strcmp(command, "BEEP") == 0)
    {
        Communication_SendText(BspBuzzer_Beep(100U) ? "OK\r\n" : "BUSY\r\n");
    }
    else if (strcmp(command, "NRF?") == 0)
    {
        Communication_SendText((s_radio_ready != 0U) ? "NRF READY\r\n" : "NRF OFFLINE\r\n");
    }
    else if (strcmp(command, "VER?") == 0)
    {
        Communication_SendText(FW_PRODUCT_NAME " " FW_VERSION_STRING "\r\n");
    }
    else if (*command != '\0') Communication_SendText("ERR UNKNOWN\r\n");
}

void Communication_Init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_chunk = 0U;
    s_tx_busy = 0U;
    s_command_length = 0U;
    s_radio_ready = 0U;
    s_radio_seen = 0U;
#if APP_FEATURE_UART_CLI
    (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
    Communication_SendText("\r\n" FW_PRODUCT_NAME " " FW_VERSION_STRING " READY\r\n");
#endif
#if APP_FEATURE_NRF24L01
    s_radio_ready = (Nrf24_Init(&hspi2) == HAL_OK) ? 1U : 0U;
#endif
}

void Communication_UartRxComplete(void)
{
    uint8_t next = (uint8_t)((s_rx_head + 1U) % COMM_UART_RX_BUFFER_SIZE);
    if (next != s_rx_tail)
    {
        s_rx_buffer[s_rx_head] = s_uart_rx_byte;
        s_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}

#if APP_FEATURE_NRF24L01 && COMM_NRF_JOYSTICK
static void Comm_ReplyTelemetry(uint8_t field, uint8_t token)
{
    uint8_t reply[4] = {field, token, 0U, 0U};
    if (field == CAR_TELEM_VOLTAGE || field == CAR_TELEM_CURRENT)
    {
        PowerStatus_t power;
        int32_t value;
        PowerMonitor_GetStatus(&power);
        if (field == CAR_TELEM_VOLTAGE)
        {
            value = power.bus_mv[2];
            if (!power.sample_valid || value < 0 || value >= 65535) value = 65535;
        }
        else
        {
            value = power.current_ma[2];
            if (!power.sample_valid || value < -32767 || value > 32767) value = -32768;
        }
        reply[2] = (uint8_t)value;
        reply[3] = (uint8_t)((uint16_t)value >> 8);
    }
    else if (field == CAR_TELEM_WHEELS)
    {
        MotorStatus_t left, right;
        MotorControl_GetStatus((MotorId_t)APP_VEHICLE_LEFT_MOTOR, &left);
        MotorControl_GetStatus((MotorId_t)APP_VEHICLE_RIGHT_MOTOR, &right);
        reply[2] = (uint8_t)(left.output_permille / 10);
        reply[3] = (uint8_t)(right.output_permille / 10);
    }
    else if (field == CAR_TELEM_FAULT)
    {
        VehicleStatus_t vehicle;
        VehicleControl_GetStatus(&vehicle);
        reply[2] = FaultManager_GetActive() | FaultManager_GetLatched();
        reply[3] = vehicle.estop_latched;
    }
    else if (field == CAR_TELEM_MAPPING)
    {
        reply[2] = (APP_RC_THROTTLE_BYTE ? CAR_MAP_THROTTLE_SECOND : 0U) |
                   (APP_RC_THROTTLE_SIGN < 0 ? CAR_MAP_THROTTLE_INVERT : 0U) |
                   (APP_RC_STEERING_SIGN < 0 ? CAR_MAP_STEERING_INVERT : 0U);
    }
    else return;
    (void)Nrf24_SendTelemetry(reply, sizeof(reply));
}
#endif

void Communication_Task10ms(void)
{
    while (s_rx_tail != s_rx_head)
    {
        char c = (char)s_rx_buffer[s_rx_tail];
        s_rx_tail = (uint8_t)((s_rx_tail + 1U) % COMM_UART_RX_BUFFER_SIZE);
        if ((c == '\r') || (c == '\n'))
        {
            if (s_command_length != 0U)
            {
                s_command[s_command_length] = '\0';
                Comm_Process(s_command, COMM_SOURCE_UART);
                s_command_length = 0U;
            }
        }
        else if (s_command_length < (COMM_COMMAND_BUFFER_SIZE - 1U)) s_command[s_command_length++] = c;
        else s_command_length = 0U;
    }
#if APP_FEATURE_NRF24L01
    if (s_radio_ready != 0U)
    {
        uint8_t payload[COMM_NRF_PAYLOAD_SIZE + 1U];
        uint8_t packet;
#if COMM_NRF_JOYSTICK
        uint8_t reply_field = 0U, reply_token = 0U;
        uint8_t have_command = 0U;
        int16_t throttle = 0, steering = 0;
#endif
        /* The hardware RX FIFO holds three payloads. Bound work per control tick. */
        for (packet = 0U; packet < 3U; ++packet)
        {
            uint8_t length = Nrf24_Receive(payload, COMM_NRF_PAYLOAD_SIZE);
            if (length == 0U) break;
#if COMM_NRF_JOYSTICK
            int16_t t, s;
            if (!VehicleControl_DecodeJoystick(payload, length, &t, &s)) continue;
            throttle = t;
            steering = s;
            have_command = 1U;
            if (payload[2] >= CAR_TELEM_VOLTAGE && payload[2] <= CAR_TELEM_MAPPING)
            {
                reply_field = payload[2];
                reply_token = payload[3];
            }
#else
            payload[length] = '\0';
            Comm_Process((char *)payload, COMM_SOURCE_NRF);
#endif
        }
#if COMM_NRF_JOYSTICK
        if (have_command)
        {
            s_radio_tick = HAL_GetTick();
            s_radio_seen = 1U;
            (void)VehicleControl_SetRemoteCommand(throttle, steering);
        }
        if (reply_field != 0U) Comm_ReplyTelemetry(reply_field, reply_token);
#endif
    }
#endif
}

uint8_t Communication_IsRadioReady(void) { return s_radio_ready; }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) Communication_UartRxComplete();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_tail = (uint16_t)((s_tx_tail + s_tx_chunk) % COMM_UART_TX_BUFFER_SIZE);
        s_tx_busy = 0U;
        Comm_TxKick();
    }
}
