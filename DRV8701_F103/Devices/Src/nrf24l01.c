#include "nrf24l01.h"
#include "board.h"
#include "communication_config.h"
#include "car_telemetry.h"
#include <string.h>

#define NRF_CMD_R_REGISTER       0x00U
#define NRF_CMD_W_REGISTER       0x20U
#define NRF_CMD_R_RX_PAYLOAD     0x61U
#define NRF_CMD_W_TX_PAYLOAD     0xA0U
#define NRF_CMD_FLUSH_TX         0xE1U
#define NRF_CMD_FLUSH_RX         0xE2U
#define NRF_CMD_NOP              0xFFU
#define NRF_REG_CONFIG           0x00U
#define NRF_REG_EN_AA            0x01U
#define NRF_REG_EN_RXADDR        0x02U
#define NRF_REG_SETUP_AW         0x03U
#define NRF_REG_SETUP_RETR       0x04U
#define NRF_REG_RF_CH            0x05U
#define NRF_REG_RF_SETUP         0x06U
#define NRF_REG_STATUS           0x07U
#define NRF_REG_RX_ADDR_P0       0x0AU
#define NRF_REG_TX_ADDR          0x10U
#define NRF_REG_RX_PW_P0         0x11U
#define NRF_REG_FIFO_STATUS      0x17U
#define NRF_STATUS_RX_DR         0x40U
#define NRF_STATUS_TX_DS         0x20U
#define NRF_STATUS_MAX_RT        0x10U
#define NRF_FIFO_RX_EMPTY        0x01U

static SPI_HandleTypeDef *s_spi;
static uint8_t s_ready;
static const uint8_t s_address[COMM_NRF_ADDRESS_WIDTH] = COMM_NRF_ADDRESS_BYTES;

static void Nrf_Csn(GPIO_PinState state) { HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, state); }
static void Nrf_Ce(GPIO_PinState state) { HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, state); }

static uint8_t Nrf_Transfer(uint8_t value)
{
    uint8_t result = 0U;
    (void)HAL_SPI_TransmitReceive(s_spi, &value, &result, 1U, 20U);
    return result;
}

static uint8_t Nrf_ReadReg(uint8_t reg)
{
    uint8_t value;
    Nrf_Csn(GPIO_PIN_RESET);
    (void)Nrf_Transfer((uint8_t)(NRF_CMD_R_REGISTER | reg));
    value = Nrf_Transfer(NRF_CMD_NOP);
    Nrf_Csn(GPIO_PIN_SET);
    return value;
}

static void Nrf_WriteReg(uint8_t reg, uint8_t value)
{
    Nrf_Csn(GPIO_PIN_RESET);
    (void)Nrf_Transfer((uint8_t)(NRF_CMD_W_REGISTER | reg));
    (void)Nrf_Transfer(value);
    Nrf_Csn(GPIO_PIN_SET);
}

static void Nrf_WriteBuffer(uint8_t reg, const uint8_t *data, uint8_t length)
{
    uint8_t i;
    Nrf_Csn(GPIO_PIN_RESET);
    (void)Nrf_Transfer((uint8_t)(NRF_CMD_W_REGISTER | reg));
    for (i = 0U; i < length; ++i) (void)Nrf_Transfer(data[i]);
    Nrf_Csn(GPIO_PIN_SET);
}

static void Nrf_Command(uint8_t command)
{
    Nrf_Csn(GPIO_PIN_RESET);
    (void)Nrf_Transfer(command);
    Nrf_Csn(GPIO_PIN_SET);
}

HAL_StatusTypeDef Nrf24_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t check;
    s_spi = hspi;
    s_ready = 0U;
    Nrf_Ce(GPIO_PIN_RESET);
    HAL_Delay(5U);
    Nrf_WriteReg(NRF_REG_SETUP_AW, 0x03U);
    check = Nrf_ReadReg(NRF_REG_SETUP_AW);
    if (check != 0x03U) return HAL_ERROR;
    Nrf_WriteReg(NRF_REG_EN_AA, 0x01U);
    Nrf_WriteReg(NRF_REG_EN_RXADDR, 0x01U);
    Nrf_WriteReg(NRF_REG_SETUP_RETR, 0x2FU);
    Nrf_WriteReg(NRF_REG_RF_CH, COMM_NRF_CHANNEL);
    Nrf_WriteReg(NRF_REG_RF_SETUP, COMM_NRF_RF_SETUP);
    Nrf_WriteBuffer(NRF_REG_RX_ADDR_P0, s_address, COMM_NRF_ADDRESS_WIDTH);
    Nrf_WriteBuffer(NRF_REG_TX_ADDR, s_address, COMM_NRF_ADDRESS_WIDTH);
    Nrf_WriteReg(NRF_REG_RX_PW_P0, COMM_NRF_PAYLOAD_SIZE);
    Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
    Nrf_Command(NRF_CMD_FLUSH_RX);
    Nrf_Command(NRF_CMD_FLUSH_TX);
    s_ready = 1U;
    Nrf24_EnterReceive();
    return HAL_OK;
}

uint8_t Nrf24_IsReady(void) { return s_ready; }

void Nrf24_EnterReceive(void)
{
    if (s_ready == 0U) return;
    Nrf_Ce(GPIO_PIN_RESET);
    Nrf_WriteReg(NRF_REG_CONFIG, COMM_NRF_CRC_CONFIG | 0x03U);
    Nrf_Ce(GPIO_PIN_SET);
}

static HAL_StatusTypeDef Nrf_SendTo(const uint8_t *data, uint8_t length, const uint8_t *reply_address)
{
    uint8_t payload[COMM_NRF_PAYLOAD_SIZE];
    uint8_t status;
    uint32_t start;
    if ((s_ready == 0U) || (data == 0)) return HAL_ERROR;
    if (length > COMM_NRF_PAYLOAD_SIZE) length = COMM_NRF_PAYLOAD_SIZE;
    (void)memset(payload, 0, sizeof(payload));
    (void)memcpy(payload, data, length);
    Nrf_Ce(GPIO_PIN_RESET);
    if (reply_address != 0)
    {
        Nrf_WriteBuffer(NRF_REG_TX_ADDR, reply_address, COMM_NRF_ADDRESS_WIDTH);
        Nrf_WriteBuffer(NRF_REG_RX_ADDR_P0, reply_address, COMM_NRF_ADDRESS_WIDTH);
        Nrf_WriteReg(NRF_REG_SETUP_RETR, 0x01U);
    }
    Nrf_WriteReg(NRF_REG_CONFIG, COMM_NRF_CRC_CONFIG | 0x02U);
    Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
    Nrf_Command(NRF_CMD_FLUSH_TX);
    Nrf_Csn(GPIO_PIN_RESET);
    (void)Nrf_Transfer(NRF_CMD_W_TX_PAYLOAD);
    for (length = 0U; length < COMM_NRF_PAYLOAD_SIZE; ++length) (void)Nrf_Transfer(payload[length]);
    Nrf_Csn(GPIO_PIN_SET);
    Nrf_Ce(GPIO_PIN_SET);
    HAL_Delay(1U);
    Nrf_Ce(GPIO_PIN_RESET);
    start = HAL_GetTick();
    do
    {
        status = Nrf_ReadReg(NRF_REG_STATUS);
    } while (((status & (NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT)) == 0U) && ((HAL_GetTick() - start) < 20U));
    Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
    if (reply_address != 0)
    {
        Nrf_WriteBuffer(NRF_REG_RX_ADDR_P0, s_address, COMM_NRF_ADDRESS_WIDTH);
        Nrf_WriteBuffer(NRF_REG_TX_ADDR, s_address, COMM_NRF_ADDRESS_WIDTH);
        Nrf_WriteReg(NRF_REG_SETUP_RETR, 0x2FU);
    }
    Nrf24_EnterReceive();
    return ((status & NRF_STATUS_TX_DS) != 0U) ? HAL_OK : HAL_TIMEOUT;
}

HAL_StatusTypeDef Nrf24_Send(const uint8_t *data, uint8_t length)
{
    return Nrf_SendTo(data, length, 0);
}

HAL_StatusTypeDef Nrf24_SendTelemetry(const uint8_t *data, uint8_t length)
{
    static const uint8_t address[COMM_NRF_ADDRESS_WIDTH] = CAR_TELEM_ADDRESS;
    return Nrf_SendTo(data, length, address);
}

uint8_t Nrf24_Receive(uint8_t *data, uint8_t capacity)
{
    uint8_t command = NRF_CMD_R_RX_PAYLOAD;
    uint8_t status = 0U;
    uint8_t payload[COMM_NRF_PAYLOAD_SIZE] = {0U};
    HAL_StatusTypeDef transfer;
    if ((s_ready == 0U) || (data == 0)) return 0U;
    if ((Nrf_ReadReg(NRF_REG_FIFO_STATUS) & NRF_FIFO_RX_EMPTY) != 0U) return 0U;
    Nrf_Csn(GPIO_PIN_RESET);
    transfer = HAL_SPI_TransmitReceive(s_spi, &command, &status, 1U, 20U);
    /* Only pipe 0 is enabled. Bits 3:1 = 7 indicate an empty RX FIFO. */
    if ((transfer == HAL_OK) && ((status & 0x0EU) == 0U))
        transfer = HAL_SPI_Receive(s_spi, payload, sizeof(payload), 20U);
    else
        transfer = HAL_ERROR;
    Nrf_Csn(GPIO_PIN_SET);
    if (transfer != HAL_OK) return 0U;
    Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_RX_DR);
    if (capacity > sizeof(payload)) capacity = sizeof(payload);
    (void)memcpy(data, payload, capacity);
    return capacity;
}
