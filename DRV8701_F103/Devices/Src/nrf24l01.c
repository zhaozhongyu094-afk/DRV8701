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
/* This HAL checks tick_delta >= Timeout on every byte. A healthy command
 * crossing one SysTick edge must not time out. Each <=33-byte command has
 * one bounded wait, rather than a new timeout for every address byte. */
#define NRF_SPI_TIMEOUT_MS       2U
#define NRF_TX_TIMEOUT_MS        5U

static SPI_HandleTypeDef *s_spi;
static uint8_t s_ready;
static uint8_t s_tx_busy;
static uint8_t s_restore_pending;
static uint8_t s_flush_rx_pending;
static uint32_t s_tx_started;
static uint32_t s_spi_errors, s_max_retries;
static const uint8_t s_address[COMM_NRF_ADDRESS_WIDTH] = COMM_NRF_ADDRESS_BYTES;

static void Nrf_Csn(GPIO_PinState state) { HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, state); }
static void Nrf_Ce(GPIO_PinState state) { HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, state); }

static HAL_StatusTypeDef Nrf_Exchange(const uint8_t *tx, uint8_t *rx, uint16_t size)
{
    HAL_StatusTypeDef result;
    Nrf_Csn(GPIO_PIN_RESET);
    result = HAL_SPI_TransmitReceive(s_spi, tx, rx, size, NRF_SPI_TIMEOUT_MS);
    Nrf_Csn(GPIO_PIN_SET);
    if (result != HAL_OK) ++s_spi_errors;
    return result;
}

static HAL_StatusTypeDef Nrf_ReadReg(uint8_t reg, uint8_t *value)
{
    uint8_t tx[2] = {(uint8_t)(NRF_CMD_R_REGISTER | reg), NRF_CMD_NOP};
    uint8_t rx[2];
    HAL_StatusTypeDef result = Nrf_Exchange(tx, rx, sizeof(tx));
    if (result == HAL_OK) *value = rx[1];
    return result;
}

static HAL_StatusTypeDef Nrf_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(NRF_CMD_W_REGISTER | reg), value};
    uint8_t rx[2];
    return Nrf_Exchange(tx, rx, sizeof(tx));
}

static HAL_StatusTypeDef Nrf_WriteBuffer(uint8_t reg, const uint8_t *data, uint8_t length)
{
    uint8_t tx[COMM_NRF_ADDRESS_WIDTH + 1U], rx[COMM_NRF_ADDRESS_WIDTH + 1U];
    if (length > COMM_NRF_ADDRESS_WIDTH) return HAL_ERROR;
    tx[0] = (uint8_t)(NRF_CMD_W_REGISTER | reg);
    memcpy(tx + 1U, data, length);
    return Nrf_Exchange(tx, rx, (uint16_t)(length + 1U));
}

static HAL_StatusTypeDef Nrf_Command(uint8_t command)
{
    uint8_t status;
    return Nrf_Exchange(&command, &status, 1U);
}

static HAL_StatusTypeDef Nrf_RestoreReceive(void)
{
    Nrf_Ce(GPIO_PIN_RESET);
    s_tx_busy = 1U;
    s_restore_pending = 1U;
    if (s_flush_rx_pending) {
        if (Nrf_Command(NRF_CMD_FLUSH_RX) != HAL_OK) return HAL_ERROR;
        s_flush_rx_pending = 0U;
    }
    /* All TX exits use this path, including failures before CE was raised.
     * If restoration also fails, stay CE-low/busy and retry from Service;
     * never advertise an idle PRX still addressed to the handset's B2 pipe. */
    if (Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT) != HAL_OK ||
        Nrf_Command(NRF_CMD_FLUSH_TX) != HAL_OK ||
        Nrf_WriteBuffer(NRF_REG_RX_ADDR_P0, s_address, COMM_NRF_ADDRESS_WIDTH) != HAL_OK ||
        Nrf_WriteBuffer(NRF_REG_TX_ADDR, s_address, COMM_NRF_ADDRESS_WIDTH) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_CONFIG, COMM_NRF_CRC_CONFIG | 0x03U) != HAL_OK)
        return HAL_ERROR;
    s_restore_pending = 0U;
    s_tx_busy = 0U;
    Nrf_Ce(GPIO_PIN_SET);
    return HAL_OK;
}

HAL_StatusTypeDef Nrf24_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t check;
    s_spi = hspi;
    s_ready = 0U;
    s_tx_busy = 0U;
    s_restore_pending = 0U;
    s_flush_rx_pending = 0U;
    Nrf_Csn(GPIO_PIN_SET);
    Nrf_Ce(GPIO_PIN_RESET);
    if (!s_spi) return HAL_ERROR;
    HAL_Delay(5U);
    if (Nrf_WriteReg(NRF_REG_SETUP_AW, 0x03U) != HAL_OK ||
        Nrf_ReadReg(NRF_REG_SETUP_AW, &check) != HAL_OK || check != 0x03U ||
        Nrf_WriteReg(NRF_REG_EN_AA, 0x01U) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_EN_RXADDR, 0x01U) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_SETUP_RETR, 0x2FU) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_RF_CH, COMM_NRF_CHANNEL) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_RF_SETUP, COMM_NRF_RF_SETUP) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_RX_PW_P0, COMM_NRF_PAYLOAD_SIZE) != HAL_OK ||
        Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT) != HAL_OK ||
        Nrf_Command(NRF_CMD_FLUSH_RX) != HAL_OK)
        return HAL_ERROR;
    if (Nrf_RestoreReceive() != HAL_OK) {
        s_tx_busy = 0U;
        s_restore_pending = 0U;
        return HAL_ERROR;
    }
    s_ready = 1U;
    return HAL_OK;
}

uint8_t Nrf24_IsReady(void) { return s_ready; }
uint32_t Nrf24_SpiErrors(void) { return s_spi_errors; }
uint32_t Nrf24_MaxRetries(void) { return s_max_retries; }

uint8_t Nrf24_Healthy(void)
{
    uint8_t value;
    uint8_t tx[COMM_NRF_ADDRESS_WIDTH + 1U], rx[COMM_NRF_ADDRESS_WIDTH + 1U];
    if (!s_ready || s_tx_busy) return 0U;
    /* A disconnected or reset chip can complete a HAL SPI transfer successfully.
     * Read the receive configuration without clearing IRQs or flushing pending RX.
     * SETUP_RETR is intentionally different between startup and telemetry TX. */
    if (Nrf_ReadReg(NRF_REG_CONFIG, &value) != HAL_OK || value != (COMM_NRF_CRC_CONFIG | 0x03U) ||
        Nrf_ReadReg(NRF_REG_SETUP_AW, &value) != HAL_OK || value != 0x03U ||
        Nrf_ReadReg(NRF_REG_EN_RXADDR, &value) != HAL_OK || value != 0x01U ||
        Nrf_ReadReg(NRF_REG_EN_AA, &value) != HAL_OK || value != 0x01U ||
        Nrf_ReadReg(NRF_REG_RF_CH, &value) != HAL_OK || value != COMM_NRF_CHANNEL ||
        Nrf_ReadReg(NRF_REG_RF_SETUP, &value) != HAL_OK ||
        (value & 0x2EU) != (COMM_NRF_RF_SETUP & 0x2EU) ||
        Nrf_ReadReg(NRF_REG_RX_PW_P0, &value) != HAL_OK || value != COMM_NRF_PAYLOAD_SIZE)
        return 0U;
    memset(tx, NRF_CMD_NOP, sizeof(tx));
    tx[0] = NRF_CMD_R_REGISTER | NRF_REG_RX_ADDR_P0;
    return Nrf_Exchange(tx, rx, sizeof(tx)) == HAL_OK &&
           memcmp(rx + 1U, s_address, COMM_NRF_ADDRESS_WIDTH) == 0;
}

void Nrf24_EnterReceive(void)
{
    if (s_ready == 0U) return;
    (void)Nrf_RestoreReceive();
}

void Nrf24_Service(void)
{
    uint8_t status;
    if (!s_ready || !s_tx_busy) return;
    if (s_restore_pending || Nrf_ReadReg(NRF_REG_STATUS, &status) != HAL_OK) {
        (void)Nrf_RestoreReceive();
        return;
    }
    /* 0xFF from a floating MISO cannot be a radio retry event (bit 7 is 0). */
    if (!(status & 0x80U) && (status & NRF_STATUS_MAX_RT)) ++s_max_retries;
    if (!(status & (NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT)) &&
        HAL_GetTick() - s_tx_started < NRF_TX_TIMEOUT_MS) return;
    (void)Nrf_RestoreReceive();
}
uint8_t Nrf24_Busy(void) { return s_tx_busy; }
void Nrf24_FlushRx(void)
{
    if (s_ready && Nrf_Command(NRF_CMD_FLUSH_RX) != HAL_OK) {
        Nrf_Ce(GPIO_PIN_RESET);
        s_flush_rx_pending = 1U;
        s_restore_pending = 1U;
        s_tx_busy = 1U;
    }
}
static HAL_StatusTypeDef Nrf_SendTo(const uint8_t *data, uint8_t length, const uint8_t *address)
{
    uint8_t packet[COMM_NRF_PAYLOAD_SIZE+1U], received[COMM_NRF_PAYLOAD_SIZE+1U];
    HAL_StatusTypeDef result;
    if (!s_ready || !data || length!=COMM_NRF_PAYLOAD_SIZE) return HAL_ERROR;
    if (s_tx_busy) return HAL_BUSY;
    Nrf_Ce(GPIO_PIN_RESET);
    s_tx_busy = 1U;
    if ((result = Nrf_WriteBuffer(NRF_REG_TX_ADDR, address, COMM_NRF_ADDRESS_WIDTH)) != HAL_OK ||
        (result = Nrf_WriteBuffer(NRF_REG_RX_ADDR_P0, address, COMM_NRF_ADDRESS_WIDTH)) != HAL_OK ||
        (result = Nrf_WriteReg(NRF_REG_SETUP_RETR, 0x03U)) != HAL_OK ||
        (result = Nrf_WriteReg(NRF_REG_CONFIG, COMM_NRF_CRC_CONFIG | 0x02U)) != HAL_OK ||
        (result = Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT)) != HAL_OK ||
        (result = Nrf_Command(NRF_CMD_FLUSH_TX)) != HAL_OK) {
        (void)Nrf_RestoreReceive();
        return result;
    }
    packet[0]=NRF_CMD_W_TX_PAYLOAD;
    memcpy(packet+1,data,length);
    result = Nrf_Exchange(packet, received, sizeof(packet));
    if (result != HAL_OK) {
        (void)Nrf_RestoreReceive();
        return result;
    }
    s_tx_started=HAL_GetTick();
    Nrf_Ce(GPIO_PIN_SET);
    return HAL_OK; /* accepted locally, NOT an application or radio acknowledgement */
}
HAL_StatusTypeDef Nrf24_Send(const uint8_t *data,uint8_t length)
{ return Nrf_SendTo(data,length,s_address); }
HAL_StatusTypeDef Nrf24_SendTelemetry(const uint8_t *data,uint8_t length)
{ static const uint8_t address[5]=CAR_TELEM_ADDRESS; return Nrf_SendTo(data,length,address); }

uint8_t Nrf24_Receive(uint8_t *data, uint8_t capacity)
{
    uint8_t packet[COMM_NRF_PAYLOAD_SIZE + 1U], received[COMM_NRF_PAYLOAD_SIZE + 1U];
    uint8_t fifo;
    if ((s_ready == 0U) || s_tx_busy || (data == 0)) return 0U;
    if (Nrf_ReadReg(NRF_REG_FIFO_STATUS, &fifo) != HAL_OK ||
        (fifo & NRF_FIFO_RX_EMPTY) != 0U) return 0U;
    memset(packet, NRF_CMD_NOP, sizeof(packet));
    packet[0] = NRF_CMD_R_RX_PAYLOAD;
    if (Nrf_Exchange(packet, received, sizeof(packet)) != HAL_OK) return 0U;
    /* Only pipe 0 is enabled. Bits 3:1 = 7 indicate an empty RX FIFO. */
    if ((received[0] & 0x0EU) != 0U) return 0U;
    /* The payload has already left the FIFO. A failed IRQ acknowledgement
     * is counted by Nrf_Exchange; FIFO_STATUS governs the next poll. */
    (void)Nrf_WriteReg(NRF_REG_STATUS, NRF_STATUS_RX_DR);
    if (capacity > COMM_NRF_PAYLOAD_SIZE) capacity = COMM_NRF_PAYLOAD_SIZE;
    (void)memcpy(data, received + 1U, capacity);
    return capacity;
}
