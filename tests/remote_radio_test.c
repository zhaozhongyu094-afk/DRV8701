/* Drive the unmodified bit-banged SPI implementation at its GPIO boundary.
 * Deliberately no RF timing model: inject the completion flags separately. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gpio.h"
#include "NRF24L01.h"
#include "car_telemetry.h"

static uint8_t regs[32][5],rx[32],tx[32],command,mosi,miso,ce,selected;
static uint8_t disconnected,bits,byte,offset,tx_len;
static uint32_t tick;
uint32_t HAL_GetTick(void) {return tick;}
int HAL_GPIO_ReadPin(void *port,uint16_t pin)
{
    assert(port==GPIOA && pin==MISO_Pin);
    return disconnected?1:miso;
}
static uint8_t read_response(void)
{
    if(!offset) return regs[NRF24L01_STATUS][0];
    if(command==NRF24L01_R_RX_PAYLOAD) {assert(offset<=32);return rx[offset-1];}
    if(command<32U) {assert(offset<=5);return regs[command][offset-1];}
    return 0;
}
static void write_byte(void)
{
    if(!offset) {
        command=byte;
        if(command==NRF24L01_FLUSH_RX) regs[NRF24L01_FIFO_STATUS][0]|=1;
        if(command==NRF24L01_FLUSH_TX) tx_len=0;
    } else if(command==NRF24L01_W_TX_PAYLOAD) {
        assert(tx_len<32);tx[tx_len++]=byte;
    } else if((command&0xE0U)==NRF24L01_W_REGISTER) {
        uint8_t addr=command&0x1FU;
        assert(offset<=5);
        if(addr==NRF24L01_STATUS) regs[addr][0]&=(uint8_t)~byte;
        else regs[addr][offset-1]=byte;
    } else if(command==NRF24L01_R_RX_PAYLOAD && offset==32)
        regs[NRF24L01_FIFO_STATUS][0]|=1;
}
void HAL_GPIO_WritePin(void *port,uint16_t pin,GPIO_PinState value)
{
    assert(port==GPIOA && value<=1);
    if(pin==CE_Pin) {ce=(uint8_t)value;return;}
    if(pin==CSN_Pin) {
        if(!value) {assert(!selected);selected=1;bits=offset=byte=0;}
        else {assert(!bits);selected=0;}
        return;
    }
    if(pin==MOSI_Pin) {mosi=(uint8_t)value;return;}
    assert(pin==SCK_Pin);
    if(!value) return;
    assert(selected);
    miso=(read_response()>>(7-bits))&1;
    byte=(uint8_t)((byte<<1)|mosi);
    if(++bits==8) {
        if(!disconnected) write_byte();
        offset++;bits=byte=0;
    }
}
static void recovered(uint32_t count)
{
    HandsetRadioStats s;
    tick+=249;assert(!NRF24L01_ServiceTx());NRF24L01_GetStats(&s);
    assert(!s.ready && s.recoveries==count-1 && !NRF24L01_Busy() && !ce);
    tick++;assert(!NRF24L01_ServiceTx());assert(!NRF24L01_Send());
    tick+=3;assert(!NRF24L01_ServiceTx());NRF24L01_GetStats(&s);
    assert(s.ready && s.recoveries==count && ce && !NRF24L01_Busy() && !tx_len);
    assert(regs[NRF24L01_CONFIG][0]==0x0F && regs[NRF24L01_RX_PW_P0][0]==CP_SIZE);
    assert(!memcmp(regs[NRF24L01_RX_ADDR_P0],NRF24L01_RxAddress,5));
}
int main(void)
{
    HandsetRadioStats s;
    const uint8_t up[5]=CP_ADDRESS,down[5]=CP_REPLY_ADDRESS;
    disconnected=1;NRF24L01_Init();NRF24L01_GetStats(&s);
    assert(!s.ready && s.spi_errors==1 && !NRF24L01_Send());
    disconnected=0;recovered(1);
    memset(NRF24L01_TxPacket,0xA5,CP_SIZE);assert(NRF24L01_Send());
    assert(!NRF24L01_Send() && NRF24L01_Busy() && ce && tx_len==32 && tx[31]==0xA5);
    assert(!memcmp(regs[NRF24L01_RX_ADDR_P0],up,5) && !memcmp(regs[NRF24L01_TX_ADDR],up,5));
    regs[NRF24L01_STATUS][0]=0x20;assert(NRF24L01_ServiceTx()==1);
    assert(!NRF24L01_Busy() && !tx_len && ce && !memcmp(regs[NRF24L01_RX_ADDR_P0],down,5));
    memset(rx,0xDE,32);regs[NRF24L01_FIFO_STATUS][0]=0;
    assert(NRF24L01_Receive() && !memcmp(rx,NRF24L01_RxPacket,32));
    assert(!NRF24L01_Receive());
    assert(NRF24L01_Send());regs[NRF24L01_STATUS][0]=0x10;assert(NRF24L01_ServiceTx()==2);
    NRF24L01_GetStats(&s);assert(s.ready && s.acknowledged==1 && s.max_rt==1 && s.recoveries==1);
    assert(NRF24L01_Send());tick+=4;assert(!NRF24L01_ServiceTx() && NRF24L01_Busy());
    tick++;assert(NRF24L01_ServiceTx()==3);NRF24L01_GetStats(&s);
    assert(s.timeouts==1 && !s.ready && !NRF24L01_Busy() && !ce);
    recovered(2); /* stale payload cleared, no automatic retransmission */
    assert(NRF24L01_Send());disconnected=1;assert(NRF24L01_ServiceTx()==3);
    disconnected=0;recovered(3);
    regs[NRF24L01_RF_CH][0]^=1U;tick+=1000;assert(!NRF24L01_ServiceTx());
    recovered(4);assert(regs[NRF24L01_RF_CH][0]==2);
    disconnected=1;assert(!NRF24L01_Receive());disconnected=0;recovered(5);
    NRF24L01_GetStats(&s);assert(s.spi_errors==4 && s.max_rt==1 && s.timeouts==1);
    puts("PASS handset radio GPIO/SPI: failed boot, ACK vs MAX_RT, PRX address restoration, timeout, disconnect, register corruption, retry without replay");
    return 0;
}
