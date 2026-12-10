#include "communication.h"
#include "app_config.h"
#include "app.h"
#include "communication_config.h"
#include "car_telemetry.h"
#include "firmware_version.h"
#include "main.h"
#include "motor_control.h"
#include "fault_manager.h"
#include "power_monitor.h"
#include "vehicle_control.h"
#include "parameters.h"
#include "bsp_buzzer.h"
#include "nrf24l01.h"
#include "../../../Shared/boot_session.h"
#include <string.h>
#include <stdlib.h>
static uint8_t s_uart_rx_byte;
static volatile uint8_t s_rx_head,s_rx_tail,s_rx_overflow;
static uint8_t s_rx_buffer[COMM_UART_RX_BUFFER_SIZE];
static volatile uint16_t s_tx_head,s_tx_tail,s_tx_chunk;
static volatile uint8_t s_tx_busy;
static uint8_t s_tx_buffer[COMM_UART_TX_BUFFER_SIZE];
static char s_command[COMM_COMMAND_BUFFER_SIZE];
static uint8_t s_command_length,s_command_drop,s_radio_ready,s_radio_seen;
static uint32_t s_radio_tick,s_boot,s_peer,s_txseq[6],s_rxseq[22],s_seen;
static uint8_t s_telemetry_cycle,s_reply_priority;
static CpFrame s_reply,s_cache[5];
static uint8_t s_cache_valid[5];
uint8_t Communication_GetRadioAge(uint32_t *age_ms)
{ if(age_ms) *age_ms=HAL_GetTick()-s_radio_tick; return s_radio_seen; }
uint8_t Communication_IsRadioReady(void) { return s_radio_ready; }
void Communication_Poll(void) { if(s_radio_ready) Nrf24_Service(); }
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


static void Comm_Status(void)
{
    VehicleStatus_t v; MotorStatus_t m; uint8_t i;
    VehicleControl_GetStatus(&v);
    Communication_SendText("CAR MODE=");Comm_SendInt(v.mode);
    Communication_SendText(" LOCK=");Comm_SendInt(v.lock_mask);
    Communication_SendText(" LIM=");Comm_SendInt(v.speed_limit);
    Communication_SendText(" REV=");Comm_SendInt((int32_t)v.config_revision);
    Communication_SendText("\r\n");
    for(i=0;i<2;i++) {
        MotorControl_GetWheelStatus(i,&m);Communication_SendText(i?"RIGHT PWM=":"LEFT PWM=");
        Comm_SendInt(m.output_permille);Communication_SendText(" ENC=");Comm_SendInt(m.encoder_count);
        Communication_SendText(" RPM=");if(m.speed_valid) Comm_SendInt(m.speed_rpm);else Communication_SendText("--");
        Communication_SendText("\r\n");
    }
}
static void Comm_Process(char *cmd)
{
    char *p=cmd,*end; long value;
    while(*p) { if(*p>='a' && *p<='z') *p=(char)(*p-'a'+'A');p++; }
    if(!strcmp(cmd,"HELP") || !strcmp(cmd,"?")) Communication_SendText("STATUS? CAR? ENC? PARAM? DIAG? FAULT? PWR? VER? NRF? STOP LIMIT n SAVE\r\n");
    else if(!strcmp(cmd,"CAR?") || !strcmp(cmd,"STATUS?") || !strcmp(cmd,"ENC?")) Comm_Status();
    else if(!strcmp(cmd,"STOP") || !strcmp(cmd,"ESTOP")) { VehicleControl_RequestStop(VEHICLE_STOP_REMOTE);Communication_SendText("OK STOP LOCK\r\n"); }
    else if(!strncmp(cmd,"LIMIT ",6)) {
        value=strtol(cmd+6,&end,10);
        if(end==cmd+6) {Communication_SendText("ERR RANGE\r\n");return;}
        while(*end==' ') end++;
        if(*end || value<0 || value>(long)APP_MOTOR_MAX_DUTY_PERMILLE) Communication_SendText("ERR RANGE\r\n");
        else { ControlResult_t r=VehicleControl_RequestLimit((uint16_t)value,Parameters_Revision(),0);Communication_SendText("RESULT ");Comm_SendInt(r);Communication_SendText("\r\n"); }
    } else if(!strcmp(cmd,"SAVE")) { Communication_SendText("RESULT ");Comm_SendInt(VehicleControl_RequestSave(Parameters_Revision()));Communication_SendText("\r\n"); }
    else if(!strcmp(cmd,"PARAM?")) {
        const AppParameters_t *p=Parameters_Get();uint8_t i;
        Communication_SendText("REV=");Comm_SendInt((int32_t)Parameters_Revision());Communication_SendText(" DIRTY=");Comm_SendInt(Parameters_Dirty());Communication_SendText(" VERIFIED=");Comm_SendInt(p->wheel_verified);Communication_SendText("\r\n");
        for(i=0;i<2;i++) {Communication_SendText(i?"R M=":"L M=");Comm_SendInt(p->wheel[i].motor_id+1);Communication_SendText(" POL=");Comm_SendInt(p->wheel[i].drive_polarity);Communication_SendText(" ENC=");Comm_SendInt(p->wheel[i].encoder_id+1);Communication_SendText(" SIGN=");Comm_SendInt(p->wheel[i].encoder_sign);Communication_SendText(" CPR=");Comm_SendInt(p->wheel[i].cpr);Communication_SendText("\r\n");}
    } else if(!strcmp(cmd,"DIAG?")) {
        AppHealth_t h;App_GetHealth(&h);Communication_SendText("CONTROL MAX_MS=");Comm_SendInt((int32_t)h.max_control_gap_ms);Communication_SendText(" OVERRUNS=");Comm_SendInt((int32_t)h.control_overruns);Communication_SendText(" WATCHDOG=");Comm_SendInt(h.watchdog_ready);Communication_SendText("\r\n");
    } else if(!strcmp(cmd,"FAULT?")) {Communication_SendText("ACTIVE=");Comm_SendInt(FaultManager_GetActive());Communication_SendText(" LATCHED=");Comm_SendInt(FaultManager_GetLatched());Communication_SendText("\r\n");}
    else if(!strcmp(cmd,"PWR?")) {
        PowerStatus_t v;uint8_t i;PowerMonitor_GetStatus(&v);
        for(i=0;i<3;i++) {Communication_SendText(i==0?"5V ":i==1?"VHV ":"VMT ");
            if(v.sample_valid) {Comm_SendInt(v.bus_mv[i]);Communication_SendText("mV ");Comm_SendInt(v.current_ma[i]);Communication_SendText("mA UNCAL SHUNT_UV=");Comm_SendInt(v.raw_shunt_uv[i]);Communication_SendText(" AGE_MS=");Comm_SendInt((int32_t)v.age_ms);Communication_SendText("\r\n");}
            else Communication_SendText("INVALID\r\n");}
    } else if(!strcmp(cmd,"VER?")) Communication_SendText(FW_PRODUCT_NAME " " FW_VERSION_STRING " PROTO2\r\n");
    else if(!strcmp(cmd,"NRF?")) Communication_SendText(s_radio_ready?"NRF V2 READY\r\n":"NRF OFFLINE\r\n");
    else Communication_SendText("ERR UNSUPPORTED\r\n");
}
static void ReplyStart(uint8_t type,uint32_t session)
{ Cp_Init(&s_reply,type,s_boot,s_peer,++s_txseq[type-CP_HELLO_RSP],session); }
static void ReplyState(void)
{
    VehicleStatus_t v;PowerStatus_t p;uint16_t bits;
    VehicleControl_GetStatus(&v);PowerMonitor_GetStatus(&p);
    ReplyStart(CP_STATE,v.session);s_reply.payload[0]=(uint8_t)v.mode;
    Cp_Put16(s_reply.payload+1,v.lock_mask);s_reply.payload[3]=FaultManager_GetActive();
    Cp_Put16(s_reply.payload+4,v.speed_limit);Cp_Put32(s_reply.payload+6,v.config_revision);
    bits=(v.wheel_verified?CP_STATUS_WHEEL_VERIFIED:0)|(v.output_zero?CP_STATUS_OUTPUT_ZERO:0)|
         (Parameters_Dirty()?CP_STATUS_UNSAVED:0)|(p.sample_valid?CP_STATUS_POWER_VALID:0);
    Cp_Put16(s_reply.payload+10,bits);
}
static void ReplyGroup(uint8_t group)
{
    if(group==1U) {
        MotorStatus_t l,r;uint32_t irq=__get_PRIMASK();
        __disable_irq();MotorControl_GetWheelStatus(0,&l);MotorControl_GetWheelStatus(1,&r);if(!irq) __enable_irq();
        ReplyStart(CP_WHEELS,VehicleControl_GetSession());
        Cp_Put16(s_reply.payload,(uint16_t)l.output_permille);Cp_Put16(s_reply.payload+2,(uint16_t)r.output_permille);
        Cp_Put32(s_reply.payload+4,(uint32_t)l.speed_rpm);Cp_Put32(s_reply.payload+8,(uint32_t)r.speed_rpm);
        s_reply.flags=(l.speed_valid?1:0)|(r.speed_valid?2:0);
    } else if(group==2U) {
        PowerStatus_t p;PowerMonitor_GetStatus(&p);ReplyStart(CP_POWER,VehicleControl_GetSession());
        Cp_Put32(s_reply.payload,p.bus_mv[2]>0?(uint32_t)p.bus_mv[2]:0);
        Cp_Put32(s_reply.payload+4,(uint32_t)p.current_ma[2]);
        Cp_Put16(s_reply.payload+8,p.age_ms>65535U?65535U:(uint16_t)p.age_ms);
        s_reply.flags=p.sample_valid?1:0;
    } else ReplyState();
}
static void ReplyResult(const CpFrame *f,uint8_t result)
{
    uint8_t i=(uint8_t)(f->type-CP_ARM);
    ReplyStart(CP_RESULT,VehicleControl_GetSession());
    s_reply.payload[0]=f->type;s_reply.payload[1]=result;Cp_Put32(s_reply.payload+2,f->seq);
    Cp_Put32(s_reply.payload+6,Parameters_Revision());Cp_Put16(s_reply.payload+10,Parameters_Get()->remote_limit);
    s_cache[i]=s_reply;s_cache_valid[i]=1;s_reply_priority=f->type==CP_STOP?3:2;
}
static void ProcessFrame(const CpFrame *f)
{
    uint32_t mask;uint8_t i,result;VehicleStatus_t v;
    if(f->type==CP_HELLO) {
        if((Cp_Get32(f->payload)&CP_CAPABILITIES)!=CP_CAPABILITIES) return;
        if(f->receiver_boot && f->receiver_boot!=s_boot) return;
        if(s_peer!=f->sender_boot) {
            VehicleControl_GetStatus(&v);
            /* A local ARM can precede the first discovery. Cancel that unbound,
             * zero-output wait so the first peer can establish its own session.
             * Replacing an established peer, or any REMOTE peer, still stops. */
            if(!s_peer && v.mode==VEHICLE_MODE_ARM_WAIT && v.output_zero)
                VehicleControl_RequestDisarm();
            else if(v.mode==VEHICLE_MODE_REMOTE || v.mode==VEHICLE_MODE_ARM_WAIT)
                VehicleControl_RequestStop(VEHICLE_STOP_LINK);
            s_peer=f->sender_boot;s_seen=0;memset(s_cache_valid,0,sizeof(s_cache_valid));Nrf24_FlushRx();
        }
        s_radio_seen=1;s_radio_tick=HAL_GetTick();
        if(!s_reply_priority) {ReplyStart(CP_HELLO_RSP,0);Cp_Put32(s_reply.payload,CP_CAPABILITIES);Cp_Put16(s_reply.payload+4,CP_ABSOLUTE_LIMIT);s_reply_priority=1;}
        return;
    }
    if(!s_peer || f->sender_boot!=s_peer || f->receiver_boot!=s_boot || f->type>CP_LIMIT_SAVE) return;
    s_radio_seen=1;s_radio_tick=HAL_GetTick();
    mask=1UL<<f->type;
    if(f->type==CP_STOP) {
        VehicleControl_RequestStop(VEHICLE_STOP_REMOTE); /* stop precedes duplicate checks */
        ReplyResult(f,CP_OK);return;
    }
    if(s_seen&mask) {
        if(!Cp_SeqNewer(f->seq,s_rxseq[f->type])) {
            if(f->type==CP_DRIVE) VehicleControl_InvalidateArmNeutral();
            if(f->type>=CP_ARM && f->seq==s_rxseq[f->type]) {
                i=f->type-CP_ARM;
                if(s_cache_valid[i] && s_reply_priority<2U) {
                    s_reply=s_cache[i];s_reply.seq=++s_txseq[CP_RESULT-CP_HELLO_RSP];s_reply_priority=2;
                }
            }
            return;
        }
    }
    s_seen|=mask;s_rxseq[f->type]=f->seq;
    if(f->type==CP_DRIVE) {
        result=(uint8_t)VehicleControl_AcceptDrive(f->session,f->seq,(int16_t)Cp_Get16(f->payload),(int16_t)Cp_Get16(f->payload+2),Cp_Get16(f->payload+4),f->flags&1U);
        if(result==CP_OK || result==CP_PENDING) {s_radio_seen=1;s_radio_tick=HAL_GetTick();}
        if(!s_reply_priority) {i=(uint8_t)(s_telemetry_cycle++&3U);ReplyGroup(i==0?1:i==2?2:0);s_reply_priority=1;}
    } else if(f->type==CP_POLL) {
        if(!s_reply_priority) {ReplyGroup(f->payload[0]);s_reply_priority=1;}
    } else if(f->type>=CP_ARM && s_reply_priority<3U) {
        switch(f->type) {
        case CP_ARM: result=(uint8_t)VehicleControl_RequestArm();Nrf24_FlushRx();break;
        case CP_DISARM:
            if(f->session!=VehicleControl_GetSession()) result=CP_DENIED_MODE;
            else {VehicleControl_RequestDisarm();result=CP_OK;}break;
        case CP_LIMIT_SET:result=(uint8_t)VehicleControl_RequestLimit(Cp_Get16(f->payload),Cp_Get32(f->payload+2),1);break;
        case CP_LIMIT_SAVE:
            VehicleControl_GetStatus(&v);
            result=(v.mode==VEHICLE_MODE_STANDBY && !v.lock_mask && v.output_zero)?(uint8_t)VehicleControl_RequestSave(Cp_Get32(f->payload)):CP_DENIED_MODE;break;
        default:result=CP_UNSUPPORTED;break;
        }
        ReplyResult(f,result);
    }
}
void Communication_Init(void)
{
    s_rx_head=s_rx_tail=s_tx_head=s_tx_tail=s_tx_chunk=s_tx_busy=0;
    s_command_length=s_command_drop=s_rx_overflow=s_radio_seen=s_reply_priority=0;
    s_peer=s_seen=0;s_boot=BootSession_Next(0x43415232UL);
    memset(s_txseq,0,sizeof(s_txseq));memset(s_cache_valid,0,sizeof(s_cache_valid));
#if APP_FEATURE_UART_CLI
    (void)HAL_UART_Receive_IT(&huart1,&s_uart_rx_byte,1);
    Communication_SendText("\r\n" FW_PRODUCT_NAME " " FW_VERSION_STRING " PROTO2 READY\r\n");
#endif
    s_radio_ready=0;
#if APP_FEATURE_NRF24L01
    s_radio_ready=Nrf24_Init(&hspi2)==HAL_OK;
#endif
}
void Communication_UartRxComplete(void)
{
    uint8_t next=(uint8_t)((s_rx_head+1U)%COMM_UART_RX_BUFFER_SIZE);
    if(next!=s_rx_tail) {s_rx_buffer[s_rx_head]=s_uart_rx_byte;s_rx_head=next;} else s_rx_overflow=1;
    (void)HAL_UART_Receive_IT(&huart1,&s_uart_rx_byte,1);
}
void Communication_Task10ms(void)
{
    uint8_t budget=32,packet,wire[CP_SIZE],length,count=0;CpFrame frames[3];
    Communication_Poll();
    if(s_rx_overflow) {s_command_drop=1;s_rx_overflow=0;}
    while(budget-- && s_rx_tail!=s_rx_head) {
        char c=(char)s_rx_buffer[s_rx_tail];s_rx_tail=(uint8_t)((s_rx_tail+1U)%COMM_UART_RX_BUFFER_SIZE);
        if(c=='\r' || c=='\n') {
            if(!s_command_drop && s_command_length) {s_command[s_command_length]=0;Comm_Process(s_command);}
            s_command_length=s_command_drop=0;
        } else if(!s_command_drop) {
            if(s_command_length<COMM_COMMAND_BUFFER_SIZE-1U) s_command[s_command_length++]=c;
            else {s_command_length=0;s_command_drop=1;}
        }
    }
    if(!s_radio_ready || Nrf24_Busy()) return;
    s_reply_priority=0;
    /* Drain the bounded hardware FIFO before executing requests. A queued STOP
     * must survive an ARM/HELLO boundary flush and take priority over ARM. */
    for(packet=0;packet<3;packet++) {
        length=Nrf24_Receive(wire,CP_SIZE);if(!length) break;
        if(Cp_Decode(&frames[count],wire,length)) count++;
        else if(length==CP_SIZE && wire[0]==CP_MAGIC && wire[2]==CP_DRIVE &&
                Cp_Get32(wire+4)==s_peer && Cp_Get32(wire+8)==s_boot) VehicleControl_InvalidateArmNeutral();
    }
    for(packet=0;packet<count;packet++) if(frames[packet].type==CP_HELLO) ProcessFrame(&frames[packet]);
    for(packet=0;packet<count;packet++) if(frames[packet].type==CP_STOP) ProcessFrame(&frames[packet]);
    for(packet=0;packet<count;packet++) if(frames[packet].type!=CP_HELLO && frames[packet].type!=CP_STOP) ProcessFrame(&frames[packet]);
    if(s_reply_priority) {Cp_Encode(wire,&s_reply);(void)Nrf24_SendTelemetry(wire,CP_SIZE);}
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) Communication_UartRxComplete();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {s_rx_overflow=1;(void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);}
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
