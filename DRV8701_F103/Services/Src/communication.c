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
static uint32_t s_radio_tick, s_boot, s_peer, s_previous_peer, s_txseq[4];
static uint32_t s_control_seq, s_control_tick, s_last_stream, s_check_tick, s_last_idle;
static uint32_t s_restart_seq,s_restart_tick;
static uint8_t s_restart_seen;
static uint32_t s_accepted, s_rejected, s_restarts, s_hz_tick, s_hz_base, s_control_hz;
static uint8_t s_control_seen, s_stream_seen, s_telemetry_cycle, s_rail, s_reply_priority;
static CpFrame s_reply, s_cache[2]; /* Only the two configuration operations retry. */
static uint8_t s_cache_valid[2];
static CpFrame s_pending_reply;
static uint8_t s_pending_priority;
static uint32_t s_reply_queued_tick;
uint8_t Communication_GetRadioAge(uint32_t *age_ms)
{ if(age_ms) *age_ms=HAL_GetTick()-s_radio_tick; return s_radio_seen; }
uint8_t Communication_GetControlAge(uint32_t *age_ms)
{
    if(age_ms) *age_ms=s_control_seen ? HAL_GetTick()-s_control_tick : UINT32_MAX;
    return s_control_seen;
}
uint8_t Communication_IsRadioReady(void) { return s_radio_ready; }
void Communication_Poll(void)
{
    uint32_t age;uint8_t wire[CP_SIZE];
    if(!s_radio_ready) return;
    Nrf24_Service();
    if(!s_pending_priority) return;
    age=HAL_GetTick()-s_reply_queued_tick;
    if(age>=COMM_NRF_REPLY_MAX_AGE_MS) {s_pending_priority=0;return;}
    if(age<COMM_NRF_REPLY_GUARD_MS || Nrf24_Busy()) return;
    /* Stay in PRX while the uplink auto-ACK completes. The main loop polls this
     * queue; control, input and watchdog work continue without a blocking wait.
     * Failed/BUSY submissions remain queued until this short slot expires. */
    Cp_Encode(wire,&s_pending_reply);
    if(Nrf24_SendTelemetry(wire,CP_SIZE)==HAL_OK) s_pending_priority=0;
}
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


static void RadioReport(void)
{
    uint32_t age;
    Communication_SendText(s_radio_ready?"V3 READY RF_MS=":"V3 OFFLINE RF_MS=");
    if(Communication_GetRadioAge(&age)) Comm_SendInt((int32_t)age); else Communication_SendText("--");
    Communication_SendText(" CTRL_MS=");
    if(Communication_GetControlAge(&age)) Comm_SendInt((int32_t)age); else Communication_SendText("--");
    Communication_SendText(" CTRL_HZ=");Comm_SendInt((int32_t)s_control_hz);
    Communication_SendText(" ACCEPT=");Comm_SendInt((int32_t)s_accepted);
    Communication_SendText(" REJECT=");Comm_SendInt((int32_t)s_rejected);
    Communication_SendText(" SPI_ERR=");Comm_SendInt((int32_t)Nrf24_SpiErrors());
    Communication_SendText(" MAX_RT=");Comm_SendInt((int32_t)Nrf24_MaxRetries());
    Communication_SendText(" REINIT=");Comm_SendInt((int32_t)s_restarts);
    Communication_SendText("\r\n");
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
        AppHealth_t h;App_GetHealth(&h);Communication_SendText("CONTROL MAX_MS=");Comm_SendInt((int32_t)h.max_control_gap_ms);Communication_SendText(" OVERRUNS=");Comm_SendInt((int32_t)h.control_overruns);Communication_SendText(" WATCHDOG=");Comm_SendInt(App_WatchdogReady());Communication_SendText(" RESET_CSR=");Comm_SendInt((int32_t)App_ResetFlags());Communication_SendText("\r\n");
    } else if(!strcmp(cmd,"FAULT?")) {Communication_SendText("ACTIVE=");Comm_SendInt(FaultManager_GetActive());Communication_SendText(" LATCHED=");Comm_SendInt(FaultManager_GetLatched());Communication_SendText("\r\n");}
    else if(!strcmp(cmd,"PWR?")) {
        PowerStatus_t v;uint8_t i;PowerMonitor_GetStatus(&v);
        for(i=0;i<3;i++) {Communication_SendText(i==0?"5V ":i==1?"VHV ":"VMT ");
            if(v.sample_valid) {Comm_SendInt(v.bus_mv[i]);Communication_SendText("mV ");Comm_SendInt(v.current_ma[i]);Communication_SendText("mA UNCAL SHUNT_UV=");Comm_SendInt(v.raw_shunt_uv[i]);Communication_SendText(" AGE_MS=");Comm_SendInt((int32_t)v.age_ms);Communication_SendText("\r\n");}
            else Communication_SendText("INVALID\r\n");}
    } else if(!strcmp(cmd,"VER?")) Communication_SendText(FW_PRODUCT_NAME " " FW_VERSION_STRING " PROTO3\r\n");
    else if(!strcmp(cmd,"NRF?")) RadioReport();
    else Communication_SendText("ERR UNSUPPORTED\r\n");
}
static void ReplyStart(uint8_t type)
{
    Cp_Init(&s_reply,type,s_boot,s_peer,++s_txseq[type-CP_STATE],0);
}
static void ReplyState(void)
{
    VehicleStatus_t v;PowerStatus_t p;uint16_t bits;
    VehicleControl_GetStatus(&v);PowerMonitor_GetStatus(&p);
    ReplyStart(CP_STATE);Communication_GetControlAge(&s_reply.aux);s_reply.payload[0]=(uint8_t)v.mode;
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
        ReplyStart(CP_WHEELS);
        Cp_Put16(s_reply.payload,(uint16_t)l.output_permille);Cp_Put16(s_reply.payload+2,(uint16_t)r.output_permille);
        Cp_Put32(s_reply.payload+4,(uint32_t)l.speed_rpm);Cp_Put32(s_reply.payload+8,(uint32_t)r.speed_rpm);
        s_reply.flags=(l.speed_valid?1:0)|(r.speed_valid?2:0);
    } else if(group==2U) {
        PowerStatus_t p;uint8_t ch=s_rail;
        s_rail=(uint8_t)((ch+1U)%3U);
        PowerMonitor_GetStatus(&p);ReplyStart(CP_POWER);
        s_reply.payload[10]=ch;
        Cp_Put32(s_reply.payload,p.bus_mv[ch]>0?(uint32_t)p.bus_mv[ch]:0);
        Cp_Put32(s_reply.payload+4,(uint32_t)p.current_ma[ch]);
        Cp_Put16(s_reply.payload+8,p.age_ms>65535U?65535U:(uint16_t)p.age_ms);
        s_reply.flags=p.sample_valid?1:0;
    } else ReplyState();
}
static void ReplyResult(const CpFrame *f,uint8_t result)
{
    ReplyStart(CP_RESULT);
    s_reply.payload[0]=f->type;s_reply.payload[1]=result;Cp_Put32(s_reply.payload+2,f->seq);
    Cp_Put32(s_reply.payload+6,Parameters_Revision());Cp_Put16(s_reply.payload+10,Parameters_Get()->remote_limit);
    if(f->type==CP_STOP) s_reply_priority=3;
    else {
        uint8_t slot=(uint8_t)(f->type-CP_LIMIT_SET);
        s_cache[slot]=s_reply;s_cache_valid[slot]=1;s_reply_priority=2;
    }
}
static void NewPeer(uint32_t boot)
{
    VehicleControl_WaitForCenter();
    if(boot!=s_peer) s_previous_peer=s_peer;
    s_peer=boot;s_restart_seen=0;
    s_stream_seen=s_control_seen=s_pending_priority=s_reply_priority=0;
    memset(s_cache_valid,0,sizeof(s_cache_valid));
    s_telemetry_cycle=0;
}
static void HandleConfig(const CpFrame *f)
{
    uint8_t slot=(uint8_t)(f->type-CP_LIMIT_SET), result;
    if(s_cache_valid[slot]) {
        uint32_t last=Cp_Get32(s_cache[slot].payload+2);
        if(last==f->seq) {
            s_reply=s_cache[slot];s_reply.seq=++s_txseq[CP_RESULT-CP_STATE];s_reply_priority=2;
            return;
        }
        if(!Cp_SeqNewer(f->seq,last)) { ++s_rejected;return; }
    }
    if(f->type==CP_LIMIT_SET)
        result=(uint8_t)VehicleControl_RequestLimit(Cp_Get16(f->payload),Cp_Get32(f->payload+2),1);
    else {
        VehicleStatus_t v;
        VehicleControl_GetStatus(&v);
        result=(v.mode==VEHICLE_MODE_STANDBY || v.mode==VEHICLE_MODE_REMOTE) ?
            (uint8_t)VehicleControl_RequestSave(Cp_Get32(f->payload)) : CP_DENIED_MODE;
    }
    ReplyResult(f,result);
}
/* Loss of backup power can repeat a boot tag. Following a full silence
 * accept a restarted counter only on two consecutive PAUSE/center samples.
 * One old replay, a repeated sequence or any throttle cannot resync it. */
static uint8_t StreamSequenceValid(const CpFrame *f,uint32_t now)
{
    if(!s_stream_seen || Cp_SeqNewer(f->seq,s_control_seq)) {
        s_restart_seen=0;
        return 1;
    }
    if(now-s_last_stream<APP_VEHICLE_REMOTE_TIMEOUT_MS ||
       (f->type!=CP_PAUSE && Cp_Get32(f->payload)!=0)) {
        s_restart_seen=0;
        return 0;
    }
    if(s_restart_seen && f->seq==s_restart_seq+1U && now-s_restart_tick<=CP_ADC_AGE_MS) {
        NewPeer(f->sender_boot);
        return 1;
    }
    s_restart_seq=f->seq;s_restart_tick=now;s_restart_seen=1;
    return 0;
}
/* Filter the retired boot before coalescing. A late frame must neither
 * evict a current PAUSE nor hide a restart. Allow one change of sender
 * per FIFO, and compare sequence numbers only inside that sender. */
static uint8_t LatestStream(const CpFrame *frames,uint8_t count)
{
    uint8_t i,latest=count;
    uint32_t selected=s_peer;
    uint8_t live=s_stream_seen && HAL_GetTick()-s_last_stream<APP_VEHICLE_REMOTE_TIMEOUT_MS;
    for(i=0;i<count;i++) {
        const CpFrame *f=&frames[i];
        if(f->type!=CP_DRIVE && f->type!=CP_PAUSE) continue;
        if(f->sender_boot!=selected) {
            if(selected!=s_peer || (live && f->sender_boot==s_previous_peer)) {
                ++s_rejected;
                continue;
            }
            selected=f->sender_boot;
            latest=count;
        }
        if(latest==count || Cp_SeqNewer(f->seq,frames[latest].seq)) latest=i;
    }
    return latest;
}
static void ProcessFrame(const CpFrame *f)
{
    static const uint8_t groups[]={0,1,0,2};
    uint32_t now=HAL_GetTick();
    if(f->type==CP_LIMIT_SET || f->type==CP_LIMIT_SAVE) {
        if(f->receiver_boot!=s_boot || f->sender_boot!=s_peer) {++s_rejected;return;}
        s_radio_seen=1;s_radio_tick=now;
        HandleConfig(f);return;
    }
    if(f->type!=CP_PAUSE && f->type!=CP_DRIVE && f->type!=CP_STOP) {++s_rejected;return;}
    if(f->sender_boot!=s_peer) NewPeer(f->sender_boot);
    s_radio_seen=1;s_radio_tick=now;
    if(f->type==CP_STOP) {
        VehicleControl_RequestStop(VEHICLE_STOP_REMOTE);
        ReplyResult(f,CP_OK);return;
    }
    /* PAUSE and DRIVE share a sequence, so an old command cannot follow a pause. */
    if(!StreamSequenceValid(f,now)) {
        ++s_rejected;return;
    }
    s_stream_seen=1;s_control_seq=f->seq;s_last_stream=now;
    if(f->type==CP_PAUSE) VehicleControl_WaitForCenter();
    else {
        ControlResult_t result=VehicleControl_AcceptDrive(f->seq,(int16_t)Cp_Get16(f->payload),
            (int16_t)Cp_Get16(f->payload+2),Cp_Get16(f->payload+4),f->flags&CP_FLAG_ADC_VALID);
        if(result==CONTROL_OK) {s_control_tick=now;s_control_seen=1;++s_accepted;}
        else ++s_rejected;
    }
    if(!s_reply_priority) {
        ReplyGroup(groups[s_telemetry_cycle++&3U]);s_reply_priority=1;
    }
}
static void RadioService10ms(void)
{
    uint32_t now=HAL_GetTick(), elapsed=now-s_hz_tick;
    if(elapsed>=1000U) {
        s_control_hz=(s_accepted-s_hz_base)*1000U/elapsed;
        s_hz_base=s_accepted;s_hz_tick=now;
    }
#if APP_FEATURE_NRF24L01
    if(s_radio_ready) {
        Nrf24_Service();
        if(Nrf24_Busy()) {
            if(now-s_last_idle<COMM_NRF_CHECK_MS) return;
        } else {
            s_last_idle=now;
            if(now-s_check_tick<COMM_NRF_CHECK_MS) return;
            s_check_tick=now;
            if(Nrf24_Healthy()) return;
            /* One SPI glitch while valid frames still arrive is not a lost link. */
            if(s_stream_seen && now-s_last_stream<APP_VEHICLE_REMOTE_TIMEOUT_MS) return;
        }
        s_radio_ready=0;s_pending_priority=0;
        VehicleControl_WaitForCenter();
    } else if(now-s_check_tick<COMM_NRF_RETRY_MS) return;
    ++s_restarts;
    s_radio_ready=(Nrf24_Init(&hspi2)==HAL_OK);
    s_last_idle=s_check_tick=HAL_GetTick();
#endif
}
void Communication_Init(void)
{
    s_rx_head=s_rx_tail=s_tx_head=s_tx_tail=s_tx_chunk=s_tx_busy=0;
    s_command_length=s_command_drop=s_rx_overflow=s_radio_seen=s_reply_priority=s_pending_priority=0;
    s_peer=s_previous_peer=0;s_boot=BootSession_Next(0x43415233UL);
    s_restart_seen=s_control_seen=s_stream_seen=s_telemetry_cycle=0;s_rail=2;
    s_accepted=s_rejected=s_restarts=s_hz_base=s_control_hz=0;
    s_hz_tick=s_last_idle=s_check_tick=HAL_GetTick();
    memset(s_txseq,0,sizeof(s_txseq));memset(s_cache_valid,0,sizeof(s_cache_valid));
#if APP_FEATURE_UART_CLI
    (void)HAL_UART_Receive_IT(&huart1,&s_uart_rx_byte,1);
    Communication_SendText("\r\n" FW_PRODUCT_NAME " " FW_VERSION_STRING " PROTO3 READY\r\n");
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
    /* Finish an existing PTX, but drain new requests (especially STOP) before
     * starting a queued reply. App_Run polls the reply queue after this task. */
    RadioService10ms();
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
    /* The FIFO can hold three packets. STOP always wins, even if the other
     * packets have a different source. Only the newest stream sample is useful. */
    for(packet=0;packet<3;packet++) {
        length=Nrf24_Receive(wire,CP_SIZE);if(!length) break;
        if(Cp_Decode(&frames[count],wire,length)) count++;
        else ++s_rejected;
    }
    for(packet=0;packet<count;packet++) if(frames[packet].type==CP_STOP) {
        ProcessFrame(&frames[packet]);break;
    }
    if(!s_reply_priority) {
        uint8_t latest=LatestStream(frames,count);
        if(latest<count) {
            const CpFrame *sample=&frames[latest];
            /* A valid pause is a stop boundary even if a later nonzero
             * sample is waiting in the same FIFO. Do not replay a queued
             * center followed by motion into a just-recovered connection. */
            if(sample->type==CP_DRIVE && sample->sender_boot==s_peer) {
                for(packet=0;packet<count;packet++) {
                    const CpFrame *pause=&frames[packet];
                    if(pause->type==CP_PAUSE && pause->sender_boot==s_peer &&
                       (!s_stream_seen || Cp_SeqNewer(pause->seq,s_control_seq)) &&
                       Cp_SeqNewer(sample->seq,pause->seq)) {
                        VehicleControl_WaitForCenter();
                        break;
                    }
                }
            }
            ProcessFrame(sample);
        }
        for(packet=0;packet<count;packet++)
            if(frames[packet].type!=CP_DRIVE && frames[packet].type!=CP_PAUSE)
                ProcessFrame(&frames[packet]);
    }
    if(s_reply_priority && (!s_pending_priority || s_reply_priority>=s_pending_priority)) {
        s_pending_reply=s_reply;s_pending_priority=s_reply_priority;
        s_reply_queued_tick=HAL_GetTick();
    }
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
