/* STM32F103RCT6 bench integration. Only this main is linked by the default build.
 * SysTick/UART IRQs only move data or flags. Foreground work runs on 10 ms events.
 * Board buttons: K3=PC8 active low, K4=PC9 active low. WK-UP/PA0 is NOT used.
 * CAN requires a physical 3.3 V compatible transceiver. USB-CAN is not that link. */
#include "stm32f1xx_hal.h"
#include "steering.h"
#include "steer_config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static CAN_HandleTypeDef bus;
static I2C_HandleTypeDef sensor;
static ADC_HandleTypeDef adc;
static UART_HandleTypeDef uart;
static IWDG_HandleTypeDef watchdog;
static Steering controller;
static SteerSample sample;
static volatile uint32_t tick_events;
static volatile bool uart_busy;
static char uart_buffer[384];
static uint32_t report_seq, acquisition_ms;
static float requested_torque;
/* Readable with SWD even if the ISP USB connector / UART path is broken. */
volatile Steering g_steering;
volatile uint32_t g_tx_failures, g_rx_rejected, g_uart_skipped, g_max_step_ms;
volatile uint32_t g_config_failed_rid=255U, g_config_value;
volatile bool g_disabled_confirmed;

typedef enum {
    CONFIG_DISABLE, CONFIG_ID, CONFIG_MASTER, CONFIG_MODE, CONFIG_P,
    CONFIG_V, CONFIG_T, CONFIG_WRITE_TIMEOUT, CONFIG_READ_TIMEOUT,
    CONFIG_QUERY, CONFIG_READY, CONFIG_FAILED
} ConfigState;
static ConfigState config_state;
static bool config_pending, tx_pending;
static uint32_t config_sent_ms, config_tries, tx_sent_ms, tx_mailbox;
static bool can_started;

static void stop_now(void);
static void fatal(void)
{
    if(can_started)stop_now();
    /* Do not service IWDG; CPU reset returns to disabled startup.
     * Motor's separately verified 100 ms timeout is still required. */
    __disable_irq();
    for(;;) { __WFI(); }
}
static void require(HAL_StatusTypeDef result) { if(result!=HAL_OK)fatal(); }

static void clocks_init(void)
{
    RCC_OscInitTypeDef osc={0};RCC_ClkInitTypeDef clk={0};
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSE;
    osc.HSEState=RCC_HSE_ON;osc.HSEPredivValue=RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState=RCC_PLL_ON;osc.PLL.PLLSource=RCC_PLLSOURCE_HSE;osc.PLL.PLLMUL=RCC_PLL_MUL9;
    require(HAL_RCC_OscConfig(&osc));
    clk.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;clk.AHBCLKDivider=RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider=RCC_HCLK_DIV2;clk.APB2CLKDivider=RCC_HCLK_DIV1;
    require(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_2));
    if(HAL_RCC_GetPCLK1Freq()!=36000000U)fatal();
}
static void gpio_init(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();__HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG(); /* preserve SWD */
    GPIO_InitTypeDef pin={0};
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,GPIO_PIN_SET);
    pin.Pin=GPIO_PIN_8;pin.Mode=GPIO_MODE_OUTPUT_PP;pin.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA,&pin);
    pin.Pin=GPIO_PIN_8|GPIO_PIN_9;pin.Mode=GPIO_MODE_INPUT;pin.Pull=GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC,&pin);
}
static void uart_init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    GPIO_InitTypeDef pin={0};pin.Pin=GPIO_PIN_9;pin.Mode=GPIO_MODE_AF_PP;pin.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA,&pin);
    uart.Instance=USART1;uart.Init.BaudRate=115200;uart.Init.WordLength=UART_WORDLENGTH_8B;
    uart.Init.StopBits=UART_STOPBITS_1;uart.Init.Parity=UART_PARITY_NONE;
    uart.Init.Mode=UART_MODE_TX;uart.Init.HwFlowCtl=UART_HWCONTROL_NONE;uart.Init.OverSampling=UART_OVERSAMPLING_16;
    require(HAL_UART_Init(&uart));
    HAL_NVIC_SetPriority(USART1_IRQn,5,0);HAL_NVIC_EnableIRQ(USART1_IRQn);
}
static void inputs_init(void)
{
    GPIO_InitTypeDef pin={0};RCC_PeriphCLKInitTypeDef clk={0};
    __HAL_RCC_I2C1_CLK_ENABLE();
    pin.Pin=GPIO_PIN_6|GPIO_PIN_7;pin.Mode=GPIO_MODE_AF_OD;pin.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB,&pin);
    sensor.Instance=I2C1;sensor.Init.ClockSpeed=100000;sensor.Init.DutyCycle=I2C_DUTYCYCLE_2;
    sensor.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;sensor.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;
    sensor.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;sensor.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
    require(HAL_I2C_Init(&sensor));
    clk.PeriphClockSelection=RCC_PERIPHCLK_ADC;clk.AdcClockSelection=RCC_ADCPCLK2_DIV6;
    require(HAL_RCCEx_PeriphCLKConfig(&clk));__HAL_RCC_ADC1_CLK_ENABLE();
    pin.Pin=GPIO_PIN_0|GPIO_PIN_1;pin.Mode=GPIO_MODE_ANALOG;pin.Pull=GPIO_NOPULL;HAL_GPIO_Init(GPIOA,&pin);
    adc.Instance=ADC1;adc.Init.ScanConvMode=ADC_SCAN_DISABLE;adc.Init.ContinuousConvMode=DISABLE;
    adc.Init.DiscontinuousConvMode=DISABLE;adc.Init.ExternalTrigConv=ADC_SOFTWARE_START;
    adc.Init.DataAlign=ADC_DATAALIGN_RIGHT;adc.Init.NbrOfConversion=1;
    require(HAL_ADC_Init(&adc));require(HAL_ADCEx_Calibration_Start(&adc));require(HAL_ADC_Stop(&adc));
}
static bool read_pot(uint32_t channel,uint16_t *raw)
{
    ADC_ChannelConfTypeDef input={0};input.Channel=channel;input.Rank=ADC_REGULAR_RANK_1;
    input.SamplingTime=ADC_SAMPLETIME_239CYCLES_5;
    if(HAL_ADC_ConfigChannel(&adc,&input)!=HAL_OK || HAL_ADC_Start(&adc)!=HAL_OK)return false;
    bool ok=HAL_ADC_PollForConversion(&adc,1U)==HAL_OK;
    uint32_t value=ok ? HAL_ADC_GetValue(&adc) : 0;
    if(HAL_ADC_Stop(&adc)!=HAL_OK)ok=false;
    *raw=(uint16_t)value;return ok && value<=INPUTS_RAW_MAX;
}
static InputsSample read_inputs(void)
{
    InputsSample in={0};uint8_t status=0,data[2]={0};
    if(HAL_I2C_Mem_Read(&sensor,AS5600_ADDR,AS5600_STATUS,I2C_MEMADD_SIZE_8BIT,
                       &status,1,STEER_I2C_TIMEOUT_MS)==HAL_OK &&
       (status&AS5600_MAGNET_OK_MASK)==AS5600_MAGNET_OK_VALUE &&
       HAL_I2C_Mem_Read(&sensor,AS5600_ADDR,AS5600_RAW,I2C_MEMADD_SIZE_8BIT,
                       data,2,STEER_I2C_TIMEOUT_MS)==HAL_OK) {
        in.handlebar_raw=(((uint16_t)data[0]<<8)|data[1])&0x0FFFU;in.handlebar_valid=true;
    }
    in.k_valid=read_pot(ADC_CHANNEL_0,&in.k_raw);
    in.theta_valid=read_pot(ADC_CHANNEL_1,&in.theta_raw);
    return in;
}
static void can_init(void)
{
    __HAL_RCC_CAN1_CLK_ENABLE();GPIO_InitTypeDef pin={0};
#if STEER_CAN_PB8_PB9
    __HAL_AFIO_REMAP_CAN1_2();
    pin.Pin=GPIO_PIN_8;pin.Mode=GPIO_MODE_INPUT;pin.Pull=GPIO_PULLUP;HAL_GPIO_Init(GPIOB,&pin);
    pin.Pin=GPIO_PIN_9;pin.Mode=GPIO_MODE_AF_PP;pin.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOB,&pin);
#else
    __HAL_AFIO_REMAP_CAN1_1();
    pin.Pin=GPIO_PIN_11;pin.Mode=GPIO_MODE_INPUT;pin.Pull=GPIO_PULLUP;HAL_GPIO_Init(GPIOA,&pin);
    pin.Pin=GPIO_PIN_12;pin.Mode=GPIO_MODE_AF_PP;pin.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOA,&pin);
#endif
    bus.Instance=CAN1;bus.Init.Prescaler=2;bus.Init.Mode=CAN_MODE_NORMAL;
    /* PCLK1=36 MHz / (2*(1+15+2)) = 1 Mbps, sample point 88.9%. */
    bus.Init.SyncJumpWidth=CAN_SJW_1TQ;bus.Init.TimeSeg1=CAN_BS1_15TQ;bus.Init.TimeSeg2=CAN_BS2_2TQ;
    bus.Init.AutoBusOff=DISABLE;bus.Init.AutoRetransmission=DISABLE;
    bus.Init.TransmitFifoPriority=ENABLE;require(HAL_CAN_Init(&bus));
    CAN_FilterTypeDef filter={0};filter.FilterBank=0;filter.FilterMode=CAN_FILTERMODE_IDMASK;
    filter.FilterScale=CAN_FILTERSCALE_32BIT;filter.FilterIdHigh=DM_MASTER_ID<<5;
    filter.FilterMaskIdHigh=0xFFE0;filter.FilterMaskIdLow=0x0006; /* STD DATA only */
    filter.FilterFIFOAssignment=CAN_RX_FIFO0;filter.FilterActivation=ENABLE;
    require(HAL_CAN_ConfigFilter(&bus,&filter));require(HAL_CAN_Start(&bus));can_started=true;
}
static bool tx_poll(uint32_t now)
{
    if(!tx_pending)return true;
    if(HAL_CAN_IsTxMessagePending(&bus,tx_mailbox)) {
        if(now-tx_sent_ms<=STEER_CAN_TX_MS)return true;
        (void)HAL_CAN_AbortTxRequest(&bus,tx_mailbox);tx_pending=false;++g_tx_failures;return false;
    }
    uint32_t flag=tx_mailbox==CAN_TX_MAILBOX0 ? CAN_FLAG_TXOK0 :
                  tx_mailbox==CAN_TX_MAILBOX1 ? CAN_FLAG_TXOK1 : CAN_FLAG_TXOK2;
    bool ok=__HAL_CAN_GET_FLAG(&bus,flag)!=RESET;
    tx_pending=false;if(!ok)++g_tx_failures;return ok;
}
static bool send_frame(uint32_t id,uint8_t data[8],uint32_t now)
{
    if(tx_pending || HAL_CAN_GetTxMailboxesFreeLevel(&bus)!=3U)return false;
    __HAL_CAN_CLEAR_FLAG(&bus,CAN_FLAG_RQCP0);__HAL_CAN_CLEAR_FLAG(&bus,CAN_FLAG_RQCP1);
    __HAL_CAN_CLEAR_FLAG(&bus,CAN_FLAG_RQCP2);
    CAN_TxHeaderTypeDef header={0};header.StdId=id;header.IDE=CAN_ID_STD;header.RTR=CAN_RTR_DATA;header.DLC=8;
    if(HAL_CAN_AddTxMessage(&bus,&header,data,&tx_mailbox)!=HAL_OK){++g_tx_failures;return false;}
    tx_pending=true;tx_sent_ms=now;return true;
}
static void stop_now(void)
{
    if(HAL_CAN_AbortTxRequest(&bus,CAN_TX_MAILBOX0|CAN_TX_MAILBOX1|CAN_TX_MAILBOX2)!=HAL_OK)++g_tx_failures;
    tx_pending=false;
    /* Do not let a queued ENABLE or nonzero torque survive STOP. Hardware may
     * finish an already-on-wire frame; repeated disables and timeout remain. */
    uint8_t data[8];dm_disable_frame(data);
    if(!send_frame(DM_CAN_ID,data,HAL_GetTick()))++g_tx_failures;
}
static uint8_t config_rid(void)
{
    switch(config_state) {
    case CONFIG_ID:return 8;case CONFIG_MASTER:return 7;case CONFIG_MODE:return 10;
    case CONFIG_P:return 21;case CONFIG_V:return 22;case CONFIG_T:return 23;
    case CONFIG_READ_TIMEOUT:return 9;default:return 255;
    }
}
static bool config_value_ok(uint32_t bits)
{
    float value;memcpy(&value,&bits,sizeof(value));
    switch(config_state) {
    case CONFIG_ID:return bits==DM_CAN_ID;
    case CONFIG_MASTER:return bits==DM_MASTER_ID;
    case CONFIG_MODE:return bits==1;
    case CONFIG_P:return isfinite(value)&&fabsf(value-DM_P_MAX)<0.0001f;
    case CONFIG_V:return isfinite(value)&&fabsf(value-DM_V_MAX)<0.0001f;
    case CONFIG_T:return isfinite(value)&&fabsf(value-DM_T_MAX)<0.0001f;
    case CONFIG_READ_TIMEOUT:return bits==DM_TIMEOUT_COUNTS;
    default:return false;
    }
}
static void config_advance(void)
{ config_state=(ConfigState)(config_state+1);config_pending=false;config_tries=0; }
static void receive_frames(uint32_t now)
{
    /* FIFO holds three frames. Bound the drain so a flooded bus cannot starve STOP. */
    for(unsigned i=0;i<3U && HAL_CAN_GetRxFifoFillLevel(&bus,CAN_RX_FIFO0)>0U;i++) {
        CAN_RxHeaderTypeDef header={0};uint8_t data[8]={0};
        if(HAL_CAN_GetRxMessage(&bus,CAN_RX_FIFO0,&header,data)!=HAL_OK){sample.bus_fault=true;break;}
        if(header.IDE!=CAN_ID_STD || header.RTR!=CAN_RTR_DATA || header.DLC!=8 || header.StdId!=DM_MASTER_ID) {
            ++g_rx_rejected;continue;
        }
        uint32_t bits;
        if(config_pending && dm_register_reply(data,config_rid(),&bits)) {
            if(config_value_ok(bits))config_advance();
            else {g_config_failed_rid=config_rid();g_config_value=bits;config_state=CONFIG_FAILED;}
            continue;
        }
        DmFeedback feedback;
        if(dm_feedback_decode(header.StdId,false,false,8,data,&feedback)) {
            sample.motor=feedback;sample.rx_ms=now;++sample.rx_seq;sample.rx_valid=true;
            g_disabled_confirmed=feedback.status==DM_DISABLED;
            if(config_pending && feedback.status==DM_DISABLED &&
               (config_state==CONFIG_DISABLE || config_state==CONFIG_QUERY))config_advance();
        } else ++g_rx_rejected;
    }
}
static void configure_motor(uint32_t now)
{
    if(config_state==CONFIG_READY)return;
    if(config_state==CONFIG_FAILED){stop_now();return;}
    if(tx_pending)return;
    if(config_pending && now-config_sent_ms<STEER_CAN_REQUEST_MS)return;
    if(config_tries>=3U){g_config_failed_rid=config_rid();config_state=CONFIG_FAILED;stop_now();return;}
    uint8_t data[8];uint32_t id=DM_REGISTER_ID;
    if(config_state==CONFIG_DISABLE){dm_disable_frame(data);id=DM_CAN_ID;}
    else if(config_state==CONFIG_QUERY)dm_query_frame(data);
    else if(config_state==CONFIG_WRITE_TIMEOUT)dm_timeout_write_frame(data);
    else dm_register_read_frame(config_rid(),data);
    if(send_frame(id,data,now)) {
        config_pending=true;config_sent_ms=now;++config_tries;
        /* Do not trust a write ACK: next stage reads the actual RAM value. */
        if(config_state==CONFIG_WRITE_TIMEOUT)config_advance();
    }
}
static void report(uint32_t now)
{
    static uint32_t last;
    if(now-last<STEER_UART_REPORT_MS)return;
    last=now;
    if(uart_busy){++g_uart_skipped;return;}
    /* T1 CSV: fixed units, board timestamp; asynchronous, never wait for USB.
     * At 115200 8N1 a 20 ms slot holds 230 bytes. Drop oversized records. */
    int n=snprintf(uart_buffer,sizeof(uart_buffer),
        "T1,%lu,%lu,%u,%u,%u,%.2f,%.3f,%.2f,%.2f,%.2f,%.2f,%.4f,%.3f,%.3f,%.3f,%lu,%lu,%lu,%lu,%lu,%u,%d,%u,%u,%u,%lu\r\n",
        (unsigned long)now,(unsigned long)report_seq,(unsigned)controller.state,
        (unsigned)controller.fault,(unsigned)config_state,
        (double)controller.alpha_deg,(double)controller.k,(double)controller.theta_deg,
        (double)controller.formula_deg,(double)controller.target_deg,(double)controller.actual_deg,
        (double)sample.motor.position,(double)sample.motor.velocity,
        (double)sample.motor.torque,(double)requested_torque,
        (unsigned long)(sample.rx_valid ? now-sample.rx_ms : UINT32_MAX),
        (unsigned long)acquisition_ms,(unsigned long)g_max_step_ms,
        (unsigned long)g_tx_failures,(unsigned long)g_uart_skipped,
        controller.zero_raw,controller.direction,(unsigned)sample.k3,(unsigned)sample.k4,
        (unsigned)((sample.inputs.handlebar_valid?1U:0U)|(sample.inputs.k_valid?2U:0U)|
                   (sample.inputs.theta_valid?4U:0U)|(sample.rx_valid?8U:0U)),
        (unsigned long)g_config_failed_rid);
    if(n<=0 || n>230 || n>=(int)sizeof(uart_buffer)){++g_uart_skipped;return;}
    uart_busy=true;
    if(HAL_UART_Transmit_IT(&uart,(uint8_t *)uart_buffer,(uint16_t)n)!=HAL_OK){uart_busy=false;++g_uart_skipped;}
}
static void step(uint32_t missed_events)
{
    uint32_t start=HAL_GetTick();
    ++report_seq;
    bool transport_ok=tx_poll(start);
    sample.bus_fault=!transport_ok || __HAL_CAN_GET_FLAG(&bus,CAN_FLAG_BOF)!=RESET ||
        __HAL_CAN_GET_FLAG(&bus,CAN_FLAG_FOV0)!=RESET;
    receive_frames(start);
    sample.k3=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_RESET;
    sample.k4=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9)==GPIO_PIN_RESET;
    if(sample.k4) {
        stop_now();config_state=CONFIG_DISABLE;config_pending=false;config_tries=0;
        g_config_failed_rid=255U;g_config_value=0;
        __HAL_CAN_CLEAR_FLAG(&bus,CAN_FLAG_FOV0);
    }
    if(missed_events>1U)steering_fault(&controller,FAULT_TIMING);
    /* Stop on key release before doing any potentially slow I2C work. */
    if(!sample.k3 && (controller.state==STEER_PRIME || controller.state==STEER_ENABLING || controller.state==STEER_ACTIVE))stop_now();
    uint32_t acquisition_start=HAL_GetTick();
    sample.inputs=read_inputs();sample.now_ms=HAL_GetTick();
    acquisition_ms=sample.now_ms-acquisition_start;
    sample.configured=config_state==CONFIG_READY;
    if(config_state==CONFIG_FAILED)steering_fault(&controller,FAULT_BUS);
    if(sample.now_ms-start>=STEER_PERIOD_MS)steering_fault(&controller,FAULT_TIMING);
    SteerCommand out=steering_tick(&controller,&sample);
    requested_torque=out.action==ACTION_TORQUE?out.torque_nm:0.0f;
    if(controller.state==STEER_FAULT || sample.k4)stop_now();
    else if(config_state!=CONFIG_READY)configure_motor(sample.now_ms);
    else {
        uint8_t data[8];uint32_t id=DM_CAN_ID;bool valid=true;
        switch(out.action) {
        case ACTION_DISABLE:stop_now();break;
        case ACTION_QUERY:dm_query_frame(data);id=DM_REGISTER_ID;break;
        case ACTION_ENABLE:g_disabled_confirmed=false;dm_enable_frame(data);break;
        case ACTION_NEUTRAL:valid=dm_torque_encode(0,data);break;
        case ACTION_TORQUE:valid=dm_torque_encode(out.torque_nm,data);break;
        default:valid=false;break;
        }
        if(out.action!=ACTION_DISABLE && (!valid || !send_frame(id,data,sample.now_ms))) {
            steering_fault(&controller,FAULT_BUS);stop_now();
        }
    }
    if(!sample.rx_valid || sample.now_ms-sample.rx_ms>STEER_RX_TIMEOUT_MS)g_disabled_confirmed=false;
    g_steering=controller;
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,(controller.state==STEER_ACTIVE ||
        ((sample.now_ms/(controller.state==STEER_FAULT?100U:500U))&1U)) ? GPIO_PIN_RESET:GPIO_PIN_SET);
    report(sample.now_ms);
    uint32_t elapsed=HAL_GetTick()-start;if(elapsed>g_max_step_ms)g_max_step_ms=elapsed;
    require(HAL_IWDG_Refresh(&watchdog));
}
int main(void)
{
    SCB->VTOR=FLASH_BASE;require(HAL_Init());clocks_init();gpio_init();uart_init();inputs_init();can_init();
    watchdog.Instance=IWDG;watchdog.Init.Prescaler=IWDG_PRESCALER_32;watchdog.Init.Reload=250;
    require(HAL_IWDG_Init(&watchdog));
    steering_init(&controller);
    /* A held/stuck K3 at reset never counts as a new confirmation. */
    controller.key_latched=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_RESET;
    uint32_t handled=tick_events;
    for(;;) {
        __disable_irq();uint32_t pending=tick_events-handled;
        if(pending==0U){__WFI();__enable_irq();continue;}
        handled=tick_events;__enable_irq();step(pending);
    }
}
void SysTick_Handler(void)
{ HAL_IncTick();if(HAL_GetTick()%STEER_PERIOD_MS==0U)++tick_events; }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&uart); }
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) { if(h==&uart)uart_busy=false; }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) { if(h==&uart)uart_busy=false; }
void HardFault_Handler(void) { fatal(); }
void MemManage_Handler(void) { fatal(); }
void BusFault_Handler(void) { fatal(); }
void UsageFault_Handler(void) { fatal(); }
