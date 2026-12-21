/* PC input telemetry only. No CAN init or motor command code is linked. */
#include "stm32f1xx_hal.h"
#include "inputs_math.h"
#include "steer_config.h"
#include <stdbool.h>
#include <stdint.h>
static I2C_HandleTypeDef sensor;
static ADC_HandleTypeDef adc;
static UART_HandleTypeDef uart;
static IWDG_HandleTypeDef watchdog;
static volatile uint32_t events;
static volatile bool uart_busy;
static uint8_t packet[22];
volatile InputsSample g_inputs;
volatile uint32_t g_input_seq, g_input_ms, g_uart_drops;
static void fatal(void) { __disable_irq(); for(;;) { __WFI(); } }
static void require(HAL_StatusTypeDef s) { if(s!=HAL_OK)fatal(); }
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

static void put16(unsigned at,uint16_t v) { packet[at]=(uint8_t)v;packet[at+1]=(uint8_t)(v>>8); }
static void put32(unsigned at,uint32_t v) { put16(at,(uint16_t)v);put16(at+2,(uint16_t)(v>>16)); }
static uint16_t crc16(const uint8_t *data,unsigned count)
{
    uint16_t crc=0xFFFF;
    for(unsigned i=0;i<count;i++) {
        crc^=(uint16_t)data[i]<<8;
        for(unsigned b=0;b<8;b++)crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);
    }
    return crc;
}
static void step(uint32_t pending)
{
    uint32_t start=HAL_GetTick();
    InputsSample in=read_inputs();
    uint8_t keys=(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_RESET?1U:0U)|
                 (HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9)==GPIO_PIN_RESET?2U:0U);
    g_inputs=in;g_input_ms=HAL_GetTick();++g_input_seq;
    if(!uart_busy) {
        packet[0]=0xB1;packet[1]=0xC4;packet[2]=1;
        packet[3]=(in.handlebar_valid?1U:0U)|(in.k_valid?2U:0U)|(in.theta_valid?4U:0U)|
                  ((pending!=1U || g_input_ms-start>=STEER_PERIOD_MS)?8U:0U);
        put32(4,g_input_seq);put32(8,g_input_ms);
        put16(12,in.handlebar_raw);put16(14,in.k_raw);put16(16,in.theta_raw);
        packet[18]=keys;packet[19]=0;put16(20,crc16(packet,20));
        uart_busy=true;
        if(HAL_UART_Transmit_IT(&uart,packet,sizeof(packet))!=HAL_OK){uart_busy=false;++g_uart_drops;}
    } else ++g_uart_drops;
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,((g_input_ms/500U)&1U)?GPIO_PIN_SET:GPIO_PIN_RESET);
    require(HAL_IWDG_Refresh(&watchdog));
}
int main(void)
{
    SCB->VTOR=FLASH_BASE;require(HAL_Init());clocks_init();gpio_init();uart_init();inputs_init();
    watchdog.Instance=IWDG;watchdog.Init.Prescaler=IWDG_PRESCALER_32;watchdog.Init.Reload=250;
    require(HAL_IWDG_Init(&watchdog));
    uint32_t handled=events;
    for(;;) {
        __disable_irq();uint32_t pending=events-handled;
        if(!pending){__WFI();__enable_irq();continue;}
        handled=events;__enable_irq();step(pending);
    }
}
void SysTick_Handler(void) { HAL_IncTick();if(HAL_GetTick()%STEER_PERIOD_MS==0U)++events; }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&uart); }
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) { if(h==&uart)uart_busy=false; }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) { if(h==&uart)uart_busy=false; }
void HardFault_Handler(void) { fatal(); }
void MemManage_Handler(void) { fatal(); }
void BusFault_Handler(void) { fatal(); }
void UsageFault_Handler(void) { fatal(); }
