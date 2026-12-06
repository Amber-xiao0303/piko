/**
 * bsp_spl.c - STM32F103C8 + 标准外设库(SPL) 硬件实现
 *
 * 引脚分配见 app/robot_config.h 顶部的表。
 */
#include "bsp.h"

#include "stm32f10x.h"
#include "robot_config.h"

#include <string.h>

/* ==================== 内部状态 ==================== */
static volatile uint32_t s_ms;
static volatile uint16_t s_enc_prev[2];

static volatile uint8_t  s_sonar_edge;     /* 0 等上升沿, 1 已计上升沿 */
static volatile uint32_t s_sonar_rise_cyc;
static volatile uint32_t s_sonar_width_us;
static volatile uint8_t  s_sonar_ready;

static uint16_t s_adc_dma[4];              /* IN4 IN5 IN8 IN9 */

static uint8_t  s_rx_buf[128];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

/* MPU6050 是否在线: 0xFF 未探测, 1 在线, 0 不在线 */
static uint8_t  s_imu_state = 0xFFu;

static const uint16_t k_servo_min = 500u;   /* 0.5 ms */
static const uint16_t k_servo_max = 2500u;  /* 2.5 ms */

/* ==================== 小工具 ==================== */
static float absf_local(float v)
{
    return (v < 0.0f) ? -v : v;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    uint32_t guard = ticks * 4u + 1000u;   /* DWT 不计数时也能退出 */

    while ((DWT->CYCCNT - start) < ticks) {
        if (--guard == 0u) {
            break;
        }
    }
}

/* 纯循环延时, 不依赖任何外设, 用于初始化早期的心跳指示 */
static void delay_loops(uint32_t n)
{
    volatile uint32_t i;
    for (i = 0; i < n; i++) {
        __NOP();
    }
}

/* 等待 I2C 总线空闲, 带超时; 返回 0 表示空闲 */
static int i2c_wait_not_busy(void)
{
    uint32_t guard = 200000u;

    while (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) != RESET) {
        if (--guard == 0u) {
            return -1;
        }
    }
    return 0;
}

/* ==================== SysTick ==================== */
void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t bsp_millis(void)
{
    return s_ms;
}

/* ==================== GPIO ==================== */
static void gpio_init_all(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    /* 释放 PA15 / PB3 / PB4, 保留 SWD */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* --- 输出: 电机方向 PB12..PB15 --- */
    gpio.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);

    /* --- 输出: 车灯 PA2 / 心跳 PC13 / 超声 Trig PB5 --- */
    gpio.GPIO_Pin = GPIO_Pin_2;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_5;
    GPIO_Init(GPIOB, &gpio);

    /* --- 输入: 下视 PA15/PB3/PB4/PB10/PB11, 避障 PA12, 车尾 PA3 --- */
    gpio.GPIO_Pin  = GPIO_Pin_3 | GPIO_Pin_12;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_15;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_Init(GPIOB, &gpio);

    /* --- 编码器 PA0/PA1, PA6/PA7, 上拉 --- */
    gpio.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    /* --- 模拟输入 PA4/PA5, PB0/PB1 --- */
    gpio.GPIO_Pin  = GPIO_Pin_4 | GPIO_Pin_5;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &gpio);

    /* --- PWM/AF: PA8, PA11 (TIM1), PB8 (TIM4) --- */
    gpio.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_11;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_8;
    GPIO_Init(GPIOB, &gpio);

    /* --- USART1 PA9 TX / PA10 RX --- */
    gpio.GPIO_Pin  = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* --- I2C1 PB6/PB7 开漏 --- */
    gpio.GPIO_Pin  = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, &gpio);
}

/* ==================== TIM1: 电机 PWM 20 kHz ==================== */
static void tim1_pwm_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = 0;
    tb.TIM_Period        = 3599;      /* 72MHz / 3600 = 20 kHz */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM1, &oc);           /* PA8  -> PWMA */
    TIM_OC4Init(TIM1, &oc);           /* PA11 -> PWMB */

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/* ==================== TIM2 / TIM3: 编码器 ==================== */
static void tim2_encoder_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef       ic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = 0;
    tb.TIM_Period        = 65535;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_ICStructInit(&ic);
    ic.TIM_Channel     = TIM_Channel_1;
    ic.TIM_ICFilter    = 6;
    TIM_ICInit(TIM2, &ic);
    ic.TIM_Channel     = TIM_Channel_2;
    TIM_ICInit(TIM2, &ic);

    TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);
}

static void tim3_encoder_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef       ic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = 0;
    tb.TIM_Period        = 65535;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_ICStructInit(&ic);
    ic.TIM_Channel     = TIM_Channel_1;
    ic.TIM_ICFilter    = 6;
    TIM_ICInit(TIM3, &ic);
    ic.TIM_Channel     = TIM_Channel_2;
    TIM_ICInit(TIM3, &ic);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIM3, 0);
    TIM_Cmd(TIM3, ENABLE);
}

/* ==================== TIM4: 舵机 50 Hz ==================== */
static void tim4_servo_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = 71;        /* 72MHz / 72 = 1 MHz */
    tb.TIM_Period        = 19999;     /* 20 ms -> 50 Hz */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 1500;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC3Init(TIM4, &oc);

    TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM4, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

/* ==================== USART1 ==================== */
static void usart1_init(void)
{
    USART_InitTypeDef  usart;
    NVIC_InitTypeDef   nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    USART_StructInit(&usart);
    usart.USART_BaudRate            = 115200;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t b = (uint8_t)USART_ReceiveData(USART1);
        uint16_t next = (uint16_t)((s_rx_head + 1u) % sizeof(s_rx_buf));
        if (next != s_rx_tail) {
            s_rx_buf[s_rx_head] = b;
            s_rx_head = next;
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

int bsp_uart_read(uint8_t *b)
{
    if (b == 0 || s_rx_head == s_rx_tail) {
        return 0;
    }
    *b = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % sizeof(s_rx_buf));
    return 1;
}

void bsp_uart_write(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (buf == 0) {
        return;
    }
    for (i = 0; i < len; i++) {
        uint32_t guard = 200000u;

        while ((USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) &&
               (--guard != 0u)) {
            ;
        }
        if (guard == 0u) {
            break;
        }
        USART_SendData(USART1, buf[i]);
    }
}

/* ==================== ADC1 + DMA ==================== */
static void adc1_dma_init(void)
{
    ADC_InitTypeDef adc;
    DMA_InitTypeDef dma;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);          /* 72/6 = 12 MHz */

    DMA_DeInit(DMA1_Channel1);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)s_adc_dma;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = 4;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);
    DMA_Cmd(DMA1_Channel1, ENABLE);

    ADC_StructInit(&adc);
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = ENABLE;
    adc.ADC_ContinuousConvMode = ENABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 4;
    ADC_Init(ADC1, &adc);

    ADC_RegularChannelConfig(ADC1, ADC_Channel_4, 1, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_5, 2, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 3, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_9, 4, ADC_SampleTime_239Cycles5);

    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    {
        uint32_t guard = 100000u;

        ADC_ResetCalibration(ADC1);
        while ((ADC_GetResetCalibrationStatus(ADC1) == SET) && (--guard != 0u)) {
            ;
        }
        guard = 100000u;
        ADC_StartCalibration(ADC1);
        while ((ADC_GetCalibrationStatus(ADC1) == SET) && (--guard != 0u)) {
            ;
        }
    }

    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

/* ==================== I2C1 + MPU6050 ==================== */
static void i2c1_init(void)
{
    I2C_InitTypeDef i2c;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);

    I2C_DeInit(I2C1);
    i2c.I2C_Mode                = I2C_Mode_I2C;
    i2c.I2C_DutyCycle           = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1         = 0x00;
    i2c.I2C_Ack                 = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed          = 400000;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);
}

static int i2c_wait_event(uint32_t event)
{
    uint32_t guard = 100000u;

    while (I2C_CheckEvent(I2C1, event) == ERROR) {
        if (--guard == 0u) {
            return -1;
        }
    }
    return 0;
}

static int mpu_write_reg(uint8_t reg, uint8_t val)
{
    if (i2c_wait_not_busy() != 0) {
        return -1;
    }
    I2C_GenerateSTART(I2C1, ENABLE);
    if (i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT) != 0) {
        return -1;
    }
    I2C_Send7bitAddress(I2C1, (0x68u << 1), I2C_Direction_Transmitter);
    if (i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) != 0) {
        return -1;
    }
    I2C_SendData(I2C1, reg);
    if (i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED) != 0) {
        return -1;
    }
    I2C_SendData(I2C1, val);
    if (i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED) != 0) {
        return -1;
    }
    I2C_GenerateSTOP(I2C1, ENABLE);
    return 0;
}

static int mpu_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    if (i2c_wait_not_busy() != 0) {
        return -1;
    }
    I2C_GenerateSTART(I2C1, ENABLE);
    if (i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT) != 0) {
        return -1;
    }
    I2C_Send7bitAddress(I2C1, (0x68u << 1), I2C_Direction_Transmitter);
    if (i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) != 0) {
        return -1;
    }
    I2C_SendData(I2C1, reg);
    if (i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED) != 0) {
        return -1;
    }

    I2C_GenerateSTART(I2C1, ENABLE);
    if (i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT) != 0) {
        return -1;
    }
    I2C_Send7bitAddress(I2C1, (0x68u << 1), I2C_Direction_Receiver);
    if (i2c_wait_event(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED) != 0) {
        return -1;
    }

    for (i = 0; i < len; i++) {
        if (i == (uint8_t)(len - 1u)) {
            I2C_AcknowledgeConfig(I2C1, DISABLE);
            I2C_GenerateSTOP(I2C1, ENABLE);
        }
        if (i2c_wait_event(I2C_EVENT_MASTER_BYTE_RECEIVED) != 0) {
            return -1;
        }
        buf[i] = I2C_ReceiveData(I2C1);
    }

    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return 0;
}

/* ==================== 超声波 PB5 / PB9 EXTI ==================== */
static void sonar_init(void)
{
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;      /* Echo 默认低 */
    GPIO_Init(GPIOB, &gpio);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource9);

    EXTI_StructInit(&exti);
    exti.EXTI_Line    = EXTI_Line9;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    nvic.NVIC_IRQChannel                   = EXTI9_5_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line9) != RESET) {
        uint32_t now = DWT->CYCCNT;

        if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) != RESET) {
            /* 上升沿: 开始计时 */
            s_sonar_rise_cyc = now;
            s_sonar_edge     = 1u;
        } else if (s_sonar_edge != 0u) {
            /* 下降沿: 结束计时 */
            uint32_t diff = now - s_sonar_rise_cyc;
            s_sonar_width_us = diff / (SystemCoreClock / 1000000u);
            s_sonar_ready    = 1u;
            s_sonar_edge     = 0u;
        }
        EXTI_ClearITPendingBit(EXTI_Line9);
    }
}

/* ==================== 对外的硬件接口 ==================== */
void bsp_init(void)
{
    memset(s_rx_buf, 0, sizeof(s_rx_buf));
    s_rx_head = 0;
    s_rx_tail = 0;
    s_ms      = 0;
    s_sonar_edge  = 0;
    s_sonar_ready = 0;

    /* DWT 周期计数器, 用于微秒级计时 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* 先把 1 ms 时基跑起来, 后面任何模块都能用 bsp_millis() */
    (void)SysTick_Config(SystemCoreClock / 1000u);

    gpio_init_all();

    /* 开机指示: PC13 快闪 3 次, 表示程序已经跑到 bsp_init() */
    {
        uint8_t i;
        for (i = 0; i < 3u; i++) {
            GPIO_ResetBits(GPIOC, GPIO_Pin_13);
            delay_loops(1500000u);
            GPIO_SetBits(GPIOC, GPIO_Pin_13);
            delay_loops(1500000u);
        }
    }

    /*
     * 时钟检查: HSE 8MHz 经 PLL×9 应该得到 72 MHz。
     * 如果晶振没起振, SystemInit() 会退回 8MHz HSI, 这时
     * PWM 频率和舵机周期全错, 不能带着跑电机, 直接进报警循环。
     */
    if (!bsp_clock_ok()) {
        bsp_clock_alarm();     /* 不返回 */
    }

    tim1_pwm_init();
    tim2_encoder_init();
    tim3_encoder_init();
    tim4_servo_init();
    usart1_init();
    adc1_dma_init();
    i2c1_init();
    sonar_init();

    /* MPU6050 唤醒 + 量程; 不在线就标记一下, 之后每次读直接返回, 不拖慢 10 ms 循环 */
    if (mpu_write_reg(0x6B, 0x00) == 0) {      /* PWR_MGMT_1: 解除睡眠 */
        (void)mpu_write_reg(0x1C, 0x00);       /* ACCEL_CONFIG: ±2 g */
        (void)mpu_write_reg(0x1B, 0x00);       /* GYRO_CONFIG: ±250 dps */
        s_imu_state = 1u;
    } else {
        s_imu_state = 0u;
    }

    bsp_servo_set_x10(900);
    bsp_motor_stop();
}

void bsp_motor_set(float left, float right)
{
    uint16_t pwma;
    uint16_t pwmb;

    /* 左电机 PB12/PB13 */
    if (left >= 0.0f) {
        GPIO_SetBits(GPIOB, GPIO_Pin_12);
        GPIO_ResetBits(GPIOB, GPIO_Pin_13);
    } else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12);
        GPIO_SetBits(GPIOB, GPIO_Pin_13);
    }

    /* 右电机 PB14/PB15 */
    if (right >= 0.0f) {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);
    } else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
        GPIO_SetBits(GPIOB, GPIO_Pin_15);
    }

    pwma = (uint16_t)(absf_local(left)  * 3599.0f);
    pwmb = (uint16_t)(absf_local(right) * 3599.0f);
    if (pwma > 3599u) { pwma = 3599u; }
    if (pwmb > 3599u) { pwmb = 3599u; }

    TIM_SetCompare1(TIM1, pwma);
    TIM_SetCompare4(TIM1, pwmb);
}

void bsp_motor_stop(void)
{
    TIM_SetCompare1(TIM1, 0);
    TIM_SetCompare4(TIM1, 0);
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
}

void bsp_motor_brake(void)
{
    /* TB6612: IN1=IN2=1 短路刹车 */
    TIM_SetCompare1(TIM1, 0);
    TIM_SetCompare4(TIM1, 0);
    GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
}

int32_t bsp_encoder_delta(uint8_t which)
{
    uint16_t now;
    int16_t  diff;

    if (which == 0u) {
        now = (uint16_t)TIM_GetCounter(TIM2);
    } else {
        now = (uint16_t)TIM_GetCounter(TIM3);
    }

    diff = (int16_t)(now - s_enc_prev[which]);
    s_enc_prev[which] = now;
    return (int32_t)diff;
}

void bsp_servo_set_x10(uint16_t deg_x10)
{
    uint32_t pulse;

    /* 软件限位: 30.0 .. 150.0 度 */
    if (deg_x10 < 300u) {
        deg_x10 = 300u;
    }
    if (deg_x10 > 1500u) {
        deg_x10 = 1500u;
    }

    /*
     * 脉宽映射: 0..180 度 对应 k_servo_min..k_servo_max (500..2500us)
     * deg_x10 单位是 0.1 度, 所以 0..180 度 = 0..1800
     */
    pulse = k_servo_min
          + ((uint32_t)(k_servo_max - k_servo_min) * (uint32_t)deg_x10) / 1800u;

    TIM_SetCompare3(TIM4, (uint16_t)pulse);
}

void bsp_sonar_trigger(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_5);
    delay_us(12u);
    GPIO_ResetBits(GPIOB, GPIO_Pin_5);
}

uint16_t bsp_sonar_read_mm(void)
{
    uint32_t width;

    if (s_sonar_ready == 0u) {
        return 0u;
    }
    s_sonar_ready = 0u;
    width = s_sonar_width_us;

    /* 距离 mm = 脉宽(us) * 0.343 / 2 */
    return (uint16_t)((width * 343u) / 2000u);
}

bsp_io_t bsp_read_io(void)
{
    bsp_io_t io;
    uint8_t  bits = 0u;

    /* 下视 5 路: 白底输出低, 这里取反 -> 1 = 看到桌面 */
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == RESET) { bits |= 0x01u; }
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3)  == RESET) { bits |= 0x02u; }
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4)  == RESET) { bits |= 0x04u; }
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_10) == RESET) { bits |= 0x08u; }
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11) == RESET) { bits |= 0x10u; }

    io.ir_bits    = bits;
    io.obstacle   = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_12) == RESET) ? 1u : 0u;
    io.rear_table = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3)  == RESET) ? 1u : 0u;
    return io;
}

uint16_t bsp_adc_light(void)
{
    return s_adc_dma[0];
}

uint16_t bsp_adc_temp(void)
{
    return s_adc_dma[1];
}

uint16_t bsp_adc_batt_mv(void)
{
    float adc = (float)s_adc_dma[2];
    float v_at_pin = adc * (float)ADC_VREF_MV / (float)ADC_FULL_SCALE;
    float ratio = (BATT_DIV_R_TOP_OHM + BATT_DIV_R_BOT_OHM) / BATT_DIV_R_BOT_OHM;
    return (uint16_t)(v_at_pin * ratio);
}

int bsp_imu_read(float *ax, float *ay, float *az,
                 float *gx, float *gy, float *gz)
{
    uint8_t  raw[14];
    int16_t  a[3];
    int16_t  g[3];

    if (s_imu_state == 0u) {
        return -1;
    }

    if (mpu_read_regs(0x3B, raw, 14) != 0) {
        s_imu_state = 0u;
        return -1;
    }

    a[0] = (int16_t)(((uint16_t)raw[0]  << 8) | raw[1]);
    a[1] = (int16_t)(((uint16_t)raw[2]  << 8) | raw[3]);
    a[2] = (int16_t)(((uint16_t)raw[4]  << 8) | raw[5]);
    g[0] = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
    g[1] = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
    g[2] = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

    if (ax) { *ax = (float)a[0] / 16384.0f; }
    if (ay) { *ay = (float)a[1] / 16384.0f; }
    if (az) { *az = (float)a[2] / 16384.0f; }
    if (gx) { *gx = (float)g[0] / 131.0f; }
    if (gy) { *gy = (float)g[1] / 131.0f; }
    if (gz) { *gz = (float)g[2] / 131.0f; }

    return 0;
}

void bsp_led(uint8_t on)
{
    if (on) {
        GPIO_ResetBits(GPIOA, GPIO_Pin_2);
    } else {
        GPIO_SetBits(GPIOA, GPIO_Pin_2);
    }
}

void bsp_heartbeat_toggle(void)
{
    static uint8_t state = 0u;

    state = (uint8_t)(state ^ 1u);
    bsp_heartbeat_set(state);
}

/* on=1 点亮(PC13 低电平), on=0 熄灭 */
void bsp_heartbeat_set(uint8_t on)
{
    if (on) {
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
    } else {
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
    }
}

int bsp_clock_ok(void)
{
    return (SystemCoreClock >= 70000000u) ? 1 : 0;
}

void bsp_clock_alarm(void)
{
    uint8_t i;

    for (;;) {
        /* 快闪 10 次: 提示时钟异常 */
        for (i = 0u; i < 10u; i++) {
            GPIO_ResetBits(GPIOC, GPIO_Pin_13);
            delay_loops(600000u);
            GPIO_SetBits(GPIOC, GPIO_Pin_13);
            delay_loops(600000u);
        }

        /* 然后每 2 秒长闪一次, 停在这里不再跑电机 */
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
        delay_loops(3000000u);
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
        delay_loops(3000000u);
    }
}
