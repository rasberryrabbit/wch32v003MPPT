/*********************************************************************************
 * main.c - 12F683MPPT CH32V003 포팅
 *
 * 원작: rasberryrabbit 12F683MPPT (mikroPascal, 2015-2019)
 *       https://github.com/rasberryrabbit/12F683MPPT
 *       라이선스: GPL-2.0 (또는 MPL 1.1 이후 버전) - 원작 라이선스 유지
 *
 * 포팅 대상: WCH CH32V003F4P6 (TSSOP20) / 공식 SPL 표준주변장치 라이브러리
 *
 * [알고리즘] 태양전지 P-V 곡선의 최대전력점을 Perturb & Observe 방식으로
 *            추적하는 벅 컨버터 MPPT. 원본 로직(상수, 데드밴드, LED 표시,
 *            저전류 수렴, 스위치 토글)을 그대로 유지.
 *            (원작 네트리스트 확인: 패널→D6→Q2 하이사이드 스위치→D1→L1→배터리,
 *             프리휠 D2, Q1=야간 역방전 차단 겸 전류센싱 션트)
 *
 * [핀 매핑]  mppt_config.h 참조
 *   PD3(AIN4)=전류, PD5(AIN5)=전압, PD2(TIM1_CH1)=30kHz 액티브-로우 PWM,
 *   PD6=버튼(내부 풀업), PC1=LED
 *
 * [시스템 클럭] 내부 HSI 24MHz × 2 = 48MHz (크리스털 불필요)
 *********************************************************************************/

#include "ch32v00x.h"
#include "mppt_config.h"
#include <stdint.h>

/*********************************************************************************
 * 변수 (원본 12F683MPPT.mpas와 동일한 역할)
 *********************************************************************************/
static volatile uint16_t TICK_1000 = 0;   /* 1ms 틱 카운터 (원본 TMR1 인터럽트) */
static uint8_t  LED1 = 0;                 /* LED 상태 */
static uint16_t LED1_tm;                  /* LED 점멸 주기 [ms] */
static uint16_t prevtime, powertime, watchdog;
static uint16_t adc_vol, adc_cur, raw_vol;
static uint32_t power_prev, power_curr, dead_band, bandtemp;
static uint8_t  i, cPWM, deadband_lvl;
static uint8_t  flag_inc;                 /* 원본 boolean */
static uint16_t vtmp, ctmp;

/*********************************************************************************
 * 지연 함수 (EVT debug.c의 SysTick 기반 구현, USART/printf 의존성 제거)
 *********************************************************************************/
static uint8_t  p_us = 0;
static uint16_t p_ms = 0;

void Delay_Init(void)
{
    p_us = SystemCoreClock / 8000000;
    p_ms = (uint16_t)p_us * 1000;
}

void Delay_Us(uint32_t n)
{
    uint32_t i;

    SysTick->SR &= ~(1 << 0);
    i = (uint32_t)n * p_us;

    SysTick->CMP = i;
    SysTick->CNT = 0;
    SysTick->CTLR |= (1 << 0);

    while((SysTick->SR & (1 << 0)) != (1 << 0));
    SysTick->CTLR &= ~(1 << 0);
}

void Delay_Ms(uint32_t n)
{
    uint32_t i;

    SysTick->SR &= ~(1 << 0);
    i = (uint32_t)n * p_ms;

    SysTick->CMP = i;
    SysTick->CNT = 0;
    SysTick->CTLR |= (1 << 0);

    while((SysTick->SR & (1 << 0)) != (1 << 0));
    SysTick->CTLR &= ~(1 << 0);
}

/*********************************************************************************
 * 저수준 헬퍼
 *********************************************************************************/

/* SetPWM(val) - 원본: CCPR1L:=val shr 1, DC1B1:=val.0 (듀티 0..PWM_MAX)
 * CH32V003: TIM1_CH1CVR = val × MPPT_PWM_DUTY_SCALE (preload로 주기 경계 반영) */
static void SetPWM(uint8_t val)
{
    TIM_SetCompare1(TIM1, (uint16_t)(val * MPPT_PWM_DUTY_SCALE));
}

/* GetPWM() - 원본: CCPR1L shl 1 | DC1B1
 * CCR은 항상 MPPT_PWM_DUTY_SCALE의 배수 → 나눗셈 무손실 */
static uint8_t GetPWM(void)
{
    return (uint8_t)(TIM_GetCapture1(TIM1) / MPPT_PWM_DUTY_SCALE);
}

/* tick_diff(a, b) - 16비트 랩어라운드 차 (원본과 동일한 수식) */
static uint16_t tick_diff(uint16_t a, uint16_t b)
{
    if(a < b)
        return (uint16_t)(a + (65535u - b) + 1);
    return (uint16_t)(a - b);
}

static void LED_Write(uint8_t on)
{
    GPIO_WriteBit(MPPT_LED_GPIO, MPPT_LED_PIN, on ? Bit_SET : Bit_RESET);
}

/* 버튼: 눌림 = 0 (원본 Write_OPAMP = GP3, R16 풀업 + SW1) */
static uint8_t Button_Pressed(void)
{
    return (GPIO_ReadInputDataBit(MPPT_BTN_GPIO, MPPT_BTN_PIN) == Bit_RESET);
}

/*********************************************************************************
 * ADC (원본 ADC_Read(cur_port / vol_port) 대체)
 *********************************************************************************/
static uint16_t ADC_Read(uint8_t ch)
{
    ADC_RegularChannelConfig(ADC1, ch, 1, MPPT_ADC_SAMPLETIME);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);      /* DR 읽기로 EOC 자동 클리어 */
}

static void ADC_Function_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    ADC_InitTypeDef  ADC_InitStructure = {0};

    RCC_APB2PeriphClockCmd(MPPT_ADC_GPIO_RCC | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div4);          /* 48MHz/4 = 12MHz (최대 24MHz) */

    /* 전류(PD3/AIN4), 전압(PD5/AIN5) 입력: 아날로그 모드 */
    GPIO_InitStructure.GPIO_Pin = MPPT_ADC_CUR_PIN | MPPT_ADC_VOL_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(MPPT_ADC_GPIO, &GPIO_InitStructure);

    ADC_DeInit(ADC1);
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    /* ADC 캘리브레이션 (ADON=1 후 2 ADC클럭 이상 경과 필요) */
    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));
}

/*********************************************************************************
 * PWM (원본 TMR2/CCP1은 10kHz, 요청으로 30kHz 상향(20~50kHz 범위) /
 *      듀티 200단계는 원본 그대로 유지, 액티브-로우)
 *********************************************************************************/
static void PWM_Init(void)
{
    GPIO_InitTypeDef          GPIO_InitStructure = {0};
    TIM_OCInitTypeDef         TIM_OCInitStructure = {0};
    TIM_TimeBaseInitTypeDef   TIM_TimeBaseInitStructure = {0};

    RCC_APB2PeriphClockCmd(MPPT_PWM_GPIO_RCC | RCC_APB2Periph_TIM1, ENABLE);

    /* 48MHz/(0+1)=48MHz tick, (1599+1)=1600 tick → 30kHz, 듀티 LSB 166.7ns */
    TIM_TimeBaseInitStructure.TIM_Period = MPPT_PWM_ARR;
    TIM_TimeBaseInitStructure.TIM_Prescaler = MPPT_PWM_PSC;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    /* 원본 CCP1CON=%00001111 → P1A 액티브-로우: 듀티 구간에 LOW 출력 */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = PWM_MIN * MPPT_PWM_DUTY_SCALE;   /* CCR 단위 */
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_Low;
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    /* 듀티 이중 버퍼: 주기 경계에서 반영 (원본 CCPR1L 버퍼링과 동일) */
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    /* 원본 순서 유지: TRISIO2=1 상태에서 SetPWM(PWM_MIN) 후 TRISIO2=0
     * → 기동 직후부터 부트스트랩 충전용으로 대부분 HIGH 출력 */
    SetPWM(PWM_MIN);
    GPIO_InitStructure.GPIO_Pin = MPPT_PWM_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(MPPT_PWM_GPIO, &GPIO_InitStructure);

    TIM_CtrlPWMOutputs(TIM1, ENABLE);          /* 고급 타이머 MOE 설정 */
    TIM_Cmd(TIM1, ENABLE);
}

/*********************************************************************************
 * 버튼 / LED
 *********************************************************************************/
static void Button_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(MPPT_BTN_GPIO_RCC, ENABLE);
    GPIO_InitStructure.GPIO_Pin = MPPT_BTN_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   /* 내부 풀업(원본 외부 R16 대체) */
    GPIO_Init(MPPT_BTN_GPIO, &GPIO_InitStructure);
}

static void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(MPPT_LED_GPIO_RCC, ENABLE);
    GPIO_InitStructure.GPIO_Pin = MPPT_LED_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(MPPT_LED_GPIO, &GPIO_InitStructure);
    LED_Write(0);
}

/*********************************************************************************
 * 워치독 (원본 ClrWDT 대체: IWDT, LSI 128kHz/256, reload 0xFFF ≒ 8.19s)
 *********************************************************************************/
static void WDT_Init(void)
{
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(MPPT_IWDT_PRESCALER);
    IWDG_SetReload(MPPT_IWDT_RELOAD);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

static void WDT_Feed(void)
{
    IWDG_ReloadCounter();
}

/*********************************************************************************
 * EEPROM 에뮬레이션 (원본 EEPROM_Read/Write 대체)
 *
 * CH32V003은 EEPROM이 없으므로 플래시 마지막 페이지를 1바이트 저장소로 사용.
 * - 읽기: 페이지 첫 바이트 직접 읽기 (초기값 0xFF → 기본값 0x1F 사용)
 * - 쓰기: 페이지 삭제 후 0xFFFFFF00|value 워드 프로그래밍 (byte0 = value)
 *********************************************************************************/
static uint8_t EEPROM_Read(uint16_t addr)
{
    (void)addr;
    return *(volatile uint8_t *)EEPROM_PAGE_ADDR;
}

static void EEPROM_Write(uint16_t addr, uint8_t val)
{
    (void)addr;
    FLASH_Unlock();
    if(FLASH_ErasePage(EEPROM_PAGE_ADDR) == FLASH_COMPLETE)
    {
        FLASH_ProgramWord(EEPROM_PAGE_ADDR, 0xFFFFFF00ul | (uint32_t)val);
    }
    FLASH_Lock();
}

/*********************************************************************************
 * 1ms 시스템 틱 (원본 TMR1 1ms 인터럽트 대체: TICK_1000 증가)
 *********************************************************************************/
/* 인터럽트 핸들러 속성
 * - 기본값: WCH GCC(MRS)의 "WCH-Interrupt-fast" (하드웨어 프로로그 + 중첩 지원)
 * - vanilla GCC(xpack 등)로 빌드할 때는 Makefile에서 MPPT_NO_WCH_GCC를 정의하면
 *   표준 "machine" 속성 사용 (mret 자동 생성) */
#if defined(MPPT_NO_WCH_GCC)
#define MPPT_ISR_ATTR  __attribute__((interrupt("machine")))
#else
#define MPPT_ISR_ATTR  __attribute__((interrupt("WCH-Interrupt-fast")))
#endif

void TIM2_IRQHandler(void) MPPT_ISR_ATTR;

void TIM2_IRQHandler(void)
{
    TIM_ClearITPendingBit(TIM2, TIM_FLAG_Update);
    TICK_1000++;
}

static void Tick_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    NVIC_InitTypeDef        NVIC_InitStructure = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 48MHz/(47+1)=1MHz, (999+1)=1000 → 1kHz 업데이트 인터럽트 */
    TIM_TimeBaseInitStructure.TIM_Period = MPPT_TICK_ARR;
    TIM_TimeBaseInitStructure.TIM_Prescaler = MPPT_TICK_PSC;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM2, ENABLE);                     /* 원본 TMR1ON */
}

/*********************************************************************************
 * 메인
 *********************************************************************************/
int main(void)
{
    /* ---- 원본 초기화 순서 유지 (12F683MPPT.mpas 99~183행) ---- */

    (void)i;      /* ADC_LOOP 미사용 시 미참조 변수 (원본 변수 유지) */
    (void)ctmp;

    Delay_Init();
    SystemCoreClockUpdate();

    LED_Init();
    LED1 = 0;
    LED1_tm = 200;
    TICK_1000 = 0;

    ADC_Function_Init();                       /* CMCON0/ANSEL/TRISIO 대체 */
    PWM_Init();                                /* TMR2/CCP1 + "Charging Bootstrap" */
    Button_Init();

    WDT_Init();                                /* ClrWDT 대체 */

    Delay_Ms(100);
    Delay_Ms(100);                             /* 원본 Delay_100ms ×2 */
    WDT_Feed();

#if defined(DEADBAND_SWITCH)
    deadband_lvl = EEPROM_Read(0);
    if(deadband_lvl == 0xFF)
        deadband_lvl = 0x1F;
    /* 부팅 시 스위치 눌림: 데드밴드 0.53% | 0.56% 토글 + EEPROM 저장 */
    if(Button_Pressed())
    {
        deadband_lvl = (uint8_t)(~deadband_lvl);
        EEPROM_Write(0, deadband_lvl);
        Delay_Ms(100);
        LED1 = 1;
        LED_Write(LED1);
        Delay_Ms(700);
        LED1 = 0;
        LED_Write(LED1);
    }
    WDT_Feed();
#endif

    adc_vol = 0;
    adc_cur = 0;
    power_curr = 0;

    Tick_Init();                               /* TMR1 설정 + GIE + TMR1ON 대체 */

    SetPWM(PWM_START);
    flag_inc = 1;

    powertime = 0;
    prevtime = 0;

    /* starting LED (기동 표시: 300ms 간격 2회 깜빡) */
    Delay_Ms(300);
    LED1 = 1;
    LED_Write(LED1);
    Delay_Ms(300);
    LED1 = 0;
    LED_Write(LED1);
    WDT_Feed();
    watchdog = 0;

    /* ---- 메인 루프 (원본 185~310행과 1:1 대응) ---- */
    while(1)
    {
        /* LED 점멸 (LED1_tm: 150=증가전환/저전류, 300=전력증가, 500=유지) */
        vtmp = TICK_1000;
        if(tick_diff(vtmp, prevtime) > LED1_tm)
        {
            prevtime = vtmp;
            LED1 = !LED1;
            LED_Write(LED1);
        }

        /* 스위치 홀드 시 루프 정지 (원본 "switch reset" 동작 유지) */
        if(Button_Pressed())
            Delay_Ms(2500);

        /* 낙하 에지 링잉 회피: PWM 주기 경계 대기 후 ADC 샘플 */
        while(!TIM_GetFlagStatus(TIM1, TIM_FLAG_Update));
        TIM_ClearFlag(TIM1, TIM_FLAG_Update);
#if !defined(ADC_LOOP)
        Delay_Us(80);   /* 원본: 10kHz 주기 시작 80µs 후 샘플(스위칭 에지 회피).
                           30kHz에서는 자유주행 루프라 위상 동기가 없으므로
                           루프 페이싱 용도로만 유지(원본 루프 주기 보존) */
#endif
        /* adc read */
        adc_cur = ADC_Read(CUR_PORT);
        raw_vol = ADC_Read(VOL_PORT);
#if defined(ADC_LOOP)
        for(i = 1; i < ADC_MAX_LOOP; i++)
        {
            ctmp = ADC_Read(CUR_PORT);
            vtmp = ADC_Read(VOL_PORT);
#if defined(ADC_AVG)
            raw_vol = (raw_vol + vtmp) / 2;
            adc_cur = (adc_cur + ctmp) / 2;
#else
            if(ctmp < adc_cur)
            {
                adc_cur = ctmp;
                raw_vol = vtmp;
            }
#endif
        }
#endif
        adc_vol = raw_vol * VOLMUL;

        /* 워치독 클리어 (1초 주기) */
        vtmp = TICK_1000;
        if(tick_diff(vtmp, watchdog) >= 1000)
        {
            watchdog = vtmp;
            WDT_Feed();
        }

        /* 전력 체크 (MPPT_UPDATE_INT tick 경과 시에만 수행) */
        vtmp = TICK_1000;
        if(tick_diff(vtmp, powertime) < MPPT_UPDATE_INT)
            continue;
        powertime = vtmp;

        power_prev = power_curr;
        power_curr = (uint32_t)adc_vol * adc_cur;

        /* 데드밴드 = (전압+전류 ADC 카운트) * 스케일 * 노이즈마진 */
        dead_band = (uint32_t)(raw_vol + adc_cur) * VOLMUL * MPPT_NOISE_MARGIN;
        /* 전력의 0.538%를 데드밴드 상한으로 (원본: 0.5~1%) */
        bandtemp = power_curr / 256 + power_curr / 1024 + power_curr / 2048;
#if defined(DEADBAND_SWITCH)
        if(deadband_lvl & 0x80)
            bandtemp += power_curr / 4096;     /* 0.561% 한계 */
#endif
        if(dead_band > bandtemp)
            dead_band = bandtemp;

        /* 데드밴드 절대 하한 (ADC 오차 기반) */
        if(dead_band < DEADBAND_LIMIT)
            dead_band = DEADBAND_LIMIT;

        /* LED 표시 및 저전류 체크 */
        if(adc_cur > 2)
        {
            /* 정상 동작: 전력 변화 판정 */
            if(power_curr == power_prev)
            {
                LED1_tm = 500;
                continue;
            }
            else if(power_curr < power_prev)
            {
                if(power_prev - power_curr < dead_band)
                {
                    LED1_tm = 500;
                    continue;
                }
                LED1_tm = 150;
                flag_inc = !flag_inc;          /* 전력 하강 → 방향 반전 */
            }
            else
            {
                if(power_curr - power_prev < dead_band)
                {
                    LED1_tm = 500;
                    continue;
                }
                LED1_tm = 300;                 /* 전력 상강 → 방향 유지 */
            }
        }
        else
        {
            /* 저전류: LED 빠른 점멸, 듀티를 PWM_MID로 수렴 */
            LED1_tm = 150;
            flag_inc = 1;
            power_curr = 0;
            adc_cur = 0;
            cPWM = GetPWM();
            if(cPWM < PWM_MID)
            {
                cPWM++;
                SetPWM(cPWM);
            }
            else if(cPWM > PWM_MID)
            {
                cPWM--;
                SetPWM(cPWM);
            }
            continue;
        }

        /* PWM 값 설정 (P&O 1단계씩 증감) */
        cPWM = GetPWM();
        if(flag_inc)
        {
            if(cPWM < PWM_END)
            {
                cPWM++;
                SetPWM(cPWM);
            }
            else
            {
                SetPWM(PWM_END);
                flag_inc = 0;
            }
        }
        else
        {
            if(cPWM > PWM_MIN)
            {
                cPWM--;
                SetPWM(cPWM);
            }
            else
            {
                SetPWM(PWM_MIN);
                flag_inc = 1;
            }
        }
    }
}
