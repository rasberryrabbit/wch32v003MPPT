/*********************************************************************************
 * mppt_config.h - 12F683MPPT → CH32V003 포팅 설정 파일
 *
 * 원작: rasberryrabbit 12F683MPPT (mikroPascal)
 *       https://github.com/rasberryrabbit/12F683MPPT  (GPL-2.0 / MPL-1.1)
 *
 * 원본 PIC12F683 핀 배치(원작 KiCad 네트리스트 확인):
 *   GP0/AN0 = 전류 입력(연산증폭기 출력)   GP4/AN3 = 전압 입력(PV 분압)
 *   GP3     = 버튼(R16 풀업 + SW1)         GP2/CCP1 = PWM(액티브-로우)
 *   GP5     = LED                          GP1 = 외부 기준전압(VREF)
 *********************************************************************************/

#ifndef __MPPT_CONFIG_H
#define __MPPT_CONFIG_H

/*==============================================================================
 * 1. 컴파일 스위치 (원본 mikroPascal {$define}과 동일한 기본값)
 *============================================================================*/
/* PWM 주기마다 ADC 다중 샘플(원본에서는 주석 처리되어 비활성 상태였음) */
/* #define ADC_LOOP */
/* ADC_LOOP 사용 시 평균 필터(원본 활성) */
#define ADC_AVG
/* 데드밴드 0.53%/0.56% 토글 스위치 기능(원본 활성) */
#define DEADBAND_SWITCH

/*==============================================================================
 * 2. MPPT 알고리즘 상수 (원본과 동일)
 *
 *    PWM_MAX는 "듀티 단계 수"로 원본 값 200을 유지. 30kHz(주기 1600 tick)가
 *    200으로 나누어떨어지므로 SetPWM/GetPWM의 ×8/÷8 스케일이 정수로 무손실
 *    왕복되고, 아래 상수들도 모두 원본 값(12/20/180/95) 그대로 복원됨.
 *============================================================================*/
#define PWM_MAX             200                      /* 듀티 최대값(단계 수, 원본과 동일) */
#define PWM_MIN             ((PWM_MAX * 6) / 100)    /* 12  : 최소 듀티 */
#define PWM_START           ((PWM_MAX * 10) / 100)   /* 20  : 기동 듀티 */
#define PWM_END             ((PWM_MAX * 90) / 100)   /* 180 : 최대 동작 듀티 */
#define PWM_MID             (PWM_MAX / 2 - 5)        /* 95  : 저전류 수렴점 */

#define VOLMUL              4    /* 전압 ADC 스케일 (원본 주석: 25V(1024):6A(1024), 8 초과 금지) */
#define MPPT_UPDATE_INT     100  /* _UPDATE_INT : 전력 갱신 주기 [1ms tick 단위] */
#define MPPT_PWM_CHECK      4500 /* _PWM_CHECK  : 원본에서 정의만 되고 미사용 */
#define MPPT_NOISE_MARGIN   2    /* _NOISE_MARGIN */
/* 데드밴드 절대 하한 = (ADC오차 2+2) * VOLMUL * NOISE_MARGIN */
#define DEADBAND_LIMIT      (((2 + 2) * VOLMUL * MPPT_NOISE_MARGIN) + 1)
#define ADC_MAX_LOOP        4    /* ADC_LOOP 사용 시 샘플 수(원본 주석: 8) */

/* 원본 변수명 매핑: cur_port=0(AN0), vol_port=3(AN3=GP4) */
#define CUR_PORT    MPPT_ADC_CUR_CHANNEL
#define VOL_PORT    MPPT_ADC_VOL_CHANNEL

/*==============================================================================
 * 3. 핀 매핑 (CH32V003F4P6, TSSOP20)
 *
 *   PIC12F683        CH32V003            비고
 *   ---------------  ------------------  --------------------------------
 *   GP0/AN0 전류     PD3  (AIN4, CH4)    연산증폭기 출력 → ADC
 *   GP4/AN3 전압     PD5  (AIN5, CH5)    PV 전압 분압 → ADC
 *   GP3      버튼    PD6                 내부 풀업 사용(외부 R16 불필요)
 *   GP2/CCP1 PWM     PD2  (TIM1_CH1)     액티브-로우 PWM (30kHz)
 *   GP5      LED     PC1                 액티브-하이
 *   GP1      VREF    (해당 없음)         CH32V003 ADC 기준전압은 VDD 고정
 *============================================================================*/
#define MPPT_ADC_CUR_CHANNEL     ADC_Channel_4      /* PD3/AIN4 : 전류 */
#define MPPT_ADC_VOL_CHANNEL     ADC_Channel_5      /* PD5/AIN5 : 전압 */
#define MPPT_ADC_SAMPLETIME      ADC_SampleTime_241Cycles   /* 고임피던스 분압 대응 */

#define MPPT_ADC_GPIO_RCC        RCC_APB2Periph_GPIOD
#define MPPT_ADC_GPIO            GPIOD
#define MPPT_ADC_CUR_PIN         GPIO_Pin_3
#define MPPT_ADC_VOL_PIN         GPIO_Pin_5

#define MPPT_PWM_GPIO_RCC        RCC_APB2Periph_GPIOD
#define MPPT_PWM_GPIO            GPIOD
#define MPPT_PWM_PIN             GPIO_Pin_2         /* TIM1_CH1 */

#define MPPT_BTN_GPIO_RCC        RCC_APB2Periph_GPIOD
#define MPPT_BTN_GPIO            GPIOD
#define MPPT_BTN_PIN             GPIO_Pin_6

#define MPPT_LED_GPIO_RCC        RCC_APB2Periph_GPIOC
#define MPPT_LED_GPIO            GPIOC
#define MPPT_LED_PIN             GPIO_Pin_1

/*==============================================================================
 * 4. PWM 타이밍 (30kHz, 액티브-로우 / PWM_MAX=200 유지)
 *    TIM1 클럭 48MHz / (PSC+1) = 48MHz tick, (ARR+1) = 1600 → 30kHz
 *    듀티: CCR = cPWM × MPPT_PWM_DUTY_SCALE(=8), cPWM = 0..PWM_MAX(200)
 *      - cPWM = 200 → CCR 1600 = 100% 듀티, cPWM 1단계 = 166.7ns
 *      - CCR은 항상 8의 배수 → GetPWM() 역변환(CCR/8) 무손실 (시프트 1회)
 *    20~50kHz 범위에서 PWM_MAX=200과 정수 매핑되는 다른 선택지:
 *      k=5(ARR+1=1000, 48kHz) / 6(1200, 40kHz) / 10(2000, 24kHz) /
 *      12(2400, 20kHz). k=8은 ×8/÷8이 시프트 연산이라 코드가 가장 간단함.
 *    (원본 10kHz: PSC=23, ARR=199, CCR=cPWM, 1단계 = 500ns)
 *============================================================================*/
#define MPPT_PWM_PSC             0
#define MPPT_PWM_ARR             1599
#define MPPT_PWM_DUTY_SCALE      8      /* CCR = cPWM × 8 (1600 tick / 200단계) */

/*==============================================================================
 * 5. 1ms 시스템 틱 (원본 TMR1 1ms 인터럽트 대체)
 *    TIM2 클럭 48MHz / (PSC+1) = 1MHz, (ARR+1) = 1000 → 1kHz
 *============================================================================*/
#define MPPT_TICK_PSC            47
#define MPPT_TICK_ARR            999

/*==============================================================================
 * 6. 워치독 (원본 WDT는 장기 타임아웃 설정이었음 → IWDT 8.19s, 1s 주기 급지)
 *    IWDT 클럭: LSI 128kHz / 256 = 500Hz, reload 4095 → 약 8.19s
 *============================================================================*/
#define MPPT_IWDT_PRESCALER      IWDG_Prescaler_256
#define MPPT_IWDT_RELOAD         0xFFF

/*==============================================================================
 * 7. EEPROM 에뮬레이션 (CH32V003에는 EEPROM이 없음 → 플래시로 대체)
 *    16KB 플래시의 마지막 페이지(0x00003F80~0x00003FFF)를 예약.
 *    칩 전체 삭제(전체 프로그래밍) 시 초기값(0xFF→0x1F)으로 되돌아감.
 *============================================================================*/
#define EEPROM_PAGE_ADDR         0x00003F80u

#endif /* __MPPT_CONFIG_H */
