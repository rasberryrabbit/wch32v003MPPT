# CH32V003 MPPT — PIC12F683 MPPT 포팅

rasberryrabbit의 **12F683MPPT**(mikroPascal, 벅 컨버터 태양광 MPPT 충전기)를
WCH **CH32V003**(RISC-V)으로 포팅한 펌웨어입니다.

- 원작: <https://github.com/rasberryrabbit/12F683MPPT> (GPL-2.0 / MPL-1.1)
- 원작 라이선스를 그대로 유지합니다(GPL-2.0 이상).
- 알고리즘(Pertrub & Observe), 데드밴드 계산, LED 표시 패턴, 저전류 수렴,
  부팅 스위치 토글 등 원본 로직과 상수를 그대로 이식했습니다.
- WCH 공식 **SPL 표준주변장치 라이브러리**(EVT CH32V003F4P6) 기반으로 작성되었으며,
  RISC-V GCC로 전체 빌드(컴파일 + 링크)까지 검증 완료:
  `FLASH 4060B / 16KB (24.8%)`, `RAM 308B / 2KB (bss+data+stack)`.
- 원본은 10kHz 스위칭(원작 README/소스 기준, 사용자 보드 실측 보고는 8kHz)이지만,
  요청에 따라 **PWM을 30kHz로 상향**했습니다
  (20~50kHz 범위, 듀티 단계 수 `PWM_MAX`=200은 원본 그대로 유지 —
  아래 3장 8번 참고).

---

## 1. 대상 보드와 핀 매핑

대상 패키지는 **CH32V003F4P6(TSSOP20)** 입니다(공식 EVT 평가보드와 동일).
핀 배치는 `User/mppt_config.h`의 매크로 한 곳에서 모두 변경할 수 있습니다.

| 기능 | PIC12F683 (원작 회로) | CH32V003F4P6 (포팅) | 비고 |
|---|---|---|---|
| 전류 입력(연산증폭기 출력) | GP0 / AN0 | **PD3** (AIN4, ADC CH4) | 아날로그 입력 |
| 전압 입력(PV 전압 분압) | GP4 / AN3 | **PD5** (AIN5, ADC CH5) | 아날로그 입력 |
| 버튼 (데드밴드 토글) | GP3 (R16 풀업 + SW1) | **PD6** | 내부 풀업 사용 → **외부 R16 생략 가능** |
| PWM 출력 (30kHz) | GP2 / CCP1 (10kHz) | **PD2** (TIM1_CH1) | **액티브-로우**(원본과 동일), 주파수 30kHz로 상향 |
| LED | GP5 | **PC1** | 액티브-하이 |
| 외부 기준전압 VREF | GP1 (≈3.6V LED 레퍼런스) | (해당 없음) | CH32V003은 VDD 고정 — 아래 3장 1번 |
| SWD(디버그) | — | PD1 (SWIO) | **반드시 배선 유지**(WCH-Link) |

> 원작 네트리스트를 확인하면 전압 분압은 GP4(AN3)에, GP3는 순수 디지털 버튼
> 입력으로 배선되어 있습니다. 원본 소스의 `vol_port = 3`과 `TRISIO4 // AN3`
> 주석과 일치하며, 포팅의 핀 매핑도 이 배선을 따릅니다.

### 회로 측면에서 달라지는 점

1. **기준전압**: 원작은 GP1에 외부 VREF(≈3.6V — D7+D8 직렬 LED를 R14(4.7k)로
   바이어스한 레퍼런스, 펌웨어 `VCFG_bit:=1`)를 사용했습니다. CH32V003 ADC의
   기준전압은 **VDD 고정**(외부 VREF 핀 없음)이므로 ADC 풀스케일이 3.6V → 5V로
   바뀝니다. P&O 추적은 상대 비교라 동작에 지장이 없지만, 전압/전류 카운트의
   절대 스케일이 원본 대비 5/3.6배가 되므로 절대값 역산이 필요하면
   스케일 상수(VOLMUL 등)를 재계산하세요.
   분해능은 1LSB 3.516mV → 4.883mV(**+38.9%**): 패널 전압 26 → 36mV/count,
   전류 5.9 → 8.1mA/count. 단 P&O·데드밴드는 카운트 공간에서 동작하므로
   동작 방식은 동일하고, MPP 전압 양자화 손실은 ±1count(±36mV, 25V 기준
   0.14%)당 약 1~2ppm으로 데드밴드(0.538%P)보다 3자릿수 작아 실질 영향이
   없습니다. 5V 기준은 풀스케일이 26.6V → 36.9V로 넓어져 고전압 패널에서
   여유가 늘어납니다. 원작보다 촘촘하게 하려면 `ADC_LOOP`(4회 평균,
   유효 2.44mV → 18mV/count)을 켜면 됩니다.
2. **전원 전압**: **게이트 구동 경로(D3 애노드, LM358 V+, LED 레퍼런스 R14)는
   5V 레일을 유지하세요.** CH32V003 칩 자체는 3.3V 완전 지원입니다(데이터시트
   CH32V003DS0: 정격 3.3V/5V, VDD 2.7~5.5V, ADC 사용 권장 2.8~5.5V, 48MHz
   동작, POR/PDR 개시 2.7V — 3.3V에서 모두 0.45V 이상 여유). 다만 LM7805를
   3.3V로 교체하는 단일 레일 구성은 게이트 구동 Vgs≈2.25V로 로직레벨 FET도
   켜지지 않아 변환기가 불안정합니다(위 4번). MCU를 3.3V로 운용하려면
   **MCU 전원만 3.3V LDO로 분리하고 5V 레일을 유지**하면 됩니다 —
   Q3 베이스 구동 2.6mA로 포화 충분, 게이트 Vgs≈3.95V 그대로 유지.
   이때 ADC 기준전압은 3.3V가 되고, 5V 전원인 LM358 출력 상한(~3.5V)이
   비FT 핀 절대최대 VDD+0.3V(=3.6V)와 근접하므로 정상 동작 범위
   (전류센스 0.9~1.4V)에서만 사용하고, 여유를 위해 PD3 직렬 저항+클램프를
   권장합니다. 가장 안전한 구성은 원작처럼 MCU도 5V입니다.
3. **PWM 게이트 드라이브**: PD2의 PWM은 여전히 **액티브-로우**로, 원작 회로의
   부트스트랩 충전(듀티가 낮을수록 출력이 대부분 HIGH) 방식과 동일하게 동작합니다.
   단, 로직 레벨이 VDD 기준이 되므로 게이트 드라이브 트랜지스터(BJT)의
   베이스 저항(R7)은 VDD 전압에 맞게 재확인하세요.
4. **30kHz 스위칭(원작 회로는 10kHz용)**: 원작 네트리스트(rev 1.22) 분석 결과
   파워스테이지는 패널(+24V) → D6 → 하이사이드 스위치 Q2(BUK9511-55A127) →
   D1 → L1(330µH) → 배터리의 **벅 컨버터**(프리휠 D2)이고, Q2 게이트는
   부트스트랩 방식입니다(C2: BootStrap 네트 ↔ Q2 소스, 5V 레일 → D3(1N5819) →
   C2 충전, R9(2.2k)+Q3 방전 경로, Q4 에미터팔로워 게이트 구동, D9(5.1V)는
   Vgs 클램프). Q1은 /3.6v LED 레퍼런스로 상시 ON되는 그라운드 라인 스위치로
   야간 역방전 차단과 전류센싱 션트(Rds(on) 이용)를 겸합니다.
   - **부트스트랩 캐패시터 C2**: OFF(HIGH) 위상마다 D3 경로로 VDD−Vf(D3)≈4.65V까지
     재충전되고, ON 위상의 방전은 게이트 전하뿐입니다. 주기당 드루프
     ΔV = Qg/C2 ≈ **32~75mV(0.47µF, Qg 15~35nC 가정)**로 주파수와 무관하며,
     평균 재충전 전류는 8kHz 0.16mA → 30kHz 0.6mA 수준(LM7805 여유 충분).
     재충전 창은 듀티 <50% 기준 62.5µs(8kHz) → 16.7µs(30kHz)로 줄지만
     저ESR(≤2Ω)이면 충분합니다. **권장: 0.47µF를 유지한다면 필름/세라믹
     (저ESR) 사용, 여유를 원하면 1µF. 원작 최신 회로도(rev 1.22)는
     C2=4.7µF 전해콘덴서**로 키웠습니다(원작 README의 "MPPT stalls — low FET
     bootstrap voltage" 이슈 대응으로 추정). 듀티 90%(PWM_END)까지 사용하면
     재충전 창이 3.3µs로 줄어 ESR ≤2Ω가 사실상 필수입니다.
   - **VDD=5V 필수**: 게이트 구동 전압 Vgs ≈ VDD − Vf(D3) − Vbe(Q4) ≈ 3.95V.
     VDD=3.3V면 ≈2.25V로 부족합니다(위 2번 항목).
   - **인덕터**: 원작 L1=330µH/3A는 10kHz용입니다. 30kHz에서는 33~110µH급이
     리플/손실에 적절합니다(원작값 유지 시 리플 전류 감소로 동작은 가능).
   - **게이트 드라이브 손실**: BJT 드라이브(Q3/Q4/Q5)의 스위칭 손실이 3배가
     되므로 발열을 확인하세요. 스위칭 노이즈는 30kHz(가청 대역 위)로 조용해집니다.
   - FET는 낮은 Qg의 로직레벨 MOSFET(BUK9511-55A127 / 대체 BUK9508-55A)을
     권장합니다.

---

## 2. 주변장치 대응표

| 원본 (PIC12F683) | 포팅 (CH32V003) | 설정 |
|---|---|---|
| 시스템 클럭 4MHz(외부 EC 클럭) | **내부 HSI 24MHz × 2 = 48MHz** | 크리스털 불필요 |
| TMR2/CCP1 PWM 10kHz, 듀티 200단계(500ns) | **TIM1 PWM 30kHz**, PSC=0, ARR=1599 | 48MHz/1600tick = **30kHz**, CCR=cPWM×8, 듀티 200단계(166.7ns) |
| CCP1 액티브-로우 (`CCP1CON=%00001111`) | `TIM_OCPolarity_Low` | 동일 |
| TMR1 1ms 인터럽트 → `TICK_1000` | **TIM2 업데이트 인터럽트 1kHz** | PSC=47, ARR=999 |
| WDT(CONFIG 워치독, 장기 타임아웃) | **IWDT**(LSI 128kHz/256, reload 4095) | 약 8.19s, 1s 주기 리로드 |
| 내부 EEPROM(1바이트 데드밴드 저장) | **플래시 EEPROM 에뮬레이션** | 16KB 플래시 마지막 페이지 `0x00003F80` 예약 |
| 10비트 ADC + 외부 VREF(GP1 핀, ≈3.6V LED 레퍼런스) | **10비트 ADC**, 기준전압 = VDD(5V 고정) | ADC 클럭 12MHz(48/4), 샘플 241클럭 |
| `ADC_Read()` 폴링 | 소프트웨어 트리거 + EOC 폴링 | 채널 1개씩 순차 변환 |

---

## 3. 포팅 차이 및 판단 사항 (포팅 노트)

1. **`power_curr` 계산의 32비트 곱**
   원본 파스칼은 `power_curr := dword(adc_vol * adc_cur)`로 표기되어 있습니다.
   16비트 word×word를 16비트로 잘라내면 실부하(전류 >약 16카운트)에서 즉시
   오버플로가 나기 때문에, 동작이 확인된 원작 기준 **32비트 전체 곱**으로
   이식했습니다(C 코드: `(uint32_t)adc_vol * adc_cur`).

2. **TMR2IF 대기의 플래그 클리어**
   원본은 `while TMR2IF=0 do;` 후 플래그를 지우지 않아 사실상 부팅 직후 1회만
   동기화되지만, 루프 주기가 PWM 주기(원본 100µs)보다 길어 매번 동일하게 동작합니다.
   포팅본은 의도(스위칭 에지 회피 샘플링)를 명확히 하기 위해 플래그를
   **매 루프 클리어**합니다. 루프 주기(ADC 241클럭 샘플 2회 + 80µs 지연 ≈
   130µs)가 30kHz PWM 주기(33.3µs)보다 훨씬 길어 ADC는 여러 스위칭 주기를
   평균하는 효과로 샘플합니다.

3. **워치독 주기**
   원작 CONFIG($0FDC)의 WDT는 프리스케일러 1:32768 기준 수십~백 초급의
   "완전 정지"용이었고, 코드는 1초 주기로 클리어합니다. IWDT의 최대 설정인
   **8.19s**로 두고 동일하게 1초 주기로 리로드합니다(버튼 홀드 2.5s 대기 중에도
   안전). 더 짧은 시간이 필요하면 `mppt_config.h`의 `MPPT_IWDT_*`를 조정.

4. **EEPROM → 플래시 에뮬레이션**
   CH32V003에는 EEPROM이 없어, 플래시 **마지막 페이지(0x00003F80~0x00003FFF)**를
   1바이트 저장소로 사용합니다(지우고 `0xFFFFFF00|value` 워드 프로그래밍).
   - 저장되는 값: 데드밴드 토글 레벨 1바이트뿐입니다.
   - WCH-LinkUtility의 "전체 칩 삭제(Erase All)" 후 재적하면 0xFF로 돌아가며
     기본값 0x1F(0.53% 데드밴드)로 동작합니다(원본 EEPROM 0xFF 처리와 동일).
   - 부팅 시 버튼을 누르고 있으면 0x1F ↔ 0xE0 토글 + LED 700ms 표시.

5. **주석 처리된 기능도 그대로 이식**
   원본의 `{$define ADC_LOOP}`(주기당 다중 샘플)은 원본에서도 주석 처리되어
   비활성 상태였으므로 포팅본에서도 비활성(`/* #define ADC_LOOP */`)이 기본값이며,
   `ADC_AVG`, `DEADBAND_SWITCH`는 활성 상태를 유지합니다.
   `MPPT_PWM_CHECK`(원본 `_PWM_CHECK`)는 원본에서 정의만 되고 사용되지 않는
   상수라 그대로 남겨두었습니다.

6. **Delay 함수**
   mikroPascal 내장 `Delay_100ms/Delay_80us/Delay_ms`는 EVT debug.c의
   SysTick 기반 구현을 main.c에 포함해 대체했습니다(USART/printf 의존성 없음).

7. **LED 표시 의미(원본 그대로)**
   | 점멸 주기 | 의미 |
   |---|---|
   | 150ms | 전력 하강 → 방향 전환 / 저전류 상태 |
   | 300ms | 전력 상승 (MPP 방향) |
   | 500ms | 전력 유지(데드밴드 내) |

8. **PWM 30kHz 상향(사용자 요청, PWM_MAX=200 유지)**
   - 주파수: TIM1 클럭 48MHz ÷ 1600 tick = **정확히 30kHz**(PSC=0, ARR=1599).
   - 듀티 단계 수 `PWM_MAX`는 **원본 값 200을 그대로 유지**합니다.
     PWM_MAX=200이려면 타이머 주기(ARR+1)가 200의 배수여야
     `CCR = cPWM × k`(SetPWM)와 `cPWM = CCR / k`(GetPWM)가 정수 연산으로
     무손실 왕복되는데, 48MHz에서 이를 만족하는 주파수는
     `48MHz ÷ (200×k)` = **20 / 21.8 / 24 / 26.7 / 30 / 34.3 / 40 / 48kHz**뿐입니다.
   - 이 중 **30kHz(k=8, ARR+1=1600)**를 선택: ×8/÷8이 시프트 연산 한 번으로
     처리되어 코드가 가장 간단하고, 범위 중앙의 표준적인 스위칭 주파수입니다.
     다른 값은 `mppt_config.h` 4장의 PSC/ARR/DUTY_SCALE만 고치면 됩니다
     (예: 48kHz → PSC=0, ARR=999, SCALE=5 / 20kHz → ARR=2399, SCALE=12).
   - 알고리즘 상수는 PWM_MAX=200에서 원본 수식으로 파생되므로
     **12/20/180/95(원본과 완전히 동일)**로 복원되었습니다.
     `cPWM` 최대 180 ≤ 255로 uint8_t 안전.
   - 루프의 `Delay_Us(80)`는 원본에서 "주기 시작 80µs 후 샘플"용이었지만
     30kHz(주기 33.3µs)에서는 위상 동기가 성립하지 않아 루프 페이싱
     용도로만 유지합니다.

---

## 4. 빌드

### 방법 A — Makefile (riscv-none-elf-gcc)

툴체인은 MRS(문강 스튜디오)에 포함된 GCC 또는 xpack riscv-none-elf-gcc를
사용합니다. PATH에 툴체인 bin을 추가한 뒤:

```bash
make            # build/ch32v003_mppt.elf / .hex / .bin 생성
make clean
```

- 이 프로젝트를 xpack GCC 15.2(-march=rv32ec_zicsr_zifencei)로 빌드 검증했습니다.
- Makefile은 vanilla GCC용으로 `-DMPPT_NO_WCH_GCC`를 정의합니다(표준
  `interrupt("machine")` 속성 사용, `mret` 자동 생성 확인).
- **MRS/WCH GCC로 빌드할 경우**: Makefile의 `-DMPPT_NO_WCH_GCC`를 제거하면
  WCH 전용 `interrupt("WCH-Interrupt-fast")` 속성(하드웨어 프로로그 + 인터럽트
  중첩)이 적용됩니다. 어느 쪽도 동작에는 문제없습니다.
- 구형 WCH GCC 8(MRS 1.85 이전)에서 `rv32ec_zicsr_zifencei`를 인식하지 못하면
  Makefile의 `ARCH`에서 `_zicsr_zifencei`를 지우고 사용하세요.

### 방법 B — MounRiver Studio(MRS)

1. MRS에서 CH32V003F4P6용 빈 프로젝트(Standard Peripheral Library 템플릿) 생성.
2. `User/`, `Peripheral/`, `Core/`, `Startup/` 파일을 복사해 덮어쓰고
   `User/main.c`, `User/system_ch32v00x.c`(48MHz HSI 설정 완료) 추가.
3. 프로젝트에 `User/main.c`와 `Peripheral/src`의 7개 SPL 소스만 컴파일 목록에
   넣고 빌드. (이 프로젝트는 USART/printf를 사용하지 않으므로 debug.c는 불필요)

### 사전 빌드된 이미지

`prebuilt/ch32v003_mppt.hex`(.bin) — xpack GCC 15.2로 빌드한 검증 이미지.
바로 WCH-Link로 적용해 테스트할 수 있습니다.

---

## 5. 펌웨어 적용 (WCH-Link)

1. WCH-Link를 PD1(SWIO)/GND/3V3에 연결(CH32V003은 1-Wire SWIO 방식).
2. WCH-LinkUtility 또는 `minichlink`으로 `prebuilt/ch32v003_mppt.hex` 적용.
   ```bash
   minichlink -w ch32v003_mppt.bin   # ch32v003fun의 minichlink 사용 시
   ```
3. 칩이 RISC-V2A/V003 계열로 인식되지 않으면 WCH-LinkUtility에서
   "Chip: CH32V003" 수동 선택.

---

## 6. 파일 구성

```
CH32V003_MPPT/
├── Makefile                      # 빌드 스크립트
├── Link.ld                       # 링커 스크립트 (FLASH 16KB @0x0, RAM 2KB @0x20000000)
├── Startup/startup_ch32v00x.S    # 시작 코드(벡터테이블, WCH EVT 제공)
├── Core/                         # core_riscv (SysTick/NVIC 정의, WCH EVT 제공)
├── Peripheral/
│   ├── inc/                      # 공식 SPL 헤더 (ch32v00x 계열)
│   └── src/                      # 공식 SPL 소스 (adc/flash/gpio/iwdg/misc/rcc/tim)
├── User/
│   ├── main.c                    # ★ 포팅 본체 (원본 mpas와 1:1 대응 주석)
│   ├── mppt_config.h             # ★ 핀 매핑 + 알고리즘 상수 + 기능 스위치
│   ├── ch32v00x_conf.h           # 사용 주변장치 모듈 포함
│   └── system_ch32v00x.c/.h      # 시스템 클럭(48MHz HSI), WCH EVT 제공
├── prebuilt/                     # 검증 빌드 hex/bin
└── README.md                     # 본 문서
```

### 조정 포인트 (`User/mppt_config.h`)

| 매크로 | 기본값 | 의미 |
|---|---|---|
| `VOLMUL` | 4 | 전압 ADC 스케일. 분압비/기준전압이 바뀌면 재조정(원본 주석: 8 초과 금지) |
| `MPPT_UPDATE_INT` | 100 | 전력 갱신 주기 [ms] (원본 `_UPDATE_INT`) |
| `MPPT_NOISE_MARGIN` | 2 | 데드밴드 노이즈 마진 |
| `PWM_MAX` | 200 | 듀티 단계 수(원본 유지). 타이머 주기(ARR+1)가 200의 배수여야 정수 매핑 |
| `PWM_MIN/START/END/MID` | 12/20/180/95 | 듀티 하한/기동/상한/저전류 수렴점 (PWM_MAX에서 자동 파생, 원본과 동일) |
| `MPPT_PWM_PSC/ARR` | 0/1599 | 48MHz/(PSC+1)/(ARR+1) = 30kHz. 주파수 변경 시 SCALE도 재조정 |
| `MPPT_PWM_DUTY_SCALE` | 8 | CCR = cPWM × scale (1600tick/200단계, 2의 거듭제곱 권장) |
| `MPPT_ADC_SAMPLETIME` | 241Cycles | ADC 샘플링 시간(고임피던스 분압 대응) |
| `ADC_LOOP` / `ADC_AVG` | 비활성/활성 | 주기당 다중 샘플 + 평균 필터 |

---

## 7. 원본 소스와의 대응 (12F683MPPT.mpas ↔ main.c)

| mpas | main.c |
|---|---|
| `Interrupt()` (TMR1 1ms) | `TIM2_IRQHandler()` |
| `SetPWM/GetPWM` (CCPR1L/DC1B) | `SetPWM/GetPWM` (TIM1 CH1CVR, ×8/÷8 스케일) |
| `tick_diff()` | `tick_diff()` (동일 수식) |
| 초기화 99~183행 | `main()` 전반부 (순서 동일) |
| 메인 루프 185~310행 | `while(1)` 루프 (분기/상수 동일) |
| `EEPROM_Read/Write(0)` | `EEPROM_Read/Write` (플래시 페이지 에뮬레이션) |
| `ClrWdt` | `WDT_Feed()` (IWDT 리로드) |
| `TMR2IF` 대기 | `TIM_GetFlagStatus(TIM1, TIM_FLAG_Update)` 대기 |

---

## 8. 라이선스

원작(rasberryrabbit 12F683MPPT)의 GPL-2.0/MPL-1.1 이중 라이선스를 그대로
따릅니다. WCH EVT의 SPL 코드(WCH 저작권)는 WCH의 배포 조건을 따릅니다.
```
