# 312t 보고서: Modular Multilevel Converter를 Simscape 측정에 맞추기

## 구현한 것
- PC 측정 `docs/problems/312t-pc-probe.md` (기록 `benchmarks/data/simscape_lib_electrical_312t_mm_*.csv` 24개)으로
  312s MMC 가정을 고쳤다. `packages/NuriNetwork/src/lib_electrical/modular_multilevel.jl`.
  - 등가 모델 (`:pwm_equivalent`, `:waveform_equivalent`)은 팔마다 `EEMMCArmEquivalent` 하나다. 커패시터 상태 하나
    V = N·v₀, 용량 C/N (`C dV/dt = s i N`), vc 출력은 모든 모듈 V/N. 312s의 `EEMMCSubmodule`, `EEMMCArmAverage`는 지웠다.
  - 삽입 비율 s: PWM 하프 평균(G_k1), 풀 평균(G_k1 − G_k3). 파형 하프 (1 + ref)/2, 풀 ref. 자르지 않는다.
  - 다이오드 강하: v = s V + n(V_f + R_d i) (i > 0), s V + n(−V_f + R_d i) (i < 0), n = 하프 1, 풀 2. 둘 다 아니면 꺼짐
    i = G_off (v − s V).
  - 막힘: PWM은 모든 게이트 ≤ 1e-3, 파형은 ref == 0. 막히면 i > 0에서 V, i < 0에서 0 (하프) 또는 −V (풀).
    파형 ref == 0 막힘은 Simscape 기본이다. 예전 동작 (s = 0.5)은 `zero_reference=:half` 키워드다.
  - 상세 모델 커패시터는 새 부품 `EEMMCCapacitor` (ESR 포함, vc 출력은 ESR 강하 없는 커패시터 전압).
    312s의 VoltageSensor 출력은 ESR 강하를 포함해 틀렸다.
  - 새 키워드 `initial_arm_current_A` (팔 인덕터 처음 전류, 스칼라 또는 팔마다). 케이스 키 `zero_reference`.
- 벤치마크 `benchmarks/lib_electrical/bench_mmc.jl`와 fixture `mmc_fixtures.jl`은 이제 Simscape 기록 24사례에 비교한다.
  단위 시험 `packages/NuriNetwork/test/lib_electrical/modular_multilevel.jl` (60개, 9사례 Simscape 비교 포함).

## 테스트 결과 (Simscape 기록, 열 최대 크기로 나눈 최대 오차, BDF rtol 1e-8)
| 사례 | 오차 |
|---|---|
| 상세 하프·풀 (mm_half, mm_full) | 1.7e-7 |
| 상세 하프 막힘 (mm_half_blocked) | 전류 7.8e-8, 팔 전압 8.6e-4 (한 점, 아래) |
| 상세 다리 (mm_leg), 3상 (mm_three) | 4.8e-6, 3.1e-6 |
| PWM 등가 팔 (mm_half_pwm, mm_full_pwm) | 1.3e-7, 4.2e-8 |
| PWM 등가 막힘 (mm_blocked_pwm) | 2.4e-5 |
| PWM 등가 게이트 계단 (mm_pwm_*, mm_gates_*) | 1.0e-6 이하 |
| 파형 등가 계단 (mm_wave_*, mm_wave_zero) | 2.2e-6 이하 |
| 다리·3상 파형·PWM (mm_leg_wave, mm_leg_pwm, mm_three_wave) | 1.4e-7 이하 |

벤치마크 한계는 1e-5다. 예외 두 개는 한계를 넓히지 않고 사례 한계로 따로 두었다:
- mm_blocked_pwm 2.4e-5: 막힌 팔이 1 A로 시작하는 순간 Simscape 기록 자체의 풀이 오차 (같은 회로 rtol을 낮춰도 Nuri 값은 그대로).
- mm_half_blocked 팔 전압 8.6e-4: 다이오드가 꺼지는 사건 (1.714 ms)이 기록 점과 겹친 한 점이다. 그 점의 전류는 6.2e-3 A로
  같고 다른 점은 1e-7이다.

## 명세와 다른 점
- **하프 브리지 PWM의 음의 게이트**: PC 측정 문서에는 없는 규칙이다. mm_pwm_half_p/m 기록에서 G = −0.5는 i > 0이면
  |G| = 0.5, i < 0이면 −0.5로 삽입된다. 그래서 모드마다 s를 따로 쓴다 (i > 0: 평균 |G_k1|, i < 0: 평균 G_k1).
  게이트를 0~1로 넣으면 차이가 없다.
- 파형 등가 다리·3상은 Simscape가 인덕터 처음 전류를 0이 아닌 값에서 시작한다 (PC 측정 4절). 비교는 기록 첫 줄을
  `initial_arm_current_A`로 준다. Nuri 기본은 0이다 (Simscape가 그 값을 고르는 규칙은 모른다).
- 일부 모듈만 막힌 경우 (모듈 2개 이상)는 PC가 재지 않았다. Nuri는 모든 게이트가 문턱 이하일 때만 막힘으로 본다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 상세 모델 모듈 2개 이상에서 t=0 "inconsistent dependent states" | 커패시터 (직렬 R 0)와 ESR 저항을 따로 두어 마디가 하나 더 생김 | 커패시터와 ESR을 한 부품 `EEMMCCapacitor`로 | 해결 |
| mm_pwm_half_p/m 한 구간 팔 전압 0.5 상대 오차 | 음의 게이트 −0.5를 Simscape는 전류 방향마다 다르게 삽입 | 모드마다 s (i > 0: 평균 \|G\|) | 해결 |
| 다리·3상 파형 등가 처음 전류 | Simscape가 인덕터 처음 전류를 0이 아닌 값으로 시작 | 비교에서 기록 첫 줄을 처음 값으로 | 받아들임 |

## 질문
없음

## 남은 일
- RC Servo (PC 측정 5절에 식 전부), N-Channel IGBT, LDMOS N/P, SPICE NIGBT (docs/problems/312s-pc-probe.md) → 다음 묶음.
