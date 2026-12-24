# 312r 보고서: Stepper Motor Driver 2종, Dynamic Load, Magnetic Core

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/stepper_drivers.jl`: `StepperMotorDriver` (Full, Half, 마이크로스텝, 평균 방식,
  내부·외부 전원), `UnipolarStepperMotorDriver` (Full, Half, 평균 방식). 모드 = 걸음 번호 + ENA 높음 (+ 상마다 전류 제어 상태).
- `packages/NuriNetwork/src/lib_electrical/dynamic_load.jl`: `DynamicLoad` → `DynamicLoadDC` (정전력·저항·역방향 컨덕턴스),
  `DynamicLoadAC` (한 주기 창 적분 페이저, 1차 거르기).
- `packages/NuriNetwork/src/lib_electrical/magnetic_core.jl`: `MagneticCore` (Jiles-Atherton, dM/dH = max(S, P), 맴돌이,
  히스테리시스·맴돌이 손실의 이동 평균, 열 포트).
- `case_registry_312r.jl`: 케이스 파일 이름 `stepper_motor_driver`, `unipolar_stepper_motor_driver`, `dynamic_load`,
  `magnetic_core`.
- 벤치마크: `benchmarks/lib_electrical/bench_stepper_drivers.jl`, `bench_dynamic_load.jl`, `bench_magnetic_core.jl`와 fixture 3개.
- 단위 시험: `packages/NuriNetwork/test/lib_electrical/stepper_drivers_dynamic_load_core.jl`.
- 식 출처: MathWorks 문서 (기본값)와 PC 측정 `docs/problems/312r-pc-probe.md` (블록 원본은 열지 않음).

## 테스트 결과
- 단위 시험 64개 통과.
- Simscape 비교 (열마다 최대 크기로 나눈 오차):

| 사례 | 오차 |
|---|---|
| Stepper Motor Driver 10사례 (Full, Half, 마이크로스텝, R-L 부하, 약한 부하, ENA 높음, 평균 2, 외부 전원 2) | 1.1e-7 이하 |
| Unipolar Stepper Motor Driver 3사례 | 2e-16 이하 |
| Dynamic Load 직류 3사례 | 1e-12 이하 |
| Dynamic Load 단상 5사례 (P·Q 계단, 전압 강하, 낮은 전압, 위상, 시작 전압) | 2.7e-5 이하 |
| Dynamic Load (Three-Phase) 6사례 (기존 311j 블록) | 5.5e-8 이하 |
| Magnetic Core mc_minor (작은 고리): H, B, M / 히스테리시스 손실 | 1.4e-6 / 1.1e-5 |
| Magnetic Core mc_average (포화 고리): M, B | 4.3e-4 |
| Magnetic Core mc_heat 온도 | 4.3e-6 |
| Magnetic Core mc_ja (권선 구동): M (판정 안 함) | 3.2e-2 |
| Magnetic Core mc_eddy_mmf (맴돌이): M / 맴돌이 손실 (판정 안 함) | 4.0e-2 / 8.4e-2 |

## 명세와 다른 점
- Magnetic Core는 Jiles-Atherton 방식만 있다. Simscape 기본인 자기 특성 (Br, Hc, Bm, Hm)과 Saturated BH 표 방식은 없다.
  Simscape는 두 방식 모두 수치 최적화로 JA 값을 맞추고 맞춘 고리가 목표 값을 지나지도 않는다 (PC 측정). 그래서 기본값도
  JA 기본값 (M_s 1e6, a 82, α 1e-4, c 0.1, k 200)이다.
- 맴돌이를 끄면 Simscape는 H_m = H다. Nuri는 자속이 상태라 작은 계수 K_e = 1e-7 (`eddy_regularization`)을 둔다
  (H_m − H ≈ 5e-5 A/m, mc_minor에서 영향 없음).
- 단상 부하 창 적분의 지난 값은 한 주기 64개 표본의 3차 Hermite 보간이다 (회로망 부품에 지연이 없다).
  `initial_window=:initial_phasor`이면 처음 한 주기 창을 시작 페이저로 채운다 (Simscape 기본 `:zero`는 첫 주기 전류가 틀림).
- 시험 회로의 비교에서 계단 순간 (ENA·REV·원천·P·Q가 뛰는 기록 점)은 뺀다. Nuri 출력은 사건 앞 값이다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 마이크로스텝 R-L 부하에서 전압이 1e-3 흔들림 | median 식 하나로 전류 제어·포화를 쓰면 인덕터 전류 제약이 매끄럽지 않다 | 상마다 모드 (목표 전류, +V, −V)와 감시 함수 | 해결 |
| 마이크로스텝 저항 부하에서 걸음 뒤 −V에 머묾 | 사건 뒤 같은 순간의 모드 정리에서 방금 바꾼 부품이 고정된다 | `rechecks_after_event` true | 해결 |
| 외부 전원 사례 시작에서 "singular" | 시작 Newton의 전원 전압 0으로 나눔 | 0이면 1e-12로 나눔 (그때 전력도 0) | 해결 |
| 자심 포화 고리가 45 ms 뒤 발산 | 반전이 손실 표본 사건과 같은 순간이라 반전 감시 함수가 불리지 않음 | `next_mode`에서 두 조건을 다 확인, `crosses_from_rest` true | 해결 |
| 자심 맴돌이 사례 M 4 % | Simscape 맴돌이 식을 확인하지 못함. 가설: B = μ₀(H + M)이고 dM/dt = χ dH/dt이면 처음 10 µs M이 3.6 % 차이로 줄지만 맞지 않음 | 판정 안 함 (STILL_DIFFERENT) | 받아들임 |
| 권선 구동 자심 M 2~3 % | 블록이 전류 반전 뒤 기울기 (S, P)를 기록마다 다르게 고름 (PC 측정) | 기자력 구동 사례로 판정 | 받아들임 |

## 질문
없음
