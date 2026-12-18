# 501c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe.jl`: `FluidsPipeIL`, `fluids_pipe_cross_section`.
- `packages/NuriNetwork/test/lib_fluid_systems/il_pipes.jl`: 단위 시험 4묶음.
- `benchmarks/lib_fluid_systems/il_pipes_fixtures.jl`, `bench_il_pipes.jl`: 시험 모델 P1과 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_il_pipes.m`: Simscape 비교 모델 (PC 큐).

## 테스트 결과

`julia --project=. test/run_changed.jl`: 작업 폴더 시험, 벤치마크, 정리 규칙 통과.

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| P1 | DOPRI5 | 5.7e-6 | 3.9e-8 | 2.4e-10 |
| P1 | BDF | 1.3e-6 | 2.7e-8 | 6.7e-10 |
| P1 | NDF | 1.8e-5 | 2.7e-8 | 6.5e-10 |

## 명세와 다른 점

문서에 식이 없는 6가지를 추정했다 ([작업 문서](../tasks/501c-il-pipe.md)). 유연 벽과 EL, G 신호 입력은 501d에서 한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 관성 있는 3분할 관이 20 s에 정상에서 1e-9 남음 | 분할 사이 LC 진동이 천천히 줄어듦 | 시험 허용치 1e-8 | 해결 |
| 관성 관을 벤치마크에 넣으면 매우 굳음 | 액체 LC 진동 약 16 kHz | 단위 시험에서만 봄 | 받아들임 |

## 질문

없음.

## Simscape 대조로 고친 점 (2026-12-18)

PC Simscape 기록 (분할별 pressure_loss_A/B)과 비교해 난류 마찰 항의 잘못을 찾았다.
반 분할 난류 손실은 (f L_h/D_h + C_h) q|q|/(2ρS²)다 (L_h = (L + L_add)/(2N)). 앞 구현은 f L_h/(2D_h)로 절반이었다.
기준해도 같은 잘못을 가졌기 때문에 독립 기준해 시험이 잡지 못했다. 고친 뒤 Simscape 관 1 포트 A 손실 97,845 Pa를
천이 구간 (Re 3,663, 3차 이음, ρ = 분할 내부 밀도)에서 6자리까지 맞춘다. 층류 (원 관)와 공칭 방식 (관 3)도 맞는다.
그 뒤 고친 점 (501h):

- 직사각형 층류 계수: λ(α) (α = 짧은 변/긴 변)는 Simscape 측정으로 α 0.5 → 62.20, α 1 → 56.92이고 그 사이는 직선이다.
  α 0.667에서 60.44로 확인했다. 그보다 작은 α는 Shah·London 값 (0 → 96, 0.125 → 82.32, 0.25 → 72.96)을 쓴다 (미확인).
- 표 마찰 방식은 국부 저항 (추가 길이, 손실 계수)을 쓰지 않는다. Simscape는 이 방식에서 두 매개변수를 숨기고 무시한다.
  손실 계수 시험 (`simscape_lib_fluid_systems_il_pipe_loss_probe.m`, 정상 유량 42개, Re 약 100~8,000)과 1e-13까지 맞는다.
  Haaland 방식은 손실 계수를 천이·난류 구간에서 쓴다 (앞 구현과 같음).

P1은 Simscape와 7.5e-10, P2는 1.6e-9로 맞는다 (한계 7e-9).
