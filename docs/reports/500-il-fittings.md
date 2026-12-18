# 500 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/fitting_tables.jl`: Crane 마찰 계수·굽힘·꺾임 표, 선형 표 조회 (끝값 연장), Keller 각도 보정, 이음 유량 식, 액체 밀도 이중수.
- `packages/NuriNetwork/src/lib_fluid_systems/il_fittings.jl`: `LocalResistanceIL` (일정·표), `ElbowIL` (부드러움·꺾임), `AreaChangeIL` (급격·점진·표).
- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe_bend.jl`: `PipeBendIL` (굽힘 손실, Haaland 마찰, 높이 차, 선택적 압축성).
- `packages/NuriNetwork/test/lib_fluid_systems/il_fittings.jl`: 단위 시험 5묶음 (75개).
- `benchmarks/lib_fluid_systems/il_fittings_fixtures.jl`, `bench_il_fittings.jl`: 시험 모델 F1, F2와 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_il_fittings.m`: Simscape 비교 모델 (PC 큐 `lib_fluid_systems.txt`에 등록).

## 테스트 결과

`julia --project=. test/run_changed.jl origin/claude/project-thread-sdc3ys` (PR #10 위, 52 s): 단위 시험 75개 통과, 정리 규칙 통과.

독립 기준해와의 최대 상대 오차 (행마다 최대 절대 오차 / 행의 최대 크기):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| F1 | DOPRI5, BDF, NDF | 7.8e-16 | 7.8e-16 | 7.8e-16 |
| F2 | DOPRI5 | 7.9e-5 | 1.3e-6 | 1.2e-7 |
| F2 | BDF | 5.4e-5 | 9.8e-7 | 2.1e-8 |
| F2 | NDF | 1.5e-4 | 3.4e-6 | 2.1e-8 |

F1은 상태가 없어 시각마다 대수식만 푼다. 그래서 오차가 반올림 수준이다.
Simscape 비교는 2026-12-18에 PC에서 돌렸다. 식 2곳을 고친 뒤 F1 2.3e-12, F2 5.6e-8 안에서 같다. 위 F2 오차 표는 고치기 전 값이다. 자세한 내용은 [문제 기록](../problems/500-fluid-fittings.md)에 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `.ssc`를 읽을 수 없음 | PC 복사 전, mathworks.com은 클라우드에서 막힘 | WebFetch로 R2026a 문서 식을 읽어 구현, 확인 대기 4곳을 작업 명세에 적음 | 우회 |
| F2 기준해가 10분 넘게 걸림 | 굵은 굽은 관 (d 30 mm)의 층류 저항이 작아 시간 상수 3 ns | 가는 관 (d 6 mm, L 1.57 m)으로 바꿈 | 해결 |
| F2 기준해가 흐름 반전에서 걸음 6만 번 실패 | 기본 단면 변화 표의 Δp(ṁ)가 단조롭지 않아 해가 여럿 (아래) | F2는 완만한 표를 씀 | 받아들임 |
| 확대 방향 기본 표에서 Δp > 0의 해가 없음 | K_e(0.65) < 1 − R²이면 확대 쪽 압력 회복이 손실보다 큼 | 면적비를 바꿈 (R = 0.67) | 받아들임 |

**단조롭지 않은 표:** 표 모드의 손실 Δp = K(Re) ṁ √(ṁ² + ṁ_th²)/(2ρ̄S²)에서 K(Re)가 Re에 따라 빨리 줄면 dΔp/dṁ < 0이 된다.
기본 표 (Area Change 축소 Re 10~20에서 5 → 2.7, Local Resistance Re 20~30에서 2.7 → 1.8)는 ṁ ≈ 0 근처에서 그렇다.
그러면 같은 Δp에 ṁ이 여럿이고 해가 갈래를 건너뛴다.
2026-12-18 확인: Local Resistance는 다른 꼴 (Δp/(Δp² + Δp_cr²)^(1/4))이라 기본 표에서 해가 하나다. Area Change는 이 꼴이 맞다.

## 질문

없음.
