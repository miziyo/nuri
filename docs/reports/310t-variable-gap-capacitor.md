# 310t 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/variable_gap_capacitor.jl`: `VariableGapCapacitor` (상태 전하 Q, 변위 x,
  내부 미지수 전류), 보조 함수 `variable_gap_capacitance_F`, `variable_gap_force_N`.
- `case_registry_310t.jl`: 케이스 파일 type `variable_gap_capacitor`.
- `benchmarks/lib_electrical/variable_gap_capacitor_fixtures.jl`, `bench_variable_gap_capacitor.jl`: V1, D1, I1.
- `packages/NuriNetwork/test/lib_electrical/variable_gap_capacitor.jl`.

## 테스트 결과

단위 시험 12개 통과. 작업 폴더 전체 1401개, 정리 규칙 10022개 통과. 기준해 상대 오차: DOPRI5 6.3e-11~2.0e-9, BDF 4.0e-9 (V1, I1), 7.9e-8 (D1, 감쇠비 0.01 고주파 진동).

## 명세와 다른 점

- 변위 x = ∫(v_R − v_C) dt (처음 0)로 둔다. 문서는 x의 정의를 쓰지 않는다. x가 양수면 간격이 커진다.
- 힘 q는 R → C로 흐르고 양수면 두 판을 당긴다 (정전 인력과 유전체 탄성 둘 다). 에너지 W = Q²(d + x)/(2 ε₀ ε A)에서
  −∂W/∂x와 같은 방향이다.
- 전류 식은 문서에 없어 dQ/dt = i, Q = C V로 둔다.
- 간격 d + x ≤ 0이면 `ConvergenceError`를 던진다 (문서에 접촉 처리 없음).
- ε₀ = 8.854187817e-12 F/m (문서에 값이 없다).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 처음 시험 모델 (V_0 50 V, 진폭 20 V)에서 기준해가 걸음 실패 | 판이 당김 불안정 (간격 1/3)을 넘어 붙음 | 전압을 30 V ± 10 V로 낮춤 | 해결 |
| D1 BDF 오차 7.9e-8 | 고유 진동수 1.6 kHz, 감쇠비 0.01의 약한 감쇠 진동 | 한계를 따로 둠 (DOPRI5는 1.5e-9) | 받아들임 |

## 질문

없음
