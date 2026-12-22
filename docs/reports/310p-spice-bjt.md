# 310p 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/spice_bjt.jl`: 핵심 부품 `SpiceBipolarCore` (베이스 저항, 정적 전류,
  접합 전하), 합성 부품 `SpiceBipolarTransistor` (rc, re + 핵심), 생성자 `SpiceNPN`, `SpicePNP`, 보조 함수
  `spice_bjt_static`, `spice_bjt_base_resistance_Ohm`, `spice_depletion_charge_C`, `spice_bjt_substrate_capacitance_F`,
  `spice_junction_potential_V`.
- `case_registry_310p.jl`: 케이스 파일 type `spice_npn`, `spice_pnp`.
- `benchmarks/lib_electrical/spice_bjt_fixtures.jl`, `bench_spice_bjt.jl`: N1~N3, P1~P2.
- `packages/NuriNetwork/test/lib_electrical/spice_bjt.jl`.

## 테스트 결과

단위 시험 37개 통과. 기준해 상대 오차: 정적 (N1, N2, P1) 3e-16, 전하 DOPRI5 9.4e-12~6.1e-10, BDF 6.0e-10~1.9e-9.

## 명세와 다른 점

- 기판 전하 Q_cs는 SPICE3처럼 기판–안쪽 컬렉터 접합 (u_cs = p (V_S − V_c))으로 둔다. 문서 설명 문장은 sx–bx 사이
  용량이라고 쓰지만 매개변수 (CJS, VJS, MJS)와 식은 컬렉터–기판 접합이다.
- τ_F의 VTF는 매개변수 VTF (기본 ∞)다. 문서는 같은 이름을 열 전압 NF U_T에도 쓴다.
- τ_F의 I_be는 I_bef로 둔다 (문서에 정의 없음).
- IRB 유한 식의 I_B는 정적 베이스 전류다 (SPICE3과 같음). 음수면 0으로 본다.
- 접합 용량을 켜면 CJE, CJC, XCJC가 양수여야 한다 (0이면 용량 행렬이 특이). RB = RBM = 0이면 바깥 B-C 전하를
  안쪽에 합친다.
- 처음 조건을 끄면 접합 전압 상태는 0에서 시작한다. u_cs는 늘 0에서 시작한다.
- 잡음, 열 포트는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 전하 모드에서 회로망 Newton 수렴 실패 | 접합 전압이 상태인데 pnjlim 걸음 제한이 걸림 | 용량이 있으면 걸음 제한을 끔 (`SpiceDiode`와 같음) | 해결 |
| pF 용량·기본 RE 1e-4 Ω에서 BDF 시작 실패 | 시간 상수 ≈ 1e-15 s가 NuriODE BDF 최소 걸음 (≈ 3.5e-15 s)보다 작음 | 시험은 µF 용량과 RE 1 Ω을 씀 | 받아들임 |
| CJS 2 nF (기판 전하) 경우 BDF가 t = 0에서 걸음 실패, DOPRI5는 됨 | 원인 모름 (CJS 20 nF에서는 됨) | 시험은 큰 CJS를 씀 | 결정 대기 |
| 기준해 상대 오차 1e-6 | 기준해의 k, q 값이 Nuri 상수 (1.3806503e-23, 1.602176e-19)와 달랐음 | 같은 값으로 맞춤 | 해결 |
| 기준해 DOPRI5 시험 걸음에서 Newton 발산 | 강성 회로의 거부될 시험 상태 | 수렴 실패 시 ConvergenceError로 걸음 거부 | 해결 |

## 질문

없음
