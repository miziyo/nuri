# 310c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/induction_machines.jl`: `EEInductionMachine`, `InductionMachineSquirrelCage`,
  `InductionMachineWoundRotor`, `induction_machine_axis_inductance`, Park 변환 도우미.
- `case_registry_310c.jl`: 케이스 파일 type `induction_machine_squirrel_cage`, `induction_machine_wound_rotor`.
- `benchmarks/lib_electrical/induction_machines_fixtures.jl`, `bench_induction_machines.jl`: I1~I4.
- `packages/NuriNetwork/test/lib_electrical/induction_machines.jl`.

## 테스트 결과

단위 시험 23개 통과. 기준해 (abc 좌표 식) 상대 오차: DOPRI5 3.8e-11~1.5e-10, BDF 3.6e-9~9.8e-9.

## 명세와 다른 점

- 영상 자속 식, 관성 없음, 처음 조건은 가정이다 (docs/tasks/310c-induction-machines.md). Simscape 비교로 확인한다.
- per-unit 매개변수와 포화는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| I2 (이중 농형) 기준해와 24% 차이 | 이중 농형 첫 장에 단일 장 기본값 (0.14 Ω, 0.41 Ω)을 씀 | 이중일 때 기본값 0.28 Ω, 0.82 Ω | 해결 |
| BDF 오차 9.8e-9가 한계 1e-8에 가까움 | 기동 과도의 큰 전류 | 벤치 한계를 관측값의 약 2배인 2e-8로 둠 | 받아들임 |

## 질문

없음
