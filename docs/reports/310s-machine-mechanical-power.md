# 310s 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/machine_mechanical_power.jl`: `MachineMechanicalPower` (관성, 감쇠, 전력/속도
  토크, 최대 토크 제한), 보조 함수 `machine_mechanical_torque_N_m`.
- `case_registry_310s.jl`: 케이스 파일 type `machine_mechanical_power`.
- `benchmarks/lib_electrical/machine_mechanical_power_fixtures.jl`, `bench_machine_mechanical_power.jl`: G1, M1, L1.
- `packages/NuriNetwork/test/lib_electrical/machine_mechanical_power.jl`.

## 테스트 결과

단위 시험 22개 통과. 작업 폴더 전체 1389개, 정리 규칙 9959개 통과. 기준해 상대 오차: DOPRI5 2.9e-11~2.4e-10, BDF 9.3e-10~3.2e-9. 기본값 H 3.525 s, D_pu 0.01에서
D = 39.0509 N m s/rad로 문서의 SI 기본값과 같다. J는 27531 kg m²로 문서 기본 27548과 6e-4 다르다 (문서 H 3.525가
반올림 값).

## 명세와 다른 점

- 최대 토크 제한은 |P/ω| ≥ T_pk에서 T_pk sign(P) sign(ω)로 자른다 (문서는 "peak torque limit"만 말한다). ω = 0이면
  sign(ω) = 1로 둔다.
- 관성과 감쇠는 R과 C의 상대 속도에 건다 (문서는 블록이 기계 기준을 품는다고 쓴다; C를 접지에 이으면 같다).

## 겪은 문제

없음

## 질문

없음
