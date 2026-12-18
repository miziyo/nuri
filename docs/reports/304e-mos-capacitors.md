# 304e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/mos_capacitors.jl`: `MOSCapacitor`, `NMOSCapacitor`, `PMOSCapacitor`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_304e.jl`: 케이스 파일 type `nmos_capacitor`, `pmos_capacitor`.
- `benchmarks/lib_electrical/mos_capacitors_fixtures.jl`, `bench_mos_capacitors.jl`: 시험 모델 M1, M2.
- `packages/NuriNetwork/test/lib_electrical/mos_capacitors.jl`.
- `diodes.jl`: 용량이 있는 `SpiceDiode`에 `has_state_dependent_coefficients`를 더했다 (dv/dt의 1/C(v)가 상태에 따른다).

## 테스트 결과

단위 시험 14개 통과. 기준해 상대 오차 (DOPRI5 / BDF): M1 1.7e-9 / 5.9e-10, M2 1.9e-9 / 3.9e-10. 304c 시험·벤치마크 다시 통과.

## 명세와 다른 점

- 표 선택지가 없다 (docs/tasks/304e).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 오차가 다른 모델보다 크다 (1e-9) | 저주파 반전에서 용량이 V_th에서 C_dep → C_ox로 뛴다 | 한계 1e-8 안이라 그대로 둔다 | 받아들임 |

## 질문

없음
