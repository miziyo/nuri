# 310y 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/wind_turbine.jl`: `WindTurbineMechanical` (관성 선택), C_p 표 보간
  `wind_turbine_power_coefficient`, 토크 `wind_turbine_torque_N_m` (∂T_a/∂ω 포함, 관성 없을 때 야코비안).
- `case_registry_310y.jl`: 케이스 파일 type `wind_turbine_mechanical`.
- `benchmarks/lib_electrical/wind_turbine_fixtures.jl`, `bench_wind_turbine.jl`: W1, I1.
- `packages/NuriNetwork/test/lib_electrical/wind_turbine.jl`.

## 테스트 결과

단위 시험 15개 통과. 기준해 상대 오차: DOPRI5 최대 3.4e-9, BDF 최대 1.2e-9. 작업 폴더 전체 1509개, 정리 규칙 10434개 통과.

## 명세와 다른 점

- 토크 매끄럽게 하기 식이 문서에 없다. T_a = P_s ω/(ω² + ω_thr²)로 두었다 (회전 속도 문턱 매개변수를 쓰는 가장 단순한 꼴).
- 기본 C_p 표: 문서는 β = 0 행과 마지막 행 (−0.01)만 보여 준다. 가운데 행은 두 행을 β로 선형 보간했다. Simscape
  기본 표와 다르므로 비교 때는 표를 직접 준다.
- 포트 R 하나 (기준 대비 속도)다. 문서의 "shaft-to-case" 속도의 case 포트는 목록에 없다.
- 추력 출력은 없다 (문서 포트 목록에 없음).

## 겪은 문제

없음

## 질문

없음
