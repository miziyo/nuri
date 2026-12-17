# 203 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/parameter_checks.jl`: 양수·0 이상 매개변수 검사 함수 (작업 폴더 공용).
- `packages/NuriNetwork/src/lib_driveline/vehicle_body.jl`: `VehicleBody`.
- `packages/NuriNetwork/src/lib_driveline/tires.jl`: `MagicFormulaCoefficients`, `TireRoadInteractionMagicFormula`, `TireMagicFormula`, `TireSimple`.
- `packages/NuriNetwork/test/lib_driveline/vehicle_tires.jl`: 포트, Magic Formula 기울기와 홀함수 성질, 미끄럼, 공기 저항, 매개변수 검사.
- `benchmarks/lib_driveline/vehicle_tires_fixtures.jl`, `bench_vehicle_tires.jl`: 모델 V1~V3.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 통과.

| 모델 | DOPRI5 | BDF |
|---|---|---|
| V1 차체 감속 | 1.5e-12 | 2.3e-10 |
| V2 Magic Formula 타이어 | 7.0e-10 | 8.0e-11 |
| V3 단순 타이어 | 6.0e-13 | 7.3e-11 |

Simscape 비교: CSV가 없어 건너뛰었다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| V3 기준해가 3% 어긋났다 | 기준해 우변에서 dx/dt = x (위치)로 잘못 썼다 | dx/dt = V로 고쳤다. 블록 쪽은 질량으로 바꿔 넣은 대조 모델과 해석해가 맞았다 | 해결 |
| 차체 하중 출력을 타이어 입력에 이으면 대수 고리가 된다 | 하중이 견인력에, 견인력이 하중에 달린다 | 시험은 일정한 하중으로 한다. 고리 풀이는 시스템 쪽 대수 고리 처리에 맡긴다 | 받아들임 |

## 질문

없음
