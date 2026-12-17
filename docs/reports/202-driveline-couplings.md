# 202 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/ratio_couplings.jl`: 유연 연결 식, `VariableRatioTransmission`, `UniversalJoint`.
- `packages/NuriNetwork/src/lib_driveline/torque_converter.jl`: `TorqueConverter` (해석 편미분).
- `packages/NuriNetwork/src/lib_driveline/flexible_shaft.jl`: 합성 부품 `FlexibleShaft`.
- `packages/NuriNetwork/test/lib_driveline/couplings.jl`: 포트, 속도비 성질, 편미분 차분 비교, 매개변수 검사.
- `benchmarks/lib_driveline/couplings_fixtures.jl`, `bench_couplings.jl`: 모델 C1~C4.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 처음 실행에서 정리 규칙 1건 (시험 파일의 `== false`)만 실패했다. `!is_linear(...)`로 고친 뒤 정리 규칙 검사를 다시 돌려 통과했다. 나머지 시험은 처음 실행에서 통과했다.

기준해 상대 오차 (rtol 1e-10):

| 모델 | DOPRI5 | BDF |
|---|---|---|
| C1 가변비 변속 | 9.1e-13 | 1.4e-9 |
| C2 유니버설 조인트 | 7.5e-11 | 3.1e-9 |
| C3 토크 컨버터 | 4.5e-8 | 3.6e-9 |
| C4 유연 축 | 2.6e-11 | 4.1e-10 |

Simscape 비교: CSV가 없어 건너뛰었다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 비가 바뀌는 이상 구속을 쓸 수 없다 | 회로망이 입력·상태로 바뀌는 구속의 종속 상태 미분을 지원하지 않는다 | 연결부 유연성 (k, c)을 둔다 | 우회 |
| C1 기준해 출력 순서가 틀렸다 | 운동 센서 두 개의 출력이 (ω_B, θ_B, ω_F, θ_F) 순서다 | 기준해에 각 상태를 더했다 | 해결 |
| 토크 컨버터 지연 선택지가 없다 | `.ssc`를 아직 못 봤다 | `.ssc` 확인 뒤 더한다 | 결정 대기 |

## 질문

없음
