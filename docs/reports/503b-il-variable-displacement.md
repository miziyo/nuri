# 503b 가변 용량 펌프·모터 (IL) 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_variable_machines.jl`에 VariableDisplacementPumpIL과 VariableDisplacementMotorIL을 구현했다. A, B는 등온 액체, R, C는 회전축 포트다. 변위 용량 D [m³/rad]를 신호로 받는다.
- 고정 용량 모델과 잔차와 야코비안 계산을 공유한다. 공칭 용량으로 누설 계수를 정하고 압력 마찰에는 실제 용량 비의 절댓값을 곱한다. D가 0이어도 압력차가 있으면 누설이 남는다.
- 기준식은 MathWorks [펌프](https://www.mathworks.com/help/hydro/ref/variabledisplacementpumpil.html)와 [모터](https://www.mathworks.com/help/hydro/ref/variabledisplacementmotoril.html)의 해석 손실 모델을 따랐다.

## 테스트 결과

MATLAB R2026a에서 `simscape_lib_fluid_systems_variable_il()`로 각 모델의 101개 시점을 기록했다.
3 MPa와 7 MPa 저수조, 120 rad/s 회전축, 30 sin(2πt) cm³/rev 용량을 사용했다.
Julia에서는 `benchmarks/lib_fluid_systems/bench_variable_il.jl`이 실제 TOML 회로를 풀고 각 신호의 최대 절대 차이를 Simscape의 최대 절댓값으로 나눈다. 기준은 1e-8이다.

| 회로 | A 질량 유량 | R 토크 |
|---|---:|---:|
| 펌프 | 3.17e-16 | 3.27e-16 |
| 모터 | 3.16e-16 | 3.32e-16 |

단위 검사 236개와 회로 비교 검사 210개가 통과했다. 단위 검사에는 역회전, 영점, 공칭 용량과 고정 용량의 일치, 포트 보존, 소산 전력, 중심 차분 야코비안이 포함된다. 대수식 부품이므로 격자 수렴 차수는 해당하지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_pump_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_motor_il.toml
julia --project=. benchmarks/lib_fluid_systems/bench_variable_il.jl
```

## 명세와 다른 점

503의 고정 용량 범위를 확장한 첫 구현이다. 표 기반 효율·손실, 외부 손실 입력, 고장 옵션은 지원하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변위 신호가 지나치게 작았다 | 단위 없는 PS 신호가 cm³/rev로 해석됐다 | MATLAB 진폭에 30을 주고 Julia에서만 SI로 환산했다 | 해결 |
| 고정 용량 단독 시험에서 BDF 이름을 찾지 못했다 | 임시 실행기에서 가져오지 않았다 | 실행기에 BDF를 추가하고 고정·가변 검사를 함께 재실행했다 | 552개 통과 |

## 질문

없음
