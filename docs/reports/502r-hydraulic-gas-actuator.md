# 502r 유압과 기체 복동 작동기의 압력 기준과 변위 보고서

## 구현한 것

`hydraulic_gas_actuator.jl`에서 [Double-Acting Actuator (H-G)](https://www.mathworks.com/help/hydro/ref/doubleactingactuatorhg.html)를 유압·기체 변환기와 병진 끝단, 변위 센서로 조립했다. 방향 부호 ε를 적용한 구동력은 ε[S_A p_A − S_B(p_B − p_env)]이다. A에 게이지 압력, B에 절대 압력을 쓰고 환경 압력은 B에만 적용한다. A에서 잰 거리의 크기가 두 챔버의 초기 체적을 정한다.

## 테스트 결과

`simscape_lib_fluid_systems_hydraulic_gas_actuator()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 17개 회로에서 방향, 끝단 접촉, 챔버 면적, 초기 압력, 혼입 공기, 압축성, 주변 압력과 변위 표시 기준을 바꿨다. A의 체적·질량 유량, 반력과 변위, B의 질량·에너지 유량, 압력과 온도를 대조했다. 압축성 회로는 공급 저항에서 구한 챔버 압력으로 힘 평형을 확인했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 157/157 |
| 밀집·희소 해법 Simscape 비교와 평형식 | 494/494 |
| CLI 예제 | 1/1 |
| 참조 CSV 재생성 | 17개 SHA-256 일치 |

최대 상대 오차는 12번의 기체 에너지 유량에서 4.32×10⁻⁸ 미만이었다. 3번은 0.1 m 상한을 약 0.2 mm 넘고, 접촉을 포함한 반력 오차는 2.28×10⁻⁸ 미만이었다. 17번은 환경 압력이 0 Pa다. 이 경우에도 실제 기체 압력은 양수다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_h_g.toml
julia --project=. benchmarks/lib_fluid_systems/bench_hydraulic_gas_actuator.jl
```

## 명세와 다른 점

기본 기체 물성, 부드러운 끝단, 단열 벽에서 시험했다. `from_zero`는 R2026a가 향후 제거 가능성을 경고한 표시 옵션이다. 초기 거리의 부호는 설치 방향으로 정하며 거리 자체는 음수를 허용하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변위 표시 기준을 반대쪽 포트로 해석 | R2026a 열거값은 FromA와 FromZero다 | 13~16번에서는 양의 초기 거리 0.037 m를 유지하고 센서의 시작값만 0으로 했다. 설치 방향과 압축성을 각각 바꿨다 | 해결 |
| 0 Pa의 환경 압력과 강성 0의 허용 조건이 달랐다 | 일반 끝단 부품은 강성 0을 허용한다 | R2026a에서 두 매개변수를 분리 시험했다. H-G는 강성이 양수여야 하고 환경 압력은 0을 허용한다 | 해결 |

## 질문

없음
