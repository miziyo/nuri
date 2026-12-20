# 504a 등온 액체 축압기 보고서

## 구현한 것

[기체식](https://www.mathworks.com/help/hydro/ref/gaschargedaccumulatoril.html)과 [스프링식](https://www.mathworks.com/help/hydro/ref/springloadedaccumulatoril.html)의 압력과 질량 수지를 SI 단위로 작성했다. 질량을 상태로 두고 양방향 유량을 적분한다. 압축성 액체에서는 m = ρ(p(V))V를 구간 제한 뉴턴법으로 풀고 비압축성에서는 예압에서의 밀도를 고정한다. 기체식은 폴리트로픽 압축, 스프링식은 선형 힘을 쓴다. 양쪽에 끝 접촉 강성을 더한다.

## 테스트 결과

`simscape_lib_fluid_systems_accumulator_il()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 종류별 10회, 101시점에서 압력과 유량을 비교했다. 압축성 켜기·끄기, 위아래 끝의 출입, 초기 압력, 탄성계수, 기체 지수, 공기 혼입, 저장조와 저항이 물린 충전을 검증했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 627/627 |
| Simscape와 해석해 벤치마크 | 138/138 |
| 기체식 최대 정규화 오차 | 3.81e-9 미만 |
| 스프링식 최대 정규화 오차 | 2.81e-9 미만 |
| CLI 예제 | 2/2 |

신호별 최대 절대 오차를 기준 신호의 최대 절댓값으로 나눠 1e-7 미만인지 검사했다. 비압축성 2·7·8번에서는 정현파 유량을 직접 적분해 계산한 압력과의 정규화 오차도 1e-9 미만이다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/gas_charged_accumulator_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/spring_loaded_accumulator_il.toml
julia --project=. benchmarks/lib_fluid_systems/bench_accumulator_il.jl
```

## 명세와 다른 점

초기 액체 체적을 지정한다. Simscape의 초기 압력·질량 우선순위 조합은 검증 범위 밖이다. 기체 용적이 사라지거나 최저 유효 압력 아래로 내려가는 사용은 허용하지 않는다. 전체 저장소 검증과 병합은 별도다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기체식 위쪽 접촉의 시험 시작 압력이 4.42 GPa | 전체 용적 4 L 중 최소 기체 용적 3 L를 빼지 않고 초기 액체량을 정했다. | 액체 0.99 L로 시작해 최대 1 L 경계를 양방향으로 통과하도록 회로를 고쳤다. | 해결 |

## 질문

없음
