# 502b 실린더 마찰 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/cylinder_friction.jl`에서 [IL](https://www.mathworks.com/help/hydro/ref/cylinderfrictionil.html), [IL-PB](https://www.mathworks.com/help/hydro/ref/cylinderfrictionilpb.html), [TL](https://www.mathworks.com/help/hydro/ref/cylinderfrictiontl.html) 세 형식의 잔차와 야코비안을 구현했다.
두 압력으로 쿨롱 힘 F_C = F₀ + k Σ max(pᵢ − p_env, 0)을 구한다. 각 포트에서 환경 압력을 초과하는 값만 사용하는 동작은 R2026a 저압 비교에서 확인했다. 상대 속도에 따른 쿨롱·스트리벡 응답에 점성력을 더한다.
액체 포트는 압력만 읽는다. 열액체의 온도 미분, 질량 및 에너지 유량은 모두 0이다.

## 테스트 결과

MATLAB R2026a에서 `simscape_lib_fluid_systems_cylinder_friction()`을 실행했다.
상대 속도는 0.2 sin(2πt) m/s다. 1초 동안 0.01초마다 힘을 기록했다.
기본 회로의 저수조 압력은 3 MPa와 2 MPa다. 세 회로 모두 0.25초에 47.01056 N, 0.75초에 −47.01056 N을 기록했다.
저압 회로는 0.04 MPa와 0.7 MPa, 환경 압력 0.2 MPa를 사용했다. 예압력 12 N, 쿨롱 계수 4e-6 N/Pa, 이탈력 비 1.5, 이탈 속도 0.075 m/s, 점성 계수 50 N·s/m를 적용했다. 0.25초의 힘은 24.87914 N이었다.
아래 오차는 Julia와 Simscape 차이의 최대 절댓값을 Simscape 힘의 최대 절댓값으로 나눈 값이다.

| TOML 회로 | 시점 수 | 정규화 오차 | 허용치 |
|---|---:|---:|---:|
| cylinder_friction_il | 101 | 3.03e-16 이하 | 1e-8 |
| cylinder_friction_il_pb | 101 | 1.52e-16 이하 | 1e-8 |
| cylinder_friction_tl | 101 | 3.03e-16 이하 | 1e-8 |
| 저압 변형 3종 | 각 101 | 2.81e-16 이하 | 1e-8 |

단위 검사 188개와 회로 비교 검사 630개가 통과했다.
단위 검사에는 두 포트의 반작용, 정지와 역방향, 공통 속도 이동, 압력 기준 변경, 중심 차분 야코비안이 포함된다.
대수식 부품이므로 격자 수렴 차수는 해당하지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_friction_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_friction_il_pb.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_friction_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_cylinder_friction.jl
```

## 명세와 다른 점

두 압력 포트에 같은 유체를 쓰는 기본 설정만 검증했다. 서로 다른 유체를 지정하는 설정과 구형 Hydraulics 블록은 범위에서 제외했다.
마찰을 포함한 작동기 전체의 동특성은 별도 검증이 필요하다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 저압 회로에서 세 모델 모두 힘 오차 3.79% | 한쪽의 음수 게이지 압력이 다른 쪽의 밀봉 하중을 줄였다 | 각 포트에서 게이지 압력을 0 이상으로 제한하고 비활성 포트의 압력 미분을 0으로 바꿨다. 두 포트의 압력을 바꾼 단위 검사와 저압 회로 3개를 추가했다 | 해결 |
| 위치 기반 회로의 힘 방향 | 포트 순서는 B, F이고 일반 회로에서는 R, C다 | B에 기준점을 연결하고 F에서 힘을 읽었다. 속도의 양·음 구간에서 세 회로의 부호를 모두 비교했다 | 확인 |

## 질문

없음
