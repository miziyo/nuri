# 502c 실린더 쿠션 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/cylinder_cushion.jl`에서 [등온 액체](https://www.mathworks.com/help/hydro/ref/cylindercushionil.html), [위치 기반 등온 액체](https://www.mathworks.com/help/hydro/ref/cylindercushionilpb.html), [열액체](https://www.mathworks.com/help/hydro/ref/cylindercushiontl.html) 실린더 쿠션을 구현했다.
플런저 위치는 상대 속도를 적분해서 구한다. 위치 기반 형식은 두 절점의 시작 위치 차를 읽는다.
고정 구멍, 가변 간극, 체크 밸브의 질량 유량을 합산한다. 열액체의 각 유로는 독립된 에너지 평형과 풍상 온도를 갖는다.

## 테스트 결과

MATLAB R2026a에서 `simscape_lib_fluid_systems_cylinder_cushion()`을 실행했다.
세 형식 모두 압력차 −200, 200, 35, 10.225, 99.775 kPa를 사용했다. 열액체는 추가로 −200, 200, 1000, 100, 10 Pa도 측정했다. 두 저수조 온도는 330 K와 310 K다.
속도 입력은 진폭 0.014 또는 0.02 m/s, 주파수 1 Hz인 정현파다. 매 회로에서 1초 동안 101시점을 비교했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 299/299 |
| Simscape 대조 | 130/130 |
| IL 및 IL-PB 질량 유량 최대 정규화 오차 | 1.22e-9 이하 |
| TL 질량 및 에너지 유량 최대 정규화 오차 | 1.74e-9 이하 |

각 신호의 최대 절대 차이를 Simscape의 최대 절댓값으로 나눴다. 허용치는 1e-8이다. 단위 검사에는 체크 밸브의 개방 시작과 끝, 평활 구간, 영압차, 작동 방향, 위치 상태와 중심 차분 야코비안이 포함된다. 공간 격자는 쓰지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_cushion_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_cushion_il_pb.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_cushion_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_cylinder_cushion.jl
```

## 명세와 다른 점

IL-PB는 피스톤이 F에 연결되는 기본 형식을 대조했다. 열액체 물성은 물, 등온 액체는 870 kg/m³, 1.5 GPa, 2e-5 m²/s인 공기 없는 액체로 검증했다. 개별 쿠션의 변위와 유량을 대조했으며 작동기 전체의 충돌 응답은 별도 시험 대상이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 간극 전환 부근의 오차 0.252% | 일반 밸브의 쌍곡선 평활식을 사용했다 | 포화 구간 양쪽에 이차식을 쓰고 중간 기울기를 보정했다. 다른 압력차와 속도에서도 확인했다 | 해결 |
| 열액체 유량과 에너지 오차 0.64% | 압력 회복을 적용하고 세 경로의 저항식을 같게 두었다 | 고정 구멍은 압력 회복이 없는 국부 조임, 가변 간극과 체크 밸브는 압력차를 평활화한 오리피스로 분리했다 | 해결 |
| 작은 압력차에서 오차 재발 | 두 포트의 동점성 계수를 보간한 뒤 평균했다 | R2026a의 유로별 기록과 대조해 점성 계수 μ를 평균한 뒤 평균 밀도로 나누고 야코비안도 고쳤다 | 해결 |

## 질문

없음
