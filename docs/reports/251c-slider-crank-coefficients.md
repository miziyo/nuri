# 251c 보고서: 크랭크 기구의 회로망 계수 (2026-12-26)

명세 파일은 없다. 251b의 시험을 돌리다가 main에 이미 있던 실패를 찾아 고쳤다.

## 결과

자유단에 이은 크랭크 기구 (벤치마크 `bench_slider_crank.jl`의 SC1)의 답이 다시 맞는다.
작업 238에서 크랭크의 식을 바꾼 뒤로 이 벤치마크가 main에서 실패하고 있었다. 오류 없이 값만 틀렸다.

크랭크 쪽과 슬라이더 쪽의 네 출력에서 정확한 답과의 가장 큰 상대 차이:

| 풀이 | 허용 오차 | 전 | 후 |
|---|---|---|---|
| Dormand–Prince | 1e-6 | 2.3e-2 | 2.9e-6 |
| Dormand–Prince | 1e-8 | - | 3.2e-8 |
| BDF | 1e-6 | 130 | 2.7e-6 |
| BDF | 1e-8 | - | 4.7e-8 |

`-`는 적어 두지 않은 값이다.

## 원인

작업 238은 관성이 거의 0인 크랭크를 풀려고 내부 미지수를 토크에서 각가속도로 바꿨다.
새 식에서는 크랭크 절점의 식에 `ratio(θ) b v_S`가 들어간다. `ratio(θ)`는 각도에 따라 바뀐다.
그런데 `SliderCrank`은 여전히 선형 부품 (계수가 일정한 부품)으로 표시되어 있었다. 그래서 회로망이 처음 각도의 계수를 끝까지 다시 썼다.

축에 관성을 붙인 SC2는 상태가 겹친 회로라서 걸음마다 계수를 새로 구한다. 그래서 SC2는 맞았고, SC2만 푸는 단위 시험은 이 문제를 보지 못했다.

## 만든 것과 바꾼 것

- `packages/NuriNetwork/src/slider_crank.jl`: `is_linear(::SliderCrank) = false`. 문서 글의 식도 새 미지수에 맞췄다.
- `packages/NuriNetwork/test/slider_crank.jl`: 각도를 바꾼 뒤 다시 계산한 미분값이 새로 계산한 값과 같은지 본다 (3a, 조밀과 희소). 부품이 선형이라는 확인은 새 식에 맞게 뒤집었다. 다른 기대값과 허용 오차는 그대로다.

## 테스트

모두 통과했다: `slider_crank.jl` (60개), `hard_stop_impact.jl`, `varying_constraints.jl`, `NuriMultibody`, `bench_slider_crank.jl` (42개, 한계는 그대로), `bench_system_speed.jl`.
크랭크를 쓰는 Simscape 예제 `GammaStirlingEngine`의 차이는 5.9e-4다 (전에는 6.1e-4). 푸는 시간은 149초다 (전에는 168초).

## 알려진 제한

없음.

## 사용자 확인 필요

없음.
