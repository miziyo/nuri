# 501f 구형 유압 관의 압축성, 벽 탄성, 관성과 고도 보고서

## 구현한 것

`pipelines_h.jl`에서 [유압 관](https://www.mathworks.com/help/hydro/ref/hydraulicpipeline.html), [고정 고도 저압 관](https://www.mathworks.com/help/hydro/ref/hydraulicpipelp.html), [가변 고도 저압 관](https://www.mathworks.com/help/hydro/ref/hydraulicpipelpwithvariableelevation.html), [분할 관](https://www.mathworks.com/help/hydro/ref/segmentedpipeline.html), [분할 저압 관](https://www.mathworks.com/help/hydro/ref/segmentedpipelp.html)을 구현했다. 체적실 N개의 체적은 각각 AL/N이다. 저항은 등가 길이를 포함한 전체 길이의 1/(N+1)을, 관성은 실제 길이의 1/(N+1)을 쓴다. 높이 차도 각 가지에 나눴다.

## 테스트 결과

`simscape_lib_fluid_systems_pipelines_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 종류마다 16개, 총 80회로의 0~20 ms 구간에서 0.2 ms 간격으로 양 끝의 체적·질량 유량을 비교했다. 양방향 압력, 사인파, 고도 차, 혼입 공기, 유체 변경, 원형·비원형 단면과 탄성 벽, 1~3개 분할 및 초기 유량을 포함했다.

| 검사 | 결과 |
|---|---:|
| 저장량, 관성 동력, 정수압, 야코비안 | 198/198 |
| 밀집·희소 회로 비교 | 1,568/1,568 |
| CLI 예제 | 5/5 |
| 참조 CSV 재생성 | 80개 SHA-256 일치 |

최대 상대 오차는 분할 관 10번 출구에서 1.96×10⁻⁹ 미만이다. 추가로 6개 분할까지 서로 다른 초기 압력을 주고 모든 가지에서 입력 동력이 마찰 손실과 관성 에너지 증가율의 합과 같은지 확인했다. 탄성 벽일 때 관경 증가에 따른 체적 변화와 압축성을 모두 포함했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/hydraulic_pipeline.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/hydraulic_pipe_lp.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_elevation_hydraulic_pipe_lp.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/segmented_pipeline.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/segmented_pipe_lp.toml
julia --project=. benchmarks/lib_fluid_systems/bench_pipelines_h.jl
```

## 명세와 다른 점

일반·저압 단일 체적실 관은 관성을 제외한다. 분할 관은 원형 단면이고 고정 고도만 지원한다. 비원형 관은 강체 벽이다. R2026a에서 비원형 선택 시 무시하는 탄성 벽 옵션은 Julia에서는 함께 지정할 수 없다. `initial_pressure`와 `p0_vec`는 단일값 또는 각 구간의 초기 압력 벡터를 받는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 탄성 벽 일반 관과 저압 관의 시작 유량이 달랐다 | 일반 관의 초기 직경 증가는 계수와 초기 압력의 곱이고 저압·분할 관은 0이었다 | 16번 층류 해를 독립적으로 대조한 뒤 시작 상태를 구분했다 | 해결 |
| 일반 관 비원형 조건의 마스크 값 오류 | 열거형은 noncircular 소문자를 사용한다 | R2026a에서 확인해 재생성했다 | 해결 |

## 질문

없음
