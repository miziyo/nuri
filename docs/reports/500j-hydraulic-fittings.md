# 500j 구형 유압 이음 5종 보고서

## 구현한 것

`hydraulic_fittings.jl`에 [국부 저항](https://www.mathworks.com/help/hydro/ref/localresistance.html), [엘보](https://www.mathworks.com/help/hydro/ref/elbow.html), [급격 단면 변화](https://www.mathworks.com/help/hydro/ref/suddenareachange.html), [점진 단면 변화](https://www.mathworks.com/help/hydro/ref/gradualareachange.html), [굽은 관](https://www.mathworks.com/help/hydro/ref/pipebend.html)을 추가했다. 앞의 네 부품은 압력비 또는 임계 레이놀즈 수에 따른 전이 압력으로 정·역방향의 손실 계수를 연결한다. 굽은 관은 길이 r θ인 관의 마찰과 곡률 저항을 직렬로 더한다.

## 테스트 결과

`simscape_lib_fluid_systems_hydraulic_fittings()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 다섯 부품에 각 12개씩 총 60개 회로를 썼다. 101시점에서 체적·질량 유량을 확인하고 0.5 Pa 미세 차압, 역류, 영 차압, 주기적 압력 반전, 물성·거칠기·직경·각도 변경을 검사했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 야코비안 차분 | 467/467 |
| 밀집·희소 해법 Simscape 비교 | 850/850 |
| CLI 예제 | 5/5 |
| 참조 CSV 재생성 | 60개 SHA-256 일치 |

참조 신호의 최대 절댓값으로 나눈 최대 차이는 4.34×10⁻¹⁰ 미만이다. 영 차압에서는 절대 오차가 10⁻¹² 미만이었다. 굽은 관에는 벽 마찰이 층류·천이·난류에 있는 경우와 반전 직전의 작은 유량을 넣어 압력식과 역함수를 서로 대조했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/local_resistance_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/elbow_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/sudden_area_change_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/gradual_area_change_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/pipe_bend_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_hydraulic_fittings.jl
```

## 명세와 다른 점

국부 저항과 두 단면 변화의 사용자 표, 굽은 관의 압축성은 제외했다. 지름과 굽힘 반지름 비가 Crane 표의 범위를 벗어난 경우는 검증하지 않았다. 엘보와 굽은 관은 온라인 식 θ(0.0142 − 3.703×10⁻⁵ θ) 대신 R2026a와 일치한 기존 `keller_angle_correction`을 썼다. 90°의 10 mm 매끈한 엘보에서 확인한 K는 약 0.87896이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 굽은 관 4개 조건에서 두 해법의 유량 오차가 최대 3.01×10⁻⁵ | 압력식 잔차가 전체 회로의 종료 조건을 만족해도 저유량의 상대 오차가 컸다 | 곡률 저항만으로 상한을 구한 뒤 단일 부품에서 Newton 법과 이분법으로 유량을 풀었다. 기존 비교 허용치 10⁻⁷을 그대로 사용했다 | 해결 |

## 질문

없음
