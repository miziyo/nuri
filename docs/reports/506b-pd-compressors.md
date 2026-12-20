# 506b 기체·습공기·2상 유체 용적식 압축기 보고서

## 구현한 것

[Positive-Displacement Compressor (G)](https://www.mathworks.com/help/hydro/ref/positivedisplacementcompressorg.html), [(MA)](https://www.mathworks.com/help/hydro/ref/positivedisplacementcompressorma.html), [(2P)](https://www.mathworks.com/help/hydro/ref/positivedisplacementcompressor2p.html)에 대응하는 Julia 부품 3개를 등록했다. 회전당 용량(m³/rad)을 주거나 공칭 유량·회전수에서 환산한다. 체적 효율은 잔류 체적 또는 압력비·회전수 2차원 표로 구한다. 폴리트로픽 모델은 온도 변화에 따른 유체 전엔탈피와 축의 압축 일을 따로 계산한다. 등엔트로피 모델은 기체·습공기·2상 유체의 공칭 입출구 상태로 잔류 체적을 결정하고, 실제 입구에서 등엔트로피 출구를 풀어 전엔탈피 증가량을 구한다.

## 테스트 결과

`simscape_lib_fluid_systems_pd_compressors()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 유체마다 48회로, 101시점의 질량·에너지 유량, 축 토크, 온도와 습공기 수증기 유량을 비교했다. 조밀·희소 솔버에서 신호별 최대 상대 오차가 3.32×10⁻¹² 이내였다. 영 신호는 절대오차를 검사했다. 등엔트로피 회로에서는 축동력에 기계 효율을 곱한 값이 유체 동력과 일치하는지도 확인했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 335/335 |
| Simscape 비교 | 4,122/4,122 |
| CLI 예제 | 3/3 |
| 참조 CSV 재생성 | 144개 SHA-256 일치 |

기체 1번의 축동력은 379.768 W, 유체 동력은 198.485 W다. 폴리트로픽 일과 열교환을 포함하는 전엔탈피 변화는 다르다. 두 값의 차이 전체를 축 마찰로 해석하면 안 된다. 정지 20번은 압력차가 남아 토크가 있어도 축동력은 0이다. 역회전과 압력 강하는 기본 모드에서 진단하고 `model="simscape_r2026a"`에서 비교했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/pd_compressor_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/pd_compressor_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/pd_compressor_2p.toml
julia --project=. benchmarks/lib_fluid_systems/bench_pd_compressors.jl
```

## 명세와 다른 점

2상 유체는 물의 증기 구간만 확인했다. 온도 기반 냉동 사이클의 공칭 증발·응축 조건, 습공기 미량 기체·물방울, 실제 장비별 손실·열전달은 범위 밖이다. 2상 압축기의 최종 입출구가 증기 영역을 벗어나면 중단한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 습공기 저장조 포화 초과 | 압력비 6·8·12 및 5.7에서 310 K의 출구 저장조 비습도 0.007이 포화 비습도를 넘었다. | 해당 시험의 출구 저장조 비습도를 0.002로 지정했다. | 입력 수정 |
| 습공기 47번 출구 온도 초과 | 초기 입구 312 K 조건에서 물성표 상한 623.15 K를 넘었다. | 47번의 입구를 285 K, 비습도 0.003으로 지정했다. | 입력 수정 |
| 2상 유체 25번의 특이 행렬 | 반복 도중 포화 구간에서 온도의 내부 에너지 미분이 0이었다. | 온도 식은 증기 첫 구간 기울기를 연장하고 최종 증기 범위를 따로 검사했다. | 해결 |
| 질량 유량 수치 미분의 소거 오차 | 큰 전엔탈피 두 값의 차에 비해 유량 변화가 지나치게 작았다. | 다섯 간격을 비교하고 유량 열에 두 간격의 4차 중심 차분을 적용했다. 허용오차는 그대로다. | 해결 |

## 질문

없음
