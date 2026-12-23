# 508c System-Level Heat Exchanger (MA-MA, TL-MA)

## 범위

Simscape Fluids의 System-Level Heat Exchanger (MA-MA)와 (TL-MA) 2종. 파일
`packages/NuriNetwork/src/lib_fluid_systems/system_level_heat_exchangers_ma.jl` (생성 함수
`SystemLevelHeatExchangerMAMA`, `SystemLevelHeatExchangerTLMA`, 습공기 쪽 매질 `SystemLevelMoistAir`).
케이스 파일 type: `system_level_heat_exchanger_ma_ma`, `system_level_heat_exchanger_tl_ma` (키워드는 Julia 생성자와 같다).

부품은 508b `SystemLevelHeatExchanger`를 그대로 쓴다. 508b 파일의 회로망 부분 (배치, 포트 식, 상태 미분, 출력)을
쪽 종류별 함수로 나누어 습공기 쪽 (포트 절점 6, 내부 미지수 10, 상태 7, 출력 1)을 더했다.
508b G-G, TL-TL 결과는 나누기 전과 같다 (Simscape 비교 107행 숫자 같음).

원본은 보호된 `.sscp`다. 식은 공개 문서 (구간 열·벽 응결 식 구조)와 PC Simscape 블랙박스 기록 (R2026a, 2026-12-23,
MA-MA 36행, TL-MA 34행)으로 맞췄다. 보호 블록 내부를 여는 길 (simscape.modelInfo 등)은 쓰지 않는다.

## 식 (습공기 쪽)

기호: W = x/(1 − x) (건공기 1 kg당 수증기), h̄(T, W) = h(T, x)(1 + W) (건공기 1 kg당 엔탈피), N = 3 구간.

| 항목 | 식 | 출처 |
|---|---|---|
| 상태 | p, 구간 T_j, x_j (구간 부피 V/N) | 문서 (구간 3개) |
| 구간 입구 | 풍상 상태 (T_u, x_u): 구간 1은 포트 안쪽 상태, 그 밖은 이웃 구간 (508b 매끈한 무게) | 508b |
| c̄_p | (c_p(T_u, x_u)(1 + W_u) + c_p(T_j, x_j)(1 + W_j))/2 (건공기 기준) | 탐침 (정상 모델 비교) |
| UA | G Nu k̄ / N, Nu·Re는 508b 식, μ̄·k̄·Pr̄는 두 상태 평균 (Pr은 표 혼합) | 508b, 탐침 |
| 벽 비습도 | W_wall = min(W_u, W_s(p, T_w, RH_ws)) | 문서 |
| 벽 응결 | ṁ_c = (UA/c̄_p)(W_u − W_wall) | 문서 (구동 비습도 W_u는 탐침) |
| 구간 열 | Q_j = (UA/c̄_p)(h̄(T_w, W_wall) − h̄(T̄, W_u)) + ṁ_c h_l(T_w), T̄ = (T_u + T_j)/2 | 문서 + 탐침 |
| 벽 | Q₁,j + Q₂,j = 0 (벽 열용량 없음) | 508b |
| 구간 보존 | 알짜 질량 변화 D = (ṁ_A + ṁ_B − Σ(ṁ_c + ṁ_v))/N, 경계 유량 ṁ_k = ṁ_(k−1) − ṁ_c,k − ṁ_v,k − D | 가정 (정상 상태와 무관) |
| | 에너지: 들어옴 − 나감 + Q_j − ṁ_c h_l(T_w) − ṁ_v h_l(T_j), 수증기: 들어옴 − 나감 − ṁ_c − ṁ_v | 문서 |
| 체적 응결 | ṁ_v = 체적실 식 (RH_ws, τ = 1e-3 s) | 문서 |
| 압력 손실 | 508b 꼴 K ṁ√(ṁ² + ṁ_th²)/(4ρ̄), ρ̄ = 포트 안쪽 두 상태 밀도 평균 | 508b, 탐침 (Δp 998.45 Pa) |
| 포트 | 습공기 포트 대류, 안쪽 상태 ht_X = s ht_node + (1 − s) ht_end, x_X 같은 꼴, s = (M + ṁ)/(2M) | 508b G 쪽 꼴 |
| 명목 맞춤 | 정상 3구간 모델 (건공기 기준 보존, 감쇠 Newton)로 \|Q₁\| = Q_nominal, 두 쪽 명목 구간 UA 같음 | 508b + 탐침 |
| 명목 입구 습도 | 상대 습도 RH_in_nominal = 0.5 (p_in에서) | 탐침 (명목 행 4.6e-5) |

물방울로 실려 가는 몫 (fraction entrained)은 없다 (응결수는 모두 빠짐). Simscape 기록에서 이 매개변수는 정상 상태 값을
바꾸지 않았다. 미량 기체·물방울 상태는 Nuri 습공기 영역에 없다.

## 회로망 Newton 주의

벽 식은 이슬점 (x_s(p, T_w) = x_u)에서 기울기가 꺾이고 (응결 잠열) 그 아래는 볼록이다. 그대로 두면 시작 Newton이
벽 온도에서 이슬점 양쪽 두 값을 오가며 멈추지 않는다 (MA-MA 4행). `limit_newton_step!`이 이슬점을 건너는 벽 온도
걸음을 "이슬점에서 지금 거리의 절반만큼 건너간 점"으로 자른다. 포트 절점 압력 걸음은 한 번에 절반까지만 줄인다
(유량원 등엔트로피 식의 log(p)가 음의 압력을 받는 것을 막음).

## Simscape 비교 (benchmarks/lib_fluid_systems/bench_system_level_moist_air.jl)

기록 `benchmarks/data/simscape_lib_fluid_systems_508c_sl_{MAMA,TLMA}.csv`, 스크립트
`benchmarks/matlab/simscape_lib_fluid_systems_508c_sl_rows.m`. 회로: 저장조 (p_in, T_in, RH_in) → 유량원 → 블록 →
저장조, 면적 100 m², 습공기는 Nuri 표 (simscape_default 행만 Simscape 내장 표), 열액체는 Nuri 물 표.
교차 흐름 (Cross) 행은 뺀다.

| 블록 | 값 | 최대 상대 오차 | 행 |
|---|---|---|---|
| MA-MA | Q 명목 | 4.6e-5 | nominal_parallel |
| MA-MA | Q | 4.4e-3 | Q_nominal = 3 kW |
| MA-MA | 응결 W | 5.3e-2 | m1x2 (W = 1.5e-5 kg/s로 작음), 나머지 1.9e-2 이하 |
| TL-MA | Q 명목 | 3.6e-5 | nominal_parallel |
| TL-MA | Q | 1.9e-2 | b = 0.6 (508b TL-TL과 같은 열액체 쪽 차이) |
| TL-MA | 응결 W | 3.5e-2 | cond_heating_RH2=0.5 |

## 알려진 차이와 미룬 것

1. 교차 흐름 배치 (508b와 같이 미룸).
2. MA 쪽 1의 명목 출구 온도 지정 (capacity_spec)은 쓸 수 없다. Simscape MA-MA 기록에서 이 매개변수는 결과를 바꾸지 않아
   식을 확인할 수 없었다. TL-MA의 열액체 쪽 1 출구 온도는 된다 (기록과 3.4e-5).
3. 건조 행과 응결 행 사이에 약 2e-3의 남은 차이 (RH1 = 0 행 −2.0e-3)가 있다. 정상 모델 변형 (c_p, Pr, 구동 비습도)으로
   더 줄이지 못했다.
4. 벽 열용량 선택지는 없다.
