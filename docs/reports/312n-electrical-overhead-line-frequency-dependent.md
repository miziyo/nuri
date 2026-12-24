# 312n 보고: Frequency-Dependent Overhead Line (Three-Phase)

Electrical 245 → 246/285. 블록 원본은 열지 않았다 (ee_lib는 암호화). 매개변수 이름과 기본값, 시험 회로는 PC Simscape 측정
(docs/problems/312n-pc-probe.md)에서 읽었다. Simscape가 쓰는 근사 식은 찾지 못했다. 그래서 DC Cable (312l)과 같은 원칙으로
가공선의 물리 이론으로 만들고, Simscape와는 전파 모드, 도착 시각, 60 Hz 부하 값만 비교한다. 한계 1e-5는 넓히지 않고
comparison_coverage STILL_DIFFERENT에 넣었다.

## 구현한 것
- `overhead_line_frequency_dependent.jl`: `OverheadLineFrequencyDependent` (포트 a1, b1, c1, a2, b2, c2, 접지 단자 숨김).
  - 직렬 임피던스 Z(s) (단위 길이): 도체 내부 임피던스 ρ m/(2πr)·I₀(mr)/I₁(mr), 거울 상 (s μ₀/2π) ln(2h/r)·ln(D/d),
    Carson 땅 귀로 적분 (s μ₀/π)∫ e^{−Hλ} cos(xλ)/(λ + √(λ²+m²)) dλ.
  - 병렬 용량: 전위 계수 행렬의 역행렬 (대지 기준).
  - 시간 영역: 실수 s 80점 (1~1e7 1/s)에서 (Z − R₀)/s = L∞ + Σ M_k a_k/(s + a_k)를 원소마다 상대 가중 최소 제곱으로 맞춘다
    (극 8개, 1~1e7 1/s 로그 간격). M_k의 작은 음의 고유값 (−1e-8 정도)은 0으로 잘라 수동성을 지킨다.
    `EEFosterLineSeries`: 상태 i (3)와 극마다 j_k (3), dj_k/dt = a_k (i − j_k).
  - 길이 방향 π 사다리 `segments` (기본 50), 마디 용량은 기생 직렬 저항 (기본 1e-3 Ω)과 직렬.
- `case_registry_312n.jl`: CLI `overhead_line_frequency_dependent`.
- 벤치마크 `bench_overhead_line_frequency_dependent.jl`, 단위 시험 `test/lib_electrical/overhead_line_frequency_dependent.jl` (17).

## 테스트 결과
| 비교 | 값 | 한계 |
|---|---|---|
| 기준해 (같은 사다리, 행렬 지수), 계단 6사례, BDF rtol 1e-8 | 9.8e-8 ~ 1.4e-7 | 1e-5 |
| 가공선 이론 모드 s = 1000, 3000 | 2.5e-5, 1.2e-4 | 1e-4, 2e-4 |
| 가공선 이론 모드 s = 1e4 (사다리 분산) | 3.5e-3 | 5e-3 |
| Simscape 모드 s = 1000, 3000 (s = 1e4는 2.7 %, 판정 안 함) | 0.3 %, 1.3 % | 1.5 % |
| Simscape 먼 끝 도착 시각 (최대값의 1 %, 10 %), 6사례 | 0.7 % ~ 1.7 % (step_b) | 2 % |
| Simscape 60 Hz 부하, 마지막 주기 실효값 12개 | 0.96 % (i_c1) | 1.5 % |

벤치 전체 출력은 PR 본문에 있다. 가공선 이론 모드는 PC가 따로 쓴 이론 값 (s = 1000: −0.88136, −0.88061, −0.80749)과 같다.

## Simscape와 다른 점
- 전파 모드가 1.3 % 다르다. PC 측정에 따르면 Simscape 공중 모드 손실은 직류 저항만 쓴 도체와 맞고, 어드미턴스가 2 %
  비대칭이다. 이 블록은 표피 효과를 넣고 대칭이다.
- 그래서 단자 전류 시간 파형은 1e-5 안에 들지 않는다. 도착 시각, 모드, 60 Hz 값은 1.5 % 안이다.

## 남은 일
- Simscape 근사 식 (모드 영역 맞춤으로 보임)을 알면 `model=:simscape` 같은 키워드로 더할 수 있다. 지금은 문서에 식이 없다.
