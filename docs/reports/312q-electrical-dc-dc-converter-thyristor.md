# 312q 보고: DC-DC Converter, Thyristor

Electrical 254 → 256/285. 블록 원본 (.sscp)은 열지 않았다. 식 출처는 MathWorks 문서와 PC Simscape 측정
(docs/problems/312q-pc-probe.md, 기록 40개)이다.

## 구현한 것
- `regulated_dc_dc.jl`: `RegulatedDCDCConverter` (Simscape DC-DC Converter. `DCDCConverter` 이름은 변환기 묶음이 이미 씀).
  출력 v₂ = v_ref − D i (시정수를 켜면 드룹도 시정수를 거침), 손실 P₀ + k i² 또는 효율 표 (전류, 입력 전압, 온도 직선 보간,
  밖은 끝 값, 0과 첫 표 점 사이는 3차 매끄러운 전환), 입력 i₁ = (P₂ + 손실)/v₁, 단방향 안쪽 이상 다이오드 (G_off),
  최소 공급 전압 전환, 열 포트. 야코비안은 `LocalDual`.
- `thyristor.jl`:
  - `Thyristor(; model=:equations)` → `ThyristorEquivalent` 합성 부품: 2-트랜지스터 등가 회로를 310p SPICE Gummel-Poon
    핵심 (`SpiceNPN`, `SpicePNP`)으로 펼친다. I_s, R_on은 생성자에서 직류 식을 Newton으로 풀어 정한다. 접합 용량, 천이 시간은
    PC 측정 식. `on_resistance_Ohm`으로 R_on을 직접 줄 수 있다.
  - `Thyristor(; model=:tabulated)` → `TabulatedThyristor`: 꺼짐 G_off, 켜짐 표 보간 (상승 e^(15 s) 가중), 게이트 R_g +
    다이오드 (+ 지연 용량 C_g), 모드 3개 (꺼짐, 상승, 켜짐), 유지 전류로 끔. 감시 함수는 `threshold_guard`, 상승 방향.
- `case_registry_312q.jl`: CLI `regulated_dc_dc_converter`, `thyristor`.
- 벤치마크 `bench_regulated_dc_dc.jl`, `bench_thyristor.jl`, 단위 시험 `test/lib_electrical/regulated_dc_dc_thyristor.jl`.

## 테스트 결과 (Simscape, 열마다 최대 크기로 나눈 오차, 한계 1e-5)
| 사례 | 값 |
|---|---|
| DC-DC 22사례 (부하, 입력 전압, 역전력, 시정수, 외부 기준, 드룹 %, 효율 표 1·2·3차원, 열) | 4.4e-9 이하 |
| Thyristor 표 방식 10사례 | 3.0e-6 이하 |
| Thyristor 기본 방식 (BDF rtol 1e-8) th_eq_gate, th_eq_dvdt50, th_eq_dvdt100, th_eq_turn_on | 3.6e-7, 2.3e-7, 1.9e-6, 7.1e-7 |
| Thyristor 기본 방식 th_eq_turn_off, th_eq_phase, th_eq_on_curve (공통 고침 PR 332 뒤) | 4.8e-8, 3.0e-8, 3.0e-8 |
| Thyristor 기본 방식 th_eq_block (역방향 누설 전류 열) | 5.3e-3 (rtol 1e-9에서 1.2e-3, 판정 안 함) |

## Simscape와 다르게 둔 것과 뺀 점
- DC-DC 입력 전환: Simscape는 입력 쪽 전환을 입력 전류 크기로 정해 해가 여럿이다 (0 V에서 올리면 0.9 V에서 멈춤, 양방향
  전류가 천천히 0을 지나면 역전력이 사라짐). Nuri는 입력도 전압으로 정한다 (PC 제안, 스레드에서 정함). 그래서 비교에서
  dc_input_down의 v₁ < 1 V 점, dc_bi_crossing의 0.5 s 뒤, v₁ ≥ 1 V이고 |i₁| < 1 mA인 점 (dc_bi_reverse 끝)을 뺀다.
- Thyristor R_on: 기본값은 정확히 푼 값 0.41201 Ω이다. Simscape는 0.41132 Ω (PC: 블록의 거친 수치 계산, 규칙 모름).
  비교에는 Simscape 값을 키워드로 준다.
- 기본 방식 th_eq_on_curve의 t = 0 점은 뺀다. 게이트 전류 10 mA가 t = 0부터 있어 내부 마디 시작값이 달라 v_GK가
  2.5e-5 V 다르다 (그 뒤 점은 3e-8 안).
- 표 방식 th_tab_on_curve 게이트 전압은 비교하지 않는다 (Simscape 기록이 1.2e17 V). 상승 시간 0인 사례의 on_fraction도
  비교하지 않는다 (Simscape 기록이 늘 0).
- 표 방식 게이트가 전류원에 바로 이어지면 다이오드 기울기가 1e-14 S 아래라 회로망 식이 특이해진다. 그래서 지연 용량이 없으면
  게이트 전류를 내부 미지수로 두고 다이오드 역함수를 쓴다.

## 남은 일
- 기본 방식 BDF rtol 1e-9에서 th_eq_turn_off (t = 0.1 s 게이트 끔)와 th_eq_phase (t = 29.17 ms, 역방향 중 게이트 펄스)는
  "BDF step size too small"로 멈춘다. rtol 1e-8이면 풀리고 Simscape와 6e-8 안이다. 그래서 기본 방식 비교는 rtol 1e-8로 둔다.
  공통 풀이기 쪽 원인은 조사하지 않았다.
- 기본 방식 차이 (판정 안 함, comparison_coverage STILL_DIFFERENT): th_eq_block 역방향 구간의 누설 전류에 3e-9 A~5e-8 A (허용 오차에 따라 바뀜, 풀이 잡음일 수 있음)
  (최대 10 µA의 3e-4)가 불규칙한 부호로 섞인다. 원인 모름 (다른 열은 1e-7 안).

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기본 방식 3사례가 NuriODE 첫 걸음에서 멈춤 | 시작 걸음 시험점 (h₀ = 1e-6)에서 접합 전압이 넘침 | 공통 고침 PR 332 (시작 걸음 실패 시 간격 줄임) | 해결 |
| 기본 방식 켜지는 순간 5e-4, 게이트 전압 4.5e-5 | 열 전압 상수: SPICE 상수 (1.3806226e-23, 1.6021918e-19)로 V_t를 만들어 I_s가 7e-4 달랐다 | Simscape 상수 (1.3806503e-23, 1.602176e-19), SPICE 핵심에는 같은 V_t가 되는 온도를 준다 | 해결 |
| 표 방식 게이트가 전류원이면 "singular" | 다이오드 기울기 1e-14 S | 게이트 전류를 내부 미지수로, 다이오드 역함수 | 해결 |
| 합성 부품 안에 SPICE 합성 트랜지스터를 넣을 수 없음 | 합성 부품은 겹치지 않는다 | 하위 부품을 펼친다 (`ee_flatten_transistor!`) | 해결 |
- Thyristor 열 포트 변형은 측정하지 않아 만들지 않았다.
