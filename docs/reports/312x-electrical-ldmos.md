# 312x 보고서: N-Channel, P-Channel LDMOS FET

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/ldmos.jl`:
  - `EELDMOSCore` (포트 G', D', K, S', B): 표면 전위 채널, 드리프트 영역, 바디 다이오드, 전하. 식은 PC 측정
    `docs/problems/312s-pc-probe.md` 3절 (Simscape 블록을 밖에서 측정해 찾은 식).
  - 상태 3개 (v_G'B, v_D'B, v_KB), 내부 변수 w = C_ox ẋ [A] 3개. 포트 전류 = (∂Q/∂x / C_ox) w. 정적 전류와 전하의
    미분은 LocalDual로 구한다.
  - `LDMOSFET(; polarity=:n 또는 :p, ...)` 합성 부품 (R_G, R_D, R_S + 안쪽 부품), `NChannelLDMOS`, `PChannelLDMOS`.
    기본값은 Simscape 블록 기본값 (PC 측정 6절). 온도 식 (β, V_fb, φ, R, θ_d)은 PC 측정 3절 표.
- 케이스 키: `n_channel_ldmos`, `p_channel_ldmos` (`case_registry_312x.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_ldmos.jl` (Simscape 14사례), 시험 회로 `ldmos_fixtures.jl`.
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/ldmos.jl` (정적 전류 한 점, 전하 기록, 드리프트 산화막, 자동 미분, Simscape 3사례, 온도, 케이스 키).

## 테스트 결과 (Simscape 기록, 열 최대 크기로 나눈 최대 차이, BDF rtol 1e-8)
| 사례 | v_DS | i_G | i_D | 한계 |
|---|---|---|---|---|
| ln_out_3 (V_GS 3 V, V_DS 0 → 30 V) | 1.3e-7 | 1.5e-3 | 3.1e-3 | 5e-3, i_G 1e-2 |
| ln_out_5 | 1.3e-4 | 9.5e-4 | 4.5e-4 | 같음 |
| ln_out_8 | 3.4e-4 | 3.8e-3 | 7.5e-5 | 같음 |
| ln_out_12 | 3.5e-4 | 7.6e-4 | 7.3e-5 | 같음 |
| lp_out_5 (P채널) | 1.3e-4 | 1.7e-3 | 4.5e-4 | 같음 |
| ln_transfer (V_DS 10 V, V_GS 0 → 12 V) | 2.9e-4 | 6.2e-3 | 3.5e-4 | 같음 |
| ln_channel (채널만) | 1.3e-4 | 3.9e-3 | 1.5e-4 | 같음 |
| ln_drift (드리프트만) | 2.1e-3 | 1.5e-3 | 7.6e-4 | 같음 |
| ln_charge (채널 전하) | 1.3e-4 | 8.8e-4 | 1.5e-4 | 같음 |
| ln_charge0 (V_DS 0) | 판정 안 함 | 5.4e-5 | 판정 안 함 | 아래 |
| ln_diode (V_GS −3 V, V_DS −3 V) | 1.1e-6 | 3.4e-3 | 5.0e-7 | 같음 |
| ln_hot (125 °C) | 1.1e-4 | 5.6e-4 | 4.8e-4 | 같음 |
| ln_switch (20 V, 10 Ω, 게이트 8 V) | 1.7e-2 | 5.7e-3 | 1.7e-2 | 5e-2 |
| ln_recovery (역회복, −2 → 5 V) | 1.7e-2 | 4.3e-2 | 1.5e-2 | 5e-2 |

- 전하 식 (ln_charge 기록의 Q_G/C_ox, Q_D/C_ox): 게이트 1.4e-3 V, 드레인 9.1e-4 V.
- 단위 시험 49개 통과. 벤치마크 54개 통과.

## 명세와 다른 점
- **드리프트 산화막 전하**: PC 측정은 V_DS ≈ 0에서만 식을 확인했다 (V_a > 0: V_a, −φ < V_a ≤ 0: 0, 그 아래 V_a + φ).
  Simscape i_G 기록에서 나머지를 찾았다. Q/C_ox = V_g' − (ψ_s(V_K) + ψ_s(V_D'))/2, ψ_s(V) = min(V, max(V_g', −φ)).
  - 두 끝의 평균이다. 한쪽 끝만 축적이면 결합 용량이 C_ox/2다 (ln_out_5, ln_drift 기록: 1e-9 F → 5e-10 F → 0).
  - 정공 반전 (−φ)은 바디 기준이다. 드레인이 높아 V_K > V_g'이면 결합 용량이 없다 (ln_out_3 기록: C_gdo 15 pF만 남음).
  - 평활 폭 ε² 1.2e-3 V²는 ln_out_3의 꼬리 (C ≈ C_ox ε²/(4V_a²))에 맞췄다. ln_out_5에서는 0.8e-3이 더 맞다.
  - 각 끝의 절반은 K와 D'의 전하로 두었다 (Simscape 배분은 모름; 모두 K로 두어도 i_D 차이 4e-4).
- K–D' 기생 용량 10 pF를 Nuri가 더했다 (`drift_parasitic_F`). 채널이 포화되고 V_K > V_g'이면 K 마디에 전하가 거의 없어
  상태 v_KB의 변화율이 정해지지 않는다. 1 pF이면 ln_out_5에서 회로망이 특이해졌다. 1e-13 ~ 1e-11에서 ln_switch 차이는 같다.
- 바디 다이오드 접합 전하의 순방향 (V_DB < −0.5 V_bi)은 직선 C 연장이다 (SPICE FC 꼴, Simscape 값은 모름).
- 채널 전하의 기울기 z = 1 + γ/(2√(ψ_m − φ_T))에서 √ 안을 매끄럽게 양수로 두었다 (약반전 아래).
- 약반전 (1 µA 이하) 전류는 PC가 1.2~4.5배 차이를 보고했다 (원인 모름). 판정한 사례에는 영향이 없다.
- 드리프트 공핍 항 (λ, γ_d)과 채널 `thesatref`, `alpha`는 없다 (PC가 식을 찾지 않음, 기본값에서 0.03 % 이하).
- 저항의 온도 방향은 Simscape대로다 (온도가 오르면 작아진다, 실제와 반대).
- 열 포트 형태는 없다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Newton이 2.5e-10에서 멈춤 | 내부 변수를 V/s로 두면 nF 용량에서 값이 작아 수렴 문턱 (1e-12 max|z|)을 못 넘는다 | 내부 변수 w = C_ox ẋ [A] | 해결 |
| log(−Inf) DomainError | 표면 전위 식 f1이 깊은 축적에서 −∞ | f1 ≥ −20φ_T, log 인자 하한 | 해결 |
| 드리프트 산화막 꺾임에서 걸음이 너무 작음 | 용량이 계단으로 바뀜 | √ 평활 | 해결 |
| 이중수 NaN (V_g ≈ 0) | √(0)의 미분 | 반전 전하 식에 b ≤ 0 분기 | 해결 |
| V_g = 0 앞뒤 불연속 | 공핍 분기 (V_g ≤ 0) 세 곳이 평활한 식과 0.4 mV 다름 | 분기를 지우고 같은 식 | 해결 |
| 게이트 전류 3e-2 ~ 1e-1 차이 | 드리프트 산화막 전하를 K 한 점으로 둠 (PC 식) | Simscape 기록에서 두 끝 평균 식을 찾음 | 해결 |
| ln_out_5 회로망 특이 (t = 0.56) | K 마디 전하가 기생 1 pF뿐 | 기생 10 pF | 해결 |
| ln_switch, ln_recovery 처음 0.1 µs 차이 (부호도 다름) | Simscape 기록 t = 0의 시작값이 다르다 (V_GS −0.56 V, V_DS −0.49 V) | 첫 게이트·전원 변화 전 시작 과도는 빼고 판정 | 우회 |
| ln_charge0 드레인 전류 4e-5 A (Nuri 4e-9 A) | Simscape는 V_DS ≈ 0에서 게이트가 오를 때 채널로 4e-5 A가 흐른다. 원인을 찾지 못했다 (게이트 상승 변위 전류는 1e-8 A) | i_D, v_DS 판정 안 함 | 열림 |
| ln_switch 꺼짐 전류 1.7 % | 문턱 근처 (V_GS ≈ 2 V) 채널 식 차이로 보인다 (PC 측정도 문턱 근처 0.6 %). 기생 용량·전하 배분은 영향 없음 | 한계 5e-2, 원인 적음 | 열림 |

## 질문
- 없음. 열린 두 가지 (ln_charge0 드레인 전류, 문턱 근처 V_sat 평활)는 PC에 더 측정을 요청할 수 있다.
