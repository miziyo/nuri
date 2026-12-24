# 312p 보고: Fuel Cell, Electrolyzer (ee_lib/Sources)

Electrical 252 → 254/285. 블록 원본 (.sscp)은 열지 않았다. 식 출처는 MathWorks 문서와 PC Simscape 측정
(docs/problems/312p-pc-probe.md, 기록 22개)이다. 정확도 점검 규칙대로 Simscape 동작을 기본으로 따랐다.

## 구현한 것
- `fuel_cell_electrolyzer.jl`
  - `FuelCell(; fidelity=:detailed, ...)`. `:simplified`는 포트 (+, −), `:detailed`는 (+, −, H)와 입력
    [p_연료, p_공기 (Pa 절대), q_연료, q_공기 (m³/s)]. 직렬 이상 다이오드는 Fischer–Burmeister 식
    i + g − √(i² + g²) = 0 (g = v − stacks·E(i))으로 푼다. Detailed 온도 상태는 H 포트 온도를 정한다
    (`momentum_states`, 온도원에 이으면 종속 상태로 처리). 출력: Simplified [소산 전력 (스택 하나)],
    Detailed [소산 전력, 배기 유량, 물 질량 유량].
  - `Electrolyzer(; ph_model=:constant, ...)`. 입력 [purge, 물 부피 m³, 온도 K], 출력 [purge 부피, pH, 수소 kg/s, 물 kg/s].
    i = F/(q N_A) · η(T) · max(v²·(A/(ρx) + 1/R) − ΔG(T), 0) (PC 측정). 상태 = 이온 몰 수. pH = −ln(c) (자연로그).
    purge 켜짐 사건은 purge 부피 V(c/c_ref − 1)를 붙잡고 c_ref를 바꾼다 (부품 안 기록 벡터, 312j 방식).
    동적 pH에서 ρ(pH) ≤ 0.1 Ω·m가 되면 붕괴 모드 (전류 0). Simscape는 이때 ρ → 0으로 전류가 발산한다.
  - 물 밀도 표는 공개 값 (NIST, 273.15~373.15 K 10 K 간격)을 썼다. MathWorks 표 값은 저장소에 넣지 않는다.
- `case_registry_312p.jl`: CLI `fuel_cell` (`fidelity`), `electrolyzer` (`ph_model`).
- 벤치마크 `bench_fuel_cell_electrolyzer.jl`, 단위 시험 `test/lib_electrical/fuel_cell_electrolyzer.jl` (38).

## 테스트 결과 (Simscape, 열마다 최대 크기로 나눈 오차, 한계 1e-5)
| 사례 | 값 |
|---|---|
| 연료 전지 Simplified 4사례 (경사, 작은 전류, 지연 계단·경사) | 1.1e-10 이하 |
| 연료 전지 Detailed 8사례 (공칭, 저온, 가압, 희박, 연료 부족, 수증기 383 K, 지연, 대류 열) | 4.5e-6 이하 (배기 유량 열) |
| 전해조 상수 pH 8사례 (경사 280/298/350 K, 계단, 음 전압, 효율 표, 부피·온도 변화) | 1.5e-6 이하 (pH 열) |
| 전해조 동적 pH (붕괴까지), 동적 purge | 8.5e-7, 8.1e-6 |

빼고 비교한 점과 그 까닭 (한계는 넓히지 않았다):
- 계단 시각과 같은 기록 점: Nuri 출력은 사건 앞 값, Simscape 기록은 사건 뒤 값.
- 전해조 pH는 물 온도 363.15 K 이하 점만: 공개 물 밀도 표와 Simscape 표가 373.15 K에서 0.45 kg/m³ 다르다.
- 동적 pH의 전류·수소·물은 pH − 4.818 ≥ 0.05 점만 (3001점 중 899점): 붕괴 pH 근처에서 전류가
  1/(pH − 4.818)로 커져, 물 밀도 표의 작은 차이 (pH 1e-6)가 전류 1e-2 차이가 된다. pH 열은 모든 점 (363.15 K 이하)을 본다.
- Detailed 배기 유량 4.5e-6: 1.24824e-7 계수 (PC 측정 유효 숫자 6자리)의 반올림 크기다.

## Simscape와 일부러 다르게 둔 것
- 연료 전지 Detailed: 전류가 붕괴 전류 이상이면 Simscape는 오류로 멈춘다. Nuri는 E = 0으로 둔다.
- 전해조 붕괴: Simscape는 ρ → 0에서 발산해 끝난다 (기록 18.7 s). Nuri는 ρ ≤ 0.1 Ω·m에서 전류 0 모드로 계속 간다.
- 전해조는 단자 전력을 보존하지 않는다 (v·i ≠ v²/R_T, 음 전압에도 전류 +). Simscape 동작이라 그대로 따랐다.
  전력을 보존하는 물리 방식이 필요하면 나중에 키워드로 더한다.

## 남은 일
- 없음. 정확도 점검 스레드에 알린다.
