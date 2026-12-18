# 401 — 분야별 오리피스 (G, TL, MA, 2P)와 Flow Coefficient Parameterized Valve (TL)

## 식의 출처

- 압력-유량 식, 막힘 흐름, 에너지 식은 각 분야의 국부 조임 (Local Restriction (G), (TL), (MA), (2P))과 같다고 본다.
  Simscape 문서는 분야별 Orifice 블록이 국부 조임 식을 쓰고 면적만 조절 부재 위치에서 정한다고 설명한다.
  국부 조임 부품은 묶음 8에서 `.ssc`와 대조해 검증했다.
- 면적 규칙 (선형 면적, 면적 표, 매끈하게 하는 식)은 400과 같다. `.ssc` 대조는 400의 "확인 대기"에 함께 넣는다.
- Flow Coefficient Parameterized Valve (TL): K_v 정의 q [m³/h] = K_v √(Δp [bar]/(ρ/1000))를 등가 면적
  S = K_v/(36000 √2 C_d)로 바꾸고 압력 회복 없는 국부 조임 (TL)으로 평가한다. 열림 특성은 선형, 등비율 (K_max R^(λ−1)),
  빠른 열림 (√λ), 표다. C_v는 K_v = 0.865 C_v로 바꾼다. `.ssc` 대조 대기 (층류 전이 식과 열림 특성 식).

## 블록

| Simscape 블록 | Nuri 타입 |
|---|---|
| Orifice (G) | `OrificeG` = `DomainOrifice{LocalRestrictionG}` |
| Orifice (TL) | `OrificeTL` = `DomainOrifice{LocalRestrictionTL}` |
| Orifice (MA) | `OrificeMA` = `DomainOrifice{LocalRestrictionMA}` |
| Orifice (2P) | `Orifice2P` = `DomainOrifice{LocalRestriction2P}` |
| Flow Coefficient Parameterized Valve (TL) | `FlowCoefficientValveTL` |

면적 규칙 `ValveOpeningArea`는 다음 작업의 밸브 (방향 밸브 등)도 쓴다.

## 시험

- 분야마다 시험 망 (입구 저장조 → 유량 센서 → 오리피스 → 2포트 체적실 → 고정 국부 조임 → 출구)을 두 번 푼다.
  한 번은 오리피스 (위치 입력, 매끈하게 하기 끔), 한 번은 가변 국부 조임 (면적 입력 = 같은 1차식의 사인).
  두 해의 상대 차이 ≤ 1e-8 (BDF rtol 1e-10).
- 유량 계수 밸브: 열림 비가 일정하면 등가 면적의 고정 국부 조임과 같은 해. K_v 정의의 단위 환산 확인.
