# 311l Semiconductor Switch Selector (Switch)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Switch (Semiconductor Switch Selector) | `SemiconductorSwitchSelector` (생성 함수) | 고른 블록의 포트 | 고른 블록의 입력 |

`src/lib_electrical/switch_selector.jl`.

## 식 출처

MathWorks 문서 (semiconductorswitchselector). 이 블록은 스위칭 소자 (MOSFET, IGBT, Thyristor, GTO)와 라이브러리 블록
(충실도)을 고르면 그 블록을 그대로 쓴다. 자기 식이 없다.

## 구현

고른 기존 부품을 돌려준다: Ideal Semiconductor Switch, MOSFET (Ideal, Switching), N·P-Channel MOSFET,
IGBT (Ideal, Switching), Thyristor (Piecewise Linear), GTO. 남은 키워드는 그 부품 생성자에 넘긴다.

## 없는 선택지

N-Channel IGBT, Thyristor (높은 충실도) (Nuri에 블록이 없음), 열 포트, 4단자 MOSFET, N·P-Channel MOSFET의 PS 게이트.

## 시험 모델 (`benchmarks/lib_electrical/switch_selector_fixtures.jl`)

S1~S5: 12 V, 10 Ω, 소자, 게이트 계단 (사건). 기준해는 구간 닫힌 식. S6: N-Channel MOSFET, 기준해는 같은 회로를
`NChannelMOSFET`로 직접 만든 결과.

## 합격 기준

- 기준해 대비 1e-12 (DOPRI5·BDF, S6은 BDF만).
- 케이스 파일 type `semiconductor_switch_selector`.
