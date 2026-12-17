# 202b Driveline 케이블, 로프 드럼, 공기 스프링, 충격 흡수기

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Cable | `Cable` | x > 0에서 T = max(0, k x + c ẋ), x ≤ 0에서 0. 감시 함수 g = x |
| Rope Drum | `RopeDrum` | ẋ_A = v_A + r ω, ẋ_B = v_B − r ω, q_S = r (T_A − T_B). 로프 두 개가 각각 `Cable` 식 |
| Air Spring | `AirSpring` | F = (p₀ (L₀/(L₀ − x))ⁿ − p_atm) A |
| Shock Absorber | `ShockAbsorber` (합성 부품) | 스프링 + 감쇠기 + `TranslationalHardStop` (`:full_damped`) 병렬 |

## 식의 출처

`.ssc` 원본 대기 중. 문서의 블록 설명을 우리 기호로 다시 썼다. 공기 스프링의 행정 끝 멈춤, 로프 드럼의 로프 질량은 아직 없다.

## 시험 모델 (`benchmarks/lib_driveline/ropes_springs_fixtures.jl`)

- R1: 질량이 느슨한 케이블 (처음 −0.05 m)을 당겨 팽팽해졌다가 되튄다 (c = 0).
- R2: 회전하는 드럼이 두 질량을 로프로 당긴다 (처음 두 로프 모두 팽팽, c = 0). 느슨·팽팽 전환이 여러 번 있다.
- R3: 질량이 공기 스프링을 누른다.
- R4: 질량이 충격 흡수기의 위쪽 멈춤에 닿는다.

## 기준해

손으로 세운 상태식을 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.

## 합격 기준

DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-7 안.
