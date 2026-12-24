# 312m 보고: AC Cable (Three-Phase)

Electrical 244 → 245/285. 식은 MathWorks 문서 (부분 인덕턴스, 귀로, 용량)와 PC Simscape 측정
(docs/problems/312m-pc-probe.md, 회로 모양과 M_asa)이다. 블록 원본은 열지 않았다.

## 구현한 것
- `ac_cable_three_phase.jl`: `ACCableThreePhase` (확장 포트 a1, b1, c1, sa1, sb1, sc1, g1, a2, …, g2).
  직렬 고리 6개 (`EECableLoops`, 6 × 6 R·L, 귀로 저항 R_g가 모든 성분), π 한 구간 (용량 양 끝 반씩).
  Trefoil·Flat, 귀로 매개변수 (땅 저항률·주파수 / 거리·저항).
- `case_registry_312m.jl`: CLI `ac_cable_three_phase`.
- 벤치마크 `bench_ac_cable_three_phase.jl` (사례 11개), 단위 시험 `test/lib_electrical/ac_cable_three_phase.jl` (13).

## 테스트 결과 (BDF rtol 1e-10, 한계 1e-5)
| 사례 | 기준해 | Simscape |
|---|---|---|
| step_a, b, c (상 끝 1에 1 V 경사) | 4.8e-9 | 5.0e-9 |
| step_sa, sb, sc (시스) | 3.5e-8 | 3.6e-8 |
| step_a_distance, step_a_flat | 4.8e-9, 5.5e-9 | 6.0e-9, 4.9e-9 |
| load, flat, distance (11 kV 원천, 100 Ω 부하) | 6.8e-8 ~ 7.4e-8 | 9.1e-8 ~ 1.1e-7 |

## 명세와 다른 점
- g 단자: Simscape는 시스–g 용량 전류가 세 시스에서 1.394 : 0.876 : −0.538로 와서 14개 단자 전류의 합이 0이 아니다
  (키르히호프 전류 법칙 위반, PC 측정). Nuri는 시스마다 같은 용량을 g에 잇고 직렬 귀로 전류도 g로 흐른다 (물리 모델,
  DC Cable과 같은 원칙). g를 접지한 사례는 상·시스 전류가 Simscape와 같으므로 그 사례로만 비교했다 (step_g는 비교 안 함).
- 용량에 직렬 기생 저항 (기본 1e-6 Ω)이 있다 (Simscape에는 없음, 오차보다 작음).

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| M_asa 식이 문서에 없음 | 문서 누락 | PC 측정: L_s와 같음 (처음 가정 2e-7 l [ln(2l/r_s) − 1]은 틀림) | 해결 |
| 이상 계단이면 용량 전류 무한대 | 단자에 용량 | 0.1 ms 경사 (PC 측정과 같은 입력), 꺾이는 두 시각은 비교에서 뺌 | 해결 |
| 원천을 바로 켜면 Simscape가 b, c상 용량 처음 전압을 0이 아닌 값으로 정함 | 블록 시작 규칙 | 5 ms 동안 0에서 올림 | 우회 |
| Simscape g 단자 전류가 KCL 위반 | 모드 회로 기준점을 g에 바로 이음 (PC 추정) | 물리 모델, g 접지 사례만 비교 | 받아들임 |

## 질문
없음
