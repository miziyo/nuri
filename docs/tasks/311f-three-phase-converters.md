# 311f Converter (Three-Phase), Rectifier (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Converter (Three-Phase) | `ConverterThreePhase` | a, b, c, +, − | 게이트 6개 |
| Rectifier (Three-Phase) | `RectifierThreePhase` | a, b, c, +, − | 없음 |

둘 다 311d의 공통 합성 부품 `DCDCConverter`다 (`src/lib_electrical/three_phase_converters.jl`). 포트는 펼친 꼴이다.

## 식 출처

MathWorks 문서 (converterthreephase, rectifierthreephase, sixpulsegatemultiplexer).

## 회로

- Converter: 팔 3개. 상 k의 위 소자 + → k, 아래 소자 k → −. 스위칭 소자 5종, 보호 다이오드 (문서 기본 없음), RC 스너버.
  게이트 순서는 (G_a(H), G_a(L), G_b(H), G_b(L), G_c(H), G_c(L))다 (311g에서 Simscape로 확인). 꺼짐 컨덕턴스 기본 1e-6 S.
- Rectifier: 다이오드 6개. 위 다이오드 애노드 k, 캐소드 +. 아래 다이오드 애노드 −, 캐소드 k. 동특성 없는 다이오드.

## 없는 선택지

합성 3상 포트 (~), 등가 PWM 모델, Averaged Switch, 열 포트, 전하 동특성 다이오드.

## 시험 모델 (`benchmarks/lib_electrical/three_phase_converters_fixtures.jl`)

R1 3상 원천 → 정류기 → 직류 C ∥ R. V2 같은 회로에 게이트 0인 Converter (보호 다이오드 정류). V1 직류 → 6계단 인버터 →
3상 RL 부하.

## 합격 기준

- 기준해 (연결표 구간 아핀 식 + 원천 진동자 상태 + 다이오드 사건 이분법) 대비: R1·V2 BDF 3.2e-6, V1 DOPRI5 2e-11,
  BDF 1.2e-9.
- 케이스 파일 type `converter_three_phase`, `rectifier_three_phase`.
