# 311g Three-Level Converter (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Three-Level Converter (Three-Phase) | `ThreeLevelConverterThreePhase` | a, b, c, +, 0, − | 게이트 12개 |

311d의 공통 합성 부품 `DCDCConverter`다 (`src/lib_electrical/three_level_converter.jl`).

## 식 출처

MathWorks 문서 (threelevelconverterthreephase, twelvepulsegatemultiplexer). 문서는 중성점 클램프 (NPC), 팔마다 소자 4개와
역병렬 다이오드, 게이트 순서 a상 4개 → b상 → c상이라고만 쓴다.

## 회로 (가정: 표준 NPC)

상 k마다 안쪽 마디 u, l. S1 + → u, S2 u → k, S3 k → l, S4 l → −. 클램프 다이오드 0 → u, l → 0. 게이트 G_k(1)~G_k(4)가
S1~S4다. 보호 다이오드 기본 있음 (Simscape 블록은 "없음" 선택지가 없다, PC 확인; `protection_diode=false`는 Nuri 확장), 꺼짐 컨덕턴스 기본 1e-6 S (문서 값).

## 없는 선택지

합성 3상 포트 (~), Averaged Switch, 열 포트, 전하 동특성 다이오드.

## 시험 모델 (`benchmarks/lib_electrical/three_level_converter_fixtures.jl`)

직류 200 V + 200 V (중성점 0), 상마다 10 Ω + 20 mH → 0. 3준위 계단 게이트 (|sin| 문턱 0.45). T1 보호 다이오드 있음,
T2 없음.

## 합격 기준

- 기준해 (311f 연결표 엔진) 대비: DOPRI5 (최대 걸음 0.1 ms) 3.5e-11, BDF 8.5e-10.
- 케이스 파일 type `three_level_converter_three_phase`.
