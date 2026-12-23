# 311e One-Quadrant Chopper, Two-Quadrant Chopper, Four-Quadrant Chopper

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| One-Quadrant Chopper | `OneQuadrantChopper` | 1+, 1−, 2+, 2− | 게이트 1개 |
| Two-Quadrant Chopper | `TwoQuadrantChopper` | 1+, 1−, 2+, 2− | 게이트 2개 |
| Four-Quadrant Chopper | `FourQuadrantChopper` | 1+, 1−, 2+, 2− | 게이트 4개 |

세 블록은 311d의 공통 합성 부품 `DCDCConverter`다 (`src/lib_electrical/choppers.jl`). 필터 L·C는 없다.

## 식 출처

MathWorks 문서 (onequadrantchopper, twoquadrantchopper, fourquadrantchopper). 문서는 매개변수와 기본값만 글로 주고
회로는 그림으로만 보여 준다. 그래서 연결은 교과서 표준 초퍼 회로로 둔다 (가정).

## 회로

- One-Quadrant class A: 스위치 1+ → 2+, 다이오드 2− → 2+ (1−와 2− 같은 마디). class B: 스위치 2+ → 2−, 다이오드 2+ → 1+.
- Two-Quadrant 1·2사분면: S1 1+ → 2+, S2 2+ → 1− (역병렬 보호 다이오드, 1−와 2− 같은 마디).
  1·4사분면: S1 1+ → 2+, S2 2− → 1−, D1 1− → 2+, D2 2− → 1+ (2−는 따로 떠 있음).
- Four-Quadrant: S1 1+ → 2+, S2 2+ → 1−, S3 1+ → 2−, S4 2− → 1− (역병렬 보호 다이오드).
- 스위칭 소자 5종, RC 스너버, 기본값은 311d와 같다.

## 없는 선택지

Averaged Switch, 전기 게이트 포트, 전하 동특성 다이오드, Four-Quadrant의 PWM 등가 모델과 열 포트.

## 시험 모델 (`benchmarks/lib_electrical/choppers_fixtures.jl`)

C1 class A RL 부하, C2 class B 기전력 회생, C3 1·2사분면 회생 (평균 전류 음수), C4 1·4사분면 떠 있는 RL, C5 전 브리지
양극 PWM.

## 합격 기준

- 기준해 (연결표 구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법) 대비: DOPRI5 (최대 걸음 10 µs) 5e-11, BDF 4e-9.
- 케이스 파일 type `one_quadrant_chopper`, `two_quadrant_chopper`, `four_quadrant_chopper`.
