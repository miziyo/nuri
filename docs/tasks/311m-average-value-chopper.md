# 311m Average-Value Chopper (+ 311h·311i Simscape 고침)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Average-Value Chopper | `AverageValueChopper` | 1+, 1−, 2+, 2− | 듀티 비 D |

`src/lib_electrical/average_value_chopper.jl`.

## 식 출처

MathWorks 문서 (averagevaluechopper)는 class A~E마다 식 두 쌍 (v₂ = f v₁, i₁ = f i₂)을 주지만 i₂ 부호와의 대응
표가 깨져 있다. 대응, 경계, 효율 규칙은 PC Simscape (R2026a) 블랙박스 측정으로 정했다 (v₁ = 100 V, D = 0.3, 0.7).

- A: i₂ > −I_th → f = D, 아니면 f = 1.   B: i₂ > I_th → f = 0, 아니면 f = 1 − D.   C: f = D.
- D: i₂ > −I_th → f = 2D − 1, 아니면 f = 1.   E: f = 2D − 1.   I_th = 0.1 mA, D는 0~1로 자름.
- 효율: v₂ i₂ ≥ 0이면 i₁ = f i₂/η, 아니면 f i₂ η. A·D의 f = 1 구간은 늘 η로 나눈다 (블록 동작).
- 효율 표는 부호 있는 i₂로 선형 보간, 표 밖은 끝값.

## 같은 묶음의 고침 (PC Simscape 비교 결과)

- 311h 이중 능동 브리지: 변압기 2차 극성 d → c, 직렬 L·R_l을 1차와 직렬로 (L은 L₁에 더함). B4 사례 추가.
  B1~B4 Simscape 2.6e-8 이하.
- 311i AC-DC Converter: 기생 컨덕턴스를 교류 포트로 옮김. A1·A2 Simscape 2.5e-10.
- 311j 3상 부하: 고칠 것 없음 (P1~P3 Simscape 8.4e-10).

## 시험 모델 (`benchmarks/lib_electrical/average_value_chopper_fixtures.jl`)

H1~H5 = class A~E. 1쪽 100 V, 2쪽 전류원 i₂ = 3 sin(2π 50 t), D = 0.5 + 0.3 sin(2π 7 t). H2·H4는 효율 표.

## 합격 기준

- 닫힌 식 기준해 대비 1e-12 (DOPRI5·BDF).
- 케이스 파일 type `average_value_chopper`.
