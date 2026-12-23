# 311o Battery Single Particle

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Battery Single Particle (batt_lib/Cells/Electrochemical) | `BatterySingleParticle` | +, −, H | 없음 |

`src/lib_electrical/battery_single_particle.jl`. 케이스 파일 type `battery_single_particle`.

## 식 출처

batt_lib 소스는 PC에 평문으로 있다. 원문은 공개 저장소에 넣을 수 없어서, PC 세션이 식을 자기 말로 정리하고
(PC `local\ssc\battery_specs`, gitignore) 그 사양만으로 따로 짠 풀이를 Simscape 블록과 비교했다
(충전, 방전, SEI, 도금 네 사례, 600 s, 단자 전압 차 2.5e-8 V 이하). 식은 블록 docstring에 있다.

- 입자: 구 좌표 유한 차분 (껍질 N개), 평균 가중치 k² (k < N), N(N−1)/2 (끝).
- 전해질: 유한 체적 (음극 10, 분리막 5, 양극 10칸), 영역 경계 확산 계수는 사양의 가중 조화 평균 꼴 (θ 위치 주의).
- 반응: Butler-Volmer 역함수 (|ξ| > 5는 접선 연장), 충전·방전 모드별 억제 시그모이드.
- 열: 집중 열용량 C_th, 가역열 없음. 온도 보정은 모두 Arrhenius.
- SEI 성장과 리튬 도금·벗김 (선택).

## Nuri와 Simscape의 차이

- 기본 OCV 표: Simscape 기본 표는 MathWorks 데이터라 넣지 않았다. Nuri 기본은 매끈한 자체 곡선 (`bsp_default_ocv`).
  사용자는 `anode_ocv_points`, `anode_ocv_V` 등으로 표를 넣는다.
- 고장 선택지 (+ 쪽 직렬 1e5 Ω)와 범위 밖 오류 정지가 없다.
- 도금 고갈 규칙 (n_rev ≤ 0이면 0)은 벗김 (j* < 0)에만 적용한다. PC가 Simscape 블록 안 도금 전류를 꺼내 확인했다
  (S2 9,333 시점, 1.3e-11 A/m² 안).

## 시험 모델 (`benchmarks/lib_electrical/battery_single_particle_fixtures.jl`)

제어 전류원 I(t) → 전지, 열 포트는 대류 0.5 W/K로 298.15 K. S1: 기본, I = 3 sin(2π t/300 + 0.2) A. S2: SEI·도금, 8 A.
600 s, 기록 301점 (V, T). S2는 충전 반주기에 도금하고 방전 반주기에 벗긴다.

## 합격 기준

- 같은 식을 따로 쓴 상미분 방정식 (DOPRI5 rtol 1e-12) 대비 DOPRI5 1e-9, BDF 1e-6 (온도는 상승분 기준 상대 오차).
- Simscape (R2026a) 기록 대비 1e-6 (관측 DOPRI5 2.2e-9, BDF 3.7e-7). 전압·온도는 도금량에 둔감하다.
