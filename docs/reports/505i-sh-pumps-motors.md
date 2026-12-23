# 505i Hydraulics (SH) Pumps and Motors 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/sh_pumps_motors.jl`: SH 펌프·모터 10종 ([작업 문서](../tasks/505i-sh-pumps-motors.md)).
- `packages/NuriNetwork/test/lib_fluid_systems/sh_pumps_motors.jl`: 시험 34개.
- 케이스 파일 type 10개 (case_registry_fluid_systems.jl).

## 테스트 결과

비교 자료는 PC Simscape (R2026a) 기록이다 ([탐침 보고](505i-sh-pumps-motors-probe.md)). 표는 기록 최댓값으로 나눈 최대 차이다.

| 시험 | 내용 | 최대 차이 | 한계 |
|---|---|---|---|
| 용량 기계 정적 탐침 | 펌프·모터 16변형 + 압력 보상 2변형, 유체 2개, 555점 | 8.0e-14 | 1e-12 |
| 가변 용량 D(C) | 8변형 | 1.4e-15 | 1e-12 |
| 원심 펌프 정적 탐침 | 다항식 3, 1-D 표 5, 2-D 표 4, 유체 2개 | 1.2e-12 | 1e-11 |
| 제트 펌프 | 30점, 유량 / 운동량 식 잔차 | 6.3e-17 m³/s / 3.4e-9 Pa | 1e-15 / 1e-7 |
| 포트판 | 6변형, 620점 | 1.8e-14 | 1e-12 |
| 사판, 각 센서 | 2변형, 301점 | 5.6e-15 | 1e-12 |

동적 시험 모델 9개는 Nuri 회로망 전체를 따로 적분했다 (BDF rtol 1e-9, 0–1 s, 체적실과 선형 저항은 Foundation 블록).

| 모델 | 비교 | 최대 차이 |
|---|---|---|
| fixed_pump | p_P | 9.5e-10 |
| variable_pump (효율 표) | p_P | 9.2e-10 |
| pressure_compensated_pump | p_P | 1.7e-9 |
| centrifugal_pump (다항식) | p_P | 2.6e-10 |
| fixed_motor (손실 표) | ω | 1.0e-8 |
| variable_motor (용량 표) | ω | 7.1e-9 |
| jet_pump | p_P | 1.6e-10 |
| swash_plate (h = 0.02 m) | v_A, x, v_P | 4.9e-7, 6.9e-8, 3.5e-7 |
| porting_plate_angle_sensor | 각도, p_B | 3.7e-10, 6.9e-8 |

실행: `julia --project=. test/run_changed.jl`.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 원심 2-D 수정 Akima가 표 밖 일부 점에서 0.5 다르다 | 두 축 모두 표 밖인 모서리에서 혼합 기울기 항이 빠졌다 | 모서리 절점의 f_xy (x − x_c)(y − y_c)를 더함 | 해결 |
| 사판 속도 차이가 다른 블록 (1e-9)보다 크다 (4.9e-7) | 질량·용수철 회로의 진동과 풀이기 허용 오차 | 받아들임 | 받아들임 |

IL 쪽 확인 거리 (PC 지적): Nuri IL 고정 용량 손실 표 방식은 ω에 홀함수인 마찰에 tanh(4ω/ω_th)를 곱해 ω < 0에서도
마찰이 양이 된다. SH는 음이다. IL Simscape 기록은 ω > 0뿐이라 아직 확인하지 못했다.

## 질문

없음.
