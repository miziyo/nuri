# 505k 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/sh_low_pressure.jl`: SH Low-Pressure Blocks 8종, Pipelines 3종, Hydraulic Fluid.
  관 7종은 한 부품 `SHPipe{E}`의 생성 함수, 탱크 2종은 `SHTank`, 수직관은 `SHVerticalPipe`, 회전 관은 `HydraulicRotatingPipe`다.
- `packages/NuriNetwork/test/lib_fluid_systems/sh_low_pressure.jl`: 매개변수 검사, Simscape 식 탐침, 동적 기록 8개와 빈 탱크 기록.
- `case_registry_fluid_systems.jl`: 케이스 파일 type 12종.
- PC 탐침 파일 (PC 커밋 0a40e070): CSV 37개, `simscape_lib_fluid_systems_sh_low_pressure(_probe).m`,
  `simscape_lib_fluid_systems_sh_pumps_motors_probe.m` (Hydraulic Fluid 블록을 쓸 수 있게 고침), 탐침 보고.

## 테스트 결과

명령: `julia --project=. test/run_changed.jl`. 기록 최댓값으로 나눈 최대 차이다.

| 탐침 (식) | 최대 차이 |
|---|---|
| Resistive Pipe LP 2변형, Variable Elevation 1변형 (압력 차) | 6.4e-15 |
| Rotating Pipe 2변형 (원심 압력, 유량) | 7.2e-15 |
| Constant Head Tank 2변형, Tank 2변형 (포트 압력, 수위) | 5.4e-12 |
| Partially Filled Vertical Pipe LP 4변형 (운동량 식) | 6.8e-11 |

| 동적 기록 (회로망, BDF rtol 1e-9) | 최대 차이 |
|---|---|
| pipe_lp (Hydraulic Pipe LP, Constant Head Tank, Tank) | 1.3e-9 (탱크 체적) |
| pipe_lp_variable (유연한 벽, 높이 입력) | 1.0e-8 |
| resistive_pipes (저항 관 2종, 체적실) | 2.0e-8 |
| segmented_pipe_lp (구간 3개) | 1.9e-8 |
| pipeline | 7.1e-9 |
| segmented_pipeline (구간 3개, 유연한 벽, 다른 시작 압력) | 2.6e-8 |
| rotating_pipe | 3.5e-9 |
| vertical_pipe (비우고 채워 넘침, 잠김) | 1.1e-8 (시작 시각 q_A 뺌) |
| 빈 탱크 (V < 0 뒤 다시 채움) | 1e-7 안 |

## 명세와 다른 점

- Hydraulic Fluid의 유체 24가지 물성 표가 없다. MathWorks 자료라 공개 저장소에 넣지 않았다. `HydraulicFluidSH`는 ρ, ν, β를 사용자가 준다.
- Tank 표 방식의 Simscape 기본 16점 표가 없다 (끝점만 앎). 표 방식은 사용자가 표를 줘야 한다. 표 수위 탐침 4개는 시험하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 탱크와 유량 원천만 있는 회로에서 시작 Newton이 수렴하지 않는다 | 유량 식 q(p)는 Δp = 0 근처에서 √ 꼴이라 Newton이 부호를 오간다 | 국부 저항 식을 거꾸로 푼 닫힌 식 p(q)를 쓰고 q를 내부 미지수로 둔다 | 해결 |
| 빈 탱크 체적이 8.4e-6 다르다 | 체적 ~1e-3 m³에 절대 허용 오차 1e-9 | 이 시험만 BDF 절대 허용 오차 1e-13 | 해결 |
| 탱크 탐침 유량 비교가 1e-8 다르다 | 큰 정수압 (V = 100 m³)에 작은 Δp가 섞여 유량 역산이 나쁘다 | 기록 유량에서 포트 압력을 계산해 비교 (5.4e-12) | 해결 |
| docstring 첫 줄 `Type{N}` (505j) | 정리 규칙 | 505j 파일과 새 파일 모두 고침 | 해결 |

## 질문

- Hydraulic Fluid 물성 표를 공개 규격·제조사 자료로 새로 만들지, 지금처럼 사용자가 상수를 주게 둘지 정해야 한다.
