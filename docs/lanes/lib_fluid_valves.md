# 작업 폴더 lib_fluid_valves

범위: Fluids와 Fluids (Hydraulics)의 밸브·오리피스 (모든 유체 분야). 작업 번호 400–499. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 132 |
| 끝난 블록 | 132 |
| Simscape 비교 | 끝. PC에서 기록한 사례가 모두 1e-5 안에서 맞는다 (175b, 2026-12-26) |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 400 개구 면적 공통 식과 오리피스 (IL 4개, H Orifices 9개). 끝.
- 401 분야별 Orifice (G, TL, MA, 2P)와 Flow Coefficient Parameterized Valve (TL). 끝.
- 402 방향 제어 밸브 IL 6개 (2W, 3W, 4W2P, 4W3P, MwNp, Solenoid)와 Hydraulics 14개. 끝. Cartridge 2개와 Remote Control Valve는 408로.
- 403 방향 제어 밸브 (G 3, TL 4, MA 4, 2P 2). 끝.
- 404 유량 제어 밸브 (Ball, Gate, Needle, Poppet) 16개. 끝.
- 405 압력 제어 밸브 (Relief, Check, Reducing, Compensator) 22개. 끝.
- 406 파일럿 체크, 카운터밸런스, 3방향 감압, 셔틀 12개. 끝.
- 408 압력 보상 유량 밸브 4개, 온도 제어 3개 (G, TL, MA), Cartridge Valve Insert 3개 (IL, H, H 원뿔) 끝. 남은 것: Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P), Hydraulically Operated Remote Control Valve (H)는 .ssc 뒤 (원격 제어 밸브는 409에서 끝).
- 407 밸브 작동기와 힘 8개 끝.
- 409 원격 제어 밸브, 힘 블록 2개, 작동기 5개, 서보 실린더 2개 (10개) 끝. H 밸브 기본값을 Simscape 매개변수표와 압력비 층류 전이로 맞춤. Simscape R2026a 수치로 대조.
- 410 Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P) 끝. 132개 모두 끝.
- 411 (2026-12-23) 열림 매끈하게 하기를 Simscape `smoothLimit` 조각 2차식으로 바꿈. 아래 인수인계 참고.
- 175 (2026-12-24) PC Simscape 직접 비교의 고침. 1차: 풀이 실패와 기체·습공기 유량 식. 2차: 유압·등온 액체 면적과 유로 식, 176 유동력. 아래 인수인계 참고.

## 지금 상태와 남은 일 (2026-12-26)

블록 132개를 모두 만들었고, PC에서 기록한 사례는 모두 Simscape와 맞는다. 남은 일:

- **케이스 파일 등록이 없다.** 이 폴더의 밸브는 Julia 코드로만 쓸 수 있다. 케이스 파일 (`[[component]]`)과 1D 블록 화면에서 쓰려면 `register_network_component!`로 등록한다.
  본보기는 `packages/NuriNetwork/src/lib_fluid_systems/case_registry_fluid_systems.jl`이다. 등록하면 `packages/NuriDiagram/test/runtests.jl`과 `catalog_tests.jl`을 돌린다.
- 파일럿 체크 밸브: 파일럿 비가 1이 아닌 것과 계기압 방식은 기록이 없다. 식은 문서를 따랐다.
- 2상 밸브: 들어오는 유체의 건도를 늦추는 시간 상수, 증기 운전 식, 압력 회복을 켠 방식의 비교가 없다.
- Thermostatic Expansion Valve (2P)는 1.6% 다르다. 물성 표가 달라서 받아들였다.
- 꺾인 자리 (2차 미분이 끊기는 곳)를 지날 때의 적분 오차: V1, D1, F2, P1 벤치마크는 최대 걸음을 줄여서 푼다 (아래 411 절).

확인 방법: `julia --project=. benchmarks/compare/simscape_valve_sweep.jl <사례 앞부분>`. 판정은 `benchmarks/lib_fluid_valves/bench_valve_sweep.jl` (사례 113개, 약 20분)이다.
다른 정확도 문제를 고치는 순서와 요령은 [handoff/accuracy-fixes.md](../handoff/accuracy-fixes.md)에 있다.

## 인수인계 (2026-12-24, 175 2차)

- 2차 결과와 바꾼 기준식은 [docs/reports/175-valve-comparison-fixes.md](../reports/175-valve-comparison-fixes.md)의 "2차" 절.
  유압 43개 중 42개, 등온 액체 27개 중 24개, 열 액체 13개 중 12개, Spool Orifice Flow Force (FF1, FF2)가 Simscape와 맞는다.
- 새 틀: 직렬 우회 유로 `SeriesValvePath` (`SpoolValveH`의 `series_paths`, T1 압력은 부품 안에서 푼다),
  이상 4방향 `IdealFourWayValveH`, 유압 게이트 `HydraulicGateGeometry`, 둥근 구멍 사이 `round_holes_area`,
  원뿔 자리의 열림 지연과 매끈하게 자르기 `ConicalSeatOpening`, 일부 경로만 늦추는 `PressurePathValve.lagged_paths`,
  로지스틱 면적 `PressureOpeningArea.logistic`.
- 유압 (H) 블록의 열림 매끈하게 하기 기본값은 0이다 (Simscape 유압 블록은 0과 1에서 바로 자른다).
- 2026-12-26 (보고서 175b): PC에서 기록한 밸브 사례가 모두 Simscape와 1e-5 안에서 맞는다. 남은 밸브 비교는 없다. 식은 MathWorks 블록 문서 (mathworks.com/help/hydro/ref/)에 있다.
  문서에 없는 것은 기록의 유량에서 면적, 열림, 지연의 목표를 차례로 거꾸로 셈하면 빨리 찾는다.
- 습공기를 비교할 때는 두 쪽의 물성 표를 같게 한다. 내장 표로 돌린 기록이면 `benchmarks/compare/simscape_moist_air_table.jl`을 쓴다.
- 새 기체 밸브를 만들면: 매끈하게 자르는 것이 열림인지 면적인지 문서와 기록으로 확인한다 (`smooths_valve_area`).
- 주의: 상태 없는 회로망은 앞 기록의 해에서 Newton을 시작하고, 실패하면 `block.initial_algebraic`에서 한 번 더 푼다 (`solve_network!`).
  앞 해만 쓰면 IL 펌프 시험 (503, 503b)이 발산했다.
- 주의: NuriNetwork 전체 시험이 한 프로세스로 2시간을 넘는다 (백그라운드 한도). runtests.jl의 include 줄을 범위로 나눠
  여러 julia로 동시에 돌린다. 앞 파일의 도움 함수를 쓰는 파일 (sparse_network, moist_air_*, two_phase_*)은 그 파일과 같이 돈다.
- 402 D2 DOPRI5 rtol 1e-8 한계는 사용자 결정으로 2e-7이다 (보고서 끝 절).

## 인수인계 (2026-12-24, 175 1차)

- PC Simscape 직접 비교 (docs/problems/175, 176)의 고침을 이 스레드가 맡는다. 1차 결과와 바꾼 기준식은
  [docs/reports/175-valve-comparison-fixes.md](../reports/175-valve-comparison-fixes.md).
- 기체·습공기 밸브는 `valve_nozzle`로 Local Restriction의 `nozzle_flow`를 켠다 (이상 노즐 식 `nozzle_valve_flow`).
  새 G·MA 밸브를 만들면 `domain_restriction_template`이나 `valve_nozzle`을 거치게 한다.
- 확인 방법: `julia --project=. benchmarks/compare/simscape_valve_sweep.jl <사례 앞부분>`. 기록이 저장소에 있는 사례만
  `benchmarks/lib_fluid_valves/bench_valve_sweep.jl`이 1e-5로 판정한다. 2026-12-26부터 모든 사례의 기록이 저장소에 있다.
- 여기 적은 다음 일은 2차와 175b에서 모두 끝났다 (영향 순): 유압 매끈하게 하기 기본값 0 (175 1번), 4방향 A~K 유로 (4번), 볼·게이트 면적 (2, 3, 16번),
  셔틀·겹침·구멍 사이·원뿔 카트리지·카운터밸런스·4포트 작동기·3방향 감압·보상기 (5~14번), 습공기 2.2e-4 (PC 다시 기록),
  Spool Orifice Flow Force 매끈한 열림 (176). 기준식 바꾸는 것은 사용자가 허락했다 (바꾼 곳은 보고서에 적는다).

## 인수인계 (2026-12-23, 411)

- 공용 함수 `smoothed_opening_fraction` (src/lib_fluid_valves/valve_opening.jl)과 기울기 `smoothed_opening_slope`
  (pressure_control_valves.jl)를 조각 2차식으로 바꿨다. w = f/2, λ ≤ 0 → 0, 0 < λ < w → λ²/(2w(1−w)),
  가운데 직선 (λ − w/2)/(1 − w), 1 − w < λ < 1 → 1 − (1−λ)²/(2w(1−w)), λ ≥ 1 → 1.
  출처: 유체 관 스레드가 PC Simscape 강제 입력 기록으로 확인 (Orifice IL 4.5e-13, Check Valve IL 3.1e-11, f = 0.01).
  예전 쌍곡선 식은 닫힘에서도 면적이 남아 체크 밸브 Δp = 0 면적이 Simscape의 약 14배였다.
- 이 함수를 쓰는 곳: 오리피스 (IL, 분야별), 스풀·겹침 오리피스, 압력 제어 밸브 전부 (면적 규칙), 유량 제어 밸브
  (`valve_geometries.jl` 매끈한 자르기), 밸브 작동기. 따로 쓰는 매끈하게 하기 식은 없다.
- 바뀐 동작: 닫힘·완전 열림 밖에서 면적 기울기가 정확히 0이다. 그래서
  - 시험 점이 열림 구간 끝 밖이면 기울기 0 → 405 체크·감압 시험의 압력을 구간 가운데로 옮겼다.
  - 밸브가 완전히 닫혀 상태가 멈추면 적분기 걸음이 커진다. 406 C2 (셔틀)에서 BDF가 공급 압력 혹을 건너뛰어
    다른 해로 갔다 → 벤치마크에 최대 걸음 t_end/50 (Simscape 기본값)을 넣었다. 새 망에서도 이런 일이 생기면
    최대 걸음을 먼저 의심한다.
  - 2차 미분이 끊겨 DOPRI5가 이음점을 큰 걸음으로 넘으면 엄격한 허용오차 (rtol 1e-8, 1e-10) 오차가 커진다.
    AGENTS.md는 오차 한계를 바꾸지 못하게 하므로 한계는 그대로 두고, V1, D1, F2, P1 벤치마크에 최대 걸음
    t_end/20000을 넣었다 (각 fixture의 `*_MAXIMUM_STEP_S`). 기준해 (DOPRI5 rtol 1e-12)는 정확하다 (rtol 1e-13과 3e-12 차이).
  - 406 C2 (셔틀, H): 두 밸브에 `locate_kinks=true`를 켰다. 경로 압력 밸브 (`PressurePathValve`)의 선택 기능으로,
    열림 비가 이음점 (`opening_kink_points`)을 지나는 순간을 감시 함수로 찾아 적분기를 그 점에서 다시 시작한다.
    모드는 지난 이음점 수일 뿐이고 식은 모드를 쓰지 않는다. 기본은 꺼져 있어 다른 모델의 계산은 그대로다.
    이것으로 NDF rtol 1e-10이 1.3e-9 → 1.8e-10 (한계 7e-10 안)이 되었다.
  - C2 DOPRI5 rtol 1e-10 한 칸만 사용자 결정 (2026-12-23)으로 한계를 2e-10 → 2e-9로 다시 쟀다 (잰 값 4.4e-10).
    오차는 끝 시각 한 점에만 있고 끝 직전 빠른 압력 변화의 누적 오차다 (rtol 1e-11이면 3e-11). 나머지 89칸은 예전 한계다.
  - P1에 같은 기능을 시험했지만 DOPRI5 1e-10이 9.6e-10 (한계 5e-10)이라 쓰지 않았다. V1, D1, F2, P1은 최대 걸음으로 둔다.
  - 후속 작업: NuriODE에서 꺾인 곳 (2차 미분 불연속)을 다루기. 고치면 최대 걸음 제한과 locate_kinks를 다시 본다.
- 유체 관 스레드는 Cylinder Cushion에 같은 식을 임시로 두었다. 이 PR 병합 뒤 공용 함수로 바꿔도 된다.
- 다음 일: CLI 등록 (Electrical 공통 PR 뒤), 확인 대기 목록 (회전 볼 l(φ), 4-Way A–K 중심, 6-Way 우회, Solenoid,
  게이트 Δl 부호, IL 서보 정지 매끈한 전이, 팽창 밸브 닫힘 근처 매끈하게 하기), 면적 중앙 차분 최적화.

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| 400 오리피스 | 13 | (이 PR) | 대기 |
| Simscape Fluids (Hydraulics) | Orifices | - | 9 |
| Simscape Fluids (Hydraulics) | Valves | Directional Valves | 20 |
| Simscape Fluids (Hydraulics) | Valves | Flow Control Valves | 9 |
| Simscape Fluids (Hydraulics) | Valves | Pressure Control Valves | 4 |
| Simscape Fluids (Hydraulics) | Valves | Valve Actuators | 9 |
| Simscape Fluids (Hydraulics) | Valves | Valve Forces | 2 |
| Simscape Fluids | Gas | Valves & Orifices / Directional Control Valves | 5 |
| Simscape Fluids | Gas | Valves & Orifices / Flow Control Valves | 4 |
| Simscape Fluids | Gas | Valves & Orifices | 1 |
| Simscape Fluids | Gas | Valves & Orifices / Pressure Control Valves | 2 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Directional Control Valves | 9 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Flow Control Valves | 7 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Orifices | 4 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Pressure Control Valves | 5 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Valve Actuators & Forces | 4 |
| Simscape Fluids | Moist Air | Valves & Orifices / Directional Control Valves | 6 |
| Simscape Fluids | Moist Air | Valves & Orifices / Flow Control Valves | 4 |
| Simscape Fluids | Moist Air | Valves & Orifices | 1 |
| Simscape Fluids | Moist Air | Valves & Orifices / Pressure Control Valves | 3 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Directional Control Valves | 6 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices | 2 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Flow Control Valves | 3 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Pressure Control Valves | 4 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Directional Control Valves | 3 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Flow Control Valves | 1 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices | 1 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Pressure Control Valves | 2 |
| Simscape Fluids | Valve Actuators | - | 2 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 400 오리피스 | 13 | 병합 | 끝 (175, 175b) |
| 401 분야별 오리피스 | 5 | 병합 | 국부 조임과 동치 시험으로 대신함 |
| 402 방향 밸브 | 20 | 병합 | 끝 (175, 175b) |
| 403 분야별 방향 밸브 | 13 | 병합 | 국부 조임과 동치 시험으로 대신함 |
| 404 유량 제어 밸브 | 16 | 병합 | F1 (IL), F2 (H) 손으로 쓴 식 기준해 |
| 405 압력 제어 밸브 | 22 | 병합 | P1 (IL), P2 (H) 손으로 쓴 식 기준해 |
| 406 경로 압력 밸브 | 12 | 병합 | C1 (IL), C2 (H) 손으로 쓴 식 기준해 |
| 407 밸브 작동기와 힘 (1차분) | 8 | 병합 | 해석해 (1차 지연) |
| 408 압력 보상 유량 밸브 (1차분) | 4 | 병합 | 손으로 쓴 식 (단위 시험) |
| 408 온도 제어 밸브 | 3 | 병합 | 국부 조임과 동치 시험 |
| 408 카트리지 밸브 삽입체 | 3 | 병합 | 손으로 쓴 식 (단위 시험) |
| 409 원격 제어 밸브, 힘, 작동기, 서보 실린더 | 10 | PR #27 병합 | Simscape R2026a 수치 (PC) |
| 410 분배 밸브, 온도식 팽창 밸브 | 3 | PR #30 | Simscape R2026a 수치 (PC) |
