# 3D 자동 해석 실행 안내와 검증 기록

## 구현한 것

`bin/nuri.jl`과 `solvers/fields/auto3d.jl`에서 명시적인 `[auto3d]` 표를 인식한다. `NuriFields.jl`, `entry.jl`, `audit.jl`이 Julia 호출을 같은 준비 경로로 연결한다. 기존 열전도·정적 구조·옥트리 투영 솔버가 실제 방정식을 푼다. 원본 TOML은 복사해 처리한다. `[auto3d]`가 없는 경우의 기존 솔버, 비정상 체크포인트 경로와 출력 정책은 유지한다.

### 처음 사용하는 경우

1. `examples/auto3d`에서 발열체 heat, 인장봉 tension, 외팔보 bending, 평행판 channel 중 하나를 복사한다. 예제에는 격자나 수치 해법이 없다. 측정한 치수, 물성, 경계와 하중을 SI로 입력한다. 다른 단위계를 변환하거나 값의 단위를 추측하지 않는다.
2. 아래처럼 plan으로 크기, 상한, 물리 경계, 단위, 계산 방법, 선택 이유와 자동·명시 구분을 읽는다. 구조는 선형해가 있어야 비선형 여부를 판정할 수 있다. 계획 단계에서 구조해를 만들지 않는다. 유동 계획은 예산을 통과하면 실제 격자까지 만든다.
3. run으로 사람이 읽는 요약을 얻는다. check는 **한 번 더 계산**하고 TOML 수지와 관측값을 출력하므로 기계 판독이 필요하면 run 대신 쓴다. 유동은 steady_reached를 확인한다. 시간 상한에 걸리면 steady_not_reached로 남는다. 종료코드 0만으로 정상 수렴을 판정하지 않는다.

```bash
julia --startup-file=no -t1 --project=. bin/nuri.jl plan examples/auto3d/heat.toml
julia --startup-file=no -t1 --project=. bin/nuri.jl run examples/auto3d/heat.toml
julia --startup-file=no -t1 --project=. bin/nuri.jl run examples/auto3d/tension.toml
julia --startup-file=no -t1 --project=. bin/nuri.jl run examples/auto3d/bending.toml
julia --startup-file=no -t1 --project=. bin/nuri.jl check examples/auto3d/channel.toml
```

Julia API는 프로젝트 루트에서 아래처럼 쓴다. `solve_file`과 `check_file`도 표를 인식한다. 저수준 `NuriCore.run_case`를 원본 입력에 직접 호출하면 새 전처리를 거치지 않는다.

```julia
using NuriCore
include("solvers/fields/NuriFields.jl")
using .NuriFields
model = load_case("examples/auto3d/bending.toml")
plan = prepare_auto3d(model).plan
solved = solve_auto3d(model)
solved.checks["nonlinear"], solved.checks["correction_ratio"]
```

### 지원하는 물리 입력과 한계

모든 예제에서 `auto3d.units = "SI"`가 필요하다. `auto3d.max_cells`로 분야별 상한을 낮출 수 있다. 명시값은 유효하면 우선하고 예산을 넘으면 계산을 거부한다. 자동 선택은 `DecisionLog`에 남는다. 격자 이외의 메모리, 실행 시간, 오차를 보증하는 장치는 아니다. 같은 TOML을 쓰더라도 표시 단위만 SI로 바꾼 잘못된 숫자는 식별하지 못한다.

- **정상 열전도**는 단일 양수 열전도율 k, 선택적 균일 발열 q, 온도 또는 열유속 경계를 받는다. 온도 기준 하나 이상이 필수다. 미지정 영역은 단열이다. 복수 조건은 서로 다른 외곽 면 중앙을 포함하는 영역으로 지정한다. 영역이 일부 겹치면 기존 솔버의 첫 일치 규칙이 적용되므로 면이 겹치게 지정하지 않는다. 기본은 가장 긴 변 8분할, 추정 두께 4칸 이상과 곡률 세분화다. `temperature_indicator_K`를 주면 1차원 일정 발열의 선형 보간 척도 |q|h²/(8k)도 사용한다. 발열이 0이면 이 지표를 생략한다. 명시한 `mesh.root_cells`, `surface_level`, `interior_level`, `max_level`을 존중한다. 바깥 여유와 가능한 곡률 단계를 포함해 완전 세분화한 상한 80,000칸을 검사한다. 이 경로는 목표 함수 적응이나 자동 형상 삭제를 사용하지 않는다.
- **정적 구조**는 직육면체 한 개, 영률·푸아송비, 한 면 전체 고정, 다른 한 면 전체에 총힘 벡터가 필요하다. 짧은 변에 2개, 긴 변에 20개 이상 Q2 요소를 둔다. `mesh.element_size`로 명시할 수 있다. 최대 1,200요소, 배경 자유도 12,000개다. 선형해를 큰 변형 평형식에 넣은 첫 보정비 η가 기본 1%를 넘으면 기하 비선형을 켠다. `analysis.geometric_nonlinearity`는 auto, on, off를 받는다. off에서 영향이 크면 경고한다. 재료 비선형, 소성, 좌굴 후 거동과 안전성 인증은 다루지 않는다.
- **정상 평행판 유동**은 밀도, 동점도, 세 축 영역, x_min의 y 포물선 유입과 x_max 유출, y 양면 벽과 z 양면 미끄럼을 명시한다. 세 방향에 8칸 이상으로 시작해 경계를 이동시키지 않는 간격을 찾는다. 포물선 유입의 합성 중점 유량 상대오차 1/(2 Ny²)를 `inlet_indicator`(기본 0.01) 이하로 고른다. `grid.cell_size`, `grid.inflow_quadrature`(midpoint 또는 integrated), `time.scheme`, `time.end_time` 등을 명시할 수 있다. 단일 단계 옥트리 상한 100,000칸, 추산 20,000단계와 2천만 칸×단계를 검사한다. 추산은 시간 간격 상한을 사용하므로 실제 단계 수의 상한은 아니다. 임의 유동 영역, 물체, 난류와 연결되는 범용 자동 설계는 이번 대상 밖이다. 기존 H/80은 종전 TOML에서 실행한다.
- **형상**은 열전도에서 기본 도형, CSG 또는 소형 STL의 SDF를 쓴다. 파일 경로는 현재 실행 디렉터리 기준이다. 최대 32개 도형 또는 256 KiB·256삼각형 STL이다. STL 방향 쌍, 열린 모서리, 퇴화, 형상 범위와 내부 표본을 검사한다. 얇은 영역은 내부 표본을 놓쳐 보수적으로 거부될 수 있다. 자기 교차, 모든 국소 세부 형상, 연결 성분별 경계와 면 전체의 유효성까지 증명하지 않는다. CSG와 STL 시험은 각각 한 형상의 상수 온도 보존만 확인했다. STEP 변환은 포함하지 않았다.

## 테스트 결과

Julia 1.13.4, 단일 스레드로 위 CLI 및 인수본 code의 회귀를 실행했다. 패치 적용 및 재현 방법은 인수본 README.ko.md에 있다.

|문제|기준|실측|
|---|---|---|
|발열체|x=0.0325 m, T=300+20x/0.08+q x(0.08−x)/(2k)=339 K|명시 10 mm 338.6250001 K, 자동 5 mm 338.8750000 K. 자동 상대 잔차 3.50×10⁻¹¹|
|구멍 CSG와 닫힌 STL|전면 310 K, 무발열|각각 309.999999924 K, 309.9999999999 K|
|인장봉|ν=0, FL/(EA)=10 μm, F/A=10 MPa|10.00005 μm, 10.00000 MPa. η=0.00750%로 선형|
|외팔보|저장소 large_deflection_cantilever.toml에 기록된 CalculiX 2.24 끝단 중앙 하향 0.4929 m, 수평 단축 0.1603 m|η=24.22%로 큰 변형, 하향 0.493095 m, 단축 0.160466 m. 강제 선형 하향 0.664908 m|
|채널|Q=2Umax H W/3=0.000666666667 m³/s, 중앙 0.1 m/s|8칸 중점 +0.78125%, 중앙 0.1007842 m/s. 12칸 +0.34722%, 중앙 0.1003477 m/s|
|채널 8칸 면적분|같은 유입 유량|상대차 6.66×10⁻¹⁶, 중앙 0.10000367 m/s, 480단계 정상 판정|

외팔보의 최대 절점 변위 크기 0.520339 m는 끝단 중앙 수직 성분과 다른 관측량이다. 좌굴 계수 약 1.62 경고가 있어 실제 설계에는 별도 검토가 필요하다. CalculiX를 새로 실행하지 않았다. 열의 지표와 유동 유입 적분 오차, 전체 수지는 각각 다른 양이다. 두 해상도의 비교로 격자 수렴 차수 또는 해 전체 오차를 인증하지 않는다.

## 명세와 다른 점

사용자 지시에 따라 짧은 사례와 지정된 회귀만 실행했다. 전체 벤치마크, H/80 장시간 계산, H/128은 실행하지 않았다. 별도 계획 원문 plans/3d-auto-analysis-plan.md가 사본에 없어 ROADMAP.md, docs/plan.md, docs/handoff.md와 실제 구현을 참고했다.

## 겪은 문제

|문제|원인|해결 방법|상태|
|---|---|---|---|
|격자 오류 두 건이 자료형 변환 오류로 표시됨|Julia API에서 실수 전용 사전에 문자열 자동값을 기입|입력 복사본의 해당 하위 표를 이종 값 사전으로 준비|해결|
|면적분 유입의 0.4초 대조가 정상 미도달|321단계에서 시간 상한 도달|실패 기록 보존. 종료 시각을 자동 선택하자 같은 정상 허용치에서 480단계에 통과|해결|

## 질문

없음.
