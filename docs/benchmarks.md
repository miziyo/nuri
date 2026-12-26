# 벤치마크 목록

각 단계의 완료 조건이다. "기준값 확인" 열의 뜻:

- **확인함:** 2026-11-11에 출처 사이트에서 직접 확인했다.
- **명세 때 확인:** 작업 명세를 쓸 때 원 출처에서 기준값을 확인한다. 그 전에는 숫자를 쓰지 않는다.

**수집 규칙 (2026-11-27 사용자 결정, `ROADMAP.md` "목표와 진행 방식"):** 단계나 묶음을 시작할 때 그 기능의 공개 검증 문제를 크기와 상관없이 모두 이 표에 더한다. 출처는 상용 검증 예제(Ansys Verification Manual 목표값, Simscape/Simulink 예제), 오픈소스 솔버의 튜토리얼과 검증 사례(BARAM/OpenFOAM, OpenModelica, CalculiX, EPANET — 직접 실행해 같은 입력으로 비교), 문헌 벤치마크다. 실행할 수 없는 상용 도구는 매뉴얼의 목표값과 비교한다.

## 1단계 — 열전도

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 선형 온도 분포 (열원 없음) | 해석해 | 교과서 | 해석해 |
| 균일 열원 포물선 분포 | 해석해 | 교과서 | 해석해 |
| 제조해 `T = sin(πx/L)` | MMS | Salari & Knupp, SAND2000-1444 | 해석해 |
| 반무한 고체 비정상 전도 (erf 해) | 해석해 | 교과서 | 해석해 |
| NAFEMS T 계열 (열) | 표준 | NAFEMS, The Standard NAFEMS Benchmarks | 명세 때 확인 |

## 2단계 — 0D·1D 시스템

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| Van der Pol(VDPOL), Robertson(ROBER), HIRES | ODE (강성) | Test Set for IVP Solvers release 2.4, Bari 대학. `src/problems/*.f`의 식과 기준해, `report/prologue.pdf`의 scd 정의 | 확인함 (2026-11-23, 작업 010) |
| 같은 3문제의 MATLAB `ode15s` 결과 (NDF, BDF) | 코드 간 비교 | MATLAB R2026a, `benchmarks/matlab/ode15s_ivp_testset.m` → `benchmarks/data/ode15s_ivp_testset.csv` | 실행함 (2026-11-23, AMD Ryzen 5 7600) |
| BEAM (80개 미지수, 감쇠 없는 탄성 보, 진동 강성) | ODE (강성, 고유값이 허수축 근처) | Test Set for IVP Solvers release 2.4, `src/problems/beam.f`, `report/beam.pdf` | 확인함 (2026-11-24, 작업 012) |
| BEAM의 MATLAB `ode15s` 결과 (NDF, BDF) | 코드 간 비교 | MATLAB R2026a, `benchmarks/matlab/ode15s_beam.m` → `benchmarks/data/ode15s_beam.csv` | 실행함 (2026-11-24, AMD Ryzen 5 7600) |
| MEDAKZO (400개 미지수, 띠 구조) | ODE (강성, 큰 문제) | Test Set for IVP Solvers release 2.4, `src/problems/medakzo.f`, `report/medakzo.pdf` | 확인함 (2026-11-23, 작업 011) |
| 2D 열전도 (단위 정사각형, 5점 차분, 100~10,000개 미지수) | 해석해 (이산 라플라시안의 고유벡터) | 작업 011 | 해석해 |
| 위 두 문제의 MATLAB `ode15s` 결과 (JPattern 사용) | 코드 간 비교 | MATLAB R2026a, `benchmarks/matlab/ode15s_large_problems.m` → `benchmarks/data/ode15s_large_problems.csv` | 실행함 (2026-11-23, AMD Ryzen 5 7600) |
| 블록 시스템 속도 모델: 2D 열 격자(100~10,000 절점), 건물(방 10~100개, 비례 제어), TwoMasses | 해석해 (고유벡터, 행렬 지수) | 작업 013, `benchmarks/system_speed_models.jl`. TwoMasses는 Modelica.Thermal.HeatTransfer.Examples.TwoMasses의 값 | 해석해 |
| 위 모델의 Simulink/Simscape 결과 (daessc, ode15s, 허용 오차 1e-3~1e-8) | 코드 간 비교 | MATLAB R2026a Simscape, `benchmarks/matlab/simscape_reference.m` → `benchmarks/data/simscape_013.csv`. 4,900 절점부터 메모리 부족 | 실행함 (2026-11-24, AMD Ryzen 5 7600) |
| Pleiades (28개 미지수, 7개 별, 비강성) | ODE (비강성) | Test Set for IVP Solvers release 2.4, `report/plei.pdf` 표 II.6.2(기준해), 표 II.6.3(DOPRI5 실행 통계) | 확인함 (2026-11-25, 작업 014). 검수 시제품이 DOPRI5 통계를 정확히 재현 |
| DETEST D1~D5 (케플러 궤도, 이심률 0.1~0.9, t ∈ [0, 20]) | 해석해 (케플러 방정식) | Hull, Enright, Fellen, Sedgwick, SIAM J. Numer. Anal. 9(4), 1972, 603–637, 부록 I 문제군 D | 확인함 (2026-11-25, 사용자가 원문 PDF 제공) |
| Arenstorf 궤도 (제한 삼체 문제의 주기 해) | 해석해 (주기 T 뒤 초기값으로 돌아옴) | Hairer, Nørsett, Wanner, Solving ODEs I, 2nd ed., 1993 (원문 직접 확인 못 함; MATLAB `ode45` 10⁻¹⁰에서 궤도가 약 5e-9 이내로 닫힘) | 해석해 |
| 위 7개 문제의 MATLAB `ode45` 결과 (허용 오차 1e-4~1e-10) | 코드 간 비교 (같은 방법) | MATLAB R2026a, `benchmarks/matlab/ode45_nonstiff.m` → `benchmarks/data/ode45_nonstiff.csv`. 판정은 `benchmarks/compare/alternating_timing.jl` | 실행함 (2026-11-25, AMD Ryzen 5 7600) |
| ARGESIM C21 상태 이벤트 (튀는 공, 다이오드 RLC, 진자) | 표준 (정의) + 해석해 + 코드 간 비교 | Körner, Breitenecker, SNE 26(2), 2016, DOI 10.11128/sne.26.bn21.10339. Simulink 해답: Heitmann, Junglas, Petrucha, SNE 31(1), 2021, DOI 10.11128/sne.31.bn21.10556. Modelica 해답: Disselkamp, Junglas, Niehüser, Schönfelder, SNE 28(2), 2018, DOI 10.11128/sne.28.bn21.10411 | 세 편 모두 원문 확인함 (2026-11-25). 015(튀는 공): 자체 고정밀 기준해 `benchmarks/data/c21_*.csv` (검사 5개 통과), 출판 v0 = 4.39563은 재현되지 않음 (기준해 4.40523) |
| Water tube system, Transistor amplifier | DAE | 같은 출처 | 목록 확인함, 값은 명세 때 확인 |
| 열회로망 (RC 회로) | 해석해 | 교과서 | 해석해 |
| 막대 + 집중 열용량 연동 해석 | 일체형 기준해 (행렬 지수) | 작업 007 | 해석해 |
| 우주 공간 평판의 복사 평형 | 해석해 | 교과서 (Stefan-Boltzmann 법칙) | 해석해 |
| 복사 차폐 N장: 열유량 1/(N+1) | 해석해 | Incropera 외, Fundamentals of Heat and Mass Transfer, 표면 사이 복사 교환 장 | 해석해 |
| 전도 + 복사 혼합 회로 | 제조해 | 작업 008 | 해석해 |
| 열용량의 복사 냉각 (Stefan 냉각) | 해석해 (변수 분리) | 교과서 | 해석해 |
| 열용량 + 복사 표면 냉각 | 해석해 (변수 분리) | 작업 008 | 해석해 |
| 선형·비선형 대수 루프 (`y = kc/(1+k)`, `x = 6 − x²`) | 해석해 | 작업 009 | 해석해 |
| 열회로망 + 제어기 대수 루프 | 제조해 | 작업 009 | 해석해 |
| 상태가 있는 대수 루프 (`y + y³ = x`, `dx/dt = −y`) | 해석해 (변수 분리) | 작업 009 | 해석해 |
| Modelica 표준 라이브러리 Thermal·Fluid 예제 | 코드 간 비교 | modelica/ModelicaStandardLibrary, OpenModelica로 실행 | 명세 때 확인 |
| ARGESIM C21 다이오드 RLC 회로 (이상, 구간 선형, Shockley 전체, C21 차단형) | 해석·수치 기준해 | Körner, Breitenecker, SNE 26(2), 2016. 이상: BigFloat 닫힌 해, 나머지: DOP853 대 Radau (`benchmarks/data/electrical_c21_*`) | 확인함 (2026-11-26, 작업 017b) |
| 반파 정류기 (지수 다이오드, R‖C) | 수치 기준해 | 작업 017b, DOP853 대 Radau 1.3e-12 V (`electrical_rectifier_reference.csv`) | 확인함 (2026-11-27) |
| 위 회로의 Simscape 결과 (구간 선형, 지수) | 코드 간 비교 | MATLAB R2026a Simscape, `benchmarks/matlab/simscape_electrical.m` → `simscape_electrical_*.csv`. 이상·차단형은 Simscape 대응 없음 | 실행함 (2026-11-27, AMD Ryzen 5 7600) |
| 기초 전기 블록 회로 E1~E7 (R, C·L의 r·g, 직류·교류·제어 원천, 센서) | 해석해 + 코드 간 비교 | 작업 017b. Simscape `benchmarks/matlab/simscape_components.m` → `simscape_components_E*.csv` (해석해와 3.5e-9 이하) | 실행함 (2026-11-27) |
| 고정 간격 상태 이벤트의 관측 차수 (선형 저항 공, C21 튀는 공, C21 이상 다이오드, 접촉 공) | 해석해 + 기존 기준해 | 작업 017c. 선형 저항 공은 BigFloat 닫힌 해, 나머지는 015·017b 기준 (`c21_bounces_drag.csv`, `electrical_c21_ideal_reference.csv`, DOPRI5 1e-12) | 통과 (2026-11-27, 017c B1~B4) |
| Simulink 고정 간격 풀이기(ode1, ode2, ode4)의 고정 간격 영점 교차 검출 | 코드 간 비교 (보고만) | 작업 017c 검수. `benchmarks/matlab/simulink_fixed_zero_crossing.m` → `simulink_fixed_zc_linear_drag.csv`, 비교 `benchmarks/compare/fixed_step_events_simulink.jl` (문제 기록 1.49) | 실행함 (2026-11-27, R2026a) |
| ARGESIM C21 줄 진자 (기본 모의, 풀이기 의존성, 반동 γ) | 해석·수치 기준해 + 출판 해답 | 작업 018. 자체 BigFloat 기준해 `benchmarks/data/c21_pendulum_events.csv`, `c21_pendulum_kick.csv`. 정지 시각 Modelica 7.5962714 s (Simulink 7.5965376 s는 2.7e-4 s 틀림), γ −21.9911, −10.1501, −14.1982 | 통과 (2026-11-27, 018 B1~B4) |
| 위 진자의 MATLAB `ode45`, `ode15s` + Events | 코드 간 비교 (시간) | 작업 018. `benchmarks/matlab/c21_pendulum.m` | 10회차 판정 합격, 시간 비 중앙 0.13 (2026-11-27) |

## 3단계 — 1D 배관

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 단일 배관 압력강하 (Darcy-Weisbach, Colebrook) | 해석해 | 교과서 | 해석해 |
| EPANET Net1 (접합 9, 배관 12, 저수지 1, 탱크 1, 펌프 1) | 코드 간 비교 | OpenWaterAnalytics/EPANET `example-networks/` | 구성 확인함 |
| EPANET Net2, Net3 | 코드 간 비교 | 같은 출처 | 구성 확인함 |
| 저수조-배관-밸브 수격 (Joukowsky) | 해석해 | 교과서 | 해석해 |
| 수격 실험 비교 | 실험 | 논문 (명세 때 선정) | 명세 때 확인 |

## 4단계 — 2D 구조·열

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 패치 테스트 | 코드 검증 | 교과서 | 해석해 |
| 2D 제조해 (열, 탄성) | MMS | SAND2000-1444 | 해석해 |
| NAFEMS LE1 타원 막: 점 D의 σyy = 92.7 MPa | 표준 | NAFEMS | 확인함 (2차 출처) |
| NAFEMS LE·FV 계열 | 표준 | NAFEMS | 명세 때 확인 |
| CalculiX 같은 문제 | 코드 간 비교 | CalculiX | 명세 때 실행 |

## 5단계 — 2D 유동

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| Taylor-Green 와류 | 해석해 | 교과서 | 해석해 |
| 뚜껑 구동 공동 유동 (Re 100~1000) | 표준 | Ghia, Ghia & Shin (1982) | 명세 때 확인 |
| DFG 원통 유동 2D-1 (Re 20), 2D-2 (Re 100), 2D-3 | 표준 | Featflow CFD Benchmarking Project (Schäfer & Turek 1996) | 목록 확인함, 값은 명세 때 확인 |
| Blasius 평판, 후향 계단 | 표준 | NPARC Alliance V&V Archive (NASA Glenn) | 목록 확인함 |
| Sod 충격파관, 경사 충격파, Prandtl-Meyer 팽창 (압축성, 선택) | 해석해 | NPARC Archive | 목록 확인함 |
| OpenFOAM 같은 문제 | 코드 간 비교 | OpenFOAM | 명세 때 실행 |

## 6단계 — 연성

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 0D-1D 연결 해석해 | 해석해 | 명세 때 설계 | 해석해 |
| 자연대류 (가열 공동) | 표준 | MIT Benchmark 2001 (Featflow), de Vahl Davis (1983) | 목록 확인함, 값은 명세 때 확인 |
| 유체-고체 열전달 (CHT) | 해석해 / 코드 간 비교 | 명세 때 선정 | 명세 때 확인 |
| Turek-Hron FSI | 표준 | Featflow FSI Benchmark | 목록 확인함, 값은 명세 때 확인 |

## 3D 공통 기반 (작업 101, 2026-12-17)

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| STL 상자의 부호 거리 = 정확한 상자 거리 (G1) | 해석해 | 작업 101 | 해석해 |
| 구의 잘린 칸 부피 Σθh³ = 4πR³/3, 단계 2~5 (G2) | 해석해 | 작업 101 | 해석해 |
| 판 + 구멍: 형상 기준 세분화의 칸 수 ≤ 균일 격자의 1/2 (G3) | 자체 기준 | 작업 101 | 자체 기준 |
| 특징 찾기 함정 경우: 작은 구멍 2, 돌기 1, 큰 구멍 제외, 하중 면 옆 구멍 보호 (G4) | 자체 기준 | 작업 101 | 자체 기준 |
| defeaturing 함정 벤치마크 (노치 막대 응력 집중, 하중 옆 작은 구멍, 얇은 리브와 무관한 특징): 함정 특징을 지우지 않음, 추정/실제 영향 비가 범위 안, 자동 결과가 전체 형상 해와 허용 오차 안. 통과해야 자동 지우기를 켠다 | 자체 기준 + 해석해 | 3D 계획 (2026-12-17) | 열전도·구조 작업 때 정함 |
| 큰 변형 자동 판단: 선형이면 충분한 경우와 아닌 경우를 섞어 판단이 모두 맞음 | 해석해 (큰 처짐 외팔보) | 3D 계획 (2026-12-17) | 작업 103 S7·S8에서 정함 |

## 3D 구조 해석 (작업 103, 2026-12-17)

`benchmarks/bench_solid3d.jl`. CalculiX 기준값은 `benchmarks/calculix/solid3d_beams.jl` (CalculiX 2.24, conda-forge)로 만든다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 외팔보 끝 하중 선형 (ν = 0), 허용 1e-3 (S1) | 해석해 | Timoshenko 보 | 해석해 |
| 둥근 막대 외팔보, 잘린 요소, 격자 3개, 모두 ≤ 2e-4 (S2, 작업 112에서 바꿈) | 해석해 | Timoshenko 보 (κ = 6/7) | 해석해 |
| 큰 처짐 외팔보 elastica PL²/EI = 1, 3, 허용 1e-2 (S3) | 해석해 | Mattiasson 1981 표, 사격법 | 해석해 |
| 선형 외팔보 ν = 0.3 (S4), 큰 처짐 외팔보 PL²/EI = 2 (S5), 양끝 고정 보 막 효과 (S6), 허용 5e-3 | 상용·공개 코드 | CalculiX 2.24 C3D20 | 클라우드에서 실행함 |
| 큰 변형 자동 판단 함정 8경우: 판단이 모두 맞음, 추정/참값 비 [0.3, 3] (S7) | 자체 기준 | 작업 103 | 큰 변형 해와 선형 해의 실제 차이 |
| 좌굴 하중을 넘은 완전한 기둥 (1.5 P_cr 켬, 0.3 P_cr 끔) (S8) | 해석해 | Euler 좌굴 하중 | 해석해 |
| 구멍 뚫린 STEP 판 당기기: 모서리 변위 1e-3 안, 최대 von Mises 6 % 안 (요소 5 mm), 3 % 안 (2 mm) (S9, 작업 112) | 상용·공개 코드 | CalculiX 2.24 C3D10 (`benchmarks/calculix/solid3d_plate_hole/`) | 클라우드에서 실행함, 두 격자 차이 0.05 % |
| 같은 판, 최대 응력 근처의 요소를 자동으로 나누기: 시작 요소 8 mm와 5 mm, 최대 von Mises 3 % 안, 모서리 변위 2e-3 안, 자유도 6.5만 미만 (S10, 작업 113) | 상용·공개 코드 | S9와 같은 기준값 | 클라우드에서 실행함 |
| 한쪽을 완전히 고정한 계단 모양 STEP 판: 응력이 무한대인 오목한 모서리를 빼고 구멍의 최대 von Mises 3 % 안, 모서리 변위 1 % 안, 시작 요소 6 mm와 5 mm (S11, 작업 114) | 상용·공개 코드 | CalculiX 2.24 C3D10 (`benchmarks/calculix/solid3d_stepped_plate/`) | 클라우드에서 실행함, 두 격자 차이 0.3 % |
| 안쪽을 둥글린 STEP 브래킷: 둥글기의 최대 von Mises 3 % 안, 최대 변위 2e-3 안, 시작 요소 6 mm와 5 mm (S12, 작업 103j) | 상용·공개 코드 | CalculiX 2.21 C3D10 (`benchmarks/calculix/solid3d_bracket/`) | 클라우드에서 실행함, 두 격자 차이 0.4 % |
| 두꺼운 관 (STEP): 안쪽 압력 변위 0.3 % 안, 안쪽 벽 고정·바깥 압력 1 % 안 (작업 111, 단위 시험 `cad_face_test.jl`) | 해석해 | Lamé 해 (평면 변형률) | 해석해 |

## 3D 열전도 (작업 102, 2026-12-17)

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 정상 MMS, 구 (Dirichlet, Robin), 균일 단계 2~4: L2 차수 ≥ 1.9, H1 차수 ≥ 0.9 (H1) | 제작 해 | 작업 102 | 해석해 |
| 비정상 MMS, BDF2, Δt ∝ h: L2 차수 ≥ 1.9 (H2) | 제작 해 | 작업 102 | 해석해 |
| 패치 시험: 선형 해, 구멍 Dirichlet + 면 열유속, 매달린 절점: L2 ≤ 1e-7 (H3) | 해석해 | 작업 102 | 해석해 |
| 구멍 뚫린 판 (구멍 400 K, 위아래 대류): 측정점 4개, 격자 3개에서 오차 감소, 최대 오차 ≤ 0.025 K (H4) | 코드 간 비교 | CalculiX 2.24 C3D10, `benchmarks/calculix/heat3d_plate_hole/` | 1.6 mm, 1.2 mm 격자가 1e-4 K 안에서 같음 |
| H4와 같은 판을 STEP 파일로 읽어 풂: 격자 3개에서 오차 감소, 최대 오차 ≤ 0.025 K (H6, 작업 110) | 코드 간 비교 | H4와 같음 | H4와 같음 |
| 칩 판 목표 기준 세분화: 수렴, 외삽 기준과 차이 ≤ 0.5% × 상승, 칸 수 ≤ 균일 단계 4의 1/4 (H5) | 자체 기준 | 작업 102 | 균일 단계 2~4 Richardson 외삽 308.5915 K |
| defeaturing 함정 벤치마크 (D1~D3): 핀·슬롯·냉각 채널 (함정)과 칩 옆 구멍 (보호)은 남기고 탭·먼 구멍만 지움, 실제 영향 ≤ 상한, 추정/실제 비 0.3~3, 지운 형상의 목표값 변화 < 1%. 통과하여 자동 지우기를 켰다 | 자체 기준 | 작업 102, Weder–Buffa (arXiv:2512.20124) | 같은 옥트리에서 원래·지운 형상을 풀어 실제 영향을 잼 |

## 3D 비압축성 유동 (작업 104, 2026-12-17)

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 압력 풀이기 제조해 φ = cos πx cos πy cos πz, 격자 3개 2차 수렴 (단위 시험) | 해석해 | 작업 104 | 해석해 |
| Kovasznay 유동 Re 40, h = 1/12, 1/20, 1/32: 관측 차수 ≥ 1.7, 가장 가는 격자 오차 ≤ 0.01 m/s (`bench_flow3d.jl`) | 해석해 | Kovasznay (1948) | 해석해 |
| 3D 뚜껑 공동 Re 100 (64³): 중심선 속도 차이 ≤ 2% U. Re 1000 (32³): 칸 크기 0으로 늘인 답과의 차이가 같은 격자의 OpenFOAM보다 10% 이상 작음 (`long_flow3d_cavity.jl`) | 코드 간 비교 | OpenFOAM icoFoam 2412 (64³, 32³), 1912 (48³) (`benchmarks/openfoam/cavity3d.sh`) | 2026-12-17, 2026-12-26 클라우드에서 계산 |
| 구 Re 100: C_D 차이 ≤ 3% (`long_flow3d_sphere.jl`) | 코드 간 비교 + 문헌 | OpenFOAM 2412 snappyHexMesh 같은 영역 (`benchmarks/openfoam/sphere.sh`); Johnson·Patel (1999) C_D = 1.087 (출력만) | 2026-12-17 |
| DFG 3D-1Z (Re 20): c_D ∈ [6.05, 6.25], Δp ∈ [0.165, 0.175] Pa (`long_flow3d_dfg.jl`) | 표준 | Schäfer·Turek (1996) 표 7; Bayraktar·Mierka·Turek (2012) c_D = 6.18533, Δp = 0.17121 | 2026-12-17 (Hron 강의 자료의 표 7 사본) |
| DFG 2D-2 (Re 100, 균일 H/96): c_D,max, c_L,max, St가 기준의 3% 안 (`long_flow3d_unsteady.jl 2d2 96`, 작업 106, 254) | 표준 | Schäfer·Turek (1996): c_D,max 3.22–3.24, c_L,max 0.99–1.01, St 0.295–0.305 | 2026-12-18 (보고서 106) |
| DFG 3D-3Z (사인 유입, Re 0 → 100 → 0): 옥트리 H/96에서 c_D,max가 기준의 3% 안, c_L,min의 차이 0.02 안 (`long_flow3d_octree.jl dfg3z 96`, 작업 106, 107b, 107c, 254) | 표준 | Bayraktar·Mierka·Turek (2012), FeatFlow 3 145 728칸: c_D,max = 3.2978 | 2026-12-18 (보고서 106) |

## 3D 내부 유동 (작업 115, 117, 2026-12-23)

`benchmarks/bench_flow3d_internal.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| STEP 원형 관 (Re 5, 지름에 칸 7, 11, 17개): 압력 강하 3 % 안, 칸을 줄이면 오차 감소, 가장 가는 격자 1 % 안 (I1) | 해석해 | Hagen-Poiseuille, Δp = 32 μ U L/D² | 해석해 |
| 기울어진 STEP 관 (Re 2): 압력 기울기 3 % 안 (I2) | 해석해 | I1과 같음 | 해석해 |
| 갈라진 STEP 관 (Re 100, 두 출구 압력 같음): 압력 강하와 가지 유량 비율 3 % 안, 유량 합 1e-5 안 (I3) | 코드 간 비교 | OpenFOAM 2412 icoFoam (`benchmarks/openfoam/tee.sh`) | 2026-12-22 클라우드에서 계산 (칸 0.5 mm와 0.33 mm) |
| I1과 I3의 벽 힘: 관 마찰력 3 % 안, 갈라진 관의 힘이 포트의 운동량 수지와 5 % 안 | 해석해, 보존 | F = Δp A; F = −Σ (p A + ρ ∫u_n² dA) n | 해석해 |
| 포트 면이 비스듬한 관, 방향 (1, 1, 0)과 (1, 2, 3), 지름에 칸 8, 12.3개: 압력 강하와 마찰력 3 % 안 (I4) | 해석해 | I1과 같음 | 해석해 |
| 맥동 흐름, Womersley 수 4: 유량 크기 3 % 안, 늦음 3° 안, 마찰력 크기 5 % 안 (I5) | 해석해 | Womersley (1955), Bessel 함수 해 | 해석해 |
| 고리 틈에서 안쪽 원통이 돎, 틈에 칸 6개와 10개: 두 원통의 토크 3 % 안 (I6, 작업 119에서 안쪽 한계를 8 %에서 3 %로 되돌림) | 해석해 | T = 4π μ Ω r₁² r₂²/(r₂² − r₁²) L | 해석해 |
| 가는 관과 큰 통, 옥트리, Re 10, 지름에 칸 12개: 압력 강하 3 % 안, 벽 힘 3 % 안, 칸 수 1/4 미만 (I7) | 같은 칸 크기의 균일 격자 (값을 적어 둠) | 압력 강하 0.131920 Pa, 칸 101,024개 (작업 133의 식); 벽 힘 = 압력 강하 × 관 넓이 | 균일 격자, 힘의 평형 |
| 비스듬한 관, 옥트리 (가운데 칸만 절반 크기), Re 5: 압력 강하와 벽 마찰력 3 % 안 (I8) | 해석해 | Δp = 32 μ U L/D² | 해석해 |
| 가는 관과 큰 통, 풀이 결과로 나눈 옥트리, Re 100, 지름에 칸 8개: 압력 강하 1 % 안, 칸 수 1/3 미만 (I9) | 같은 칸 크기의 균일 격자 (값을 적어 둠) | 압력 강하 1.529541 Pa, 칸 30,768개 (작업 133의 식) | 균일 격자 |
| 가는 관과 큰 통, 풀이 결과로 나눈 옥트리, Re 100과 300, 지름에 칸 16개: 압력 강하 3 % 안, 축 속도 0.05 U 안, 벽 힘이 포트의 운동량 수지와 5 % 안 (`long_flow3d_pipe_tank.jl`, 작업 122. 작업 133부터 칸 12개도 만족) | 코드 간 비교 | OpenFOAM 2412 icoFoam, 축대칭 (`benchmarks/openfoam/pipe_tank.sh`) | 2026-12-23 클라우드에서 계산 (칸 0.25, 0.125, 0.0833 mm). 외삽한 압력 강하 1.5605, 4.7916 Pa |

## 3D 내부 유동의 난류 (작업 137, 2026-12-24)

`benchmarks/long_flow3d_turbulence.jl` (오래 걸려서 `run.jl`에 넣지 않는다).

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 곧은 관 Re 2만·10만·100만 (지름에 칸 16개): 압력 기울기와 벽 마찰 6 % 안, Re 10만 칸 24개는 4 % 안 | 경험식 | Prandtl의 매끈한 관 마찰 식 1/√f = 2 log₁₀(Re √f) − 0.8 | 식 |
| 비스듬한 관 Re 10만 (칸 16개): 같은 값 8 % 안 | 경험식 | 같음 | 식 |
| 관-통-관 Re 10만 (칸 16개): 전체 압력 강하 10 % 안 | 코드 간 비교 | Ubuntu OpenFOAM 1912 simpleFoam realizableKE, 5° 쐐기 (`benchmarks/openfoam/turbulent_pipe_tank.py`) | 2026-12-23 클라우드에서 계산. 관 지름에 80칸 0.2531, 120칸 0.2516 ρU². 설치본은 층류 관으로 확인 (1.004배) |

## 날개 둘레의 난류와 도는 영역 (작업 195i, 2026-12-25)

`benchmarks/long_openfoam_aerodynamic.jl` (오래 걸려서 `run.jl`에 넣지 않는다).

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 받음각 8°인 날개, Re 9천만 (시위에 칸 64개, 칸 32개의 답에서 시작): 양력 (둘러싼 상자의 운동량) 5 % 안, 벽 압력 계수의 제곱 평균 차이 0.1 안 | 코드 간 비교 | OpenFOAM 튜토리얼 `simpleFoam/airFoil2D`, Ubuntu OpenFOAM 1912 realizableKE (`benchmarks/openfoam/aerodynamic_tutorials.sh`) | 2026-12-24 클라우드에서 계산. 10,720, 42,880, 171,520, 686,080칸의 양력 0.945, 0.950, 0.943, 0.942 |
| 방해판이 있는 통에서 도는 날개, 도는 영역 (칸 1 mm): 토크 10 % 안, 평균 회전 속도 날개 끝 속도의 5 % 안 | 코드 간 비교 | OpenFOAM 튜토리얼 `simpleFoam/mixerVessel2D` (두께를 준 날개), 같은 설치본의 kEpsilon | 2026-12-24 클라우드에서 계산. 7,020, 28,080, 112,320칸의 토크 0.0052, 0.0051, 0.00565 N·m |

## 3D 내부 유동의 열전달 (작업 125, 2026-12-23)

`benchmarks/bench_flow3d_heat.jl`. 원형 관, 길이 4 D, 층류, 지름에 칸 16개.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 벽 온도 또는 대류를 준 관: 출구 평균 온도 오차 Pe 20에서 0.5 %, Pe 200에서 2 % 안, 칸 8개에서 16개로 늘리면 오차가 2.5배 넘게 줄고, 격자 3개 (8, 16, 24개)의 관측 차수가 1.5를 넘고, 열의 균형 1e-5 안 (H1) | 코드 간 비교 | 벤치마크 파일 안의 2차원 축대칭 풀이 (`pipe_reference`) | 칸을 바꿔 1e-3 안에서 같음 |
| 발달한 누셀 수 3 % 안 (H2) | 해석해 | 벽 온도가 고르면 3.657, 열유속이 고르면 4.364 | 해석해 |
| H1을 옥트리로 (H3), 비스듬한 관 (1, 1, 0)과 (1, 2, 3)으로 (H4): H1과 같은 한계 | 코드 간 비교 | H1과 같음 | H1과 같음 |

## 3D 유체와 고체를 이은 열전달 (작업 126, 2026-12-23)

`benchmarks/bench_conjugate_heat3d.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 두꺼운 벽을 가진 관 (바깥지름 1.6 D, 길이 4 D, 고체와 유체의 열전도율 비 0.3, 3, 300), 지름에 칸 16개: 출구 온도 오차 Pe 20에서 0.5 %, Pe 200에서 2 % 안, 격자 3개의 관측 차수 1.5 이상, 안쪽 벽의 평균 온도 1 % 안, 고체의 열 균형 1e-6 안 | 코드 간 비교 | 벤치마크 파일 안의 2차원 축대칭 풀이 (`thick_pipe_reference`) | 칸을 바꿔 2e-3 안에서 같음 |

## 1D 회로와 3D 부품 (작업 128, 2026-12-23)

`benchmarks/bench_circuit_part3d.jl`. 3D 부품은 지름 2 mm, 길이 40 mm인 관이다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 펌프, 1D 관, 같은 치수의 3D 관 (Re 93): 유량 오차 3 % 안, 출구 온도 상승 오차 2 % 안, 격자 3개 (지름에 칸 7, 11, 17개)에서 오차가 줄고 관측 차수 1 초과 (K1) | 해석해 | ṁ = Δp ρ π D⁴/(128 μ (L₁ + L₂)), ΔT = Q/(ṁ c_p) | 해석해 |
| 처음 짐작 두 가지 (0.02 m/s와 285 K, 0.12 m/s와 320 K): 유량과 온도 상승이 0.2 % 안에서 같음 (K2) | 자기 일관성 | 같은 케이스 | - |
| 닫힌 회로 (펌프, 3D 관, 열교환 관): 부품이 준 열과 열교환기가 버린 열의 차이 0.1 % 안, 팽창 탱크로 드나드는 물 1e-5 안 (K3) | 보존 법칙 | 에너지와 질량의 균형 | - |

## 시간에 따라 변하는 1D 회로와 3D 부품 (작업 135, 2026-12-23)

`benchmarks/bench_circuit_transient3d.jl`. T1의 관은 바깥지름 1.6 D, 길이 4 D이다. T2~T4는 지름 2 mm, 길이 40 mm인 3D 관을 닫힌 회로에 잇는다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 온도가 고른 두꺼운 관의 바깥 면이 갑자기 뜨거워짐 (열전도율 비와 Pe: 3과 20, 3과 200, 300과 200), 지름에 칸 16개: 출구 온도 오차 1 % 안, 안쪽 벽 2 % 안 (모든 시각, 온도 차이에 대한 비), 격자 3개의 관측 차수 1 초과, 시간 간격 3개의 관측 차수 1.7 초과 (T1) | 코드 간 비교 | `benchmarks/thick_pipe_reference.jl`의 2차원 축대칭 풀이 (`thick_pipe_history`) | 칸과 시간 간격을 바꿔 1e-3 안에서 같음 |
| 열을 버리지 않는 닫힌 회로가 데워지는 빠르기: Q / (ρ c V)와 1 % 안, 저장된 열과 드나든 열의 차이 0.1 % 안 (T2) | 해석해 | 에너지의 균형 | 해석해 |
| 펌프와 열이 사인파로 변함: 시간 간격 4개에서 구한 관측 차수 1.5 초과 (T3) | 자기 일관성 | 같은 케이스 | - |
| 열을 바꾸고 오래 기다린 답: 바꾼 값으로 푼 정상 상태와 0.2 % 안 (T4) | 자기 일관성 | 작업 128의 풀이 | - |

## 3D 자유 수면 (작업 108, 2026-12-22)

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 닫힌 수조의 작은 정상파, 물 깊이 0.5·0.33 m, 칸 1/16, 1/32, 1/64: 가장 가는 격자 주기 오차 ≤ 1%, 세 주기 뒤 진폭 5% 안 (`bench_flow3d_free_surface.jl`) | 해석해 | 두 유체 선형 파동 (Lamb, Hydrodynamics) | 해석해 |
| 물기둥 붕괴 (a = 0.146 m, 칸 a/16, a/32), t ≤ 0.25 s: 앞끝 ≤ 수조 길이의 3%, 남은 높이 ≤ 처음 높이의 3% (`long_flow3d_free_surface.jl column`) | 코드 간 비교 | OpenFOAM 2412 interFoam, 같은 격자 (`benchmarks/openfoam/dambreak3d.sh`) | 2026-12-22 클라우드에서 계산 |
| 상자 장애물 3D 댐 붕괴 (MARIN 수조, 칸 3.22/128 m), t ≤ 1.2 s: 수위 제곱 평균 오차 ≤ 처음 깊이의 5%, P1 충격량 10% 안 (`long_flow3d_free_surface.jl obstacle`) | 코드 간 비교 | OpenFOAM 2412 interFoam, 같은 격자, 두 코드 모두 미끄럼 벽 (이유: 보고서 108). 형상은 Kleefsman 외 (2005) | 2026-12-22. 실험 원자료 파일은 링크가 끊겨 비교하지 못했다 |
| 앞이 둥근 넓은 마루 위어 (H = 0.2 m, 칸 H/8, H/16): 유량 계수 C = 1과 5% 안, 마루 끝 깊이/임계 깊이 0.715와 5% 안, 물 부피 수지 1e-6 (`long_flow3d_free_surface.jl weir`, 작업 108b) | 이론 + 문헌 | 임계 흐름 이론 q = √g (2H/3)^1.5 (마찰 없음); 끝 깊이 비 0.715는 Rouse의 실험값 | 2026-12-22 ([NPTEL 강의 자료](https://archive.nptel.ac.in/content/storage2/courses/105106114/pdfs/Unit10/10_2.pdf)에서 확인. 같은 자료에 2차원 흐름은 0.705라고 적혀 있다) |
| 뜬 공의 상하 자유 감쇠 (지름 0.3 m, 7.056 kg, 물 깊이 0.9 m, 처음 높이 0.03 m, 칸 D/16, D/24): 주기 5% 안, 첫 골과 첫 마루가 처음 높이의 5% 안, 물 부피 변화 1e-6 (`long_flow3d_free_surface.jl heave`, 작업 108c) | 이론 (경계 요소 코드) | 선형 퍼텐셜 이론의 Cummins 식, 계수는 Capytaine (`benchmarks/capytaine/heave_decay_reference.py`). 주기는 Kramer 외 2021 표 A2의 LPF0 (ω 8.30 rad/s)와도 비교 | 2026-12-22 ([Kramer 외 2021](https://www.mdpi.com/1996-1073/14/2/269)에서 조건과 계수 확인) |
| 떨리는 물방울 (반지름 2 mm, 칸 R/8, R/12)과 중력 없는 잔물결 (길이 20 mm, 칸 L/16, L/32): 주기 5% 안, 물 부피 변화 1e-6 (`long_flow3d_free_surface.jl capillary`, 작업 108d) | 이론 | 물방울은 Lamb의 2차 진동, 잔물결은 ω² = σk³ tanh(kd)/ρ | 2026-12-22 |
| 규칙파 수조 (깊이 0.5 m, 높이 0.04 m, 주기 1.2 s와 2.0 s): 파도 높이와 파장 5% 안, 반사율 10% 안, 물 부피 수지 1e-6 (`long_flow3d_free_surface.jl waves`, 작업 108e) | 이론 | Stokes 2차 파, 분산식 ω² = g k tanh(kd) | 2026-12-22 |

## 3D 선형 좌굴 (작업 105, 2026-12-17)

`benchmarks/bench_solid3d_buckling.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 고정-자유 정사각 기둥 λ₁ = 2, 격자 3개, 최종 ≤ 2e-3 (B1) | 해석해 | Euler 좌굴 하중 | 해석해 |
| 직사각 기둥 약축 λ₁ = 2, 강축 λ₂ = 5.556, 허용 5e-3 (B2) | 해석해 | Euler 좌굴 하중 | 해석해 |
| 같은 기둥 CalculiX *BUCKLE λ₁ = 2.005445, 허용 5e-3 (B3) | 공개 코드 | CalculiX 2.24 C3D20 | 클라우드에서 실행함 |
| 인장 기둥: 양의 λ 없음 (B4) | 해석해 | — | 해석해 |
| 좌굴 경고 함정: 0.05 P_cr 경고 없음, 0.3·0.9 P_cr 경고, 1.5 P_cr 좌굴함 (B5) | 자체 기준 | EN 1993-1-1 5.2.1 (α_cr ≥ 10) | 해석해 |
| 요소 경계와 어긋난 둥근 기둥 λ₁ = λ₂ = 2, 격자 3개, 최종 ≤ 2e-3 (B6, 작업 103k) | 해석해 | Euler 좌굴 하중 | 해석해 |
| STEP 브래킷: 하중의 1000배 안에 좌굴 모드가 없음 (B7, 작업 103k) | 자체 기준 | 부품 밖의 빈 자리만 좌굴하는 가짜 모드 확인 | 고치기 전에는 404~536에서 가짜 모드가 나왔다 |

## 3D 고유 진동 (작업 103c, 2026-12-23)

`benchmarks/bench_solid3d_modal.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 여섯 면의 법선만 잡은 상자의 진동수 10개, 격자 3개, 최종 ≤ 2e-4, 관측 차수 ≥ 3 (V1) | 해석해 | 전단파와 압축파의 파수 | 해석해 |
| 누르는 하중을 받는 고정-자유 기둥, P/P_cr = 0.25, 0.5, 0.9, (ω/ω₀)² 허용 2e-3 (V2) | 해석해 | 보 이론의 특성 방정식 (수치 해) | P = 0에서 3.51602, P = P_cr/2에서 0.51964 |
| 구멍 뚫린 STEP 판: 고정, 자유, 100 MPa 당김과 누름, 진동수 6개, 허용 2e-3 (V3) | 공개 코드 | CalculiX C3D10 (`benchmarks/calculix/solid3d_modal/`) | 클라우드에서 실행함 |

## 3D 접촉 (작업 103d, 2026-12-23)

`benchmarks/bench_solid3d_contact.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 억지 끼운 고리의 압력, 격자 3개, 최종 ≤ 2e-3, 관측 차수 ≥ 0.8. STEP 조립품 ≤ 3e-3 (V1) | 해석해 | 라메 식 (두꺼운 관) | 해석해 |
| 공과 판: 최대 압력과 접촉 반지름 3 %, 압력 분포의 L2 오차 ≤ 0.13 (V2) | 해석해 | 헤르츠 식 | 해석해 (a/R = 0.06의 근사) |
| 잘라 붙인 외팔보의 끝 처짐, 격자 3개, 모두 ≤ 1e-3 (V3) | 자체 기준 | 자르지 않은 보의 같은 요소 해 | 같은 코드의 해 |
| 틈이 닫히는 막대의 압력 ≤ 1e-6 (V4) | 해석해 | 직렬 스프링 | 해석해 |
| 누른 블록을 끄는 마찰력 = μN, 허용 1e-3. 미끄러지기 시작하는 힘은 0.99~1.01 μN (V5, 작업 103f) | 해석해 | 쿨롱 마찰 | 해석해 |
| 마찰로 버티는 막대의 끝 변위, 격자 3개, 모두 ≤ 5e-3 (V6, 작업 103f) | 해석해 | 1차원 이론 τℓ²/(2EH) | 해석해 (H/ℓ = 0.05의 근사) |
| 눌러서 옆으로 미는 공: 접선 응력의 L2 오차 ≤ 0.3, 붙어 있는 반지름 5 % (V7, 작업 103f) | 해석해 | 카타네오-민들린 식 | 해석해 (a/R = 0.07의 근사) |

## 3D 흔들리는 하중의 응답 (작업 103e, 2026-12-23)

`benchmarks/bench_solid3d_harmonic.jl`. 감쇠비는 모두 0.02다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 막대의 끝 변위: 끝을 당김, 바닥을 흔듦, 첫 공진의 0.5~3배, 격자 3개, 최종 ≤ 1e-3 (정적 변위로 나눔), 관측 차수 ≥ 3 (V1) | 해석해 | 고정-자유 막대의 모드 급수 | 해석해 |
| 같은 막대의 최대 응력, 허용 5e-3 (V2) | 해석해 | 같은 급수 | 해석해 |
| 구멍 뚫린 STEP 판의 끝 변위, 진동수 4개: 크기 5e-3, 복소 변위 5e-3 (공진에서 2e-2) (V3) | 공개 코드 | CalculiX C3D10 (`benchmarks/calculix/solid3d_harmonic/`) | 클라우드에서 실행함 |

## 3D 조립품의 진동 (작업 103g, 2026-12-23)

`benchmarks/bench_solid3d_assembly.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 잘라 붙인 외팔보의 진동수 6개, 격자 3개, 모두 ≤ 1e-3 (V1) | 자체 기준 | 자르지 않은 보의 같은 요소 해 | 같은 코드의 해 |
| 강철과 알루미늄을 이은 막대의 진동수 3개, 격자 3개, 최종 ≤ 1e-4, 관측 차수 ≥ 3 (V2) | 해석해 | 두 막대의 특성 방정식 | 해석해 (이분법) |
| 이은 막대의 흔들리는 응답, 허용 2e-3 (V3) | 해석해 | 고정-자유 막대의 모드 급수 | 해석해 |
| 눌러 이은 막대의 진동수, 벌칙 강성을 넣은 식과 ≤ 1e-4 (V4) | 해석해 | 스프링으로 이은 두 막대의 특성 방정식 | 해석해 (이분법) |

## 3D 볼트 조임 (작업 103h, 2026-12-23)

`benchmarks/bench_solid3d_bolt.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 볼트와 관이 하중을 나눌 때의 축력과 조인 길이, 격자 3개, 모두 ≤ 1e-3 (V1) | 해석해 | 차례로 이은 스프링의 식 | 해석해 |
| 조인 판을 밀었다 되돌릴 때의 마찰력, 격자 2개, μF의 0.01 안 (V2) | 해석해 | 마찰과 스프링 하나의 식 | 해석해 |
| 볼트로 조인 판 두 장, 격자 3개, 최종: 조인 길이 1e-2, 축력 1e-3, 벌어진 틈 1e-3 × 조인 길이 (V3) | 공개 코드 | CalculiX C3D20 (`benchmarks/calculix/solid3d_bolt/`) | 클라우드에서 실행함 |

## 3D 하중을 받은 상태의 응답 (작업 103i, 2026-12-23)

`benchmarks/bench_solid3d_loaded_harmonic.jl`. 감쇠비는 모두 0.02다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 1.05배로 늘인 막대의 끝 변위, 첫 공진의 0.5~3배, 격자 3개, 최종 ≤ 1e-3 (정적 변위로 나눔), 관측 차수 ≥ 3. 최대 응력 5e-3 (V1) | 해석해 | St. Venant–Kirchhoff 막대의 접선 강성 E(3F² − 1)/2와 모드 급수 | 해석해 |
| 100 MPa로 누른 STEP 판의 끝 변위, 진동수 4개: 크기 5e-3, 복소 변위 5e-3 (공진에서 2e-2) (V2) | 공개 코드 | CalculiX C3D10 (`benchmarks/calculix/solid3d_harmonic/`) | 클라우드에서 실행함 |
| 눌러 맞댄 막대의 첫 공진: 크기와 진동수 5e-3. 이음을 넘는 비율: 한계의 0.9배에서 0, 1.1배에서 1 (V3) | 해석해 | 한 덩어리 막대의 모드 급수 | 해석해 |

## 구조 해석 툴의 기본 예제 (작업 196, 2026-12-24)

`benchmarks/bench_solid3d_tutorials.jl` (37개, 약 9분), `benchmarks/long_structural_tutorials.jl` (11개, `run.jl`은 돌리지 않음). 예제마다의 내용과 차이는 `docs/structural-tutorials.md`에 있다. 허용 차이는 `benchmarks/structural_tutorials.jl`의 `TOLERANCES`다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| FreeCAD FEM 예제 31개 케이스, 허용 1e-3 ~ 5e-2 | 공개 코드 | CalculiX C3D10 (`benchmarks/calculix/structural_tutorials/`) | 클라우드에서 실행함 (2.21) |
| 막대: 크레인 트러스 (허용 1e-5), 굳게 이은 크레인 (0.012), 가는 외팔보 (3e-3) (`thin3d_static`) | 공개 코드 | CalculiX T3D2, B32R (`frame_model.py`), 외팔보는 C3D20 | 클라우드에서 실행함 (2.21) |
| 껍질: 콘크리트 벽 (허용 3e-3), 금 간 콘크리트 보 (0.055), 주름진 막 (0.03), 엇갈린 두 관의 접촉 (0.01) (`thin3d_static`) | 공개 코드 | CalculiX S8R과 S8 (`shell_model.py`) | 클라우드에서 실행함 (2.21) |
| 원기둥 위로 감기는 외팔보 (크게 움직이는 접촉), 허용 5e-3 (`beam_over_cylinder`, `long_structural_tutorials.jl`) | 공개 코드 | CalculiX C3D20R과 C3D10, NLGEOM, 표면 대 표면 접촉 | 클라우드에서 실행함 |
| FreeCAD `constraint_section_print`: 비스듬한 단면의 힘, 모멘트, 넓이, 허용 1.8e-2 (차이의 대부분은 CalculiX의 오차. 평형으로 구한 값과는 0.1 % 안) | 공개 코드 | CalculiX C3D10, `*SECTION PRINT` | 클라우드에서 실행함 |
| NAFEMS LE11: 온도가 r + z로 바뀌는 껍데기의 점 A 응력, 허용 1e-2 | 공개 코드 | CalculiX C3D10 (NAFEMS 목표와 0.3 % 차이) | 클라우드에서 실행함 |
| CalculiX 설명서 5.2, 허용 6e-3 | 공개 코드 | 같음 | 클라우드에서 실행함 |
| CalculiX 설명서 5.3: 도는 축의 진동수 9개, 허용 4e-3 (도는 빠르기보다 작은 값은 도는 빠르기에 견줌) | 공개 코드 | CalculiX C3D10, 스레드 1개 | 클라우드에서 실행함 |
| 열전도: NAFEMS T2, T3, T4, 상자, 허용 1e-5, 2e-3, 1e-3, 1e-8 (온도 범위에 견줌, `benchmarks/bench_heat3d_tutorials.jl`) | 공개 코드 | CalculiX DC3D8 (`run_heat_references.py`) | 클라우드에서 실행함 |
| 면끼리 주고받는 복사열: 두 판 (허용 1e-5, 열은 이론과 1e-5), 가열로 정상 2e-3, 비정상 2.5e-3 (온도 범위에 견줌, `benchmarks/bench_heat3d_tutorials.jl`) | 해석해와 공개 코드 | 끝이 없는 두 회색 판의 식, CalculiX DC3D8 (`run_cavity_references.py`) | 클라우드에서 실행함 |
| 안팎의 온도가 다른 두꺼운 관: 온도 0.2 K, 원둘레 응력 0.5 % (가장 큰 응력에 견줌), 요소 20, 10, 5 mm에서 오차가 줄어듦 (`benchmarks/bench_solid3d_thermal_stress.jl`) | 해석해 | 두꺼운 관의 열탄성 식 (평면 변형) | 해석해 |
| 안쪽 절반이 항복한 두꺼운 공: 변위 0.5 %, 응력의 평균 오차 2 % (항복 응력에 견줌), 요소 40, 30, 20 mm에서 응력의 오차가 줄어듦 (`benchmarks/bench_solid3d_plastic.jl`) | 해석해 | Hill (1950), 굳지 않는 재료 | 해석해 |
| NAFEMS LE1, LE10, FV32, FV52, 허용 2e-2, 2e-2, 5e-4, 1e-2 | 공개 코드 | 같음. NAFEMS의 목표값은 문서에만 적음 | 클라우드에서 실행함 |

## 충돌 해석 (작업 130 ~ 132, 134, 2026-12-23)

`benchmarks/bench_crash3d.jl`. 따로 설치한 OpenCourant가 있을 때만 푼다 (`docs/crash.md`).

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| STEP 구리 막대 (지름 6.4, 길이 32.4 mm, 227 m/s), 80 µs에 짧아진 길이 13.1 mm ± 3 %, 에너지 변화 1 % 안, 벽 충격량과 운동량 변화 1 % 안 (C2, Gmsh도 필요) | 다른 프로그램의 공개 값 | Abaqus Benchmarks 1.3.10 "Impact of a copper rod" (13.10 ~ 13.18 mm, 절점 10개 사면체 12.71 mm) | 작업 131 |
| 각관 60 × 60 × 150 mm, 요소 5 mm: 찌그러짐 55.61 mm ± 3 %, 에너지 변화 1 % 안, 벽 충격량과 운동량 변화 1 % 안 (C1) | 회귀, 보존 법칙 | 작업 130의 계산 | 클라우드에서 실행함 |
| 구리 막대 두 개의 정면 충돌 (454 m/s와 0): 각 막대의 짧아진 길이 13.1 mm ± 7 %, 두 막대의 차이 3 % 안, 흡수 에너지 차이 2 % 안, 평균 속도 227 m/s ± 0.1 % (C3, Gmsh도 필요, 약 6분) | 대칭 (C2와 같은 문제), 보존 법칙 | C2의 기준값 | 작업 132 |
| 점 용접한 겹친 두 판: 용접점 힘의 시간 적분과 위 판의 운동량 변화 2 % 안, 2 kN으로 정한 용접점은 2 kN ± 3 %에서 떨어짐 (C4, Gmsh도 필요, 몇 초) | 보존 법칙, 정의 | (M + m)(v₀ − v) | 작업 134 |
| 각관 US-1의 평균 힘 60.6 kN: 계산 64.3 kN (손으로 실행, 약 15분) | 실험 | Jung 1997 (Materials 15, 2107에서 읽음) | 논문의 표 |

## STEP CAD 가져오기 (작업 109, 2026-12-22)

`benchmarks/bench_step_import.jl`.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 구멍 뚫린 판 안쪽 거리: 차이 ≤ 허용 오차 (C1) | 해석해 | 상자 − 원기둥의 정확한 거리 | 해석해 |
| 같은 판의 부피: 허용 오차를 4배 줄이면 오차가 2.5배 넘게 줄어듦 (C2) | 해석해 | abc − πR²c | 해석해 |
| STEP 파일 10개: 부피 차이 ≤ 5e-3, 거리 차이 ≤ 허용 오차 3배, 안·밖 틀림 없음 (C3) | 공개 코드 | OpenCASCADE 7.9.3 (`benchmarks/opencascade/step_reference.py`) | 2026-12-22 클라우드에서 계산 |
| STEP 판의 잘린 칸 부피, 허용 5e-3 (C4) | 해석해 | abc − πR²c | 해석해 |
| 거울 배치 모형과 면만 있는 모형: 부피와 넓이 차이 ≤ 1e-3 (C5, 작업 118) | 공개 코드 | OpenCASCADE 7.9.3 (같은 스크립트) | 2026-12-23 클라우드에서 계산 |

## 7단계 — 3D

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| DFG 3D 원통 유동 (Re 20, Re 100) | 표준 | Featflow | 목록 확인함 |
| ONERA M6 날개 (압축성, 선택) | 실험 | NPARC Archive | 목록 확인함 |

## 출처 주소

- NAFEMS 벤치마크: https://www.nafems.org/publications/resource_center/p18/
- NAFEMS 상용 코드 검증 매뉴얼 목록: https://www.nafems.org/publications/code-verification/
- Test Set for IVP Solvers: https://archimede.uniba.it/~testset/testsetivpsolvers/
- Featflow CFD Benchmarking: https://wwwold.mathematik.tu-dortmund.de/~featflow/en/benchmarks/cfdbenchmarking.html
- NPARC V&V Archive: https://www.grc.nasa.gov/www/wind/valid/archive.html
- SU2 V&V (구성 참고): https://su2code.github.io/vandv/home/
- ERCOFTAC KBwiki: https://www.kbwiki.ercoftac.org/
- EPANET 예제 네트워크: https://github.com/OpenWaterAnalytics/EPANET (`example-networks/`)
- Modelica 표준 라이브러리: https://github.com/modelica/ModelicaStandardLibrary
- MMS 보고서: https://www.osti.gov/biblio/759450/

## 미확인

- NASA Turbulence Modeling Resource: 2026-11-11에 인증서 오류로 열지 못했다. 난류 모델 단계에서 다시 확인한다.
- Ansys 검증 매뉴얼: 로그인이 필요하다.
