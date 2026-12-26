# 인수인계 (2026-12-19)

이 문서는 다음 작업자 (사람 또는 에이전트)가 바로 이어서 일할 수 있게 지금 상태, 결정, 규칙, 다음 할 일을 모은다.
사용자 요청 (2026-12-19): "이제 까지 한 거 handoff 해서 올려줄래? github에?"

자세한 기록은 아래 문서에 있다.

- 전체 단계와 결정: [`ROADMAP.md`](../ROADMAP.md)
- 계획표 (끝난 일과 남은 일 한 장): [`plan.md`](plan.md)
- 진행 기록: [`progress.md`](progress.md)
- 1D 작업 폴더 규칙과 진행: [`lanes/README.md`](lanes/README.md), `lanes/lib_*.md`
- 다른 툴과의 정확도 비교 현황, 불합격 시험, 빠진 비교를 채우는 순서: [`accuracy.md`](accuracy.md). 비교를 끝낸 작업은 그 문서의 줄을 고친다.
- 구현 규칙: [`AGENTS.md`](../AGENTS.md)
- 작업별 문서: `docs/tasks|problems|reports/NNN-*.md`

## 1. 프로젝트

- **Nuri** (임시 이름): 순수 Julia로 만드는 CAD/CAE/CFD 모노레포다. 저장소는 **공개**다.
- 패키지 (`packages/`):
  - 1D: NuriCore, NuriODE, NuriSystem, NuriNetwork (Simscape 블록), NuriHeat.
  - 3D: NuriGeometry (SDF 형상), NuriGrid3D (옥트리, 잘린 칸), NuriHeat3D, NuriSolid3D, NuriThin3D (막대와 껍질), NuriFlow3D, NuriCoupling3D (유동 + 고체 + 1D 회로), NuriMultibody, NuriCrash (바깥 솔버 연결).
- 1D 목표: Simscape 1D 블록 전체를 Simulink보다 빠르고 정확하게 구현한다. 지금은 **기능 먼저** 단계다. 속도는 블록을 모두 만든 뒤 개선 목록에서 한다.
- 3D 목표 (2026-12-17 사용자 의도): 해석 지식이 없는 사람도 쓰는 툴. 설정마다 "자동" 체크가 있고, 켜면 툴이 값과 이유를 보여 준다. 격자는 사용자에게 숨긴다 (옥트리 배경 격자 + 몰입·잘린 경계).
- 블록 재고표: `docs/simscape-inventory.csv` (블록마다 `benchmark` 열을 채운다).

## 2. 지금 상태 (2026-12-19, main `0d00bc0`)

### 1D 블록 (재고표 `benchmark` 열 기준)

| 라이브러리 | 완료 / 전체 | 작업 폴더 | 남은 일 |
|---|---|---|---|
| Simscape Foundation | 294 / 294 | (끝남) | 없음 |
| Simscape Driveline | 154 / 196 | `lib_driveline` (작업 200–299, 137 / 164) | Torque Converter, Air Spring 표, Transmission, Belt Pulley, Bearing, 엔진 부품 (Air Intake, Exhaust, Ignition, SI cylinder, Piston, Piston Engine, Spark Ignition Engine), 9단 변속기 (Dog Clutch), 잡음 원천, CLI 등록 |
| Simscape Electrical | 177 / 286 | `lib_electrical` (300–399, 176 / 285) | 변환기, 전기 기계 일부, 나머지 반도체. Simscape 비교 대기 다수 |
| Simscape Battery | 13 / 16 | `lib_electrical` | 남은 3개 |
| Fluids 밸브·오리피스 (모든 분야) | 132 / 132 | `lib_fluid_valves` (400–499) | Simscape 비교 대기 400 (V1, V2), 402 (D1, D2) |
| Fluids 나머지 | 17 / 172 | `lib_fluid_systems` (500–599, 16 / 172) | 접합부, 관 (501j~), 작동기, 펌프·모터, 탱크·축압기, 터보 기계, 열교환기, 저압 블록 |
| **합계** | **787 / 1,096 (71.8%)** | | 남은 309개 |

- 유체 묶음 7 (등온 액체, 유압)과 묶음 8 (기체, 열유체, 습공기, 2상 유체 76개)은 끝났다. 마지막 Foundation 작업은 060b Multibody Interface다.
- 유압 공통 기본 유체는 Simscape 기본값 (Skydrol LD-4, 961.9 kg/m³)으로 바꿨다 (PR #41, 2026-12-18 사용자 결정).

### 3D (모두 main에 병합)

| 작업 | 내용 | 패키지 | 결과 |
|---|---|---|---|
| 101 | 공통 기반: 자동 설정 기록 (`"auto"`와 이유), SDF 형상·CSG·STL, 옥트리, 잘린 칸, 특징 찾기 | NuriCore, NuriGeometry, NuriGrid3D | |
| 060, 060b | 3D 기구 동역학 (Featherstone 상대 좌표, 닫힌 고리) 첫 묶음과 1D 연결 | NuriMultibody | Simscape MB4 2.0e-8, MB5 5.7e-7 (열마다 상대 1e-6 한계) |
| 102 | 3D 열전도 (잘린 칸 Q1, Nitsche), 영향 기준 defeaturing | NuriHeat3D | 함정 벤치마크 통과, 자동 지우기 켬 |
| 102b | 열전도: 적분, 조립, 자동 격자를 빠르고 정확하게 (2026-12-23) | NuriGrid3D, NuriHeat3D | 구멍 난 판, 자동 설정: 3.4 → 1.9 s, CalculiX와의 차이 0.074 → 0.018 K |
| 103 | 구조 선형·큰 변형, 큰 변형 자동 판단 (문턱 1%) | NuriSolid3D | CalculiX 대조 |
| 103b | 구조 영향 기준 defeaturing (쌍대 해) | NuriSolid3D | 함정 벤치마크 통과, 자동 지우기 켬 |
| 103c | 구조: 고유 진동 해석 (2026-12-23) | NuriSolid3D | 상자의 정확한 해와 7e-5, 누르는 기둥의 보 이론과 4e-4, 구멍 뚫린 판은 CalculiX와 0.08 % 안 |
| 103d | 구조: 여러 부품의 접촉과 붙임, STEP 조립품 (2026-12-23) | NuriSolid3D, NuriGeometry | 억지 끼움 압력은 라메 식과 0.1 % 안, 공과 판의 최대 압력은 헤르츠 식과 0.5 % 안 |
| 105 | 선형 좌굴 하중 계수, 자동 좌굴 검사 (λ < 10 경고) | NuriSolid3D | |
| 104 | 비압축성 유동 (균일 MAC 격자 + BDIM) | NuriFlow3D | 공동 OpenFOAM과 0.5%, 구 Re 100 C_D +2.6%, DFG 3D-1Z c_D −2.0% |
| 106 | 비정상 힘 기록, 움직이는 몸 (자동 CFL 0.125) | NuriFlow3D | |
| 107 | 옥트리 위 유동 1차 | NuriFlow3D | 구 D/16 C_D +1.6%. DFG 3D-3Z c_D,max: H/64 +9.3% → H/128 +6.1% (PR #46), 107b에서 +2.0% |
| 107b | 옥트리 유동 정확도: 유입 면 평균, QUICK 대류 (2026-12-23) | NuriFlow3D | DFG 3D-3Z c_D,max: H/64 +2.6%, H/128 +2.0% (판정 3% 통과). 구 D/16 +2.3%, DFG 3D-1Z c_D 6.053 |
| 107c | 옥트리 유동: 시간 간격과 무관한 정상 해, 원기둥 양력 (2026-12-23) | NuriFlow3D | DFG 3D-3Z H/128: c_D,max −1.6%, c_L,min −0.073 → −0.0045 (기준 −0.011). 구 D/16 +1.4%. DFG 3D-1Z H/64 c_D 6.008은 구간 (6.05–6.25) 밖 |
| 107e | 옥트리 유동: 몸 둘레 칸 수를 예상 계산 시간에 맞춰 자동으로 고르기, 칸이 모자라면 경고 (2026-12-23) | NuriFlow3D | 예상 시간이 실제의 0.93~1.31배 (계산 5개). 자동 설정 구 Re 100 C_D +0.4% |
| 108 | 자유 수면: 닫힌 수조 안 물과 공기 (VOF), 케이스 표 `[free_surface]` (2026-12-22) | NuriFlow3D | 정상파 주기 0.6% 안, 댐 붕괴 OpenFOAM 비교 통과 (보고서 108) |
| 108b | 자유 수면의 유입·유출: `liquid_inflow`, `open` 경계 (2026-12-22) | NuriFlow3D | 넓은 마루 위어 유량 −2.8%, 끝 깊이 −2.6% (이론·Rouse) |
| 108c | 물에 떠 있는 강체: 케이스 표 `[floating]` (2026-12-22) | NuriFlow3D | 뜬 공의 감쇠 주기 +0.6%, 첫 골 차이 1.4% (선형 이론) |
| 108d | 자유 수면의 표면 장력: 작으면 저절로 켬, 물 도형의 처음 속도 (2026-12-22) | NuriFlow3D | 떨리는 물방울 주기 0.7% 안, 잔물결 주기 0.7% 안 (이론) |
| 108e | 파도 만들기와 흡수 경계: 케이스 경계 `wave`, `absorb` (2026-12-22) | NuriFlow3D | 파도 높이 1.1% 안, 파장 1.3% 안, 반사율 2.2% 안 (이론) |
| 109 | STEP CAD 가져오기: 케이스 파일 `[geometry]`의 `step` (2026-12-22) | NuriGeometry | OpenCASCADE와 파일 72개 비교, 71개 통과 (1개는 OpenCASCADE 값이 틀렸다고 판단) |
| 110 | STL·STEP 형상의 모서리를 정확히 자르기 (2026-12-22) | NuriGeometry, NuriHeat3D | STEP 판 열전도: CalculiX와 최대 0.0067 K |
| 111 | CAD 면 번호로 경계 조건 주기: `faces = [3]`, 명령 `nuri.jl faces` (2026-12-22) | NuriGeometry, NuriHeat3D, NuriSolid3D | 열전도: 영역으로 준 해와 7e-7 K. 구조: 압력 관이 Lamé 해와 0.3 % 안 |
| 112 | 구멍 가장자리 응력을 CalculiX와 비교, 구조도 형상을 정확히 자르기, 빠른 풀이기 (2026-12-22) | NuriGrid3D, NuriHeat3D, NuriSolid3D | 최대 응력: 요소 5 mm에서 +5.1 %, 2 mm에서 +2.9 %. 모서리 변위 0.05 % 안 |
| 113 | 구조: 최대 응력 근처의 요소만 자동으로 나누기, 믿을 수 없는 응력 경고 (2026-12-22) | NuriSolid3D, NuriGeometry | 구멍 판 최대 응력: 자유도 2.5만으로 CalculiX와 +1.5 % (균일 격자는 20만으로 +2.9 %) |
| 114 | 구조: 응력이 무한대인 자리를 빼고 진짜 최대 응력 찾기 (2026-12-22) | NuriSolid3D | 한쪽을 고정한 계단 모양 판의 구멍 응력: CalculiX와 −0.6 % (시작 요소 6 mm), +0.4 % (5 mm). 외팔보는 굽힘 이론과 1 % 안 |
| 115 | 유동: STEP 면 번호로 유입과 유출 주기, 형상 안쪽의 흐름 (2026-12-22) | NuriFlow3D | 관 압력 강하: 이론과 −0.2 % (지름에 칸 16개). 갈라진 관: OpenFOAM과 압력 강하 −1.4 %, 가지 유량 비율 +1.1 % |
| 116 | 구조: 요소 자동 나누기의 시간과 메모리 줄이기 (2026-12-22) | NuriSolid3D | 계단 판 예제 (14만 자유도): 시간 208 s → 85 s, 최대 메모리 6.1 GB → 2.9 GB (스레드 4개). 최대 응력과 변위는 6자리까지 같음 |
| 117 | 유동: 비스듬한 포트 면, 시간에 따라 변하는 유입과 압력, 벽이 받는 힘과 토크 (2026-12-23) | NuriFlow3D | 45° 관 압력 강하 −0.4 %, 관 마찰력 +1.5~2.3 %, 맥동 유량 +0.3 %, 도는 원통 토크 −1~−6 % |
| 118 | STEP: 거울 배치, 이어 붙인 곡선, 다른 파일을 가리키는 조립품, 곡면만 있는 모형 (2026-12-23) | NuriGeometry | OpenCASCADE와 부피·넓이 0.01 % 안, 공개 조립품은 파일에 적힌 부피와 0.03 % 안 |
| 119 | 유동: 도는 벽의 토크 오차 원인 찾아 고치기 (2026-12-23) | NuriFlow3D | 안쪽 원통 토크 −1.7 % (틈에 칸 6개), −0.1 % (10개), −0.7 % (14개). 한계를 8 %에서 3 %로 되돌림 |
| 120 | 유동: 내부 유동의 옥트리 (2026-12-23) | NuriFlow3D | 가는 관과 큰 통: 압력 강하가 균일 격자와 0.01 % 차이, 칸 수는 17 % (지름에 칸 12개) |
| 121 | 유동: 옥트리의 비스듬한 포트, 풀이 결과로 칸 나누기 (2026-12-23) | NuriFlow3D | 관과 통 Re 100: 압력 강하가 균일 격자와 0.2 % 차이, 칸 수 29 % (지름에 칸 8개) |
| 122 | 유동: 통으로 나오는 제트를 OpenFOAM과 비교 (2026-12-23) | NuriFlow3D | 지름에 칸 16개 (자동 설정): 압력 강하가 icoFoam과 Re 100에서 −1.7 %, Re 300에서 −2.6 % |
| 123 | 유동: 내부 유동의 정상 해에 더 빨리 닿기 (2026-12-23) | NuriFlow3D | 관과 통: 계산 시간이 앞 코드의 45 % (Re 10)와 52 % (Re 100)이고, 답은 1e-5 안에서 같음 |
| 124 | 케이스를 실행할 때의 컴파일 시간 줄이기 (2026-12-23) | NuriGeometry, NuriHeat3D, NuriSolid3D, NuriFlow3D | `nuri.jl run` 전체 시간: 관과 통 83 → 19초, 구멍 뚫린 판 열전도 37 → 10초, 구조 50 → 12초. 출력은 같음 |
| 125 | 유동: 내부 유동의 온도와 벽 열전달 (2026-12-23) | NuriFlow3D | 원형 관의 출구 온도 오차 Pe 20에서 0.3 %, Pe 200에서 1.8 % 안 (지름에 칸 16개). 누셀 수 이론값과 −2.3 % 안 |
| 126 | 유체와 고체를 이은 열전달 (2026-12-23) | NuriCoupling3D (새 패키지), NuriFlow3D, NuriHeat3D | 두꺼운 벽을 가진 관: 출구 온도 오차 Pe 20에서 0.5 %, Pe 200에서 2 % 안. 냉각판 예제 `examples/coupling3d/cooling_plate.toml` |
| 127 | 벽 힘 재는 시간 줄이기, 냉각판 예제의 열 줄이기 (2026-12-23) | NuriFlow3D | 옥트리 (지름에 칸 16개)에서 1.77 → 0.91초, 가중치는 5e-14 안에서 같음. 예제의 물길 벽 약 61 °C |
| 128 | 1D 회로와 3D 부품 잇기: 정상 상태, 층류 (2026-12-23) | NuriCoupling3D, NuriNetwork, NuriFlow3D | 1D 관 + 3D 관의 유량 오차 1.2, 0.4, 0.1 % (지름에 칸 8, 12, 18개). 닫힌 회로의 열 균형 0.03 %. 예제 `examples/coupling3d/cooling_circuit.toml` |
| 130 | 충돌 해석: 따로 설치한 바깥 솔버 OpenCourant 연결, 솔버 `crash3d` (2026-12-23) | NuriCrash (새 패키지) | 각관 격자 확인: 요소 2.5 mm와 2 mm의 평균 힘 0.5 % 차이. 실험 US-1의 평균 힘과 +6 % (시편 하나) |
| 131 | 충돌 해석: STEP 부품의 격자 (Gmsh를 바깥 프로그램으로)와 벽 충돌 (2026-12-23) | NuriCrash | 구리 막대가 짧아진 길이 13.0 mm (Abaqus 문서 12.71 ~ 13.18). STEP 각관과 내장 각관의 평균 힘 차이 1.5 % |
| 132 | 충돌 해석: 여러 부품의 붙임과 접촉, 벽 없는 충돌 (2026-12-23) | NuriCrash, NuriGeometry | 구리 막대 두 개의 정면 충돌: 막대마다 13.5 ~ 13.7 mm (비교 값 13.1). 잘라 붙인 막대 13.0 mm |
| 133 | 유동: 칸이 굵을 때의 압력 강하 오차 줄이기 (2026-12-23) | NuriFlow3D | 관과 통, 지름에 칸 8개: icoFoam과 Re 100에서 −4.9 → −1.7 %, Re 300에서 −7.8 → −3.6 %. 칸 12개로 두 경우 모두 3 % 안 |
| 134 | 충돌 해석: 점 용접과 그 파손 (2026-12-23) | NuriCrash | 용접점의 힘과 운동량 변화의 차이 1.1 % (C4). 모자 모양 단면: 용접 14개 38 kN, 전체 붙임 49 kN |
| 137 | 유동: 관과 부품 안의 난류 (Realizable k-ε + 벽 법칙), 자동으로 켜고 끄기 (2026-12-24) | NuriFlow3D | 관 마찰 식과 +3~5 % (지름에 칸 16개), 비스듬한 관 +0.1 %. 관-통-관은 −16 %로 불합격이었고, 137c에서 줄었다 |
| 137b | 유동: 난류와 온도를 함께 풀기, 고체와 이은 난류 열전달 (2026-12-24) | NuriFlow3D, NuriCoupling3D | 곧은 관의 누셀 수가 Gnielinski 식과 +0.4~+6.8 % (Re 2만~100만, 공기와 물), 비스듬한 관 +9.1 %, +3.7 %. 데워지기 시작하는 관의 출구 온도는 OpenFOAM과 +2.7 %, +9.3 % (한계 10 %). 두꺼운 벽과 함께 푼 관은 OpenFOAM과 출구 온도 −3.8~+3.0 % |
| 137c | 유동: 난류가 필요한 OpenFOAM 튜토리얼 첫 묶음. 대칭면, 전압력 유입, 벽 옆 난류 에너지의 새 식 (2026-12-24) | NuriFlow3D | OpenFOAM과의 차이: `pitzDaily` 속도 2.1 %, 다시 붙는 자리 −5 %, 압력 회복 +9.3 %. 난류 `cavity` 속도 4.3 %. `TJunction` 유량 +3~+6 %. **`squareBend`는 불합격** (압력 강하 −35 %, 한계 10 %). 관-통-관은 −16 %에서 −9.5 %로 줄어 한계 (10 %) 안이다. 정상 판정은 아직 불합격 (한곳이 조금 흔들림). 난류 열전달 13개는 새 식으로 다시 재서 모두 한계 (10 %) 안이고, 가장 큰 것은 비스듬한 관의 공기 +9.9 % |
| 137d | 유동: 1D 회로와 이은 부품의 난류 (정상 상태), OpenFOAM 튜토리얼 `backwardFacingStep2D`와 `turbulentFlatPlate` (2026-12-24) | NuriFlow3D, NuriCoupling3D | 회로가 정한 유량에서 관의 압력 강하가 마찰 식과 +4.4 %. 계단 뒤의 흐름이 다시 붙는 자리는 실험과 −4 %. **`turbulentFlatPlate`는 불합격** (마찰 계수 +6~+21 %, 한계 10 %. 정상 판정도 불합격) |
| 137e | 유동: 시간에 따라 변하는 난류 (2026-12-25) | NuriFlow3D | `pimpleFoam/RAS/pitzDaily`의 속도가 OpenFOAM과 2~3 % (0.03초까지), 0.1~0.3초의 평균 1.8 %. 소용돌이가 떠내려가는 동안은 가장 많게 10 % |
| 137f | 유동: 내부 유동의 부력 (층류와 난류), 벽의 자연 대류 식, 도는 유입 (2026-12-25) | NuriFlow3D | 옆벽을 데운 통의 누셀 수 +0.5 %. `pipeCyclic` 속도 3.0 %. `hotRoom`의 열은 수평판의 식과 −3.5 % (독립된 확인은 아님). **`buoyantCavity`는 불합격** (벽의 열 +17 %, 한계 10 %). **`circuitBoardCooling`도 불합격** (두꺼운 기판의 온도 상승 −28 %) |
| 137g | 유동: 내부 유동의 다공질 구역, 비스듬한 구역 (2026-12-25) | NuriFlow3D | `angledDuct` 압력 강하 −0.5 %, `straightDuctImplicit` +1.3 % |
| 137h | 유동: 기체와 벽의 복사 (P1 근사), 난류와 부력과 함께 (2026-12-25) | NuriFlow3D, NuriOperations | 두 벽 사이의 정확한 해와 1 % 안. `hotRadiationRoom`: OpenFOAM의 공기 온도를 넣으면 벽의 복사열이 1.6 % 안. **흐름까지 풀면 불합격** (바닥 +19 %, 천장 +33 %, 옆벽 −42 %, 한계 10 %). 까닭은 OpenFOAM의 벽 법칙에 자연 대류가 없는 것이다 |
| 137i | 유동: k-ω SST 난류 모형 (`k_omega_sst`), 얇은 경계층의 마찰 (`wall_law_share`) (2026-12-25) | NuriFlow3D, NuriOperations | `turbulentFlatPlate` 마찰 +3~+8 % (칸을 2배로 나눈 OpenFOAM, 한계 10 %. 정상 판정은 불합격). `buoyantCavity`는 같은 모형의 OpenFOAM과 속도 4.8 %, 열 +7 %. **실험과는 두 툴 모두 다르다** (열 −14 %, −20 %) |
| 137j | 유동: 벽의 자연 대류 식이 벽의 높이와 얇은 층의 온도까지 봄 (2026-12-25) | NuriFlow3D | **`circuitBoardCooling`과 `hotRadiationRoom`은 아직 불합격이다.** 기준을 벽까지 가는 칸의 OpenFOAM으로 바꿨다. 두꺼운 기판 +27 → +13 %, 얇은 기판 +14 %. 방의 복사열은 바닥 +10.0 %, 천장 +13 %, 옆벽 −31 % (한계 10 %) |
| 137k | 유동: 벽의 자연 대류 식이 데워진 층 밖의 공기 온도를 읽음, SST의 출구 칸 (2026-12-25) | NuriFlow3D | `circuitBoardCooling`의 두꺼운 기판 +13 → +4 % (한계 10 %). **얇은 기판 (+12 %)과 정상 판정은 불합격이다.** `hotRadiationRoom`은 그대로다 |
| 137l | 유동: 열린 흐름 옆의 세운 벽에서 흐름과 자연 대류를 h³의 합으로 셈 (2026-12-26) | NuriFlow3D | `circuitBoardCooling` 합격: 얇은 기판 +8 %, 두꺼운 기판 +0.3 % (한계 10 %), 정상 판정도 통과 (보고서 258의 풀이). `hotRadiationRoom`은 거의 그대로다 (천장 +13 %, 옆벽 −30 %, **불합격**) |
| 137m | 유동: `hotRadiationRoom`을 같은 방법의 OpenFOAM과 견줌 (2026-12-26) | 코드는 그대로 | 같은 칸, 같은 모형, 벽 법칙의 OpenFOAM과 네 벽 모두 10 % 안. 그 보고서가 적은 까닭 (벽 법칙)은 틀렸고 137n이 바로잡았다 |
| 137n | 유동: 방의 기준을 끝까지 풂 (2026-12-26) | 코드는 그대로 (벤치마크에 기준을 하나 더함) | 지금 기준 (`radiation_room_fine`)은 난류 에너지가 덜 풀린 값이다. 끝까지 푼 풀이 (`radiation_room_settled`)와 바닥 +4 %, 천장 +6 %는 한계 안, 옆벽 −19 %는 **불합격**. 지금 기준과는 그대로 천장 +13 %, 옆벽 −30 %로 **불합격**. 어느 쪽으로 셀지는 사용자가 정한다. 벽 옆 계산식 세 가지를 시험했고 넣지 않았다 |
| 140 | 에이전트용 조작 목록과 CLI (2026-12-23) | NuriOperations (새 패키지) | 조작으로 푼 예제 네 개의 출력이 `nuri.jl run`과 같음. 예제의 키를 하나씩 틀리면 모두 잡음 |
| 141 | MCP 서버와 에이전트 설정 파일 (2026-12-23) | NuriOperations | Claude Code, Codex, agy가 PC에서 저장소를 읽지 않고 구멍 뚫린 STEP 판의 최대 응력 324.69 MPa를 얻음. 서버는 약 4 s에 켜짐 |
| 150 | CAD 만들기: 모델 파일, 돌출, 구멍, 둥글기, 모따기, 면 이름 (2026-12-23) | NuriCAD (새 패키지), NuriOperations | 부품 5개의 부피가 손 계산과 1e-15 안. 치수를 100번 바꾼 브래킷의 면 이름이 모두 맞는 자리에 있음 |
| 151 | CAD 만들기: 회전, 껍질, 되풀이, 거울 (2026-12-23) | NuriCAD | 풀리와 상자의 부피가 손 계산과 1e-15 안. 구멍 수와 치수를 바꾼 풀리 30개의 구멍 이름이 모두 맞는 자리에 있음 |
| 152 | CAD 화면: 치수와 작업 고치기, 면을 눌러 작업 더하기 (2026-12-23) | NuriScreen, NuriOperations, NuriCAD | 새 부품 만들기, 치수 고치기, 면을 눌러 구멍과 둥글기 넣기, 되돌리기를 브라우저 시험 14가지로 확인 (부피는 손 계산과 1e-9 안) |
| 153 | 형상을 그림으로 보기: 에이전트가 만든 형상을 눈으로 확인한다 (2026-12-23) | NuriScreen, NuriOperations | 상자의 보이는 면과 크기가 손 계산과 같음. 네 방향 그림 한 장에 약 0.6초, 40~75 KB |
| 154 | CAD 스케치: 점, 선, 원호, 원의 자리를 조건과 치수로 정한다 (2026-12-23) | NuriCAD, NuriOperations | 마음대로 만든 스케치 300개에서 공개 풀이기 planegcs와 296개가 같은 답. 흔들 팔의 부피가 손 계산과 1e-13 안 |
| 155 | 화면에서 마우스로 스케치 그리기: 선, 원호, 원, 사각형, 조건, 치수, 점 끌기 (2026-12-23) | NuriScreen | 브라우저 시험 12가지 통과. 마우스로 그린 판과 파낸 자리의 부피가 손 계산과 1e-6 안 |
| 156 | 가져온 STEP 고치기: STEP을 첫 작업으로 읽기, 면 지우기 (2026-12-23) | NuriCAD, NuriOperations, NuriScreen | 손 계산 부피와 1e-9 안. 저장소의 STEP 33개 가운데 30개를 읽고, 3개는 이유를 알리고 멈춤 |
| 157 | CAD 화면: 평면 고르기 → 스케치 → 돌출의 차례, 작업 이력, 끄기, 돌아가기, 다시 하기, 비스듬한 면 (2026-12-24) | NuriCAD, NuriOperations, NuriScreen | 브라우저 시험 14단계의 부피가 손 계산과 1e-6 안 |
| 158 | 다른 CAD의 연습 도면 13개를 따라 만들기. 두 스케치 잇기, 타원, 볼트 머리와 접시머리 구멍, 식의 함수를 더함 (2026-12-23) | NuriCAD, NuriScreen | 13개의 질량이 모두 도면의 정답과 허용차 안. 화면에서 마우스로 만든 C 클램프는 96.135 g (정답 96.13 g) |
| 160 | 해석 화면 1단계: 형상을 3D로 보고 면을 고른다. 배치, 색, 글자를 사용자와 에이전트가 바꾼다. 결과 뷰어 `viewer/` 병합 (2026-12-23) | NuriScreen (새 패키지), viewer | Julia 시험 395개, 브라우저 시험 14가지 통과. 화면 파일 69 KB, 켜는 시간 2.4초 |
| 161 | 해석 화면 2단계: 재질, 고정, 하중, 자동 설정을 화면에서 정한다 (2026-12-23) | NuriScreen, NuriOperations | 화면에서 만든 계단 판의 케이스가 예제와 같은 면과 값을 가짐 |
| 162 | 해석 화면 3단계: 풀기, 판정, 3D에 응력과 변위 (2026-12-23) | NuriScreen, NuriOperations, NuriSolid3D | 계단 판을 화면에서만 풀어 최대 응력 212.8 MPa (명령줄 212.7, CalculiX 214.4) |
| 163 | 해석 화면 4단계의 처음: 열전도의 조건, 온도, 허용 온도 판정 (2026-12-23) | NuriScreen, NuriOperations, NuriHeat3D | 구멍 뚫린 판을 화면에서만 풀어 표면 네 곳의 온도가 CalculiX와 0.5 K 안 |
| 164 | 해석 화면: 고유 진동의 조건, 진동수 목록, 떨리는 모양, 흔드는 진동수로 판정 (2026-12-23) | NuriScreen, NuriOperations, NuriSolid3D | 구멍 뚫린 판을 화면에서만 풀어 진동수 6개가 CalculiX와 0.1% 안 |
| 165 | 해석 화면: 관 속 흐름의 조건, 자른 면의 속도와 압력, 허용 압력 강하로 판정 (2026-12-23) | NuriScreen, NuriOperations, NuriFlow3D | 갈라진 관을 화면에서만 풀어 압력 강하가 OpenFOAM과 1.6%, 가지의 몫이 1.0% 차이 |
| 166 | 해석 화면: 자동으로 지운 작은 특징의 목록과 하나씩 되살리기. 돌기를 지울 때 조각이 떠 있던 오류를 고침 (2026-12-23) | NuriScreen, NuriOperations, NuriGeometry, NuriSolid3D, NuriHeat3D | 모두 되살려 푼 변위가 지우지 않은 답과 같음. 지운 답은 0.07% 차이 (추정 상한 0.89%) |
| 167 | CAD 모델에서 바로 해석 만들기, 해석에서 CAD 모델로 돌아가기 (2026-12-23) | NuriScreen | 막대의 길이를 60 → 120 mm로 고쳐도 고정과 하중이 같은 면에 남고, 늘어난 길이가 이론과 1% 안 |
| 168 | 관의 쇠 형상에서 유체가 채우는 속 공간 뽑기 (2026-12-23) | NuriCAD, NuriScreen | 곧은 관, 굽은 관, T자 관, 볼트 구멍이 있는 관의 부피가 식과 1e-7 안. 뽑은 공간의 압력 강하가 이론과 0.2% |
| 169 | 3D 결과에서 누른 자리의 값을 숫자로 보이기, 조작 `result_probe` (2026-12-24) | NuriOperations, NuriScreen | 당긴 판의 응력이 이론 100 MPa와 3% 안, 관 가운데의 속도가 이론과 0.7% |
| 178 | 케이스의 형상이 CAD 모델보다 오래되면 알리고 다시 만들기 (2026-12-24) | NuriOperations, NuriScreen | 관만 고치면 관과 속 공간의 모델을 차례로 알린다. 단추 하나로 다시 만든 뒤 넓이가 새 치수의 식과 1e-3 안 |
| 179 | 구조와 열전도의 부품을 자른 면과 안쪽의 값 (2026-12-24) | NuriOperations, NuriScreen | 당긴 판을 자른 면의 평균 응력 100.02 MPa (이론 100), 넓이 299.7 mm² (치수 300) |
| 181 | 시간에 따라 변하는 온도를 화면에서 풀기 (2026-12-24) | NuriHeat3D, NuriOperations, NuriScreen | 데우는 판의 10, 20, 30초 온도가 CalculiX와 0.02 °C 안에서 같음 |
| 183 | 부품을 흔들 때의 변위와 응력을 화면에서 풀기 (2026-12-24) | NuriSolid3D, NuriOperations, NuriScreen | 첫 공진의 변위가 CalculiX와 0.3%, 구멍 가장자리의 응력이 4.1% |
| 184 | 온도와 열을 시간의 표로 바꾸기 (2026-12-24) | NuriCore, NuriHeat3D, NuriOperations, NuriScreen | 화면에서 푼 온도가 CalculiX와 0.04 °C 안에서 같음. 격자 3개에서 0.36, 0.13, 0.04 K로 줄어듦 |
| 185 | 볼트와 마찰 풀이를 빠르게 하기, 볼트 이음의 판정 (2026-12-24) | NuriSolid3D, NuriOperations, NuriScreen | 볼트 두 개로 조인 판의 풀이 한 번 97 → 36초 (답의 차이 2e-6), 볼트 응력 135 MPa (손계산 127 MPa) |
| 186 | 볼트로 조인 판을 CalculiX와 비교, 볼트의 변위에 조인 길이를 넣기 (2026-12-24) | NuriSolid3D | 축력 0.02%, 판 끝의 처짐 0.05% (화면의 자동 격자로는 0.4%), 볼트의 응력 +4.3% |
| 187 | 접촉 해석의 부품을 자른 면과 안쪽의 값 (2026-12-24) | NuriOperations, NuriScreen | 볼트 단면의 평균 응력 126.5 MPa (손계산 126.4), 억지 끼운 고리의 안쪽 응력이 라메 식과 0.03% 차이 |
| 188 | 흔들릴 때의 최대 응력 근처에서만 요소를 나누기 (2026-12-24) | NuriSolid3D, NuriOperations, NuriScreen | 구멍 가장자리의 최대 응력이 CalculiX와 0.4% (앞에서는 4.1%) |
| 189 | 흔들 때의 피로 판정: 견디는 응력과 견디는 시간 (2026-12-24) | NuriOperations, NuriScreen | 표면을 빼면 S355의 피로 강도가 FKM 지침의 표와 같고 (230 MPa) 실험과 4~12% 차이 |
| 191 | 요소보다 작은 둥글기가 있는 볼트의 접촉 오류 두 가지 고침, 머리 밑 요소 나누기의 효과 시험 (2026-12-24) | NuriSolid3D | 머리 끝의 변위가 +2.9 µm에서 CalculiX (−5.5 µm)와 10% 안으로. 계단 모양 판의 가짜 최대 응력 906 → 316 MPa. 요소 나누기는 효과가 있지만 느려서 넣지 않음 |
| 192 | 관 속 흐름의 유량과 압력을 시간에 따라 바꾸고, 시각마다의 압력 강하, 유량, 3D 그림을 보기 (2026-12-24) | NuriFlow3D, NuriOperations, NuriScreen | 갈라진 관의 압력 차가 OpenFOAM과 가장 큰 압력 차의 2.2~2.6% 차이 (격자 3개) |
| 192b | 유량이 변하는 관에서 들어오는 속도의 모양도 함께 변하게 하기 (2026-12-26) | NuriFlow3D, NuriOperations | 맥동하는 관의 압력 강하의 흔들리는 폭 −3.7~−4.1% → +0.1~0.2% (칸 11개, 17개, Womersley의 해) |
| 193 | 일정한 하중이 함께 있을 때의 항복과 피로 판정, 화면에서 일정한 하중 정하기 (2026-12-24) | NuriSolid3D, NuriOperations, NuriScreen | `docs/reports/193-fatigue-with-steady-load.md`. 합친 응력은 CalculiX와 0.2% 안 |
| 194 | 일정한 하중과 합친 응력을 3D 색으로 보기, 1D 블록 목록의 준비 시간 줄이기 (2026-12-24) | NuriOperations, NuriScreen, NuriSolid3D, NuriDiagram | `docs/reports/194-combined-stress-colors.md`. 블록 목록 준비 319초 → 82초 |
| 195 | 흔들리는 조립품을 부품마다 판정하고 3D로 보기, 화면에서 만들기 (2026-12-24) | NuriSolid3D, NuriOperations, NuriScreen | `docs/reports/195-shaken-assemblies.md`. 붙인 판은 CalculiX와 4.7% 안, 끼운 고리는 라메 식과 0.7% 안. 나사의 피로와 요소 나누기는 아직 없다 |
| 195 | 상자 유동의 온도와 부력, OpenFOAM 튜토리얼 비교 (2026-12-24) | NuriFlow3D, NuriOperations | 공동 3종 속도 1.2~1.6 %, Bénard 대류 열전달 0.3 %, 댐 붕괴 물 자리 5 % (0.2초) (`long_openfoam_tutorials.jl`) |
| 195b | 변하는 점성 (비뉴턴 유체), 다공질 구역, 점성이 큰 흐름의 압력 오류 고침 (2026-12-24) | NuriFlow3D, NuriOperations | 통로의 압력 −0.8 % (칸 16개), 다공질 소용돌이의 진동수 1.6 %, 원기둥 둘레의 압력 강하 −10 % (`long_openfoam_tutorials.jl`) |
| 195c | 압축성 유동 (충격파), 축에 매인 뜬 몸, OpenFOAM 튜토리얼 9개 더 (2026-12-24) | NuriFlow3D, NuriHeat3D, NuriOperations | 비스듬한 충격파 뒤의 압력 0.1 % 안 (정확한 식), `forwardStep` 압력 4.2 % (가는 OpenFOAM). `weirOverflow`는 맞지 않음 (둑 위의 물 +21 %) (`long_openfoam_tutorials.jl`) |
| 195d | 자유 수면의 흔들리는 수조 (`[tank_motion]`)와 접촉각 (`contact_angle_deg`), OpenFOAM 튜토리얼 2개 더 (2026-12-24) | NuriFlow3D, NuriOperations | `sloshingTank2D` 5초까지 물의 중심이 OpenFOAM과 5.8 cm 안 (±1.8 m 움직임), `capillaryRise` 높이가 이론과 3.7 % 안 (`long_openfoam_tutorials.jl`) |
| 195e | 도는 몸과 멈춘 몸 함께 풀기 (`[fixed_geometry]`), 도는 몸의 모멘트 (`body_torque`), OpenFOAM 혼합기 (2026-12-24) | NuriFlow3D, NuriOperations | `mixerVesselAMI2D` 평균 속도 9.8 % (`long_openfoam_tutorials.jl mixer`), 통 안에서 도는 구의 모멘트 −9 %, 칸 크기 0으로 늘이면 −1.6 % (`long_flow3d_moving.jl rotation`) |
| 195f | 물, 공기, 고체가 맞닿은 상자의 열전달 (`[[zone]]`), 온도에 따라 밀도가 변하는 기체, 접촉 열저항 (2026-12-25) | NuriFlow3D, NuriOperations | `multiRegionHeater`의 구역 평균 온도가 100초까지 OpenFOAM과 0.15 K 안 (온도 차이 200 K, 같은 칸) (`long_openfoam_tutorials.jl heater`) |
| 195g | 점탄성 유체 (`[polymer]`), 되풀이되는 경계 (`"periodic"`), 유체를 미는 힘 (`[driving]`) (2026-12-25) | NuriFlow3D, NuriOperations | `planarPoiseuille`의 속도가 정확한 식과 0.03 % 안 (OpenFOAM은 1.3 %) (`long_openfoam_tutorials.jl polymer`) |
| 195h | 유입 높이가 수면을 따라가는 경계 (`follow_surface`), `weirOverflow`가 달랐던 까닭 (2026-12-25) | NuriFlow3D, NuriOperations | 둑 앞과 둑 위의 물 깊이가 난류 모형을 끈 OpenFOAM과 0.3 % 안 (`long_openfoam_tutorials.jl weir`) |
| 195i | 도는 영역 (`[rotating_zone]`, MRF), 표준 k-ε (`k_epsilon`), 2D 흐름의 벽 힘, 벽이 닿지 않은 포트 (2026-12-25) | NuriFlow3D, NuriOperations | `mixerVessel2D` 토크 −4.6 %, 회전 속도 1.9 %. `airFoil2D`는 195j에서 맞음 (`long_openfoam_aerodynamic.jl`) |
| 195j | 묶은 QUICK (`scheme = "bounded_quick"`), 형상 안쪽의 흐름에서 `initial_field` (2026-12-25) | NuriFlow3D, NuriOperations | `airFoil2D` 양력 +4.4 %, 벽 압력 차이 0.051. 저항은 −20 % (`long_openfoam_aerodynamic.jl`) |
| 195k | 상자 유동의 벽 마찰을 두 칸으로 재기, 벽의 열을 풀이가 쓰는 값으로 재기 (2026-12-26) | NuriFlow3D | 자연 대류의 열전달 (칸 32개): Ra 10만 +5.0 → +0.8 %, Ra 1만 +1.3 → +0.2 % (`bench_natural_convection.jl`) |
| 196 | 구조 해석 툴의 기본 예제 43개를 CalculiX와 비교, 원심력, 법선 고정, 토크, 모서리와 점의 하중, 온도 변화 (2026-12-24) | NuriSolid3D, NuriOperations | 케이스 32개 가운데 27개가 1.5% 안, 가장 큰 차이 4.6% (I 단면 보의 좌굴) |
| 197 | 3D 열전도에 주위로 나가는 복사열 (`kind = "radiation"`), 열전도 기본 예제 4개 (2026-12-24) | NuriHeat3D, NuriOperations | NAFEMS T2의 끝 온도 927.004 K (목표 927.0, CalculiX 927.004), 만든 해에서 격자의 2차 |
| 197 | 다른 CAD의 기본 튜토리얼 108개를 만들어 비교하기. 기울인 평면, 길·나선 따라 밀기, 매끈한 곡선, 여러 단면 잇기, 빼기 기울기, 바깥 껍질, 글자, 비틀며 밀기를 더함 (2026-12-24) | NuriCAD, NuriGeometry, NuriOperations, NuriScreen | 부품 모델 92개의 부피 차이가 최대 0.012%, 조립품 2개의 자리 차이가 0.0000 mm. 표는 `docs/cad-tutorials.md` |
| 197b | 재료가 다른 부품을 이은 3D 열전도 (`[[part]]`, `[[contact]]`), 열전도 케이스의 온도로 푸는 열응력 (`[temperature] heat_case`) (2026-12-24) | NuriHeat3D, NuriSolid3D, NuriGrid3D, NuriOperations | 구리와 인바를 붙인 띠의 처짐 5.698 mm (CalculiX와 0.06% 안), 두꺼운 관의 열응력이 해석해와 0.29% 안 |
| 197c | 소성 (금속의 영구 변형): 항복 곡선, 하중을 준 뒤 없애기, 하중 단계의 자동 조절 (2026-12-24) | NuriSolid3D, NuriOperations | 구멍 난 판의 끝 변위가 CalculiX와 0.29% 안 (요소 5 mm), 두꺼운 공의 변위가 해석해와 0.07% 안. CalculiX보다 약 4배 느림 |
| 197d | 면끼리 주고받는 복사열 (`kind = "cavity_radiation"`), 격자선과 겹친 파낸 면의 조건이 빠지던 오류를 고침 (2026-12-24) | NuriHeat3D, NuriGrid3D, NuriOperations | 두 판의 열이 이론과 1e-5 안, 가열로의 온도가 CalculiX와 0.15% 안, 동심 구의 온도가 이론과 0.33 K 안 |
| 197e | 크게 움직이는 접촉 (`[analysis] geometric_nonlinearity`) (2026-12-24) | NuriSolid3D, NuriOperations | `docs/reports/197e-moving-contact.md` |
| 197f | 도는 상태의 진동: 원심 연화, 코리올리 힘, 임계 속도 (2026-12-25) | NuriSolid3D, NuriOperations | `docs/reports/197f-rotating-modes.md`. 도는 축의 진동수가 CalculiX와 0.06% 안 (요소 0.5 mm). 6~13배 느림 |
| 197g | 부품을 자른 단면에 걸리는 힘과 모멘트 (`[[section]]`) (2026-12-25) | NuriSolid3D, NuriOperations | `docs/reports/197g-section-forces.md`. 반고리의 비스듬한 단면의 힘이 정확한 값과 0.01% 안 (CalculiX는 1.5% 큼). 볼트의 단면이 축력과 0.1% 안 |
| 197h | 풀지 않고 남아 있던 구조 기본 예제 3개 (2026-12-25) | 예제와 벤치마크만 | `docs/reports/197h-last-solid-tutorials.md`. NAFEMS LE11의 응력이 CalculiX와 0.9% 안, 나머지 둘은 0.3% 안 |
| 197i | 막대로 된 뼈대와 트러스 `thin3d_static` (2026-12-25) | NuriThin3D (새 패키지), NuriOperations | `docs/reports/197i-frames.md`. 트러스는 CalculiX와 6e-7, 가는 보는 입체로 푼 CalculiX와 0.15% 안 |
| 197j | 껍질 요소, 한쪽으로만 버티는 층, 껍질끼리의 접촉, 필요한 철근 (2026-12-25) | NuriThin3D, NuriOperations | `docs/reports/197j-shells.md`. 구조 기본 예제 64개를 모두 풂. 큰 변형, 진동, 좌굴은 없음 |
| 198 | 흔들리는 조립품에서 최대 응력 근처의 요소를 나누기 (2026-12-24) | NuriSolid3D, NuriOperations | `docs/reports/198-assembly-stress-refinement.md`. 붙인 판의 응력이 CalculiX와 0.1~1.1% (앞에서는 4.4~4.7%) |
| 250 | 구조, 소성, 정상 열전도를 빠르게 (2026-12-25) | NuriGrid3D, NuriHeat3D, NuriSolid3D | `docs/reports/250-faster-solids-and-heat.md`. 소성 약 3배, 정상 열전도 약 3배, 고유 진동 약 1.7배. 답은 같음 |
| 252 | 유동의 칸 계산을 빠르게, 2D 문제를 칸 1겹으로, 여러 구역의 고체 전도를 암시적으로 (2026-12-25) | NuriFlow3D | `docs/reports/252-faster-flow-and-solid-conduction.md`. 균일 격자 유동이 약 2~4배, 2D는 여기서 다시 약 2배 빠름. 답은 같음 |
| 253 | 길고 얇은 구조 부품을 빠르게 (2026-12-25) | NuriGrid3D, NuriSolid3D | `docs/reports/253-faster-long-parts.md`. 비틀림 좌굴 약 1.6배, 소성 약 1.8배. 같은 모양으로 잘린 요소는 적분 규칙을 함께 쓰고, 자리가 같은 행렬은 소거 순서를 다시 쓴다. 답은 같음 |
| 257 | 정상 난류를 음해법의 큰 시간 단계로 (2026-12-25) | NuriFlow3D | `docs/reports/257-implicit-steady-turbulence.md`. OpenFOAM 튜토리얼의 정상 난류가 약 5~30배 빠름. 정상 해는 같음. 비정상은 전의 풀이 |
| 258 | 온도와 부력이 있는 정상 난류도 음해법으로 (2026-12-25) | NuriFlow3D | `docs/reports/258-implicit-buoyant-turbulence.md`. `circuitBoardCooling` 약 2,000 → 572 s, `hotRadiationRoom` 약 990 → 101 s. 둘 다 처음으로 정상 판정을 받음. 값은 전과 같음 |
| 260 | 유동: 벽 옆의 칸만 가늘게 나누는 격자 (`[wall_refinement]`) (2026-12-25) | NuriFlow3D, NuriOperations | `docs/reports/260-wall-refined-grid.md`. `squareBend`의 압력 강하가 OpenFOAM과 −35 %에서 −4.6 %로 줄어 합격 (한계 10 %). 2D로 자른 관은 −0.8 % |
| 261 | 유동: 벽 옆의 칸만 나눈 격자에서 온도도 풀기 (부력이 없는 정상 난류) (2026-12-25) | NuriFlow3D, NuriOperations | `docs/reports/261-wall-refined-heat.md`. 180° 꺾인 2D 관에서 나눈 벽의 열이 고르게 64칸으로 나눈 답과 2.4 % 안이고 25배쯤 빠름. OpenFOAM과 +0.9 % (한계 10 %. OpenFOAM은 벽 옆 칸에 따라 답이 달라서 보고서의 기준 설명을 함께 볼 것) |
| 262 | 유동: 벽 옆의 칸만 나눈 격자에서 부력과 기체의 복사도 풀기 (2026-12-25) | NuriFlow3D, NuriOperations | `docs/reports/262-wall-refined-buoyancy.md`. 닫힌 상자의 벽 열이 고르게 가는 격자와 0.1 % 안. `hotRadiationRoom`은 나누어도 불합격이고, 까닭은 바닥과 천장의 대류 열로 좁혔다 |
| 170 | 1D 블록 연결 화면: 블록을 끌어 놓고, 선으로 잇고, 풀고, 그래프를 본다 (2026-12-23) | NuriDiagram (새 패키지), NuriScreen | 화면에서만 만든 RC 회로가 V(1 − e^(−t/RC))와 5.4 µV (5 V의 1.1e-6) 안. 예제 1D 케이스 73개를 모두 읽음 |

- defeaturing 자동 지우기: 열전도와 구조는 켬. 유동은 추천만 한다 (2026-12-18 사용자 결정).
- 결과 뷰어 `viewer/` (그래프 + 3D 기구 장면, 빌드 없는 HTML + uPlot + three.js)는 작업 160과 함께 병합했다.

### 열린 PR과 남은 브랜치

- 병합 안 된 Simscape CSV 브랜치 (PR #33, #35, #37은 닫힘): 같은 CSV가 뒤 PR (#34, #36, #38)로 들어갔다. 지워도 되는지는 확인하지 않았다.

## 3. 다음 할 일

### 1D

1. 남은 블록 309개를 작업 폴더 4개의 클라우드 스레드가 병렬로 만든다 (Fluids 나머지 155개가 가장 많다). 작업 폴더 스레드는 자기 `docs/lanes/lib_*.md`의 "제안 작업 순서"를 따른다.
2. PC 큐의 Simscape 비교를 모두 통과시킨다 (`benchmarks/matlab/queue/<작업 폴더>.txt`).
3. 옵션 목록 (표·열 마찰, 고장 등 선택 사양) → 개선 목록 (속도, Simscape보다 빠르게).
4. OpenModelica (DASSL) 비교.

- 1D 최신 인수인계는 작업 폴더 문서에 있다 (이 문서의 1D 숫자보다 새 것이다):
  - [`lanes/lib_fluid_systems.md`](lanes/lib_fluid_systems.md)
  - [`lanes/lib_electrical.md`](lanes/lib_electrical.md)
  - [`lanes/lib_driveline.md`](lanes/lib_driveline.md)

### 3D (`plan.md` 4절)

1. 유동 정확도: 물체의 표면으로 칸을 자르는 풀이가 기본이다 (작업 254, 보고서 `reports/254-flow-around-bodies.md`, 코드 `cut_body.jl`). 케이스 키는 `[grid] body_surface` (`"cut"`, `"smooth"`)다.
   - **DFG 결과:** 3D-1Z 옥트리 H/64, 2D-2 균일 H/96, 3D-3Z 옥트리 H/96이 합격했다. **3D-3Z H/64는 불합격이다** (c_D,max +4.1%, c_L,min −0.050). 2D-2 H/64의 양력은 −5%다.
   - **전의 풀이 (BDIM, `"smooth"`)로 푸는 경우:** 움직이는 물체, 온도나 미는 힘, 비스듬한 유입, 열린 면이 둘이 아닌 상자, 물체의 끝이 영역의 면과 같은 자리인 경우. 1차 정확도라 H/64에서 항력 2~4%, 양력 15%쯤 틀린다. BDIM의 식을 바꾸는 시험은 되풀이하지 않는다 (작업 107d).
   - **칸 수는 툴이 고른다** (작업 107e, 보고서 `reports/107e-flow3d-auto-resolution.md`). 옥트리에서 몸의 가장 얇은 변에 칸 32, 24, 16개 가운데 예상 시간이 `max_hours` (기본 0.5시간) 안인 가장 큰 수를 고른다. 30개보다 적으면 `grid.resolution` 경고를 남긴다. 예상 시간의 상수는 `octree_resolution.jl` 맨 위에 있다. 풀이가 빨라지면 함께 고친다.
   - **다음 후보:** 움직이는 물체와 온도가 있는 흐름에도 잘린 칸을 쓰기, 가는 격자를 빠르게 풀기 (칸 크기마다 다른 시간 간격).
   - **시험 방법:** 얇은 옥트리 격자의 DFG 2D-1 (`benchmarks/long_flow3d_octree.jl dfg2d`)은 약 2분이다. 먼저 이것으로 고르고, 3D는 마지막에 확인한다. Re 20과 Re 100을 함께 본다.
   - 클라우드에서 1시간이 넘는 계산은 중간에 끊긴다. 2분마다 상태를 저장하고 이어 푼다.
2. 자유 수면 1차, 유입·유출, 떠 있는 몸, 표면 장력, 파도는 끝났다 (작업 108, 108b~108e). 이어서 할 일은 아래 "자유 수면 이어서 하기"에 있다.
3. STEP CAD 가져오기, 모서리 자르기, 면 번호 경계 조건, 구멍 응력 비교, 응력 기준 요소 나누기, 무한대 응력 자리 빼기, 유동의 면 번호, 구조 풀이의 시간과 메모리 줄이기, 내부 유동 넓히기, 남은 STEP 형식, 도는 벽의 토크, 내부 유동의 옥트리 (비스듬한 포트, 제트 포함), 내부 유동의 온도와 벽 열전달, 유체와 고체를 이은 열전달, 1D 회로와 3D 부품 잇기 (층류의 정상 상태와 시간 변화), 칸이 굵을 때의 압력 강하는 끝났다 (작업 109~128, 133, 135). 이어서 할 일은 아래 "STEP CAD 이어서 하기"에 있다.
4. GUI: 3D 보기와 화면 모양 바꾸기 (작업 160), 구조 해석의 조건과 자동 설정 (작업 161), 풀기와 결과 (작업 162), 열전도 (작업 163), 고유 진동 (작업 164), 관 속 흐름 (작업 165), 지운 특징 되살리기 (작업 166), CAD에서 해석으로 (작업 167), 관의 속 공간 뽑기 (작업 168), 누른 점의 값 (작업 169), 오래된 형상 알리기 (작업 178), 부품을 자른 면 (작업 179), 시간에 따른 온도 (작업 181), 흔들 때의 응답 (작업 183), 시간에 따라 바꾸는 온도와 열 (작업 184), 흔들릴 때의 최대 응력 근처에서 요소 나누기 (작업 188), 흔들 때의 피로 판정 (작업 189), 1D 블록 연결 화면 (작업 170)이 끝났다. 이어서 할 일은 아래 "해석 화면 이어서 하기"와 "1D 블록 화면 이어서 하기"에 있다.
5. 그 밖: 6단계 연성 (0D-1D, FSI. 정상 유체-고체 열전달은 작업 126, 층류의 1D 회로–3D 부품은 작업 128과 135에서 끝났다), 형상 맞춤 격자 (Gmsh), 대리 모델. 유동 defeaturing 영향 추정은 보류.

#### 자유 수면 이어서 하기 (작업 108e 다음, 2026-12-22)

먼저 읽을 것: `docs/reports/108-flow3d-free-surface.md`, `docs/reports/108b-flow3d-inflow-outflow.md`, `docs/reports/108c-flow3d-floating-body.md`, `docs/reports/108d-flow3d-surface-tension.md`, `docs/reports/108e-flow3d-waves.md`, `packages/NuriFlow3D/src/free_surface.jl` (`step!`의 설명), `vof_transport.jl`, `floating_body.jl`, `surface_tension.jl`, `waves.jl`.

지금 되는 것: 케이스 파일에 `[free_surface]`로 물의 처음 자리만 적으면 닫힌 수조의 댐 붕괴와 출렁임을 푼다. 예: `examples/flow3d/dam_break_obstacle.toml`.
`[boundary]`의 `liquid_inflow`와 `open`으로 수로, 위어, 물 채우기를 푼다. 예: `examples/flow3d/broad_crested_weir.toml`, `tank_filling.toml`. 물의 깊이가 변하면 `level` 대신 `follow_surface = true`를 쓴다 (`level`이 물보다 낮으면 바닥에 빠른 물줄기가 생긴다).
`[floating]`에 도형과 `density`를 적으면 물에 떠서 밀리고 기우는 강체를 푼다. 예: `examples/flow3d/floating_crate.toml`.
크기가 작으면 (Bond 수 < 1000) 표면 장력을 저절로 켠다. 물 도형에 `velocity`로 처음 속도를 준다. 예: `examples/flow3d/drop_splash.toml`.
경계에 `wave`와 `absorb`를 적으면 규칙파를 만들고 흡수한다. 예: `examples/flow3d/crate_in_waves.toml`.

다음 작업 (이 순서를 추천한다):

1. 규칙파 속의 떠 있는 몸을 이론과 비교하기: 상하 운동의 크기 (RAO)를 Capytaine과 비교한다. 계수를 구하는 법은 `benchmarks/capytaine/`에 있다.
2. 옥트리 위 자유 수면 (수면 근처만 가는 칸).
3. 몸의 표면에서 90°가 아닌 접촉각. 영역의 `"wall"` 면에서는 된다 (작업 195d, `contact_angle_deg`). 시작할 곳: `surface_tension.jl`의 `contact_rise`.
4. **떠 있는 몸 넓히기:** 계류 줄, 벽과의 충돌, 몸 여러 개.
   - 나중에 한다 (2026-12-23). 파도 위의 상자는 떠내려가므로, 오래 해석할 일이 생기면 줄부터 한다.
   - 시작할 곳: `floating_body.jl`의 `push_body!` (중력을 주는 곳에 줄의 힘과 모멘트를 더한다), `free_surface_case.jl`의 `floating_from_table`. `FloatingBody`는 지금 하나만 받는다 (`FreeSurfaceSimulation.floating`).
   - 합격 기준 제안: 물 없이 용수철 줄에 달린 몸의 주기가 이론과 1% 안, 물에 뜬 몸의 평형 줄 힘이 이론과 5% 안.

주의점:

- 수송에서 바람 위쪽은 속도가 아니라 **질량 유량의 부호**로 고른다. 속도로 고르면 물보라에서 발산한다.
- 물·공기 사이에는 기울기 보정을 쓰지 않는다 (`SIMILAR_DENSITY_RATIO`).
- 압력은 φ/Δt라서 Δt를 갑자기 아주 작게 줄이면 압력이 튄다. `run_free_surface!`처럼 남은 시간을 둘로 나눈다.
- 저장하는 속도는 면 평균 (유량/h²)이다. 몸에 일부 가린 면에서 유체의 진짜 속도는 u/A다. 운동량은 u/A로 나른다 (`restore_open_velocity!`). A를 단계마다 다시 곱하면 둥근 벽에서 물이 느려진다.
- 떠 있는 몸의 덮인 비율 s는 면의 넓이가 아니라 **면을 가운데 둔 칸의 부피**로 잰다. 넓이로 재면 평평한 바닥이 면을 지날 때 부력이 뛴다 (잠긴 깊이 오차 4%).
- 떠 있는 몸에 잘린 수면 칸은 `settle_liquid!`가 물 부피를 맞춘다. 빼면 상자가 5 cm 내려갈 때 수조 물의 0.4%가 사라졌다.
- 몸의 압력 힘과 발산 식의 몸 속도 항은 같은 배열 (`FloatingBody.coupling`)을 쓴다. 한쪽만 바꾸면 대칭이 깨져 켤레 기울기법이 멈추지 않는다.
- 뜬 공의 감쇠 기준은 `benchmarks/data/flow3d/heave_decay_linear.csv` (Capytaine)다. 논문의 LPF0 식은 첫 골에서 9%쯤 틀리므로 쓰지 않는다.
- 비스듬한 칸의 곡률은 포물면과 이웃 평균을 섞는다 (`measure_curvature!`). 하나만 쓰면 떨리는 물방울이 발산하거나 가짜 속도가 커진다. 고치면 `capillary` 벤치마크 (약 30초)를 꼭 다시 돌린다.
- 표면 장력을 켜면 압력의 면 밀도가 운동량의 밀도와 같아야 한다. 다르면 정지한 물방울이 저절로 움직인다.
- 격자를 코드에서 직접 만들 때는 칸 수를 2로 여러 번 나뉘게 고른다 (예: 32의 배수). 262칸은 256칸보다 5배 느렸다.
- 완화 구역에서 부피 비율을 섞지 않는다. 물기둥의 높이를 맞춘다 (`relax_level!`). 더하고 뺀 물은 `entered_volume`, `left_volume`에 센다.
- OpenFOAM interFoam과 비교할 때 벽 조건을 맞춘다. 점착 벽 interFoam은 바닥 첫 칸 전체가 느려져 상자 앞 압력 분포가 달라진다.
- 다시 계산하는 시간: 장애물 벤치마크는 스레드 4개로 약 6분, 뜬 공 (`heave`)은 약 5분, interFoam은 한 프로세스로 약 25분이다.

#### OpenFOAM 튜토리얼 이어서 하기 (작업 195 다음, 2026-12-24)

목표 (사용자): OpenFOAM의 기본 열유체 튜토리얼을 Nuri가 모두 푼다. 튜토리얼마다의 상태와 만들 순서는 [`openfoam-tutorials.md`](openfoam-tutorials.md)에 있다.

- 지금: 37개 맞음 (날개, 도는 영역의 혼합기, 둑을 넘는 물, 점탄성 유체의 관로, 물·공기·고체의 히터, 혼합기, 공동 3종, Bénard 대류, 댐 붕괴 2종, 규칙파 2종, 흔들리는 수조, 모세관, 뜬 몸, 플랜지, 변하는 점성, 다공질 네모, 충격파 4종, 난류 12종, 층류 elbow), 1개 맞지 않음 (`hotRadiationRoom`), 3개는 OpenFOAM을 기준으로 쓸 수 없음 (`hotRoom` 3개). 기능이 없어 풀지 못하는 것은 없다. 보고서 `reports/195-openfoam-tutorials.md`, `195b-viscosity-and-porous.md`, `195c-waves-flange-shocks.md`, `195d-sloshing-and-capillary.md`, `195e-turning-and-fixed-bodies.md`, `195f-water-air-solid-heat.md`, `195g-viscoelastic-fluid.md`, `195h-weir-inflow.md`, `195i-airfoil-and-mixer.md`.
- 난류가 필요한 튜토리얼은 작업 196 (난류 스레드)이 한다. 그쪽은 `internal_*.jl`과 `turbulence_model.jl`을 고친다.
- 새 기능: 상자 유동의 온도와 부력 (`box_heat.jl`, `box_heat_case.jl`). 균일 격자와 층류만 된다. 몸은 단열이다. 예: `examples/openfoam_tutorials/benard_cells.toml`.
- 2D 문제는 두께 방향으로 칸 1겹을 쓴다 (보고서 252). 그 축의 두 면이 모두 대칭이어야 하고, 아니면 `check_single_layers`가 오류를 낸다.
- 칸을 훑는 반복문은 `threaded_rows`처럼 줄 단위로 쓴다. 세 번호의 `CartesianIndices`로 훑으면 약 3배 느리다.
- 변형 속도에 따라 변하는 점성 (`[viscosity_model]`, `box_viscosity.jl`)과 다공질 구역 (`[[porous]]`, `box_porosity.jl`)도 균일 격자에서 푼다. 예: `examples/openfoam_tutorials/offset_cylinder.toml`, `porous_blockage.toml`.
- 압축성 유동 (`[gas]`, `compressible.jl`): 점성이 없는 이상 기체. 균일 격자, 잘린 칸. 예: `examples/openfoam_tutorials/forward_step.toml`. 점성, 난류, 옥트리는 없다.
- 떠 있는 몸의 축 (`[floating] pivot`). 예: `examples/openfoam_tutorials/floating_object.toml`.
- 흔들리는 닫힌 수조 (`[tank_motion]`, `tank_motion.jl`)와 접촉각 (`[free_surface] contact_angle_deg`, `"wall"` 면만). 예: `examples/openfoam_tutorials/sloshing_tank.toml`, `capillary_rise.toml`.
- 움직이는 몸과 멈춘 몸 (`[motion]`과 `[fixed_geometry]`, `body.jl`의 `FixedBody`), 도는 몸의 모멘트 (`body_torque.jl`). 균일 격자만 된다. 예: `examples/openfoam_tutorials/mixer_vessel.toml`.
- 물, 공기, 고체가 맞닿은 상자의 열전달 (`[[zone]]`, `zone_heat.jl`, `zone_heat_case.jl`): 층류, 상자로 된 구역, 온도에 따라 밀도가 변하는 기체, 접촉 열저항. 고체의 전도도 명시적으로 풀어서 구리처럼 열이 빨리 퍼지는 재료에 가는 칸을 쓰면 느리다. 예: `examples/openfoam_tutorials/multi_region_heater.toml`.
- 점탄성 유체 (`[polymer]`, `box_viscoelastic.jl`), 되풀이되는 경계 (`"periodic"`), 유체를 미는 힘 (`[driving]`): 균일 격자의 상자 유동만 된다. 몸, 온도와 함께 풀지 않는다. 예: `examples/openfoam_tutorials/planar_poiseuille.toml`.
- **다음 작업:** (1) 난류가 필요한 튜토리얼과 `icoFoam/elbow`는 난류를 맡은 작업 (137c, 196)이 한다. (2) 점성이 크거나 열이 빨리 퍼지는 문제의 속도: 확산을 명시적으로 풀어 시간 단계가 h²/ν에 묶인다. 시간의 4분의 3은 압력 풀이다.
- 주의: 균일 격자의 몸 (BDIM)은 시간 간격이 짧을수록 두꺼워진다. 점성이 큰 흐름에서 차이가 난다 (`offsetCylinder` 압력 강하: 간격을 8분의 1로 하면 226 → 243). 옥트리는 `wall_share`로 이 문제를 없앴다. 균일 격자에는 아직 없다.
- 방법: `benchmarks/openfoam/tutorials.sh`에 튜토리얼을 더하고, 칸을 나눈 OpenFOAM 풀이를 기준으로 `long_openfoam_tutorials.jl`에 비교를 더한다. 풀어 보지 않은 것을 "맞음"으로 적지 않는다.
- 주의: 자연 대류는 정상 해가 여러 개일 수 있다. 소용돌이 수를 먼저 맞추고 비교한다.

#### STEP CAD 이어서 하기 (작업 135 다음, 2026-12-23)

먼저 읽을 것: `docs/reports/135-transient-circuit-with-3d-part.md`와 `128-circuit-with-3d-part.md` (다음 작업 1), `133-coarse-pressure-drop.md`와 `122-jet-openfoam-comparison.md` (다음 작업 2), `126-conjugate-heat-transfer.md`, `125-internal-flow-heat.md`, `124-shorter-first-run.md`, `123-faster-steady-flow.md`, `121-octree-slanted-ports-and-jets.md`, `120-internal-flow-octree.md`, `117-wider-internal-flow.md`, `119-rotating-wall-torque.md`, `118-remaining-step-forms.md`, `109-step-import.md`, `115-internal-flow-ports.md`, `docs/reports/116-solid-solve-cost.md`, `docs/reports/114-true-peak-stress.md`, `113-local-solid-refinement.md`, `112-stress-near-cut-elements.md`, `111-cad-face-conditions.md`. 배경이 필요하면 `110-cut-mesh-edges.md`.

지금 되는 것:

- `[geometry]`에 `step = "파일.step"`을 쓰면 열전도·구조·유동·격자 케이스가 그 형상을 푼다.
- STEP은 거울 배치, 이어 붙인 곡선, 간격 띄운 곡선, 다른 파일을 가리키는 조립품, 빈틈없이 닫힌 곡면 모형도 읽는다 (작업 118). 부품 파일은 조립품 파일과 같은 폴더에 둔다. 틈이 있는 곡면과 방향마다 배율이 다른 배치는 오류를 낸다.
- `julia --project=. bin/nuri.jl faces 파일.step`이 면 번호를 보여 준다. 열전도 `[[boundary]]`와 구조 `[[fixed]]`, `[[load]]`에 `faces = [3, 5]`를 쓴다.
- 구조는 굽은 면에도 고정, 힘, 압력을 준다. 예: `examples/solid3d/pressure_tube.toml`.
- 열전도와 구조는 STEP·STL의 모서리를 정확히 자른다 (`packages/NuriGrid3D/src/cut_quadrature.jl`을 같이 쓴다). 예: `examples/heat3d/plate_hole_step.toml`.
- 구조는 최대 응력을 형상 표면에서도 재고, 그 자리를 결과에 적는다. 구멍 뚫린 판에서 CalculiX보다 3~8 % 크다 (요소 2~5 mm, 구멍 반지름 8 mm).
- 구조의 기본 풀이기는 `MultifrontalLDLT`다. 14만 자유도를 약 9초에 분해한다 (작업 116).
- 구조는 최대 응력 근처의 요소를 스스로 나누며 다시 푼다 (`[mesh] stress_refinement`). 요소 크기가 자동이면 켜진다. 예: `examples/solid3d/plate_hole_pull.toml`.
- 이론 응력이 무한대인 자리 (둥글기가 없는 오목한 모서리, 완전히 고정한 면)는 둘레를 빼고 나머지의 최대 응력을 찾는다. 결과에 두 값을 모두 적는다. 예: `examples/solid3d/stepped_plate_pull.toml`.
- 유동은 STEP 형상의 안쪽 흐름을 푼다 (관, 매니폴드). `[[port]]`에 면 번호와 속도, 유량, 압력을 쓰고, `[[wall]]`에 움직이는 벽을 쓴다. 예: `examples/flow3d/pipe_tee.toml`. 코드: `internal_flow.jl`, `internal_flow_case.jl`.
- 내부 유동의 포트 면은 비스듬해도 된다 (`internal_slanted_port.jl`). `[[port]]`의 `time_profile`로 속도나 압력을 시간에 따라 바꾼다 (`NuriCore`의 `time_signals.jl`, `internal_transient.jl`). `[[report.forces]]`로 벽이 받는 힘과 토크를 낸다 (`internal_wall_force.jl`). 예: `examples/flow3d/pulsating_pipe.toml`.
- 가는 관과 큰 통이 같이 있으면 내부 유동을 옥트리로 푼다 (`[grid] type = "octree"`, `cells_across`). 균일 격자의 칸이 300만 개를 넘으면 저절로 고른다. 예: `examples/flow3d/pipe_tank.toml`. 코드: `internal_octree_levels.jl` (칸 크기), `internal_octree_grid.jl` (면과 이웃), `internal_octree_flow.jl` (풀이). 정상 흐름이면 속도가 급히 휘는 칸을 스스로 더 나눠 다시 푼다 (`flow_refinement`, `internal_octree_refinement.jl`). 비스듬한 포트도 된다.
- 정상 내부 유동의 온도를 푼다 (작업 125). `[fluid]`에 `conductivity`, `specific_heat`, `[[port]]`에 `temperature`, `[[heat]]`에 벽의 조건 (온도, 열유속, 대류)을 쓴다. 예: `examples/flow3d/heated_pipe.toml`. 코드: `internal_heat.jl` (풀이), `internal_heat_case.jl` (케이스), `krylov.jl` (GMRES). 난류에서도 풀린다 (작업 137b). 예: `examples/flow3d/turbulent_heated_pipe.toml`.
- 내부 유동과 고체의 열전도를 이어 푼다 (작업 126, 솔버 `conjugate_heat3d`). `[flow]`는 `flow3d`, `[solid]`는 `heat3d_steady`와 같은 표다. 닿는 면은 저절로 찾는다. 예: `examples/coupling3d/cooling_plate.toml`. 코드: `packages/NuriCoupling3D`, `packages/NuriHeat3D/src/surface_exchange.jl`.
- 1D 회로와 3D 부품 하나를 이은 정상 상태를 푼다 (작업 128, 솔버 `circuit_part3d`). `[circuit]`은 `system`, `[part.flow]`는 `flow3d`, `[part.solid]`는 `heat3d_steady`와 같은 표다. 회로에서 3D로 풀 자리는 `type = "external_part_tl"`로 적는다. 예: `examples/coupling3d/cooling_circuit.toml`. 코드: `circuit_part.jl` (번갈아 풀기, 1D 정상 상태), `circuit_part_case.jl` (케이스), NuriNetwork의 `thermal_liquid_external_part.jl` (1D 부품).
- 1D 회로와 3D 부품을 시간에 따라 푼다 (작업 135). 같은 솔버 `circuit_part3d`에 `[time]` (`end_time`, `step`)을 쓰면 켜진다. 펌프 신호는 회로의 신호 블록으로, 열은 `time_profile`로 바꾼다. `[output] history`가 시각마다의 값을 CSV로 쓴다. 예: `examples/coupling3d/cooling_circuit_pulse.toml`. 코드: `circuit_part_transient.jl` (1D와 3D를 번갈아 전진), `transient_heat.jl` (유체와 고체의 온도), `packages/NuriFlow3D/src/internal_heat_transient.jl` (칸이 저장하는 열, 유량마다의 흐름), `packages/NuriSystem/src/system_stepper.jl` (1D를 조금씩 풀기).
- 까닭을 모르는 자리에서 응력이 계속 커지면 "최대 응력을 믿을 수 없음"이라고 경고한다.
- 재료가 10 %보다 적게 든 요소의 응력은 재료가 많은 이웃 요소에서 잰다 (`stress_source_elements`, 작업 103j). 둥글기의 얇은 끝에서 최대 응력이 튀던 문제를 고쳤다.
- 자동 좌굴 확인은 하중의 30배까지만 찾는다 (`BUCKLING_SEARCH_LIMIT`, 작업 103k). 그 안에 없으면 분해 한 번으로 끝난다. 기하 강성은 형상 안에서만 적분한다.
- 자동 나누기와 직접 풀이가 빨라졌다 (작업 103l). STEP·STL의 안팎은 가장 가까운 점의 법선으로 정하고 (`surface_signs.jl`), 소거 순서는 좁은 띠에서 찾는다. 속도는 `benchmarks/compare/speed_3d.jl plate_auto`로 잰다. 남은 시간은 잘린 요소의 적분점 (약 30 %)과 풀이 (약 35 %)다.
- 열전도의 자동 격자는 안쪽과 표면의 칸 크기가 같다 (작업 102b). 표면만 잘게 나누면 온도 오차가 거의 줄지 않는다. 속도는 `benchmarks/compare/speed_3d.jl heat heat_auto`로 잰다. 더 빠르게 하려면 2차 요소와 다중 격자 전처리가 다음 후보다 (보고서 102b).

다음 작업 (이 순서를 추천한다):

1. **1D-3D 잇기 넓히기.** 층류의 정상 상태 (작업 128)와 시간 변화 (작업 135)가 끝났다. 남은 후보:
   - 3D 부품 여러 개. 시작할 곳: `circuit_part_case.jl`이 `[part]` 하나만 받는다. `advance_circuit_part!`도 부품 하나를 가정한다.
   - 온도에 따라 변하는 3D 물성 (물의 점성은 20 °C에서 40 °C로 가면 약 35 % 작아진다).
   - 유체의 관성: 유량이 빨리 변할 때의 압력. 지금은 `result.flow_change_rate` 주의만 적는다.
   - 난류: 내부 유동의 난류 모형은 작업 137로 끝났다 (정상 흐름, 균일 격자). 유체 온도와 고체의 열전도도 난류에서 풀린다 (작업 137b, `turbulent_heat.jl`). 1D 회로와 이은 부품도 정상 상태에서는 난류를 푼다 (작업 137d). 회로가 시간에 따라 변하면 (`[time]`) 아직 층류로만 푼다. 이으려면 유량마다 ν_t와 벽 막의 두께도 바꿔야 한다 (`with_flow`는 섞임을 그대로 둔다). 막는 곳: `turbulence_obstacle`의 `circuit`.
   - **난류의 남은 불합격:** `buoyantCavity`의 벽 열은 실험과 다르다 (k-ε +17 %, SST −14 %). 같은 모형의 OpenFOAM과는 맞는다 (보고서 137i). `hotRadiationRoom`은 끝까지 푼 기준과도 옆벽의 복사열이 −19 %다 (보고서 137n). 바람 속의 평판 (`turbulentFlatPlate`)은 마찰은 맞지만 정상 판정을 받지 못한다. 관-통-관은 압력 강하 −9.5 %로 한계 안이지만 정상 판정을 통과하지 못한다.
   - **벽 옆의 칸만 나누는 격자 (`[wall_refinement]`, 작업 260):** 매끈하게 굽은 벽에서 흐름이 떨어지는 자리에 쓴다. 균일 격자와 k-ε의 정상 흐름만 된다. 코드: `refined_levels.jl` (자료 구조), `refined_patches.jl` (자리 고르기), `refined_exchange.jl` (단계 사이의 값), `refined_momentum.jl` (단계 사이의 운동량), `refined_flow.jl` (풀이).
     다음 후보: (1) 관-통-관 (−9.5 %)의 통 옆벽을 나눠 본다. (2) 날개 (`airFoil2D`)의 저항 (−20 %)을 나눈 격자로 다시 잰다. (3) SST, 시간 변화를 넣는다. (4) 굽은 벽을 찾아 저절로 나눈다. 지금은 사용자가 표를 적어야 한다.
     온도 (작업 261, `refined_heat.jl`)와 부력, 복사 (작업 262, `refined_buoyancy.jl`)도 풀린다. 모든 단계의 칸을 온도 식 하나에 모은다. 고체와 잇기는 아직 없다. 나눌 때 `layer_cells`는 기본값 4를 쓰고, 알고 싶은 벽은 끝까지 나눈다 (보고서 261의 "조심할 것").
     `hotRadiationRoom`은 끝까지 푼 기준과도 옆벽이 맞지 않는다 (−19 %). 상자 윗면의 대류 열과 천장 가운데의 대류 열이 기준과 다르다. 시험해 보고 버린 식은 보고서 137n에 있다. OpenFOAM을 기준으로 쓸 때는 온도뿐 아니라 난류 에너지의 평균도 정해졌는지 본다.
   - **난류가 필요한 튜토리얼의 다음 순서:** 시간 변화, 부력, 도는 유입, 다공질, 기체의 복사는 끝났다 (137e~137h). 도는 영역의 혼합기는 작업 195i로 끝났다. 날개 (`airFoil2D`)는 195j에서 맞았다. 남은 불합격 하나 (`hotRadiationRoom`)는 보고서 137n에 적었다. 표: `docs/openfoam-tutorials.md`.
   - **벽 옆의 다음 후보:** (1) `wall_law_share`를 k-ε에도 쓴다. 지금은 SST에서만 쓴다 (`law_speed`). 관, 비스듬한 관, 튜토리얼의 검증 값을 모두 다시 재야 한다. `airFoil2D`의 저항 (−20 %)과 k-ε의 평판에 도움이 될 수 있다. (2) SST는 흐름이 벽에서 떨어지는 문제에 바로 쓰지 않는다. 계단 (`backwardFacingStep2D`)에서는 k-ε보다 나빴다 (다시 붙는 자리 −14 %). 두 층 모형과 부력이 만드는 난류는 시험했고 넣지 않았다 (보고서 137i). 되풀이하지 않는다.
   - 내부 유동의 부력에는 난류 에너지 식의 부력 항, 옥트리, 1D 회로, 고체와 잇기가 없다.
2. **제트의 남은 오차 줄이기.** 지름에 칸 12~16개이면 Re 100에서 −1 %, Re 300에서 −2 % 안팎이 남고, 칸을 줄여도 천천히 준다 (보고서 133). 벽 마찰은 고쳤으므로 다음 후보는 대류 식과 통 입구의 모서리다. 급하지 않다.

주의점:

- NuriGeometry, NuriHeat3D, NuriSolid3D, NuriFlow3D를 고친 뒤 처음 켤 때 20~80초가 든다. 번역한 코드를 저장하기 때문이다 (`precompile_workload.jl`, 작업 124). 코드를 자주 고칠 때는 `julia --pkgimages=no`로 켠다. 그러면 저장을 건너뛰어 5초쯤 든다.
- 내부 유동의 온도: 중심이 벽 속인 칸은 옆 칸에 합쳐 푼다 (`owners`). 따로 풀면 온도가 튄다. 온도는 들어오는 온도를 0으로 옮겨 푼다. 옮기지 않으면 온도가 고른 경우에 GMRES가 끝나지 않는다.
- `fit_weights`는 벽 힘과 벽 열유속이 같이 쓴다. 고치면 `bench_flow3d_internal.jl`과 `bench_flow3d_heat.jl` (약 2분 30초)을 모두 돌린다.
- 유체와 고체를 이을 때 열은 유체의 벽 조각에서 고체로 그대로 넣는다 (`SurfaceExchange`). 고체 쪽 적분점에서 열유속을 읽는 방식으로 바꾸면 두 격자의 넓이가 달라 열이 맞지 않는다.
- 1D-3D 잇기에서 회로에는 값과 기울기를 함께 준다 (`set_external_part!`). 값만 주면 여러 번 되풀이하거나 발산할 수 있다. 열이 회로에서 나갈 곳이 없으면 정상 상태가 없어 오류를 낸다.
- 회로의 `heat_slope`는 3D 열 풀이를 한 번 더 해서 구한다. 3D의 모든 경계가 열유속이면 기울기는 0이라 풀지 않는다 (`depends_on_inlet`).
- 벽 옆 면의 점성 항은 간격이 다른 세 점의 2계 미분이다 (`diffusion_scale`, 작업 133). 벽 쪽 항만 1/θ로 키우고 전체를 2/(θ₋+θ₊)로 키우지 않으면 마찰이 작아져 굵은 칸에서 압력 강하가 모자란다.
- 내부 유동의 오차는 이제 형상을 다각형으로 읽는 오차 (자동 설정에서 약 0.1 %)와 비슷하다. 수렴 차수를 잴 때는 `step_tolerance`를 줄이고, 지름의 칸 수를 홀수로 고른다 (축이 칸 가운데에 놓여 오차가 크다). 도는 벽이나 굽은 벽의 마찰이 틀리면 이론 속도를 넣고 읽어 봐서, 속도가 틀린지 읽는 식 (`fit_slope`)이 틀린지 먼저 나눈다 (작업 133).
- 내부 유동에서 한 면만 열린 칸은 막는다 (`close_dead_ends!`, 옥트리는 `dead_end_faces`). 벽이 격자 면에 접하는 자리에서 생기고, 그대로 두면 압력이 단계마다 커져 발산한다 (작업 128).
- 시간에 따라 풀 때 부품의 열은 3D만 저장한다. 1D 부품에는 부피의 1 %만 남긴다 (`CIRCUIT_VOLUME_SHARE`). 둘 다 저장하면 회로가 데워지는 빠르기가 틀린다.
- 3D 풀이는 관을 포트 바깥으로 몇 칸 잇는다. 그 칸이 열을 저장하면 부피가 20 %쯤 커진다. `heat_cell_volumes`가 뺀다.
- `SystemStepper`는 시각을 넘어서 사건 (꺾임)을 찾는다. 시각 0의 정상 상태는 신호를 시각 0에 멈춰서 구한다 (`frozen_time_s`).
- 1D 탱크의 입구로 열이 전도된다 (k A/D). 열을 버리지 않는 회로의 이론값과 비교할 때는 탱크의 넓이를 아주 작게 한다.
- 시간에 따라 푸는 온도의 격자 오차를 잴 때는 시간 간격을 충분히 줄인다. 벽 온도가 갑자기 바뀐 직후에는 시간 간격의 오차가 더 커서 차수가 틀리게 나온다.
- 번갈아 풀기만 하면 고체의 열저항이 클 때 발산할 수 있다. 그래서 GMRES로 푼다 (`solve_conjugate_heat`).
- NuriFlow3D나 NuriHeat3D를 고치면 NuriCoupling3D의 시험과 `benchmarks/bench_conjugate_heat3d.jl` (약 1분 45초), `benchmarks/bench_circuit_part3d.jl` (약 5분), `benchmarks/bench_circuit_transient3d.jl` (스레드 3개로 약 10분, 다른 계산과 함께이면 20분 넘게)도 돌린다. NuriSystem의 사건 풀이 (`simulate_events.jl`)를 고쳐도 마지막 것을 돌린다. NuriNetwork의 열액체를 고쳐도 NuriCoupling3D의 시험을 돌린다.
- 새 패키지를 만들면 루트 `Project.toml`을 고친 뒤 `Pkg.offline(true); Pkg.resolve()`로 `Manifest.toml`을 고친다.
- 함수를 담은 NamedTuple을 여러 단계로 넘기지 않는다. Julia가 번역하는 데 20초 넘게 쓴 적이 있다. 구조체와 보통 함수를 쓴다 (`UniformLookup`, `LevelLookup`).
- CAD에서 형상을 고쳐 다시 내보내면 면 번호가 바뀔 수 있다. 파일에 면 이름이 있으면 `faces = ["이름"]`을 쓴다.
- 구조의 형상 밖 가중치 α 기본값은 10⁻⁴이다 (작업 111). 10⁻⁶으로 되돌리면 굽은 면 압력에서 큰 변형 자동 판단이 잘못 켜진다.
- STEP 경로는 `nuri.jl`을 실행한 폴더 기준이다 (케이스 파일 기준이 아니다).
- 구조 defeaturing은 STEP 파일을 여러 번 다시 읽는다. 결과를 저장해 두지 않는다. 큰 파일이면 느리다.
- 시험 파일을 다시 만드는 명령은 `benchmarks/opencascade/step_reference.py` 첫머리에 있다. `cadquery-ocp`는 7.9.3.1.1을 쓴다 (8.0은 `TColgp`가 없다).
- OpenCASCADE 값도 틀릴 때가 있다 (타원 기둥 넓이, 한 공개 파일의 부피). 다르면 해석해나 다른 CAD로 내보낸 같은 부품과 비교한다.
- 잘린 요소의 적분은 두 깊이를 섞는다 (`add_shape_part!`). 두 부피가 1 %보다 많이 다르면 섞으면 안 된다. 부피가 음수가 되어 특징 영향 추정이 틀린다.
- CalculiX 구조 기준값을 다시 만드는 방법은 `benchmarks/calculix/solid3d_plate_hole/README.md`에 있다.
- 시험을 여러 개 같이 돌릴 때 Julia를 4개 넘게 켜지 않는다. 메모리 15 GB에서 하나가 죽은 적이 있다.
- 섞인 격자에서 요소 크기는 `mesh.element_size_m`이 아니라 `element_size(mesh, element)`다. 강성을 분해할 때는 `factorize_stiffness`가 아니라 `factorize_system`을 쓴다.
- 요소가 STEP 다각형의 변보다 작아지면 꼭짓점의 가짜 응력을 본다. 요소를 나눌 때는 STEP 허용 오차 비율 1e-5를 쓴다 (`REFINED_STEP_TOLERANCE_RATIO`).
- 최대 응력에서 뺀 자리는 `StressExclusion`이다. 자리를 빼면 처음 격자에서 다시 나눈다. 그대로 이어서 나누면 뺀 자리의 작은 요소 때문에 자유도 한도에 걸린다.
- 법선 방향만 잡은 고정 면 (대칭면)은 빼면 안 된다. 진짜 최대 응력이 그 가장자리에 있을 수 있다 (`restrains_tangent`).
- Gmsh로 STEP을 만들 때 좌표를 mm로 쓴다. Gmsh는 단위를 mm로 적는다. `Dilate`로 키우면 모든 면이 스플라인이 되므로 좌표에 배율을 곱한다.
- 내부 유동의 압력 포트는 격자 끝이 아니라 포트 면의 평균 압력을 맞춘다 (`match_port_pressures!`). 격자 끝에 바로 주면 유량 배분이 틀린다.
- 내부 유동에서 벽까지의 거리에 하한을 크게 두지 않는다 (`cut_faces`). 마찰이 작아져서 칸을 줄여도 압력 강하 오차가 남는다.
- 내부 유동의 유량은 면의 열린 부분에서 평균한 속도로 센다 (`face_flux!`). 벽 속 면에는 벽의 속도를 넣어 둔다 (`fill_wall_velocity!`). 옥트리에도 둘 다 있다. 빼면 도는 원통의 토크가 3~6 % 작아진다 (작업 119).
- 도는 벽의 마찰은 벽과 함께 도는 강체의 속도를 뺀 뒤 기울기를 구한다 (`wall_patch`). 안 빼면 안쪽 원통의 토크가 37 % 작다.
- 벽 힘의 최소 제곱에서 `CUBIC_PENALTY`를 줄이면 정상 흐름의 마찰력이 커지고, 키우면 맥동 흐름의 마찰력이 늦어진다. 고치면 I1, I4, I5를 모두 다시 돌린다.
- 내부 유동의 옥트리에서 크기가 다른 칸의 값은 `InterpolatedValue`로 읽는다. 압력 풀이는 간단한 두 점 기울기를 쓰고, 운동량은 보간한 압력을 쓴다. 정상 해에서는 압력 보정이 0이라 두 점 기울기의 오차가 남지 않는다. 식을 고치면 "모든 칸이 같은 크기이면 균일 격자와 같다" 시험을 먼저 돌린다.
- 옥트리의 칸을 손으로 만들 때는 포트 둘레의 칸을 모두 같은 크기로 둔다. 다르면 오류를 낸다.
- 내부 유동의 제트 (Re 100 이상)는 폭에 칸 12개 이상을 쓴다. 8개이면 Re 300의 압력 강하가 3.6 % 작다 (작업 133). 식을 고치면 `bench_flow3d_internal.jl`의 I7, I9에 적어 둔 균일 격자 값도 다시 구한다. 풀이 식을 고치면 `benchmarks/long_flow3d_pipe_tank.jl`도 돌린다 (약 20분).
- 벽 힘을 압력 강하 × 넓이와 비교할 때는 두 포트의 속도 분포가 같은지 본다. 다르면 포트의 운동량을 넣는다.
- 옥트리의 벽 힘은 조각마다 점이 넉넉한 크기의 칸을 고른다 (`best_fit`). 조각과 같은 크기의 칸만 쓰면 칸 크기가 바뀌는 자리에서 압력을 작게 읽는다 (작업 122).
- 내부 유동 벤치마크 (`bench_flow3d_internal.jl`)는 스레드 1개로 약 4~5분이다.
- 내부 유동의 정상 풀이는 중간 상태가 실제 시간의 흐름이 아니다 (`steady_acceleration.jl`). 과도 응답이 필요하면 `run_internal_transient!`을 쓰거나 `accelerate=false, cfl=0.5`로 부른다.
- **OpenFOAM 기준값은 Ubuntu 24.04의 `openfoam` 1912 (apt)로 만든다** (`WM_PROJECT_DIR=/usr/share/openfoam`, `controlDict`에 `functions`를 쓰면 멈춘다). conda-forge의 2412는 simpleFoam, pisoFoam, interFoam의 점성 힘이 틀리다. 층류 관의 압력 기울기가 이론의 1.252배였고, Ubuntu 1912와 conda icoFoam은 1.004배다. 새 설치본은 먼저 층류 관으로 확인한다 (`turbulent_pipe_tank.py <폴더> 100 1 pipe`). 앞 작업의 기준값 가운데 구 Re 100 (1.1023 → 1.1003)과 물기둥 붕괴 (0.3 %)는 다시 풀어 판정이 그대로다 (보고서 137).
- 내부 유동의 난류 (작업 137): 벽에 잘린 면의 열린 넓이 (`measure_cut_faces!`)와 유량을 넓이에 맞게 나누는 식 (`flux_shares`)이 정확도의 열쇠다. 이 식들이나 `mix_pockets!`, `wall_balance`를 고치면 `long_flow3d_turbulence.jl`의 비스듬한 관 16칸을 끝까지 푼다 (약 15분). 10칸에서 맞던 식이 16칸에서 발산한 적이 있다.
- 난류의 OpenFOAM 기준값을 만들면 **난류가 살아 있는지 먼저 본다** (k의 크기, 관 마찰 식). `TJunction`의 처음 ε은 난류를 없애고, 칸이 가늘면 다시 살아나지 않는다. 관 마찰이 절반까지 줄어도 풀이는 조용히 끝난다 (작업 137c).
- 앞끝이 칸보다 가는 몸 (날개)의 힘은 벽에서 재지 않는다. `[[report.forces]]`에 `box_lower`, `box_upper`를 적어 운동량으로 잰다. 벽에서 재면 저항이 2배로 나온다 (작업 195i).
- **날개 (`airFoil2D`)의 남은 차이:** 합격이지만 저항이 20 % 작고 양력이 4.4 % 크다. 다음에 볼 것: 칸 128개, 벽 옆의 두 층 모형 (작업 195j).
- **QUICK과 얇은 층:** 칸 두세 개보다 얇은 느린 층의 옆에서 QUICK은 전체 압력을 유입보다 10~15 % 키운다. 난류의 자동 선택은 아직 QUICK이다. `bounded_quick`으로 다른 난류 벤치마크를 다시 풀어 보고, 모두 나아지면 난류의 자동 선택으로 바꾼다.
- 정상 난류를 가는 칸으로 풀 때는 거친 칸의 답에서 시작한다 (`start_from!`). 케이스 파일의 키로 만드는 것이 다음 후보다. 2D 흐름은 형상의 두께가 칸 크기와 같아야 하므로 거친 형상을 따로 만들어야 한다 (작업 195i).
- OpenFOAM의 정상 풀이는 잔차가 작아도 덜 풀린 때가 있다. 비교할 값이 멈췄는지 보고, 거친 칸의 답 (`mapFields`)에서도 시작해 두 풀이가 만나는지 본다. 혼합기의 토크는 10,500번 뒤에도 18 % 컸다 (작업 195i).
- 도는 영역에는 표준 k-ε을 쓴다. Realizable k-ε은 회전 좌표에서 난류 점성이 너무 작다 (작업 195i).
- `advance_wall_energy!`를 고치면 `long_openfoam_turbulent.jl pitz cavity`와 `long_flow3d_turbulence.jl tank`를 돌린다. 흐름이 벽에서 떨어지는 문제가 이 식에 가장 민감하다.
- 자유도 10만이 넘는 구조 해석을 넷 이상 같이 돌리지 않는다. 메모리 (하나에 약 3 GB)가 모자랄 수 있다.
- 구조와 유동은 스레드를 쓴다. `julia -t auto --project=. bin/nuri.jl run 케이스`로 켠다. 안 켜면 답은 같고 더 느리다.
- 구조의 `StressExclusion`은 안에 사전을 고쳐 쓰므로 여러 스레드에서 함께 부르면 안 된다. 거리 계산 (`signed_distance`)은 함께 불러도 된다.
- 희소 행렬 덧셈 (`A + B`)은 값이 0인 자리를 지운다. 강성 행렬에 쓰면 한 절점의 세 성분이 다른 자리를 갖게 되어 분해가 느려진다 (`column_groups`).

#### 구조 기본 예제 이어서 하기 (작업 196 다음, 2026-12-24)

목표 (사용자): 다른 구조 해석 툴의 기본 예제를 Nuri가 모두 푼다. 예제마다의 상태와 만들 순서는 [`structural-tutorials.md`](structural-tutorials.md)에 있다.

- 지금: 64개 모두 맞음 (`crossed_tubes`는 힘을 원본의 10분의 1로 줄여 비교했다). 보고서 `reports/196-structural-tutorials.md`, `reports/197-heat-radiation.md`, `reports/197b-heat-stress.md`, `reports/197c-plasticity.md`, `reports/197d-cavity-radiation.md`, `reports/197e-moving-contact.md`, `reports/197f-rotating-modes.md`, `reports/197g-section-forces.md`, `reports/197h-last-solid-tutorials.md`, `reports/197i-frames.md`, `reports/197j-shells.md`.
- 복사열은 `NuriHeat3D/src/radiation.jl`이다. 뉴턴 방법으로 풀고, 쌍대 해는 푼 온도의 기울기를 쓴다. 유체와 이은 고체 (`SurfaceExchange`)의 복사는 아직 없다.
- 면끼리 주고받는 복사는 `NuriHeat3D/src/cavity_radiation.jl`이다. 표면을 조각 (많아야 2000개)으로 나누고, 조각끼리 보는 비율을 재고, 되비친 열까지 푼다. 접선이 대칭이 아니라서 GMRES를 쓴다. 아직 안 되는 것: 공동과 함께 쓰는 목표 기준 세분화와 작은 특징 지우기, 흐르면서 데워지는 공기, 거울처럼 비추는 면.
- 새 키: `[body] rotation_speed` (원심력), `components = ["normal"]`, `torque`, `edge`, `point`, `[temperature]`, `[[point]]`, `buckling_mode_count`, `[mesh] fictitious_weight`. 코드: `body_loads.jl`, `edge_quadrature.jl`, `point_values.jl`.
- 새 예제를 더하는 법:
  1. `benchmarks/calculix/structural_tutorials/run_references.py`에 `@case` 함수를 더하고 돌린다.
  2. 나온 값을 `references.toml`에 옮긴다.
  3. `examples/structural_tutorials/이름.toml`을 쓰고 `benchmarks/structural_tutorials.jl`의 `TOLERANCES`에 더한다.
- 재료가 다른 부품의 열전도는 `NuriHeat3D/src/heat_assembly.jl` (이음의 식)과 `heat_assembly_case.jl` (케이스)이다. 맞닿은 면은 `NuriGrid3D/src/touching_region.jl`이 찾는다. 아직 안 되는 것: 결과의 3D 그림, 관심 값 (`[goal]`), 작은 특징 지우기.
- 열응력은 `NuriSolid3D/src/heat_case.jl`이다. NuriSolid3D는 NuriHeat3D를 모르고, 등록된 솔버를 `NuriCore.temperature_field`로 부른다. 그래서 스크립트에서 쓸 때는 `using NuriHeat3D`도 해야 한다.
- 소성은 `NuriSolid3D/src/plasticity.jl` (재료), `plastic_solve.jl` (하중 단계, 평균 응력), `positive_quadrature.jl` (적분점)이다. 적분점마다의 이력은 저장한 변위 (`PlasticHistory`)를 다시 따라가서 얻는다. 접촉이 있는 조립품의 소성은 `plastic_contact.jl`이다 (작업 241). 아직 안 되는 것: 이동 경화. 속도가 CalculiX의 약 4분의 1이다. 시간의 대부분은 요소의 조립이다.
- 크게 움직이는 접촉은 `NuriSolid3D/src/moving_contact.jl` (찾기, 식, 풀이)과 `cut_ties.jl` (잘린 요소를 이웃에 묶기)이다. 케이스에서는 `[analysis] geometric_nonlinearity`로 켠다. 자동이면 `contact_case.jl`의 `solve_assembly!`가 정한다. 아직 안 되는 것: 마찰, 볼트, 자기 자신과의 접촉, 조립품의 진동에서 쓰기.
- 부품 하나의 큰 변형 (`solve_large_deformation`)은 아직 옛 접선 강성을 쓴다. `assemble_after_change`로 바꾸면 얇은 부품의 반복이 줄어들 것이다 (접촉 풀이에서 31번 → 14번). 아직 해 보지 않았다.
- 도는 물체의 진동은 `NuriSolid3D/src/rotating_modes.jl`이다. `solid3d_modal`에 `[body] rotation_speed`를 적으면 원심 연화와 코리올리 힘을 넣는다. 아직 안 되는 것: 조립품, 흔들리는 하중의 응답, 돌지 않는 베어링.
- CalculiX로 도는 물체의 기준을 만들 때는 스레드 1개로 돌린다 (`OMP_NUM_THREADS=1`). 4개로 돌리면 값이 돌릴 때마다 다르다.
- 단면에 걸리는 힘은 `NuriSolid3D/src/section_forces.jl`이다. 응력을 적분하지 않고, 평면이 지나는 요소의 평형식에서 구한다. 요소에 걸리는 새 하중을 만들면 `AppliedLoads`에 넣어야 한다. 넣지 않으면 그 하중이 걸린 요소를 자를 때 힘이 틀린다. 아직 안 되는 것: 진동 해석의 단면, 화면에서 정하기.
- FreeCAD가 주는 단면 예제의 `.inp`는 단면 양쪽의 요소를 모두 넣어서 힘이 0으로 나온다. 한쪽만 넣는다.
- 막대는 `NuriThin3D`다 (케이스 솔버 `thin3d_static`). 입력은 점의 번호로 그린 두께 없는 선이다. `beam_section.jl` (단면), `beam_element.jl` (요소), `thin_mesh.jl` (나누기), `thin_solve.jl` (풀이), `beam_results.jl` (막대의 힘, 좌굴 확인). 결과표와 판정은 `NuriOperations/src/thin_results.jl`이다. 아직 안 되는 것: 큰 변형, 진동, 뼈대 전체의 좌굴, I 단면, 화면의 그림.
- 껍질도 `NuriThin3D`다. `shell_element.jl` (요소), `shell_section.jl` (층, 한쪽으로만 버티는 재료), `shell_mesh.jl` (사각형과 관을 나누기), `thin_contact.jl` (접촉), `shell_results.jl` (응력), `reinforcement.jl` (철근). 아직 안 되는 것: 큰 변형, 진동, 좌굴, 소성, 마찰, 많이 미끄러지는 접촉, 화면의 그림.
- 다음 후보: (1) 얇은 CAD 부품에서 두께의 가운데 면을 자동으로 만들기 (지금은 점 번호로 그린 사각형과 관만 된다). (2) 껍질의 진동과 좌굴. (3) 껍질의 큰 변형. (4) 주름진 막의 되풀이 줄이기.
- 알려진 문제: `[goal]`이 없어도 작은 특징을 찾는다. 상자가 크고 칸이 작으면 찾는 점이 너무 많다는 오류로 멈춘다 (`sample grid would have ...`). `[defeaturing] mode = "off"`를 적으면 된다.
- 화면 (NuriScreen)에는 복사열의 새 키가 아직 없다. 케이스 파일과 조작에서만 쓴다. 소성은 화면에서 푼다 (작업 225).

주의점:

- 요소보다 아주 얇은 판은 빈 자리의 가상 강성 (α = 1e-4) 때문에 뻣뻣해진다. 몫이 1 %를 넘으면 `mesh.fictitious_stiffness`로 알린다. `fictitious_weight = 1e-6`으로 줄이면 맞는다.
- 요소 하나가 웹과 플랜지를 함께 덮으면 I 단면 보가 비틀림에 뻣뻣해진다 (요소 50 mm에서 +30 %). 요소를 웹의 두께에 가깝게 줄여야 한다. 근본 해결은 껍질 요소나 그 자리만 나누기다.
- 구멍의 핀 (`components = ["normal"]`)은 CAD 곡면의 정확한 법선을 쓴다. 삼각형의 법선을 쓰면 회전이 막혀 4.6배 뻣뻣해진다.

#### 구조 이어서 하기 (작업 103l 다음, 2026-12-23)

먼저 읽을 것: `docs/reports/103i-solid3d-loaded-harmonic.md`, `docs/reports/103h-solid3d-bolt-preload.md`, `docs/reports/103g-solid3d-assembly-vibration.md`, `docs/reports/103f-solid3d-friction.md`, `docs/reports/103e-solid3d-harmonic.md`, `docs/reports/103d-solid3d-contact.md`, `docs/reports/103c-solid3d-modal.md`, `docs/reports/116-solid-solve-cost.md`.

지금 되는 것:

- 케이스 솔버 `solid3d_modal`이 고유 진동수, 방향마다 유효 질량 비율, 모드 모양 (VTK)을 낸다. 예: `examples/solid3d/plate_hole_vibration.toml`.
- 하중이 있으면 하중을 받은 상태의 진동수를 구한다 (`[analysis] load_stress`). 고정이 없으면 강체 모드를 따로 센다.
- 요소 크기를 1.5배로 한 해와 비교해 진동수의 오차를 어림하고, 크면 요소를 줄인다.
- 도는 물체의 진동수도 구한다 (`[body] rotation_speed`, 부품 하나만).
- 진동 코드: `modal.jl` (질량, 풀이), `rotating_modes.jl` (도는 물체), `eigen_solver.jl` (고윳값), `modal_case.jl` (케이스).
- 케이스 솔버 `solid3d_harmonic`이 흔들리는 하중이나 바닥 진동의 변위와 응력을 진동수마다 낸다. 예: `examples/solid3d/plate_hole_shake.toml`. 코드: `harmonic.jl` (모드를 더함), `harmonic_case.jl` (케이스).
- 요소 크기 자동 확인은 진동, 응답, 접촉 케이스가 함께 쓴다 (`size_check.jl`의 `solve_with_size_check`).
- 케이스 솔버 `solid3d_contact`가 여러 부품의 접촉 (떨어질 수 있음)과 붙임을 푼다. STEP 조립품의 입체마다 부품 하나를 만든다. 예: `examples/solid3d/press_fit.toml`.
- 접촉에 쿨롱 마찰을 넣을 수 있다 (`type = "friction"`, `friction_coefficient`). 미끄러지는 넓이와 길이를 내고, 마찰이 버티지 못하면 경고한다. 예: `examples/solid3d/press_fit_push.toml`.
- `solid3d_modal`과 `solid3d_harmonic`이 조립품을 푼다 (`[[part]]`, `[[contact]]`, `[[bolt]]`가 있거나 STEP에 입체가 여럿이면). 코드: `assembly.jl`의 `SolidAssembly`. 부품 하나와 조립품을 같은 함수 (`system_problems`, `free_stiffness`, `assemble_mass`)로 다룬다. 예: `examples/solid3d/press_fit_vibration.toml`.
- 볼트를 정한 힘으로 조인 뒤 하중을 준다 (`[[bolt]]`). 하중을 차례로 바꿀 수 있고 (`[analysis] load_factors`), 되돌리면 마찰력이 남는다. 코드: `bolt.jl` (축과 자를 자리), `contact.jl`의 `solve_contact_history`. 예: `examples/solid3d/bolted_plates.toml`.
- `solid3d_harmonic`에서 `[[load]]`나 `[body]`에 `steady = true`를 적으면 일정한 하중이다. 그 하중을 받은 상태에서 흔들고, 흔들리는 몫을 낸다. 두 하중의 응력을 합친 값은 `stress_check.combined`에 있다 (작업 193, `combined_stress.jl`). 예: `examples/solid3d/plate_hole_pushed_shake.toml`.
- `solid3d_harmonic`이 볼트로 조이거나 눌러 이은 조립품을 흔든다. 흔들림이 이음을 떼거나 미끄러뜨릴 만큼 크면 경고한다 (`overloaded_contact_share`). 부품마다의 최대 응력은 `parts` (`PartVibration`)에 있다 (작업 195). 예: `examples/solid3d/bolted_plates_shake.toml`.
- 적지 않은 맞닿은 쌍은 자동으로 붙이고 알린다. 부품이 빠져나가면 경고한다.
- 접촉 코드: `contact.jl` (찾기, 풀이), `contact_case.jl` (케이스), NuriGeometry의 `exact_surface_plane` (CAD 곡면의 점과 법선).

다음 작업 (이 순서를 추천한다):

1. **접촉 자리의 요소만 자동으로 나누기.** 지금은 요소 크기가 부품 전체에서 고르다. 볼트 머리 둘레의 응력을 믿을 만하게 구하려면 필요하다.
2. **마찰 없는 접촉에서 하중이 만든 응력의 효과.** 붙임과 마찰은 된다 (작업 199, 보고서 199). 마찰 없는 접촉은 압력이 면을 따라 도는 항 (면의 기울기와 곡률)을 더해야 한다.

주의점:

- 공진에서는 고유 진동수가 0.03 %만 달라도 복소 변위가 약 1.6 % 바뀐다 (감쇠비 0.02). 다른 코드와 비교할 때는 크기 |u|도 함께 본다.
- 응답의 하중은 흔들리는 크기다. `[body] gravity`도 `steady = true`가 없으면 흔들린다고 본다.
- 재료가 적은 요소는 변위는 맞지만 기울기 (응력)는 믿을 수 없다. 응력을 새로 재는 코드를 쓰면 `element_stress_peaks`를 거친다.
- 질량은 형상 안에만 준다. 형상 밖 가상 영역에 질량을 주면 가짜 모드가 생길 수 있다.
- 기하 강성 K_σ도 형상 안에서만 적분한다 (`shape_integral`). 가상 영역을 넣으면 부품 밖의 빈 자리만 좌굴하는 모드가 수십 개 생긴다. 두꺼운 부품의 좌굴은 `max_load_factor`를 정해서 찾는다.
- CalculiX의 압력 하중 (`*DLOAD`)은 큰 변형에서 면을 따라 방향이 돈다. Nuri의 하중은 방향이 변하지 않는다. 비교할 때는 절점 힘 (`*CLOAD`)을 쓴다.
- 접촉 압력 p = ε × 파고든 깊이다. 표면 위치가 0.5 µm만 틀려도 강철에서 압력이 수백 MPa 흔들린다. 그래서 STEP은 삼각형이 아니라 CAD 곡면에서 틈을 잰다. STL 곡면에는 이 방법이 없다.
- 벌칙 강성의 계수는 접촉 20, 붙임 1000이다 (`CONTACT_PENALTY_FACTORS`). 접촉에서 키우면 경계 근처의 압력이 흔들리고, 줄이면 더 파고든다.
- 접촉의 적분점은 접촉면에서 요소가 작은 쪽에 놓는다. 큰 쪽에 놓으면 작은 요소가 덜 이어져 진동수가 0.8 %까지 낮아졌다.
- 볼트의 해는 탄성 변위 v다. 조인 쪽의 진짜 변위는 v − δ × 축이다. δ는 볼트가 다른 부품이나 고정 면과 만나는 자리의 식에만 들어가므로 (`ContactRows.shifts`) 볼트의 요소는 바뀌지 않는다.
- 마찰은 한도 τ = μp를 고정하고 푼 뒤 한도를 바꾸는 것을 되풀이한다 (보통 4번 안팎). 한도를 고정하면 접선 강성이 대칭이고 에너지가 아래로 볼록해서 지금의 풀이기와 걸음 찾기를 그대로 쓴다.
- 0이 아닌 자리가 같은 행렬을 여러 번 분해하면 `elimination_plan`을 한 번 만들어 `factorize_stiffness`에 준다. 소거 순서 찾기가 분해 시간의 절반까지 든다.
- 요소의 적분점은 `box_gauss`로 정한다 (구조 3, 열전도 2). 굽은 조각이 있는 칸은 자식 칸에서 형상 표현을 다시 뽑는다. 이어 쓰면 구멍에 닿기만 하는 칸이 걸친 칸이 되어 응력이 바뀐다 (보고서 250).
- `element_force_and_tangent`에 재료를 함수로 줄 때 접선 D는 대칭이어야 한다. 강성의 반만 셈한다.
- 오른쪽 변이 여러 개면 `solve_factored`에 행렬로 한 번에 준다. 스레드마다 따로 풀면 BLAS 스레드와 서로 막아 아주 느려진다.

#### 충돌 해석 이어서 하기 (작업 134 다음, 2026-12-23)

먼저 읽을 것: `docs/crash.md` (설치, 케이스 표, 라이선스), `docs/reports/131-crash-step-parts.md`, `docs/reports/132-crash-assembly.md`, `docs/reports/134-crash-spot-welds.md`.

- 지금 되는 것: 각관이나 STEP 부품 여러 개가 벽이나 서로에게 부딪히는 문제. 얇은 판은 셸, 두꺼운 부품은 솔리드다. 맞닿은 부품은 붙이거나 점 용접으로 잇는다. 예제는 `examples/crash3d/`에 일곱 개 있다. 코드: `packages/NuriCrash/`.
- 코드가 흐르는 순서: `case_solver.jl` (케이스 표) → `step_assembly.jl` (부품마다의 표) → `step_part.jl` (자동 설정) → `thin_wall.jl` (판 찾기) → `gmsh_mesh.jl` (격자) → `part_ties.jl` (맞닿은 부품 찾기), `spot_welds.jl` (점 용접) → `wall_impact.jl` (문제) → `opencourant_*.jl` (입력, 실행, 읽기) → `crash_result.jl` (검사).
- 클라우드 준비:
  1. GitHub 릴리스의 `OpenCourant_linux64.zip`을 저장소 밖에 풀고, `exec/*`에 실행 권한을 주고, `NURI_OPENCOURANT_PATH`를 정한다. opencourant.org는 막힐 수 있다.
  2. `apt-get install gmsh`. pip의 gmsh는 libGLU가 없어 돌지 않는다.
- OpenCourant, hm_reader, h3d, Gmsh 파일과 OpenCourant의 시험 모델을 저장소에 넣지 않는다.
- 요소는 접힘 하나 (1.966 t^(1/3) b^(2/3))에 12개를 쓴다. 7개면 힘이 19 % 크게 나온다.
- 셸의 앞 끝에 처음 휨을 넣는다. 휨이 없으면 각관의 접히는 모양이 달라져 힘이 약 50 % 크다.
- Gmsh 4.12.1의 사각형용 방법 8은 각관에서 죽는다. 방법 6으로 삼각형을 만들고 합친다.
- 접촉 카드의 Inacti는 6이다. 0이면 고르지 않은 격자에서 처음에 없던 에너지가 14 % 생겼다.
- 카드의 칸 형식은 배포의 `hm_cfg_files/config/CFG/radioss*/`에 있다.
- 솔리드끼리의 접촉은 TYPE24다. TYPE7은 빠른 충돌에서 시간 간격이 0에 가까워진다. 셸이 낀 쌍은 TYPE7이다.
- 붙은 절점은 그 쌍의 접촉에서 뺀다. 빼지 않으면 솔버가 오류 611로 멈추거나 시간 간격이 줄어든다.
- 솔리드끼리 부딪히는 부품만 Ismstr = 2와 `/DT/BRICK/CST`를 쓴다. 큰 변형 식 (Ismstr = 4)은 눌린 사면체 하나 때문에 멈춘다. Ismstr = 2는 벽 문제에서 8 % 많이 짧아지므로 다른 곳에는 쓰지 않는다. Itetra10 = 3과 1000은 시험했고 쓸 수 없었다.
- 붙인 절점에는 벽의 구속을 걸 수 없다. 처음부터 벽에 닿은 절점은 붙이지 않는다 (`find_tie`). TYPE2의 Spotflag 28 (벌칙)은 시험한 겹친 판에서 너무 뻣뻣했다.
- 점 용접은 스프링 보 (TYPE13) 하나와 양 끝의 TYPE2 (Spotflag 1)다. 절점을 두 판의 가운데 면에 새로 놓으므로 격자와 맞지 않아도 된다.
- 남은 문제 (작업 134까지):
  1. 솔리드끼리 부딪히면 짧아진 길이가 비교 값보다 3 ~ 7 % 크다 (구리 막대). 요소를 1.07 mm에서 0.7 mm로 줄여도 같은 요소 식의 벽 문제에서 13.99 mm가 13.77 mm로만 줄었다. 처음 목표는 비교 값과 3 % 안이었다. 3 %를 지키는 요소 식으로는 끝까지 풀리지 않아서 합격 기준을 7 %로 넓혔다. 문제를 푼 것이 아니다.
  2. 솔리드끼리의 충돌을 끝까지 푸는 요소 방식을 하나만 찾았다 (Ismstr = 2). 시험한 다른 방식과 접촉 강성은 모두 중간에 멈추거나 에너지가 틀렸다 (보고서 132의 표). 눌린 사면체가 왜 납작해지는지는 밝히지 못했다.
  3. 모자 모양 단면은 비교할 기준값이 없다. 점 용접한 부품의 실험 비교도 아직 없다. 치수, 재료, 용접 강도, 힘이 모두 공개된 자료를 찾지 못했다. 떨어진 용접의 수는 격자에 따라 바뀐다 (요소 5 mm에서 6개, 4 mm에서 4개). 전체 붙임과 촘촘한 용접은 힘이 9 % 다르다.
  4. 셸과 솔리드가 서로 부딪히는 문제는 비교해 보지 않았다.
  5. 셸의 처음 휨 0.2t는 근거가 약하다. 크기를 바꿔 보지 않았다 (작업 131).
  6. Windows에서는 한 번도 실행하지 않았다.
  7. hm_reader의 사용 허락이 OpenCourant에도 적용되는지 분명하지 않다 (`docs/crash.md` 5절).
- 하다가 멈춘 일 (작업 135 후보, 2026-12-23. 코드는 아직 바꾸지 않았다):
  - **처음 휨의 크기 (남은 문제 5).** 각관 60 × 60 × 150 mm, 두께 1.5 mm, 요소 5 mm, 단정밀도의 평균 힘 (kN): 휨 0t 48.9, 0.01t 41.7, 0.03t 40.4, 0.05t 39.4, 0.1t 38.0, 0.2t 36.3, 0.5t 34.7, 1t 34.1. 0.05t ~ 1t에서 기본값의 +8 % ~ −6 %다.
  - **공개 실험 6개 (Jung 1997, 각관 US-1 ~ US-6).** 표는 <https://mdpi.com/1996-1944/15/6/2107/html>의 표 1, 2, 4에 있다. 휨 0.2t, 자동 요소 크기, 10 m/s, 길이의 60 %까지 접은 평균 힘: US-4 281.8 kN (실험 271.6, +4 %), US-3 113.7 kN (실험 106.2, +7 %), US-6 174.0 kN (실험 148.4, +17 %). US-1, US-2, US-5는 아직 풀지 않았다. 실험은 느린 압축이다. 길이 450 mm는 US-1에만 적혀 있어 모두 같다고 보았고, 폭은 바깥 폭으로 보았다.
  - **솔리드끼리의 충돌 (남은 문제 1, 2).** 절점 10개 사면체 하나를 육면체 4개로 나누고 `/BRICK`, Isolid = 24, Ismstr = 4, Iframe = 1로 풀었다. `/DT/BRICK/CST`는 쓰지 않았다. 막대 두 개의 문제가 80 µs까지 풀렸다. 사면체 요소 크기 2.14 mm (육면체 변은 약 1.07 mm)에서 12.62와 12.64 mm다. 비교 값 13.1 mm보다 3.6 % 짧다. 에너지 변화는 0.7 %, 걸린 시간은 스레드 1개로 12분이다. 큰 변형 식으로 끝까지 풀린 첫 방법이다.
  - 이어서 할 일: 1) 남은 실험 세 개를 풀고 휨 0.05t와 0.5t로도 풀어 본다. 2) 육면체로 벽 문제 (비교 값 13.1 mm)와 더 작은 요소를 풀어 3 % 안에 드는지 본다. 3) 들면 `CrashMesh`에 육면체를 더하고 `part_ties.jl`의 표면, `solid_face_nodes`, 입력 카드를 바꾼다. 벤치마크 C3의 허용 오차를 3 %로 되돌린다. 4) 결과 글에 휨에 따른 힘의 범위를 적는다.
  - 시험 스크립트는 저장소 밖의 프로젝트 파일 `crash-opencourant/task135/`에 있다 (`imp.jl` 휨, `us.jl` 실험, `deck.jl`과 `hx.py` 육면체 입력, `sh.py` 짧아진 길이). 스크립트 안의 `/tmp/crash` 경로는 새로 만들어야 한다.
- 다음 작업: 1) 점 용접한 부품과 빠른 충돌의 실험 비교, 2) 솔리드끼리 부딪힐 때의 정확도, 3) T자로 만나는 판의 셸 격자, 4) Windows 실행.
- 솔버를 더하고 바꾸는 공통 틀은 아직 설계하지 않았다. 지금은 `AbstractCrashSolver`의 아래 형 하나다.

#### 에이전트 연결 이어서 하기 (작업 141 다음, 2026-12-23)

먼저 읽을 것: `docs/agents.md` (쓰는 법), `docs/reports/140-agent-operations.md`, `docs/reports/141-mcp-server.md`. 설계는 사용자가 2026-12-23에 승인했다: 조작 목록 하나를 MCP, CLI, 화면이 함께 부른다. 케이스 파일이 원본이다. 기본 솔버는 사용자가 확인할 때만 바꾼다.

1. **3단계: 부품 바꾸기와 비교표.** `solvers/<이름>/` 폴더와 `[method]` 표. 유동 코드를 건드리므로 벽 처리와 압력 강하 작업이 끝난 뒤에 한다. 합격 기준: 논문의 대류 식 하나를 폴더만 더해 넣고 비교표가 나온다.
2. **4단계: 솔버 전체와 바깥 프로그램 바꾸기.** OpenCourant를 같은 틀에 넣어 지금과 같은 답을 얻는다. 나머지 솔버의 키 표도 만든다.

주의:

- 솔버에 케이스 키를 더하면 `packages/NuriOperations/src/schema_*.jl`에도 더한다. 빠뜨리면 `run_start`가 맞는 케이스를 막는다. 시험이 솔버 파일을 읽어 빠진 키를 알려 준다. 케이스를 읽는 파일을 새로 만들면 그 시험의 파일 목록에도 더한다.
- 조작 하나는 45초 안에 답해야 한다. 오래 걸리는 일은 `run_start`처럼 따로 켠 프로세스로 돌린다.
- MCP 서버에서는 `println`이 표준 오류로 간다. 조작은 값을 돌려주는 것으로만 답한다. MCP 규격이 바뀌면 `packages/NuriOperations/src/mcp.jl`의 `MCP_VERSION`과 `is_modern_request`를 고친다.
- 조작이 새 환경 변수를 읽으면 `packages/NuriOperations/src/agent_config.jl`의 `PASSED_VARIABLES`에 더한다.
- 파일을 읽고 고치는 조작은 `one_at_a_time`으로 감싸 등록한다. 다른 에이전트가 사이에 끼어들지 못한다.
- 저장소에 `.mcp.json`을 넣지 않는다. 저장소를 여는 개발용 에이전트마다 서버가 켜진다. `nuri.jl connect`가 프로젝트 폴더에 쓴다.
- 화면 조작은 `NuriScreen`이 더한다 (`shape_mesh`, `file_list`, `file_watch`, `ui_read`, `ui_edit`). CAD는 `model_*`를 `register_operation!`으로 더한다.

#### 해석 화면 이어서 하기 (작업 241 다음, 2026-12-24)

먼저 읽을 것: `docs/screen.md` (쓰는 법, 구조), `docs/reports/160-analysis-screen-3d-view.md`, `docs/reports/161-analysis-screen-conditions.md`, `docs/reports/162-analysis-screen-results.md`, `docs/reports/163-analysis-screen-heat.md`, `docs/reports/164-analysis-screen-vibration.md`, `docs/reports/165-analysis-screen-flow.md`, `docs/reports/166-restore-removed-features.md`, `docs/reports/167-model-to-analysis.md`, `docs/reports/168-inner-space.md`, `docs/reports/169-point-values.md`, `docs/reports/178-old-shapes.md`, `docs/reports/179-inner-values.md`, `docs/reports/181-heat-over-time.md`, `docs/reports/183-shaking-screen.md`, `docs/reports/184-changing-heat.md`, `docs/reports/188-shaking-stress-refinement.md`, `docs/reports/189-shaking-fatigue.md`, `docs/reports/192-changing-flow.md`, `docs/reports/193-fatigue-with-steady-load.md`, `docs/reports/194-combined-stress-colors.md`, `docs/reports/195-shaken-assemblies.md`, `docs/reports/198-assembly-stress-refinement.md`, `docs/reports/199-assembly-load-stress.md`. 설계 문서: <https://claude.ai/artifact/1fy8m1cZxJMh3FWZUZkCLx>. 사용자가 2026-12-23에 만들기를 승인했다. 사용자는 시안의 모양이 마음에 들지 않지만 써 보고 고치겠다고 했고, 화면을 자유롭게 바꿀 수 있어야 한다고 했다.

지금 되는 것: 형상을 열어 구조 해석 케이스를 만들고, 재질, 고정, 하중, 자동 설정을 화면에서 정하고 (작업 161), 풀고, 판정과 응력과 변위를 본다 (작업 162). 구조 해석, 정상 열전도 (작업 163), 고유 진동 (작업 164), 관 속 흐름 (작업 165)을 화면만으로 끝낸다. 구조 해석과 열전도에서 작은 특징을 지우고 풀고, 지운 것을 하나씩 되살린다 (작업 166). CAD 모델에서 바로 해석을 만들고, 치수를 고친 뒤 같은 해석을 다시 푼다 (작업 167). 관의 쇠 형상에서 유체가 채우는 속 공간을 뽑아 흐름을 푼다 (작업 168). 3D 결과를 누르면 그 자리의 값이 숫자로 나온다 (작업 169). 형상이 CAD 모델보다 오래되면 알리고 다시 만든다 (작업 178). 구조와 열전도의 부품을 잘라 안쪽의 응력, 변위, 온도를 본다 (작업 179). 데우거나 식힐 때 시간마다의 온도를 막대와 그래프로 본다 (작업 181). 부품을 흔들 때 진동수마다의 변위와 응력을 본다 (작업 183). 온도와 열을 시간의 표로 바꾼다 (작업 184). 관 속 흐름의 유량, 속도, 압력도 시간의 표로 바꾸고, 시각마다의 압력 강하와 3D 그림을 본다 (작업 192).

흔들리는 조립품도 부품마다 판정하고 3D로 본다 (작업 195). 붙인 조립품은 최대 응력 근처의 요소를 저절로 나눈다 (작업 198, `refine_part_vibrations`). 떨어질 수 있는 접촉은 나눌 때마다 접촉을 다시 풀어야 해서 저절로 나누지 않는다.

일정한 하중과 볼트가 만든 응력도 조립품의 강성에 넣는다 (작업 199, `with_load_stress`). 마찰 없는 접촉에서는 넣지 못한다. 접촉면이 돌 때 압력의 방향이 도는 항이 없기 때문이다. 응력이 넓게 퍼진 큰 부품은 나누지 않는다 (`is_broadly_stressed`).

조립품의 고유 진동도 화면에서 푼다 (작업 221, `contactVibration`, `mode_part_view`). 비교 기준은 `benchmarks/calculix/solid3d_lap_joint/`다.

재질이 다른 부품의 열전도와 열응력도 화면에서 푼다 (작업 224, 보고서 `reports/224-heat-assembly-screen.md`). 조립품의 STEP을 부품으로 나누는 코드는 `NuriGeometry`의 `step/assembly.jl` 한 곳이다. 열전도, 접촉이 함께 쓴다. 예: `examples/heat3d/two_layer_strip.toml`, `examples/solid3d/two_layer_strip_heat.toml`. 비교 기준은 `benchmarks/calculix/solid3d_heated_strip/`다.

금속의 영구 변형도 화면에서 푼다 (작업 225, `web/yielding.js`, `judge_yielding`, 보고서 `reports/225-yielding-screen.md`). 탄성 응력으로 요소를 나눈 뒤, 마지막보다 2단계 성긴 격자부터 소성을 푼다. 두 격자의 변위와 영구 변형률이 5% 안으로 같으면 멈춘다 (`solve_plastic_levels`). 그래서 `solution`의 격자가 `linear_solution`의 것보다 성길 수 있다.

부품 하나의 불규칙한 진동과 피로도 화면에서 푼다 (작업 230, 보고서 `reports/230-random-vibration.md`). 풀이는 `random_vibration.jl` (응답의 1σ), `random_cycles.jl` (Dirlik의 되풀이 분포), `random_stress_check.jl` (최대 자리와 요소 나누기)이고, 판정은 `NuriOperations`의 `random_shaking.jl`이다. 비교 기준은 `benchmarks/calculix/solid3d_random/`과 NAFEMS 시험 5R이다.

조립품의 불규칙한 진동도 부품마다 판정한다 (작업 239, 보고서 `reports/239-random-assembly.md`). `RandomResponse`가 부품 하나와 조립품을 함께 나타내고, `part_response`가 부품 하나의 몫을 꺼낸다. 부품마다의 응력과 요소 나누기는 흔들기와 같은 코드 (`assembly_vibration_stress.jl`)다. 이음이 버티는지는 `random_joints.jl`이 본다. 비교 기준은 `benchmarks/calculix/solid3d_random_joined/`다. 고른 격자 두 개의 응력이 같은 부품도 한 번은 나눠서 확인한다 (작업 240, `PartRefinement`의 `is_even_settled`).

접촉이 있는 조립품의 영구 변형도 화면에서 푼다 (작업 241, 보고서 `reports/241-plastic-contact.md`). 풀이는 `NuriSolid3D`의 `plastic_contact.jl` (`solve_plastic_contact`)이다. 먼저 볼트를 조이고 부품을 끼우고 (`seating`), 그다음 하중을 준다. 걸음마다 바깥 뉴턴 반복이 소성을 선형으로 바꾸고, 안쪽에서 `solve_load_step!`이 접촉을 정확히 푼다. 판정은 `judge_yielding_contact`다. 비교 기준은 `benchmarks/calculix/solid3d_bolt/`의 항복하는 볼트다.

다음 후보 (순서는 추천이다):

1. 마찰 없는 접촉에서도 일정한 하중의 응력을 강성에 넣기. 압력이 면을 따라 도는 항이 필요하다. 시작할 곳: `with_load_stress`, `geometric_stiffness`.
2. 떨어질 수 있는 접촉이 있는 조립품에서 최대 응력 근처의 요소를 저절로 나누기.
3. 재질이 다른 부품을 평평하게 이은 모서리의 응력. 요소를 줄일수록 천천히 커지는데, 지금은 오목한 이음 끝만 최대 응력에서 뺀다.
4. 접촉이 있는 소성을 빠르게 풀기. 자유도 24,000개, 마찰과 볼트가 있으면 약 4분이다 (탄성의 5배). 시간의 대부분은 접촉을 반복할 때마다 행렬을 다시 분해하는 것이다. 시작할 곳: `plastic_contact_step`.
5. 정한 점 (`[[point]]`)을 화면에서 더하고 지우기. 지금은 케이스 파일과 조작에서만 정한다. 결과의 표에는 나온다 (작업 242, `point_quantities`).

주의:

- 3D에 쓰는 배열의 목록은 `Pair{String, Any}[]`로 만든다. 값의 형을 `Vector{Float32}`로 정하면 삼각형의 번호까지 실수로 저장되어 부품이 보이지 않는다 (작업 230). 새 3D 결과의 화면 시험은 색이 칠해진 넓이를 잰다 (`random_check.js`의 `coloredShare`).
- 부품이 여럿인 형상의 해석은 `web/analyses.js`의 `ASSEMBLY_ANALYSES`에 있다. 솔버의 이름이 같아도 (`solid3d_harmonic`) 조건 패널이 다르다.
- 새 해석은 `web/analyses.js`의 `ANALYSES`에 한 줄과 조건 파일 하나를 더한다. 본보기는 `web/heat_conditions.js`와 `web/flow_conditions.js`다. 풀기 전에 아는 값은 `setting_ops.jl`의 `known_before_run`에, 3D 색은 `surface_field.jl`의 `write_result_view`, `panels/results.js`의 `FIELDS_OF`, `result_view.js`의 `FIELDS`에, 판정은 `judgement.jl`의 `result_checks`와 `judge`에 더한다.
- 시간에 따라 변하는 값은 `이름_times` 배열에 시각마다의 값을 차례로 잇고 `write_surface(…; times_s=…)`에 시각을 준다. `이름` 배열은 끝 시각의 값이다. `result_probe`는 이 배열이 있으면 `history`를 준다.
- 시간에 따라 변하는 흐름은 `time.initial`이 시작 상태를 정한다 (`steady`: 시각 0의 값으로 푼 정상 흐름, `rest`: 멈춘 유체). 정상 흐름을 풀 때 `with_time_factor`로 포트를 시각 0에 멈춰 둔다. 기록은 `InternalFlowRecorder`의 `frames`에 있고, `show_frame!`이 그 시각의 상태를 풀이에 되돌려 놓는다. 보고서 192. 층류에서 유량이 변하면 들어오는 속도의 모양은 `ChangingProfile` (`internal_inflow_profile.jl`)이 흐름과 함께 푼다. `profile = "steady_developed"`는 모양을 포물선에 붙든다. 난류와 비스듬한 포트에서는 아직 모양이 변하지 않는다. 보고서 192b.
- 표를 쓰는 조건은 `web/changing_value.js`의 `changingValue`를 쓴다. 갑자기 바뀌는 표를 받지 않으면 `canJump: false`를 준다.
- 풀이가 있는 화면 시험은 다른 계산과 함께 돌리지 않는다. CPU 4개에서 OpenFOAM 하나와 함께 돌리면 2분 걸리던 `flow_check.js`가 7분을 넘겼다.
- 시간의 표와 사인파는 `NuriCore`의 `time_signals.jl`이 읽는다. 열전도, 유동, 1D-3D 잇기가 함께 쓴다. 케이스 키의 틀은 `schema_shared.jl`의 `time_profile_key`다. 열전도의 조건은 `TimedValue`로 두고, 하중은 `load_in_time`이 조건마다 한 번만 조립한다.
- 흔들기 해석은 고른 격자에서 진동 모양을 찾은 뒤, 최대 응력 근처의 요소를 나눈 격자에서는 그 모양을 고쳐 쓴다 (`modal.jl`의 `refined_modes`). 처음부터 다시 찾는 것보다 약 3배 빠르고 답은 같다. 요소 나누기는 정적 해석과 같은 `solve_stress_refined`다.
- 입력 칸의 처음 글은 `make`가 `defaultValue`에도 넣는다. `refill`이 그것으로 고친 칸인지 알고, 고른 글자도 지킨다. 패널을 다시 그릴 때 `replaceChildren`을 바로 쓰면 고른 칸이 풀린다. `refill`을 쓴다.
- 그래프의 가로 축은 시간이 기본이다. 다른 값이면 `new TimeCurves({ name, unit })`으로 준다.
- 흔들리는 응답의 3D 값에는 `frequency_Hz`가 있다. 응력과 변위의 진동수가 다르면 응력을 볼 때의 움직임은 `<응력의 이름>_motion`이다 (`von_mises_motion`, `combined_von_mises_motion`).
- 코드를 고친 뒤 처음 켤 때는 패키지를 다시 컴파일한다. 1D 블록이 바뀌면 `NuriDiagram`이 블록 목록을 새로 만들어 가장 오래 걸린다 (약 80초). 만들 때 계산이 많은 부품은 `block_catalog.jl`의 `HEAVY_COMPONENTS`에 넣는다. 2026-12-24에 2상 열교환기 4개가 빠져 있어 5분 20초가 걸렸다. 부품 하나에 10초가 넘으면 경고가 나온다.
- 형상 안쪽의 값은 `write_surface(…; volume=…)`로 고른 간격의 표본을 쓴다. 고체는 `inner_samples(형상, 점마다의 값, 값의 수)`가 표본을 만든다. 이름은 `_inside`로 끝내고 `result_probe.jl`의 `INNER_FIELDS`와 `result_view.js`의 `SECTION_FIELDS`에 더한다. 화면은 `web/section.js`가 잘라서 그린다. 벽 바깥 점의 값은 벽에서 맞는 값이 나오게 정한다 (`internal_sampling.jl`의 `outside_values`). 0으로 두면 벽 옆의 색이 틀린다.
- `flow3d`는 갈래가 셋이다. 화면은 `case_check`의 `variant`가 `internal`일 때만 고친다 (`conditions.js`의 `isInternalFlow`).
- 새 패널은 `web/panels/<이름>.js` 하나와 `web/look/layout.json`의 한 줄이다. 색은 `web/look/theme.css`의 변수만 쓴다. 3D의 색도 같은 변수에서 읽는다.
- 화면에서만 되는 일을 만들지 않는다. 모든 일은 등록된 조작으로 한다. 그래야 에이전트도 같은 일을 한다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/screen_check.js`를 돌린다. Playwright가 필요하고 약 30초 걸린다. 조건은 `conditions_check.js`, 풀이와 결과는 `results_check.js` (1~2분), 열전도는 `heat_check.js` (1~2분), 진동은 `vibration_check.js` (1~2분), 흔들기는 `shake_check.js` (약 6분), 시간의 표는 `heat_change_check.js` (1~2분), 관 속 흐름은 `flow_check.js` (2~3분), 시간에 따라 변하는 흐름은 `flow_time_check.js` (2~3분), 작은 특징은 `features_check.js` (1~2분), CAD 모델에서 해석 만들기는 `model_analysis_check.js` (1~2분), 속 공간 뽑기는 `inner_space_check.js` (약 1분)가 본다. 시험이 통과해도 사진 (`node … <폴더>`)을 눈으로 본다. 작업 163에서 숫자는 맞고 3D만 비어 있던 적이 있다. Julia 시험에는 들어 있지 않다.
- 3D의 보는 방향은 `view3d.js`의 `axesNow` (화면의 오른쪽, 위, 사용자 쪽 벡터)다. 가로 각과 세로 각으로 되돌리지 않는다. 그러면 위아래에서 막힌다 (2026-12-23 사용자가 회전이 막힌다고 해서 고쳤다). 사용자는 Firefox를 쓴다. 클라우드에서 Firefox로 시험하려면 conda-forge의 `firefox`, `geckodriver`와 apt의 `libegl1`, `libgl1-mesa-dri`, `xvfb`를 설치한다.
- 답이 늦게 오는 일은 `app.target` (지금 여는 파일)과 비교하고 다르면 버린다. 지금 값에서 새 값을 만드는 고치기는 `app.case.edit`에 함수로 준다.
- 결과가 지금 케이스의 것인지는 `runs.jl`의 `solved_content` (이름과 판정 기준을 뺀 케이스와 형상 파일의 지문)로 안다. 풀이에 쓰지 않는 키를 더하면 여기에서도 뺀다.
- 작은 특징의 관심 값과 되살린 자리는 상자의 자리 (m)로 적는다. CAD 치수를 고치면 상자는 따라 옮겨지지 않는다. 면 이름으로 적게 바꾸면 좋다.
- 작은 특징을 지우는 코드 (`NuriGeometry`의 `features.jl`)를 고치면 `benchmarks/bench_solid3d_defeaturing.jl`과 `bench_heat3d_defeaturing.jl`을 꼭 돌린다 (각 약 2분). 작업 166에서 구멍을 메울 자리를 모서리까지 넓혔더니 함정 하나를 놓쳤다. 특징의 상자를 넓히는 것도 추정값을 바꾼다.
- 기본 도형 (상자, 원기둥)만 있는 케이스는 아직 그리지 못한다. 면 번호가 없기 때문이다.
- 조작은 `:default` 스레드에서 돈다. 스레드가 하나면 오래 걸리는 조작이 다른 조작을 막는다. 45초 안에 끝내지 못하는 일은 따로 켠 프로세스로 돌린다.

#### 1D 블록 화면 이어서 하기 (작업 170 다음, 2026-12-23)

먼저 읽을 것: `docs/screen.md` "1D 회로 만들기", `docs/tasks/170-diagram-screen.md` (조작과 화면의 약속), `docs/reports/170-diagram-screen.md`.

지금 되는 것: 빈 그림에서 회로를 만들어 풀고 그래프를 본다. 등록된 블록 696개가 모두 목록에 있다. 에이전트는 `diagram_edit`으로 같은 파일을 고친다.

1. **센서 없이 값 보기.** 선을 누르면 그 절점의 전압, 압력, 온도를 그래프로 보인다. 풀이가 절점의 값을 결과에 적어야 한다.
2. **많이 쓰는 블록의 이름과 값.** 값의 키 (`c`, `r`, `g`)만 보이는 블록에 한국어 이름을 더한다. 목록의 `values`에 `text`를 채우면 화면에 나온다.
3. **묶기 (subsystem)와 선까지 복사.** Ctrl+D는 블록만 복사한다.
4. **접지가 없는 회로를 풀기 전에 알리기.** 지금은 풀 때 특이 행렬로 멈춘다.

주의:

- 블록의 크기와 단자의 자리는 두 곳에 있다: `web/diagram_shape.js`와 `diagram_layout.jl`의 `block_height`. 함께 고친다.
- 1D 블록을 등록하거나 키를 더하면 `packages/NuriDiagram/test/runtests.jl` (약 3분)을 돌린다. 꼭 적는 값이 있는 블록은 `block_values.jl`의 `INITIAL_VALUES`에 처음 값을 적는다. 2026-12-24에 이 값이 빠진 `hydraulic_fluid_sh`가 병합되어 화면이 켜지지 않았다. 이제는 그 블록만 목록에서 빠지고 경고가 나온다.
- 새 1D 블록을 등록하면 목록에 저절로 나온다. 묶음, 이름, 기호가 어색하면 `packages/NuriDiagram/src/`의 목록 파일과 `web/diagram_symbols.js`를 고친다. 시험이 포트의 수를 견준다.
- 지금 값에서 새 값을 만드는 고치기 (돌리기, 옮기기)는 `app.diagram.edit`에 함수로 준다. 목록으로 주면 빨리 두 번 눌렀을 때 한 번만 된다.
- 브라우저의 끌어 놓기 (HTML5 drag)를 쓰지 않는다. 자동 시험의 Firefox에서 되지 않았다. 포인터 사건으로 끈다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/diagram_check.js <폴더>`를 돌리고 사진을 본다.
- 목록을 만들다 찾은 풀이 쪽 문제 둘 (고치지 않음): `fluids_pipe_il`의 `elevation_input`과 `gravity_input`은 케이스에서 쓸 수 없다 (`case_registry_fluid_systems.jl`이 기호로 읽는데 생성자는 Bool을 받는다). `n_channel_jfet`과 `p_channel_jfet`은 `Idss_point`나 `small_signal_point`를 혼자 적으면 받지 않는다.

#### CAD 만들기 이어서 하기 (작업 229 다음, 2026-12-25)

먼저 읽을 것: `docs/cad.md` (쓰는 법), `docs/reports/150-cad-first-parts.md`, `docs/reports/151-cad-more-features.md`, `docs/reports/152-cad-screen.md`, `docs/reports/153-shape-image.md`, `docs/reports/154-sketch-solver.md`, `docs/reports/155-sketch-drawing.md`, `docs/reports/156-edit-imported-step.md`, `docs/reports/157-sketch-first-and-history.md`, `docs/reports/158-cad-tutorials.md`, `docs/reports/159-assembly.md`, `docs/reports/180-assembly-screen.md`, `docs/reports/181-contact-screen.md`, `docs/reports/185-contact-speed.md`, `docs/reports/186-bolted-plates-calculix.md`, `docs/reports/191-small-fillet-contact.md`, `docs/reports/197-cad-tool-tutorials.md`, `docs/reports/199-extrude-until-and-split.md`, `docs/reports/220-many-outlines.md`, `docs/reports/222-draw-on-tilted-plane.md`, `docs/reports/223-last-missing-cad-features.md`, `docs/reports/226-solidworks-first-lessons.md`, `docs/reports/227-band-along-outline.md`, `docs/reports/229-freecad-tutorials.md`, `docs/cad-tutorials.md`, `docs/screen.md`. 설계 문서: <https://claude.ai/artifact/EA7pSujekimE7LYcardXrJ>. 사용자가 2026-12-23에 정했다: 지금은 OpenCASCADE로 시작하고, 나중에 자체 Julia 엔진으로 바꾼다.

구조: 모델 파일 (TOML) → `read_model` (검사, 치수 식) → `plan_model` (모두 mm 숫자로 된 만드는 순서) → `run_engine` (엔진) → STEP → `check_step_file` (Nuri의 STEP 읽기로 면마다 이름, 넓이, 중심 확인). 엔진을 바꾸려면 `AbstractShapeEngine`의 아래 형과 `run_engine` 하나를 만든다. OpenCASCADE를 부르는 코드는 `open_cascade.jl`과 `worker/open_cascade_worker.py`뿐이다.

다음 작업 (이 순서를 추천한다):

1. **에이전트로 해 보기.** 그림 조작 `shape_image`는 작업 153으로 끝났다. 이제 Claude Code, Codex, agy가 각각 글로 된 설명만 보고 브래킷을 만들고, 그림으로 확인하고, 해석하는지 본다. 에이전트가 로그인된 PC에서 해야 한다.
2. **Windows에서 해 보기.** 사용자는 Windows PC에서 쓴다. 새 차례 (평면, 스케치, 돌출)와 작업 이력을 거기서 확인한다.
3. **접촉 해석을 더 믿을 수 있게 하기.** 승인된 조립품 계획의 세 단계 (작업 159, 180, 181)와 볼트·마찰 풀이의 속도 (작업 185)는 끝났다. 볼트로 조인 판은 약 1분 30초이고, 판정이 나온다. 볼트로 조인 판은 CalculiX와도 맞는다 (작업 186). 부품을 자른 면의 응력도 보인다 (작업 187). 볼트 머리 밑의 요소 나누기는 시험했다 (작업 191). 둥글기가 있으면 효과가 있지만 (541 MPa로 수렴), 접촉 전체를 다시 풀면 10분이 넘고, 볼트만 따로 풀면 자동 격자에서 15% 틀린다. 이어서 하려면 접촉 자리의 요소만 먼저 약 1.5 mm로 줄이고, 그 접촉 힘으로 볼트만 나눠 푼다. 둥글기가 없는 모서리는 나누어도 수렴하지 않는다. 더 빠르게 하려면 보고서 185의 "시간이 드는 자리"를 먼저 읽는다. 남은 시간의 큰 몫은 강성의 분해, 켤레기울기의 대입, 접촉의 강성 만들기이다.
4. **자체 Julia 엔진.** 평면과 원기둥의 돌출과 구멍부터 만들고, `benchmarks/bench_cad.jl`의 부품을 OpenCASCADE와 비교한다.
5. **남은 빈 기능.** `docs/cad-tutorials.md`의 "빠진 기능"은 모두 끝났다 (작업 199, 220, 222, 223, 227, 229). 튜토리얼과 상관없이 남은 것의 순서: 화면에서 질량 보이기 (밀도 칸), 스케치에서 타원과 매끈한 곡선 그리기, 식으로 정한 곡선을 `sketch`에도 넣기 (지금은 `lines`만), 안의 조립품의 치수를 쓰는 곳마다 다르게 하기.
6. **튜토리얼 더 넓히기 (원할 때).** 고른 기본 튜토리얼은 모두 만들었다 (작업 229). 더 하려면 `docs/cad-tutorials.md`의 "기본에서 뺀 것"을 본다. FreeCAD의 글과 그림은 공식 문서 저장소 (`FreeCAD/FreeCAD-documentation`)에 있다. 위키의 확인 화면을 넘지 않아도 된다. SolidWorks의 공식 도움말 (help.solidworks.com)은 Claude 앱의 브라우저로 읽을 수 있다.

주의:

- 새 기능을 더하면 `benchmarks/bench_cad_tool_tutorials.jl` (약 2분 30초, 부품 비교 101개와 조립품 6개)과 `benchmarks/bench_cad_tutorials.jl` (약 40초)을, 조립품을 고치면 `benchmarks/bench_cad_assembly.jl` (약 30초)을 돌린다. 도면의 정답과 질량을 비교한다. 모델의 치수는 도면에서 읽은 것이고, 도면의 그림과 글은 저장소에 넣지 않는다 (주소만 적는다).
- 엔진이 넓이가 음수인 면을 만들고도 올바르다고 답할 때가 있다 (이은 입체의 껍질). `finish()`가 면마다 넓이를 보고 `invalid_shape`를 낸다.
- 다시 만들면 면 번호가 바뀐다. 화면은 고른 면을 이름으로 다시 찾는다 (`app.js`의 `sameFaces`). 번호를 오래 들고 있지 않는다.
- 브라우저 시험에서 면을 고르기 전에 새 형상이 화면에 나올 때까지 기다린다. `model.building`이 끝난 뒤에도 형상은 조금 늦게 온다.
- 사용자가 정한 차례 (2026-12-24): 빈 화면 → 평면이나 면 고르기 → 스케치 → 돌출이나 회전. 스케치를 시작할 때 3D 입체가 먼저 나오면 안 된다. 작업 이력은 NX의 부품 이력처럼 만든 차례로 보이고, 끄고, 돌아가고, 뒤에서부터 지울 수 있어야 한다.
- 기대는 작업은 `feature_users` (`build_plan.jl`)가 찾는다. 새 작업의 키가 다른 작업이나 면 이름을 가리키면 `feature_uses`가 그 키를 읽는지 확인한다.
- 면의 가로와 세로는 세 곳에 같은 식이 있다: `face_axes.jl`, `open_cascade_worker.py`의 `Frame`, `web/face_frame.js`. 하나를 고치면 모두 고친다.
- 다시 하기의 내용은 `.nuri/history/<케이스>/undone`에 있다. 새로 고치면 지워진다.
- 스케치 화면은 세 파일이다: `web/sketch_data.js` (표를 고치는 함수, 화면 없음), `web/sketch_marks.js` (치수선의 자리), `web/sketch_editor.js` (도구, 끌기, 풀기). 그리는 동안 `view3d.js`의 `flat`이 마우스를 받는다. 자리는 늘 조작 `sketch_solve`가 정한다. 고침은 `change(edit)`로 하나씩 차례로 하고, 조건이 맞지 않으면 넣지 않는다. 시험은 `test/browser/sketch_check.js`를 손으로 돌린다.
- 스케치의 "그리기 끝"과 "되돌리기"는 풀이를 기다리는 동안에도 켜 둔다 (`queue`, `showEnd`). 끄면 그린 직후의 누르기가 사라진다. Playwright의 `locator.click()`은 단추가 켜지기를 기다려서 이 문제를 숨긴다. 그래서 `history_check.js`는 이 단추를 `page.mouse.click`으로 누른다.
- 작업 157의 차례 (평면, 스케치, 돌출, 다시 열기, Ctrl+Z, Ctrl+Y, 끄기)는 리눅스의 Firefox 162에서도 확인했다 (Selenium).
- 조립품: 파일 읽기 `assembly_file.jl`, 맞춤 풀이 `mate_solver.jl` (순수 Julia), 부품의 면 찾기 `place_parts.jl`, 만들기 `build_assembly.jl`. 맞춤은 적힌 차례로 하나씩 더하며 푼다. 두 면이 정확히 거꾸로 서 있으면 기울기가 0이라 풀이가 멈춘다. 그래서 부품을 90도나 180도 돌려 놓고 다시 푼다 (`RESTART_TURNS`). 새 맞춤은 `MATE_TYPES`와 `mate_residual`에 더한다.
- 조립품 화면: `web/assembly.js`, `web/panels/assembly.js`, 맞춤을 고르는 막대는 `web/model_guide.js`의 `fillMateBar`. 시험은 `test/browser/assembly_check.js` (약 1분 40초). STEP을 만드는 동안에도 사용자가 다음 면을 누른다. 그래서 고르기는 조작을 부르기 전에 지운다.
- 접촉 해석 화면: 조작 `contact_find` (`contact_ops.jl`)가 `NuriSolid3D.touching_parts`를 부른다. 격자를 만들지 않고 면의 표본에서 틈을 잰다. 결과의 표면은 부품마다 따로 재고 이어 붙인다 (`joined_fields`). 맞닿은 두 면은 같은 자리에 있어서 섞어 재면 값이 틀린다. 단면의 표본 (`inner_samples`)도 부품마다 격자가 하나다. 자리는 `volume`의 `grids`에 있고 값은 그 순서대로 이어진다. 화면은 `section.js`의 `cutParts`가, 조작은 `result_probe.jl`의 `inner_cell`이 읽는다. 시험은 `test/browser/contact_check.js` (약 1분 30초).
- 부품 숨기기는 `view3d.js`의 `hideFaces`다. 면 색의 투명도가 0이면 그리지도, 고르지도 않는다.
- 다 정해진 점은 끌지 않는다. 풀게 하면 조건은 맞지만 뒤집힌 다른 답으로 옮겨 갔다.
- 케이스는 만들어진 STEP을 읽는다. 모델 파일을 고친 뒤 `model_build`를 부르지 않으면 앞의 형상을 푼다. 케이스에서 모델 파일을 바로 읽는 것은 아직 없다.
- OpenCASCADE의 STEP 쓰기는 위치 변환이 붙은 면의 이름을 빠뜨린다. 그래서 파일의 `ADVANCED_FACE`에 순서대로 다시 적고, 읽어서 확인한다.
- 맞닿은 두 면이 한 평면에 있어도 합치지 않는다. 합치면 면 하나에 이름이 둘이 된다. 그 이음매에 닿는 둥글기는 실패할 수 있다.
- 한 바퀴 돌린 회전에서는 엔진의 이력 (`Generated`)에 축에 수직인 평면이 빠진다. 선의 가운데 점이 놓인 면을 찾아 이름을 붙인다.
- 되풀이와 거울은 앞 작업의 입체를 `tools`에서 꺼내 옮긴다. 새 작업이 살을 더하거나 파내면 `apply_tool`을 부른다. 그러면 되풀이할 수 있다.
- 새 작업이나 키를 더할 때는 `FeatureKey`의 `kind`를 정한다. 화면은 `kind`로 칸을 만든다. 새 `kind`면 `web/panels/feature.js`의 `FIELDS`에 칸을 더하고, 키의 한국어 이름은 `KEY_TEXTS`에 적는다.
- 기준 평면 (`plane`)의 좌표는 처음 평면의 가로와 세로를 함께 돌린 것이다. 비스듬한 면의 좌표 (`Frame`)와 식이 다르다. `model_read`의 `planes`가 처음 자리, 띄우는 거리, 축과 각을 주고, 화면 (`web/face_frame.js`의 `placeFrame`)이 엔진의 `Frame`과 같은 식으로 자리를 셈한다. 하나를 고치면 다른 하나도 고친다. 세 점을 지나는 평면 (`points_mm`)은 `Frame.through`와 `pointsFrame`이 같은 식이다. 면에서 시작한 평면은 지금 형상에 그 면이 있어야 화면에 보인다.
- 매끈한 곡선의 식은 두 곳에 있다: `smooth_curve.jl`과 `web/sketch_data.js`의 `smoothCurve`. OpenCASCADE의 `GeomAPI_Interpolate`와 같은 곡선이다. 하나를 고치면 다른 하나도 고친다.
- OpenCASCADE는 축의 밑동을 빙 두른 오목한 둥글기의 경계를 STEP에 거꾸로 적는다. NuriGeometry의 `turned_faces`가 이웃한 면과 방향을 견주어 고친다.
- OpenCASCADE의 기본 부피 함수 (`VolumeProperties`)는 비튼 곡면에서 3.5%, 매끈한 곡선에서 민 면에서 0.5% 틀릴 수 있다. 오차를 정해 주는 같은 이름의 함수도 틀린다. 워커의 `exact_volume`은 굽은 면에 `VolumePropertiesGK` (조각마다 적분)를 쓴다. 이 함수는 면의 테두리를 나누지 않아서, 테두리가 긴 곡선인 평평한 면에서 틀린다 (부품 전체로 0.01%). 그래서 평평한 면은 오차를 정한 `SurfaceProperties`의 넓이로 셈한다 (작업 229). 알리는 부피와 겹친 부피는 이것으로 잰다. 빠른 `volume_of`는 "형상이 바뀌었는가"를 볼 때만 쓴다. 기준값을 만들 때도 `VolumePropertiesGK`를 쓴다.
- STEP을 다시 읽은 넓이나 부피가 1% 넘게 다르면, 더 촘촘하게 (대각선의 2e-5) 한 번 더 읽는다 (`READING_TOLERANCES`). 큰 판의 작은 둥글기는 처음 촘촘함으로 1%를 넘는다. 그래도 다르면 `step_check` 오류다.
- 식으로 정한 곡선 (`formula_curve.jl`)은 Julia가 점을 고르고 워커가 매끈한 곡선으로 맞춘다. 식을 아는 것은 Julia뿐이다. 엔진을 바꿔도 점의 목록만 받으면 된다.
- 윤곽을 띄우는 일은 워커의 `moved_wire` 하나가 한다 (`widen`, `band`, `inset`이 쓴다). 원은 직접 만든다. OpenCASCADE의 `BRepOffsetAPI_MakeOffset`은 반지름 1 mm 이하의 원을 안으로 띄우면 프로그램째 죽는다 (실측).
- 되풀이한 둥글기는 워커의 `apply_copies`가 복사한 자리마다 다시 만든다. 모서리의 두 면 이름을 복사본의 이름으로 바꾸어 찾는다.
- 조립품 안의 조립품은 `placed_pieces`가 부품의 목록으로 편다. 안의 조립품을 먼저 풀고, 바깥에서는 한 덩어리로 다룬다. 입체의 이름은 `묶음/부품`이다. 화면에서 부품을 찾을 때는 `partOf` (첫 `/`의 앞)를 쓴다.
- 가는 스프링의 STEP을 읽는 데 오래 걸린다 (선 지름 2 mm, 세 바퀴에 삼각형 62만 개, 약 37초). 나선 곡면을 너무 잘게 나누는 탓이다.
- 그림 (`shape_image`)은 순수 Julia로 그린다 (`shape_drawing.jl`). 보는 방향, 밝기, 색은 `web/view3d.js`와 같은 값을 따로 적었다. 하나를 고치면 다른 하나도 고친다.
- 조작의 답에 `image_file` (PNG 경로)이 있으면 MCP 서버가 그림도 함께 보낸다. 결과 그림 (`result_image`)도 이 칸과 `png_bytes`를 쓰면 된다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/model_check.js` (약 1분)와 `tool_tutorial_check.js` (약 1분)를 돌린다. 뒤의 것은 튜토리얼 모델의 작업 약 600개를 화면의 칸에 넣었다가 그대로 꺼내어, 칸이 값을 잃지 않는지 본다.
- 엔진 시험은 `NURI_CAD_PYTHON`이 있을 때만 돈다. 매일 전체 시험에도 이 변수를 주어야 한다.
- 가져온 STEP (`import`)의 면 이름은 Nuri의 면 번호다. `build_model`이 Nuri가 읽은 면의 넓이와 중심을 엔진에 넘기고, 엔진은 같은 순서인지 확인한다. 다르면 `import_differs`다. 경로는 `find_file`이 찾는다. 조작은 프로젝트 폴더 밖의 파일을 막는 함수를 넘긴다.
- 디피처링: CAD의 "면 지우기" (`remove`)는 작업 이력에서 하나씩 끄고 켠다. 해석의 자동 디피처링 (`[defeaturing]`)이 지운 특징은 해석의 결과 패널에서 하나씩 되살린다 (작업 166).
- Windows에서는 화면 열기, 새 모델, 치수 고치기만 확인했다. 스케치 그리기와 STEP 고치기는 해 보지 않았다.

### 열린 질문

- 2026-12-15 "그 뒤 3D"가 Driveline 등 다른 라이브러리를 미룬다는 뜻인지 묻기로 했다. 지금은 1D 작업 폴더와 3D를 병렬로 진행하고 있어서 사실상 답이 됐다. 사용자에게 따로 확인하지는 않았다.

## 4. 사용자 결정 (유효)

| 결정 | 날짜 | 내용 |
|---|---|---|
| 기본 형태 먼저 | 2026-12-13 | 블록의 기본 형태를 먼저 만든다. 선택 사양은 ROADMAP 옵션 목록으로 미룬다. |
| 기능 먼저 | 2026-12-14 | 시간 측정과 교대 실행을 하지 않는다. 정확도 검사만 한다. |
| 묻지 않고 진행 | 2026-12-17, 12-18 | 시험을 통과하면 묻지 않고 병합·main 푸시·PC 실행·다음 작업까지 진행한다. 고칠 수 있는 문제는 고치고 다시 검증해 진행한다. 고칠 수 없을 때만 묻는다. 합격 기준을 느슨하게 하는 것은 고침이 아니다. |
| 사용자에게 손일 넘기지 않기 | 2026-12-17 | PC MATLAB 실행 등은 Claude가 직접 처리한다. 사용자에게 스레드에 문구를 쓰라고 시키지 않는다. |
| 큰 방향만 묻기 | 2026-12-17 | "크게 엇나가지 않으면 예". 세부 설계는 추천대로 진행하고, 큰 방향 변경만 묻는다. 블록별 세부 결정은 이유를 문제 기록에 남긴다. |
| 구현 담당 | 2026-12-17 | Codex는 결제하지 않는다. Claude 스레드가 직접 구현한다 (`AGENTS.md`의 Codex 절차는 지금 쓰지 않는다). |
| 1D 병렬 | 2026-12-17 | "일단 만들고 최적화". 작업 폴더 4개, 작업마다 바뀐 부분 시험만, 전체 시험은 하루 한 번, MATLAB은 PC 큐로 몰아서. |
| 3D 해석 방식 | 2026-12-17 | 자동 배경 격자 + 몰입·잘린 경계. 비교 기준: 해석해·공개 벤치마크 → OpenFOAM·CalculiX (클라우드). Ansys는 PC 교차 확인용만. |
| defeaturing | 2026-12-17, 12-18 | 영향 = 목표값 상대 변화, 쌍대 해로 추정. 함정 벤치마크를 통과해야 자동 지우기를 켠다. 유동은 추천만. |
| 기구 동역학 | 2026-12-17 | Simscape Multibody 블록을 하나씩 따라 만든다. 비교 한계는 열마다 상대 1e-6. |
| 유압 기본 유체 | 2026-12-18 | Simscape 기본값 Skydrol LD-4 (961.9 kg/m³). |
| 계획표 백업 | 2026-12-18 | `docs/plan.md`를 GitHub에 둔다. 하루 한 번 progress.md와 함께 고친다. |

## 5. 작업 절차

### 1D 작업 폴더 (`docs/lanes/README.md`)

1. 같은 식 블록을 5~15개 묶어 작업 `NNN`을 정하고 명세 `docs/tasks/NNN-*.md`를 쓴다.
2. 작업 폴더 안 파일만 고친다 (`packages/NuriNetwork/src|test/<작업 폴더>/`, `benchmarks/<작업 폴더>/` 등). 공통 코드를 고치면 그 패키지 전체 시험을 돌린다.
3. 기준해: 해석해 또는 손으로 세운 식 (Julia, rtol 1e-12).
4. 빠른 시험: `julia --project=. test/run_changed.jl` (`--plan`으로 목록만).
5. Simscape 비교 식은 `benchmarks/matlab/queue/<작업 폴더>.txt`에 한 줄씩 넣는다. PC에서 `run_queue.m`을 한 번 돌리면 CSV가 생기고, 그 뒤 비교가 돈다.
6. 문제 기록 `docs/problems/NNN-*.md`, 보고서 `docs/reports/NNN-*.md`, 재고표 `benchmark` 열, `docs/lanes/lib_*.md`를 고친다.
7. 정리 규칙 시험을 돌린다: `julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'`.
8. PR을 만들고 시험이 통과하면 병합한다. `progress.md`, `handoff.md`, `README.md`, `ROADMAP.md`는 하루 한 번 모아서 고친다.

### 전체 시험 (하루 한 번)

- 예약 작업 "Nuri 매일 전체 시험"이 매일 02:43 (KST)에 새 스레드로 돈다.
- `test/runtests.jl`을 한 번에 돌리면 2시간이 넘어 배경 명령 제한에 걸린다. 나눠서 동시에 돌린다: (1) NuriNetwork 밖 패키지 (NuriSystem은 `using NuriNetwork` 먼저), (2) NuriNetwork 공통 파일 2~3갈래, (3) 작업 폴더 4개, (4) 명령행·정리 규칙, (5) `benchmarks/run.jl`.
- NuriHeat CLI 시험은 `JULIA_LOAD_PATH`에 `packages/*`를 넣어야 통과한다. 전체 시험 중에는 `bin/`, `Project.toml`을 바꾸지 않는다.

### 3D 작업

- 클라우드에서 구현과 시험을 한다. 비교 해는 클라우드의 OpenFOAM 2412, CalculiX 2.24 (conda-forge, micromamba)로 만든다.
- 긴 실행은 같은 턴 안에서 지켜본다. 턴이 끝나면 컨테이너가 쉬다가 다시 시작되어 배경 julia가 죽는다.

## 6. 환경

- 클라우드: Julia는 julialang 주소가 막혀 있다. conda-forge micromamba로 설치한다 (`micromamba create -p /tmp/jl -c conda-forge julia`). main Manifest는 Julia 1.13.4. 의존성은 표준 라이브러리뿐이다.
- PC: Julia와 MATLAB (Simscape)이 있다. Simscape 비교와 `.ssc` 원본 받기는 PC 원격 세션으로 한다. `.ssc`는 PC의 `local/ssc`에만 두고 커밋하지 않는다.
- 보호 원본 (`.sscp`, 암호화): ee_lib (Electrical), Driveline의 Transmission, Torque Converter, Air Spring, Bearing, 잡음 원천, Belt Pulley, Piston, Motor & Drive, Battery, Dog Clutch, Fluids 관 다수. 문서 식으로 구현하고 Simscape 결과 CSV로 검증한다.
- MATLAB 규칙:
  - `sim(model, 'TimeOut', 60~120)`을 쓴다.
  - Simscape 풀이기 설정에서 RelTol × 일관성 계수 ≥ 1e-14를 지킨다.
  - MATLAB을 닫거나 끄면 그 세션이 임시 폴더에 남긴 `.dmr` 파일을 지운다 (2026-12-15 사용자 요청, 230 GB가 쌓인 적이 있다).

## 7. 지켜야 할 규칙

- 저장소는 **공개**다. 개인 이메일, 사용자 절대 경로, API 키를 커밋하지 않는다. 커밋 이메일은 GitHub noreply 주소를 쓴다.
- MathWorks 파일과 Simscape `.ssc` 본문을 저장소에 넣지 않는다. 식은 우리 기호로 다시 쓴다.
- 코드 규칙은 `AGENTS.md`를 따른다 (한국어 주석과 문서, 영어 식별자, 공개 함수 docstring에 식, `if ... throw` 검사, BOM 없는 UTF-8).
- 정리 규칙 (`test/cleanup.jl`): 모든 `.jl`에서 `if !(`, `== false`, `== true` 금지. 첫 줄 `#`, docstring 첫 줄 서명 검사. docstring 첫 줄에 `Type{D}` 금지.
- 일부 파일은 CRLF 줄 끝을 쓴다 (`ROADMAP.md`, `docs/simscape-inventory.csv`, `docs/progress.md`, `NuriNetwork.jl`, `network_case.jl`, `runtests.jl` 등). 고칠 때 줄 끝을 유지한다.
- 사용자에게 보이는 글은 한국어, 짧은 문장 (ASD-STE100 약 80%)으로 쓴다. 사용자는 휴대폰으로 읽는다.

## 8. 알려진 한계와 주의점

- ROADMAP **옵션 목록**: 미룬 선택 사양 (⑬ 유압 압력 범위 검사 경고 모드, ⑭ TL 관 압축성 없는 모드, ⑮ 반완전·실제 기체, 고장 기능 등).
- ROADMAP **개선 목록**: ⑨ BDF 걸음 선택의 희소·밀집 민감도, ⑩ 종속 상태 검출의 작은 항 (1/R ≳ 1e-14까지).
- 공통 풀이기 (206c, PR #42): NuriODE 사건 위치는 사건 뒤 재시작 교차를 `restarts > 0`이고 방향 ≠ 0일 때만 본다. 넓히면 NuriNetwork 시험 12개가 깨진다.
- 사건 시각 찾기 (251): 걸음 끝의 감시 값이 정확히 0이고 그 뒤에도 0에 머물면 0을 교차를 지난 쪽으로 센다 (`NuriODE.stays_before`). 언제나 그렇게 세면 표본 시각에 꺼지는 인버터 시험이 깨진다.
  감시 함수를 셀 때는 필요한 블록만 계산하지만 (`guard_output_steps`), 걸음마다 한 번은 모든 블록을 계산해야 한다. 아니면 비선형 회로망의 시작점이 오래되어 "singular network equations"로 멈춘다.
- 정확히 0에서 커지는 감시 함수 (137): 회로망은 위치 정지면 부품 (`crosses_from_rest`가 true: Hard Stop, 틈새 기어)의 감시 함수 0을 `NuriODE.before_crossing`으로 바꿔 놓치지 않는다. 행정 끝에서 시작하는 Hard Stop을 부품에서 따로 우회하지 않아도 된다. 정지면 감시 함수를 직접 만드는 새 부품은 `crosses_from_rest`를 true로 둔다. 클러치와 다이오드에는 쓰지 않는다 (사건이 끝없이 생기거나 늘어난다).
- 시작 걸음 (193): 첫 걸음의 시험점, BDF·NDF 걸음 안의 Newton, 시작 모드 탐침에서 우변이 `ConvergenceError`를 내면 간격을 줄여 다시 푼다. 새 부품은 풀 수 없는 상태에서 `ConvergenceError`를 던져야 이 처리를 받는다 (`ArgumentError`는 그대로 멈춘다).
- 같은 순간에 바뀌는 스위치 (190): 신호와 문턱을 비교하는 스위치는 감시 함수를 `threshold_guard`로 쓰고, `guard_directions`는 1, `crosses_from_rest`는 true로 둔다. 양쪽 방향 (0) 감시 함수는 다른 부품이 같은 순간에 사건을 내면 전환을 놓칠 수 있다. 아직 바꾸지 않은 부품은 `docs/reports/190-simultaneous-switches.md`의 "남은 한계"에 있다.
- 2상 유체 관에는 막힘 처리가 없어 임계 유량 너머에는 해가 없다. 2상 체적실 시험은 포화 액체 근처를 피한다.
- 자유 수면 (108, 108b): 벽 마찰 힘, 난류, 시간에 따라 변하는 유입 (규칙파는 됨), 불규칙파, 정해진 운동을 하는 몸, 옥트리는 없다.
- 표면 장력 (108d): 벽과 90°로만 만난다. 반지름에 칸 6개보다 적은 물방울은 확인하지 않았다. 멈춘 물방울은 오래 계산하면 천천히 흐른다 (보고서 108d).
- 떠 있는 몸 (108c): 하나만 된다. 벽에 닿으면 멈춘다. 물의 마찰 힘은 몸에 주지 않는다.
- 유동: 옥트리는 검사 체적 힘만 지원하고 VTK 출력은 오류를 낸다. BDIM κ1 식은 2π로 나누고, 압력 면 적분은 이번 단계 압력 하나를 쓴다 (평균하면 저항 +58%).
- 루트 `test/runtests.jl`은 패키지 시험을 패키지마다 별도 모듈에서 돌린다 (이름 충돌 때문).

## 9. 최근 작업 요약 (2026-12-17 ~ 12-19)

| PR | 내용 |
|---|---|
| #46 | DFG 3D-3Z 옥트리 몸 근처 H/128: c_D,max +9.3% → +6.1% |
| #47 | lib_electrical 정리 규칙 시험 실패 고침 |
| #45 | 계획표 `docs/plan.md` |
| #44 | Driveline 206d~208: LSD, 하중·차량, 체인·벨트·막대·전지·전동기·크랭크 15개 |
| #43 | 106·107: 3D 유동 비정상 흐름, 움직이는 몸, 옥트리 격자 |
| #42 | 206c 공통 풀이기: 변속 중 클러치 동시 잠김 (CR-CR 2~4단) |
| #41 | 유압 기본 유체 Skydrol LD-4 |
| #39, #40 | 103b 구조 영향 기준 defeaturing |
| #38, #36, #34, #29, #28, #25 | Fluids Pipe (IL), Pipe (TL), 고정 용량 펌프·모터 (IL) |
| #30, #27 | 밸브 409, 410 (작동기·서보 실린더, 유량 분배기, 팽창 밸브) |
| #23, #24, #26 | Driveline 변속기 6종, 기존 블록 `.ssc` 맞추기 |
| #21, #22, #32 | 굽은 관 Pipe Bend (TL, G, MA) |
| #18 | 작업 폴더 부품 등록 함수, Electrical 176 + Battery 13 |
| #3~#9 | 3D 기반, 기구 동역학, 열전도, 구조, 유동, 좌굴 |
