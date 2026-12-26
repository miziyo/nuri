# 끝난 3D 작업 목록

작업 번호로 무엇을 만들었고 어느 보고서를 볼지 찾는 표다. 새 작업이 끝나면 한 줄을 더한다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 3D 작업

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
| 137n | 유동: 방의 기준을 끝까지 풂 (2026-12-26) | 코드는 그대로 (벤치마크의 판정 기준을 바꿈) | 전의 기준 (`radiation_room_fine`)은 난류 에너지가 덜 풀린 값이었다. 사용자의 결정으로 끝까지 푼 풀이 (`radiation_room_settled`)를 기준으로 쓴다. 바닥 +4 %, 천장 +6 %는 한계 안, 옆벽 −19 %는 **불합격**. 전의 기준은 값만 적는다. 벽 옆 계산식 세 가지를 시험했고 넣지 않았다 |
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

## 2026-12-17 ~ 12-19의 PR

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
