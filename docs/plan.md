# 계획표 (2026-12-18)

사용자 요청 (2026-12-18): "github에 뭐를 할지에 대한 계획표도 백업하고".
이 문서는 끝난 일과 남은 일을 한 장에 모은다. 자세한 기록은 아래 문서에 있다.

- 전체 단계와 결정: [`ROADMAP.md`](../ROADMAP.md)
- 진행 기록: [`progress.md`](progress.md), 인수인계: [`handoff.md`](handoff.md)
- 1D 작업 폴더 규칙과 진행: [`lanes/`](lanes/README.md)
- 3D 자동 해석 방식: ROADMAP "3D 자동 해석 방식", 작업 문서 `docs/tasks|reports/1NN-*.md`

## 1. 한눈에

| 분야 | 상태 | 다음 |
|---|---|---|
| 1D (Simscape 블록) | 787 / 1,096 블록 (71.8%) | 남은 309개를 작업 폴더 4개가 병렬로 만든다 |
| 3D | 기반, 기구, 열전도, 구조, 유동, 자유 수면, STEP 가져오기 병합 | 유동 정확도 → 자유 수면 이어서 하기 → STEP CAD 이어서 하기 → GUI |

## 2. 1D: 라이브러리별 진행

숫자는 재고표 `docs/simscape-inventory.csv`의 벤치마크 열이 채워진 줄 수다 (2026-12-18 main 기준).
작업 폴더 수는 그 폴더의 `docs/lanes/lib_*.md` 값이다.

| 라이브러리 | 재고표 완료 / 전체 | 작업 폴더 | 작업 폴더 완료 / 전체 | 남은 일 |
|---|---|---|---|---|
| Simscape Foundation | 294 / 294 | (끝남) | | 없음 |
| Simscape Driveline | 154 / 196 | `lib_driveline` (200–299) | 137 / 164 | 9-Speed 변속기 (도그 클러치), 남은 엔진·차량 블록, Simscape 비교 대기 (200~205) |
| Simscape Electrical | 177 / 286 | `lib_electrical` (300–399) | 176 / 285 | 변환기, 전기 기계 일부, 나머지 반도체. Simscape 비교 대기 다수 |
| Simscape Battery | 13 / 16 | `lib_electrical` | 13 / 16 | 남은 3개 |
| Fluids 밸브·오리피스 (모든 분야) | 132 / 132 | `lib_fluid_valves` (400–499) | 132 / 132 | Simscape 비교 대기 400 (V1, V2), 402 (D1, D2) |
| Fluids 나머지 (관, 펌프, 탱크 등) | 17 / 172 | `lib_fluid_systems` (500–599) | 16 / 172 | 접합부, 관, 작동기, 펌프·모터, 탱크·축압기, 터보 기계, 열교환기, 저압 블록 |

1D 진행 방식 (2026-12-17 사용자 결정, "일단 만들고 최적화"):

1. 클라우드 스레드가 작업 폴더마다 같은 식 블록을 묶어 만든다 (작업당 5~15개).
2. 작업마다 바뀐 부분 시험만 돌린다 (`test/run_changed.jl`). 전체 시험은 하루 한 번.
3. Simscape 비교는 PC 큐 (`benchmarks/matlab/run_queue.m`)에 모아 PC에서 몰아서 돌린다.
4. 블록을 모두 만든 뒤에 ROADMAP "옵션 목록" (표·열 마찰, 고장 등)과 "개선 목록" (속도)을 한다.

1D 다음 순서:

1. 남은 블록 309개 완성 (Fluids 나머지가 가장 많이 남았다: 155개).
2. PC 큐의 Simscape 비교를 모두 통과시킨다.
3. 옵션 목록 (선택 사양) → 개선 목록 (속도, Simscape보다 빠르게).
4. OpenModelica (DASSL) 비교.

## 3. 3D: 끝난 것

| 작업 | 내용 | 패키지 |
|---|---|---|
| 101 | 공통 기반: 자동 설정 기록 (`"auto"`와 이유), SDF 형상·CSG·STL, 옥트리 배경 격자, 잘린 칸, 특징 찾기 | NuriCore, NuriGeometry, NuriGrid3D |
| 060, 060b | 3D 기구 동역학 첫 묶음과 1D 연결 (Multibody Interface) | NuriMultibody |
| 102 | 3D 열전도 (잘린 칸 Q1, Nitsche), 영향 기준 defeaturing. 함정 벤치마크 통과로 자동 지우기 켬 | NuriHeat3D |
| 103 | 구조 선형·큰 변형, 큰 변형 자동 판단 | NuriSolid3D |
| 103b | 구조 영향 기준 defeaturing (쌍대 해). 함정 벤치마크 통과로 자동 지우기 켬 | NuriSolid3D |
| 105 | 선형 좌굴 하중 계수와 자동 좌굴 검사 | NuriSolid3D |
| 104 | 비압축성 유동 (균일 격자 + BDIM 몰입 경계). 공동, 구, DFG 3D 통과 | NuriFlow3D |
| 106 | 비정상 힘 기록, 움직이는 몸 | NuriFlow3D |
| 107 | 옥트리 위 유동 1차 | NuriFlow3D |
| 108 | 자유 수면: 물·공기 2상 (VOF), 댐 붕괴·출렁임, 케이스 표 `[free_surface]` (2026-12-22) | NuriFlow3D |
| 108b | 자유 수면의 유입·유출: 수로, 위어, 물 채우기 (2026-12-22) | NuriFlow3D |
| 108c | 물에 떠 있는 강체: 물과 몸을 한 번에 풂, 케이스 표 `[floating]` (2026-12-22) | NuriFlow3D |
| 108d | 자유 수면의 표면 장력, 물 도형의 처음 속도 (2026-12-22) | NuriFlow3D |
| 108e | 자유 수면의 파도 만들기와 흡수 경계 (2026-12-22) | NuriFlow3D |
| 109 | STEP CAD 가져오기: B-rep 읽기, 조립품, 단위, 닫힌 표면, 빠른 거리 (2026-12-22) | NuriGeometry |
| 110 | STL·STEP 형상의 모서리를 정확히 자르기: 열전도 STEP 판이 CalculiX와 0.0067 K (2026-12-22) | NuriGeometry, NuriHeat3D |
| 111 | CAD 면 번호로 경계 조건 주기: 열전도와 구조, 굽은 면의 압력과 고정 (2026-12-22) | NuriGeometry, NuriHeat3D, NuriSolid3D |
| 112 | 구멍 가장자리 응력을 CalculiX와 비교, 구조도 형상을 정확히 자르기, 빠른 풀이기 (2026-12-22) | NuriGrid3D, NuriHeat3D, NuriSolid3D |
| 113 | 구조: 최대 응력 근처의 요소만 자동으로 나누기, 믿을 수 없는 응력 경고 (2026-12-22) | NuriSolid3D, NuriGeometry |

defeaturing 자동 지우기: 열전도와 구조는 켬. 유동은 추천만 한다 (2026-12-18 사용자 결정. 몸 표면이 no-slip이라 지금 틀로는 영향을 추정할 수 없다).

## 4. 3D: 다음 순서

1. **유동 정확도:** DFG 3D-3Z (Re 100) c_D,max가 H/128 옥트리에서 기준보다 +6.1% (2026-12-19, PR #46. H/64는 +9.3%). 1차 수렴이라 3% 안에는 H/256 또는 몸 근처 2차 정확도 개선이 필요하다.
2. **자유 수면:** 작업 108, 108b~108e로 1차, 유입·유출, 떠 있는 몸, 표면 장력, 파도가 끝났다 (VOF). 이어서 할 일: 떠 있는 몸 넓히기 (계류 줄부터), 옥트리 (`handoff.md` "자유 수면 이어서 하기").
3. **STEP CAD 가져오기:** 작업 109~113으로 끝났다 (면 번호 경계 조건, 구멍 응력 비교, 응력 기준 요소 나누기 포함). 이어서 할 일: 믿을 수 없는 자리를 빼고 최대 응력 찾기, 유동의 면 번호, 남은 STEP 형식 (`handoff.md` "STEP CAD 이어서 하기").
4. **GUI:** 같은 API를 부르는 화면. 지금은 결과 뷰어 (`viewer/`, 그래프 + 3D 장면)가 PR #2에 있다.

그 밖에 남은 단계 (ROADMAP 표):

- 6단계 연성: 0D-1D, 1D 배관–3D 유동 경계, 유체-고체 열전달, FSI.
- 7단계 형상 맞춤 격자 기준 경로 (Gmsh 가져오기), 대리 모델 타입.
- 유동 defeaturing의 영향 추정 (쌍대 NS 풀이, Dirichlet 특징 이론): 사용자가 추천만 유지로 정해 보류.

## 5. 이 문서 고치기

- 작업 폴더 스레드는 이 문서를 고치지 않는다 (`docs/lanes/README.md` 파일 소유 규칙).
- 하루 한 번 `progress.md`를 고칠 때 이 문서의 숫자와 다음 순서도 함께 고친다.
