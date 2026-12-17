# 인수인계 (2026-12-16)

이 문서는 다음 작업자 (사람 또는 에이전트)가 바로 이어서 일할 수 있게 지금 상태, 결정, 규칙, 다음 할 일을 모은다.
자세한 진행은 `docs/progress.md`, 전체 계획은 `ROADMAP.md`, 구현 규칙은 `AGENTS.md`에 있다.

## 1. 프로젝트

- **Nuri** (임시 이름): 순수 Julia로 만드는 CAD/CAE 모노레포다. 패키지는 `packages/` 아래 NuriCore, NuriHeat, NuriNetwork, NuriODE, NuriSystem이다.
- 지금 목표: Simscape 1D 블록 전체를 Simulink보다 빠르고 정확하게 구현한다. 지금은 **기능 먼저** 단계다 (속도 측정은 나중 개선 단계에서 한다).
- 블록 재고표: `docs/simscape-inventory.csv` (블록마다 벤치마크 열을 채운다).

## 2. 지금 상태

- 마지막 병합: 059h Pipe (2P), 기계 변환기 2개 (2P) (main, 2026-12-18). 벤치마크 4,395개 통과. 전체 시험은 나누어 모두 통과 (보고서 059h).
- 블록 완료: Foundation 292 / 294 (99.3%), 전체 325 / 1,096 (29.7%). 남은 Foundation 블록은 Multibody Interface 2개다.
- 유체 묶음 7 (등온 액체 17개, 유압 23개)과 묶음 8 (기체, 열유체, 습공기, 2상 유체 76개)이 끝났다.
- 진행 중인 작업 브랜치: 없음. 059a, 059b (열액체 17개), 059c (기체 15개), 059d (기체 3개), 059e1 (습공기 10개), 059e2 (습공기 센서 4개), 059e3a (습공기 원천 2개와 분리기), 059e3b (체적실 S 포트, Moisture Source, Trace Gas Source), 059f (Pipe (MA), 기계 변환기 2개 (MA)), 059g1 (2상 유체 분야와 블록 10개), 059g2 (2상 유체 물성 센서 4개), 059g3 (2상 유체 원천 2개)가 병합됐다. 059h (Pipe (2P), 기계 변환기 2개 (2P))도 병합됐다.

## 3. 다음 할 일

1. (완료, 2026-12-18) 유체 묶음 8 (기체 18개, 열유체 17개, 습공기 22개, 2상 유체 19개, 모두 76개)을 전부 구현한다 (사용자 결정 2026-12-15). 순서: 열액체 → 기체 → 습공기 → 2상 유체. 작업 나눔 059a~059h는 `docs/progress.md` "남은 순서"에 있다.
2. 059a (열액체 분야와 기본 블록 14개)는 끝났다. 설계는 `docs/tasks/059a-thermal-liquid-basic.md`에 있다: 포트마다 동반 온도 절점 `이름#T`, IAPWS 기본 물 표 (사용자 결정 2026-12-15), 유량 법칙의 역함수 꼴, Newton 보정 한도 `limit_newton_step!`. 기체·습공기·2상 유체도 같은 절점 방식을 쓴다. 059b (Pipe (TL), 기계 변환기 2개)도 끝났다 (`docs/tasks/059b-pipe-tl-converters.md`). 059c (기체 분야와 기본 블록 15개, `docs/tasks/059c-gas-basic.md`)도 끝났다: 완전 기체만, 부품 야코비안은 자동 미분 수 `LocalDual`, 국부 조임의 Newton 걸음 비율. 반완전·실제 기체는 옵션 목록 ⑮. 059d (Pipe (G), 기계 변환기 2개 (G), `docs/tasks/059d-gas-pipe-converters.md`)도 끝났다: 포트마다 막힘 압력과 단열 온도, `LocalDual{8}`, 관 Newton 걸음 비율. 059e1 (습공기 분야와 기본 블록 10개, `docs/tasks/059e1-moist-air-basic.md`)도 끝났다: 동반 습도 절점 `이름#W`, 공개 물성식 표를 Simscape에도 넣어 비교, 수송 물성은 몰분율로 섞음, 시험 출력 시각을 흐름 뒤집힘에서 뗌. 059e2 (센서 3개와 Measurement Selector, `docs/tasks/059e2-moist-air-sensors.md`)도 끝났다: 습구 온도는 내부 미지수, 정적 기록 P2로 센서 출력 125개 확인. 059e3a (압력·유량 원천, 분리기, `docs/tasks/059e3a-moist-air-sources.md`)도 끝났다: 등엔트로피 일률은 ∫dh/T 표, 0 유량 근처가 굳지 않게 시험 모델의 층류 비 0.1, 기준해 뉴턴은 흐름 뒤집힘에서 감쇠 없는 예비 단계. 059e3b (`docs/tasks/059e3b-moist-air-moisture-sources.md`)도 끝났다: S 포트 = 새 영역 T, x_w / Φ, ṁ_w. 부품 안의 포트를 `parameter_domain`으로 묶어 습공기 매개변수를 잇는다. Simscape 포트: 입력 모드 체적실의 S = R4, Moisture Source의 S = L1, 입력 R1 M, R2 T. 059f (`docs/tasks/059f-moist-air-pipe-converters.md`)도 끝났다: 체적실·관·변환기가 응결과 체적 식 함수를 함께 쓴다. Simscape 포트: 관 L1 A, L2 H, R1 B (S = L3은 미확인). 병진 변환기 L1 A, L2 C, L3 H, L4 S, R1 R. 각도 입력 회전 변환기 L1 A, L2 각도, L3 C, L4 R. 각도 입력이어도 dV/dt는 축 각속도다. 059g1 (`docs/tasks/059g1-two-phase-basic.md`)도 끝났다: 동반 에너지 절점 `이름#U` (u, Φ), IAPWS-IF97 물 표 (ũ 정규화 격자), Simscape `densityDerivatives`와 같은 밀도 미분표, 체적실은 ρ 상태와 시간 상수 보정. 시험 체적실은 포화 액체 (ũ ≈ 0) 근처를 피한다 (기준해가 매우 느려짐). 059g2 (`docs/tasks/059g2-two-phase-sensors.md`)도 끝났다: 센서 출력은 절점 (p, u)의 대수 함수, 포화 압력은 온도 표의 포화 행을 거꾸로 읽음, 정적 기록 P2. 059g3 (`docs/tasks/059g3-two-phase-sources.md`)도 끝났다: 부피 유량 식은 ṁ v_out − V = 0으로 쓴다, 작은 부피 유량에서 해가 둘이다, Simscape 압력 입력 기본 단위는 MPa. 059h (`docs/tasks/059h-two-phase-pipe-converters.md`)도 끝났다: 변위 입력 변환기는 시작 변위를 t = 0의 입력값으로 받는다 (시작 질량), 2상 관에는 막힘 처리가 없어 임계 유량 너머에는 해가 없다, 마지막 체적실에는 배출구를 둔다.
3. 묶음 8과 Foundation이 끝나면 3D로 간다 (사용자 말 2026-12-15 "그리고 나서 3D가 되겠다만"). 그때 3D 범위와, Driveline·Electrical·Fluids·Battery 라이브러리를 3D 뒤로 미루는지 사용자에게 묻는다.
4. 2026-12-19 13:00에 Codex (구현 에이전트)가 돌아온다. 그 뒤에는 Codex가 명세를 구현하고 검수 에이전트가 검수한다. 그 전까지는 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).

## 4. 사용자 결정 (유효)

| 결정 | 날짜 | 내용 |
|---|---|---|
| 기본 형태 먼저 | 2026-12-13 | 블록의 기본 형태를 먼저 만든다. 선택 사양 (표 마찰, 열 마찰, 고장 등)은 ROADMAP 옵션 목록으로 미룬다. 작업이 커지면 나눈다. |
| 기능 먼저 | 2026-12-14 | 056부터 시간 측정과 교대 실행을 하지 않는다. 정확도 검사만 한다. |
| 직접 구현 | 2026-12-14 | Codex가 없는 동안 검수 에이전트가 구현, 검수, 문서를 모두 맡는다. |
| 깨끗하면 병합 | 진행 중 | 검수가 깨끗하면 묻지 않고 병합하고 다음 작업을 시작한다. 기준 변경, 범위·묶음 변경, 문제가 있는 병합만 사용자에게 묻는다. |
| 묻지 않고 진행 | 2026-12-18 | "일단 잘 되면 그 계속해서 묻지 않고 계속 진행한다", "문제여도 수정할 수 있다면 수정하고 진행한다 생각하셈". 고칠 수 있는 문제는 고치고 다시 검증해 병합한다. 합격 기준을 느슨하게 하는 것은 고침이 아니다. |
| 블록 세부는 스스로 | 진행 중 | 블록별 세부 결정은 스스로 하고 이유를 문제 기록에 남긴다. 묶음 단위만 묻는다. |
| 묶음 8 범위 | 2026-12-15 | 묶음 8은 남은 76개 전부. 순서는 의존 관계로 정한다 (열액체 → 기체 → 습공기 → 2상). 그 뒤 3D. |
| 진행 기록 | 2026-12-14 | 단계가 바뀔 때마다, 병합할 때마다 `docs/progress.md`를 고치고 푸시한다. |

## 5. 작업 절차 (검수와 병합)

1. 명세 `docs/tasks/NNN-이름.md`를 쓰고 브랜치 `task/NNN-이름`을 만든다.
2. 구현과 단위 테스트 (`packages/*/test/`)를 쓴다. 벤치마크는 `benchmarks/`에 독립 기준해 (MATLAB ode89, 손으로 푼 식)와 같은 블록의 Simscape 모델을 둔다. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.
3. 전체 테스트 (약 58분)와 벤치마크 (약 27분)를 동시에 돌린다:
   - `julia --project=. -e "using Pkg; Pkg.test()"`
   - `julia --project=. benchmarks/run.jl`
4. 벤치마크 출력을 이전 기록과 비교한다 (`build_s`, `Test Summary`, `Nuri benchmarks`, `EXIT` 줄은 뺀다). 기존 줄이 바뀌면 원인을 찾는다.
5. 문제 기록 `docs/problems/NNN-이름.md` (표: 번호 | 단계 | 문제 | 원인 | 해결 방법 | 상태)와 보고서 `docs/reports/NNN-이름.md`를 쓴다.
6. ROADMAP 행에 **완료**를 적고, 재고표의 벤치마크 열을 채운다.
7. 공개 저장소 검사: 개인 이메일, 사용자 절대 경로, 비밀 값이 없어야 한다. 정리 규칙 테스트를 돌린다:
   `julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'`
8. 파일을 이름으로 골라 커밋하고 `git merge --no-ff`로 main에 병합한 뒤 `docs/progress.md`를 고치고 푸시한다.

## 6. 지켜야 할 규칙

- 저장소는 **공개**다. 개인 이메일, 사용자 절대 경로, API 키를 커밋하지 않는다. 커밋 이메일은 GitHub noreply 주소를 쓴다.
- MathWorks 파일과 Simscape `.ssc` 본문을 저장소에 넣지 않는다. 식은 우리 기호로 다시 쓴다. MathWorks 예제 자료는 `local/`에만 둔다.
- 코드 규칙은 `AGENTS.md`를 따른다 (한국어 주석과 문서, 영어 식별자, 공개 함수 docstring에 식, `if ... throw` 검사, BOM 없는 UTF-8).
- 일부 파일은 CRLF 줄 끝을 쓴다 (`ROADMAP.md`, `docs/simscape-inventory.csv`, `docs/progress.md`, `NuriNetwork.jl`, `network_case.jl`, `runtests.jl` 등). 고칠 때 줄 끝을 유지한다.
- MATLAB:
  - `sim(model, 'TimeOut', 60~120)`을 쓴다.
  - Simscape 풀이기 설정에서 RelTol × 일관성 계수 ≥ 1e-14를 지킨다.
  - MATLAB을 닫거나 강제로 끄면 그 세션이 임시 폴더에 남긴 Simulation Data Inspector `.dmr` 파일을 지운다 (2026-12-15 사용자 요청; 230 GB가 쌓인 적이 있다). 실행 중인 세션의 파일은 지우지 않는다.
- 사용자에게 보이는 글은 한국어, 짧은 문장 (ASD-STE100 약 80%)으로 쓴다. 사용자는 휴대폰으로 읽는다. 질문은 선택지와 함께 글로 쓴다.

## 7. 알려진 한계와 미룬 일

- ROADMAP **옵션 목록**: 미룬 선택 사양 (⑬ 유압 압력 범위 검사 경고 모드, 미지정 시작값 등).
- ROADMAP **개선 목록**:
  - ⑨ BDF 걸음 선택의 희소·밀집 민감도 (058c).
  - ⑩ 종속 상태 검출: 058e에서 최대곱 매칭 척도로 고쳤다. 구조적으로 특이한 망 안의 작은 항은 허용 오차 사다리로 1/R ≳ 1e-14까지만 처리한다.
- 고장 (Fault) 기능은 옵션 목록에 있다 (053).

## 8. 최근 작업 요약

| 작업 | 내용 |
|---|---|
| 058f | 유압-기계 변환기 2개 (병진, 회전; 압축성 있음·없음, 변위 계산·입력). 기준해와 1.5e-9, Simscape와 2.7e-9 안 |
| 058e | 종속 상태 검출의 척도 수정 (NuriCore `matching_scaling`, MC64 방식). 센서 + 큰 저항 회로가 R = 1e20까지 돎 |
| 058d | 유압 분야와 블록 21개 |
| 058a~058c | 등온 액체 분야, Pipe (IL), 기계 변환기 3개 |
| 057a~057f | AB 회전, PB 병진 블록과 마찰, 구동기, Wheel and Axle, Cam and Follower |
