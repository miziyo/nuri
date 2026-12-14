# ROADMAP — Nuri (임시 이름)

무료 오픈소스 AI-Native 통합 CAD·CAE·CFD 플랫폼. 핵심은 순수 Julia로 구현한다.

## 설계 원칙

1. **모듈형:** 저장소 하나에 Julia 패키지 여러 개(`packages/`). 필요한 패키지만 설치한다.
2. **AI-Native:** 모든 기능은 케이스 파일(TOML)과 CLI로 실행한다. GUI는 같은 API를 호출한다.
3. **알고리즘 교체:** 기법과 솔버는 타입이다. 케이스 파일에서 이름을 바꾸면 기법이 바뀐다.
4. **자동 V&V:** 벤치마크를 통과해야 단계가 끝난다. 목록은 `docs/benchmarks.md`.
5. **작은 작업:** 작업 하나는 파일 몇 개 수준이다. 명세는 `docs/tasks/`.

## 용어

- **0D:** 공간 분포가 없는 집중 모델 (탱크, 밸브, 열용량). 시간만 변수다.
- **1D:** 시스템 해석. 부품 네트워크이며, 배관은 축 방향으로만 푼다 (Amesim, GT-SUITE, Modelica 종류).
- **2D·3D:** 격자 기반 장(field) 해석 (FVM, FEM).

## 검증 3단계

1. **코드 검증:** 해석해 또는 제조해(MMS). 격자 수렴 차수를 확인한다.
2. **표준 벤치마크:** 문헌 기준값과 비교한다. 허용 오차는 숫자로 정한다.
3. **코드 간 비교:** 무료 솔버(OpenFOAM, CalculiX, EPANET, OpenModelica) 결과와 비교한다.

## 단계

| 단계 | 내용 | 완료 조건 (벤치마크) | 상태 |
|---|---|---|---|
| 0 | 저장소 뼈대, 테스트·벤치마크 틀, 케이스 파일, CLI 뼈대 | 테스트 통과, CLI 실행 | 명세 001 |
| 1 | FVM 기반: 막대 열전도 (정상 → 비정상) | 해석해·MMS 2차 수렴 | 명세 002 (정상) |
| 2 | 0D·1D 시스템 해석: 블록 시스템 (아래 "시스템 구조"). 첫 물리 분야는 열회로망 | 아래 2단계 작업 표 | 004~039 완료, 다음은 묶음 3의 나머지 (Dog Clutch의 dynamicmodal·clutch 모델, Synchronizer, Translational Detent geometry 방식: 암호화된 블록은 검은 상자 시험) (기계 직선·회전, 자기, 열, 신호, 기어) (014~018: 2026-11-25 사용자 결정, 016 블록 계산 속도는 015에서 나눔). 2026-11-26 사용자 결정: Simscape 1D 블록 전체가 목표 (`docs/simscape-coverage.md`) |
| 3 | 1D 배관 유동: 배관·펌프·밸브·탱크, 정상 네트워크 → 과도(수격) | EPANET Net1~3, Joukowsky 수격 | 2단계 Simscape 묶음 7(액체 유압)에 합침 (2026-11-26) |
| 4 | 2D 격자, 2D 열전도, 2D 선형 탄성 FEM | MMS, 패치 테스트, NAFEMS LE1 | 예정 |
| 5 | 2D 비압축성 유동 | Ghia 공동 유동, DFG 원통 2D-1~3 | 예정 |
| 6 | 연성: 0D-1D, 1D 배관–2D/3D 유동 경계, 유체-고체 열전달, FSI | 연성 해석해, MIT Benchmark 2001, Turek-Hron | 예정 |
| 7 | 3D 확장, Gmsh 격자 가져오기 | DFG 3D 원통 | 예정 |
| 8 | CAD 형상 커널, GUI | 별도 계획 | 예정 |

## 목표와 진행 방식 (2026-11-27 사용자 결정)

- **목표:** 남은 단계를 순서대로 모두 완성한다: 2 (Simscape 1D 블록 전체, 배관 유동 포함) → 4 → 5 → 6 → 7 → 8.
- **완료 조건:** 기능마다 공개 검증 문제를 크기와 상관없이 모두 모아 통과한다. 출처: (가) 상용 검증 예제 (Ansys Verification Manual의 목표값, Simscape/Simulink 예제), (나) 오픈소스 솔버를 직접 실행한 결과 (OpenFOAM은 BARAM, OpenModelica, CalculiX, EPANET. 공식 배포판만 설치), (다) 문헌 벤치마크 (NAFEMS, DFG, Ghia, ARGESIM, Turek-Hron 등). 단계를 시작할 때 검수 에이전트가 목록을 조사해 `docs/benchmarks.md`에 적는다. 속도 비교는 `docs/timing-method.md`를 따른다.
- **진행 방식:** 작업 나누기, 식과 기본값, 시험 문제, 판정 한계, 명세, 검수, 문제 기록은 검수 에이전트가 정한다. 구현은 구현 에이전트가 한다. 보고는 짧게 한다 (끝난 것과 숫자 몇 개).
- **사용자에게 묻는 것:** (1) main 병합, (2) 합격 기준의 변경이나 완화, (3) 단계나 묶음이 바뀔 때 범위 확인.
- **이유:** 단계마다 원리를 이해하고 승인하는 과정이 병목이 되었다 (2026-11-27).

## 시스템 구조 (2단계, 2026-11-11 사용자 결정)

Simulink + Simscape 방식이다. 최상위 개념은 **블록**이다. 블록은 입력 포트, 출력 포트, 내부 상태를 가진다.

| 블록 종류 | 내부 | 예 | 연결 방식 |
|---|---|---|---|
| 신호 블록 | 수식 또는 ODE. 신호는 한 방향으로 흐른다 | 게인, 적분기, 제어기, 0D 탱크 | 모델 교환 |
| 물리 회로망 블록 | 절점 해석. 연결에 방향이 없다 | 열회로망, 배관 네트워크 | 모델 교환 |
| 장(field) 블록 | FVM·FEM 솔버 | 막대 열전도, 2D·3D 솔버 | 연동 해석 |

- **모델 교환:** 블록이 `dx/dt`를 제공한다. 중앙 적분기가 모든 상태를 함께 적분한다.
- **연동 해석 (co-simulation):** 블록이 자기 솔버로 스스로 전진한다. 정해진 시각마다 포트 값만 교환한다.
- 두 방식은 FMI 표준의 개념을 따른다. 2D·3D 솔버는 포트만 정의하면 기존 시스템에 연결된다.

### 2단계 작업

| 작업 | 내용 | 벤치마크 |
|---|---|---|
| 004 | 블록 인터페이스, 신호 연결, 실행 순서, 고정 시간 단계 적분기 | 1차 지연 계단 응답, 질량-스프링-댐퍼 해석해 |
| 005 | 001~004 코드의 가독성 정리 (동작 변경 없음) | 정리 전후의 벤치마크 출력이 문자 단위로 같음 |
| 006 | 물리 회로망 블록 (열저항, 열용량, 열원, 고정 온도) | RC 회로 해석해, 저항 사슬 = 002 FVM 결과 |
| 007 | 장 블록: 003 막대 솔버를 블록으로 감싸고 0D 블록과 연동 | 막대 + 집중 열용량 연성. 일체형 기준해와 비교 |
| 008 | 비선형 열 부품(복사), Newton 반복법 | 복사 평형, 복사 차폐, 복사 냉각 해석해 |
| 009 | 블록 사이의 대수 루프 처리 (Newton) | 대수 루프의 해석해 |
| 010 | 고정 차수 BDF 강성 적분기 (가변 단계, 새 패키지 NuriODE), LU 분해 | IVP Test Set: VDPOL, ROBER, HIRES. MATLAB `ode15s`와 정확도 비교 |
| 011 | 가변 차수 BDF, 큰 희소 문제 (RCM 재정렬, 띠 행렬 LU, 열 묶음 차분 야코비안) | MEDAKZO, 2D 열전도 100~10,000 미지수. 정확도 비교와 같은 정확도에서 `ode15s`보다 빠름 |
| 012 | NDF 공식 (선택 사항, 기본은 BDF 유지), 진동 강성 문제 BEAM | IVP Test Set(VDPOL, ROBER, HIRES, BEAM)과 011 문제에서 `ode15s`와 비교, 같은 정확도의 NDF/BDF 시간 비 |
| 013 | 블록 시스템 경로의 속도 개선 (배열 재사용, 야코비안 구조 자동 추출, 희소 열회로망) | 열 격자 100~10,000 절점, 건물 10~100방(비례 제어), TwoMasses. Simulink/Simscape(daessc, ode15s)와 같은 허용 오차의 정확도, 같은 정확도의 속도. main 대비 속도 |
| 014 | 비강성 가변 간격 풀이기 Dormand–Prince 5(4) (`ode45`와 같은 방법), 밀집 출력 | DETEST D1~D5(케플러 궤도, 정확한 해), Arenstorf 궤도(주기 해), Pleiades(IVP Test Set 기준값과 출판 DOPRI5 실행 통계). 같은 방법인 MATLAB `ode45`와 정확도·속도 비교 (`docs/timing-method.md`) |
| 015 | 이벤트 구동 방식(event-driven)의 이벤트 처리: 감시 함수, 이벤트 위치 찾기, 상태 재설정, 모드 전환, 풀이기 재시작. 가변 간격 풀이기(dopri5, bdf, ndf)만 지원. Switch 블록. NuriODE와 NuriSystem 두 층 | ARGESIM C21 튀는 공 (순간 충돌, 연속 접촉): 해석해의 충돌 시각, 검사 5개를 통과한 자체 고정밀 기준해(닫힌 해), 출판된 Simulink·Modelica 해답은 확인과 참고용. 속도는 같은 층끼리 두 쌍: NuriODE ↔ MATLAB `ode45`·`ode15s` + `Events`, NuriSystem ↔ Simulink (2026-11-25 사용자 결정) |
| 016 | 블록 계산 속도: 블록을 구체 타입별 묶음으로 모아 우변과 출력 계산의 동적 호출과 할당을 없앤다 (2026-11-25 사용자 결정: 구조 개선, 타입 고정 목록, Simscape 같은 1D 해석 지향). 패키지 미리 컴파일 작업으로 첫 실행 시간도 줄인다 | 015의 C21 `events_system` 모든 쌍(연속 접촉 DOPRI5 ↔ Simulink `ode45` 포함)이 같은 정확도에서 시간 비 중앙값 1.0 이하. 013 열 격자·건물 Simscape 비교 합격 유지. main 대비: 블록 종류 2개 이상 모델 0.9배 이하, 1개 모델 1.05 × main + 3 µs 이하, 우변 할당 0 B, 첫 실행 main + 1.0 s 이하. 기존 예제·벤치마크 수치는 비트 단위로 그대로 |
| 017 | Simscape 묶음 1. 세 작업으로 나눈다 (문제 기록 017 1.23). **017a:** 가변 간격 `simulate`가 기록 시각에서 걸음을 자르지 않고 밀집 출력(보간)으로 기록한다. 사건 전 기록은 사건 전 모드로 계산한다. **017b:** 분야와 상관없는 흐름량·위치량 회로망 핵심, 기초 전기 부품(저항, 커패시터, 인덕터, 원천, 센서, 접지), 다이오드(이상, 구간 선형, Shockley 전체 곡선과 C21 차단형). **017c:** 고정 간격 풀이기(Euler, Heun, RK4)의 이벤트 처리: 걸음을 되돌리고(rollback) 이벤트 시각까지 짧은 걸음을 넣은 뒤 원래 격자로 돌아간다 (2026-11-25 사용자 결정. 걸음 끝에서 늦게 처리하면 최대 dt만큼 늦어 정확도가 낮다) | 017a: 기존 판정 기준 유지, 걸음 수가 기록 수와 무관, 사건 전 모드 기록. 017b: ARGESIM C21 다이오드 RLC 회로와 반파 정류기의 자체 고정밀 기준해(이상: BigFloat 닫힌 해, 나머지: 두 방법 비교), 같은 블록·같은 매개변수의 Simscape 모델은 교차 확인 (부품 회로 E1~E7 포함). 같은 정확도에서 Simscape보다 빠름 (BDF·NDF↔ode15s, 정류기 DOPRI5↔ode45. C21의 DOPRI5↔ode45는 보고만: 2026-11-27 사용자 결정, 문제 기록 1.36). 명세 `docs/tasks/017b-electrical-network.md`. **017a, 017b, 017c 완료** (017b, 017c 2026-11-27 병합, 문제 기록 1.45~1.49). 017c: 고정 간격 관측 차수(튀는 공, 다이오드 회로) |
| 018 | 구조 변경 이벤트 (최대 상태 공간 방식) | ARGESIM C21 줄이 느슨해지는 진자: 출판된 Simulink·Modelica 해답 |
| 019 | 회로망의 종속 상태 줄이기 (수치 지수 줄이기): 야코비안의 왼쪽 영공간으로 숨은 제약을 찾고 미분한 식으로 바꾼다. 순수 Julia 열 피벗 QR. 묶음 2의 한 절점 두 질량, 직렬 스프링, 기어의 준비 | 병렬 C, 직렬 L, RLC, 교류 원천 C의 닫힌 해 (DOPRI5·BDF·NDF). 017b 판정 유지. **완료** (2026-11-27 병합, 문제 기록 019 1.1~1.6) |
| 020 | 기계 직선·회전 기본 부품 16개 (질량·관성, 스프링, 감쇠기, 관성기, 힘·속도 원천, 센서), 블록 종류 `physical_network` | 닫힌 해와 같은 블록·같은 매개변수의 Simscape 모델 M1~M7, R1~R3. **완료** (2026-11-28 병합, 문제 기록 020 1.1~1.6) |
| 021 | 선형 기구와 이상 기어 (Gear Box, Lever, Wheel and Axle, Driveline Simple Gear, Rack & Pinion), 기계 모델의 Simscape 속도 비교 | 닫힌 해와 같은 블록·같은 매개변수의 Simscape 모델 G1, L1, W1, W2, S1, S2, P1, P2. 같은 정확도에서 Simscape보다 빠름 (M5, R2, G1, L1, P1). **완료** (2026-11-28 병합, 문제 기록 021 1.1~1.11) |
| 022 | 희소 회로망 코어: 비영 구조 기록, 최대 매칭과 SCC로 블록 하삼각(BLT) 분해, 블록별 LU (스칼라, 조밀, RCM + 띠), 희소 의존 구조. 작은 회로망은 조밀 경로 그대로. 023 열 블록의 준비 | 전기 RC 격자 100~10,000절점: 013 열 격자와 같은 정확도, 열 격자 대비 시간 비 2.5 이하 (2026-11-28 사용자 결정), Simscape 013 열 격자보다 빠름. 기존 결과 비트 단위로 그대로. **완료** (2026-11-29 병합, 문제 기록 022 1.1~1.11) |
| 023 | Simscape Foundation 열 블록 15개를 회로망 코어로 (열용량, 열저항, 대류, 전도, 복사, 가변 열저항, 원천, 센서). 기존 열 회로망과 013 모델은 그대로 둔다 (2026-11-29 사용자 결정) | 닫힌 해와 같은 블록·같은 매개변수의 Simscape 모델 H1~H6. 같은 정확도에서 Simscape보다 빠름 (H1, H2, H4, H6). **완료** (2026-11-29 병합, 문제 기록 023 1.1~1.9) |
| 024 | Simscape Foundation 자기 블록 12개 (릴럭턴스, 영구 자석 세 매개변수화, 가변 릴럭턴스, 전자기 변환기, 원천, 센서) | 닫힌 해와 같은 블록·같은 매개변수의 Simscape 모델 K1~K4. 같은 정확도에서 Simscape보다 빠름 (K1). **완료** (2026-11-29 병합, 문제 기록 024 1.1~1.7) |
| 025 | Simscape Foundation Reluctance Force Actuator (자기 ↔ 직선 운동, 간격 상태, 접촉 사건, 모드별 매끄러운 릴럭턴스 식) | 자체 BigFloat 기준해와 같은 블록·같은 매개변수의 Simscape 솔레노이드 모델 A1, A2, 튀어 나옴 닫힌 해. 같은 정확도에서 Simscape보다 빠름 (A1, A2). **완료** (2026-11-29 병합, 문제 기록 025 1.1~1.8) |
| 026 | Simscape Foundation 물리 신호 블록 중 스칼라 27개 (원천, 함수, 선형, 비선형, 끝점). 꺾이는 블록은 모드 고정과 감시 함수 | 닫힌 해·BigFloat 기준해와 같은 블록·같은 매개변수의 Simscape 모델 P1~P4. 같은 정확도에서 Simscape보다 빠름 (P2, P3, P4). **완료** (2026-11-30 병합, 문제 기록 026 1.1~1.8) |
| 027a | Simscape Foundation 물리 신호의 지연과 주기 추정기 6개 (Constant/Variable Delay, Constant Offset, RMS, Harmonic 2개). 과거 신호 값 보관(걸음별 마디, 사건에서 구간 분리), 가변 간격 방법의 최대 걸음 | 닫힌 해·단계법 기준해와 같은 블록·같은 매개변수의 Simscape 모델 D1~D3. 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 027 1.1~1.12) |
| 027b | Simscape Foundation 물리 신호의 이산·난수·반복 원천 5개 (Counter, Random Number, Uniform Random Number, Repeating Sequence, Asynchronous Sample & Hold)와 Integrator·Transfer Function의 재설정·외부 처음값. 사건 뒤 가장자리 검사 훅, 입력으로 처음 상태를 정하는 훅 | 닫힌 해 기준해와 같은 블록·같은 매개변수의 Simscape 모델 E1, E2 (난수는 Simscape와 비트 단위로 같음). 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 027 2.1~2.10) |
| 028 | Simscape Foundation 물리 신호의 벡터 블록 6개 (Concatenate, Dot Product, Sum of Elements, Selector, Three-Element Demux, Vector Norm)와 State-Space 다입출력. 벡터·행렬 신호는 연속한 스칼라 포트 묶음 (열 우선) | 닫힌 해 기준해와 같은 블록·같은 매개변수의 Simscape 모델 V1. 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 028 1.1~1.6) |
| 029 | Simscape Foundation Slider-Crank, Rotational·Translational Free End. 상태 의존 계수 부품의 종속 상태 줄이기 (크랭크에 관성을 단 연결: 상태가 바뀔 때 D = ∂ẋ/∂z만 다시 구함). 크랭크 속도 원천 (입력 구동 종속 상태)은 범위 밖 | BigFloat 기준해와 같은 블록·같은 매개변수의 Simscape 모델 SC1, SC2. 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 029 1.1~1.8) |
| 030 | Simscape Foundation Translational·Rotational Friction (매끄러운 식), Translational·Rotational Hard Stop의 구간별 모델 3개 (smooth, full undamped, full damped). 모드마다 매끄러운 식과 떠나는 조건의 감시 함수 | BigFloat 기준해 (사건 이분법)와 같은 블록·같은 매개변수의 Simscape 모델 F1, F2, H1~H3. 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 030 1.1~1.7) |
| 031 | Simscape Foundation Hard Stop의 instantaneous impact (mode chart) 모델. 회로망의 충격량 상태 되맞춤: 부품이 사건 순간의 상대 속도를 요청하면 단위 충격량 시험 (S)으로 관성들에 나눈다 (기어, 두 질량, 접촉 모드의 종속 상태 포함) | BigFloat 기준해 (사건 이분법과 충격량 되맞춤)와 같은 블록·같은 매개변수의 Simscape 모델 I1~I4. 같은 정확도에서 Simscape보다 빠름. **완료** (2026-11-30 병합, 문제 기록 031 1.1~1.9) |
| 032 | Simscape Driveline 마찰 클러치 다섯 블록 (Fundamental Friction Clutch, Logic-Controlled, Unidirectional, Loaded-Contact Rotational·Translational Friction). 암호화된 핵심의 동작을 검은 상자 시험 P1~P14로 정함. 잠김 진입은 031 되맞춤 (목표 0)과 되맞춤 뒤 모드 확정 | BigFloat 기준해 C1~C6와 같은 블록·같은 매개변수의 Simscape 모델 C1~C5 (C4는 회전 쌍둥이). 같은 정확도에서 Simscape보다 빠름. **완료** (2026-12-01 병합, 문제 기록 032 1.1~1.13) |
| 033 | Simscape Driveline Band Brake, Double-Shoe Brake (매끄러운 tanh 마찰, 한 포트), Disc Friction Clutch (032 마찰 클러치 핵심에 압력 입력). NuriODE DOPRI5·BDF·NDF의 자동 절대 허용치 선택 (Simulink AutoScaleAbsTol과 같은 뜻, 기본값 꺼짐, 속도 측정에서 켬) | BigFloat 기준해 D1~D4와 같은 블록·같은 매개변수의 Simscape 모델 D1~D4. 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.39). **완료** (2026-12-01 병합, 문제 기록 033 1.1~1.10) |
| 034 | Simscape Driveline Cone Clutch: PS 연결 (입력 N)과 conserving 연결 (직선 포트 S, 위치 상태, 뒤 멈춤과 링 멈춤). 클러치 모드와 연결 모드를 한 정수로 묶고, 링 접촉을 N < N_min과 N ≥ N_min으로 나눠 모드마다 일차 | BigFloat 기준해 K1~K4와 같은 블록·같은 매개변수의 Simscape 모델 K1~K4 (차이 1e-9 수준, mu_visc가 쓰이지 않음도 확인). 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.23). **완료** (2026-12-02 병합, 문제 기록 034 1.1~1.10) |
| 035 | 마찰 클러치 문턱 감시 함수: 문턱 입력이 있는 세 블록 (Loaded-Contact 둘, Disc)에서 마찰이 생기는 순간 (입력이 문턱을 올라 지남) 미끄럼이 반올림 수준이면 잠근다. 032·033에서 마찰이 에너지를 만들던 결함 (034 준비에서 발견, 미끄럼 최대 60 m/s)을 고침. 회로망 인터페이스 (점을 보는 `next_mode`, 모드를 받는 되맞춤 모드) | 재현 모델 세 개 (Simscape와 같이 두 축이 같이 돔, 최대 미끄럼 1.9e-10). 사건 수 C5 7, C6 6, D3 5 (사용자 승인). clutch·brake 10회차 속도 합격 (최대 0.39). **완료** (2026-12-02 병합, 문제 기록 035 1.1~1.4) |
| 036 | Simscape Driveline Disc Brake (암호화 소스, 검은 상자 시험으로 정한 법칙: Rotational Friction과 같은 Stribeck 식을 압력 P⁺ A R_m N에 비례시킴, 한 포트) | BigFloat 기준해 R1, R2와 같은 블록·같은 매개변수의 Simscape 모델 R1, R2. 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.56). **완료** (2026-12-02 병합, 문제 기록 036 1.1~1.4) |
| 037 | Simscape Driveline Rotational Detent, Translational Detent (암호화 소스, 검은 상자 시험으로 정한 법칙: 모든 노치의 표 점을 점마다 감아 정렬한 표 하나의 보간과 tanh 마찰, peak·표 방식, 같은 간격·각 벡터 배치. 꺾임은 표 구간 모드의 감시 함수로 찾음. 직선 geometry 방식은 다음 작업) | BigFloat 기준해 N1~N3 (꺾임 사건)과 같은 블록·같은 매개변수의 Simscape 모델 N1~N3. 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.26). **완료** (2026-12-02 병합, 문제 기록 037 0.1~1.1) |
| 038 | Simscape Driveline Dog Clutch, Two-mode (암호화 소스, 검은 상자 시험으로 정한 법칙: 논리 S == 1 또는 위치 z ≥ gap + overlap 이고 속도 차 < 5 rpm이면 운동량 보존 충격으로 잠김, S == 0 또는 z < gap이면 풂). 회로망 인터페이스: 시작과 사건 뒤의 모드 정리에서도 충격량 되맞춤 (부품이 고름, 기본 끔) | BigFloat 기준해 G1~G3과 같은 블록·같은 매개변수의 Simscape 모델 G1~G3. 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.091). **완료** (2026-12-02 병합, 문제 기록 038 0.1~0.10). 나머지 세 모델 (clutch, backlash, dynamicmodal)은 Synchronizer와 함께 다음 작업 |
| 039 | Simscape Driveline Dog Clutch, Dynamic with backlash (PS와 conserving 변속 연결. 암호화 소스, 검은 상자 시험으로 정한 법칙: 결합 u ≥ gap + overlap에서 이빨 틈 δ의 스프링·감쇠 토크, 링 멈춤·막힘 (이빨 정렬, 속도 차)·이빨 축 마찰). 모든 뜀과 꺾임을 모드 경계로 두고 이빨 번호를 모드에 저장. 037 Detent 회전 수 고침 (자유 회전에서 큰 걸음이 노치를 건너뛰던 결함) | BigFloat 기준해 BK1~BK3과 같은 블록·같은 매개변수의 Simscape 모델 BK1~BK3, Simscape 검은 상자 시험 9개 재현. 같은 정확도에서 Simscape보다 빠름 (10회차 최대 0.55). **완료** (2026-12-02 병합, 문제 기록 039 0.1~1.1). Dynamic modal, Friction clutch approximation, Synchronizer는 다음 작업 |
| 040 | Simscape Driveline Dog Clutch, Dynamic modal (conserving만. 암호화 소스, 검은 상자 시험으로 정한 법칙: u = gap + overlap에서 속도 차 ≤ 5 rpm이면 운동량 보존 충격으로 잠김, 아니면 막힘 스프링·감쇠, 반발 0 충돌 링 멈춤과 떠날 때 ±v_tol). 회로망 인터페이스: 충격량 되맞춤 경로 (한 부품의 둘째 되맞춤, 기본 경로는 기존 결과와 문자까지 같음) | BigFloat 기준해 MD1~MD3과 같은 블록·같은 매개변수의 Simscape 모델 MD1~MD3, Simscape 검은 상자 시험 8개 재현. 같은 정확도에서 Simscape보다 빠름 (3회차 최대 0.35). **완료** (2026-12-03 병합, 문제 기록 040 0.1~0.11). Friction clutch approximation, Synchronizer는 다음 작업 |
| 041 | Simscape Driveline Dog Clutch, Friction clutch approximation (PS와 conserving. 암호화 소스, 검은 상자 시험으로 정한 법칙: 미끄러짐 토크 λ T_max (λ는 겹침 6~13 mm에서 0→1), 정지 한계 1.1배, 링 멈춤·속도 막힘은 039와 같음). `FrictionClutch` 하위 타입, 클러치·zone·속도 띠를 모드 하나로 묶음. 사건 뒤 zone 맞춤과 반올림 미끄럼 방향 규칙 | BigFloat 기준해 FC1~FC3과 같은 블록·같은 매개변수의 Simscape 모델 FC1~FC3, Simscape 검은 상자 시험 11개 재현. 같은 정확도에서 Simscape보다 빠름 (3회차 최대 0.31). **완료** (2026-12-03 병합, 문제 기록 041 0.1~1.3). 기존 마찰 클러치의 같은 계열 결함 넷은 다른 작업. Synchronizer는 다음 작업 (합성 부품 방법 필요) |
| 042 | 마찰 클러치 모드 정리의 두 결함 고침 (040, 041에서 찾음): 문턱 클러치 (Disc, Loaded-Contact, Cone PS)가 잠긴 채 입력 계단으로 풀릴 때 모드 정리가 끝없이 되풀이 (감시 4 잠김을 사건의 되맞춤으로 옮김), 반올림 미끄럼으로 미끄럼 방향 뒤집기 (BDF/NDF) | 재현 모델 두 개가 모든 방법·허용 오차에서 맞음. 기존 벤치마크 2324줄 문자까지 불변. **완료** (2026-12-03 병합, 문제 기록 042 0.1~1.2). 재시작 δ 안의 교차 (D3)는 일반 고침을 버리고 부품별로, 큰 걸음의 입력 감시 건너뜀 (D4)은 043 |
| 043 | 사건이 있는 시스템의 기본 최대 걸음 t_end/50 (Simulink 기본값, 사용자 결정): 상태가 거의 변하지 않는 동안 큰 걸음이 입력에만 기대는 감시 함수의 교차를 건너뛰는 결함 (032 C6, 040 MD3)의 일반 고침. 사용자 최대 걸음이 있으면 그 값 | MD3, C6이 모델별 최대 걸음 없이 맞음. 벤치마크 2324개 한계 안 (기존 줄 값 일부 바뀜), 039 속도 최대 0.55 그대로. **완료** (2026-12-03 병합, 문제 기록 043 0.1~1.3) |
| 044 | 회로망 풀이 견고성 (Synchronizer 손 조립에서 찾음): 비선형 회로망의 종속 상태 (Wᵀ J(z) = 0 검사와 줄인 식의 Newton), 겹친 잠김 (병렬로 잠긴 클러치의 토크 균등 분배, Simscape와 같음), 묶인 포트의 충격량 되맞춤, detent tanh Newton 걸음 제한, cone 뒤 멈춤 반올림 진입 | 지금 오류로 끝나던 다섯 경우가 풀림. 병렬 잠김이 Simscape와 1.7e-8 안. 벤치마크 2324개 통과 (DETENT 4줄 값 바뀜, 한계 안). **완료** (2026-12-03 병합, 문제 기록 044 0.1~2.2) |
| 045 | cone 위치 경계의 반올림 띠 (Synchronizer 손 조립에서 찾음, D3의 한 갈래): 경계에 붙어 쉰 링의 반올림 위치 (0, ±1e-16 m) 때문에 사건 뒤 떠남이나 들어감을 놓치던 결함. `ConeClutch{:conserving}` 위치 감시 함수에 ε = 1e-12 gap 띠, 044 E 규칙 제거 | 재현 모델이 세 방법에서 맞음. Synchronizer 손 조립 9개 모델의 DOPRI5 rtol 1e-12 대 1e-13 차이 ≤ 3.1e-8 (DS2), 나머지 ≤ 2e-11. 벤치마크 2324개 통과 (CONE K3, K4 18줄 값 바뀜, 한계 안). cone 위치의 정확도 천장 3e-14 m (받아들임). **완료** (2026-12-03 병합, 문제 기록 045 0.1~2.1) |
| 046 | Simscape Driveline Synchronizer, Double-Sided Synchronizer: 합성 부품 (`CompositeComponent`, 하위 부품과 안쪽 마디를 한 이름으로 펼침). 세 Dog Clutch 모델 + Cone Clutch (conserving) + Translational Detent (`:tlu` 12점), Simscape 처음 상태 규칙 (검은 상자 시험 SI, DY) | 손 조립 기준해 (DOPRI5 rtol 1e-13) 대비 B1, Simscape SY1~SY6, DS1~DS3 차이 ≤ 8.1e-7 (SY2), 처음 상태 시험 7개 ≤ 1.4e-8. 벤치마크 2488개 통과 (기존 줄 불변). **완료** (2026-12-03 병합, 문제 기록 046 0.1~1.2). 속도: 047 뒤 3회차 합격 (최대 0.45, 사용자 결정으로 먼저 병합). Modal Dog Clutch 앞 멈춤 경계 시작 (SI2)은 048에서 해결 |
| 047 | BDF·NDF 반올림 줄이기와 출력 기록이 풀이를 바꾸지 않게 하기 (046 속도 시험에서 찾음): 예측값, 알려진 항, Newton 잔차, 이력 재보간, 조밀 출력을 최근 상태와의 차이로 계산. 출력 기록 전후로 회로망 Newton 시작값과 캐시를 저장·복원 (할당 없음) | 매끄러운 구간 BDF 오차 한계 1e-13 → 5e-15, DS2 BDF rtol 1e-12 6.6e-9 → 1.2e-10, 결과가 기록 개수와 상관없음 (`==`). 벤치마크 2488개 통과 (BDF·NDF 줄 반올림 수준 변화, 경계 사건 수 6개와 희소·조밀 한계 1개는 사용자 결정으로 새 값). cone 속도 그대로, Synchronizer 3회차 최대 0.45. **완료** (2026-12-04 병합, 문제 기록 047 0.1~1.2). 판정 규칙 (포락선)은 바꾸지 않음 |
| 048 | Modal Dog Clutch 링이 앞 멈춤 (dir · X(0) = gap + h)에서 시작하는 경우 (046 문제 0.4): 정지한 링을 잠김과 앞 접촉에서 시작하고, 반력이 f_tol을 넘으면 기존 규칙으로 −dir · v_tol로 뗀다. 위치 판정에 2 ulp 허용 (Simscape는 실수 그대로 비교) | Simscape 단독 시험 FA~FH ≤ 3.4e-12 m (지금 최대 2.8e-3), Synchronizer SI2 0.164 → 5.7e-10 (벤치마크에 더함). 벤치마크 2572개 통과, MD2 사건 수 7 → 6 (사용자 결정). **완료** (2026-12-04 병합, 문제 기록 048 0.1~1.1) |
| 049 | 풀이 방법마다 다른 사건 수 (045 문제 2.3): 원뿔 클러치 (l ≠ 2)와 마찰 도그 클러치 (zone 1~3)에서 마찰 한계가 0인 동안 미끄럼 감시 함수를 끄고, 마찰이 생기는 순간 미끄럼 부호로 잠김 또는 방향을 정한다. 위치 띠를 넓히는 방법 두 가지는 정확도를 잃어 버림 | rtol 1e-10에서 SY3을 뺀 8개 Synchronizer 모델의 DOPRI5·BDF·NDF 사건 수가 같음 (지금 4개 모델이 다름), 희소·조밀 사건 수 같음, 기준 오차 그대로. 벤치마크 2576개 통과 (사건 수 새 값은 사용자 결정). SY3 NDF의 뒤 멈춤 사건 쌍은 받아들임. **완료** (2026-12-07 병합, 문제 기록 049 0.1~1.2) |
| 050 | Simscape Driveline 유성 기어: 맞물림 부품 `PlanetaryMesh` (Sun-Planet, Ring-Planet, Planet-Planet. 일정 효율, 온도표 효율과 열 포트, 점성)와 합성 기어 7종 (Planetary, Compound, Double-Pinion, Ravigneaux, 세 Subcomponent). 효율표는 표 구간 모드 (꺾인 점마다 감시 함수). 준비에서 종속 상태 Newton 가속 (출력 비트 단위 같음)과 BDF 차분 Jacobian 하한 atol/rtol (제약 이탈과 가짜 사건 고침) | 시험 모델 8개가 독립 축소 ODE 기준해와 Simscape에 rtol 1e-10에서 3.9e-9 안, 세 방법 사건 수 같음. 벤치마크 2697개 통과. 속도는 시제품과 같음 (좁은 허용 오차의 9개 쌍 불합격, 맞물림 토크 상태 정식화로 후속 작업, 사용자 결정). **완료** (2026-12-09 병합, 문제 기록 050 0.1~1.4) |
| 050b | 행성 기어 속도 (050의 불합격 9개 점): 회로망 구조 검사 건너뛰기 (지지 행 Jacobian이 같고 지난 검사가 여유로 통과했을 때), LU 경계 검사 끄기, DOPRI5 기록 시각의 5차 Hermite-Birkhoff 보간 (기록이 있는 걸음마다 우변 2번 추가, 강성 추정 hρ ≤ 0.5에서만). 017a 기록 호출 한계를 DOPRI5만 1.4배로 완화 (사용자 결정) | 행성 기어 10회차 교대 측정 합격 (24개 쌍, 점별 중앙값 최대 0.937). BDF/NDF/고정 걸음 벤치마크 출력이 050과 같음, 벤치마크 2697개 통과, DELAY D1 DOPRI5 오차 감소. **완료** (2026-12-11 병합, 문제 기록 050b 0.1~1.3. delay 쌍은 우위 판정으로 합격, 2026-12-12 사용자 결정, 0.12) |
| 051 | Simscape Driveline 기어 손실: 공통 손실 법칙 (방향별 효율을 tanh로 잇는 t_L c(x) = k_L λ, 일정·온도표 효율, 기하 효율, 점성, 열 포트)과 블록 9개 (Simple Gear·Rack & Pinion 효율, Worm Gear, Leadscrew, Cycloidal Drive, Harmonic Drive, Sun-Planet Bevel, Sun-Planet Worm Gear, Differential). 링 회전 Cycloidal·Harmonic, Harmonic·Differential 관성 옵션. CLI 키와 예제 `worm_gear.toml` | 시험 모델 16개가 독립 축소 ODE 기준해와 Simscape에 rtol 1e-10에서 1e-8 안 (B1, B2), 세 방법 사건 수 같음 (B3). 벤치마크 2938개 통과, 기존 출력 같음. 10회차 교대 측정 합격 (48개 쌍, 점별 중앙값 최대 0.689). **완료** (2026-12-12 병합, 문제 기록 051 0.1~1.6) |
| 051a | 부하 의존 효율 기어: Simple Gear·링 고정 Harmonic Drive의 `loadDependent` (무부하 토크와 정격 효율, 사분면 모드), `temperatureLoad` (온도·부하 2차원 효율표, 칸 모드), 새 부품 Simple Gear with Variable Efficiency (효율 신호 입력, 자름 모드). CLI 키와 예제 `variable_efficiency_gear.toml` | 시험 모델 7개를 독립 축소 ODE 기준해와 Simscape에 비교 (B1, B2), 사건 수 (B3), 속도 교대 측정. 시험 모델 7개가 기준해와 Simscape에 rtol 1e-10에서 3.3e-9 안, 세 방법 사건 수 같음. 벤치마크 3044개 통과, 기존 출력 같음. 3회차 교대 측정 합격 (21개 쌍, 점별 중앙값 최대 0.434). **완료** (2026-12-12 병합, 문제 기록 051a 0.1~1.5) |
| 052 | BDF·NDF 종속 상태 어긋남 고침 (051a 문제 0.9, 051b보다 먼저, 2026-12-12 사용자 결정): 차분 Jacobian의 반올림 잡음 (상태 제약 방향 C J ≠ 0, 상대 2e-6 ~ 2e-5) 때문에 허용치까지만 수렴한 Newton이 걸음마다 종속 상태를 제약에서 조금씩 옮긴다 (원인 확인: `prototypes/052-dependent-drift/notes.md`). 모드 재준비의 일관성 검사가 "inconsistent dependent states"로 멈춘다 (051a SL1, ST1, VE2의 느슨한 허용치 5점). 051 CD1도 rtol 1e-4에서 출력이 상대 4.9e-10 벗어난다 | 고침: Newton 행렬의 Jacobian을 상태 제약 방향으로 투영 (J ← J − Cᵀ(CCᵀ)⁻¹CJ). 051a 실패 5점이 풀리고 사건 수 맞음, CD1 출력 어긋남 ≤ 1e-14 (지금 4.9e-10). DOPRI5와 종속 상태가 없는 모델은 비트 단위로 같고, BDF·NDF 줄은 기존 한계를 모두 지킴. 실패 5점 풀림 (사건 수 7, 7, 7, 17, 2), CD1 출력 어긋남 최대 4.3e-16. 벤치마크 3057개 통과, 바뀐 줄은 종속 상태가 있는 BDF·NDF뿐 (새/옛 비 0.874 ~ 1.688, 중앙값 1.000, 사건 수 변화 0). 3회차 교대 측정 합격 (gears_load, gears, synchronizer, 점별 중앙값 최대 0.694). **완료** (2026-12-13 병합, 문제 기록 052 0.1~1.5) |
| 051b | Simple Gear 백래시 (`SimpleGearBacklash`): B 쪽 반지름의 직선 Hard Stop (smooth, full_undamped, full_damped, impact), 손실 모델 다섯 개, 충돌 되맞춤 (손실 식을 충돌 직전 상태의 접선으로), 충돌 열 (열 질량 온도를 충격량 상태로). CLI `enable_backlash`와 예제 `gear_backlash.toml`. 고장은 053, Limited-Slip과 표·열 마찰은 051c | 시험 모델 10개를 독립 기준해와 Simscape에 비교 (B1, B2), 사건 수 (B3), 속도 교대 측정. BL5, BL8은 Simscape 결함 (붙음 접촉력의 열, 반올림 부호로 고르는 손실 분기) 때문에 독립 기준해로만 판정. 시험 모델 10개가 기준해에 rtol 1e-10에서 1.8e-8 안, 판정 대상 8개 모델이 Simscape에 1.4e-8 안, 세 방법 사건 수 같음. 벤치마크 3202개 통과, 기존 출력 같음. 10회차 교대 측정 합격 (30개 쌍, 점별 중앙값 최대 0.831). **완료** (2026-12-13 병합, 문제 기록 051b 0.1~1.5) |
| 051c | Simscape Driveline Limited-Slip Differential: Differential (손실 none·constant, 관성 옵션) + S1·S2 사이 마찰 클러치 (수직력 = 예압 × 면 수, 문턱 0, 점성 0). 클러치 운동 마찰 계수는 상대 속도 표 (보간 linear/smooth, 외삽 linear/nearest, 첫 속도 < 0이면 부호 있는 속도). 표 꺾임은 칸 모드. 2026-12-13 사용자 결정: 기본 형태 먼저. 열 모델 (`thermal`)과 다른 블록의 표·열 마찰은 옵션 목록 | 독립 기준해와 같은 블록·같은 매개변수의 Simscape 모델. 같은 정확도에서 Simscape보다 빠름. **보류** (2026-12-13 사용자 결정: 추가 패키지 없는 Simscape 기본 블록 먼저. 준비 기록 `prototypes/051c-lsd/notes.md`) |
| 054 | 시운전 (2026-12-13 사용자 결정: 추가 패키지 없는 Simscape 기본 블록 기준). MATLAB R2026a Simscape 공식 예제 9개를 지금 있는 블록으로 Nuri 케이스로 옮겨 끝까지 돌린다. 모자란 신호 블록은 기존 블록 조합으로 메우고, 못 만드는 것은 기록한다 | Simscape 정밀 해 (1e-10)와 비교, 10회차 교대 측정. 8개 예제가 범위 대비 8.1e-6 안 (7개는 2.2e-7 안). 7개 예제가 Simscape보다 빠름 (비 0.05~0.52). PID 제어 (비 2.7~4.1)와 Motor Thermal (1.1~2.3)은 느림: 밀집 풀이 회로망의 가짜 대수 루프, 꺾은선 입력 경계마다 풀이 재시작. House Heating은 온도 조절기 (주기 실행 MATLAB Function)가 없어 못 옮김. **완료** (2026-12-13, 기록 `prototypes/054-trial-run/notes.md`, 문제 기록 054) |
| 055a | Foundation 전기 블록 12개: Floating Reference, Gyrator, Ideal Transformer, Infinite Resistance, Open Circuit, Op-Amp (이상), Rotational·Translational Electromechanical Converter, 제어 원천 4개 (VCVS, VCCS, CCVS, CCCS). CLI와 예제 `dc_motor.toml` | 시험 회로 11개를 해석해와 Simscape에 비교 (해석해 rtol 1e-10에서 4e-9 안, Simscape와 4.7e-8 안). 속도는 보고만 (2026-12-13 사용자 결정). 3회차 교대 측정: A1, A3, A4, A5의 세 쌍 모두 Simscape보다 빠름 (시간 비 중앙값 0.011~0.043, 최대 0.15). rtol 3e-15 이하 12점은 BDF·NDF 최소 걸음으로 측정 안 됨. **완료** (2026-12-13, 문제 기록 055a) |
| 055b | Foundation 전기 블록 5개: Switch (입력 문턱 모드), Variable Resistor (최솟값 모드, 열 포트는 옵션 목록), Memristor, Mutual Inductor (완전 결합은 옵션 목록), Thermal Resistor (전기 + 열 포트) | 해석해 또는 독립 기준해와 같은 블록의 Simscape 모델. 시험 회로 5개가 기준해와 rtol 1e-10에서 6.9e-9 안, Simscape와 7.2e-9 안. 사건 시각 (C1, C2)은 해석 시각과 1e-9 s 안. 속도 측정 스크립트는 있으나 교대 측정은 개선 단계로 미룸 (2026-12-14 사용자 결정). **완료** (2026-12-14, 문제 기록 055b) |
| 056a | PS Lookup Table (1D~4D)를 신호 블록 `LookupTable` 하나로: 보간 linear (1D는 smooth = makima도), 외삽 linear·nearest·error, 내림차순 격자. 격자점마다 칸 모드와 감시 함수. CLI `ps_lookup_table_1d`~`4d`, 예제 `lookup_table_2d.toml` | 시험 모델 6개 (적분 포함)를 꺾임 시각으로 나눈 Gauss–Legendre 기준해와 Simscape에 비교 (시제품: 기준해 rtol 1e-10에서 2.3e-8 안, Simscape와 2.3e-8 안, 사건 시각 6e-16 s 안). Simscape 표 출력이 기준해와 6e-16 안. 속도 측정 없음. 구현: 기준해 rtol 1e-10에서 2.3e-8 안, Simscape와 2.4e-8 안, 사건 시각 5.6e-16 s 안. **완료** (2026-12-14, 문제 기록 056a) |
| 056b | PS Scattered Lookup Table (2D), (3D)를 신호 블록 `ScatteredLookupTable` 하나로: 들로네 삼각분할 (순수 Julia Bowyer–Watson), 단체 안 선형 보간, 외삽 nearest (가장 가까운 껍질 꼭짓점의 값)와 linear (그 꼭짓점에서 붙은 단체 기울기의 부피 가중 평균으로 연장). 모드는 단체 또는 밖의 가장 가까운 꼭짓점, 감시 함수 2개. CLI `ps_scattered_lookup_table_2d`, `3d`, 예제 `scattered_lookup_2d.toml` | 시험 모델 5개 (적분 포함)를 MATLAB 들로네로 만든 독립 기준해 (모드 전환 시각 이분법, 구간별 정확한 적분)와 Simscape에 비교 (시제품: 기준해 rtol 1e-10에서 1e-8 안, Simscape와 4.7e-9 안, 사건 시각 7.8e-16 s 안). Simscape 표 출력이 기준해와 2.5e-15 안. 속도 측정 없음. 구현: 기준해 rtol 1e-10에서 3.3e-9 안, Simscape와 4.7e-9 안, 사건 시각 4.4e-16 s 안, MATLAB 연결 목록과 같음. **완료** (2026-12-14, 문제 기록 056b) |
| 057a | 각도 기반 (AB) 회전 핵심 14개: Inertia, Spring, Damper, Inerter, Spacer, Initial Relative Angle, Torque Actuator, External Torque Source, Angular Velocity Actuator, External Angular Velocity Source, Motion Sensor (가속도 출력 제외), Torque Sensor, Interface (AB-Rotational), World (= `ground`). 새 영역 `MechanicalRotationalAB` (ω, τ는 기존과 같음), 각도는 부품 상태. 절점 시작 각도는 변위 연결 (간격 블록, 시작 상대 각 등)을 `ground`에서 퍼뜨려 정함 (Simscape 우선순위 풀이 대신 명시적 초기값) | 시험 모델 3개를 손으로 유도한 선형 상미분 방정식의 행렬 지수 기준해와 Simscape (모든 시작값 High 목표로 고정, 블록 순서·방향을 바꿔도 같음)에 비교 (시제품: 기준해 rtol 1e-10에서 8.4e-9 안, Simscape와 8.5e-9 안). Simscape가 기준해와 7.9e-9 안. 속도 측정 없음. 구현: 기준해 rtol 1e-10에서 8.4e-9 안, Simscape와 8.5e-9 안, Interface 방향 :B/:F 1e-12 안, 기존 물리망 초기 상태 비트 단위로 같음. **완료** (2026-12-14, 문제 기록 057a) |
| 057b | 위치 기반 (PB) 병진 핵심 15개: Mass, Mass With Length, Spring, Damper, Spacer, Initial Length, Force Actuator, External Force Source, Velocity Actuator, External Velocity Source, Motion Sensor, Force Sensor, Interface (PB-Translational), World, Mechanical Translational Properties (중력 g와 경사각 β, Mass의 m g sin β) | 057a와 같은 방식 구현: 기준해 rtol 1e-10에서 2e-8 안, Simscape와 3e-8 안, 자유 낙하 절대 1e-10 안, Interface 방향 :B/:F 1e-12 안, 기존 물리망 초기 상태 비트 단위로 같음. **완료** (2026-12-14, 문제 기록 057b) |
| 057c | AB/PB 마찰과 정지 7개: Rotational·Translational Friction (법선력, 반경, 계수), Inertia·Mass With Friction, Mass With Length & Friction, Rotational·Translational Hard Stop (한쪽 정지면, 네 모델) | 기존 마찰·정지 법칙과 비교, Simscape. 구현: 030/031 기준해와 rtol 1e-10에서 6e-8 안 (H2 2.4e-6 안), Simscape와 9e-8 안 (H2 4e-6 안), 사건 수 같음, 기존 마찰·충돌 결과 비트 단위로 같음. **완료** (2026-12-14, 문제 기록 057c) |
| 057d | 각도·길이 구동기 2개: Relative Angle Actuator (AB), Length Actuator (PB). 상대 각 (길이)에 거는 대수 제약이라 입력의 미분이 필요함. 구동기 안에 Simscape Simulink-PS Converter와 같은 2차 입력 필터 1/(τs+1)²을 두고 상대 속도를 필터 상태로 묶음 (관성 직접 구동도 풀림, Simscape는 못 풂). Codex 한도 동안 검수 에이전트가 직접 구현 (2026-12-14 사용자 결정) | 행렬 지수 기준해와 같은 블록·같은 필터의 Simscape 모델. 구현: 기준해와 rtol 1e-10에서 2e-8 안 (DOPRI5 2e-12 안), Simscape와 2e-8 안, 관성 직접 구동은 필터 해석해와 위치 4e-11, 속도 2e-9 안. **완료** (2026-12-14, 문제 기록 057d) |
| 057e | 기구: Wheel and Axle (AB-PB). Br과 Fr은 같은 축, v = o R ω, τ = −o R q. 캠은 준비에서 결정이 필요한 문제를 찾아 057f로 나눔. Codex 한도 동안 검수 에이전트가 직접 구현 | 행렬 지수 기준해와 같은 블록의 Simscape 모델 (W1 감아올리기, W2 음의 방향). 구현: 기준해와 rtol 1e-10에서 3e-8 안 (DOPRI5 4e-10 안), Simscape와 3e-8 안, 일률 보존 8e-10 안. **완료** (2026-12-14, 문제 기록 057e) |
| 057f | 기구: Cam and Follower (AB-PB). Simscape 블록의 토크 부호가 일률 보존과 반대임 (실험으로 확인). 사용자 결정 (2026-12-14): 일률 보존 부호 τ = +f D(θ), 시작 식 x_F − x_B = L(θ)는 두 번 푸는 시작 변위 처리, 종동절은 스프링으로 띄운 기본 형태만. 관성과 종동절 질량을 캠으로 직접 묶는 가변 비율 종속 상태는 개선 목록 | makima 기준해 (MATLAB ode89)와 같은 블록의 Simscape 모델 (C1 기본 표, C2 고르지 않은 표와 편심, 음의 회전). 회전축은 속도 원천으로 돌려 Simscape 토크 부호가 비교 값에 영향을 주지 않게 함. 일률 보존은 Nuri 단독 테스트 |
| 027~ | 물리 신호의 나머지 (027: 지연·주기·이산·난수·Repeating Sequence 11개, 028: 벡터 신호 6개, Lookup Table 6개는 묶음 4. 문제 기록 026 1.1), 묶음 3~8 (`docs/simscape-coverage.md`). 묶음이 크면 작업 여러 개로 나눈다 | 묶음마다 자체 기준해와 같은 블록·같은 매개변수의 Simscape 모델 |
| 이후 | OpenModelica (DASSL) 비교 | Modelica 표준 라이브러리 Thermal 예제 |

- **옵션 목록 (2026-12-13 사용자 결정 "기본적 형태에 대해서 완성하는 쪽"):** 블록의 기본 형태를 모두 만든 뒤에 한다. ① 표·열 마찰 모델 (속도 표, 온도 표, 속도·온도 표)과 열 포트: Loaded-Contact Rotational·Translational Friction, Disc Friction Clutch, Cone Clutch, Synchronizer, Double-Sided Synchronizer, Limited-Slip Differential `thermal`. 규칙은 확인함 (`prototypes/051c-friction/notes.md`, Simscape와 1e-13). ② Dog Clutch (세 모델)·Translational Detent의 열 포트 (암호화, 검은 상자 시험 필요). ④ Variable Resistor의 열 포트 (`thermalEnable`)와 Mutual Inductor의 완전 결합 (`perfectCoupling`), 055b에서 뺌. ⑤ PS Lookup Table 2D~4D의 smooth 보간 (056a에서 뺌): Simscape는 `griddedInterpolant(..., 'makima')`와 같고 격자선 위는 1D makima지만 칸 안 교차 미분 규칙을 아직 모름 (`docs/tasks/056a-lookup-tables.md` 범위 밖). ⑥ PS Scattered Lookup Table `linear` 외삽에서 껍질 꼭짓점에 붙은 단체가 여럿일 때 Simscape가 고르는 단체 (056b에서 뺌): 꼭짓점마다 하나로 고정이고 점 순서와 관계없지만 규칙을 모름. 후보 여섯 개가 틀림 (`prototypes/056b-scattered/notes.md`). Nuri는 부피 가중 평균을 쓴다. ⑦ AB/PB 블록의 변수 목표 우선순위 풀이 (High, Low, None) (057a에서 뺌): 목표가 모자라면 Simscape가 구조 분석으로 움직일 변수를 고르고 규칙이 하나로 정리되지 않음 (`prototypes/057-ab-pb/notes.md`). Nuri는 명시적 초기값과 변위 연결을 쓴다. ⑧ Rotational·Translational Motion Sensor (AB/PB)의 가속도 출력 (절점 속도의 미분, 057a에서 뺌). ⑨ AB/PB 마찰과 Hard Stop의 선택 사항 (057c에서 뺌): 마찰의 가변 법선력 입력 (Normal force specification = Variable), Hard Stop의 시작 상태 "접촉" (Initial state = In contact)과 시작 간격 0의 mode chart, Inertia With Friction의 포트 선택 (Visible ports), CLI에서 Hard Stop 시작 간격 연결을 끄는 방법. ⑩ 각도·길이 구동기의 선택 사항 (057d에서 뺌): 미분을 입력으로 직접 받는 방식과 1차 필터, 토크 (힘)·상대 속도 시작 목표, 시작값을 입력 S(0)에서 자동으로 정하기. ③ 고장 (fault), 예전 053: 고장 상태를 한 번 켜지는 사건 모드로 두고 (시각, 외부 신호, 동작 조건 촉발), 블록마다 고장 법칙 (클러치 잠김 유지 또는 토크 전달 없음, 감쇠 계수 바꿈, 기어 고장 효율과 고장 각도 범위, 제동 압력, 벨트 장력 등). 이미 만든 블록 중 고장을 가진 것 모두 (2026-12-13 R2026a 확인: Band·Disc·Double-Shoe Brake, Loaded-Contact 마찰 둘, Cone·Disc Friction Clutch, Simple Gear (손실 모델이 있을 때) 등. 전체 목록은 준비에서 정함). 2026-12-13 사용자 결정: 051b와 나눈 별도 작업, 사용자가 Simulink Fault Analyzer를 설치함 기준: 같은 블록·같은 매개변수에 Fault Analyzer로 고장을 붙인 Simscape 모델과 비교, 독립 기준해. 같은 정확도에서 Simscape보다 빠름.
- **남은 Foundation 블록 순서 (2026-12-13 사용자 결정 "이 순서로"):** 054 뒤 Foundation 294개 중 113개 완료 (38.4%). ① 전기 17개 (Floating Reference, Gyrator, Ideal Transformer, Infinite Resistance, Memristor, Mutual Inductor, Op-Amp, Open Circuit, Rotational·Translational Electromechanical Converter, Switch, Thermal Resistor, Variable Resistor, 제어 전원 4개) → ② PS 조회 표 6개 (1D~4D, 산포 2D·3D) → ③ 각도·위치 기반 기계 (AB/PB) 40개 (057a~057e) → ④ 유체 6개 분야 115개 (Isothermal Liquid, Thermal Liquid, Gas, Moist Air, Two-Phase Fluid, Hydraulic). Multibody 인터페이스 2개는 Simscape Multibody가 필요해서 뺀다. 속도에서 져도 병합을 막지 않고 개선 목록에 적는다.
- **기능 우선 (2026-12-14 사용자 결정 "일단 작동이 되도록하는 완성 방향으로 가면서 나중에 최적화"):** 056부터 블록 작업에 속도 측정을 넣지 않는다 (Simscape 시간 스크립트, 정확도별 시간 측정, 교대 측정). 정확도 검사 (해석해 또는 독립 기준해, Simscape 비교), 단위 테스트, CLI는 그대로 한다. 속도는 모든 블록을 만든 뒤 개선 목록에서 한꺼번에 잰다.
- **개선 목록 (2026-12-13 사용자 결정 "느린 것에 집착하지 말자, 전부 만들고 나서 하나씩 개선"):** 블록을 모두 만든 뒤에 한다. ① 밀집 풀이 회로망의 출력 의존성 분석: 지금은 희소 경로만 분석하고 밀집 경로는 입력이 있으면 직접 통과로 봐서 가짜 대수 루프가 생긴다 (054 PID 제어 비 2.7~4.1, 희소로 바꾸면 9.4 → 1.25 ms). 주의: 026 1.7의 `bench_system_speed.jl` 구조 검사 1 ulp 문제와 밀집 `output_dependencies`의 순환 호출. ② 꺾은선 입력 (`repeating_sequence`)의 구간 경계마다 끝내는 사건과 BDF 재시작: 054 Motor Thermal 경계 309개, 비 1.1~2.3, 손실을 상수로 두면 22 → 1.5 ms. 경계 시각을 미리 아니까 근 찾기 없이 걸음을 맞추는 방법, 재시작 비용 줄이기를 비교한다 (025/026의 "꺾임은 걸음 안에 두지 않는다" 규칙은 지킨다). ③ 케이스 `[simulation]`의 모르는 키를 오류로 (054에서 `max_step`이 조용히 무시됨). ④ 054 시운전에서 빠진 신호 블록: Pulse Generator, PID Controller, From File (시간 표, 구간 한도 100 없이), 주기 실행 온도 조절기 (House Heating). ⑤ 풀이기의 걸음 수 상한: 055b C3 BDF rtol 1e-15가 오류 없이 1,000만 걸음 뒤에도 t = 2.9e-6 s였다. 극소 rtol에서 끝나지 않는 경우를 오류로 바꾼다. ⑥ 블록별 속도 측정: 055b부터 미룬 교대 측정 (055b는 `electrical_variable_work_precision.jl`과 Simscape 시간 CSV가 있음).
- **보류 (2026-11-14 사용자 결정):** 연동 해석의 오차 개선 (입력 외삽, Gauss-Seidel 연동, 반복 연동). 6단계 연성 전에 다룬다.
- **보류 (2026-11-25 사용자 결정):** House Heating 온도 조절기와 Relay 블록. 출판된 기준값이 없어서 014~018(출판 벤치마크 ARGESIM C21과 블록 계산 속도) 뒤로 미룬다.
- **보류 (2026-11-24 사용자 결정):** 적분 방법을 고르는 곳(CLI 도움말, 8단계 GUI)에 방법별 설명을 표시한다. 예: BDF는 진동 문제(BEAM)에 강하고 기본값이다. NDF는 확산 문제(2D 열전도)에서 조금 더 정확하고 빠르지만 진동 문제에 약하다 (작업 012의 측정).

## 작업 절차

1. Claude가 `docs/tasks/NNN-이름.md`를 쓴다.
2. 사용자가 Codex CLI에 그 명세를 실행시킨다.
3. Codex가 브랜치 `task/NNN-이름`에서 구현하고 `docs/reports/NNN-이름.md`를 쓴다.
4. Claude가 diff를 읽고, 테스트와 벤치마크를 직접 실행하고, 결과와 수치 원리를 설명한다.
5. 사용자가 이해한 뒤 병합한다.

## 규칙

- 벤치마크가 실패하면 그 단계는 끝나지 않는다.
- 새 기능이 이전 벤치마크를 깨뜨리면 병합하지 않는다.
