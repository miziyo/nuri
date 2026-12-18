# 200 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/tabulated_curve.jl`: 1차원 표 함수 `TabulatedCurve` (구간 선형, 선형·끝 값 외삽, 기울기).
- `packages/NuriNetwork/src/lib_driveline/springs_dampers.jl`: 비선형·가변 스프링과 감쇠기 8종 (회전, 병진).
- `packages/NuriNetwork/src/lib_driveline/torsional_spring_damper.jl`: 백래시가 있는 비틀림 스프링-감쇠기 (모드 −1, 0, +1).
- `packages/NuriNetwork/test/lib_driveline/springs_dampers.jl`: 표 함수, 포트·상태, 모드 전환, 매개변수 검사, 가변 감쇠기와 선형 감쇠기 일치.
- `benchmarks/lib_driveline/springs_dampers_fixtures.jl`, `bench_springs_dampers.jl`: 시험 모델 S1~S10과 기준해 비교.
- `benchmarks/matlab/lib_driveline_block_parameters.m`: sdl_lib 블록 매개변수 이름표를 `local/ssc`에 쓰는 PC 스크립트 (큐에 올림).

## 테스트 결과

`julia --project=. test/run_changed.jl origin/claude/project-thread-sdc3ys` (PR #10 브랜치 기준): 작업 폴더 시험과 벤치마크 통과.
정리 규칙 검사는 처음에 docstring 서명 `TabulatedSpring{D}` 4개에서 실패했고 `{D}`를 지워 통과했다.

기준해 상대 오차 (rtol 1e-10):

| 모델 | DOPRI5 | BDF |
|---|---|---|
| S1 비선형 회전 스프링 | 7.0e-8 | 1.4e-7 |
| S2 비선형 병진 스프링 (끝 값 외삽) | 3.9e-9 | 1.1e-8 |
| S3 비선형 회전 감쇠기 | 4.0e-9 | 1.3e-9 |
| S4 비선형 병진 감쇠기 | 3.9e-9 | 6.0e-10 |
| S5 가변 회전 스프링 | 9.4e-10 | 3.0e-8 |
| S6 가변 병진 스프링 | 1.4e-9 | 2.9e-8 |
| S7 가변 회전 감쇠기 | 2.7e-9 | 3.9e-9 |
| S8 가변 병진 감쇠기 | 5.7e-10 | 1.5e-9 |
| S9 비틀림 스프링-감쇠기 (백래시) | 3.8e-9 | 1.9e-7 |
| S10 비틀림 스프링-감쇠기 (백래시 0) | 1.5e-10 | 1.9e-8 |

Simscape 비교: CSV가 없어 건너뛰었다. 비교 스크립트는 매개변수 이름표 (`lib_driveline_block_parameters()`)를 받은 뒤 쓴다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `.ssc` 원본이 없다 | PC 복사 전이고 mathworks.com이 막혀 있다 | 문서의 블록 설명으로 식을 세우고, `.ssc`를 받으면 대조한다 | 우회 |
| Simscape 매개변수 이름을 모른다 | 같은 이유 | sdl_lib 매개변수 이름표를 쓰는 PC 스크립트를 큐에 올렸다 | 결정 대기 |
| 표의 꺾인 점에서 오차가 커진다 (S1 BDF 1.4e-7) | 구간 선형 표의 기울기 불연속 | 사건으로 잡지 않고 걸음 제어에 맡긴다. 한계 1e-6 | 받아들임 |
| 접촉 시작에서 감쇠 토크 c ω가 계단으로 생긴다 | 백래시 모델을 모드 전환으로 세웠다 | Simscape 비교에서 차이가 나면 `.ssc`의 처리로 바꾼다 | 받아들임 |
| CLI 등록을 하지 않았다 | 공통 등록 함수 PR이 아직 병합 전이다 (코디네이터 규칙) | 그 PR 병합 뒤 `index.jl`에서 등록한다 | 결정 대기 |

## 질문

없음
