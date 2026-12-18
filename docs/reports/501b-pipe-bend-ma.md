# 501b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/ma_pipe_bend.jl`: `PipeBendMA`.
- `benchmarks/lib_fluid_systems/pipe_bends_fixtures.jl`: 시험 모델 B3과 독립 기준해를 더했다.
- 단위 시험 (`pipe_bends.jl`): 매개변수 검사 4개, 야코비안 3개, B3 기준해 비교.
- `benchmarks/matlab/simscape_lib_fluid_systems_pipe_bends.m`: B3을 더했다.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 작업 폴더 시험, 벤치마크, 정리 규칙 통과.

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| B3 | DOPRI5 | 2.3e-5 | 2.4e-7 | 1.9e-9 |
| B3 | BDF | 7.7e-6 | 7.5e-8 | 1.6e-9 |
| B3 | NDF | 9.9e-6 | 9.5e-8 | 1.5e-9 |

## 명세와 다른 점

미량 기체와 물방울이 없다. 포트 대류 길이 척도는 추정이다. [작업 문서](../tasks/501b-pipe-bend-ma.md)에 있다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 작은 유량 (1e-6 kg/s)에서 야코비안 시험 1건 어긋남 | 열전도 컨덕턴스 (7e-8 kg/s)가 차분 걸음 (1e-7)보다 작아 차분이 부정확. 걸음 1e-10에서 해석값과 7 자리 맞음 | 시험의 작은 유량을 3e-5로 함 | 해결 |

## 질문

없음.
