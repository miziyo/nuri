# 124. 케이스를 실행할 때의 컴파일 시간 줄이기

## 목표

`nuri.jl run`은 실행할 때마다 Julia가 코드를 기계어로 번역한다. `pipe_tank.toml`은 계산이 약 20초인데 전체가 80초를 넘는다. 답을 바꾸지 않고 전체 시간을 줄인다.

## 구현할 것

- NuriGeometry, NuriHeat3D, NuriSolid3D, NuriFlow3D의 끝에서 작은 케이스를 풀어, 번역한 코드를 패키지 캐시에 저장한다 (`precompile_workload.jl`). 표준 라이브러리만 쓴다.
- 벽 힘 코드에서 번역이 유난히 느린 부분을 고친다.
- 코드를 자주 고치는 사람이 저장을 끌 수 있게 한다.

## 합격 기준

- 패키지 캐시가 있을 때 `nuri.jl run examples/flow3d/pipe_tank.toml`의 전체 시간이 절반 이하다.
- 케이스가 출력하는 값이 고치기 전과 같다.
- 기존 시험과 내부 유동 벤치마크가 한계를 바꾸지 않고 통과한다.

## 범위 밖

- 바깥 유동 (`FlowSimulation`, 옥트리 바깥 유동), 자유 수면, 1D 패키지.
