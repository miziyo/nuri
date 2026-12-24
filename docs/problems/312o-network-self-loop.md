# 312o 문제: 회로망 출력을 같은 회로망 입력에 되먹일 때 기록 점의 대수 값이 틀림

상태: 해결됨 (PR #325, 작업 190, docs/reports/190-simultaneous-switches.md). 아래 "추정 원인"은 틀렸다. "실제 원인"을 본다.

## 증상
- Gate Multiplexer (Electrical)의 출력 (게이트 전압 = 게이트 포트 − 기준 포트)을 같은 NetworkBlock의 Converter (Three-Phase)
  게이트 입력에 이으면 NetworkBlock이 자기 자신과 대수 고리를 이룬다.
- 상태 (부하 인덕터 전류)는 기준해와 2e-11로 맞다. 그래서 적분은 맞다.
- 대수 출력 (직류 원천 전류)은 기록 점 81개 중 약 45개 (DOPRI5) / 27개 (BDF)에서 틀리다. 2.0e5 A (한 팔의 위·아래 스위치가
  모두 켜진 단락 전류 400 V / 2 mΩ) 또는 다른 모드의 값이 나온다.
- 같은 회로를 PS 멀티플렉서 (출력이 입력 신호만으로 정해짐)로 이으면 모든 출력이 맞다.

## 추정 원인 (틀림)
처음에는 `solve_algebraic_loop!`이 기록 점마다 고리를 다시 풀 때 작업 공간의 모드를 이어 쓴다고 추정했다. 확인해 보니 아니었다.

## 실제 원인 (작업 190)
같은 팔의 위 스위치와 아래 스위치가 같은 순간에 바뀔 때, 모드 정리가 한 스위치의 전환을 놓쳐 둘 다 켜진 채 계산을 이었다.
그래서 직류 원천 전류가 단락 값 (2e5 A)으로 나왔다. 공통 코드가 고쳐졌다 (`threshold_guard`, `crosses_from_rest`).
새 스위치 부품은 `threshold_guard`를 쓰고 `guard_directions` 1, `crosses_from_rest` true로 둔다. 양쪽 방향 감시 함수를 쓰는
Relay, SpiceControlledSwitch, SPMTSwitch, EECircuitBreaker, 고장 부품은 같은 문제가 생길 수 있다.

## 다시 보기
`benchmarks/lib_electrical/gate_multiplexer_fixtures.jl`의 `mux_inverter_system(:electrical)`을 DOPRI5 (rtol 1e-10, 최대 걸음
1e-4)로 0.04 s, 80 구간 풀고 출력 1행을 `bridge_reference_outputs("V1", times)` 2행과 비교한다.

## lib_electrical 처리
- PS 모드 (Simscape 기본)는 문제 없다.
- 고침 뒤 Electrical 모드 시험과 벤치마크에 직류 원천 전류 비교를 다시 넣었다 (312p PR).
