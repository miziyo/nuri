# 312o 문제: 회로망 출력을 같은 회로망 입력에 되먹일 때 기록 점의 대수 값이 틀림

상태: 공통 코드 (NuriSystem `solve_algebraic_loop!`, NuriNetwork `NetworkBlock`) 문제로 보인다. lib_electrical에서는 고치지 않았다.

## 증상
- Gate Multiplexer (Electrical)의 출력 (게이트 전압 = 게이트 포트 − 기준 포트)을 같은 NetworkBlock의 Converter (Three-Phase)
  게이트 입력에 이으면 NetworkBlock이 자기 자신과 대수 고리를 이룬다.
- 상태 (부하 인덕터 전류)는 기준해와 2e-11로 맞다. 그래서 적분은 맞다.
- 대수 출력 (직류 원천 전류)은 기록 점 81개 중 약 45개 (DOPRI5) / 27개 (BDF)에서 틀리다. 2.0e5 A (한 팔의 위·아래 스위치가
  모두 켜진 단락 전류 400 V / 2 mΩ) 또는 다른 모드의 값이 나온다.
- 같은 회로를 PS 멀티플렉서 (출력이 입력 신호만으로 정해짐)로 이으면 모든 출력이 맞다.

## 추정 원인
`solve_algebraic_loop!`은 기록 점마다 고리 미지수를 0에서 시작해 Newton (유한 차분 야코비안)으로 푼다. 시험점 (게이트 0 V
등)에서 NetworkBlock 출력을 계산할 때 작업 공간의 모드나 대수 값이 바뀌고, 마지막 평가가 그 모드를 이어 쓰는 것으로 보인다
(출력이 (상태, 입력, t)의 순수 함수가 아님). 확인은 안 했다.

## 다시 보기
`benchmarks/lib_electrical/gate_multiplexer_fixtures.jl`의 `mux_inverter_system(:electrical)`을 DOPRI5 (rtol 1e-10, 최대 걸음
1e-4)로 0.04 s, 80 구간 풀고 출력 1행을 `bridge_reference_outputs("V1", times)` 2행과 비교한다.

## lib_electrical 처리
- PS 모드 (Simscape 기본)는 문제 없다.
- Electrical 모드 시험은 상태 값 (부하 전류)만 본다. 고리 풀이가 고쳐지면 직류 전류도 비교에 넣는다.
