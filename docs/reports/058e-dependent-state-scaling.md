# 058e 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14). 058d 검수에서 찾은 결함을 사용자 결정 ("병합 후 먼저 수정", 2026-12-15)에 따라 고쳤다.

## 구현한 것

- `packages/NuriCore/src/matching_scaling.jl`: 최대곱 매칭 척도 `matching_scaling`과 Hungarian 쌍대 변수 `hungarian_potentials`.
- `packages/NuriCore/src/NuriCore.jl`: 파일 포함.
- `packages/NuriNetwork/src/dependent_states.jl`: `left_null_space`를 최대값 맞춤 (`maximum_scaled`), 매칭 척도 (`matching_scaled`, 구조적 정칙일 때), 상쇄 검사 (`null_vectors_cancel`)와 허용 오차 사다리로 나눔.
- `packages/NuriCore/test/matching_scaling.jl`: 308개.
- `packages/NuriNetwork/test/dependent_state_scaling.jl`: 5묶음 18개.

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,031개). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (3,978개). 058d 벤치마크 출력과 비교해 바뀐 줄 0.
- 유량 원천 → 유량 센서 → 저항: 수정 전 R ≥ 1e10에서 멈춤 → 수정 후 R = 1e10, 1e14, 1e20에서 q = u, p = R u.
- 전류 원천 → 전류 센서 → 저항: 1e10, 1e20 Ω에서 I = u, V = R u.
- 매칭 척도: 유량 센서·저항 행렬의 조건수 약 5.4 (R = 1e10, 1e14, 1e20 모두). 무작위 행렬 100개에서 완전 탐색의 최대곱과 일치.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 처음 수정안이 R ≤ 1e13까지만 고침 | 최대값 맞춤의 조건수가 R | 최대곱 매칭 척도 | 해결 |
| 상쇄 검사만으로 R ≥ 1e15 실패 | 검사의 절대 하한 | 구조적 정칙이면 항상 매칭 척도 | 해결 |
| 구조 랭크만으로는 진짜 제약을 놓침 | 땅과 떨어진 병렬 커패시터 | 구조 랭크는 척도 선택에만 씀 | 해결 |
| 무작위 검증이 느림 | 튜플 전체를 거름 | 순열 생성, 작은 N | 해결 |
| 구조적 특이 망의 작은 항 | 완전 매칭 없음 | 허용 오차 사다리 (1e-14), 개선 목록 ⑩ | 받아들임 |

자세한 내용은 `docs/problems/058e-dependent-state-scaling.md`에 있다.

## 질문

없음.
