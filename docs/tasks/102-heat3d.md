# 102 — 3D 열전도: 잘린 경계 위 정상·비정상, 목표 기준 세분화, defeaturing 영향 추정

먼저 `ROADMAP.md`의 "3D 자동 해석 방식"과 프로젝트 파일 `plans/3d-auto-analysis-plan.md`를 읽는다.
이 작업은 검수 에이전트가 클라우드 Julia (conda-forge julia 1.13)로 직접 구현했다 (작업 101 위에 쌓음).

## 목표

작업 101의 형상·옥트리 위에서 3D 열전도를 풀고, 자동 기능 두 가지를 만든다.

1. 목표값 (영역 평균 온도) 기준 격자 세분화.
2. defeaturing 영향 추정: 특징을 지웠을 때 목표값의 상대 변화를 쌍대 해로 추정하고, 상한이 문턱보다 작은 특징만 지운다.

함정 벤치마크 (작지만 중요한 특징)를 통과하면 `NuriGeometry.AUTO_DEFEATURING_VALIDATED`를 켠다.

## 구현할 것

1. 새 패키지 `NuriHeat3D`. `NuriGeometry`, `NuriGrid3D`는 바꾸지 않고 쓴다 (깃발 한 줄 예외).
2. 이산화: 옥트리 잎 칸 위 Q1 (3선형) 유한 요소. 매달린 절점은 굵은 칸 보간으로 묶는다. 작은 조각 칸의 절점은 뿌리 칸에서 외삽한다 (AgFEM).
3. 잘린 칸 적분: 형상을 원자 (평면, 원기둥 옆면)와 논리식으로 나눠 원자마다 선형으로 잘라 모서리를 정확히 둔다. 경계 조건 영역으로도 면 삼각형을 자른다.
4. 경계 조건: 온도 (대칭 Nitsche, β = 20), 열유속, 대류 (Robin). 고르지 않은 경계는 단열.
5. 풀이기: IC(0) 전처리 PCG (순수 Julia). 비정상은 BDF2 (첫 단계 후방 오일러).
6. 목표값 `RegionAverageTemperature`, 쌍대 해, 기울기 복원 곱 지시자 + Dörfler 표시로 세분화. 멈춤: 최근 세 단계 목표값 변화의 최댓값 × 2 ≤ 문턱 × 온도 상승.
7. 영향 추정 (Buffa–Chanon–Vázquez 2022, Weder–Buffa 2026): 구멍은 γ 위 잔차 d = g(u₀) − k∂u₀/∂n, 돌기는 국부 Dirichlet 연장 문제. R = ∫ d z₀, 상한 = |R| + E(u₀)E(z₀)/k. Dirichlet 경계에 닿은 특징은 믿을 수 없음으로 남긴다.
8. 반복 판단 `plan_defeaturing_by_impact!`: 모두 지움 → 추정 → 누적 상한이 문턱을 넘는 특징 되살림 → 다시 추정.
9. 케이스 솔버 `heat3d_steady`, `heat3d_transient`. `[mesh]`, `[defeaturing]` 설정은 `"auto"` 가능 (`NuriCore.decide_setting!`). 목표 영역은 언제나 보호.

## 합격 기준

- 단위 시험 (`packages/NuriHeat3D/test/runtests.jl`).
- 벤치마크 `benchmarks/bench_heat3d.jl` H1~H5와 `benchmarks/bench_heat3d_defeaturing.jl` D1~D3 (`docs/benchmarks.md` "3D 열전도").

## 범위 밖

복사, 비선형 물성, 접촉 열저항, 목표값 종류 추가 (최고 온도 등), 비정상 해석의 목표 기준 세분화, 병렬 계산, 구조·유동 작업의 영향 추정.
