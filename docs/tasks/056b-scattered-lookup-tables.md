# 056b — PS Scattered Lookup Table (2D), (3D): 산포 조회 표

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, "기능 우선", `docs/tasks/056a-lookup-tables.md` (같은 꼴의 격자 조회 표: 모드, 감시 함수, 탐침 입력으로 시작 칸 고르기, fixture, 벤치마크, CLI), `packages/NuriSystem/src/signal_lookup_tables.jl`, `packages/NuriSystem/src/block_interface.jl`, `packages/NuriSystem/src/case_solver.jl` (`register_block_type!`), `packages/NuriSystem/src/signal_case.jl`, `benchmarks/lookup_table_fixtures.jl`, `benchmarks/bench_lookup_tables.jl`를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/056b-scattered/scattered_prototype.jl`: 시제품 블록 `ScatteredP` (모드, 감시 함수, 사건 처리)와 측정. 들로네 삼각분할은 만들지 않고 MATLAB 결과 (`benchmarks/data/scattered_lookup_simplices_S*.csv`)를 읽는다.
- `prototypes/056b-scattered/notes.md`: Simscape 동작 조사.
- `benchmarks/matlab/scattered_lookup_models.m` (시험 모델), `scattered_lookup_reference.m` (기준해), `simscape_scattered_lookup_tables.m` (Simscape 모델).
- `benchmarks/data/scattered_lookup_reference_S*.csv` (기준해), `scattered_lookup_events_S*.csv` (모드가 바뀌는 시각), `simscape_scattered_lookup_S*.csv` (Simscape 결과), `scattered_lookup_simplices_S*.csv` (MATLAB `delaunayTriangulation`의 연결 목록, 점 번호는 1부터).

이 명세에 쓰지 않은 026~056a의 규칙은 그대로 둔다.

## 목표

Simscape Foundation의 PS Scattered Lookup Table (2D), (3D)를 신호 블록 `ScatteredLookupTable` 하나로 만든다 (2026-12-13 사용자 결정: 남은 Foundation 블록 ② PS 조회 표, 056a에서 나눔).

| Simscape 블록 | Nuri | CLI `type` |
|---|---|---|
| PS Scattered Lookup Table (2D) | `ScatteredLookupTable` (D = 2) | `ps_scattered_lookup_table_2d` |
| PS Scattered Lookup Table (3D) | `ScatteredLookupTable` (D = 3) | `ps_scattered_lookup_table_3d` |

2026-12-14 사용자 결정 ("일단 작동이 되도록하는 완성 방향으로 가면서 나중에 최적화")에 따라 속도 측정이 없다. 점 찾기는 모든 단체를 차례로 보는 단순한 방법으로 한다.

## 배경: 식 (Simscape R2026a, 검수 에이전트가 MATLAB에서 확인, `notes.md`)

입력 D개 (D = 2 또는 3) u = (u₁, …, u_D), 출력 하나 y. 자료점 p₁ … p_n (각 D개 좌표)과 값 f₁ … f_n.

1. **삼각분할:** 자료점의 들로네 삼각분할 (2D 삼각형, 3D 사면체. 둘을 묶어 "단체"라 한다). 단체의 외접원 (3D 외접구) 안에 다른 자료점이 없다. 네 점이 한 원 위 (3D 다섯 점이 한 구 위)에 있으면 분할이 하나로 정해지지 않는다. 이때 고르는 방법은 Nuri가 정하고 MATLAB과 같을 필요가 없다. 시험 점 집합 네 개는 이런 경우가 없다: MATLAB 분할의 모든 단체에서 다른 점까지의 여유 min (|p − c|² − r²)/r²가 SPIKE2 0.21, RANDOM2 0.016, RANDOM3 7.4e-4, SPIKE3 3.8e-4이고, 가장 작은 단체 부피 / L^D는 5.4e-3, 1.5e-3, 6.2e-5, 4.2e-5다 (L = 점 사이 거리의 최댓값).
2. **껍질 안:** u가 들어 있는 단체 s의 무게중심 좌표 λ (Σλᵢ = 1, u = Σλᵢ p_{sᵢ})로 y = Σ λᵢ f_{sᵢ}. 단체 안에서 y는 u의 1차식 y = g_s·u + c_s다 (Simscape와 2e-14 안).
3. **껍질 꼭짓점:** 볼록 껍질의 꼭짓점. 껍질의 변 (3D는 변이나 면) 위에 놓였지만 모서리가 아닌 점은 꼭짓점이 아니다 (`convhull(..., 'Simplify', true)`와 같다. 2D만 Simscape에서 확인했고 3D는 같은 규칙으로 둔다. 2D 확인: 9점 집합의 (0.5, 2)는 껍질 변 (0, 0)–(1, 4) 위에 있고, 이 점을 꼭짓점으로 치면 `nearest` 값이 2만큼 틀린다).
4. **외삽** (껍질 밖의 입력): v = u에서 가장 가까운 껍질 꼭짓점 (유클리드 거리, 같으면 번호가 작은 점).
   - `:nearest`: y = f_v (Simscape와 차이 0, 2D 3,302점, 3D 1,724점).
   - `:linear`: y = f_v + G_v·(u − p_v). G_v는 v에 붙은 단체들의 기울기 g_s의 부피 가중 평균 G_v = Σ_s |V_s| g_s / Σ_s |V_s|다 (|V_s|는 단체의 넓이 또는 부피).
     - Simscape는 붙은 단체 가운데 하나의 기울기를 쓴다. 그 단체를 고르는 규칙은 찾지 못했다 (후보 여섯 개가 모두 틀림, `notes.md`). 붙은 단체가 하나이면 두 규칙이 같다. 시험 모델 S1, S4, S5는 경로가 바깥에서 늘 그런 꼭짓점 (뾰족한 꼭짓점)에 가장 가깝다. Simscape의 선택 규칙은 옵션 목록에 둔다.
   - 출력은 껍질 경계와 가장 가까운 꼭짓점이 바뀌는 경계에서 끊긴다 (Simscape도 같다).
5. 크기 조건: 2D는 점 3개 이상, 3D는 점 4개 이상 (Simscape assert). 모든 점이 한 직선 위 (3D 한 평면 위)이면 단체가 없으므로 오류로 한다.

### 모드와 감시 함수 (시제품 `ScatteredP`와 같다)

- 모드: 정수 m. m = s > 0이면 단체 s 안, m = −j < 0이면 껍질 밖이고 가장 가까운 껍질 꼭짓점이 j번째 껍질 꼭짓점.
- 칸 찾기 `locate(u)`: 모든 단체에서 min λᵢ(u)가 가장 큰 단체 s를 찾는다. 그 값이 −1e-10 이상이면 s, 아니면 −(가장 가까운 껍질 꼭짓점의 번호). 허용 오차가 없으면 자료점이나 면 위의 입력에서 붙은 단체의 min λ가 모두 반올림으로 −1e-17쯤 되어 밖으로 잘못 분류된다.
- 감시 함수 2개, 둘 다 방향 −1 (하강), 모두 종결 사건:
  - 단체 s: g₁ = min λᵢ(u), g₂ = 1 (상수).
  - 밖, 꼭짓점 v: g₁ = max_F (n_F·u − d_F). F는 껍질의 모든 경계 면 (단체 하나에만 속하는 면), n_F는 바깥 방향 단위 법선, n_F·p − d_F = 0이 면의 평면이다. 껍질이 볼록이라 g₁ ≤ 0이면 껍질 안이다. g₂ = min_{w ≠ v} (|u − p_w|² − |u − p_v|²) (w는 다른 껍질 꼭짓점).
- 사건 뒤 모드 (`apply_event!`):
  - 단체 s의 g₁: λ가 가장 작은 꼭짓점의 맞은편 면을 건넌다. 그 면을 가진 다른 단체가 있으면 그 단체, 없으면 (경계 면) −(가장 가까운 껍질 꼭짓점).
  - 밖의 g₁: n_F·u − d_F가 가장 큰 경계 면 F를 가진 단체로 들어간다.
  - 밖의 g₂: |u − p_w|² − |u − p_v|²가 가장 작은 다른 껍질 꼭짓점 w로 바꾼다.
- `refresh_mode!`: 현재 모드가 유효하면 그대로 둔다. 아니면 `locate`로 찾는다. 유효의 판정에 허용 오차를 둔다: 단체 s는 min λᵢ ≥ −1e-10, 밖은 g₁ ≥ −1e-10 L이고 g₂ ≥ −1e-10 L² (L = 자료점 사이 거리의 최댓값). 사건 직후의 입력은 경계 위에 있어 새 모드의 감시 값이 반올림으로 −1e-16쯤 된다. 허용 오차가 없으면 모드가 이전 단체로 되돌아가 다음 교차를 놓친다 (시제품 S5에서 생김, 단체 3 → 6 직후 다시 3).
- `start_mode!`: 탐침 입력으로 `locate(u_probe)`를 쓴다. 입력이 자료점, 단체의 면, 껍질 경계 위에서 시작해도 진행 방향의 모드를 고른다 (056a의 시작 칸 규칙과 같은 이유). 경계 위가 아닌 보통의 시작에서는 `locate(u)`와 같다.
- `outputs!` (모드 없는 평가)는 매번 `locate(u)`를 쓴다.

## 구현할 것

1. 새 파일 `packages/NuriSystem/src/signal_scattered_lookup_tables.jl` (블록, 모드, 감시 함수)과 `packages/NuriSystem/src/delaunay.jl` (삼각분할과 볼록 껍질). 주 파일에 `include`와 `export ScatteredLookupTable`을 더한다. 공개 이름을 더하기 전에 모든 패키지의 `export`와 CLI 등록 이름을 검색해 겹치지 않음을 확인한다.
2. `ScatteredLookupTable(coordinates, values; extrapolation=:linear)`. `coordinates`는 D개 (2 또는 3) 실수 벡터의 튜플 또는 벡터 (x₁, x₂[, x₃], Simscape 매개변수와 같은 꼴, 길이 n), `values`는 길이 n의 실수 벡터. docstring에 위 식, 모드, 단위 (입출력은 같은 SI 단위 또는 무차원)를 쓴다.
3. 검사 (`ArgumentError`): D가 2 또는 3, 좌표 벡터와 값의 길이가 모두 같음, 모든 수가 유한, 점 수 ≥ D + 1, 같은 점이 두 번 없음, 모든 점이 한 직선 (3D 한 평면) 위가 아님, `extrapolation` ∈ (`:linear`, `:nearest`).
4. 들로네 삼각분할 (`delaunay.jl`, 순수 Julia, 새 의존성 없음). 아래 만드는 방법은 권장이다 (검수 에이전트가 Julia로 시험하지 않았다). 판정 기준은 시험 2와 아래 "끝난 뒤 검사"다. 권장 방법이 시험 2를 통과하지 못하면 (예: 3D에서 큰 단체를 지운 뒤 껍질 단체가 빠짐) 다른 순수 Julia 방법 (예: 점을 포물면으로 들어 올린 아래 볼록 껍질, 큰 단체를 더 크게)을 써도 된다. 쓴 방법과 이유를 보고서에 적는다.
   - Bowyer–Watson 점 삽입: 모든 점을 담는 큰 단체 (점 범위의 1e4배)에서 시작한다. 점을 하나씩 넣을 때 외접원 (외접구) 안에 그 점이 엄격히 들어가는 단체를 모두 지운다. 지운 영역의 경계 면마다 새 점과 이어 새 단체를 만든다. 끝에 큰 단체의 꼭짓점을 가진 단체를 지운다.
   - 외접원 판정은 행렬식 (2D 3×3을 줄인 꼴, 3D 4×4를 줄인 꼴)으로 한다. 단체의 방향 (부호 있는 부피)을 일정하게 맞춘다.
   - 끝난 뒤 검사: 모든 경계 면에 대해 모든 자료점이 바깥 법선의 안쪽에 있다 (n_F·p − d_F ≤ 1e-12 L). 어긋나면 `ArgumentError` ("점이 일반 위치가 아님"). 넓이 (부피)가 0인 단체가 남으면 같은 오류.
   - 결과: 단체 목록 (꼭짓점 번호), 단체마다 무게중심 좌표 행렬과 평면 (g_s, c_s), 부피, 경계 면 목록 (면의 꼭짓점, 가진 단체, 바깥 단위 법선, d_F), 껍질 꼭짓점 목록, 껍질 꼭짓점마다 G_v.
   - 껍질 꼭짓점: 경계 면에 속하는 점 가운데, 붙은 경계 면의 바깥 법선들이 D차원을 채우는 점 (서로 다른 법선의 계수가 D). 같은 방향 판정은 법선 차이의 노름 ≤ 1e-12. 2D에서 한 직선 위의 가운데 점, 3D에서 껍질 변이나 면 위의 점은 법선이 D차원을 채우지 못해 빠진다.
5. 블록 인터페이스: `n_inputs` = D, `n_outputs` = 1, `has_direct_feedthrough` = true, `n_events` = 2, `event_directions` = [−1, −1], `event_terminal` = [true, true], `simulation_internal_state`, `outputs!`, `simulation_output!`, `event_values!`, `apply_event!`, `refresh_mode!`, `start_mode!`. `simulation_output!`와 `event_values!`는 할당이 없어야 한다 (아래 시험 8).
6. CLI (`register_block_type!`):

   | type | 키 → 인수 |
   |---|---|
   | `ps_scattered_lookup_table_2d` | `x1`, `x2` → 좌표, `f` → 값, `extrap_method` → extrapolation (문자열 "linear" 또는 "nearest") |
   | `ps_scattered_lookup_table_3d` | `x1`, `x2`, `x3`, `f`, `extrap_method` |

   `extrap_method`가 없으면 "linear". 모르는 문자열은 `ArgumentError`.
7. 예제 `examples/system/scattered_lookup_2d.toml`: 시험 모델 S1. 블록 이름 "u1", "u2" (`sine_wave`), "table" (`ps_scattered_lookup_table_2d`), "integral" (`integrator`, x0 0). 연결은 056a 예제와 같다. method "bdf", rtol 1e-8, atol 1e-11, t_end 1, n_steps 100.
8. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록에 "scattered_lookup_2d"를 더한다 (056a의 "lookup_table_2d"와 같은 곳).
9. fixture `benchmarks/scattered_lookup_fixtures.jl` (모듈 `ScatteredLookupFixtures`): 모델 S1~S5의 시스템, CSV 읽기, 상대 오차, 한계 표.
10. 벤치마크 `benchmarks/bench_scattered_lookup_tables.jl`.

## 시험 모델 (2026-12-14, `scattered_lookup_models.m`, 시제품 `scattered_prototype.jl`)

입력 u_d(t) = A sin(2πνt + φ) + b는 `SineWave(; amplitude=A, bias=b, frequency_Hz=ν, phase_rad=φ)`다. 출력 두 개: y₁ = 표 출력, y₂ = `Integrator(0)`(y₁). t_end = 1 s, 기록 시각 101개 (n_steps = 100).

값: 2D f(x, y) = sin(x) + 0.5 y² − 0.3 x y, 3D f(x, y, z) = sin(x) + y z − 0.4 x². 자료점의 값은 이 식으로 Julia에서 계산한다 (MATLAB과 같은 식).

점 집합 (행 = 점, 순서가 점 번호):
- SPIKE2 (16점): (6, 2), (3.5, 1.3), (3.5, 2.7), (2.0, 0.95), (2.0, 3.05), (0.0, 0.6), (0.1, 3.4), (−1, 0.5), (−1.05, 3.5), (0.3, 1.4), (1.2, 2.6), (2.4, 1.9), (0.8, 2.1), (1.6, 1.4), (−0.4, 2.4), (2.7, 2.5).
- RANDOM2 (19점): (0.31, 1.15), (3.12, 3.64), (1.75, 0.85), (2.89, 1.81), (3.91, 3.72), (2.15, 0.1), (2, 2.4), (0.29, 3.8), (1.07, 0.92), (2, 2.19), (2.72, 3.64), (3.21, 0.53), (1.52, 2.09), (0.26, 3), (0, 0), (4, 0), (4, 4), (0, 4.2), (2, −0.5).
- RANDOM3 (21점): (0.36, 0.04, 1.44), (0.04, 0.23, 1.2), (0.93, 0.63, 1.1), (1.45, 0.32, 1.9), (0.84, 1.52, 1.97), (0.97, 1.64, 0.68), (0.03, 0.69, 0.48), (0.97, 0.64, 1.59), (1.88, 0.22, 0.13), (1.7, 0.17, 0.73), (1.46, 1.43, 0.14), (0.22, 1.2, 0.64), (1.79, 0.11, 0.14), (1.71, 0.96, 0.58), (0.33, 0.8, 1.58), (1.26, 1.7, 1.81), (0, 0, 0), (2, 0, 0), (0, 2, 0), (0, 0, 2), (1.98, 2, 2.03).
- SPIKE3 (17점): (6, 2, 2), (3.5, 1.3, 1.5), (3.5, 2.7, 1.6), (3.5, 2.05, 2.8), (−1, 0.241, 0.731), (−1, 3.807, 0.962), (−1, 2.129, 3.96), (1.2, 0.912, 1.174), (1.3, 3.059, 1.386), (1.1, 2.087, 3.29), (0.2, 1.6, 1.7), (0.6, 2.3, 2.4), (1.9, 1.7, 1.8), (0.9, 2, 1.5), (2.6, 2.1, 2), (−0.3, 2.5, 1.8), (1.2, 1.5, 2.4).

| 모델 | 점 | 외삽 | 입력 (A, b, ν [Hz], φ [rad]) | 모드 전환 수 | 특징 |
|---|---|---|---|---|---|
| S1 | SPIKE2 | linear | (3.3, 3, 1, 0), (0.3, 2, 1.5, 0.7) | 18 | 뾰족한 꼭짓점 (6, 2) (붙은 삼각형 1개) 근처로만 나간다 |
| S2 | RANDOM2 | nearest | (3.5, 2, 0.6, 0), (3.2, 2, 0.85, 0.4) | 11 | 밖에서 가장 가까운 꼭짓점이 여러 번 바뀐다 |
| S3 | RANDOM3 | nearest | (1.6, 1, 0.5, 0), (1.5, 1, 0.7, 0.3), (1.4, 1, 0.9, 0.6) | 8 | 3D, 밖에서 꼭짓점이 바뀐다 |
| S4 | SPIKE3 | linear | (3.3, 3, 1, 0), (0.12, 2.01, 1.5, 0.7), (0.12, 1.97, 1.2, 0.2) | 24 | 뾰족한 꼭짓점 (6, 2, 2) (붙은 사면체 1개) 근처로만 나간다 |
| S5 | SPIKE2 | linear | (3.4, 2.4, 1, 0), (0.2, 1.9, 1.5, 0) | 19 | t = 0에 자료점 (2.4, 1.9) 위에서 시작한다 |

모드 전환 수는 0 < t < 1에서 모드 (단체 또는 밖의 가장 가까운 꼭짓점)가 바뀌는 횟수다. 사건 하나가 전환 하나다.

**기준해 (`scattered_lookup_reference.m`, Nuri와 독립):** MATLAB `delaunayTriangulation`과 `pointLocation`으로 시각 20만 등분에서 모드를 구하고, 바뀌는 칸마다 이분법 70번으로 바뀌는 시각을 찾는다 (40만 등분과 같은 결과를 확인). 각 모드에서 y는 입력의 1차식이므로 적분은 사인의 원시함수로 구간마다 정확히 더한다.

**Simscape:** 같은 모델 (PS Sine Wave → PS Scattered Lookup Table → PS Integrator), ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.02 s. 기준해와 차이: y₁은 5개 모델 모두 2.5e-15 이하. y₂ (상대): S1 1.6e-9, S2 1.9e-10, S3 2.9e-11, S4 1.1e-9, S5 8.9e-10.

## 단위 테스트 (`packages/NuriSystem/test/scattered_lookup_tables.jl`, `runtests.jl`에 더한다)

1. 검사 오류: D = 1, D = 4, 좌표 길이가 다름, 값 길이가 다름, 좌표에 NaN, 값에 Inf, 2D 점 2개, 3D 점 3개, 같은 점 두 번, 2D 세 점이 한 직선 ((0, 0), (1, 1), (2, 2)), 3D 네 점이 한 평면 (z = 0), `extrapolation` `:error`. 오류가 아닌 것: 네 점 집합 모두.
2. 삼각분할: SPIKE2, RANDOM2, RANDOM3, SPIKE3의 단체 집합 (꼭짓점 번호를 정렬한 튜플의 집합)이 `scattered_lookup_simplices_S1.csv` … `S4.csv`와 같다 (S1, S2, S3, S4 순서). 또 난수 점 (Julia `Random.Xoshiro(56)`으로 2D 200점, 3D 60점, [0, 1]^D 균등)에서: 어떤 단체의 외접원 (외접구) 안에도 다른 점이 엄격히 들어가지 않고 (판정 여유 1e-12), 단체 넓이 (부피)의 합이 경계 면으로 만든 껍질의 넓이 (부피)와 1e-12 상대 안에서 같다. 껍질 넓이는 한 내부점에서 각 경계 면으로 만든 단체의 합이다.
3. 값 (`outputs!`, MATLAB R2026a로 얻은 값, 차이 ≤ 1e-13):
   - S1의 표 (`:linear`): (1.0, 2.0) → 2.2741670194347283, (3.2, 2.05) → 0.3135279377816732, (6.5, 2.1) → −2.1191419523007866 (밖, 꼭짓점 (6, 2)). `:nearest`이면 (6.5, 2.1) → f(6, 2) = −1.8794154981989255.
   - S2의 표, `:linear`이면 (5, 5) → 2.8758093256763058 (꼭짓점 (4, 4), 붙은 삼각형 4개의 부피 가중 평균 기울기). `:nearest`이면 2.4431975046920718.
   - S3의 표 (`:nearest`): (1, 1, 1) → 1.3699254637323064, (3, 3, 3) → f(1.98, 2, 2.03) = 3.4092779552818095.
   - 껍질 변 위의 점: 점 (0, 0), (2, 0.3), (4, 0), (0.5, 2), (2.3, 2.1), (4.2, 2.4), (1, 4), (3, 3.8), (1.7, 1.1), 값 0, 1, 0.5, 2, 3, 1, 0, 2, 1.5, `:nearest`에서 (−0.9, 1.97) → 0. (0.5, 2)는 껍질 변 (0, 0)–(1, 4) 위라 꼭짓점이 아니다 (꼭짓점으로 치면 2). Simscape에서 확인한 규칙이다.
4. 기준해: S1~S5 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. 사건: S1~S5 × 세 방법 (rtol 1e-10, atol 1e-13)의 `result.events` 수가 위 모드 전환 수와 같고, 정렬한 사건 시각이 `scattered_lookup_events_S*.csv`와 1e-12 s 안이다. 시제품 최대 7.8e-16 s.
6. 시작 모드와 자료점 위의 입력: S5에서 처음 y₁ = f(2.4, 1.9) = 1.1124631805511509 (차이 ≤ 1e-13)이고, 시험 5를 통과한다. `start_mode!`에 같은 u와 서로 다른 `u_probe` 두 개 (S1의 표, u = 자료점 (2.4, 1.9), u_probe = (2.41, 1.9)와 (2.39, 1.9))를 주면 각각 `locate(u_probe)`의 모드를 고른다. `u_probe = u` (자료점 (2.4, 1.9))이면 단체 모드 (m > 0)를 고른다. 네 점 집합의 모든 자료점 p_i에서 `outputs!`가 f_i를 1e-12 안에서 준다 (`:linear`, `:nearest` 둘 다).
7. `refresh_mode!` 허용 오차: S1의 표에서 모드를 단체 s로 두고, 그 단체의 면 위의 점 (두 꼭짓점의 가운데)에서 맞은편 꼭짓점 쪽 반대로 1e-13 L만큼 밖으로 옮긴 입력을 주면 모드를 바꾸지 않는다. 1e-6 L만큼 옮기면 `locate`의 모드로 바꾼다.
8. 할당: S4 블록의 `simulation_output!`, `event_values!`가 한 번 부른 뒤 `@allocated == 0` (안 모드와 밖 모드 둘 다).
9. CLI: `examples/system/scattered_lookup_2d.toml`이 fixture S1 (BDF rtol 1e-8, atol 1e-11)과 `==`. S2~S5를 사례 글로 만들어 API와 같은 결과 (BDF rtol 1e-8, `==`). 오류: `extrap_method = "error"`, `x2`의 길이가 `x1`과 다름, 2D 표에 `x3`가 있음.

## 기존 테스트 변경

없음. 새 예제 "scattered_lookup_2d"는 예제 디렉터리를 도는 기존 테스트 (`packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `benchmarks/bench_system_speed.jl`의 예제 구조)에 들어간다. 둘 다 통과해야 한다 (`packages/NuriNetwork/test/sparse_network.jl`의 경로 비교는 회로망 블록이 있는 예제만 보므로 이 예제를 건너뛴다, 056a 문제 4). "희소와 밀집 BDF 끝 값"은 사건 없이 풀어 모드가 처음 값에 머문다. S1은 처음 단체의 1차식을 연장해도 값이 유한하다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_scattered_lookup_tables.jl`)

줄 `SCATTERED_LOOKUP <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<수>`. simscape와 events 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`. 상대 오차는 출력 열 (y₁, y₂)마다 max |차이| / max |기준|의 최대다 (056a와 같다).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 5개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_scattered_lookup_<모델>.csv`의 상대 차이 ≤ 아래 표 |
| B3 사건 | rtol 1e-10에서 사건 수 = 모드 전환 수 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림, 1e-10보다 작으면 1e-10. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| S1 | 6e-9, 6e-9, 2e-9 | 8e-5, 4e-7, 1e-8 | 3e-5, 4e-7, 5e-9 |
| S2 | 2e-9, 2e-9, 1e-10 | 3e-5, 4e-7, 2e-9 | 2e-5, 2e-7, 7e-10 |
| S3 | 3e-10, 1e-10, 1e-10 | 5e-7, 2e-8, 1e-10 | 3e-7, 7e-9, 1e-10 |
| S4 | 8e-9, 3e-9, 2e-9 | 9e-5, 1e-6, 6e-9 | 4e-5, 5e-7, 6e-9 |
| S5 | 9e-9, 2e-8, 7e-10 | 4e-5, 6e-7, 7e-9 | 2e-5, 5e-7, 6e-9 |

B2 한계 (시제품 세 방법의 최댓값의 3배): S1 2e-8, S2 2e-9, S3 1e-10, S4 7e-9, S5 8e-9.

시제품 측정 (`scattered_prototype.jl`, 칸마다 rtol 1e-6, 1e-8, 1e-10, 그리고 rtol 1e-10의 Simscape 차이):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| S1 | 2.0e-9, 1.8e-9, 5.0e-10; 1.2e-9 | 2.5e-5, 1.2e-7, 3.3e-9; 4.7e-9 | 9.7e-6, 1.2e-7, 1.5e-9; 2.9e-9 |
| S2 | 5.0e-10, 6.6e-10, 1.3e-11; 1.9e-10 | 6.9e-6, 1.3e-7, 3.7e-10; 5.6e-10 | 3.6e-6, 4.3e-8, 2.3e-10; 1.8e-10 |
| S3 | 9.1e-11, 2.5e-11, 4.6e-13; 2.8e-11 | 1.6e-7, 5.0e-9, 1.8e-11; 1.8e-11 | 6.9e-8, 2.1e-9, 8.2e-12; 2.3e-11 |
| S4 | 2.4e-9, 8.1e-10, 4.0e-10; 9.2e-10 | 2.9e-5, 3.1e-7, 2.0e-9; 2.3e-9 | 1.3e-5, 1.6e-7, 1.7e-9; 1.7e-9 |
| S5 | 2.8e-9, 3.8e-9, 2.1e-10; 6.9e-10 | 1.1e-5, 1.7e-7, 2.1e-9; 2.6e-9 | 5.4e-6, 1.4e-7, 1.8e-9; 2.4e-9 |

사건 시각은 다섯 모델, 세 방법 모두 기준해와 7.8e-16 s 안, 사건 수가 같다.

## 범위 밖

- Simscape `linear` 외삽에서 껍질 꼭짓점에 붙은 단체가 여럿일 때 Simscape가 고르는 단체 (규칙을 모름, ROADMAP 옵션 목록).
- 점 찾기 가속 (이웃 단체를 따라 걷기, 공간 격자). 개선 단계에서 한다.
- 네 점이 한 원 위 (다섯 점이 한 구 위)인 점 집합에서 MATLAB과 같은 분할 고르기.

## 허용 의존성

새 의존성 없음 (`LinearAlgebra`, `Random`은 표준 라이브러리).

## 합격 기준

1. 위 단위 테스트 1~9가 통과한다.
2. B1, B2, B3가 통과한다.
3. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 값 제외)과 기존 CLI 예제 출력이 바뀌지 않는다. 바뀐 출력은 새 줄 `SCATTERED_LOOKUP`과 새 예제의 구조 줄뿐이다.
4. 보고서 `docs/reports/056b-scattered-lookup-tables.md`.
