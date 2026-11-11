# 001 — 저장소 뼈대

먼저 `AGENTS.md`를 읽는다.

## 목표

이후 모든 작업이 쓰는 뼈대를 만든다: 패키지 구조, 수렴 검증 도구, 케이스 파일 읽기, CLI, 벤치마크 실행기.
물리 솔버는 이 작업의 범위가 아니다.

## 만들 것

### 1. 저장소 구조

```
Project.toml            # 루트. [workspace]로 packages/* 를 묶는다
.gitignore              # Julia 표준 (Manifest.toml 은 커밋한다)
LICENSE                 # MIT
README.md               # 프로젝트 한 문단, 실행 명령
packages/NuriCore/      # Project.toml, src/NuriCore.jl, test/runtests.jl
bin/nuri.jl             # CLI 진입점
benchmarks/run.jl       # 벤치마크 실행기
```

- Julia 1.12 이상의 workspace 기능을 쓴다. 문법은 Pkg 공식 문서에서 확인한다.
- 루트에서 `Pkg.test()`가 workspace의 모든 패키지 테스트를 실행해야 한다. workspace가 이를 직접 지원하지 않으면 루트 `test/runtests.jl`이 각 패키지 테스트를 호출한다.

### 2. `NuriCore` — 수렴 검증 도구

```julia
l2_error(numerical, exact, weights)   # sqrt(sum(w .* (u - ue).^2) / sum(w))
linf_error(numerical, exact)          # maximum(abs.(u - ue))
observed_order(h, err)                # 인접 쌍마다 p = log(e1/e2) / log(h1/h2), 길이 n-1 벡터
```

- `h`와 `err`는 길이가 같은 벡터다. 길이가 2보다 작으면 `ArgumentError`를 던진다.
- `err`에 0 또는 음수가 있으면 `ArgumentError`를 던진다.

### 3. `NuriCore` — 케이스 파일

```julia
load_case(path) -> Case
```

- TOML 파일을 읽는다. 필수 키는 `[case]` 표의 `name`(문자열)과 `solver`(문자열)다.
- `Case`는 `name`, `solver`, `params`(나머지 전체 Dict)를 가진 불변 구조체다.
- 필수 키가 없으면 어떤 키가 없는지 말하는 `ArgumentError`를 던진다.

### 4. `NuriCore` — 솔버 등록

```julia
register_solver!(name::String, f)   # f(case::Case) -> 결과
run_case(case::Case)                # 등록된 솔버를 찾아 실행
available_solvers() -> Vector{String}
```

- 등록되지 않은 `solver` 이름이면 사용 가능한 이름 목록을 포함한 오류를 던진다.
- 테스트용 `"echo"` 솔버를 등록한다. `"echo"`는 `case.params`를 그대로 돌려준다.
- 등록 표는 모듈 내부 상수 Dict다 (이것은 AGENTS.md의 "전역 가변 상태 금지"의 유일한 예외다).

### 5. CLI — `bin/nuri.jl`

```
julia --project=. bin/nuri.jl version        # 버전 출력
julia --project=. bin/nuri.jl solvers        # 등록된 솔버 이름 출력
julia --project=. bin/nuri.jl run <case.toml> # 케이스 실행, 결과 요약 출력
```

- 알 수 없는 명령이면 사용법을 출력하고 종료 코드 1로 끝난다.
- 성공하면 종료 코드 0이다.

### 6. 벤치마크 실행기 — `benchmarks/run.jl`

- `benchmarks/` 아래의 `bench_*.jl` 파일을 모두 찾아 실행한다.
- 각 파일은 `Test`의 `@testset`을 쓴다.
- 하나라도 실패하면 종료 코드가 0이 아니다.
- 이 작업에서는 `benchmarks/bench_core_selfcheck.jl` 하나를 만든다: 오차 `err = C*h^2`를 `observed_order`에 넣고 결과가 2임을 확인한다.

## 허용 의존성

표준 라이브러리만 (`LinearAlgebra`, `TOML`, `Test`, `Printf`).

## 합격 기준

1. `julia --project=. -e "using Pkg; Pkg.test()"`가 통과한다.
2. `julia --project=. benchmarks/run.jl`이 종료 코드 0으로 끝난다.
3. `observed_order([0.1, 0.05, 0.025], [1e-2, 2.5e-3, 6.25e-4])`가 `[2.0, 2.0]`이다 (허용 오차 1e-12).
4. `observed_order`의 오류 조건 2개를 테스트한다.
5. `load_case`의 정상 경우 1개와 필수 키 누락 경우 2개를 테스트한다.
6. `run_case`의 `"echo"` 경우와 미등록 솔버 경우를 테스트한다.
7. CLI 명령 3개와 알 수 없는 명령의 종료 코드를 테스트한다 (`run(`...`)` 사용).
8. `docs/reports/001-skeleton.md`가 있다.

## 범위 밖

물리 솔버, 격자, 선형 솔버, 시각화, CI 설정.
