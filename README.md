# Nuri

Nuri는 순수 Julia 수치 해석 프로젝트다. Julia 1.12 이상을 지원하며, 현재는 workspace 패키지 구조, 수렴 검증 도구, TOML 케이스 로더, 솔버 등록 API, CLI와 벤치마크 실행기를 제공한다. 물리 솔버는 후속 작업에서 구현한다.

```sh
julia --project=. -e "using Pkg; Pkg.instantiate()"
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. bin/nuri.jl version
julia --project=. bin/nuri.jl solvers
julia --project=. bin/nuri.jl run case.toml
julia -t auto --project=. bin/nuri.jl run case.toml   # CPU 여러 개로 계산 (3D 구조, 3D 유동)
julia --project=. bin/nuri.jl faces part.step   # STEP·STL 면 번호 보기 (경계 조건의 faces = [3])
julia --project=. bin/nuri.jl connect <폴더>   # 에이전트 (Claude Code, Codex, agy) 연결 (docs/agents.md)
julia --project=. bin/nuri.jl operations   # 에이전트가 부르는 조작 (docs/agents.md)
```

`case.toml` 예시:

```toml
[case]
name = "예제"
solver = "echo"

[parameters]
length_m = 1.0
```

workspace 설정은 [Pkg 공식 문서](https://pkgdocs.julialang.org/v1/toml-files/#The-%5Bworkspace%5D-section)의 `[workspace].projects`를 따른다. 루트 테스트는 `packages/`의 각 패키지 테스트를 호출한다.
