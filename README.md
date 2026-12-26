# Nuri

Nuri는 순수 Julia로 만드는 CAD, CAE, CFD 프로그램이다. Julia 1.12 이상에서 돈다.

- 1D 회로: Simscape의 블록 1,096개 가운데 1,095개. 기계, 전기, 유체, 열, 배터리.
- 3D 해석: 열전도, 구조 (진동, 접촉, 소성, 피로), 유동 (난류, 자유 수면, 열전달), 기구 동역학. 충돌은 바깥 솔버 OpenCourant로 푼다.
- CAD: 모델 파일이나 화면에서 부품과 조립품을 만든다. STEP을 읽고 쓴다.
- 브라우저 화면과 에이전트 연결 (MCP, 명령줄)이 있다.

**이어서 만들 사람이나 AI는 [docs/handoff.md](docs/handoff.md)를 먼저 읽는다.**
쓰는 법: [화면](docs/screen.md), [CAD](docs/cad.md), [에이전트](docs/agents.md), [충돌](docs/crash.md). 다른 툴과의 비교: [정확도](docs/accuracy.md).

```sh
julia --project=. -e "using Pkg; Pkg.instantiate()"
julia --project=. bin/nuri.jl gui   # 화면 (docs/screen.md)
julia --project=. test/run_changed.jl   # 바뀐 부분의 시험. 전체 시험은 docs/handoff/environment-and-testing.md
julia --project=. bin/nuri.jl version
julia --project=. bin/nuri.jl solvers
julia --project=. bin/nuri.jl run case.toml
julia -t auto --project=. bin/nuri.jl run case.toml   # CPU 여러 개로 계산 (3D 구조, 3D 유동)
julia --project=. bin/nuri.jl faces part.step   # STEP·STL 면 번호 보기 (경계 조건의 faces = [3])
julia --project=. bin/nuri.jl connect <폴더>   # 에이전트 (Claude Code, Codex, agy) 연결 (docs/agents.md)
julia --project=. bin/nuri.jl operations   # 에이전트가 부르는 조작 (docs/agents.md)
```

Windows에서는 여기서 "The project dependencies or compat requirements have changed since the manifest was last resolved" 경고가 나올 수 있다. 그대로 써도 된다. Pkg가 패키지 폴더의 경로를 `\`로 적어 확인 값을 셈하기 때문이고, 설치되는 것은 같다.

`case.toml` 예시:

```toml
[case]
name = "예제"
solver = "echo"

[parameters]
length_m = 1.0
```

workspace 설정은 [Pkg 공식 문서](https://pkgdocs.julialang.org/v1/toml-files/#The-%5Bworkspace%5D-section)의 `[workspace].projects`를 따른다. 루트 테스트는 `packages/`의 각 패키지 테스트를 호출한다.
