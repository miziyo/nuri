# AGENTS.md — 구현 에이전트 규칙

이 파일은 구현 에이전트(Codex CLI)가 작업 전에 반드시 읽는 규칙이다.
프로젝트 작업명은 **Nuri**다 (임시 이름).

## 역할

- **사용자:** 방향을 정하고, 작업을 실행시키고, 병합을 결정한다.
- **구현 에이전트 (Codex):** `docs/tasks/`의 작업 명세 하나를 구현한다.
- **검수 에이전트 (Claude):** 작업 명세를 쓰고, 구현을 검수하고, 벤치마크를 직접 실행한다.

## 작업 절차

1. `docs/tasks/NNN-이름.md` 하나만 읽고 그 범위만 구현한다.
2. 검수 에이전트가 브랜치 `task/NNN-이름`을 미리 만들어 둔다. 그 브랜치에서 작업한다.
3. 명세의 "합격 기준"을 모두 테스트로 만든다.
4. 아래 "샌드박스에서 Julia 실행" 방법으로 전체 테스트와 벤치마크를 실행하고 통과를 확인한다.
5. `docs/reports/NNN-이름.md`에 보고서를 쓴다 (아래 형식).
6. 멈춘다. git 쓰기 명령(`switch`, `add`, `commit`, `merge`)을 실행하지 않는다. 검수 에이전트가 검수 후에 커밋한다.

## 샌드박스에서 Julia 실행

구현 에이전트의 샌드박스에서는 `julia`가 PATH에 없고 Pkg가 사용자 depot에 쓰지 못한다.
Pkg 명령을 실행하지 않는다. `Manifest.toml`을 손으로 고치지 않는다. 아래 방법으로 실행한다 (PowerShell).

```powershell
$ws = (Get-Location).Path                             # 저장소 루트에서 실행한다
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"          # 끝의 ";"는 의도한 것이다
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriFlow3D;$ws\packages\NuriGeometry;$ws\packages\NuriGrid3D;$ws\packages\NuriHeat;$ws\packages\NuriMultibody;$ws\packages\NuriNetwork;$ws\packages\NuriODE;$ws\packages\NuriSystem;@stdlib"
$julia = "$env:USERPROFILE\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
```

- 새 패키지를 만들면 그 경로를 `JULIA_LOAD_PATH`에 추가한다.
- 새 패키지는 루트 `Project.toml`의 `[deps]`, `[sources]`, `[workspace]`에 손으로 추가한다. 검수 에이전트가 `Pkg.resolve()`를 실행한다.
- Julia가 실행되지 않으면 다른 방법을 시도하지 않는다. 구현을 끝내고 보고서에 "테스트를 실행하지 못했다"고 적는다.

## 범위 규칙

- 명세에 없는 기능을 추가하지 않는다.
- 명세가 모호하거나 틀렸으면 추측하지 않는다. 보고서의 "질문" 항목에 적고 멈춘다.
- `docs/tasks/`, `docs/benchmarks.md`, `ROADMAP.md`, `AGENTS.md`를 수정하지 않는다.
- 테스트의 기준값과 허용 오차를 바꾸지 않는다. 테스트가 실패하면 구현을 고친다.
- 고칠 수 없으면 실패한 상태 그대로 보고한다. 테스트를 삭제하거나 건너뛰지 않는다.

## 코드 규칙

- 언어는 Julia다. 지원 버전은 1.12 이상이다.
- 수치 핵심(이산화, 조립, 솔버, 연성)은 순수 Julia로 직접 구현한다.
- 외부 패키지는 명세의 "허용 의존성"에 있는 것만 추가한다. C/Fortran 바이너리를 감싸는 패키지는 금지한다.
- 표준 라이브러리(`LinearAlgebra`, `SparseArrays`, `TOML`, `Test`)는 자유롭게 쓴다.
- 이산화 기법과 솔버는 타입으로 정의하고 다중 디스패치로 교체할 수 있게 한다.
- 물리량은 SI 단위다. 변수 이름과 docstring에 단위를 적는다.
- 수치 계산에 전역 가변 상태를 쓰지 않는다. 솔버와 블록 타입의 등록 사전만 예외다.
- 사용자가 코드를 읽고 수치 원리를 배운다. 압축된 코드보다 읽기 쉬운 코드를 쓴다: 한 줄에 한 문장, 뜻이 드러나는 변수 이름, 수식 단계마다 짧은 주석. 여러 정의를 튜플 반복문이나 한 줄 `&&`/`||` 사슬로 압축하지 않는다.
- 공개 함수는 docstring을 가진다. docstring은 지배방정식 또는 수식을 포함한다.
- 식별자는 영어로 쓴다. 코드 주석, docstring, 문서(`docs/`)는 한국어로 쓴다.
- 조건 검사는 `if ... throw(...) end` 블록으로 쓴다. 한 글자 변수는 수식의 정해진 기호(`x`, `u`, `y`, `t`, `dt`, `dx`, `k`, `q`, `N`, `L`, `T`)와 반복문의 `i`, `n`만 쓴다.
- 조건은 부정을 감싸지 않고 직접 쓴다: `if !(k > 0)`가 아니라 `if k <= 0`. 논리값의 부정은 `!`로 쓴다: `isempty(x) == false`가 아니라 `!isempty(x)`.
- docstring은 필요한 내용만 쓴다. "별도의 오류 조건은 없다" 같은 빈 항목은 쓰지 않는다. 첫 줄의 함수 서명은 공백 4칸으로 들여 쓴다.
- 한 파일은 한 주제를 다룬다. 패키지의 주 파일은 `include`와 `export`만 가진다.
- 모든 파일은 BOM 없는 UTF-8로 저장한다.
- 모든 기능은 Julia API와 CLI(케이스 파일) 두 경로로 실행할 수 있어야 한다.

## 테스트와 벤치마크

- 단위 테스트: 각 패키지의 `test/runtests.jl`.
- 벤치마크: `benchmarks/` 폴더. 기준값, 출처, 허용 오차를 코드 주석에 적는다.
- 수렴 검증은 격자 3개 이상으로 관측 차수를 계산한다.
- 벤치마크 파일은 수치 결과만 검사한다. 보고서 파일의 존재 같은 것은 검사하지 않는다.
- 검수 에이전트가 쓰는 전체 실행 명령 (샌드박스 밖):

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
```

## 보고서 형식 (`docs/reports/NNN-이름.md`)

```
# NNN 보고서
## 구현한 것        (파일 목록과 한 줄 설명)
## 테스트 결과      (실행 명령과 출력 요약, 관측 수렴 차수 숫자)
## 명세와 다른 점   (없으면 "없음")
## 겪은 문제        (표: 문제 | 원인 | 해결 방법 | 상태. 없으면 "없음")
## 질문             (없으면 "없음")
```

- "겪은 문제"에는 구현 중 막힌 곳, 예상과 다른 결과, 시도했다가 버린 방법을 쓴다. 표의 행 하나가 문제 하나다. 상태는 해결, 받아들임, 우회, 결정 대기 중 하나다. 필요하면 표 아래에 자세한 설명을 쓴다. 검수 에이전트가 이 내용을 `docs/problems/NNN-이름.md`에 모은다.
