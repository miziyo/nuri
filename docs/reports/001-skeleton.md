# 001 보고서

## 구현한 것

- `Project.toml`, `src/Nuri.jl`, `packages/NuriCore/Project.toml`: Julia 1.12 이상 workspace와 루트 테스트용 패키지 구성. 루트가 로컬 NuriCore를 의존하며 외부 패키지는 추가하지 않았다.
- `packages/NuriCore/src/NuriCore.jl`: 가중 L2 오차, 최대 오차, 인접 격자 관측 차수, 불변 Case, TOML 로더, 솔버 등록 및 echo 구현. 필수 메타데이터를 제외한 나머지 TOML 항목을 params에 보존한다.
- `bin/nuri.jl`: version, solvers, run 명령과 사용법 및 종료 코드 처리.
- `packages/NuriCore/test/runtests.jl`, `test/runtests.jl`: 수렴·오류 조건·케이스 로더·솔버 테스트, 각 패키지 테스트 호출, CLI 하위 프로세스 종료 코드, 벤치마크 실행 및 보고서 존재 확인.
- `benchmarks/run.jl`, `benchmarks/bench_core_selfcheck.jl`: 하위 폴더를 포함한 bench_*.jl 탐색과 Test 기반 실행, 세 격자의 이차 수렴 자체 검증. `.gitignore`, `LICENSE`, `README.md`: Julia 생성물 제외 규칙(Manifest.toml 제외하지 않음), MIT 라이선스, 실행 안내.

## 테스트 결과

**테스트는 구현 에이전트가 실행하지 못했다 (NOT run). 벤치마크도 실행하지 않았다. 통과 여부는 미확인이다.**

지정된 실행 파일: `C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe`.

1. 위 실행 파일의 `--version` 실행: 종료 코드 0, `julia version 1.13.3` 출력.
2. 위 실행 파일로 `--project=. -e "using Pkg; Pkg.test()"` 시도: 종료 코드 1. Pkg 초기화 중 `C:\Users\USER\.julia\registries\.pid` 파일 열기에 `permission denied (EACCES)`가 발생하여 테스트 본문 시작 전에 중단됐다.
3. 사용자 지시에 따라 depot 변경, 권한 우회, 추가 Julia 실행을 하지 않았다. `julia --project=. benchmarks/run.jl`은 실행하지 않았다.
4. 정적 검토: 합격 기준에 대응하는 테스트 코드, 로컬 의존 경로, workspace 설정, CLI 인수 및 종료 코드, benchmark 실패 전파를 확인했다. `git diff --check` 종료 코드 0. 새 파일들은 직접 읽어 검토했다. 정적 검토는 Julia 실행 검증을 대체하지 않는다.

관측 수렴 차수 측정값: **미측정**. 명세의 세 격자 `h = [0.1, 0.05, 0.025]`와 오차 `[1e-2, 2.5e-3, 6.25e-4]`에 대한 기대값은 `[2.0, 2.0]`이며, 테스트 허용 오차는 `1e-12`로 유지했다. 자체 검증 벤치마크도 `err = 1.0*h^2`의 기대 차수 2.0을 같은 허용 오차로 검사한다.

workspace 문법은 Pkg 공식 문서의 `[workspace]` 절에서 확인했다: https://pkgdocs.julialang.org/v1/toml-files/#The-%5Bworkspace%5D-section . Aside 조회는 샌드박스 계정의 인증 키 접근 제한으로 실패하여 웹 조회 도구로 공식 문서를 확인했다.

## 명세와 다른 점

기능 범위 차이 없음. 이번 실행에 대한 사용자 절차 변경을 적용했다: 기존 `task/001-skeleton` 브랜치에서 작업했고 git 쓰기 명령 및 커밋·병합을 실행하지 않았다. depot 권한 오류로 테스트와 벤치마크 실행 확인은 검수자에게 남아 있다. Manifest.toml은 Pkg 초기화 실패로 생성되지 않았으며 수작업으로 만들지 않았다. 보고서는 요청대로 덮어썼다.

## 질문

없음
