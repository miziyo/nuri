# WallCHT3D 벽 중심선 적분 재현

클라우드의 기준은 직전 `/dev/shm/nuri-gradient-1222/source`다. 사용자가 알려 준 PC 백업은 `60109a1`이다. 원격 저장소는 조회하지 않았다. Julia 1.13.4 Linux에서 저장소 패키지와 표준 라이브러리만 사용했다. 추가 설치는 없다.

## 적용

B는 전달 폴더의 절대경로, U는 PC 기준 소스를 보존하고 만든 별도 복사본의 절대경로다. 새 출력 디렉터리가 없는 깨끗한 복사본을 사용한다. Bash에서 두 경로를 먼저 지정한다. 줄바꿈 변환도 SHA256을 바꿀 수 있다.

```bash
set -e
cd "$B"
sha256sum -c SHA256SUMS
cd "$U"
sha256sum -c "$B/base.sha256"
sha256sum -c "$B/dependencies.sha256"
test ! -e docs/handoff/3d/wallcheck
cp -R "$B/files/." .
```

`base.sha256`은 교체할 파일 3개, `dependencies.sha256`은 기존 시험과 주요 의존 파일 17개를 확인한다. `files/`만 적용한다. 기존 전달본, 테스트, 기준값은 바꾸지 않는다.

## 신규 시험과 예제

```bash
cd "$U"
export JULIA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
T=docs/handoff/3d
C="$T/wallcheck"
R="$U/wallcheck-results"
mkdir -p "$R/gradient/cases"
julia --version
julia --startup-file=no "$C/test_wallcheck.jl" "$R"
julia --startup-file=no run.jl examples/wallcht3d/rectangle.toml examples/wallcht3d/circle.toml wallcht
julia --startup-file=no "$C/check_export.jl" results/nuri-*
corner=$(dirname "$(grep -l '^source = "corner.toml"' results/nuri-*/checks.toml)")
julia --startup-file=no "$T/interface/check_csv.jl" "$corner"
```

세 입력의 출력 폴더를 `checks.toml`의 `source`로 구분한다. `results/nuri-*`에는 이번 세 폴더만 있어야 한다. CLI가 새로 표시하는 수치는 각 격자의 `levels[].thermal.midwall_W_m`이다. 이전 계면 투영값과 외삽은 별도로 유지된다.

## 기존 회귀와 보존 확인

```bash
julia --startup-file=no "$T/test_wall.jl"
cp thermal-*/*.toml "$R/gradient/cases/"
julia --startup-file=no "$T/interface/test_interface.jl"
julia --startup-file=no "$T/regression.jl"
julia --startup-file=no "$T/gradient/test_gradient.jl" "$R/gradient"
julia --startup-file=no "$T/gradient/robin_reference.jl" "$R/gradient/reference.csv"
julia --startup-file=no "$T/gradient/verify_gradient.jl" "$R/gradient"
julia --startup-file=no "$C/compare_cases.jl" "$R/gradient/cases" "$R/cases.csv"
```

직전 전달본이 있으면 마지막 명령에 세 번째 인수로 직전 `results/cases` 절대경로를 추가한다. 클라우드에서는 이 방식으로 각 사례의 중첩 TOML에서 새 키만 제외하고 이전의 모든 키와 값을 비교했다. 비교는 메모리에서 수행하고 원본은 보존한다. 이전 전달본 없이 실행하면 이 일치성 검사 7개만 해당하지 않는다.

## 해석을 다시 실행하지 않고 검산

```bash
cd "$U"
julia --startup-file=no docs/handoff/3d/wallcheck/check_export.jl "$B"/results/cli/*
```

이 검사는 절대온도와 좌표, 외곽 연결, 전도율을 사용한다. 두 방향의 변위와 온도차로 2×2 선형계를 풀어 단위 길이당 열량률을 계산한 뒤에만 저장된 적분값과 비교한다. 기본 8층 예제의 CSV 전용이다.
