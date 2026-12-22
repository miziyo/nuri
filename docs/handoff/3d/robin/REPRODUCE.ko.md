# 재현 절차

Julia 1.13.4 Linux, 1스레드에서 실행했다. B는 이번 전달본, U는 PC 백업 90df758의 별도 작업 사본, P는 직전 wallcheck 전달 폴더의 절대경로로 지정한다. 기존 파일을 교체하지 않는다. base.sha256은 기준으로 삼은 구현과 시험, dependencies.sha256은 추가 의존 파일을 검사한다. 줄바꿈 차이도 해시를 바꿀 수 있다.

```bash
set -e
cd "$B"
sha256sum -c SHA256SUMS
cd "$U"
sha256sum -c "$B/base.sha256"
sha256sum -c "$B/dependencies.sha256"
test ! -e docs/handoff/3d/robin
cp -R "$B/files/." .
export JULIA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
T=docs/handoff/3d/robin
R="$U/robin-results"
mkdir "$R"
julia --startup-file=no "$T/sample.jl" "$R/fem.csv"
julia --startup-file=no "$T/reference.jl" "$R/fv.csv"
julia --startup-file=no "$T/compare.jl" "$R" "$P/results/gradient/cases"
```

마지막 명령의 두 번째 인수를 생략하면 직전 TOML 비교 9개만 제외한다. 계산 없이 저장값을 대조하려면 빈 R에 전달본의 results/fem.csv와 results/fv.csv만 복사하고 마지막 명령을 실행한다. 비교표는 R/comparison.csv에 생성된다. 기존 솔버의 출력 폴더나 전달 폴더를 R로 지정하지 않는다.

sample.jl은 기존 예제와 test_wall.jl의 조건으로 단면 격자를 만들고 기존 shear_level과 wall_temperature를 호출한다. reference.jl은 기존 gradient/robin_reference.jl의 독립 검산 함수와 직사각형 속도 급수를 쓴다. 역류와 두꺼운 벽은 같은 검산식에서 외기 온도차와 벽 셀 수를 인수로 받은 시험 전용 함수로 계산한다. compare.jl은 두 CSV를 읽고 기준별 차이와 최세 단면에서 관측한 순위, 부호 대칭, 이전 결과를 확인한다.
