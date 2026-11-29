# 023 보고서

## 구현한 것

- `packages/NuriNetwork/src/thermal_elements.jl`과 `thermal_sources_sensors.jl`에 열 부품 14개의 방정식, 편미분, 생성자 검사를 구현했다. 기준 절점 `ground`는 0 K다.
- `packages/NuriNetwork/src/domains.jl`, `network_block.jl`, `algebraic_solve.jl`, `sparse_algebraic_solve.jl`에 `Thermal` 분야와 Newton 시작값을 연결했다. 열 절점은 293.15 K에서 시작한다. 기존 분야의 절점과 모든 내부 미지수는 0.0에서 시작한다.
- `packages/NuriNetwork/src/NuriNetwork.jl`과 `network_case.jl`에 Julia API와 CLI 부품 종류 및 매개변수를 등록했다. `examples/system/thermal_mass_convection.toml`에 H1을 추가하고 `benchmarks/bench_system_speed.jl`에서 독립 난수열로 구조를 검사한다.
- `packages/NuriNetwork/test/thermal.jl`에 명세의 단위 테스트 1~7을 추가하고 패키지 `test/runtests.jl`에 연결했다. `benchmarks/thermal_fixtures.jl`은 시제품의 부품 추가 순서와 입력 연결 순서로 H1~H6을 구성하며, `bench_thermal_blocks.jl`은 B1·B2를 검사한다.
- `benchmarks/compare/thermal_work_precision.jl`에 Nuri 측정과 CSV 출력을 구현했다. `alternating_timing.jl`의 `thermal` 항목에 MATLAB 함수와 비교 쌍 세 개를 등록했다.

## 테스트 결과

`AGENTS.md`의 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`를 사용했다. 아래 명령에서 `$julia`는 해당 실행 파일이다.

| 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 8,475/8,475 통과, 종료 코드 0. 전체 패키지 검사 6,848개에 새 열 단위 검사 184개와 H1의 기존 조밀·희소 경로 비교를 포함한다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 1,190/1,190 통과, 종료 코드 0. 새 열 벤치마크에서 B1 54건과 B2 18건을 통과했다. |
| `& $julia --startup-file=no bin/nuri.jl run <example.toml>` | 기존 예제 21개의 출력이 변경 전과 문자 단위로 일치했다. 새 H1 예제는 API 결과와 `==`로 일치했다. 300 s에서 질량 온도는 352.4893599865252 K, 열유량은 524.8935998652519 W였다. |
| `& $julia --startup-file=no benchmarks/compare/thermal_work_precision.jl .codex-depot/thermal_work_precision_023.csv` | 한 번 실행해 종료 코드 0을 확인했다. CSV 헤더가 명세와 같고, 12개 모델·솔버 조합마다 허용 오차 19개를 기록해 데이터 228행을 썼다. |
| `git diff --check` | 통과. 기존 `Project.toml`, `Manifest.toml`, `NuriSystem` 소스에 변경이 없다. |

B1의 최대 상대 오차는 H2 BDF `rtol=1e-6`에서 4.252930884e-5였다. B2의 최대 Simscape 상대 차이는 H2 BDF `rtol=1e-10`에서 1.024022754e-8이었다. 열 격자 30×30의 희소 경로 scd는 4.711891495970303이고 기존 열 격자의 scd는 4.71189147105078이었다. 차이는 약 2.49e-8로 한계 0.02 안이다.

기존 벤치마크 출력은 테스트 집계, 새 열 수치 출력 54줄과 H1 구조 검사 1줄을 제외하고 순서대로 비교했다. 787줄 중 786줄이 문자 단위로 일치했다. 022 B4 준비 시간은 0.223472 s에서 0.238330 s로 달라졌고 두 실행 모두 1.0 s 한계를 통과했다. 기존 자체 검사 수렴 차수는 2.0, 2.0이었고 정상 열전도 MMS 관측 공간 차수는 2.0013355, 2.0003338, 2.0000834였다.

샌드박스 지침에 따라 `Pkg.test()`는 실행하지 않았다. MATLAB 교대 측정은 검수 단계에 남겨 두었다.

## 명세와 다른 점

구현 차이는 없다. 기존 줄의 문자 일치 검사에서 022 B4의 실측 시간 값 한 곳에 차이가 있었다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기존 벤치마크의 022 B4 한 줄이 문자 단위로 달랐다 | `build_s`는 실행마다 재는 준비 시간이다 | 기존 측정과 출력을 유지했다. 두 실행의 1.0 s 한계 통과와 나머지 기존 786줄의 문자 일치를 확인했다 | 결정 대기 |

## 질문

합격 기준 2의 문자 비교에서 실행마다 달라지는 022 B4의 `build_s` 실측값을 제외해도 되는가?
