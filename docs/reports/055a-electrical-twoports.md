# 055a 보고서

## 구현한 것

- `packages/NuriNetwork/src/electrical_reference_elements.jl`, `electrical_twoports.jl`, `electrical_controlled_sources.jl`에 전기 부품 12개의 잔차와 해석적 Jacobian을 구현했다. Floating Reference에는 전압 상태와 상태 미분을 두었다.
- `packages/NuriNetwork/src/NuriNetwork.jl`, `network_case.jl`에 Julia API와 CLI 매개변수 키를 등록했다. `examples/system/dc_motor.toml`은 A4 전동기 회로다.
- `packages/NuriNetwork/test/electrical_twoports.jl`에 명세의 단위 테스트 1~8을 넣고 `runtests.jl`에 연결했다.
- `benchmarks/electrical_twoports_fixtures.jl`에 A1~A11 회로와 해석해, 기준 CSV 읽기를 구현했다. `benchmarks/bench_electrical_twoports.jl`에서 B1과 B2를 검증한다. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 목록에 `dc_motor`를 추가했다.
- `benchmarks/compare/electrical_twoports_work_precision.jl`에 정확도·시간 측정을 구현하고 `alternating_timing.jl`의 측정 표에 등록했다.

## 테스트 결과

Julia 1.13.3과 `AGENTS.md`의 PowerShell 샌드박스 환경을 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\electrical_twoports_work_precision.jl .codex-depot/055a-work-precision.csv
```

| 검사 | 결과 |
| --- | --- |
| 루트 전체 테스트 | 종료 코드 0. 전체 패키지 14,860개를 포함해 17,900개 통과. CLI, 벤치마크 재실행, 정리 규칙과 공개 문서 검사도 통과 |
| 055a 단위 테스트 | 198/198 통과. A1~A11 희소·조밀 BDF 출력의 정규화 최대 차이는 A3의 `1.0616333485e-13`이며 절대 차이는 `5.3024251656e-13` |
| 전체 벤치마크 | 3,335/3,335 통과. A1~A11의 B1 99개, B2 33개와 `dc_motor` 구조 검사 포함 |
| B1 해석해 대비 최대 상대 오차 | rtol `1e-6`, `1e-8`, `1e-10`에서 각각 `7.031455505e-6`, `1.685281891e-7`, `3.975130325e-9`. 세 최대값은 A5 BDF에서 관측 |
| B2 Simscape 대비 최대 상대 차이 | A10 BDF의 `4.707042938e-8` |

기존 벤치마크의 관측 수렴 차수는 `[2.0, 2.0]`이다. 루트 테스트에서 DOPRI5 한 걸음 보간의 관측 차수는 4차 보간에서 `[4.997663, 4.999418]`, 5차 보간에서 `[6.000898, 6.000369]`였다.

명세 커밋 직전의 `4e1d5b5`를 `.codex-depot/055a-baseline`에 풀어 같은 Julia 실행법으로 벤치마크 3,202개를 통과했다. 전후 출력의 `Test Summary` 앞에 있는 기존 1,932줄을 순서대로 비교했다. `SPARSE_NETWORK B4`의 `build_s` 값만 비교에서 빼면 차이가 0줄이다. 새 줄은 `ELECTRICAL_TWOPORTS` 99줄과 `ELECTRICAL 구조 dc_motor 저장 원소: 9 누락: 0` 한 줄이다. 기존 CLI 예제 44개는 양쪽의 CLI 진입 함수를 호출해 출력과 종료 코드를 비교했고 모두 일치했다. 새 `dc_motor`는 CLI와 API의 출력이 정확히 일치했다.

정확도·시간 측정은 한 번 실행했다. `.codex-depot/055a-work-precision.csv`는 헤더를 포함해 277줄이며 264점 성공, 12점 실패다. 시간은 전체 검증과 겹친 실행에서 수집했다. 실패점은 모두 `BDF step size too small`로 종료되었고 CSV의 `scd`와 `time_s`에 `NaN`으로 기록했다.

| 회로 | BDF 실패 rtol | NDF 실패 rtol |
| --- | --- | --- |
| A1 | `3.162278e-15`, `1.000000e-15` | `3.162278e-15`, `1.000000e-15` |
| A3 | `3.162278e-15`, `1.000000e-15` | `1.000000e-15` |
| A4 | `1.000000e-15` | `1.000000e-15` |
| A5 | `3.162278e-15`, `1.000000e-15` | `1.000000e-15` |

실행 기록은 `.codex-depot/`의 `055a-tests.log`, `055a-before-bench.log`, `055a-after-bench.log`, `055a-before-cli.log`, `055a-after-cli.log`, `055a-work-precision-errors.log`에 있다.

## 명세와 다른 점

구현 차이 없음. 루트 `Pkg.test()` 판정은 사용자가 지정한 샌드박스의 `test/runtests.jl` 전체 실행으로 확인했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| 기준 트리의 첫 압축 해제 실패 | Git의 `tar.exe`가 절대 경로의 드라이브 문자 `C:`를 원격 호스트로 해석했다. | 작업공간 기준 상대 경로로 압축을 풀었다. | 해결 |
| CLI 비교 도우미의 첫 실행 실패 | CRLF인 `bin/nuri.jl`에서 LF를 포함한 진입점 경계를 찾았다. | 줄바꿈 문자를 빼고 진입점 경계를 찾아 각 케이스를 실행했다. | 해결 |
| 정확도·시간 측정 12점 실패 | 극소 허용 오차에서 BDF·NDF가 최소 걸음 크기에 도달했다. | 실패점과 예외 메시지를 기록하고 같은 격자의 나머지 점을 측정했다. | 받아들임 |

## 질문

없음
