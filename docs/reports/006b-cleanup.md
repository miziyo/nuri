# 006b 보고서

## 구현한 것

기존 Julia 파일 26개를 수정하고 `test/cleanup.jl`을 추가했다. 수치 계산식과 연산 순서,
공개 이름·인자·필드, 기존 오류 메시지는 보존했다. 동작 변경은 명세에 지정된
`observed_order`의 격자 간격 검사뿐이다. 아래 파일 경로에서 패키지 이름은
`packages/` 아래를 뜻한다.

### 1. 부정을 감싼 조건: 10개 파일, 24곳

| 파일 | 수정 개수 |
|---|---:|
| `NuriCore/src/case.jl` | 3 |
| `NuriCore/src/errors.jl` | 3 |
| `NuriCore/src/registry.jl` | 2 |
| `NuriHeat/src/grid.jl` | 2 |
| `NuriHeat/src/steady.jl` | 1 |
| `NuriHeat/src/transient.jl` | 3 |
| `NuriHeat/src/tridiagonal.jl` | 2 |
| `NuriSystem/src/block_system.jl` | 2 |
| `NuriSystem/src/signal_blocks.jl` | 1 |
| `NuriSystem/src/simulate.jl` | 5 |

길이와 정수 범위는 직접 비교하고, 복합 조건은 드모르간 법칙으로 풀었다.
기존 양수 검사가 NaN을 거부하면서 +Inf를 허용하던 곳은 `isnan(value) || value <= 0`으로
같은 진리표를 유지했다. 정수 타입 검사는 먼저 평가하여 뒤쪽 비교의 단락 평가도 보존했다.
출력 포트 범위 검사도 NaN을 계속 거부한다.

### 2. 논리값 비교: 6개 파일, 19곳

| 파일 | 수정 개수 |
|---|---:|
| `NuriSystem/src/case_solver.jl` | 3 |
| `NuriSystem/src/thermal_case.jl` | 3 |
| `NuriSystem/src/thermal_components.jl` | 5 |
| `NuriSystem/src/thermal_network.jl` | 1 |
| `NuriSystem/src/thermal_network_block.jl` | 5 |
| `NuriSystem/test/thermal_network.jl` | 2 |

불리언 값이나 함수 호출을 직접 부정했다. 기존 테스트 2개의 불리언 비교도 같은 검사로
풀어 썼으며 삭제하거나 완화하지 않았다. 케이스 입력의 타입 검사는 `isa`를 유지했다.

### 3. 문서: 18개 파일, docstring 66개

| 파일 | 정리한 docstring 개수 |
|---|---:|
| `NuriCore/src/case.jl` | 2 |
| `NuriCore/src/errors.jl` | 3 |
| `NuriCore/src/registry.jl` | 4 |
| `NuriCore/src/dense_solve.jl` | 1 |
| `NuriHeat/src/grid.jl` | 2 |
| `NuriHeat/src/steady.jl` | 3 |
| `NuriHeat/src/tridiagonal.jl` | 1 |
| `NuriHeat/src/time_integrators.jl` | 5 |
| `NuriHeat/src/transient.jl` | 2 |
| `NuriSystem/src/block_interface.jl` | 8 |
| `NuriSystem/src/signal_blocks.jl` | 5 |
| `NuriSystem/src/block_system.jl` | 3 |
| `NuriSystem/src/ode_methods.jl` | 4 |
| `NuriSystem/src/simulate.jl` | 3 |
| `NuriSystem/src/case_solver.jl` | 1 |
| `NuriSystem/src/thermal_components.jl` | 7 |
| `NuriSystem/src/thermal_network.jl` | 4 |
| `NuriSystem/src/thermal_network_block.jl` | 8 |

서명은 공백 4칸으로 들여 쓰고, 요약·독립된 수식·필요한 인자와 단위를 적었다.
추상 타입은 생성할 수 없으므로 타입 이름을 서명으로 적었다.
의미 없는 반환값·오류 문장과 기계적인 공통 틀을 제거했다.
`l2_error`와 `theta`의 원리 주석은 함수 내부에 두어 Julia의 문서 연결도 확인했다.

### 4. 열회로망 디스패치: 2개 파일

`NuriSystem/src/thermal_network.jl`의 부품 검사는 절점 수·저항·열용량·온도원 성질을
조회하는 함수로 바꿨다. 중복 연결의 검사 순서와 오류 문구는 유지했다.

`NuriSystem/src/thermal_network_block.jl`에 성질 조회 메서드를 모았다.
내부 가변 구조체 `ThermalAssembly` 하나가 조립 행렬·벡터·인접 목록과 절점·포트 순서를
보관한다. 6개 부품의 조립을 각각의 메서드로 나누고 정의 식을 주석으로 적었다.
기존 미등록 부품의 무기여 동작은 기본 메서드로 보존했다.
두 출력 종류의 직접 전달 판정과 값 계산도 각각의 메서드로 나눴다.
두 파일에 `isa`는 남아 있지 않다.

부품 순회, 저항의 네 행렬 원소 갱신, 열원 누적, 상태·포트 추가, 행렬 부분 추출,
대수 방정식 우변 계산과 열유량 출력의 부동소수점 연산 순서는 그대로다.

### 5. 원리 주석: 지정된 10개 파일

| 파일 | 보충한 이유와 원리 |
|---|---|
| `NuriCore/src/errors.jl` | 셀 가중 평균의 적분 의미, 오차 비율에서 관측 차수를 유도하는 과정 |
| `NuriCore/src/dense_solve.jl` | 작은 피벗과 반올림 오차, 남은 행·열 갱신으로 인한 O(N³) 계산량 |
| `NuriHeat/src/tridiagonal.jl` | 엄격한 행 대각 지배라는 충분조건, 인접 원소만 갱신하는 O(N) 계산량 |
| `NuriHeat/src/steady.jl` | 내부 면 열유속의 상쇄와 에너지 보존, 반 셀 경계 거리 |
| `NuriHeat/src/time_integrators.jl` | θ의 가중 평균 의미, Euler 일차·Crank–Nicolson 이차 정확도 |
| `NuriHeat/src/transient.jl` | 좌변·우변 구성, 양해법 안정 한계와 오차 증폭, 음해법의 결합 방정식 |
| `NuriSystem/src/ode_methods.jl` | Euler 일차, Heun 예측·수정 평균과 이차, RK4 기울기·가중치와 사차 |
| `NuriSystem/src/execution_order.jl` | 상류 출력 우선, 적분기의 의존성 차단, 대수 루프의 동시성 |
| `NuriSystem/src/simulate.jl` | 중앙 적분기의 모델 교환, 미분 전 출력 계산, RK 단계마다 재평가 |
| `NuriSystem/src/thermal_network_block.jl` | 대수 온도 우선, G 대칭성, across·through 변수, 떠 있는 절점의 영공간 |

차수 설명에는 매끄러운 해라는 전제를 적었다. RK4 가중치는 두 중점 항을 합쳤을 때
Simpson의 1:4:1 비율과 같다고 설명하여 서로 다른 예측 상태를 쓰는 차이도 보존했다.

### 6. 관측 차수 입력 검사: 구현 1개 파일, 테스트 1개 파일

`NuriCore/src/errors.jl`에서 양수가 아니거나 유한하지 않은 격자 간격과 인접한 동일
간격에 `ArgumentError`를 추가했다. 기존 오류 검사 순서와 정상 입력의 로그 계산식은
유지했다. `NuriCore/test/runtests.jl`은 각 위치의 0·음수·±Inf·NaN, 처음과 뒤쪽의
동일 간격, 허용되는 비인접 중복 간격을 검사한다.

### 7. 나머지 정리와 회귀 검사

`NuriHeat/src/steady.jl`의 연쇄 대입 1곳을 문장 2개로 풀었다.
오른쪽 계수 곱은 여전히 한 번만 계산한다.
`NuriSystem/test/runtests.jl`의 반복문 밖 단문자 단계 수 변수 4곳을 `n_steps`로 바꿨다.
`src/Nuri.jl`에는 파일 역할 주석 1개를 추가했다.

패키지 테스트 4개 파일에 동작 검사 52개를 추가했다.
NaN 입력 회귀 검사, 기존 +Inf 허용 검사, 격자 간격 검사, 조립된 6개 부분 행렬과
절점·상태·입출력 순서, 열원 누적의 부동소수점 순서를 검사한다.
`test/cleanup.jl`에는 정리 규칙 검사 354개를 추가하고 `test/runtests.jl`에서 실행한다.
문서 서명 66개와 공개 문서 바인딩 58개, 소스 38개의 표기·인코딩·첫머리 주석,
두 열회로망 파일의 타입 분기 제거를 검사한다.

주석·docstring·보고서는 한국어이며 파일은 BOM 없는 UTF-8이다.
벤치마크 파일, CLI 파일, 예제 케이스, 패키지 설정과 Manifest는 수정하지 않았다.
보호 대상 문서도 수정하지 않았다. git 쓰기 명령과 Pkg 명령은 실행하지 않았다.

## 테스트 결과

### 실행 환경과 명령

AGENTS.md의 실행 파일과 depot 설정을 사용했다. 기존 NuriSystem도 읽을 수 있도록
LOAD_PATH에 그 패키지 경로를 포함했다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;$ws\packages\NuriSystem;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
```

| 검사 | 결과 |
|---|---|
| 패키지 테스트 | 495/495 통과 |
| CLI 정상·오류 경로 | 12/12 통과 |
| 벤치마크 실행·수렴 출력 통합 검사 | 2/2 통과 |
| 열회로망 RC CLI 통합 검사 | 2/2 통과 |
| 정리 규칙·공개 문서 | 354/354 통과 |
| 전체 테스트 합계 | 865/865 통과 |
| 별도 벤치마크 실행 | 29/29 통과 |

추가한 문서 검사에서 처음에는 닫는 따옴표를 문서 시작으로 읽고, 실행 환경에 없는
문서 조회 메서드를 호출하여 실패했다. 전체 문서 블록을 읽고 실제 문서 바인딩을
조회하도록 고쳤다. 이 검사는 주석 위치 때문에 연결되지 않았던 문서 2개도 발견했으며,
해당 주석을 함수 내부로 옮긴 후 통과했다. 기존 수치 테스트를 삭제·완화하지 않았다.

### 출력 동일성

소스를 수정하기 전에 벤치마크와 예제 5개의 CLI 출력을
`.codex-depot/006b-baseline/`에 저장했다. 수정 후 출력과 전체 테스트 로그는
`.codex-depot/006b-after/`에 저장했다.
검증 명령은 다음과 같다.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .codex-depot/006b-verify.ps1
```

스크립트는 각 프로세스의 종료 코드 0을 확인한다. 벤치마크는 `Test Summary:`로
시작하는 자동 헤더와 바로 다음 행만 제외하고, 나머지 줄을 순서대로 연결하여
`.NET StringComparison.Ordinal`로 문자 단위 비교했다. CLI는 다음 5개 케이스 각각의
전체 출력 파일을 같은 방식으로 비교했다. 모든 비교가 일치했다.

| CLI 케이스 | 결과 |
|---|---|
| `examples/heat1d_steady/rod.toml` | 전체 문자 일치 |
| `examples/heat1d_transient/rod.toml` | 전체 문자 일치 |
| `examples/system/first_order_lag.toml` | 전체 문자 일치 |
| `examples/system/thermal_rc.toml` | 전체 문자 일치 |
| `examples/system/thermostat.toml` | 전체 문자 일치 |

추가로 수정 전 소스를 `.codex-depot/006b-baseline/sources/`에 보존했다.
`.codex-depot/006b-audit.txt`를 같은 Julia 실행 방법으로 실행하여 기존 검사식 AST
222개와 `ArgumentError` 생성식 64개, 모든 기존 export 선언이 보존됨을 확인했다.
줄 번호, 단계 수 변수 이름 변경, 동치인 불리언 비교 변환만 정규화했으며,
중복 검사식도 개수대로 일대일 대응시켰다. 감사 검사 323개가 통과했다.

`.codex-depot/006b-source-audit.cjs`로 수정 항목별 개수와 저장소 파일의
엄격한 UTF-8 해독·BOM 부재를 확인했다. 결과는
`.codex-depot/006b-after/source-audit.json`에 저장했다.
`git diff --check`도 통과했다.

### 관측 수렴 차수

다음은 기준 출력과 동일한 최종 인접 격자 쌍의 관측 차수다.
전체 배열은 수정 전후 벤치마크 출력 파일에 있다.

| 문제와 기법 | 관측 차수 |
|---|---:|
| 정상 균일 열원 | 2.0000000003733778 |
| 정상 제조 해 | 2.0000834331017723 |
| 비정상 전진 Euler | 1.0018671916317619 |
| 비정상 후진 Euler | 0.998142901999104 |
| 비정상 Crank–Nicolson | 2.000004421967933 |
| 시공간 수렴 | 2.000043108458663 |
| 일차 지연 Euler | 1.0029956360350054 |
| 일차 지연 Heun | 2.0136514533984666 |
| 일차 지연 RK4 | 4.015030787533469 |
| 질량·스프링 RK4 | 3.989875991508043 |
| 열 RC Euler | 1.0029956360360344 |
| 열 RC Heun | 2.0136514535902514 |
| 열 RC RK4 | 4.015041348123522 |
| 두 열용량 RK4 | 4.012126947168702 |
| 온도 제어 RK4 | 4.019021986780271 |

## 명세와 다른 점

없음. 동작 변경 없이는 고칠 수 없는 기존 사항은 아래에 기록했다.

## 질문

기존 공개 필드 `SteadyHeat1D.q`는 단문자 허용 목록에 없다. 이름을 바꾸면 기존
필드 접근 API가 달라지므로 이번 작업에서는 보존했다. 필드명을 바꾸려면 후속
API 변경 작업에서 결정해야 한다.

기존 `SOLVERS`와 `BLOCK_TYPES` 전역 가변 사전은 등록 API가 호출 사이에 설정을
유지하는 저장소다. 이를 제거하면 등록 API의 상태 보관 방식이 달라지므로 유지했다.
새 전역 가변 상태는 추가하지 않았다.

## 검수 메모 (검수 에이전트, 2026-11-12)

- 검수 결과: `Pkg.test()` 866개 통과. 벤치마크 수치 출력 35줄과 CLI 예제 5개의 출력이 작업 전과 문자 단위로 같다.
- 검수 에이전트가 고친 것: `add_to_assembly!`의 기본 메서드가 조립 메서드 없는 부품을 조용히 무시했다. `ArgumentError`를 던지게 바꾸고 테스트 1개를 추가했다.
- 질문 1의 답: `q`는 열원의 정해진 기호다. `AGENTS.md`의 허용 목록에 `q`를 추가했다.
- 질문 2의 답: 솔버와 블록 타입의 등록 사전은 허용한다. 금지 대상은 수치 계산의 전역 가변 상태다. `AGENTS.md`에 이 구분을 적었다.
