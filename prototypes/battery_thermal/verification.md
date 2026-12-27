# 배터리 변환과 비교 실험을 재현하는 방법

[사용법](README.md)의 1절 환경에서 저장소 루트를 현재 폴더로 둔다. 모든 출력에는 새 이름을 사용한다. 시연에 쓰는 배치와 재료는 합성 입력이다. 상용 모델이나 측정 데이터를 넣지 않았다.

## Julia 경로

```powershell
& $julia --startup-file=no "$p/test_module.jl"
& $julia --startup-file=no "$p/test_native.jl"
& $julia --startup-file=no "$p/test_types.jl"
& $julia --startup-file=no "$p/test_optional.jl"
& $julia --startup-file=no "$p/solve_optional.jl" "$p/series4.toml" cpu.toml 0.002 cpu
& $julia --startup-file=no "$p/response.jl" "$p/series4.toml" response.csv 0.002 cpu
```

기본 계산은 Julia CPU 경로다. `solve_optional.jl`은 명시적으로 고른 경우에만 외부 프로그램을 호출한다. `auto`는 기본 기준 100,000 자유도 이상에서 배정밀도 외부 풀이를 시도한다. 행렬과 우변을 보존하고 결과 크기, 유한성, 원래 식의 잔차와 열수지를 확인한다. 외부 실행이 실패하면 이유를 남기고 CPU에서 다시 푼다. `gpu`는 비교 실험이므로 실패하면 멈춘다. 이 임계값은 아래 PC에서 시도한 값이다. 다른 환경에서의 손익분기점은 다시 재야 한다.

## 다른 도구와 비교하기

[사용법](README.md) 3절의 `module-out`이 필요하다. `$py`, `$meshPython`은 각각 필요한 패키지가 설치된 Python 실행 파일의 전체 경로다. 이 비교에서는 Python 3.13.14, NumPy 2.5.5, SciPy 1.18.1, PyOpenCL 2026.1.5를 썼다. Gmsh는 별도 환경의 5.0.0을 썼다. 명령은 서로 독립적이다.

```powershell
& $py "$p/check_flux.py" "$p/module.toml" module-out fv-new.json
& $py "$p/compare_gpu.py" module-out cpu-new.json --cpu-only
& $julia --startup-file=no "$p/test_optional.jl" $py
& $julia --startup-file=no "$p/solve_optional.jl" "$p/series4.toml" auto.toml 0.001 auto $py
& $julia --startup-file=no "$p/test_response.jl" response-gpu $py | Out-File -FilePath batch.log -Encoding utf8
& $py "$p/summarize.py" response batch-new.json batch.log
foreach ($index in 1..5) {
    & $py "$p/compare_gpu.py" module-out "gpu-$index.json"
}
& $py "$p/summarize.py" gpu gpu-new.json gpu-1.json gpu-2.json gpu-3.json gpu-4.json gpu-5.json
& $meshPython "$p/mesh_check.py" "$p/module.toml" m4.csv --cols 2 --rows 2 --size 0.002 --repeat 5
& $meshPython "$p/mesh_check.py" "$p/module.toml" m96.csv --cols 12 --rows 8 --size 0.003 --repeat 3
& $py "$p/summarize.py" mesh mesh-new.json m4.csv m96.csv
```

- `check_flux.py`는 직육면체 경계와 칸이 맞는 이 예제에서 셀 중심 유한체적법으로 새 행렬을 만든다. `compare_gpu.py`는 반대로 Nuri의 행렬을 그대로 써서 선형 풀이만 비교한다. 작은 바이트 우선 환경에서 실행한다.
- GPU에는 배정밀도를 지원하는 OpenCL 장치가 필요하다. 전체 Julia 실행 시간, 외부 선형 풀이, 장치 안에서의 행렬 곱은 서로 다른 측정이다. 한 번 시작할 때 드는 비용이 커서 같은 행렬의 여러 우변을 함께 푸는 쪽이 유리했다.
- 메시 시험은 셀과 냉각판이 접촉면을 공유하도록 먼저 형상을 나눈다. 같은 모서리 분할을 두고 표면을 만드는 시간만 잰다. 표면의 넓이, 최소 품질, 각 부피를 둘러싼 모서리가 정확히 두 면에 쓰였는지 확인한다. 셀 96개 실험은 메시만 측정한다. 이 메시로 배터리 열전도를 풀지는 않는다.
- MATLAB과 Simscape가 있을 때만 이 폴더에서 `verify_module_simscape`를 실행한다. 직렬 저항 4개를 코드에서 만들고 전압과 전류의 곱을 구한다. 3D 온도나 전기화학의 검증은 별개다.
- 집계 파일 `fv03.json`, `gpu-nstats.json`, `q-batch.json`, `mesh-stats.json`과 `simscape.txt`는 화면에 쓴 고정 비교 기록이다. 같은 도구와 장치에서도 시간은 달라진다. 위 명령은 이전 기록을 보존한다.

## 화면과 파일 내보내기

Node.js에서 Playwright와 해당 브라우저가 준비돼 있으면 아래처럼 확인한다. 사용한 Playwright는 1.61.1이다. `playwright-core`만 설치했다면 `PWPKG` 환경 변수에 모듈 경로를 지정한다. 결과 접두어는 새 이름을 쓴다.

```powershell
node "$p/review.cjs" nuri-battery.html chromium- module-out chromium
node "$p/review.cjs" nuri-battery.html firefox- module-out firefox
```

화면 폭 320, 390, 768, 900, 1024, 1366, 1536 px에서 가로 넘침, 셀 선택, 발열 변경과 초기화, 내려받기, 물길 전환 및 외부 요청을 검사한다. HTML에 포함된 참고 시간은 이 검증을 진행한 PC의 값이다.

## 시간 변화와 냉각수 격자

[실행 절차](README.md)의 1절과 3절을 먼저 따른다. 아래의 `drive-check`는 새로운 폴더여야 한다. `test_transient.jl`은 검산에 쓴 시간별 입력 및 결과를 이 폴더 아래에 만든다. Python 비교는 NumPy와 SciPy가 있을 때 실행한다.

```powershell
& $julia --startup-file=no "$p/test_transient.jl" drive-check
python "$p/check_time.py" fv4.json --size 0.004 --substeps 8 --history drive-check/clock-4/history.csv
python "$p/check_time.py" fv2.json --size 0.002 --substeps 8 --history drive-check/display/history.csv
python "$p/render_demo.py" module-out time-view.html channel-out response-out drive-check/display
node "$p/review.cjs" time-view.html cr-time- module-out chromium drive-check/display
node "$p/review.cjs" time-view.html ff-time- module-out firefox drive-check/display
```

- `check_time.py`는 합성 4셀에서 별도로 세운 유한체적 행렬에 Crank–Nicolson 시간 적분을 적용한다. Nuri의 온도는 검산을 끝낸 후에 비교한다. 1D 표본 사이의 발열 보간만 같은 규칙을 쓴다.
- 공통 시각 121개에서 C03 중심과 상면 최고 온도, 전체 저장 에너지, 방열량을 비교한다. 수치해끼리의 차이다. 측정 자료를 넣지 않았다.
- 화면 생성기는 시각, 부품 순서, 형상, 발열, 열수지, 3D 좌표와 중심 온도까지 검사한다. 검사를 끄는 Python 최적화 옵션은 사용하지 않는다. 이력 폴더를 생략하면 기존 정상 화면이 열린다.
- 브라우저 시험은 재생과 일시정지, 최고점 이동, 전류가 끊긴 뒤의 냉각, 온도 단위와 파일을 대조한다. 마지막 인수는 내려받은 CSV와 입력을 원본과 대조할 때 지정한다.

별도 물길 예제에서 고체와 유체 격자를 분리해 확인하려면 매번 새 입력을 만든다. 원래 자동 격자를 쓸 때는 `input.flow["grid"]` 줄을 생략한다.

```julia
using NuriCore
using TOML
include("prototypes/battery_thermal/channel.jl")
using .ChannelModule
folder = "prototypes/battery_thermal"
source = NuriCore.load_case(joinpath(folder, "series4.toml"))
layout = TOML.parsefile(joinpath(folder, "channel_layout.toml"))
input = channel_case(source, layout; spacing_m=0.002)
input.flow["grid"] = Dict("cell_size" => 0.010 / 48)
answer = solve_channel(input)
answer.summary
answer.liquid.simulation.grid.h
```

계산에 쓴 세부 조건과 수치는 [검증 보고서](../../docs/reports/320a-battery-transient.md)에 있다.

## 전지 개수와 배치가 다른 결과

전지 1개(무부하), 4개(셀별 위치), 5개(별도 배치표)를 사용한다. 계산된 3D 입력과 이력은 그대로 저장한다. 화면을 다시 만들었을 때 같은 위치와 시각에 같은 온도가 표시되는지도 확인한다. 1절에서 안내한 실행 환경을 쓴다.

```powershell
$p = "prototypes/battery_thermal"
& $julia --startup-file=no "$p/test_view.jl" view-check
& $julia --startup-file=no "$p/view_module.jl" "$p/drive4.toml" four 0.002 4
```

브라우저 검사는 Node.js와 Playwright, 설치된 Firefox·Chromium이 있는 환경에서 따로 실행한다. `PWPKG`로 Playwright 모듈의 설치 위치를 지정할 수 있다. 화면 사용에는 필요 없다. 아래 명령은 실행 폴더에 화면 캡처를 저장하므로 기존 접두어와 겹치지 않게 한다.

```powershell
foreach ($browser in "firefox","chromium") {
    node "$p/check_view.cjs" view-check/flat/view.html "$browser-one-" view-check/flat $browser
    node "$p/check_view.cjs" four/view.html "$browser-four-" four $browser
    node "$p/check_view.cjs" view-check/five/view.html "$browser-five-" view-check/five $browser
}
```

각 브라우저에서 가로 320, 390, 640, 767, 820, 821, 1010, 1366, 1440 픽셀을 검사한다. 각각 두 너비에서 입력과 이력을 바이트 단위로, 최고 시각의 표본 전체를 숫자로 대조한다. 대조용 원본 화면은 수정하지 않는다.

## 배치표 편집과 계산

저장소 루트에서 다음을 실행한다. 레이아웃 시험에는 새 폴더를 지정한다. 편집기 자체는 외부 패키지를 쓰지 않는다. 화면 시험은 앞 절과 같은 Playwright, Firefox, Chromium이 필요하다. 회로명만 읽은 5셀, 배치표가 있는 5셀, 배치가 포함된 4셀, 무부하 1셀을 확인한다.

```powershell
& $julia --startup-file=no "$p/test_layout.jl" layout-check
foreach ($browser in "firefox","chromium") {
    foreach ($sample in "raw","given","four","flat") {
        node "$p/check_layout.cjs" "layout-check/$sample.html" "layout-check/$sample-$browser-" $sample $browser
    }
}
& $julia --startup-file=no "$p/check_edited.jl" layout-check
& $julia --startup-file=no "$p/check_budget.jl" layout-check/raw-firefox-roundtrip.toml energy-check
```

각 예제에서 화면 너비 320, 390, 750, 800, 930, 1024, 1320, 1550 픽셀을 확인한다. 5셀에서는 C01과 셀-05를 맞바꾸고 셀 폭을 26 mm, 냉각 유체를 20 °C로 바꾼다. 브라우저 두 종류에서 받은 표가 바이트 단위로 같아야 한다. `check_edited.jl`이 원본을 다시 풀고 표준 3D 입력에서 두 중심과 냉각 조건을 검사한다.

`check_budget.jl`은 같은 회로의 모든 적분 단계를 기록하여 입력과 방열의 사다리꼴 적분, 후진 오일러와 BDF2가 사용한 이산 열량을 따로 대조한다. 배포 화면의 CSV는 선택한 시각만 저장하므로 두 열량 차이가 같을 필요는 없다.

```powershell
foreach ($mm in 4,3,2) {
    & $julia --startup-file=no "$p/run_transient.jl" "$p/drive5.toml" "grid-$mm" ($mm / 1000) 8 layout-check/raw-firefox-roundtrip.toml
}
```

## 편집한 5셀의 독립 계산과 시간별 대조

[셀을 옮긴 배치표](edited5.toml)는 위 브라우저에서 내보낸 값이다. 화면 자동화 없이도 이 파일로 재현할 수 있다. Nuri 출력과 별도인 유한체적 검산에는 Python 3.11 이상과 NumPy 2 이상, SciPy가 필요하다. 검산 코드는 5셀 합성 입력에 한정된다. `$py`는 해당 환경의 Python 실행 파일이다.

```powershell
$env:OPENBLAS_NUM_THREADS = "1"
$env:OMP_NUM_THREADS = "1"
foreach ($mm in 4,3,2) {
    & $julia --startup-file=no "$p/run_transient.jl" "$p/drive5.toml" "sample-$mm" ($mm / 1000) 8 "$p/edited5.toml"
}
& $julia --startup-file=no "$p/run_transient.jl" "$p/drive5.toml" sample-quick 0.004 2 "$p/edited5.toml"
& $py -X utf8 "$p/reference_drive5.py" fv5 --all
$ref5 = "fv5/ref-1mm-0.25s.csv"
& $py -X utf8 "$p/test_drive5.py" sample-2 $ref5
& $py -X utf8 "$p/compare_drive5.py" sample-2 $ref5 centers.csv
& $py -X utf8 "$p/render_drive5.py" $ref5 sample-2 sample-3 sample-4 sample-quick compare5.html
```

`--all`은 13가지 공간·시간 간격을 계산한다. 생략하면 0.25 s에서 세 격자만 계산한다. 온도 CSV에서 `volume_max_K`는 유한체적 중심의 최고 온도, `top_max_K`는 단열 조건을 쓴 윗면 최고 온도다. `centers.csv`는 5개 셀의 중심에서 Nuri와 독립 계산의 온도와 그 차이를 담는다. 격자가 다른 두 결과는 각 셀의 기하학적 중심에서 비교한다.

Playwright와 두 브라우저가 설치돼 있으면 아래 절차로 화면 크기와 테마, 시간 이동, 셀 선택, 저장한 305개의 값을 검사한다. 이미지 이름이 겹치지 않도록 새 폴더에 저장한다. 첫 인수는 만든 HTML이고 뒤에는 화면 파일 이름의 앞부분과 예약 인수, 브라우저 이름을 쓴다.

```powershell
New-Item -ItemType Directory -Path compare5-check
foreach ($browser in "firefox","chromium") {
    node "$p/check_compare_drive5.cjs" compare5.html "compare5-check/$browser-" none $browser
}
```

[방법과 결과](../../docs/reports/320a-five-cell-crosscheck.md)에서 각 격자의 결과와 해석 범위를 확인할 수 있다.
