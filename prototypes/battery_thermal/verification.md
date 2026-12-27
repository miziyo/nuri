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
