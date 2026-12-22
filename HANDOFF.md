# Nuri 3D 인수인계 · 2026-12-22

## 여기서 시작 · 3D 외기 대류와 역방향 냉각

[분석과 범위](docs/handoff/3d/robin/HANDOFF.ko.md) · [42개 비교](docs/handoff/3d/robin/results/comparison.csv) · [Linux 실행](docs/handoff/3d/robin/logs) · [PC 재검증](docs/handoff/3d/robin/pc) · [1D 별도 인계](https://github.com/miziyo/nuri/blob/codex/backup-1d-155-20261222/HANDOFF.md)

벽 중심선 구현은 90df758에 있다. 이번 단계는 검증 자료와 코드를 추가했다. Linux와 Windows에서 각각 420건을 통과했다. 단면을 가장 세밀하게 나누고 축 96구간으로 맞춘 독립 유한체적 기준에서 일반 대류와 역방향의 오차는 기존 투영 +0.01696%, 중심선 +0.02516%다. 두꺼운 벽에서는 각각 −0.57853%, +0.04642%다. 둘 중 하나가 항상 우세하다는 가설은 [초기 시험](docs/handoff/3d/robin/logs/hypothesis.log)에서 기각됐다. 축 48구간의 결과를 단면·축 공동 극한과 비교하면 순위가 바뀐다. 최종 확인은 그 예외를 포함한 재현 시험이다. 기존 허용오차와 솔버를 보존했다.

다음에는 축 방향 1차 오차를 줄이거나 더 세분한 격자로 분리해 검증한다. 국소 최댓값은 미인증이다. 저장소 루트에서 다음을 실행한다. 아래 wallcheck 절의 두 균일 열유속 결과는 별도 조건이다.

```bash
mkdir robin-results
julia --startup-file=no -O0 docs/handoff/3d/robin/sample.jl robin-results/fem.csv
julia --startup-file=no -O0 docs/handoff/3d/robin/reference.jl robin-results/fv.csv
julia --startup-file=no -O0 docs/handoff/3d/robin/compare.jl robin-results docs/handoff/3d/wallcheck/results/gradient/cases
```

검증이 끝날 때마다 원본 및 실패 기록을 보존하고 여기 변경·시험·남은 오차와 재현법을 추가한 뒤 GitHub 백업과 원격 해시를 대조한다. main 병합은 사용자가 결정한다.

## 3D · 벽 중심선 열량률 추가

[수식과 검증 결과](docs/handoff/3d/wallcheck/HANDOFF.ko.md) · [7개 조건](docs/handoff/3d/wallcheck/results/cases.csv) · [클라우드 로그](docs/handoff/3d/wallcheck/logs) · [Windows 검증](docs/handoff/3d/wallcheck/pc)

벽 내부 열원이 없고 축 전도를 생략한 경우를 다룬다. 기존 진단을 유지하면서 짝수 층의 중심선에서 온도 기울기를 적분한 `midwall_W_m`을 별도로 추가했다. 균일 열유속의 직사각형에서 기존 외삽 +0.07312%와 새 최세격자 +0.03996%, 원형 +0.23469%와 +0.01303%를 확인했다. 세 격자의 관측 차수는 각각 2.114·2.084, 1.977·2.016이다. 일반 외기 대류 및 역방향은 외벽 적분 대비 +0.01797%에서 +0.02617%로 오차가 증가했다. 국소 최대값은 여전히 미인증이다.

Linux 1,238건 통과. 직전 60109a1의 교체 대상 3개와 의존 파일 17개의 해시를 확인하고 PC에서 새 시험 234건, CLI 검산 16건, L형 CSV 17건을 재검증했다. 이 브랜치에는 이미 변경 사항이 들어 있다. [재현 안내](docs/handoff/3d/wallcheck/REPRODUCE.ko.md)의 전달본 적용 절차는 건너뛴다. 저장소 루트의 새 복사본에서 다음 명령을 실행한다.

```bash
mkdir -p wallcheck-results/gradient/cases
julia --startup-file=no -O0 docs/handoff/3d/wallcheck/test_wallcheck.jl wallcheck-results
julia --startup-file=no -O0 run.jl examples/wallcht3d/rectangle.toml examples/wallcht3d/circle.toml wallcht
julia --startup-file=no -O0 docs/handoff/3d/wallcheck/check_export.jl results/nuri-*
```

다음에는 일반 외기 대류와 역방향을 독립 기준으로 검증한다. [1D 인계](https://github.com/miziyo/nuri/blob/codex/backup-1d-155-20261222/HANDOFF.md)는 별도 브랜치다. 아래는 과거 단계의 기록이다.

## 여기서 시작 · 3D 복원 확인

GitHub 백업 **8887bd1**을 별도 폴더에 풀어 아래 명령 그대로 재실행했다. Windows에서 [기울기 173건](docs/handoff/3d/restored/git3-test_gradient.log), [독립 대조 111건](docs/handoff/3d/restored/git3-verify_gradient.log), [CLI 3입력](docs/handoff/3d/restored/git3-cli.log)이 모두 성공했다. 로그의 PC 경로는 `<repo>`로 줄였다. 이번 커밋은 인계 문서와 증거만 추가한다.

클라우드 최신 시험은 953건 통과했다. 다음 AI는 이 브랜치를 사용한다. 아래 출구 기울기 절의 후속 작업부터 진행하며 그보다 아래의 계면·전단 단계는 이력이다. 이전 클라우드 압축 파일은 필요 없다. 검증 단계가 끝날 때마다 변경 파일, 실행 명령, 남은 오차와 다음 작업을 여기 기록하고 이 브랜치에 백업한 뒤 원격 커밋을 확인한다.

## 2026-12-22 · 3D 최신 인계 — 출구 기울기와 열유량

1. 이 브랜치의 직전 기준은 be5577d다. 클라우드 Linux의 세 격자 진단을 Windows 복원본에서도 재검증했다. 기존 온도장과 단일 격자 결과를 보존하고 별도 1차 Richardson 추정을 추가했다.
2. [분석과 한계](docs/handoff/3d/gradient/HANDOFF.ko.md)에서 원형 유체의 외주 열입력 대비 오차는 +1.00759%에서 −0.04553%, 고전도 벽은 독립 유한체적 최세격자 대비 +0.45252%에서 +0.01391%가 됐다. 국소 최댓값의 정확도는 미확정이다.
3. Linux 신규 173건과 독립 대조 111건, 유한체적 64건, 계면 99건, CSV 17건, Profile3D 220건, WallCHT3D 269건이 통과했다. Windows에서 신규 173건과 대조 111건 및 3가지 CLI 입력이 성공했다.
4. 다음 작업은 직사각 벽의 비수축 원인과 원형 벽의 잔차를 분리하는 것이다. 격자 변화량이 줄지 않을 때 외삽값을 확정값으로 쓰지 않는다. 아래 과거 기록과 별도로 현재 소스는 이 브랜치 루트에 있다.

저장소 루트에서 아래 명령을 실행한다. 패키지 경로는 AGENTS.md대로 설정한다. 결과 원본은 복사해 보존한다.

```sh
cp -R docs/handoff/3d/gradient/results gradient-run
julia --startup-file=no -O0 docs/handoff/3d/gradient/test_gradient.jl gradient-run
julia --startup-file=no -O0 docs/handoff/3d/gradient/verify_gradient.jl gradient-run
julia --startup-file=no -O0 run.jl examples/wallcht3d/circle.toml docs/handoff/3d/gradient/conductive.toml wallcht
```

[1D 별도 인계](https://github.com/miziyo/nuri/blob/codex/backup-1d-155-20261222/HANDOFF.md). 두 백업은 main에 병합하지 않았다.

## 전단 회귀 재현

원래의 [전단 회귀 92건](docs/handoff/3d/controls.jl)과 [형상 회귀 220건](docs/handoff/3d/regression.jl)은 각각 다른 시험이다. 950885a 계면 변경 후 Windows에서 `julia --startup-file=no -O0 docs/handoff/3d/controls.jl`로 [전단 회귀 92건](docs/handoff/3d/windows-shear.log)을 모두 통과했다. 솔버 변경은 없다. 아래 계면 열량 검증에 이어 고전도 벽과 원형 유체 오차를 다룬다.

## 최신 단계 · 계면 열량 독립 계산

[구현과 수치 결과](docs/handoff/3d/interface/HANDOFF.ko.md) · [8조건 24행](docs/handoff/3d/interface/results/comparison.csv) · [Windows 재검증](docs/handoff/3d/interface/windows-test.log)

기준 ef46d24에서 [기존 파일 여섯 개](docs/handoff/3d/interface/base.sha256)의 SHA-256을 확인했다. 물질별 L² 기울기 투영을 추가해 L형 최종 격자의 오차가 유체 +0.5393% → +0.4296%, 고체 −0.7949% → −0.1809%로 줄었다. 약형 열수지와 직접 미분 결과도 보존한다. 원형 유체 +1.008%, 고전도 벽 +0.305%와 일부 중간 격자는 더 확인해야 한다. 국소 최대값은 검증하지 않았다.

저장소 루트에서 아래 명령을 실행한다. 마지막 두 검사는 보관한 결과를 사용한다.

```sh
julia --startup-file=no docs/handoff/3d/interface/test_interface.jl
julia --startup-file=no run.jl wallcht
julia --startup-file=no docs/handoff/3d/interface/check_csv.jl docs/handoff/3d/interface/results/corner
julia --startup-file=no docs/handoff/3d/interface/compare.jl docs/handoff/3d/interface/results/cases
```

Linux에서 신규 99건, CSV 검산 17건, 기존 벽 269건, 형상 220건 통과. Windows에서 신규 99건과 L형 CLI 격자 검사 통과. 다음에는 원형과 고전도 벽에서 격자 오차의 원인을 분리한다.

## 이전 기록 · WallCHT3D

이 브랜치 `codex/backup-3d-wallcht-20261222`의 최신 커밋에서 시작한다. 1cf91cb의 Round3D 이후 Cylinder3D, TubeCAD3D, Profile3D, Shear3D, WallCHT3D를 포함한다. 누적 변경은 이미 적용되어 있다. [1D 기록](https://github.com/miziyo/nuri/blob/codex/backup-1d-155-20261222/HANDOFF.md)은 별도 브랜치다.

## 실행과 검증

저장소 루트에서 실행한다. 각 시험은 임시 결과 디렉터리를 만들므로 쓰기 가능한 작업 사본을 쓴다. 클라우드는 Linux Julia 1.13.4, PC는 Windows Julia 1.13.3을 사용했다.

```sh
julia --startup-file=no run.jl wallcht
julia --startup-file=no --pkgimages=no docs/handoff/3d/test_wall.jl
julia --startup-file=no --pkgimages=no docs/handoff/3d/regression.jl
```

- [벽 열전달](docs/handoff/3d/tests.log) 269건, [전단 회귀](docs/handoff/3d/shear_regression.log) 92건 통과. PC에서 기존 형상 4개와 벽 열전달 5개 예제의 격자 기준을 확인했다. 스냅숏 3,072개 파일 중 기준 1b7cd85와 다른 242개를 클라우드 원본 해시와 대조했다.
- L형 기본 예제의 입열 0.448 W, 출구 301.067 K다. 출구 Nu 관측 차수 1.799, 완전 발달 Nu 1.940, 벽 열저항 1.395다. 계면 열수지 대비 직접 미분 적분량은 유체 +0.539%, 고체 −0.795%다.
- [솔버](solvers/fields/wallcht3d.jl)는 완전 발달 층류 직관의 단면 온도를 축 방향으로 전진시킨다. 고체와 유체의 축 전도, 구조 피드백, 국소 최대 열유속·전단·고정단 응력은 미검증 범위다.
- 다음 작업은 [L형 입력](examples/wallcht3d/corner.toml)에서 직접 미분 계면 열량의 오차를 격자별로 확인하고 줄이는 것이다. 기존 열수지와 독립적인 재계산을 유지한다. 결과에 따라 격자·형상·국소 최대값 한계를 명시한다.

기존 클라우드의 작업 위치는 /workspace/nuri-wallcht3d-1b7cd85/source다. 클라우드 저장 공간이 작으므로 새 사본은 최소화한다. 접근할 수 없으면 이 브랜치에서 재현한다. 이전 세션의 마지막 메시지가 더 오래된 solver 압축 파일을 가리켰으므로 현재 브랜치와 시험 파일을 우선한다. 단계별로 이 문서에 변경·명령·결과·미달·다음 작업을 추가하고 원격 해시를 확인한다. main 병합은 사용자가 결정한다.
