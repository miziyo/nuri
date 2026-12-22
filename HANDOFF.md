# Nuri 3D 인수인계 · 2026-12-22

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
