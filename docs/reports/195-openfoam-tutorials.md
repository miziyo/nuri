# 195 보고서: OpenFOAM 튜토리얼 비교와 상자 유동의 자연 대류

명세 파일은 없다. 사용자의 요청 (2026-12-24): "일단 열유체 뭐 기본적인 openfoam에서 할 수 있는 튜토리얼은 다 된다 보셈."
"모두 풀 수 있어야 한다"는 뜻으로 읽었다. 튜토리얼마다의 상태는 `docs/openfoam-tutorials.md`에 있다.

## 구현한 것

- `packages/NuriFlow3D/src/box_heat.jl`: 상자 유동의 온도와 부력 (Boussinesq). 벽의 온도, 열유속, 면의 일부에만 주는 조건. 몸은 단열이다.
- `packages/NuriFlow3D/src/box_heat_case.jl`: 케이스 파일의 `[temperature]`, `[[heat]]`, 경계의 `temperature`와 `heat_flux`, 자동 값, 보고값.
- `simulation.jl`: 온도를 속도와 같은 두 단계 (Heun)로 전진한다. 정상 판정에 온도의 변화도 본다.
- `packages/NuriOperations/src/schema_flow3d.jl`: 에이전트가 읽는 키 표에 위의 키를 더함.
- `benchmarks/openfoam/tutorials.sh`, `export_cells.jl`: OpenFOAM 튜토리얼을 풀고 칸 값을 CSV로 쓴다.
- `benchmarks/bench_natural_convection.jl`, `benchmarks/long_openfoam_tutorials.jl`, `examples/openfoam_tutorials/`.

## 테스트 결과

- `julia --project=. packages/NuriFlow3D/test/runtests.jl`: 모두 통과 (새 시험 153개 포함). NuriOperations와 NuriCoupling3D 시험도 통과. 저장소 전체 시험은 돌리지 않았다.
- 자연 대류, de Vahl Davis (1983) Ra 10⁴, 칸 8, 16, 32개: Nu 2.811, 2.372, 2.272 (기준 2.243). 관측 차수 2.13, 2.14. 칸 32개에서 Nu +1.3 %, 속도 +0.2 %, +0.02 %.
- 한 번 잰 값 (벤치마크에는 없음): Ra 10⁵, 칸 32개에서 Nu 4.743 (기준 4.519, +5.0 %). 온도 층이 얇아져 칸이 더 필요하다.
- OpenFOAM 튜토리얼 5개: `docs/openfoam-tutorials.md`의 표.

벤치마크의 한계 (공동 3 %, 물 자리 8 %와 20 %, 열전달 5 %와 2 %)는 **첫 결과를 본 뒤에 정했다.** 회귀를 막는 값이지, 미리 정한 합격 기준이 아니다.
댐 붕괴의 기준 CSV는 스크립트로 다시 만들었다. 쓰는 시각의 간격이 달라 시간 단계가 조금 바뀌었고, 차이는 13.97 %에서 13.49 %로 바뀌었다 (0.4초).

## 명세와 다른 점

없음 (명세 파일 없음).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Bénard 대류의 속도 장이 OpenFOAM과 전혀 다름 | 정상 해가 여러 개다. 소용돌이가 12개 또는 13개가 된다 | 비교에서는 12개로 시작한다. 자동 설정의 답 (13개)도 맞는 해다 | 받아들임 |
| OpenFOAM의 Bénard 속도 장이 1000초 뒤에도 변함 (1500초까지 7.6 %, 2000초까지 13 %) | 소용돌이의 폭이 아주 천천히 고르게 된다 | 장 대신 열전달과 가장 큰 속도를 비교한다. 열전달은 1000초와 2000초에서 0.1 % 안으로 같다 | 해결 |
| 정상 한계 1e-6에 닿지 않음 | 압력 풀이의 오차가 1e-6이다 | 기본값 1e-5를 쓴다 | 받아들임 |
| 작은 2D 문제에서 OpenFOAM보다 느림. Bénard, 비슷한 칸 (288 × 32와 270 × 30): 약 198초 대 약 44초 (다른 계산과 함께 돌린 값. 끝 시각은 300초와 1000초로 다름) | 확산을 명시적으로 풀어 시간 단계가 작다. 칸마다의 계산도 느리다 | 고치지 않음 | 결정 대기 |
| OpenFOAM이 "sha1" 오류로 멈춤 | function object | `#remove (functions)` | 우회 |

## 질문

없음.
