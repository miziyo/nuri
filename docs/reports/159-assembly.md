# 159 보고서: 조립품 만들기 (1단계: 파일, 맞춤, STEP)

사용자가 조립품을 "맞춰 놓고 해석하기"에 먼저 쓰기로 정했고, 계획을 승인했다 (2026-12-24, <https://claude.ai/artifact/Pr6f7BkA2B2v5WK7QkjmPu>). 이 작업은 그 첫 단계다. 모든 일은 클라우드에서 했다.

## 구현한 것

- 조립품 파일 (TOML): `[assembly]`, `[[part]]`, `[[mate]]`, `[parameters]`. 부품은 CAD 모델이나 STEP이다.
- 맞춤 네 가지: 맞대기, 나란히, 축 맞추기, 각도.
- 맞춤 풀이 (`packages/NuriCAD/src/mate_solver.jl`, 순수 Julia): Levenberg–Marquardt로 푼다. 맞춤이 정하지 않는 방향으로는 움직이지 않는다. 부품마다 남은 움직임의 수를 센다. 맞춤끼리 어긋나면 어느 맞춤과 어긋나는지 알린다.
- STEP: 부품마다 입체가 하나다. 입체의 이름은 부품의 `id`, 면의 이름은 `부품/면 이름`이다.
- 겹침 확인: 서로 파고든 부품의 쌍과 겹친 부피 (OpenCASCADE).
- 조작 7개: `assembly_describe`, `assembly_create`, `assembly_read`, `part_set`, `mate_set`, `assembly_remove`, `assembly_build`. 되돌리기는 케이스와 같다.
- `BoundaryFace`에 축 위의 점 (`axis_point`)을 더했다.
- 예제 `examples/cad/bolted_plates.toml`: 판 두 장, 볼트 두 개, 너트 두 개.

## 정확도

`benchmarks/bench_cad_assembly.jl`. 기준은 손 계산이다.

| 항목 | 결과 | 한계 |
|---|---:|---:|
| 부품 6개의 자리 (가장 큰 오차) | 1.5e-14 mm | 1e-6 mm |
| 부품을 아무 자리와 방향에 두고 시작한 50번 (가장 큰 오차) | 3.7e-12 mm | 1e-6 mm |
| 볼트와 너트의 겹친 부피 12.503539 mm³ (상대 오차) | 3.1e-14 | 1e-6 |

만든 STEP의 자리는 Nuri의 STEP 읽기로 다시 읽어 넓이와 중심을 확인한다.

## 문제와 원인

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 같은 쪽을 보는 두 면을 맞대면 풀이가 움직이지 않는다 | 정확히 거꾸로 선 자리에서는 미분이 0이다 | 부품을 90도, 120도, 180도 돌려 놓고 다시 푼다 (23가지) | 해결 |
| `nuri.jl`이 켜지지 않는다 (이 작업과 무관, main의 505k 뒤) | 새 부품 `hydraulic_fluid_sh`에 꼭 적을 값의 처음 값이 없어서 NuriDiagram이 컴파일되지 않는다 | 처음 값을 적었다. 만들 수 없는 부품은 목록에서만 빠지고 화면은 켜진다. NuriDiagram 시험이 빠진 부품을 찾는다 | 해결 |
| 배터리 냉각판의 `sheet_temperatures`를 케이스에 적으면 거절한다 | 등록할 때 기호로 바꾸는 키에서 빠졌다 | 더했다 | 해결 |

## 테스트 결과

클라우드 (Linux), OpenCASCADE 7.9.3.

- NuriCAD (새 시험 `assembly_tests.jl`), NuriOperations (새 시험 `assembly_tests.jl`), NuriScreen, NuriGeometry, NuriDiagram의 시험, `test/cleanup.jl`, `bench_cad.jl`, `bench_cad_assembly.jl`, `bench_cad_tutorials.jl` 통과.
- 브라우저 시험 `model_check.js`, `history_check.js`, `model_analysis_check.js`, `diagram_check.js` 통과 (Chromium). 화면의 코드는 바꾸지 않았다.

## 남은 일

- 2단계: 화면에서 부품을 더하고 면을 눌러 맞추기.
- 3단계: 맞닿은 면을 찾아 접촉 해석 만들기. 이 STEP을 쓰는 `solid3d_contact` 케이스는 검사만 했고 풀지는 않았다.
- Windows에서는 해 보지 않았다.
