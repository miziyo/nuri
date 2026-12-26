# 109 후속 보고서 · 닫힌 B-스플라인의 매듭 처리

## 구현한 것

[작업 109](../tasks/109-step-import.md)의 STEP 판독기에서 닫힌 모서리를 한 바퀴 따라갈 때 길이 0인 변이 생기는 문제를 고쳤다.

- `packages/NuriGeometry/src/step/curves.jl`에서 한 주기의 끝과 다음 주기의 처음을 한 번만 넣는다. 시작 매듭이나 그 매듭의 첫 제어점에서 출발한 닫힌 모서리는 원래의 양 끝 매듭을 쓴다. 중간에서 출발한 모서리는 그 자리에서 시작해 한 바퀴 돈다.
- `packages/NuriGeometry/test/step_test.jl`에 30개 검사를 추가했다. 시작점과 끝점의 일치, 이웃한 점의 구별, 매듭 순서와 중간 출발을 함께 확인한다. 기존 기준값과 허용 오차를 유지했다.

## 테스트 결과

Windows Julia 1.13.3과 Linux Julia 1.13.4에서 CAD 엔진은 cadquery-ocp-novtk 7.9.3.1.1을 썼다.
Windows 시험 원본 `849a99a1`과 백업 기준 `4d30b405`에서 NuriCore, NuriGeometry, NuriCAD 파일 100개와 아래의 STEP·CAD 부품 벤치마크 두 파일은 Git 객체가 같았다. 수정한 두 파일도 검증본과 대조했다.

| 대상 | Windows | Linux |
|---|---:|---:|
| 추가 검사 30개 | 20 → 30 | 20 → 30 |
| NuriGeometry 전체 (추가 검사 포함) | 791/791 | 791/791 |
| STEP C1~C5 | 43/43 | 43/43 |
| CAD 부품 13개 | 26/26 | 26/26 |
| 다른 도구 튜토리얼 | 339/340 | 340/340 |

Windows의 NuriCAD 단위 627개, 기본 CAD 13개, 조립품 6개도 통과했다.
`post_cap`에서 열린 변이 3개에서 0개로 줄었다. 계산 질량은 43.093 g, 도면은 43.09 g이다.
판의 허용 오차를 4배씩 줄인 세 단계의 체적 상대오차는 5.567×10⁻⁵, 1.392×10⁻⁵, 3.481×10⁻⁶이다. 허용 오차에 대한 관측 차수는 1.00, 1.00이다.

[시험 환경](../handoff/environment-and-testing.md)을 준비하고 저장소 루트에서 아래 파일을 각각 실행한다.

~~~sh
julia --startup-file=no packages/NuriGeometry/test/runtests.jl
julia --startup-file=no packages/NuriCAD/test/runtests.jl
julia --startup-file=no benchmarks/bench_step_import.jl
julia --startup-file=no benchmarks/bench_cad_tutorials.jl
julia --startup-file=no benchmarks/bench_cad_tool_tutorials.jl
julia --startup-file=no benchmarks/bench_cad_assembly.jl
~~~

## 명세와 다른 점

없음. 위 표의 범위는 STEP과 CAD다. 저장소 전체 시험은 별도로 집계한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Windows에서 손잡이가 열린 껍질로 판정됨 | 주기를 더한 첫 매듭과 직전의 마지막 매듭에 반올림 차이가 생김 | 두 값을 따로 넣지 않고 원래 끝 매듭을 보존 | 해결 |
| 첫 수정에서 1건이 남음 | 제어점과 곡선의 첫 계산값에 반올림 차이가 있음 | 역산한 매개변수가 처음 매듭인 경우도 검사 | 해결 |
| Windows의 `ex34_raised_text` 부피 | 글꼴에 따른 기존 오차. 원본에서도 같은 1건이 실패 | 같은 PC에서 다른 CAD와 대조했다. 두 도구의 차이는 약 0.000020 mm³다. 기존 기준은 유지했다 | 결정 대기 |

## 질문

없음.
