# 109 — STEP CAD 가져오기

`ROADMAP.md` 8단계의 일부다. 사용자 요청 (2026-12-22): "이제 handoff를 읽고 3d하고 1d 병렬로 구현해".

## 목표

CAD 프로그램이 내보낸 STEP 파일을 부호 거리 도형 (안 음수, 단위 m)으로 읽어 열전도·구조·유동·격자 케이스에 바로 쓴다.
사용자는 단위와 표면 정밀도를 몰라도 된다. 툴이 고른 값과 읽은 결과 (단위, 입체 수, 부피)를 기록한다.

## 구현할 것 (`packages/NuriGeometry`)

1. ISO 10303-21 글자 형식 읽기 (순수 Julia, 외부 라이브러리 없음).
2. B-rep 입체: `MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `FACETED_BREP`, 닫힌 `SHELL_BASED_SURFACE_MODEL`.
   곡면은 평면, 원기둥, 원뿔, 구, 토러스, 유리 B-스플라인, 회전면, 밀어낸 면이다.
3. 닫힌 삼각형 표면: 이웃한 면이 모서리 점을 같이 쓴다. 곡면과 삼각형의 거리는 허용 오차 이하다. 열린 모서리가 있으면 오류다.
4. 조립품: 자리 옮김 관계와 `MAPPED_ITEM`. 파일 단위 (mm, inch 등)를 m로 바꾼다.
5. 빠른 거리: 삼각형 상자 트리로 가장 가까운 점, 묶음 근사 감김수로 안·밖.
6. 케이스 파일: `[geometry]`의 `step`, `step_tolerance` (`"auto"` = 입체 상자 대각선의 1e-4배).

## 합격 기준

- 단위 시험 `packages/NuriGeometry/test/step_test.jl`: 글자 형식, 곡선·곡면, OpenCASCADE 기준값 8개, 닫힌 표면, 조립품, 단위, 오류.
- 벤치마크 `benchmarks/bench_step_import.jl` C1~C4 (`docs/benchmarks.md` "STEP CAD 가져오기").

## 범위 밖

곡면만 있는 모형, 거울 배치, 다른 파일을 가리키는 조립품, STEP 쓰기, IGES, CAD 면 번호로 경계 조건 주기, 잘린 칸 적분에서 CAD 모서리를 정확히 자르기.
