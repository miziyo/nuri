# Nuri 결과 뷰어

결과를 사람이 눈으로 검수하는 보기 전용 웹 페이지다. 빌드 단계가 없다.

- **그래프:** `benchmarks/data`의 CSV를 사례별로 고른다. 기준해 (실선)와 Simscape (점선)를 겹쳐 그린다.
  두 출처가 있으면 상대 차이 (Simscape − 기준해) / max|기준해|를 아래에 그리고 최대값을 적는다.
- **3D:** ◆ 표시가 붙은 사례는 1D 결과로 단순한 기구 모형을 움직인다. 기준해는 파란색, Simscape는 반투명 주황색이다.
  지금 장면: Slider-Crank (SC1, SC2), Cam and Follower (C1, C2), ARGESIM C21 튀는 공.
- 주소 뒤의 `#case=...&col=...&tab=3d`로 특정 사례를 바로 연다. 주소를 그대로 공유할 수 있다.

## PC에서 열기

브라우저는 `file://`로 연 페이지에서 CSV를 읽지 못한다. 저장소 루트에서 작은 서버를 띄운다 (Julia 표준 라이브러리만 쓴다).

```
julia viewer/serve.jl
```

브라우저로 <http://127.0.0.1:8000/viewer/>를 연다. 끄려면 Ctrl+C.

## 휴대폰에서 열기

main에 병합되면 GitHub Actions (`.github/workflows/viewer-pages.yml`)가 GitHub Pages에 올린다.
주소: `https://<사용자>.github.io/<저장소>/viewer/`. 저장소 Settings > Pages > Source를 "GitHub Actions"로 한 번 정해야 한다.

## 새 CSV를 넣은 뒤

사례 목록 `manifest.json`을 다시 만든다.

```
julia viewer/build_manifest.jl
```

파일 이름 규칙: `X_reference_ID.csv`, `reference_X_ID.csv` (기준해), `simscape_X_ID.csv` (Simscape)는 사례 `X_ID`로 묶인다.

## 3D 장면 더하기

1. `scenes.js`에 장면 함수를 쓴다. 함수는 `{duration, center, distance, note, update(time)}`를 돌려준다.
2. `BUILDERS`에 이름을 더한다.
3. `build_manifest.jl`의 `SCENES`에 사례 이름과 장면 이름을 더하고 목록을 다시 만든다.

## 파일

| 파일 | 내용 |
|---|---|
| `index.html`, `style.css`, `app.js` | 사례 고르기, 그래프, 탭 |
| `scenes.js` | 3D 장면 (three.js는 3D 탭을 열 때만 불러온다) |
| `manifest.json` | 사례 목록 (`build_manifest.jl`이 만든다) |
| `serve.jl` | PC용 정적 파일 서버 (127.0.0.1만) |
| `vendor/` | uPlot 1.6.32, three.js 0.187.0 일부 (MIT). 다시 만드는 법은 `vendor/build/README.md` |
