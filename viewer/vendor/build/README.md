# three-lite.min.js 다시 만들기

`three-lite.min.js`는 three.js 0.187.0에서 뷰어가 쓰는 부분만 묶은 파일이다 (압축 전 약 600 KB, gzip 약 150 KB).
3D 탭을 열 때만 불러온다. 다시 만드는 방법 (Node.js 필요, 저장소 밖 임시 폴더에서):

```
npm init -y
npm i esbuild three@0.187.0
npx esbuild three-entry.js --bundle --minify --format=esm --outfile=three-lite.min.js --legal-comments=eof
```

새 three.js 기능을 쓰려면 `three-entry.js`의 export 목록에 이름을 더하고 다시 만든다.
`uPlot.iife.min.js`, `uPlot.min.css`는 uplot 1.6.32 npm 패키지의 `dist/` 파일 그대로다.
