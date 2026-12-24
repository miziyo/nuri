#!/usr/bin/env bash
# 갈라진 관에서 들어오는 속도가 시간에 따라 변하는 흐름을 OpenFOAM icoFoam으로 푼다. tee.sh의 정상 흐름 (15 s)에서 이어 푼다.
# 들어오는 평균 속도: 0.01 m/s × g(t). g는 시각 0, 0.5, 1.5, 2, 3 s에 1, 2, 2, 0.5, 0.5이고 사이는 직선이다.
# 쓰임: tee.sh를 먼저 돌린 뒤 tee_ramp.sh <같은 작업 폴더> [시간 간격 s, 기본 0.005]
# 결과: 시각마다, 포트마다 유량과 넓이 평균 압력을 표준 출력에 쓴다.
set -euo pipefail
TOOLS=$(cd "$(dirname "$0")" && pwd)
CASE=$1
DT=${2:-0.005}
cd "$CASE"
# 시간 간격이 15의 약수가 아니면 마지막 시각의 이름이 14.99997처럼 된다. 이름을 15로 맞춘다.
STEADY=$(ls -d [0-9]* | sort -g | tail -1)
[ "$STEADY" = 15 ] || mv "$STEADY" 15
rm -rf 15/uniform
sed -i 's#0.02\*(1 -#(1 + 2*min(time() - 15, 0.5) - 3*min(max(time() - 16.5, 0), 0.5))*0.02*(1 -#' 15/U
sed -i "s/^endTime .*/endTime 18;/; s/^deltaT .*/deltaT $DT;/; s/^writeInterval .*/writeInterval 0.25;/" system/controlDict
sed -i 's/default Euler/default backward/' system/fvSchemes
icoFoam > log.ramp
for time in $(ls -d 15.* 16* 17* 18* | sort -n); do
    julia "$TOOLS/patch_values.jl" . 1e-6 "$time" | awk -v t="$time" '$1 ~ /^(inlet|run|branch)$/ { print t - 15, $1, "flow_m3_s", $7, "pressure_m2_s2", $5 }'
done
