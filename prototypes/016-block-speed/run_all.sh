#!/bin/sh
# 시제품 016: 모든 모델을 세 방식으로 잰다. 모델·방식마다 새 프로세스.
# 사용: sh prototypes/016-block-speed/run_all.sh 결과.csv
out=$1
folder=prototypes/016-block-speed/results
mkdir -p $folder
echo "variant,model,blocks,kinds,first_run_s,run_s,rhs_ns,rhs_bytes" > $out
for model in two_masses grid100 grid10000 building10 building100 bounce contact; do
    for variant in main grouped tuple; do
        NURI_VARIANT=$variant julia --project=. prototypes/016-block-speed/measure.jl $model $folder 2>&1 | tail -1 >> $out
    done
done
