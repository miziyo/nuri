# usage: var.sh name  (deck already in /tmp/crash/v2/name)
export OPENCOURANT_PATH=/opt/oc/OpenCourant RAD_CFG_PATH=/opt/oc/OpenCourant/hm_cfg_files RAD_H3D_PATH=/opt/oc/OpenCourant/extlib/h3d/lib/linux64 OMP_NUM_THREADS=${3:-1} OMP_STACKSIZE=400m KMP_STACKSIZE=400m LD_LIBRARY_PATH=/opt/oc/OpenCourant/extlib/hm_reader/linux64
cd /tmp/crash/v2/$1 && /opt/oc/OpenCourant/exec/starter_linux64_gf -i part_0000.rad -np 1 -nt ${3:-1} > s.log 2>&1; timeout ${2:-85} /opt/oc/OpenCourant/exec/engine_linux64_gf -i part_0001.rad > e.log 2>&1
echo "== $1: $(grep 'ERR=' e.log | tail -n 1) | $(grep 'SOLID\|INTER' part_0001.out | tail -n 1 | cut -c1-60)"; grep -A3 "ERROR ID" part_0000.out | head -4
