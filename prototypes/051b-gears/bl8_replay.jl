# 051b 시험: BL8 튐 충돌의 κ를 Simscape 기록 (data/bl8_impacts_sim.csv)에서 재생해 기준해를 확인한다. 실행: julia --project=<저장소> bl8_replay.jl <이 폴더의 절대 경로>
# bl8_impacts_sim.csv: Simscape BL8 (e 0.55, ode15s 1e-10) 충격량 기록. 열: t, x, P, v⁻, v⁺, κ, ω_B, ω_F, 직전 f.
include(joinpath(ARGS[1], "reference.jl"))
rows = [parse.(Float64, split(l, ",")) for l in readlines(joinpath(ARGS[1], "bl8_impacts_sim.csv"))]
KAPPA_REPLAY[] = [r[6] for r in rows if abs(r[4]) > 1e-6]
KAPPA_INDEX[] = 0
out, ev, im = reference_solution("BL8"; rtol=1e-12, atol=1e-14)
write_reference(joinpath(ARGS[1], "data"), "BL8", out; suffix="r")
println("replayed ", KAPPA_INDEX[], " of ", length(KAPPA_REPLAY[]), " impacts ", im)
KAPPA_REPLAY[] = nothing
out, ev, im = reference_solution("BL8"; rtol=1e-12, atol=1e-14)
write_reference(joinpath(ARGS[1], "data"), "BL8", out)
