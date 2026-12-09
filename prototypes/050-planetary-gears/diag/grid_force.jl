# ode45 걸음 시각을 Nuri DOPRI5에 강제한다 (모든 걸음을 받아들임).
include(joinpath(ARGS[1], "nuri_proto.jl"))
include(joinpath(ARGS[1], "cmp.jl"))
import NuriODE
const GRID = Ref(Float64[])
const FORCE = Ref(false)
const ORIGINAL_STEP = NuriODE.advance_dopri5_step!
@eval NuriODE function advance_dopri5_step!(integrator::DormandPrinceIntegrator, stop_s)
    if !Main.FORCE[]
        return Main.ORIGINAL_STEP(integrator, stop_s)
    end
    t = integrator.time_s
    grid = Main.GRID[]
    k = searchsortedfirst(grid, t * (1 + 1e-14) + 1e-300)
    next_time_s = k <= length(grid) ? grid[k] : stop_s
    step_s = next_time_s - t
    error_estimate = dopri5_trial!(integrator, step_s, next_time_s)
    set_dopri5_dense!(integrator.dense, integrator.state, integrator.stage_state, step_s,
        integrator.k1, integrator.k3, integrator.k4, integrator.k5, integrator.k6, integrator.k7)
    copyto!(integrator.state, integrator.stage_state)
    copyto!(integrator.k1, integrator.k7)
    integrator.previous_time_s = t
    integrator.time_s = next_time_s
    integrator.last_step_s = step_s
    integrator.steps += 1
    return nothing
end
const DATA = joinpath(ARGS[1], "..", "..", "benchmarks", "data")
function scd_of(ref, cols)
    worst = 0.0
    for j in 2:size(ref, 2)
        scale = maximum(abs, ref[:, j]); scale = scale == 0 ? 1.0 : scale
        worst = max(worst, maximum(abs, ref[:, j] .- cols[:, j]) / scale)
    end
    return -log10(worst)
end
name = ARGS[2]
ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
for (label, file) in (("ode45 grid", ARGS[3]), ("nuri grid", ARGS[4]))
    g = [parse(Float64, strip(split(l, ",")[1])) for l in eachline(file) if !isempty(strip(l))]
    GRID[] = sort(unique(filter(>(0.0), g)))
    FORCE[] = true
    cols, _ = nuri_columns(name, method)
    FORCE[] = false
    println(name, " ", label, " steps ", length(GRID[]), " scd ", round(scd_of(ref, cols); digits=2))
end
