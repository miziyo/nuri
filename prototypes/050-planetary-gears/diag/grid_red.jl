include(joinpath(ARGS[1], "reference.jl"))
include(joinpath(ARGS[1], "cmp.jl"))
using Printf
# ode45 걸음 시각을 Nuri DOPRI5에 강제한다 (모든 걸음을 받아들임).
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
g = [parse(Float64, strip(split(l, ",")[1])) for l in eachline(ARGS[2]) if !isempty(strip(l))]
GRID[] = sort(unique(filter(>(0.0), g)))
const DATA = joinpath(ARGS[1], "..", "..", "benchmarks", "data")
for name in ("RV1",)
    ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
    model = build_model(name)
    r = Reduced(model)
    N = length(r.names)
    columns = [r.index[e.node] for e in model.ext]
    for rtol in (1e-10,), force in (true,)
        x = zeros(N + (model.thermal === nothing ? 0 : 1))
        if model.thermal !== nothing
            x[N + 1] = model.thermal.T0
        end
        method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        problem = ODEProblem((dx, x, t) -> rhs!(dx, x, t, r), x, (0.0, 4.0))
        integrator = NuriODE.DormandPrinceIntegrator(problem, method, 0.02)
        FORCE[] = force
        out = copy(ref)
        for k in 2:201
            while integrator.time_s < ref[k, 1]; NuriODE.advance_dopri5_step!(integrator, 4.0); end; state = similar(integrator.state); NuriODE.interpolate_state!(state, integrator, ref[k, 1])
            out[k, 2:1 + length(columns)] .= state[columns]
            if model.thermal !== nothing
                out[k, end] = state[N + 1]
            end
        end
        @printf("%s reduced ODE (%d states) force %s rtol %.0e scd %.2f steps %d failed %d\n", name, length(x), force, rtol, -log10(rel(ref, out)), integrator.steps, integrator.failed_steps)
    end
end
