# 050b 진단 (임시): 토크·입력 상태 + 걸음 끝 투영 ODE를 Nuri DOPRI5 걸음 조절로 풀고,
# 지금 정식화 (줄인 ODE)와 scd, 걸음 수, 우변 호출 수를 비교한다.
include(joinpath(@__DIR__, "ts_funcs.jl"))
import NuriODE
const CALLS = Ref(0)
function run_reduced(name, rtol, ref)
    model = build_model(name); r = Reduced(model); N = length(r.names)
    columns = [r.index[e.node] for e in model.ext]
    x = zeros(N)
    CALLS[] = 0
    problem = ODEProblem((dx, x, t) -> (CALLS[] += 1; rhs!(dx, x, t, r)), x, (0.0, 4.0))
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
    integ = NuriODE.DormandPrinceIntegrator(problem, method, 0.02)
    out = copy(ref); state = similar(integ.state)
    for k in 2:size(ref, 1)
        while integ.time_s < ref[k, 1]; NuriODE.advance_dopri5_step!(integ, 4.0); end
        NuriODE.interpolate_state!(state, integ, ref[k, 1]); out[k, 2:1 + length(columns)] .= state[columns]
    end
    return -log10(rel(ref, out)), integ.steps, integ.failed_steps, CALLS[]
end
function run_augmented(name, rtol, ref; project=true)
    model = build_model(name); r = Reduced(model); N = length(r.names); E = length(model.parts)
    Mω, Mτ = accel_maps(r)
    columns = [r.index[e.node] for e in model.ext]
    z0, _ = solve_z!(r, zeros(N), 300.0, 0.0); s0, _ = forcing(r, 0.0)
    X = vcat(zeros(N), z0[N+1:end], s0)
    CALLS[] = 0
    f!(dX, X, t) = (CALLS[] += 1; augmented_rhs!(dX, X, t, r, Mω, Mτ))
    problem = ODEProblem(f!, X, (0.0, 4.0))
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
    integ = NuriODE.DormandPrinceIntegrator(problem, method, 0.02)
    out = copy(ref); state = similar(integ.state); newton = 0
    for k in 2:size(ref, 1)
        while integ.time_s < ref[k, 1]
            NuriODE.advance_dopri5_step!(integ, 4.0)
            if project
                zp, _ = solve_z!(r, integ.state[1:N], 300.0, integ.time_s); newton += 1
                integ.state[N+1:N+2*E] .= zp[N+1:end]
                f!(integ.k1, integ.state, integ.time_s)
            end
        end
        NuriODE.interpolate_state!(state, integ, ref[k, 1]); out[k, 2:1 + length(columns)] .= state[columns]
    end
    return -log10(rel(ref, out)), integ.steps, integ.failed_steps, CALLS[]
end
name = ARGS[1]
ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
for rtol in (1e-6, 1e-8, 1e-9, 1e-10, 1e-11, 1e-12)
    a = run_reduced(name, rtol, ref)
    b = run_augmented(name, rtol, ref)
    @printf("%s rtol %.0e  reduced scd %5.2f steps %5d fail %4d calls %6d | aug+proj scd %5.2f steps %5d fail %4d calls %6d\n", name, rtol, a..., b...)
end
