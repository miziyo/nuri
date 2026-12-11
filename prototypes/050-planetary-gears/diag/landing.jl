# 050b 진단 (임시): NuriODE DOPRI5로 줄인 ODE를 풀 때 기록 시각에 걸음을 맞추는 경우와 보간하는 경우를 비교한다.
include(joinpath(@__DIR__, "..", "reference.jl"))
include(joinpath(@__DIR__, "..", "cmp.jl"))
import NuriODE
const DATA = joinpath(@__DIR__, "..", "..", "..", "benchmarks", "data")
const CALLS = Ref(0)
name = ARGS[1]
ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
model = build_model(name)
for rtol in (1e-8, 1e-9, 1e-10, 1e-11, 1e-12)
    @printf("%s rtol %.0e", name, rtol)
    for land in (false, true)
        r = Reduced(model); N = length(r.names)
        columns = [r.index[e.node] for e in model.ext]
        x = zeros(N + (model.thermal === nothing ? 0 : 1))
        model.thermal === nothing || (x[N + 1] = model.thermal.T0)
        CALLS[] = 0
        problem = ODEProblem((dx, x, t) -> (CALLS[] += 1; rhs!(dx, x, t, r)), x, (0.0, 4.0))
        method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        integ = NuriODE.DormandPrinceIntegrator(problem, method, 0.02)
        out = copy(ref); state = similar(integ.state)
        for k in 2:size(ref, 1)
            while integ.time_s < ref[k, 1] - 1e-13
                NuriODE.advance_dopri5_step!(integ, land ? ref[k, 1] : 4.0)
            end
            NuriODE.interpolate_state!(state, integ, ref[k, 1])
            out[k, 2:1 + length(columns)] .= state[columns]
            model.thermal === nothing || (out[k, end] = state[N + 1])
        end
        @printf(" | land=%d scd %5.2f steps %5d calls %6d", land, -log10(rel(ref, out)), integ.steps, CALLS[])
    end
    println()
end
