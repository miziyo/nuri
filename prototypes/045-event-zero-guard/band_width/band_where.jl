using Printf
using NuriODE: DormandPrince
using NuriSystem: simulate
include(raw"C:\Users\USER\Desktop\julia\benchmarks\cone_fixtures.jl")
using .ConeFixtures
for name in ("K3", "K4")
    reference = cone_reference(name)
    m = DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16, auto_scale_absolute_tolerance=true)
    r = simulate(build_cone_system(name), m; t_end=cone_end_s(name), n_steps=CONE_STEPS)
    out = cone_outputs(r, name)
    println(name, " band ", get(ENV, "CONE_BAND", "1e-12"))
    for i in axes(out, 1)
        scale = maximum(abs, reference[i, :])
        d = abs.(out[i, :] .- reference[i, :]) ./ scale
        k = argmax(d)
        first_bad = findfirst(d .> 1e-12)
        @printf("  output %d: max rel %.2e at t=%.3f (scale %.3e); first rel>1e-12 at t=%s\n", i, d[k], r.t[k], scale, first_bad === nothing ? "-" : string(r.t[first_bad]))
    end
    println("  events: ", [(round(e.time_s; digits=9), e.index) for e in r.events])
end
