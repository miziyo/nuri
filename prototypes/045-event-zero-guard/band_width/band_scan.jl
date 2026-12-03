using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
include(raw"C:\Users\USER\Desktop\julia\benchmarks\cone_fixtures.jl")
using .ConeFixtures
for name in ("K3", "K4")
    reference = cone_reference(name)
    for rtol in (1e-11, 1e-13)
        m = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3rtol, auto_scale_absolute_tolerance=true)
        r = simulate(build_cone_system(name), m; t_end=cone_end_s(name), n_steps=CONE_STEPS)
        @printf("band %s %s rtol %.0e scd %.4f events %d\n", get(ENV, "CONE_BAND", "1e-12"), name, rtol, -log10(cone_relative_error(cone_outputs(r, name), reference)), length(r.events))
    end
end
