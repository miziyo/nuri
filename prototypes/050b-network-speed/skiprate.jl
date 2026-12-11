using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
import NuriNetwork
include(joinpath(pwd(), "benchmarks", "planetary_fixtures.jl"))
using .PlanetaryFixtures
for name in ("ST1", "RV1", "RV2", "DP1", "PG2"), (M, rtol) in ((BDF, 1e-10), (BDF, 1e-6), (DormandPrince, 1e-10))
    fill!(NuriNetwork.SKIP_STATS, 0)
    simulate(build_planetary_system(name), M(; relative_tolerance=rtol, absolute_tolerance=1e-3rtol); t_end=PLANETARY_END_S, n_steps=PLANETARY_STEPS)
    s = NuriNetwork.SKIP_STATS
    println(name, " ", M, " ", rtol, " skipped ", s[1], " checked ", s[2], " margin-fail ", s[3], " rate ", round(s[1] / max(1, s[1] + s[2]); digits=4))
end
