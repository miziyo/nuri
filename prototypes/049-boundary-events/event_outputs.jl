# 049 조사: SY3 NDF의 2 s 뒤 사건 순간 회로망 출력 전체를 출력한다.
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
system = build_synchronizer_system("SY3")
net = system.blocks[findfirst(==("net"), system.names)]
for (i, c) in enumerate(net.components)
    println(i, " ", typeof(c), " outputs ", collect(net.views[i].outputs), " states ", collect(net.views[i].states))
end
method = NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
result = simulate(system, method; t_end=2.6, n_steps=260)
for event in result.events
    if event.time_s > 2.0
        @printf("t=%.9f idx=%d  %s\n", event.time_s, event.index, join((@sprintf("%.3e", v) for v in event.outputs["net"]), " "))
    end
end
