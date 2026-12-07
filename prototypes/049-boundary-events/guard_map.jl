# 049 조사: 시험 모델의 전역 감시 함수 번호와 부품 이름을 출력한다.
using NuriNetwork, NuriSystem
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
system = build_synchronizer_system(ARGS[1])
net = system.blocks[findfirst(==("net"), system.names)]
block = net isa NetworkBlock ? net : net
for (i, component) in enumerate(block.components)
    guards = block.views[i].guards
    if !isempty(guards)
        println(rpad(string(i), 4), rpad(string(typeof(component)), 50), " guards ", collect(guards))
    end
end
