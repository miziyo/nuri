# 048 SI2 (Synchronizer dynamicmodal locked, dog X0 15 mm = gap + h) 합성 부품 모델과 Simscape 차이 측정.
# 실행: julia --project=<저장소> measure_si2.jl
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
const F = SynchronizerFixtures

config = F.single_model(; dog_model=:dynamicmodal, load=F.SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked,
    dog_x=0.015, cone_x=0.0032, speeds=(10.0, 10.0))
table = F.read_synchronizer_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_init_SI2.csv"))[2:end, :]
for (solver, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF))
    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    system = F.build_model_system(config, :composite, :auto)
    result = simulate(system, method; t_end=F.SYNCHRONIZER_END_S, n_steps=F.SYNCHRONIZER_INITIAL_STATE_STEPS)
    outputs = F.synchronizer_outputs(result, "SI3")  # SI2와 같은 출력 모양
    @printf("SI2 %s simscape=%.3e events=%d\n", solver, F.synchronizer_relative_error(outputs, table), length(result.events))
end
