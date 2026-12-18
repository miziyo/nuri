# 작업 501i Fluids Pipe (TL) 시험 모델 T1, T3을 손으로 이은 Foundation 관 회로와 Simscape 기록으로 검증한다.
module TLPipesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("tl_pipes_fixtures.jl")
using .TLPipesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
# 손으로 이은 회로와는 같은 식이라 같은 풀이기에서 1e-12 안에서 같아야 한다.
const TL_PIPES_MANUAL_LIMIT = 1e-12
# Simscape 기록과 비교하는 한계 (BDF, rtol 1e-10). 측정 최대 (T3 1.1e-8)의 4배를 올림했다.
const TL_PIPES_SIMSCAPE_LIMIT = 5e-8

@testset "501i. Fluids 관 (TL) T1, T3" begin
    for name in TL_PIPES_MODELS
        simscape = tl_pipes_simscape(name)
        for (label, method_type) in METHODS
            method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
            outputs = simulate(build_tl_pipes_system(name), method; t_end=TL_PIPES_END_S, n_steps=TL_PIPES_STEPS).outputs["net"]
            manual = simulate(build_tl_pipes_system(name; manual=true), method; t_end=TL_PIPES_END_S,
                n_steps=TL_PIPES_STEPS).outputs["net"]
            manual_error = tl_pipes_relative_error(outputs, manual)
            @printf("TL_PIPES %s %s rtol=1e-8 manual=%.3e\n", name, label, manual_error)
            @test manual_error <= TL_PIPES_MANUAL_LIMIT
        end
        if isnothing(simscape)
            println("TL_PIPES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
            continue
        end
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        outputs = simulate(build_tl_pipes_system(name), method; t_end=TL_PIPES_END_S, n_steps=TL_PIPES_STEPS).outputs["net"]
        simscape_error = tl_pipes_relative_error(outputs, simscape.outputs)
        @printf("TL_PIPES %s BDF rtol=1e-10 simscape=%.3e\n", name, simscape_error)
        @test simscape_error <= TL_PIPES_SIMSCAPE_LIMIT
    end
end

end
