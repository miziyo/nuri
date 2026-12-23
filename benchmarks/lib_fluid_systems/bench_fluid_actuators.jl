# 작업 502b, 502c 작동기 (TL, G, MA, G-IL, TL-G) 시험 모델 T1–M2, X1, X2를 Foundation 부품 직접 연결 (BDF rtol 1e-10)과 (있으면) Simscape 기록으로 검증한다.
module FluidActuatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("fluid_actuators_fixtures.jl")
using .FluidActuatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Foundation 직접 연결 기준해와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. BDF rtol 1e-10은 기준해와 같은 풀이라 차이가 0이다 (펼침 확인).
# M2 (습공기 복동)는 DOPRI5가 느슨한 rtol에서 크게 벗어난다 (응축 시간 상수 1e-3 s의 강성).
const FLUID_ACTUATORS_REFERENCE_LIMITS = (
    T1=((4e-5, 5e-7, 5e-8), (8e-4, 3e-5, 1e-12), (4e-3, 5e-5, 7e-7)),
    T2=((1e-5, 7e-8, 9e-9), (3e-5, 5e-7, 1e-12), (3e-5, 5e-7, 3e-9)),
    G1=((2e-5, 4e-7, 8e-8), (3e-5, 3e-6, 1e-12), (2e-4, 4e-6, 6e-8)),
    G2=((3e-2, 2e-5, 3e-7), (2e-4, 3e-6, 1e-12), (4e-4, 3e-6, 6e-8)),
    M1=((7e-6, 7e-7, 3e-8), (2e-5, 4e-7, 1e-12), (5e-5, 9e-7, 8e-9)),
    M2=((4e-1, 2e-3, 4e-5), (2e-3, 6e-4, 1e-12), (4e-3, 2e-3, 2e-6)),
    X1=((3e-5, 3e-8, 3e-9), (8e-6, 9e-8, 1e-12), (8e-6, 2e-7, 2e-10)),
    X2=((5e-5, 2e-7, 3e-8), (6e-4, 8e-6, 1e-12), (6e-4, 6e-6, 9e-9)))
# Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과 비교하는 한계 (rtol 1e-10). 측정 최대의 4배를 올림했다.
# 측정: T1 2.6e-7, T2 3.1e-9, G1 4.9e-8, G2 4.8e-8, M1 1.1e-8, M2 4.7e-6. M2는 t = 0.49 s의 T_B 한 점이다
# (방 B 유량이 뒤집혀 포트 온도가 1 ms에 37 K 바뀐다). Nuri BDF rtol을 1e-12로 줄이면 Simscape 값에 수렴한다.
# X1, X2는 Simscape 기록 대기 (자리표시 1e-6).
const FLUID_ACTUATORS_SIMSCAPE_LIMITS = (T1=2e-6, T2=2e-8, G1=2e-7, G2=2e-7, M1=5e-8, M2=2e-5, X1=1e-6, X2=1e-6)

function run_outputs(name, method; foundation=false)
    result = simulate(build_fluid_actuators_system(name; foundation), method; t_end=FLUID_ACTUATORS_END_S,
        n_steps=FLUID_ACTUATORS_STEPS)
    return fluid_actuators_outputs(name, result.outputs["net"])
end

@testset "502b, 502c. 작동기 (TL, G, MA, G-IL, TL-G) T1–X2" begin
    for name in FLUID_ACTUATORS_MODELS
        reference = run_outputs(name, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); foundation=true)
        simscape = fluid_actuators_simscape(name)
        if isnothing(simscape)
            println("FLUID_ACTUATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(FLUID_ACTUATORS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                outputs = run_outputs(name, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
                reference_error = fluid_actuators_relative_error(outputs, reference)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = fluid_actuators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(FLUID_ACTUATORS_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("FLUID_ACTUATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
