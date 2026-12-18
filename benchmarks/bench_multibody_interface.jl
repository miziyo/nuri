# 작업 060b: 수레-진자 기구와 1D 회로망을 인터페이스로 이은 MI1 (스프링·감쇠기), MI2 (질량·관성 직접 연결, 속도 거름)를 검증한다.
# 기준해: multibody_interface_reference.m (손으로 유도한 운동 방정식, ode89 RelTol 1e-13).
# Simscape 기록: simscape_multibody_interface.m (같은 블록, ode15s RelTol 1e-10).
module MultibodyInterfaceBenchmark

using NuriCore: load_case, run_case
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("multibody_interface_fixtures.jl")
using .MultibodyInterfaceFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

function simulate_interface(name, method_type, rtol)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
    return simulate(build_multibody_interface_system(name), method;
        t_end=MULTIBODY_INTERFACE_END_S, n_steps=MULTIBODY_INTERFACE_STEPS)
end

@testset "060b. Multibody 인터페이스 $name" for name in ("MI1", "MI2")
    reference = multibody_interface_record(name; simscape=false)
    simscape = multibody_interface_record(name)
    limits = getproperty(MULTIBODY_INTERFACE_LIMITS, Symbol(name))
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            outputs = multibody_interface_outputs(simulate_interface(name, method_type, rtol))
            reference_error = multibody_interface_error(outputs, reference)
            simscape_error = multibody_interface_error(outputs, simscape)
            @printf("MULTIBODY_INTERFACE %s %s rtol=%.0e reference=%.9e simscape=%.9e\n",
                name, label, rtol, reference_error, simscape_error)
            @test reference_error <= limits[method_index][tolerance_index]
            if rtol == 1e-10
                @test simscape_error <= MULTIBODY_INTERFACE_SIMSCAPE_LIMIT
            end
        end
    end
end

@testset "060b. 사례 파일과 API의 일치" begin
    example_path = joinpath(@__DIR__, "..", "examples", "multibody", "cart_pendulum_interface.toml")
    expected = simulate_interface("MI1", BDF, 1e-10)
    result = run_case(load_case(example_path))
    difference = multibody_interface_error(multibody_interface_outputs(result), multibody_interface_outputs(expected))
    @printf("MULTIBODY_INTERFACE case_file=%.9e\n", difference)
    @test difference <= 1e-9
end

end
