# 열 모델 H1~H6의 세 센서 출력을 닫힌 해와 Simscape 기록에 비교한다.
module ThermalBlocksBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("thermal_fixtures.jl")
using .ThermalFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1은 thermal_prototype.jl의 닫힌 해 대비 측정 오차를 3배 한 뒤 올림한 한계다.
# 열은 DOPRI5, BDF, NDF 순이고 각 튜플은 rtol 1e-6, 1e-8, 1e-10 순이다.
const ANALYTIC_LIMITS = (
    H1=((2e-6, 2e-8, 2e-10), (3e-5, 3e-7, 7e-9), (3e-5, 4e-7, 7e-9)),
    H2=((4e-6, 5e-8, 6e-10), (2e-4, 2e-6, 2e-8), (1e-4, 7e-7, 2e-8)),
    H3=((3e-6, 4e-8, 4e-10), (5e-5, 5e-7, 2e-8), (4e-5, 6e-7, 2e-8)),
    H4=((2e-6, 4e-8, 7e-10), (5e-5, 4e-7, 6e-9), (1e-5, 3e-7, 6e-9)),
    H5=((6e-6, 5e-8, 6e-10), (3e-5, 6e-7, 2e-8), (6e-5, 6e-7, 7e-9)),
    H6=((3e-6, 2e-6, 6e-9), (2e-5, 5e-8, 2e-9), (2e-5, 8e-8, 3e-9)),
)

@testset "열 블록 닫힌 해와 Simscape" begin
    for (model, limits) in pairs(ANALYTIC_LIMITS)
        name = String(model)
        system = build_thermal_system(name)
        reference = thermal_reference(name)
        simscape = thermal_reference(name; simscape=true)
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=thermal_stop_s(name), n_steps=100)
                outputs = result.outputs["net"]
                analytic_error = thermal_relative_error(outputs, reference.outputs)
                simscape_error = thermal_relative_error(outputs, simscape.outputs)
                @printf("THERMAL_BLOCK %s %s rtol=%.0e analytic=%.9e simscape=%.9e\n",
                    name, label, rtol, analytic_error, simscape_error)
                @test analytic_error <= limits[method_index][tolerance_index]
                # B2는 simscape_thermal.m의 같은 회로 기록과 상대 차이 1e-7 이하를 요구한다.
                if rtol == 1e-10
                    @test simscape_error <= 1e-7
                end
            end
        end
    end
end

end
