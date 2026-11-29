# K1~K4의 세 센서 출력을 닫힌 해와 같은 회로의 Simscape 기록에 비교한다.
module MagneticBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("magnetic_fixtures.jl")
using .MagneticFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1 기준은 magnetic_prototype.jl의 BigFloat 닫힌 해다. K1 한계는 시제품 오차를 3배 한 뒤 올림했다.
# 바깥 튜플은 DOPRI5, BDF, NDF 순이고 안쪽은 rtol 1e-6, 1e-8, 1e-10 순이다.
const K1_ANALYTIC_LIMITS = ((3e-4, 4e-6, 4e-8), (5e-3, 8e-5, 2e-6), (4e-3, 6e-5, 9e-7))

@testset "자기 블록 닫힌 해와 Simscape" begin
    for name in ("K1", "K2", "K3", "K4")
        system = build_magnetic_system(name)
        reference = magnetic_reference(name)
        simscape = magnetic_reference(name; simscape=true)
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=magnetic_stop_s(name), n_steps=100)
                outputs = result.outputs["net"]
                analytic_error = magnetic_relative_error(outputs, reference.outputs)
                simscape_error = magnetic_relative_error(outputs, simscape.outputs)
                @printf("MAGNETIC %s %s rtol=%.0e analytic=%.9e simscape=%.9e\n",
                    name, label, rtol, analytic_error, simscape_error)
                # 상태가 없는 K2~K4의 닫힌 해 한계는 모든 방법에서 1e-13이다.
                analytic_limit = name == "K1" ? K1_ANALYTIC_LIMITS[method_index][tolerance_index] : 1e-13
                @test analytic_error <= analytic_limit
                # B2는 simscape_magnetic.m의 기록으로 K1은 2e-6, K2~K4는 1e-13을 한계로 쓴다.
                if rtol == 1e-10
                    simscape_limit = name == "K1" ? 2e-6 : 1e-13
                    @test simscape_error <= simscape_limit
                end
            end
        end
    end
end

end
