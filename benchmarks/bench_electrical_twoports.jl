# 055a B1, B2의 해석해 및 Simscape 대비 상대 오차를 검증한다.
module ElectricalTwoportsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("electrical_twoports_fixtures.jl")
using .ElectricalTwoportsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# 055a B2 한계. Simscape R2026a의 ode15s 기록 대비 시제품 최대 차이를
# 3배 한 뒤 올린 값이며 A1~A11 순서다.
const SIMSCAPE_LIMITS = (3e-9, 2e-9, 4e-9, 2e-9, 3e-8, 3e-9, 3e-9, 3e-9, 3e-9, 2e-7, 3e-9)

@testset "전기 두 단자쌍 해석해와 Simscape" begin
    for i in 1:11
        name = "A$i"
        circuit = electrical_twoports_circuit(name)
        system = build_electrical_twoports_system(circuit.network)
        reference = electrical_twoports_reference(name)
        simscape = electrical_twoports_reference(name; simscape=true)
        limits = ElectricalTwoportsFixtures.reference_limits(name)

        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                outputs = simulate(system, method; t_end=circuit.stop_s, n_steps=100).outputs["net"]
                reference_error = electrical_twoports_relative_error(outputs, reference.outputs)
                if rtol == 1e-10
                    simscape_error = electrical_twoports_relative_error(outputs, simscape.outputs)
                    @printf("ELECTRICAL_TWOPORTS %s %s rtol=%.0e reference=%.9e simscape=%.9e\n",
                        name, label, rtol, reference_error, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMITS[i]
                else
                    @printf("ELECTRICAL_TWOPORTS %s %s rtol=%.0e reference=%.9e simscape=-\n",
                        name, label, rtol, reference_error)
                end
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
