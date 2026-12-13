# 055b B1, B2의 기준해 및 Simscape 대비 상대 오차를 검증한다.
module ElectricalVariableBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("electrical_variable_fixtures.jl")
using .ElectricalVariableFixtures
using .ElectricalVariableFixtures: REFERENCE_LIMITS, SIMSCAPE_LIMITS

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "전기 가변 소자의 기준해와 Simscape" begin
    for i in 1:5
        circuit = electrical_variable_circuit(i)
        system = build_electrical_variable_system(circuit)
        reference = electrical_variable_reference(i)
        simscape = electrical_variable_reference(i; simscape=true)

        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                outputs = simulate(system, method; t_end=circuit.stop_s, n_steps=100).outputs["net"]
                reference_error = electrical_variable_relative_error(outputs, reference.outputs)
                if rtol == 1e-10
                    simscape_error = electrical_variable_relative_error(outputs, simscape.outputs)
                    @printf("ELECTRICAL_VARIABLE C%d %s rtol=%.0e reference=%.9e simscape=%.9e\n",
                        i, label, rtol, reference_error, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMITS[i]
                else
                    @printf("ELECTRICAL_VARIABLE C%d %s rtol=%.0e reference=%.9e simscape=-\n",
                        i, label, rtol, reference_error)
                end
                @test reference_error <= REFERENCE_LIMITS[i][method_index][tolerance_index]
            end
        end
    end
end

end
