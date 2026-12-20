# 고정 용량 기준과 비교하고 가변 용량의 영점, 역회전, 전력 소산을 확인한다.
@testset "503b 가변 용량 펌프·모터 (IL)" begin
    nominal = 30e-6 / (2π)
    for (kind, variable, fixed) in (("pump", VariableDisplacementPumpIL, FixedDisplacementPumpIL),
            ("motor", VariableDisplacementMotorIL, FixedDisplacementMotorIL))
        machine = variable()
        @test component_inputs(machine) == 1
        @test port_domains(machine) == port_domains(fixed())
        @test_throws ArgumentError variable(; nominal_displacement_m3_rad=0)
        @test_throws ArgumentError variable(; mechanical_efficiency=1.1)
        params = Dict("type" => "variable_displacement_$(kind)_il", "displacement_nominal" => 2nominal)
        parsed = NuriNetwork.network_component_from_params(params)
        @test parsed isa variable
        @test parsed.nominal.displacement_m3_rad == 2nominal
        for pressure in (1e6, 5e6), speed in (-80.0, 120.0)
            z = [3e6, pressure, speed + 10, 10.0]
            @test machine_residual(machine, z, [nominal]) == machine_residual(fixed(), z, Float64[])
            for ratio in (-1.0, -0.4, 0.0, 0.6, 1.0)
                control = [ratio * nominal]
                flows, jacobian = machine_residual(machine, z, control)
                @test flows[1] == -flows[2]
                @test flows[3] == -flows[4]
                @test all(isfinite, jacobian)
                @test isempty(machine_jacobian_mismatches(machine, z, control))
                @test dot(z[3:4], flows[3:4]) + (z[1] - z[2]) * flows[1] /
                    ((NuriNetwork.liquid_density(MACHINE_FLUID, z[1]) + NuriNetwork.liquid_density(MACHINE_FLUID, z[2])) / 2) >= -1e-12
                if iszero(ratio)
                    @test flows[3] == 0
                    @test flows[1] != 0
                end
            end
        end
    end
end
