# 503c 열액체 펌프와 모터. 센서 기준값과 별개로 수지와 편미분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function thermal_machine_residual(machine, z, u)
    view = LocalView(collect(1:6), 7:12, 1:0, 1:length(u), 1:0, 1:0)
    point = NetworkPoint(z, Float64[], u, 0.0)
    residual = zeros(12)
    jacobian = zeros(12, 12)
    evaluate!(residual, jacobian, machine, view, point, nothing)
    return residual, jacobian
end

function thermal_machine_difference(machine, z, u)
    derivatives = zeros(12, 12)
    for i in eachindex(z)
        h = 1e-6 * max(1.0, abs(z[i]))
        plus, minus = copy(z), copy(z)
        plus[i] += h
        minus[i] -= h
        high, _ = thermal_machine_residual(machine, plus, u)
        low, _ = thermal_machine_residual(machine, minus, u)
        derivatives[:, i] .= (high - low) / (2h)
    end
    return derivatives
end

@testset "503c 열액체 고정·가변 용량 펌프와 모터" begin
    nominal = 30e-6 / (2π)
    for (pump, fixed, variable) in ((true, FixedDisplacementPumpTL, VariableDisplacementPumpTL),
            (false, FixedDisplacementMotorTL, VariableDisplacementMotorTL))
        @test_throws ArgumentError fixed(; displacement_m3_rad=0.0)
        @test_throws ArgumentError variable(; nominal_displacement_m3_rad=-1.0)
        for model in (fixed, variable)
            @test_throws ArgumentError model(; area_m2=0)
            @test_throws ArgumentError model(; nominal_viscosity_Pa_s=0.0)
            @test_throws ArgumentError model(; nominal_viscosity_Pa_s=Inf)
            @test_throws ArgumentError model(; volumetric_efficiency=1.01)
            @test_throws ArgumentError model(; mechanical_efficiency=0)
            @test_throws ArgumentError model(; nominal_speed_rad_s=NaN)
            @test_throws ArgumentError model(; nominal_pressure_Pa=-1.0)
            @test_throws ArgumentError model(; no_load_torque_N_m=10.0)
            machine = model()
            fluid = machine.fluid
            @test NuriNetwork.component_inputs(machine) == (model === fixed ? 0 : 1)
            @test NuriNetwork.component_internals(machine) == 6
            @test length(NuriNetwork.initial_internals(machine)) == 6
            @test length(NuriNetwork.port_domains(machine)) == 6
            @test length(NuriNetwork.port_node_suffixes(machine)) == 6
            @test NuriNetwork.port_domains(machine)[5] === NuriNetwork.MechanicalRotational
            # 공칭 압력·회전·점도에서 체적 효율과 기계 효율을 재구성한다.
            dp = pump ? 1e7 : -1e7
            speed = 60π
            ideal = nominal * speed
            flow, torque = NuriNetwork.tl_machine_law(machine, nominal, dp, speed, 1000.0, 9e-4)
            @test flow ≈ 1000 * (pump ? 0.92 * ideal : ideal / 0.92)
            @test torque ≈ (pump ? nominal * dp / 0.88 : nominal * dp * 0.88)
            half, _ = NuriNetwork.tl_machine_law(machine, nominal, dp, speed, 1000.0, 18e-4)
            @test flow - 1000 * ideal ≈ 2 * (half - 1000 * ideal)
            @test all(iszero, NuriNetwork.tl_machine_law(machine, nominal, 0.0, 0.0, 1000.0, 9e-4))
            for rise in (-2.7e6, 3.4e6), w in (-120.0, 0.001, 85.0)
                for ratio in (model === fixed ? (1.0,) : (-1.2, 0.0, 0.6, 1.0))
                    d = nominal * ratio
                    u = model === fixed ? Float64[] : [d]
                    z = [4.2e6, 302.7, 4.2e6 + rise, 346.1, w + 1, 1.0, sign(w) * 0.121, 16345.0,
                        -15430.0, 1.55e5, 306.7, 341.3]
                    r, j = thermal_machine_residual(machine, z, u)
                    @test r[1] == z[7] == -r[3]
                    @test r[2] == z[8]
                    @test r[4] == z[9]
                    @test r[5] == -r[6]
                    @test all(isfinite, j)
                    rho_a = NuriNetwork.tl_density(fluid, z[11], z[1]).value
                    rho_b = NuriNetwork.tl_density(fluid, z[12], z[3]).value
                    density = (rho_a + rho_b) / 2
                    @test r[8] ≈ z[8] + z[9] + rise * z[7] / density
                    flow = z[7] - r[7]
                    @test r[5] * w - flow * rise / density >= -1e-10
                    if iszero(ratio)
                        @test iszero(r[5])
                        @test sign(flow) == -sign(rise)
                    elseif isone(ratio) && model === variable
                        @test (r, j) == thermal_machine_residual(fixed(), z, Float64[])
                    end
                    diff = thermal_machine_difference(machine, z, u)
                    # 대류와 에너지 식은 크기가 다르므로 각 행에서 차분의 반올림 오차를 처리한다.
                    tolerance = 1e-5 .* abs.(diff) .+ 1e-7 .* maximum(abs, diff; dims=2)
                    @test isempty(findall(abs.(j - diff) .> tolerance))
                end
            end
        end
    end
end
