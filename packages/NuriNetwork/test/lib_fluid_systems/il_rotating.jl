# 회전 부품의 매개변수 범위, 유량 반전, 힘 평형과 야코비안을 검증한다.
function rotating_residual(component, values, speed)
    fluid = NuriNetwork.IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=1.5e9,
        kinematic_viscosity_m2_s=2e-5, air_fraction=0)
    count = length(values)
    parameters = ntuple(i -> port_domains(component)[i] === IsothermalLiquid ? fluid : nothing, count)
    machine = with_domain_parameters(component, parameters)
    view = LocalView(collect(1:count), 1:0, 1:0, 1:1, 1:0, 1:0)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, machine, view, NetworkPoint(values, Float64[], [speed], 0.0), nothing)
    return residual, jacobian
end

@testset "502a 회전 통로와 실린더 힘 (IL)" begin
    @test_throws ArgumentError RotatingChannelIL(; area_m2=0)
    @test_throws ArgumentError RotatingChannelIL(; discharge_coefficient=-0.2)
    @test_throws ArgumentError RotatingChannelIL(; radius_m=Inf)
    @test_throws ArgumentError RotatingCylinderForceIL(; entry_radius_m=0.15)
    @test_throws ArgumentError RotatingCylinderForceIL(; inner_radius_m=0.1)
    @test_throws ArgumentError RotatingCylinderForceIL(; orientation=:unknown)
    channel = RotatingChannelIL(; area_m2=1e-4, radius_m=0.06)
    piston = RotatingCylinderForceIL()
    pressures = [3e6, 3.1e6]
    state = [3.1e6, 0.0, 0.0]
    @test first(rotating_residual(channel, pressures, 0.0))[1] < 0
    @test first(rotating_residual(channel, pressures, 400.0))[1] > 0
    @test iszero(first(rotating_residual(channel, [3e6, 3e6], 0.0)))
    @test iszero(first(rotating_residual(piston, state, 0.0)))
    # 입구와 출구의 압력 차가 회전 수두와 같으면 유량은 0이다.
    density_a = 870 * exp((3e6 - 101325) / 1.5e9)
    equilibrium = 3e6 + density_a * (400 * 0.06)^2 / 2
    @test abs(first(rotating_residual(channel, [3e6, equilibrium], 400.0))[1]) < 1e-11
    for speed in (0.0, 150.0, 400.0)
        flow, _ = rotating_residual(channel, pressures, speed)
        force, _ = rotating_residual(piston, state, speed)
        @test flow[1] == -flow[2]
        @test force[1] == 0
        @test force[2] == -force[3]
        reversed = RotatingCylinderForceIL(; orientation=:negative)
        @test first(rotating_residual(reversed, state, speed)) == -force
        for (machine, values) in ((channel, pressures), (piston, state))
            residual, jacobian = rotating_residual(machine, values, speed)
            @test first(rotating_residual(machine, values, -speed)) == residual
            for k in eachindex(values)
                delta = zeros(length(values))
                delta[k] = 1.0
                plus = first(rotating_residual(machine, values + delta, speed))
                minus = first(rotating_residual(machine, values - delta, speed))
                @test isapprox(jacobian[:, k], (plus - minus) / 2; rtol=1e-6, atol=1e-12)
            end
        end
    end
end
