# 504f 저압 탱크의 수위 표 선형 보간, 최소 수두와 접속관 역류를 검증한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, evaluate!, state_derivatives!, component_outputs!,
    tank_level_lp, with_domain_parameters, reservoir_return_loss

@testset "504f 저압 탱크" begin
    @test_throws ArgumentError TankLP(; levels_m=[0, 1])
    @test_throws ArgumentError TankLP(; volumes_m3=[0, 1], levels_m=[0, 0])
    @test_throws ArgumentError TankLP(; volumes_m3=[0, 1], levels_m=[1, 2, 3])
    @test_throws ArgumentError TankLP(; volumes_m3=[0, 0, 1], levels_m=[1, 2, 3])
    @test_throws ArgumentError TankLP(; tank_area_m2=0)
    @test_throws ArgumentError TankLP(; gravity_m_s2=0)
    @test_throws ArgumentError TankLP(; minimum_level_m=-1)
    @test_throws ArgumentError TankLP(; pressure_check=:bad)
    @test_throws ArgumentError ConstantHeadTankLP(; fluid_level_m=-1)
    @test_throws ArgumentError ConstantHeadTankLP(; pipe_diameter_m=0)
    @test initial_states(ConstantHeadTankLP()) == [0.2]
    @test initial_states(TankLP()) == [0.02]
    options = (; volumes_m3=[0, 0.006, 0.012], levels_m=[0, 0.05, 0.15])
    linear = TankLP(; options...)
    capped = TankLP(; options..., extrapolation=:constant)
    @test tank_level_lp(linear, 0.006) == 0.05
    @test tank_level_lp(linear, 0.009) ≈ 0.1
    @test tank_level_lp(linear, 0.018) ≈ 0.25
    @test tank_level_lp(capped, 0.018) ≈ 0.15
    @test tank_level_lp(capped, -0.001) ≈ 0.001
    @test tank_level_lp(TankLP(), 0.0004) ≈ 0.001
    view = LocalView([1], 2:2, 1:1, 1:0, 1:1, 1:0)
    fluid = HydraulicFluid(; density_kg_m3=870, kinematic_viscosity_m2_s=2e-5)
    for base in (ConstantHeadTankLP(), TankLP(), linear, capped)
        tank = with_domain_parameters(base, [fluid])
        for flow in (-0.002, -1e-6, 0.0, 1e-6, 0.002)
            loss, slope = reservoir_return_loss(tank.connection, flow)
            head = 870 * 9.80665 * tank_level_lp(tank, 0.02)
            @test loss * flow >= 0
            point = NetworkPoint([head + loss, flow], [0.02], Float64[], 0.0)
            residual = zeros(2)
            jacobian = zeros(2, 2)
            evaluate!(residual, jacobian, tank, view, point, nothing)
            @test residual[1] == flow
            @test abs(residual[2]) < 1e-10
            @test jacobian == [0.0 1.0; 1.0 -slope]
            dx = zeros(1)
            y = zeros(1)
            state_derivatives!(dx, tank, view, point, nothing)
            component_outputs!(y, tank, view, point, nothing)
            @test dx[1] == flow
            @test y[1] == 0.02
        end
    end
end
