# 505b 회수 손실의 역함수와 편미분, 음의 잔량과 두 포트의 부호를 검사한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, evaluate!, state_derivatives!, component_outputs!
using NuriNetwork: hydraulic_orifice_flow, reservoir_return_loss, with_domain_parameters

@testset "505b 구형 유압 저장조" begin
    @test_throws ArgumentError ReservoirH(; pressure_Pa=-1)
    @test_throws ArgumentError ReservoirH(; initial_volume_m3=-1e-8)
    @test_throws ArgumentError ReservoirH(; return_diameter_m=0)
    @test_throws ArgumentError ReservoirH(; loss_coefficient=0)
    @test_throws ArgumentError ReservoirH(; loss_coefficient=Inf)
    @test initial_states(ReservoirH(; initial_volume_m3=0)) == [0.0]
    view = LocalView([1, 2], 3:4, 1:1, 1:0, 1:1, 1:0)
    for diameter in (0.012, 0.02), loss in (0.2, 1.0, 2.5)
        area = π * diameter^2 / 4
        fluid = HydraulicFluid(; density_kg_m3=870, kinematic_viscosity_m2_s=2e-5)
        base = ReservoirH(; pressure_Pa=3e5, return_diameter_m=diameter, loss_coefficient=loss)
        tank = with_domain_parameters(base, [fluid, fluid])
        @test initial_states(tank) == [0.02]
        for q in (-0.002, -1e-5, -1e-9, 0.0, 1e-9, 1e-5, 0.002)
            drop, slope = reservoir_return_loss(tank, q)
            flow, derivative, _ = hydraulic_orifice_flow(fluid, area, inv(sqrt(loss)), :reynolds, 0.999, 15, drop, 0.0)
            @test flow ≈ q rtol=1e-12
            @test derivative * slope ≈ 1.0 rtol=1e-12
            @test drop * q >= 0
            @test slope > 0
            other = -2e-4
            point = NetworkPoint([3e5 + drop, 3e5, q, other], [-1e-4], Float64[], 0.0)
            residual = zeros(4)
            jacobian = zeros(4, 4)
            dx = zeros(1)
            y = zeros(1)
            evaluate!(residual, jacobian, tank, view, point, nothing)
            state_derivatives!(dx, tank, view, point, nothing)
            component_outputs!(y, tank, view, point, nothing)
            @test residual ≈ [q, other, 0, 0] atol=1e-9
            @test jacobian == [0 0 1 0; 0 0 0 1; 1 0 -slope 0; 0 1 0 0]
            @test dx == [q + other]
            @test y == [-1e-4]
        end
    end
end
