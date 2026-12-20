# 503i 사판의 기구학·반력·토크, 각도 센서의 주기와 선형화.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function swash_equations(c, z, x)
    view = LocalView([1, 2, 3], 4:4, 1:2, 1:0, 1:0, 1:0)
    point = NetworkPoint(z, x, Float64[], 0.0)
    residual = zeros(4)
    jacobian = zeros(4, 4)
    dx = zeros(2)
    evaluate!(residual, jacobian, c, view, point, nothing)
    NuriNetwork.state_derivatives!(dx, c, view, point, nothing)
    return residual, jacobian, dx
end

function swash_travel(c, angle, stroke)
    ratio = stroke / c.actuator_arm_m
    return -c.piston_offset_m * (hypot(1, ratio) - 1) - c.pitch_radius_m * ratio * cos(angle)
end

@testset "503i 사판의 세 기계 포트" begin
    for model in (SwashPlate, SwashPlateH)
        @test_throws ArgumentError model(; actuator_arm_m=0)
        @test_throws ArgumentError model(; pitch_radius_m=-0.01)
        @test_throws ArgumentError model(; piston_offset_m=-0.01)
        @test_throws ArgumentError model(; viscous_friction_N_s_m=-1)
        @test_throws ArgumentError model(; initial_angle_rad=NaN)
        @test_throws ArgumentError model(; initial_displacement_m=Inf)
        for offset in (0.0, 0.009)
            c = model(; piston_offset_m=offset, initial_angle_rad=1.2, initial_displacement_m=-0.003)
            @test NuriNetwork.initial_states(c) == [1.2, -0.003]
            @test NuriNetwork.component_states(c) == 2
            @test NuriNetwork.component_internals(c) == 1
            @test length(NuriNetwork.port_domains(c)) == 3
            for angle in (-1.7, 0.0, 2.8), stroke in (-0.021, 0.015), omega in (-5.0, 0.0, 15.0)
                x = [angle, stroke]
                z = [-0.006, 0.0, omega, 180.0]
                r, j, dx = swash_equations(c, z, x)
                @test dx == [omega, z[1]]
                z[2] = -r[4]
                r, j, _ = swash_equations(c, z, x)
                @test abs(r[4]) < 1e-14
                @test r[2] == z[4]
                h = 1e-6
                plus = swash_travel(c, angle + h * omega, stroke + h * z[1])
                minus = swash_travel(c, angle - h * omega, stroke - h * z[1])
                @test abs(z[2] - (plus - minus) / (2h)) < 1e-10
                power = sum(z[1:3] .* r[1:3])
                drag = c.viscous_friction_N_s_m * (omega * c.pitch_radius_m)^2
                arm = c.actuator_arm_m
                defect = -2 * z[1] * z[4] * offset * stroke / (arm * hypot(arm, stroke))
                target = model === SwashPlate ? drag : drag + defect
                @test abs(power - target) < 1e-12
                for i in eachindex(z)
                    up = copy(z)
                    down = copy(z)
                    step = 1e-5 * max(abs(z[i]), 1.0)
                    up[i] += step
                    down[i] -= step
                    diff = first(swash_equations(c, up, x)) - first(swash_equations(c, down, x))
                    @test isapprox(j[:, i], diff / (2 * step); rtol=1e-8, atol=1e-10)
                end
            end
        end
    end
end

@testset "503i 방향별 각도 센서" begin
    @test_throws ArgumentError AngleSensorH(; phase_angle_rad=Inf)
    c = AngleSensorH(; phase_angle_rad=0.25)
    @test NuriNetwork.initial_states(c) == [0.25]
    @test NuriNetwork.component_outputs(c) == 1
    view = LocalView([1], 1:0, 1:1, 1:0, 1:1, 1:0)
    for angle in (-8π - 0.1, -2π, 0.0, 2π, 9π + 0.1)
        point = NetworkPoint([-2.0], [angle], Float64[], 0.0)
        y = zeros(1)
        dx = zeros(1)
        residual = [7.0]
        evaluate!(residual, zeros(1, 1), c, view, point, nothing)
        NuriNetwork.state_derivatives!(dx, c, view, point, nothing)
        NuriNetwork.component_outputs!(y, c, view, point, nothing)
        @test residual[1] == 7.0
        @test dx[1] == -2.0
        @test 0 <= y[1] < 2π
        @test abs(rem2pi(y[1] - angle, RoundNearest)) < 1e-13
    end
end
