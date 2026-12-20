# 503k 양방향 유압 일률, 조절 변위와 토크·유량 야코비안을 독립 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, with_domain_parameters, machine_displacement_h

@testset "503k 구형 유압 용적 펌프와 모터" begin
    for make in (FixedDisplacementPumpH, FixedDisplacementMotorH, VariableDisplacementPumpH, VariableDisplacementMotorH)
        @test_throws ArgumentError make(; displacement_m3_rad=0)
        @test_throws ArgumentError make(; nominal_speed_rad_s=0)
        @test_throws ArgumentError make(; nominal_pressure_Pa=Inf)
        @test_throws ArgumentError make(; nominal_viscosity_m2_s=-1)
        @test_throws ArgumentError make(; nominal_density_kg_m3=NaN)
        @test_throws ArgumentError make(; volumetric_efficiency=0)
        @test_throws ArgumentError make(; volumetric_efficiency=1.1)
        @test_throws ArgumentError make(; torque_pressure_m3=-1)
        @test_throws ArgumentError make(; no_load_torque_N_m=-1)
        fluid = HydraulicFluid(; density_kg_m3=900, kinematic_viscosity_m2_s=18e-6)
        base = make()
        machine = with_domain_parameters(base, [fluid, fluid])
        variable = !isnothing(machine.control)
        pump = make in (FixedDisplacementPumpH, VariableDisplacementPumpH)
        if variable
            @test_throws ArgumentError make(; control_model=:unknown)
            @test_throws ArgumentError make(; displacement_threshold_m3_rad=0)
            @test_throws ArgumentError make(; displacement_threshold_m3_rad=30e-6 / (2π))
            @test_throws ArgumentError make(; stroke_limit_m=0)
            @test_throws ArgumentError make(; control_model=:table, stroke_table_m=[0, 1])
            @test_throws ArgumentError make(; control_model=:table, stroke_table_m=[0, 1, 1, 2, 3])
        end
        view = LocalView([1, 2, 3], 1:0, 1:0, 1:Int(variable), 1:0, 1:0)
        strokes = variable ? (-0.007, -0.003, 0.0, 0.003, 0.007) : (0.0,)
        for x in strokes, pressure in (-1e7, 1e7), speed in (-188.0, -0.001, 0.0, 0.001, 188.0)
            z = [pressure + 1.1e7, 1.1e7, speed]
            u = variable ? [x] : Float64[]
            point = NetworkPoint(z, Float64[], u, 0.0)
            residual = zeros(3)
            jacobian = zeros(3, 3)
            evaluate!(residual, jacobian, machine, view, point, nothing)
            @test residual[1] == -residual[2]
            @test residual[1] * pressure + residual[3] * speed >= -1e-10
            @test jacobian[1, :] == -jacobian[2, :]
            if variable
                d = machine_displacement_h(machine, view, point)
                @test (x < 0) == (d < 0)
                @test abs(d) <= machine.displacement_m3_rad
                if x == 0
                    @test d ≈ 0.5e-6 / (2π)
                end
            elseif pressure == 1e7 && speed == 188.0
                ideal = 30e-6 * 188 / (2π)
                @test residual[1] ≈ (pump ? -ideal * 0.92 : ideal / 0.92)
            end
            for j in 1:3
                h = j < 3 ? 10.0 : abs(speed) < 1 ? 1e-7 : 1e-3
                plus = zeros(3)
                minus = zeros(3)
                value = z[j]
                z[j] = value + h
                evaluate!(plus, zeros(3, 3), machine, view, point, nothing)
                z[j] = value - h
                evaluate!(minus, zeros(3, 3), machine, view, point, nothing)
                z[j] = value
                for i in 1:3
                    @test jacobian[i, j] ≈ (plus[i] - minus[i]) / (2h) rtol=2e-6 atol=2e-13
                end
            end
        end
    end
end
