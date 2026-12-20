# 503g 2상 유체 용적 펌프의 체적 손실, 점도, 열 수지와 압력·축·내부 상태 미분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function displacement_2p_equations(pump, z, signals=Float64[])
    view = LocalView(collect(1:6), 7:14, 1:0, 1:length(signals), 1:0, 1:0)
    residual = zeros(14)
    jacobian = zeros(14, 14)
    evaluate!(residual, jacobian, pump, view, NetworkPoint(z, Float64[], signals, 0.0), nothing)
    return residual, jacobian
end

function displacement_2p_difference(pump, z, i, signals=Float64[])
    plus = copy(z)
    minus = copy(z)
    step = 1e-6 * max(1.0, abs(z[i]))
    if i == 5 || i == 6
        step = 1e-5 * max(1.0, abs(z[5] - z[6]))
    elseif i == 7
        step = 1e-7
    end
    plus[i] += step
    minus[i] -= step
    difference = (first(displacement_2p_equations(pump, plus, signals)) - first(displacement_2p_equations(pump, minus, signals))) /
        (2 * step)
    if i == 7
        # 출구 전엔탈피 두 식은 유량의 정확한 이차식이다. 약 1.7e5 J/kg에 더한 운동에너지의
        # 1e-7 kg/s 차분은 반올림 오차가 더 크므로, 이 두 행은 큰 간격의 중앙 차분을 쓴다.
        plus[i] = z[i] + 0.125
        minus[i] = z[i] - 0.125
        high = first(displacement_2p_equations(pump, plus, signals))
        low = first(displacement_2p_equations(pump, minus, signals))
        difference[11:12] .= (high[11:12] - low[11:12]) / 0.25
    end
    return difference
end

@testset "503g 2상 유체 용적 펌프" begin
    nominal = 30e-6 / (2π)
    @test_throws ArgumentError FixedDisplacementPump2P(; displacement_m3_rad=0)
    @test_throws ArgumentError VariableDisplacementPump2P(; nominal_displacement_m3_rad=0)
    for model in (FixedDisplacementPump2P, VariableDisplacementPump2P)
        @test_throws ArgumentError model(; nominal_viscosity_Pa_s=0)
        @test_throws ArgumentError model(; nominal_speed_rad_s=NaN)
        @test_throws ArgumentError model(; nominal_pressure_Pa=-1)
        @test_throws ArgumentError model(; area_m2=Inf)
        @test_throws ArgumentError model(; volumetric_efficiency=1.5)
        @test_throws ArgumentError model(; mechanical_efficiency=0)
        @test_throws ArgumentError model(; no_load_torque_N_m=-1)
        pump = model()
        variable = model === VariableDisplacementPump2P
        @test length(NuriNetwork.port_domains(pump)) == 6
        @test length(NuriNetwork.initial_internals(pump)) == NuriNetwork.component_internals(pump) == 8
        @test NuriNetwork.component_inputs(pump) == (variable ? 1 : 0)
        @test all(isfinite, pump.viscosity_Pa_s)
        @test minimum(pump.viscosity_Pa_s) > 0
        @test NuriNetwork.with_domain_parameters(pump, (pump.fluid,)) === pump
        for speed in (-120.0, 135.0), flow in (-0.4, -0.003, 0.005, 0.65)
            signals = variable ? [-1.1 * nominal] : Float64[]
            displacement = variable ? signals[1] : nominal
            z = [3.1e6, 174800.0, 3.54e6, 175430.0, speed + 12, 12.0, flow, 8e4, -8.1e4,
                175250.0, 171320.0, 171270.0, 171020.0, 171090.0]
            residual, jacobian = displacement_2p_equations(pump, z, signals)
            @test residual[1] == flow == -residual[3]
            @test residual[2] == z[8]
            @test residual[4] == z[9]
            @test residual[5] == -residual[6]
            rise = z[3] - z[1]
            friction = residual[5] - rise * displacement
            @test sign(friction) == sign(speed)
            @test abs(friction) ≈ abs(displacement * rise) * (1 - 0.88) / 0.88
            @test all(isfinite, jacobian)
            # Δp가 양수이면 누설로 인해 체적 유량이 이상 유량 Dω보다 작다.
            capacity = (residual[8] - z[8] - z[9]) / rise
            @test capacity < displacement * speed
            for i in eachindex(z)
                numerical = displacement_2p_difference(pump, z, i, signals)
                tolerance = 1e-5 .* abs.(numerical) .+ 1e-7 .* vec(maximum(abs, jacobian; dims=2))
                @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
            end
        end
        signals = variable ? [nominal] : Float64[]
        z = [3e6, 150000.0, 3e6, 150000.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            153100.0, 150000.0, 150000.0, 150000.0, 150000.0]
        residual, _ = displacement_2p_equations(pump, z, signals)
        @test all(iszero, residual[1:8])
    end
end
