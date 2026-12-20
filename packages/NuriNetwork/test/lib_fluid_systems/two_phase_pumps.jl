# 503f 유입·유출 엔탈피, 압력 일, 양정식과 축 토크가 연결된 2상 회로의 선형화.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function pump_2p_equations(pump, z, signals=Float64[])
    view = LocalView(collect(1:6), 7:14, 1:0, 1:length(signals), 1:0, 1:0)
    residual = zeros(14)
    jacobian = zeros(14, 14)
    evaluate!(residual, jacobian, pump, view, NetworkPoint(z, Float64[], signals, 0.0), nothing)
    return residual, jacobian
end

function pump_2p_difference(pump, z, i, signals=Float64[])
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
    difference = (first(pump_2p_equations(pump, plus, signals)) - first(pump_2p_equations(pump, minus, signals))) /
        (2 * step)
    if i == 7
        # 출구 전엔탈피 두 식은 유량의 정확한 이차식이다. 약 1.7e5 J/kg에 더한 운동에너지의
        # 1e-7 kg/s 차분은 반올림 오차가 더 크므로, 이 두 행은 큰 간격의 중앙 차분을 쓴다.
        plus[i] = z[i] + 0.125
        minus[i] = z[i] - 0.125
        high = first(pump_2p_equations(pump, plus, signals))
        low = first(pump_2p_equations(pump, minus, signals))
        difference[11:12] .= (high[11:12] - low[11:12]) / 0.25
        if z[5] < z[6] && z[7] < 0
            # 역회전·역류에서는 양정 자체가 1 Pa보다 훨씬 작다. 압력차에서 유량에 따른
            # 양정 변화가 사라지지 않도록 매끄러운 역류 가지 안에서 5점 차분을 쓴다.
            spacing = min(0.001, abs(z[7]) / 3)
            function pressure(offset)
                trial = copy(z)
                trial[7] += offset * spacing
                return first(pump_2p_equations(pump, trial, signals))[7]
            end
            difference[7] = (8 * (pressure(1) - pressure(-1)) - (pressure(2) - pressure(-2))) / (12 * spacing)
        end
    end
    return difference
end

@testset "503f 2상 유체 원심 펌프" begin
    @test_throws ArgumentError CentrifugalPump2P(; area_m2=0)
    @test_throws ArgumentError CentrifugalPump2P(; nominal_flow_m3_s=NaN)
    @test_throws ArgumentError CentrifugalPump2P(; maximum_head_m=38)
    @test_throws ArgumentError CentrifugalPump2P(; maximum_flow_m3_s=0.0001)
    @test_throws ArgumentError CentrifugalPump2P(; diameter_ratio=-1)
    @test_throws ArgumentError CentrifugalPump2P(; speed_threshold_fraction=0.0)
    @test_throws ArgumentError CentrifugalPump2P(; mechanical_orientation=:unknown)
    pump = CentrifugalPump2P()
    @test length(NuriNetwork.port_domains(pump)) == 6
    @test length(NuriNetwork.initial_internals(pump)) == NuriNetwork.component_internals(pump) == 8
    @test all(isfinite, NuriNetwork.initial_internals(pump))
    @test NuriNetwork.initial_internals(pump)[1] > 0
    for speed in (-120.0, 176.0), flow in (-0.1, -0.005, 0.0, 0.004, 0.4, 0.95, 1.5)
        z = [3.1e6, 174800.0, 3.54e6, 175430.0, speed + 12, 12.0, flow, 8e4, -8.1e4,
            175250.0, 171320.0, 171270.0, 171020.0, 171090.0]
        residual, jacobian = pump_2p_equations(pump, z)
        @test residual[1] == flow == -residual[3]
        @test residual[2] == z[8]
        @test residual[4] == z[9]
        @test residual[5] == -residual[6]
        @test residual[5] * speed >= 0
        @test all(isfinite, jacobian)
        fluid = pump.fluid
        volume_a = NuriNetwork.two_phase_state_volume(fluid, z[13], z[1])
        volume_b = NuriNetwork.two_phase_state_volume(fluid, z[14], z[3])
        width = NuriNetwork.two_phase_reversal_flow(fluid, 0.01, (z[1] + z[3]) / 2)
        weight = (1 + flow / hypot(flow, width)) / 2
        volume = weight * volume_a + (1 - weight) * volume_b
        @test residual[8] ≈ z[8] + z[9] + (z[3] - z[1]) * flow * volume
        @test residual[11] ≈ NuriNetwork.two_phase_total_enthalpy(fluid, z[11], z[1], flow, 0.01) - z[10]
        @test residual[12] ≈ NuriNetwork.two_phase_total_enthalpy(fluid, z[12], z[3], flow, 0.01) - z[10]
        if !iszero(flow)
            for i in eachindex(z)
                numerical = pump_2p_difference(pump, z, i)
                tolerance = 1e-5 .* abs.(numerical) .+ 1e-7 .* vec(maximum(abs, jacobian; dims=2))
                @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
            end
        end
    end
end
