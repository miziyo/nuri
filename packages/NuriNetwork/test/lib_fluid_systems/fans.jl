# 503h 공칭 운전점과 상사 법칙, 정압차의 일, 수증기와 축의 보존 및 미분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function fan_equations(fan, z)
    n = length(z)
    ports = n - NuriNetwork.component_internals(fan)
    view = LocalView(collect(1:ports), (ports+1):n, 1:0, 1:0, 1:0, 1:0)
    residual = zeros(n)
    jacobian = zeros(n, n)
    evaluate!(residual, jacobian, fan, view, NetworkPoint(z, Float64[], Float64[], 0.0), nothing)
    return residual, jacobian
end

function fan_difference(fan, z, i)
    rotor = fan isa FanG ? 5 : 7
    h = 1e-6 * max(1.0, abs(z[i]))
    if i in (rotor, rotor+1)
        h = 1e-5 * max(1.0, abs(z[rotor] - z[rotor+1]))
    elseif i == rotor + 2
        h = 1e-6 * max(abs(z[i]), 1e-3)
    end
    plus = copy(z)
    minus = copy(z)
    plus[i] += h
    minus[i] -= h
    difference = (first(fan_equations(fan, plus)) - first(fan_equations(fan, minus))) / (2h)
    if fan isa FanG && i == rotor + 2
        # 온도 세 식은 유량의 정확한 이차식이다. 전엔탈피에서 1e-9 kg/s 차분의
        # 운동에너지 변화가 반올림으로 사라지므로 이 세 행에만 큰 간격을 쓴다.
        plus[i] = z[i] + 0.01
        minus[i] = z[i] - 0.01
        delta = first(fan_equations(fan, plus)) - first(fan_equations(fan, minus))
        difference[11:13] .= delta[11:13] / 0.02
    end
    return difference
end

@testset "503h 기체·습공기 팬" begin
    for model in (FanG, FanMA)
        @test_throws ArgumentError model(; area_A_m2=0)
        @test_throws ArgumentError model(; area_B_m2=NaN)
        @test_throws ArgumentError model(; reference_speed_rad_s=-1)
        @test_throws ArgumentError model(; speed_threshold_fraction=0)
        @test_throws ArgumentError model(; nominal_pressure_Pa=Inf)
        @test_throws ArgumentError model(; nominal_flow_m3_s=0)
        @test_throws ArgumentError model(; nominal_efficiency=0)
        @test_throws ArgumentError model(; nominal_efficiency=1.01)
        @test_throws ArgumentError model(; mechanical_power_spec=:power, nominal_power_W=100)
        @test_throws ArgumentError model(; mechanical_power_spec=:other)
        @test_throws ArgumentError model(; maximum_pressure_Pa=5300)
        @test_throws ArgumentError model(; maximum_flow_m3_s=0.1)
        @test_throws ArgumentError model(; maximum_flow_m3_s=2)
        @test_throws ArgumentError model(; diameter_ratio=-1)
        @test_throws ArgumentError model(; mechanical_orientation=:other)
        fan = model()
        gas = fan isa FanG
        fluid = gas ? fan.gas : fan.air
        @test length(NuriNetwork.port_domains(fan)) == (gas ? 6 : 8)
        @test NuriNetwork.component_internals(fan) == length(NuriNetwork.initial_internals(fan)) == 7
        @test NuriNetwork.with_domain_parameters(fan, (fluid,)).curve == fan.curve
        @test fan.curve.nominal_power_W ≈ 1620
        @test model(; mechanical_power_spec=:power, nominal_power_W=1700).curve.nominal_power_W == 1700
        curve = fan.curve
        reference = NuriNetwork.centrifugal_reference
        @test first(reference(curve, -0.5)) ≈ 6400
        @test first(reference(curve, 0.0)) ≈ 6400
        @test first(reference(curve, 1.0)) ≈ 5400
        @test last(reference(curve, 1.0)) ≈ 1620
        @test first(reference(curve, 2.0)) ≈ 0
        @test first(reference(curve, 2.5)) < 0
        speed = curve.reference_speed_rad_s
        q = curve.nominal_flow_m3_s
        affinity = NuriNetwork.centrifugal_affinity
        pressure, torque = affinity(curve, q, speed)
        enlarged = model(; diameter_ratio=1.2, mechanical_orientation=:negative).curve
        pressure_b, torque_b = affinity(enlarged, q * 1.2^3, -speed)
        @test pressure_b ≈ pressure * 1.2^2
        @test torque_b ≈ -torque * 1.2^5
        for mass in (-0.08, -0.001, 0.1, 0.22, 0.31), omega in (295.0, -130.0)
            z = if gas
                [1.2e5, 309.0, 1.25e5, 316.0, omega + 2, 2.0, mass, 32000.0, -34000.0,
                    443000.0, 316.0, 315.0, 310.0]
            else
                [1.2e5, 309.0, 0.01, 1.25e5, 316.0, 0.013, omega + 2, 2.0, mass, 4500.0, -5100.0,
                    mass * 0.01, 71000.0, 0.012, 310.0]
            end
            r, j = fan_equations(fan, z)
            b = gas ? 3 : 4
            rotor = gas ? 5 : 7
            volume = gas ? 1 / NuriNetwork.gas_density(fluid, z[end], z[1]) :
                NuriNetwork.moist_air_gas_constant(fluid, z[end-1]) * z[end] / z[1]
            @test r[1] == mass == -r[b]
            @test r[rotor] == -r[rotor+1]
            @test sign(r[rotor]) == sign(omega)
            @test r[rotor+3] ≈ r[2] + r[b+1] + (z[b] - z[1]) * volume * mass
            if !gas
                @test r[3] == -r[6] == mass * 0.01
            end
            @test all(isfinite, j)
            for i in eachindex(z)
                derivative = fan_difference(fan, z, i)
                scale = vec(maximum(abs, j; dims=2))
                tolerance = 2e-5 .* abs.(derivative) .+ 1e-7 .* scale
                @test all(abs.(derivative - j[:, i]) .<= tolerance)
            end
        end
    end
end
