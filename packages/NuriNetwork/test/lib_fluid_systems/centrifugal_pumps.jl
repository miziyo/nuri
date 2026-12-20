# 503d 공칭점, 접선, 직경·회전수 상사 법칙과 보존식의 선형화를 따로 확인한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function centrifugal_equations(pump, z)
    n = length(z)
    k = pump isa CentrifugalPumpIL ? 4 : 6
    view = LocalView(collect(1:k), (k+1):n, 1:0, 1:0, 1:0, 1:0)
    r = zeros(n)
    j = zeros(n, n)
    evaluate!(r, j, pump, view, NetworkPoint(z, Float64[], Float64[], 0.0), nothing)
    return r, j
end

function centrifugal_difference(pump, z)
    diff = zeros(length(z), length(z))
    for k in eachindex(z)
        plus = copy(z)
        minus = copy(z)
        # 역회전 양정의 속도 미분은 1e-5 Pa·s/rad 정도다. 두 압력의 차에서
        # 반올림으로 사라지지 않도록 축과 하우징에 같은 상대 속도 척도를 쓴다.
        rotor = pump isa CentrifugalPumpIL ? 3 : 5
        h = k in (rotor, rotor+1) ? 1e-5 * max(1.0, abs(z[rotor] - z[rotor+1])) :
            1e-6 * max(1.0, abs(z[k]))
        plus[k] += h
        minus[k] -= h
        diff[:, k] .= (first(centrifugal_equations(pump, plus)) - first(centrifugal_equations(pump, minus))) / (2h)
    end
    return diff
end

@testset "503d 등온 액체와 열액체 원심 펌프" begin
    @test_throws ArgumentError CentrifugalPumpTL(; area_m2=0)
    for model in (CentrifugalPumpIL, CentrifugalPumpTL)
        @test_throws ArgumentError model(; nominal_flow_m3_s=NaN)
        @test_throws ArgumentError model(; nominal_head_m=-1)
        @test_throws ArgumentError model(; nominal_power_W=0)
        @test_throws ArgumentError model(; maximum_head_m=40)
        @test_throws ArgumentError model(; maximum_flow_m3_s=0.00075)
        @test_throws ArgumentError model(; maximum_flow_m3_s=0.0023)
        @test_throws ArgumentError model(; reference_speed_rad_s=Inf)
        @test_throws ArgumentError model(; speed_threshold_fraction=0.0)
        @test_throws ArgumentError model(; diameter_ratio=0)
        @test_throws ArgumentError model(; mechanical_orientation=:unknown)
        pump = model()
        c = pump.curve
        tl = pump isa CentrifugalPumpTL
        @test length(NuriNetwork.port_domains(pump)) == (tl ? 6 : 4)
        @test NuriNetwork.component_internals(pump) == (tl ? 6 : 1)
        @test all(isfinite, NuriNetwork.initial_internals(pump))
        @test NuriNetwork.initial_internals(pump)[1] > 0
        reference = NuriNetwork.centrifugal_reference
        performance = NuriNetwork.centrifugal_performance
        xmax = c.maximum_flow_m3_s / c.nominal_flow_m3_s
        @test reference(c, 0.0) == (60.0, 637.5)
        @test reference(c, -0.01) == reference(c, 0.0)
        @test reference(c, 1.0) == (40.0, 850.0)
        @test first(reference(c, xmax)) ≈ 0 atol=1e-12
        @test first(reference(c, xmax + 0.1)) < 0
        @test last(reference(c, xmax + 0.1)) ≈ last(reference(c, xmax))
        q = range(0, xmax; length=65)
        heads = [first(reference(c, x)) for x in q]
        @test maximum(diff(heads)) < 0
        for x in q
            head, power = reference(c, x)
            efficiency = x * head / power * c.nominal_power_W / c.nominal_head_m
            width = x <= 1 ? 1.0 : xmax - 1
            @test efficiency ≈ 1 - ((x - 1) / width)^2 atol=2e-14
        end
        for x in (0.0, 1.0, xmax)
            h = 1e-6
            left = (first(reference(c, x)) - first(reference(c, x - h))) / h
            right = (first(reference(c, x + h)) - first(reference(c, x))) / h
            @test left ≈ right atol=1e-4
        end
        # 같은 기준 유량에서는 압력 상승이 직경의 제곱, 토크는 다섯제곱에 비례한다.
        scale = 1.23
        larger = model(; diameter_ratio=scale)
        reversed = model(; mechanical_orientation=:negative)
        for flow in (-0.05, 0.0, 0.4, 0.96, 1.51), speed in (0.0, 150.0, -120.0)
            pressure, torque = performance(c, 990.0, flow, speed)
            other, moment = performance(larger.curve, 990.0, flow * scale^3, speed)
            @test other ≈ pressure * scale^2 atol=1e-9
            @test moment ≈ torque * scale^5 atol=1e-12
            @test performance(reversed.curve, 990.0, flow, -speed) == (pressure, -torque)
            @test torque * speed >= 0
        end
        for speed in (-118.0, 170.0), flow in (-0.08, 0.42, 0.9, 1.6)
            z = tl ? [3.1e6, 310.2, 3.42e6, 316.1, speed + 10, 10.0, flow, 42000.0, -42500.0,
                1.7e5, 311.2, 313.8] : [3.1e6, 3.42e6, speed + 10, 10.0, flow]
            residual, jacobian = centrifugal_equations(pump, z)
            index = tl ? 5 : 3
            @test residual[1] == flow == -residual[tl ? 3 : 2]
            @test residual[index] == -residual[index+1]
            @test residual[index] * speed >= 0
            @test all(isfinite, jacobian)
            if tl
                density = NuriNetwork.tl_density(pump.fluid, z[11], z[1]).value
                @test residual[8] ≈ z[8] + z[9] + flow * (z[3] - z[1]) / density
            end
            numerical = centrifugal_difference(pump, z)
            tolerance = 1e-5 .* abs.(numerical) .+ 1e-7 .* maximum(abs, numerical; dims=2)
            @test isempty(findall(abs.(numerical - jacobian) .> tolerance))
        end
    end
end
