# 506b 용적식 압축기의 공칭점, 에너지, 방향 진단과 야코비안.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, initial_internals, component_internals, port_domains,
    component_outputs!, compressor_performance

function pd_compressor_test_point(part, z)
    ports = length(port_domains(part))
    view = LocalView(collect(1:ports), (ports+1):length(z), 1:0, 1:0, 1:0, 1:0)
    return view, NetworkPoint(z, Float64[], Float64[], 0.0)
end

function pd_compressor_residual(part, z)
    view, point = pd_compressor_test_point(part, z)
    residual = zeros(length(z))
    jacobian = zeros(length(z), length(z))
    evaluate!(residual, jacobian, part, view, point, nothing)
    return residual, jacobian
end

function test_pd_compressor_jacobian(part, z)
    residual, jacobian = pd_compressor_residual(part, z)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    @test length(z) == length(port_domains(part)) + component_internals(part)
    ports = length(port_domains(part))
    @test residual[1] == -residual[ports÷2]
    @test residual[ports-1] == -residual[ports]
    for i in eachindex(z)
        # 작은 질량 유량을 미분할 때 수 MJ/kg 두 값의 차를 취한다. 두 간격으로 소거 오차를 줄인다.
        step = i == ports + 1 ? 2e-3 * abs(z[i]) : max(2e-6 * abs(z[i]), 1e-9)
        plus = copy(z)
        minus = copy(z)
        plus[i] += step
        minus[i] -= step
        numerical = (first(pd_compressor_residual(part, plus)) - first(pd_compressor_residual(part, minus))) / (2 * step)
        if i == ports + 1
            plus[i] = z[i] + 2 * step
            minus[i] = z[i] - 2 * step
            wide = (first(pd_compressor_residual(part, plus)) - first(pd_compressor_residual(part, minus))) / (4 * step)
            numerical = (4 * numerical - wide) / 3
        end
        scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 2e-5 .* abs.(numerical) .+ 2e-8 .* scale .+ 1e-10
        @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
    end
end

@testset "506b 용적식 압축기" begin
    map = (pressure_ratios=[1.1, 2.3, 4.0], speeds_rad_s=[80.0, 500.0],
        volumetric_table=[0.97 0.93; 0.9 0.85; 0.8 0.74], isentropic_table=[[0.91, 0.82], [0.81, 0.76], [0.74, 0.67]])
    coeffs = (0.030729310638355437, 0.030210059369549843, 0.025886160652592534)
    models = (PositiveDisplacementCompressorG, PositiveDisplacementCompressorMA, PositiveDisplacementCompressor2P)
    for (i, model) in enumerate(models)
        part = model()
        @test part.displacement_m3_rad ≈ 130e-6 / (2π)
        @test part.clearance ≈ 0.05 / (5^(1 / 1.2) - 1)
        @test model(; thermodynamic_model=:isentropic).clearance ≈ coeffs[i] rtol=1e-10
        @test model(; displacement_spec=:flow_speed).displacement_m3_rad > 0
        @test length(initial_internals(part)) == component_internals(part)
        @test all(isfinite, initial_internals(part))
        for invalid in ((; area_A_m2=0), (; area_B_m2=NaN), (; nominal_pressure_ratio=1),
                (; nominal_speed_rad_s=0), (; nominal_mass_flow_kg_s=-1), (; inlet_temperature_K=0),
                (; polytropic_exponent=1), (; isentropic_efficiency=0), (; mechanical_efficiency=1.1),
                (; displacement_spec=:volume), (; displacement_m3_rad=0), (; nominal_volumetric_efficiency=1.01),
                (; model=:invalid), (; thermodynamic_model=:steam), (; pressure_ratios=[1, 1]),
                merge(map, (; speeds_rad_s=[1.1, 1.1])), merge(map, (; volumetric_table=ones(2, 2))),
                merge(map, (; isentropic_table=[[1.0, 1.0]])), merge(map, (; volumetric_table=fill(1.1, 3, 2))))
            @test_throws ArgumentError model(; invalid...)
        end
        n = length(port_domains(part))
        z = [fill(101325.0, n); initial_internals(part)]
        z[n] = 0
        z[n-1] = 0
        view, point = pd_compressor_test_point(part, z)
        @test isnothing(component_outputs!(Float64[], part, view, point, nothing))
        z[n-1] = -50
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        compatible = model(; model=:simscape_r2026a)
        @test isnothing(component_outputs!(Float64[], compatible, view, point, nothing))
        z[n-1] = 0
        z[n÷2] = 0.9e5
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        if i == 3
            z[n+5] = 2.1e6
            @test_throws DomainError component_outputs!(Float64[], compatible, view, point, nothing)
        end
        _, _, power, torque = compressor_performance(part, 101325.0, 2.0, 0.0, 0.0, 0.88, 0.51, 4e5, 4.5e5)
        @test iszero(power)
        @test torque ≈ 1.687858494254383
        lookup = model(; map..., thermodynamic_model=:isentropic)
        mass, rise, _, work = compressor_performance(lookup, 101325.0, 1.7, 290.0, 0.005, 0.9, 0.65, 4e5, 4.5e5)
        @test mass ≈ 0.005 - 290 * 0.9125 * part.displacement_m3_rad / 0.9
        @test rise ≈ 50000 / 0.825
        @test (0.005 - mass) * rise ≈ work * 0.9 * 290
    end
    for options in ((;), (; thermodynamic_model=:isentropic), map, merge(map, (; thermodynamic_model=:isentropic)))
        test_pd_compressor_jacobian(PositiveDisplacementCompressorG(; options...),
            [108933, 317.81, 182431, 380.11, 300, 31, 0.0055, 2331, -2630, 509200, 380.14, 382.45, 318.45])
        test_pd_compressor_jacobian(PositiveDisplacementCompressorMA(; options...),
            [108933, 317.81, 0.0091, 182431, 380.11, 0.0064, 300, 31, 0.0055, 333, -693, 4.1e-5,
                81002, 0.0077, 318.45, 382.45, 361.57])
        test_pd_compressor_jacobian(PositiveDisplacementCompressor2P(; options...),
            [108933, 2.651e6, 182431, 2.774e6, 300, 31, 0.0024, 6300, -7200, 3.018e6, 2.662e6, 2.791e6, 2.728e6])
    end
end
