# 506c 해석식 및 표 압축기의 속도선, 서지 여유, 방향, 야코비안.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, initial_internals, component_internals, port_domains,
    component_outputs!, component_outputs, compressor_map_point, turbomachine_work

function compressor_map_test_point(part, z)
    ports = length(port_domains(part))
    view = LocalView(collect(1:ports), (ports+1):length(z), 1:0, 1:0, 1:component_outputs(part), 1:0)
    return view, NetworkPoint(z, Float64[], Float64[], 0.0)
end

function compressor_map_residual(part, z)
    view, point = compressor_map_test_point(part, z)
    residual = zeros(length(z))
    jacobian = zeros(length(z), length(z))
    evaluate!(residual, jacobian, part, view, point, nothing)
    return residual, jacobian
end

function test_compressor_map_jacobian(part, z)
    residual, jacobian = compressor_map_residual(part, z)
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
        numerical = (first(compressor_map_residual(part, plus)) - first(compressor_map_residual(part, minus))) / (2 * step)
        if i == ports + 1
            plus[i] = z[i] + 2 * step
            minus[i] = z[i] - 2 * step
            wide = (first(compressor_map_residual(part, plus)) - first(compressor_map_residual(part, minus))) / (4 * step)
            numerical = (4 * numerical - wide) / 3
        end
        scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 2e-5 .* abs.(numerical) .+ 2e-8 .* scale .+ 1e-10
        @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
    end
end

@testset "506c 기체·습공기·2상 유체 압축기" begin
    grid = (corrected_speeds_rad_s=[500, 1500], beta=[0, 0.2, 1], pressure_ratios=[1.2 1.5 2; 1.4 2.1 3],
        corrected_flows_kg_s=[0.21 0.18 0.15; 0.37 0.32 0.25], efficiencies=[0.8 0.85 0.75; 0.86 0.87 0.73])
    for (i, model) in enumerate((CompressorG, CompressorMA, Compressor2P))
        part = model()
        curve = part.curve
        @test component_outputs(part) == 0
        @test length(initial_internals(part)) == component_internals(part)
        @test all(isfinite, initial_internals(part))
        mass, efficiency, _ = compressor_map_point(curve, curve.speed_rad_s, curve.pressure_ratio)
        @test mass ≈ curve.flow_kg_s * (1.0001^2 + 0.03 * (1 - exp((1 - 1.0001^3.25) / (0.06 * sqrt(1.0001)))))
        @test curve.minimum_efficiency < efficiency <= curve.maximum_efficiency
        @test compressor_map_point(curve, 0.2 * curve.speed_rad_s, 2.0)[1] < 0
        @test compressor_map_point(model(; efficiency_spec=:constant).curve, 100.0, 1.0)[2] ≈ 0.8
        @test compressor_map_point(curve, curve.speed_rad_s, 1.0)[2] ≈ 0.5
        flow, change, power, torque = turbomachine_work(part, nothing, nothing, 101325.0,
            101325.0 * curve.pressure_ratio, curve.speed_rad_s, mass, 1.0, -50000.0)
        @test abs(flow) < 1e-12
        @test change ≈ -50000 / efficiency
        @test power ≈ change * mass
        @test torque ≈ -power / (curve.speed_rad_s * 0.9)
        tabulated = model(; grid...)
        @test component_outputs(tabulated) == 1
        f, eta, margin = compressor_map_point(tabulated.curve, 1000.0, 1.55)
        @test f ≈ 0.27
        @test eta ≈ 0.845
        @test margin ≈ 2.5 / 1.55 - 1
        @test compressor_map_point(tabulated.curve, 1000.0, 1.1)[1] ≈ 0.29
        compatible = model(; grid..., surge_line=:simscape_r2026a)
        @test compressor_map_point(compatible.curve, 1000.0, 1.55)[3] ≈ 1.8 / 1.55 - 1
        for invalid in ((; area_A_m2=0), (; area_B_m2=NaN), (; design_pressure_ratio=1),
                (; design_speed_rad_s=0), (; design_mass_flow_kg_s=-1), (; minimum_efficiency=0.99),
                (; peak_pressure_ratio=1), (; peak_mass_flow_kg_s=100), (; reference_temperature_K=0),
                (; efficiency_spec=:unknown), (; c=1), (; d=0.5), (; k=0), (; maximum_efficiency=1.1),
                (; mechanical_efficiency=0), (; reference_relative_humidity=-0.01),
                merge(grid, (; corrected_speeds_rad_s=[2, 1])), merge(grid, (; beta=[0, 1])),
                merge(grid, (; beta=[0, 0.2, 0.9])), merge(grid, (; pressure_ratios=ones(2, 3))),
                merge(grid, (; corrected_flows_kg_s=zeros(2, 3))), merge(grid, (; efficiencies=fill(1.01, 2, 3))),
                merge(grid, (; surge_line=:none)))
            @test_throws ArgumentError model(; invalid...)
        end
        n = length(port_domains(part))
        z = [fill(101325.0, n); initial_internals(part)]
        z[n] = 0
        z[n-1] = 1000
        z[n+1] = 0.1
        if i == 3
            z[4] = z[n+6]
        end
        view, point = compressor_map_test_point(part, z)
        @test isnothing(component_outputs!(Float64[], part, view, point, nothing))
        if i == 3
            for j in (n+5, n+6, 4)
                old = z[j]
                z[j] = 2.1e6
                @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
                z[j] = old
            end
        end
        z[n-1] = 0
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        z[n-1] = 1000
        z[n+1] = -0.1
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        z[n+1] = 0.1
        z[n÷2] = 90000
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        z[n÷2] = 101325
        view, point = compressor_map_test_point(tabulated, z)
        output = zeros(1)
        component_outputs!(output, tabulated, view, point, nothing)
        @test 1.0 < output[1] < 2.0
        z[n-1] = 2000
        @test_throws DomainError component_outputs!(output, tabulated, view, point, nothing)
        z[n-1] = 1000
        if i == 3
            z[n+6] = 2.8e6
            z[4] = 2.8e6
        end
        z[n÷2] = 4e5
        @test_throws DomainError component_outputs!(output, tabulated, view, point, nothing)
    end
    for options in ((;), (; efficiency_spec=:constant), grid)
        test_compressor_map_jacobian(CompressorG(; options...),
            [108933, 317.81, 182431, 380.11, 1080, 31, 14.55, 6.1e6, -7.7e6, 509200, 380.14, 382.45, 318.45])
        test_compressor_map_jacobian(CompressorMA(; options...),
            [108933, 317.81, 0.0091, 182431, 380.11, 0.0064, 1080, 31, 14.5, 1.1e6, -2e6,
                0.11, 81002, 0.0077, 318.45, 382.45])
        test_compressor_map_jacobian(Compressor2P(; options...),
            [108933, 2.651e6, 182431, 2.774e6, 1080, 31, 0.1524, 4.1e5, -4.5e5, 3.018e6, 2.662e6, 2.791e6])
    end
end
