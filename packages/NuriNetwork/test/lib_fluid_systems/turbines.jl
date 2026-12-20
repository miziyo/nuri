# 506a 터빈의 보정 유량, 동력, 역류 진단, 보간 및 도함수.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, initial_internals, component_internals, port_domains,
    component_outputs!, component_inputs, turbine_performance, turbomachine_work

function turbine_test_point(part, z)
    ports = length(port_domains(part))
    view = LocalView(collect(1:ports), (ports+1):length(z), 1:0, 1:0, 1:0, 1:0)
    return view, NetworkPoint(z, Float64[], Float64[], 0.0)
end

function turbine_residual(part, z)
    view, point = turbine_test_point(part, z)
    residual = zeros(length(z))
    jacobian = zeros(length(z), length(z))
    evaluate!(residual, jacobian, part, view, point, nothing)
    return residual, jacobian
end

function test_turbine_jacobian(part, z)
    residual, jacobian = turbine_residual(part, z)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    @test length(z) == length(port_domains(part)) + component_internals(part)
    ports = length(port_domains(part))
    @test residual[1] == -residual[ports÷2]
    @test residual[ports-1] == -residual[ports]
    for i in eachindex(z)
        step = max(2e-6 * abs(z[i]), 1e-9)
        plus = copy(z)
        minus = copy(z)
        plus[i] += step
        minus[i] -= step
        numerical = (first(turbine_residual(part, plus)) - first(turbine_residual(part, minus))) / (2 * step)
        scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 2e-5 .* abs.(numerical) .+ 2e-8 .* scale .+ 1e-10
        @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
    end
end

@testset "506a 기체·습공기·2상 유체 터빈" begin
    map = (flow_ratios=[1.25, 1.5, 1.8], flows_kg_s=[30.0, 34.0, 40.0],
        efficiency_ratios=[1.1, 1.3, 1.55], efficiencies=[0.52, 0.62, 0.75])
    for model in (TurbineG, TurbineMA, Turbine2P)
        part = model()
        @test length(initial_internals(part)) == component_internals(part)
        @test all(isfinite, initial_internals(part))
        @test component_inputs(part) == 0
        @test component_inputs(model(; variable_nozzle=true)) == 1
        for invalid in ((; area_A_m2=0), (; area_B_m2=NaN), (; nominal_pressure_ratio=1),
                (; nominal_mass_flow_kg_s=Inf), (; reference_temperature_K=0), (; reference_pressure_Pa=-1),
                (; efficiency=0), (; efficiency=1.1), (; mechanical_efficiency=-1), (; mechanical_efficiency=2),
                (; minimum_opening=0.5, maximum_opening=0.5), (; variable_nozzle=3), (; model=:invalid),
                (; flow_ratios=[1.2, 2.5]), merge(map, (; flow_ratios=[1.1, 1.1, 1.2])),
                merge(map, (; efficiencies=[1.0, 1.2, 0.9])), merge(map, (; flows_kg_s=[0.1, 0, 0.6])))
            @test_throws ArgumentError model(; invalid...)
        end
        mass, eta = turbine_performance(part.curve, 2.0)
        @test eta == 0.8
        @test mass ≈ part.curve.mass_flow_kg_s / (1 + (0.001 / 0.75)^2)^0.25
        @test first(turbine_performance(part.curve, 1.0)) == 0
        @test first(turbine_performance(part.curve, 0.9)) < 0
        tab = model(; map...)
        for (r, m, e) in ((1.0, 0.0, 0.52), (1.25, 30.0, 0.595), (1.5, 34.0, 0.724),
                (1.8, 40.0, 0.75), (2.1, 46.0, 0.75), (0.8, -30.0, 0.598), (0.9, -15.0, 0.5265))
            corrected, efficiency = turbine_performance(tab.curve, r)
            @test corrected ≈ m
            @test efficiency ≈ e
        end
        ports = length(port_domains(part))
        z = [zeros(ports); initial_internals(part)]
        view, point = turbine_test_point(part, z)
        z[ports-1] = 100.0
        z[ports+1] = -0.1
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        compatible = model(; model=:simscape_r2026a)
        @test isnothing(component_outputs!(Float64[], compatible, view, point, nothing))
        z[ports+1] = 0.1
        z[ports-1] = 0.0
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        z[ports-1] = -2
        @test_throws DomainError component_outputs!(Float64[], part, view, point, nothing)
        _, drop, power, torque = turbomachine_work(part, view, point, 2e5, 1e5, 1000.0, 0.5, 1.0, 4e4)
        @test drop == 32000
        @test power == 16000
        @test -torque * 1000 ≈ 0.9power rtol=1e-8
    end
    @test_throws ArgumentError TurbineMA(; reference_relative_humidity=1.1)
    for options in ((;), map)
        test_turbine_jacobian(TurbineG(; options...),
            [179614, 487.33, 109923, 436.42, 407, 32, 33, 1.8e7, -1.6e7, 550600, 421.53, 430.43, 490.87])
        test_turbine_jacobian(TurbineMA(; options..., reference_relative_humidity=0.4),
            [179614, 487.33, 0.009, 109923, 436.42, 0.007, 407, 32, 33, 7e6, -5e6, 0.285, 177000, 0.008, 490.87, 422.43])
        test_turbine_jacobian(Turbine2P(; options...),
            [179614, 2.75e6, 109923, 2.64e6, 407, 32, 0.43, 1.3e6, -1.1e6, 2.88e6, 2.74e6, 2.612e6])
    end
end
