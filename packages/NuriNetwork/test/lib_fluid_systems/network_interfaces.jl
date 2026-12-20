# 505a 다섯 경계의 부호, 압력 기준, 열 유량, 수증기 확산과 독립 중심 차분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function interface_residual(component, ports, internal_values; signals=Float64[])
    count = length(ports)
    z = Float64[ports; internal_values]
    size_z = length(z)
    view = LocalView(collect(1:count), (count + 1):size_z, 1:0, 1:length(signals), 1:0, 1:0)
    residual = zeros(size_z)
    jacobian = zeros(size_z, size_z)
    point = NetworkPoint(z, Float64[], signals, 0.0)
    evaluate!(residual, jacobian, component, view, point, nothing)
    return residual, jacobian, view, point
end

function interface_derivative_test(component, ports, values; signals=Float64[])
    residual, jacobian, view, point = interface_residual(component, ports, values; signals)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    count = length(ports)
    for k in eachindex(point.z)
        step = 1e-6 * max(abs(point.z[k]), 1e-3)
        plus = copy(point.z)
        minus = copy(point.z)
        plus[k] += step
        minus[k] -= step
        high = first(interface_residual(component, plus[1:count], plus[count+1:end]; signals))
        low = first(interface_residual(component, minus[1:count], minus[count+1:end]; signals))
        difference = (high - low) / (2 * step)
        scale = abs.(difference) .+ 1e-4 .* vec(maximum(abs, jacobian; dims=2))
        noise = 32 * eps(Float64) .* max.(abs.(high), abs.(low), 1.0) ./ step
        @test all(abs.(jacobian[:, k] - difference) .<= 2e-5 .* scale .+ noise)
    end
    return residual, view, point
end

@testset "505a 유체 계통 경계" begin
    for model in (Interface2PTL, Interface2PG, InterfaceGMA, Interface2PMA, InterfaceTLIL)
        @test_throws ArgumentError model(; area_m2=0.0)
        @test_throws ArgumentError model(; area_m2=Inf)
        @test_throws ArgumentError model(; area_m2=NaN)
        @test NuriNetwork.component_inputs(model()) == 0
        @test !NuriNetwork.is_linear(model())
    end
    @test_throws ArgumentError InterfaceTLIL(; domain=:bad)
    @test_throws ArgumentError InterfaceTLIL(; temperature_spec=:bad)
    @test_throws ArgumentError InterfaceTLIL(; temperature_K=-1.0)
    thermal = NuriNetwork.DEFAULT_THERMAL_LIQUID
    hydraulic = NuriNetwork.DEFAULT_HYDRAULIC_FLUID
    @test_throws ArgumentError NuriNetwork.with_domain_parameters(InterfaceTLIL(; temperature_K=1.0),
        (thermal, thermal, hydraulic))
    for domain in (:tl_h, :tl_il)
        component = InterfaceTLIL(; domain, temperature_spec=:controlled)
        @test NuriNetwork.component_inputs(component) == 1
        pressure = 203411.0
        offset = domain === :tl_h ? thermal.atmospheric_pressure_Pa : 0.0
        ratio = domain === :tl_h ? hydraulic.density_kg_m3 : 1.0
        for flow in (-0.045, 0.0, 0.045)
            ports = [pressure, 314.33, pressure - offset]
            values = [flow, -431.0, 313.47, 1.51e5]
            residual, view, point = interface_derivative_test(component, ports, values; signals=[313.33])
            @test residual[1] == flow
            @test residual[3] ≈ -flow / ratio
            @test residual[4] == 0
            for (actual, limited) in ((50.0, thermal.minimum_temperature_K), (1e4, thermal.maximum_temperature_K))
                low = first(interface_residual(component, ports, values; signals=[actual]))
                high = first(interface_residual(component, ports, values; signals=[limited]))
                @test low == high
            end
        end
    end
    for model in (Interface2PTL, Interface2PG, Interface2PMA)
        @test_throws ArgumentError model(; phase_check=:bad)
        component = model === Interface2PMA ? Interface2PMA(; humidity=0.01) : model()
        unchecked = model === Interface2PMA ? Interface2PMA(; phase_check=:none, humidity=0.01) : model(; phase_check=:none)
        pressure = 211321.0
        liquid, vapor = NuriNetwork.two_phase_saturation_energies(component.left, pressure)
        saturated = model === Interface2PTL ? liquid : vapor
        incorrect = (liquid + vapor) / 2
        valid = model === Interface2PTL ? 2.31e5 : 2.793e6
        temperature = model === Interface2PTL ? 319.13 : 441.55
        for flow in (-0.0041, 0.0, 0.0041)
            ports = [pressure, valid, pressure, temperature]
            values = [flow, -112.0, 113.0]
            if model === Interface2PMA
                push!(ports, 0.0081)
                push!(values, -1e-6)
            end
            residual, view, point = interface_derivative_test(component, ports, values)
            @test residual[1] == -residual[3] == flow
            @test residual[2] == values[2]
            @test residual[4] == values[3]
            @test residual[view.internals[1]] == 0.0
            @test component_outputs!(Float64[], component, view, point, nothing) === nothing
            point.z[2] = saturated
            @test component_outputs!(Float64[], component, view, point, nothing) === nothing
            point.z[2] = incorrect
            @test_throws DomainError component_outputs!(Float64[], component, view, point, nothing)
            @test component_outputs!(Float64[], unchecked, view, point, nothing) === nothing
        end
    end
    for model in (InterfaceGMA, Interface2PMA)
        @test_throws ArgumentError model(; humidity_spec=:other)
        @test_throws ArgumentError model(; humidity_input=1)
        @test_throws ArgumentError model(; humidity=-0.1)
        @test_throws ArgumentError model(; saturation_humidity=0.0)
        @test_throws ArgumentError model(; input_check=:bad)
        if model === InterfaceGMA
            warn = model(; humidity=1.25)
            _, _, view, point = interface_residual(warn, [2e5, 315.0, 2e5, 315.0, 0.01], [0.0, 0.0, 0.0, 0.0])
            @test_logs (:warn, r"humidity setting") component_outputs!(Float64[], warn, view, point, nothing)
        end
        settings = ((:relative_humidity, 0.4, 1.5), (:specific_humidity, 0.002, 0.5),
            (:mole_fraction, 0.003, 0.5), (:humidity_ratio, 0.004, 0.5),
            (:wet_bulb_temperature, 305.0, 335.0))
        for (spec, valid, invalid) in settings
            strict = model(; humidity_input=true, humidity_spec=spec, input_check=:error)
            limited = model(; humidity_input=true, humidity_spec=spec, input_check=:limit)
            ports = [2e5, model === InterfaceGMA ? 319.13 : 2.79e6, 2e5, 319.13, 0.003]
            values = [0.001, -1.0, 1.0, 0.0]
            _, _, view, point = interface_residual(strict, ports, values; signals=[valid])
            @test component_outputs!(Float64[], strict, view, point, nothing) === nothing
            point.u[1] = invalid
            @test_throws DomainError component_outputs!(Float64[], strict, view, point, nothing)
            @test component_outputs!(Float64[], limited, view, point, nothing) === nothing
            point.u[1] = -0.1
            @test_throws DomainError component_outputs!(Float64[], strict, view, point, nothing)
            if spec === :wet_bulb_temperature
                point.u[1] = 280.0
                @test_throws DomainError component_outputs!(Float64[], strict, view, point, nothing)
            end
        end
        component = model(; humidity_input=true, humidity_spec=:specific_humidity)
        @test NuriNetwork.component_inputs(component) == 1
        pressure = 212345.0
        temperature = model === InterfaceGMA ? 319.13 : 441.55
        energy = model === InterfaceGMA ? temperature : 2.793e6
        area = component.area_m2
        air = component.right
        conductance = air.vapor_diffusivity_m2_s * air.atmospheric_air_density_kg_m3 * sqrt(π * area) / 2
        for flow in (-0.0023, 0.0, 0.0023)
            ports = [pressure, energy, pressure, temperature, 0.0071]
            values = [flow, -521.0, 112.0, -flow * ports[5]]
            residual, view, point = interface_derivative_test(component, ports, values; signals=[ports[5]])
            @test residual[end] ≈ 0.0 atol=1e-16
            @test residual[5] == values[4]
            if flow == 0
                mixed = first(interface_residual(component, ports, values; signals=[0.012]))
                @test mixed[end] ≈ conductance * (0.012 - ports[5])
                @test mixed[view.internals[3]] == values[2] + values[3]
            end
        end
    end
end
