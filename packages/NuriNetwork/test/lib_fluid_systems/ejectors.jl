# 506d 이젝터의 질식, 충격파, 면적 한계, 수지와 잔차 편미분.
using NuriNetwork: LocalView, NetworkPoint, component_outputs!, port_domains, initial_internals,
    component_internals, evaluate!, ejector_state, ejector_flux, diffuser_recovery

function ejector_point(c, z)
    n = length(port_domains(c))
    return LocalView(collect(1:n), (n+1):length(z), 1:0, 1:0, 1:0, 1:0), NetworkPoint(z, Float64[], Float64[], 0.0)
end

function ejector_residual(c, z)
    view, point = ejector_point(c, z)
    jacobian = zeros(length(z), length(z))
    residual = zeros(length(z))
    evaluate!(residual, jacobian, c, view, point, nothing)
    return residual, jacobian
end

function test_ejector_jacobian(c, z)
    f, jacobian = ejector_residual(c, z)
    @test all(isfinite, f)
    @test all(isfinite, jacobian)
    @test length(z) == length(port_domains(c)) + component_internals(c)
    stride = c isa EjectorMA ? 3 : 2
    n = 3 * stride
    @test sum(f[1:stride:n]) ≈ f[n+2] atol=1e-12
    @test sum(f[2:stride:n]) ≈ f[n+n+1] atol=1e-9
    if stride == 3
        @test sum(f[3:stride:n]) ≈ f[n+n+2] atol=1e-12
    end
    for i in eachindex(z)
        step = max(2e-6 * abs(z[i]), 1e-8)
        plus = copy(z)
        minus = copy(z)
        plus[i] += step
        minus[i] -= step
        numerical = (first(ejector_residual(c, plus)) - first(ejector_residual(c, minus))) / (2 * step)
        scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 2e-5 .* abs.(numerical) .+ 2e-8 .* scale .+ 1e-10
        @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
    end
end

@testset "506d 기체·습공기 이젝터" begin
    gamma = 1000 / 713
    critical = (2 / (gamma + 1))^(gamma / (gamma - 1))
    sonic = sqrt(gamma * (2 / (gamma + 1))^((gamma + 1) / (gamma - 1)))
    @test ejector_flux(critical, 287 / 1000) ≈ sonic
    @test ejector_flux(critical - 0.01, 287 / 1000) < sonic
    @test ejector_flux(critical + 0.01, 287 / 1000) < sonic
    @test diffuser_recovery(0.0, gamma) ≈ 1
    @test diffuser_recovery(1.0, gamma) ≈ 1 / critical
    @test diffuser_recovery(1.0 + 1e-9, gamma) ≈ 1 / critical
    shock = 1 + 2 * gamma * 3 / (gamma + 1)
    downstream = (1 + (gamma - 1) * 3 / (gamma + 1)) / shock
    @test diffuser_recovery(4.0, gamma) ≈ shock * (1 + (gamma - 1) * downstream / 2)^(gamma / (gamma - 1))
    g = EjectorG()
    state = ejector_state(g, 6e5, 340.0, 0, 1.1e5, 1e5, 310.0, 0, critical, gamma)
    @test state.gamma ≈ gamma
    @test state.primary ≈ 60 * sqrt(0.95 / (287 * 340)) * sonic
    @test state.secondary ≈ 50 * sqrt(0.85 / (287 * 310)) * sonic
    @test state.required ≈ critical
    @test state.mach_squared > 1
    @test state.opening ≈ 5
    sub = ejector_state(g, 1.5e5, 340.0, 0, 0.9e5, 1e5, 310.0, 0, critical, gamma)
    @test sub.mach_squared < 1
    @test sub.required > critical
    for model in (EjectorG, EjectorMA)
        for invalid in ((; throat_area_m2=0), (; area_A_m2=NaN), (; area_S_m2=-1), (; area_B_m2=0),
                (; chamber_ratio=2), (; nozzle_ratio=0.9), (; minimum_secondary_ratio=0),
                (; expansion_efficiency=1.1), (; primary_efficiency=0), (; secondary_efficiency=-1),
                (; mixing_efficiency=Inf))
            @test_throws ArgumentError model(; invalid...)
        end
        c = model()
        @test length(initial_internals(c)) == component_internals(c)
        @test all(isfinite, initial_internals(c))
        ports = c isa EjectorMA ? [6e5, 340, 0.004, 1.1e5, 326, 0.006, 1e5, 310, 0.011] :
            [6e5, 340, 1.1e5, 326, 1e5, 310]
        z = [ports; initial_internals(c)]
        view, point = ejector_point(c, z)
        @test isnothing(component_outputs!(Float64[], c, view, point, nothing))
        z[1] = 1e5
        @test_throws DomainError component_outputs!(Float64[], c, view, point, nothing)
        z[1] = 1e7
        @test_throws DomainError component_outputs!(Float64[], c, view, point, nothing)
        z[1] = 6e5
        z[end-1] = 1.01
        @test_throws DomainError component_outputs!(Float64[], c, view, point, nothing)
    end
    for (p, r) in ((6e5, 0.51), (2.2e6, 0.62), (1.55e5, 0.78))
        test_ejector_jacobian(g, [p, 340.12, 1.375e5, 329.05, 1e5, 310.34, 0.128, -0.234, 0.106,
            59000, -105777, 46600, 452000, 325.13, 326.91, 324.78, r, 1.4])
        test_ejector_jacobian(EjectorMA(), [p, 340.12, 0.0041, 1.375e5, 329.05, 0.0072, 1e5, 310.34,
            0.0111, 0.128, -0.234, 0.106, 8650, -12222, 3930, 0.00051, -0.00167, 0.00116, 53200,
            0.00731, 325.13, 326.91, 324.78, r, 1.399])
    end
end
