# 503j 주 통로와 전이 홈의 면적, 주기성 및 압력 미분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function plate_equations(c, angle, pa, pb)
    view = LocalView([1, 2], 1:0, 1:0, 1:1, 1:0, 1:0)
    point = NetworkPoint([pa, pb], Float64[], [angle], 0.0)
    r = zeros(2)
    j = zeros(2, 2)
    evaluate!(r, j, c, view, point, nothing)
    return r, j
end

@testset "503j 밸브판 유동 면적" begin
    area = NuriNetwork.plate_orifice_area
    @test_throws ArgumentError ValvePlateOrificeIL(; smoothing_factor=1.2)
    @test_throws ArgumentError PortingPlateVariableOrificeH(; transition_angle_rad=0.02)
    @test_throws ArgumentError PortingPlateVariableOrificeH(; transition_area_m2=-1e-6)
    for model in (ValvePlateOrificeIL, PortingPlateVariableOrificeH)
        @test_throws ArgumentError model(; pitch_radius_m=0)
        @test_throws ArgumentError model(; orifice_diameter_m=0.1)
        @test_throws ArgumentError model(; pressure_angle_rad=0.02)
        @test_throws ArgumentError model(; pressure_angle_rad=π)
        @test_throws ArgumentError model(; phase_angle_rad=Inf)
        @test_throws ArgumentError model(; leakage_area_m2=0)
        @test_throws ArgumentError model(; discharge_coefficient=-1)
        @test_throws ArgumentError model(; critical_reynolds=NaN)
        c = model()
        @test NuriNetwork.component_inputs(c) == 1
        @test length(NuriNetwork.port_domains(c)) == 2
        @test NuriNetwork.with_domain_parameters(c, (c.fluid,)) == c
        @test area(c, π / 2) ≈ π * c.radius_m^2 + c.leakage_area_m2
        @test area(c, 4.1) == c.leakage_area_m2
        @test area(c, -0.2) == c.leakage_area_m2
        shifted = model(; phase_angle_rad=0.013)
        for angle in (0.005, 0.035, 0.065, 0.112, 1.4, 3.08, 4.0)
            @test isapprox(area(shifted, angle - 0.013 + 6π), area(c, angle); rtol=1e-10)
            for (a, b) in ((1e6, 3e6), (2e6, 2e6 + 4), (4e6, 1.3e6))
                r, j = plate_equations(c, angle, a, b)
                @test r[1] == -r[2]
                @test sign(r[1]) == sign(a - b)
                @test j[1, 1] > 0
                @test j[1, 2] < 0
                @test j[1, :] == -j[2, :]
                step = abs(a - b) < 10 ? 0.0009765625 : 1.0
                high = first(plate_equations(c, angle, a + step, b))
                low = first(plate_equations(c, angle, a - step, b))
                @test isapprox((high - low) / (2 * step), j[:, 1]; rtol=1e-6)
                high = first(plate_equations(c, angle, a, b + step))
                low = first(plate_equations(c, angle, a, b - step))
                @test isapprox((high - low) / (2 * step), j[:, 2]; rtol=1e-6)
            end
        end
    end
    il = ValvePlateOrificeIL()
    half = asin(il.radius_m / il.pitch_radius_m)
    angles = range(il.pressure_angle_rad - half, il.pressure_angle_rad + half; length=129)
    opening = [area(il, angle) for angle in angles]
    closing = [area(il, angle) for angle in range(π - 2 * half, π; length=129)]
    @test issorted(opening)
    @test issorted(closing; rev=true)
    @test opening ≈ reverse(closing) rtol=1e-11
    hydraulic = PortingPlateVariableOrificeH()
    @test area(hydraulic, 0.005) ≈ hydraulic.leakage_area_m2 + hydraulic.transition_area_m2 / 2
    @test area(hydraulic, 0.11) ≈ hydraulic.leakage_area_m2 + π * hydraulic.radius_m^2 + hydraulic.transition_area_m2
    @test area(hydraulic, 0.115) ≈ hydraulic.leakage_area_m2 + π * hydraulic.radius_m^2 + hydraulic.transition_area_m2 / 2
end
