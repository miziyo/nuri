# 502m 회전관 수두, 압력 미분, 회전 방향과 실린더의 작용·반작용을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function legacy_rotation_system(component, speed, pa, pb)
    view = LocalView([1, 2], 1:0, 1:0, 1:1, 1:0, 1:0)
    point = NetworkPoint([pa, pb], Float64[], [speed], 0.0)
    residual = zeros(2)
    jacobian = zeros(2, 2)
    evaluate!(residual, jacobian, component, view, point, nothing)
    return residual, jacobian
end

@testset "502m 회전관과 원심력" begin
    @test_throws ArgumentError RotatingPipeH(; area_m2=0)
    @test_throws ArgumentError RotatingPipeH(; radius_m=Inf)
    @test_throws ArgumentError RotatingPipeH(; discharge_coefficient=0)
    @test_throws ArgumentError RotatingPipeH(; critical_reynolds=-2)
    @test_throws ArgumentError CentrifugalForceH(; density_kg_m3=0)
    @test_throws ArgumentError CentrifugalForceH(; entry_radius_m=0.09)
    @test_throws ArgumentError CentrifugalForceH(; outer_radius_m=0.02)
    @test_throws ArgumentError CentrifugalForceH(; orientation=:bad)
    pipe = RotatingPipeH()
    @test NuriNetwork.with_domain_parameters(pipe, (pipe.fluid,)) == pipe
    for part in (pipe, CentrifugalForceH())
        @test length(NuriNetwork.port_domains(part)) == 2
        @test NuriNetwork.component_inputs(part) == 1
        @test !NuriNetwork.is_linear(part)
    end
    for speed in (0.0, 1.0, 200.0, 400.0, -670.0)
        force, slope = legacy_rotation_system(CentrifugalForceH(), speed, 0.0, 0.0)
        expected = π * 880 * speed^2 * (0.1^4 - 0.05^4 - 2 * 0.06^2 * (0.1^2 - 0.05^2)) / 4
        @test force ≈ [-expected, expected]
        @test all(iszero, slope)
        opposite = CentrifugalForceH(; orientation=:negative)
        @test force == -first(legacy_rotation_system(opposite, speed, 1.0, 2.0))
        @test force == first(legacy_rotation_system(CentrifugalForceH(), -speed, 2.0, 1.0))
        head = pipe.fluid.density_kg_m3 * (speed * pipe.radius_m)^2 / 2
        @test all(iszero, first(legacy_rotation_system(pipe, speed, 0.0, head)))
        for (pa, pb) in ((1e6, 3e6), (1e6, 1e6), (3e6, 1e6), (2e6, 2e6 + head))
            flow, jacobian = legacy_rotation_system(pipe, speed, pa, pb)
            @test flow[1] == -flow[2]
            @test flow[1] * (pa + head - pb) >= 0
            @test jacobian[1, :] == -jacobian[2, :]
            @test flow == first(legacy_rotation_system(pipe, -speed, pa, pb))
            for i in 1:2
                da = i == 1 ? 0.01 : 0.0
                db = i == 2 ? 0.01 : 0.0
                plus = first(legacy_rotation_system(pipe, speed, pa + da, pb + db))
                minus = first(legacy_rotation_system(pipe, speed, pa - da, pb - db))
                @test isapprox((plus - minus) / 0.02, jacobian[:, i]; rtol=1e-6)
            end
        end
    end
end
