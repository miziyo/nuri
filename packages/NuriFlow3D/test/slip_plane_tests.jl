# 전용 경로와 기존 뷰 경로의 유령 칸, 모서리, 내부 및 격자 밖 여유 공간을 모두 비교한다.
using Test
using NuriFlow3D

@testset "속도 경계면 전체 배열 비교" begin
    wall = VelocityBC((0.25, -0.5, 0.75))
    for layers in (1, 4), axis in 1:3, side in (:lower, :upper)
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.1, (7, 5, layers))
        shape = (NuriFlow3D.array_size(grid)..., 3)
        for condition in (SlipBC(), wall, OutflowBC())
            for apply in (NuriFlow3D.apply_side!, NuriFlow3D.apply_tangential_side!)
                for extra in ((0, 0, 0, 0), (2, 1, 0, 0), (0, 0, 1, 1))
                    dims = shape .+ extra
                    field = reshape(collect(1.0:prod(dims)), dims)
                    reference = copy(field)
                    apply(view(reference, :, :, :, :), grid, condition, axis, side, 0.0)
                    apply(field, grid, condition, axis, side, 0.0)
                    @test isequal(field, reference)
                    if apply === NuriFlow3D.apply_tangential_side!
                        initial = reshape(1.0:prod(dims), dims)
                        @test selectdim(field, 4, axis) == selectdim(initial, 4, axis)
                    end
                    if all(iszero, extra)
                        storage = fill(-1.0, 2 * dims[1], dims[2:end]...)
                        strided = view(storage, 1:2:size(storage, 1), :, :, :)
                        strided .= reshape(1.0:prod(dims), dims)
                        apply(strided, grid, condition, axis, side, 0.0)
                        @test isequal(strided, reference)
                        @test all(==(-1.0), view(storage, 2:2:size(storage, 1), :, :, :))
                    end
                end
            end
        end
    end
end

@testset "대칭 평면 전용 경로의 선택" begin
    grid = StaggeredGrid((0.0, 0.0, 0.0), 0.1, (7, 5, 1))
    shape = (NuriFlow3D.array_size(grid)..., 3)
    field = zeros(shape)
    @test NuriFlow3D.can_use_slip_plane(field, grid, SlipBC(), 3)
    @test !NuriFlow3D.can_use_slip_plane(field, grid, SlipBC(), 1)
    @test !NuriFlow3D.can_use_slip_plane(field, grid, OutflowBC(), 3)
    padded = zeros(shape .+ (1, 0, 0, 0))
    @test !NuriFlow3D.can_use_slip_plane(padded, grid, SlipBC(), 3)
    @test !NuriFlow3D.can_use_slip_plane(view(field, :, :, :, :), grid, SlipBC(), 3)
end
