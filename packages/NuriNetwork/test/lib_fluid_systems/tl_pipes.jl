# 작업 501i Fluids Pipe (TL)의 매개변수, 분할 (길이, 추가 길이, 안쪽 마디, 열 포트 공유), 단면을 검증한다.

@testset "501i. Fluids 관 (TL)" begin
    @testset "1. 매개변수와 분할" begin
        @test_throws ArgumentError FluidsPipeTL(; segments=0)
        @test_throws ArgumentError FluidsPipeTL(; segments=1.5)
        @test_throws ArgumentError FluidsPipeTL(; geometry=:hexagon)
        @test_throws ArgumentError FluidsPipeTL(; diameter_m=-1)
        pipe = FluidsPipeTL(; segments=4, length_m=8, added_length_m=2, diameter_m=0.02)
        # 분할 하나는 길이 L/N, 추가 길이 L_add/N, 원 단면 S = π d²/4, D_h = d다.
        @test pipe.segments == 4
        @test pipe.segment.length_m == 2
        @test pipe.segment.added_length_m == 0.5
        @test pipe.segment.area_m2 ≈ π * 0.02^2 / 4
        @test pipe.segment.hydraulic_diameter_m == 0.02
        @test pipe.segment.shape_factor == 64
        # 직사각형 층류 계수는 Simscape 측정값 (α = 0.5 → 62.2)이다.
        rectangular = FluidsPipeTL(; geometry=:rectangular, width_m=0.02, height_m=0.01)
        @test rectangular.segment.shape_factor ≈ 62.2
        @test rectangular.segment.area_m2 ≈ 2e-4
        custom = FluidsPipeTL(; geometry=:custom, area_m2=1e-4, hydraulic_diameter_m=0.0113, shape_factor=70)
        @test custom.segment.area_m2 == 1e-4
        @test custom.segment.shape_factor == 70
    end

    @testset "2. 회로망에 분할 부품과 안쪽 마디를 더한다" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "pipe", FluidsPipeTL(; segments=3), "a", "b", "h")
        @test length(indices) == 3
        @test all(name -> name in network.name_set, ("pipe/1", "pipe/2", "pipe/3"))
        @test haskey(network.nodes, "pipe/s1")
        @test haskey(network.nodes, "pipe/s2")
        @test !haskey(network.nodes, "pipe/s3")
        # 같은 이름을 다시 쓰면 분할 이름 "pipe/1"이 겹친다.
        @test_throws ArgumentError add_component!(network, "pipe", FluidsPipeTL(), "c", "d", "h")
    end
end
