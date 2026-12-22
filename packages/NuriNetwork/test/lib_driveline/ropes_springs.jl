# 작업 202b: Driveline 케이블, 로프 드럼, 공기 스프링, 충격 흡수기의 포트, 모드, 힘 식을 검증한다.

@testset "202b Driveline 케이블·로프 드럼·공기 스프링·충격 흡수기" begin
    @testset "1. 포트와 상태" begin
        translational = (MechanicalTranslational, MechanicalTranslational)
        @test port_domains(Cable()) == translational
        @test component_guards(Cable()) == 1
        @test initial_mode(Cable(; initial_elongation_m=0.01)) == 1
        @test initial_mode(Cable(; initial_elongation_m=-0.01)) == 0
        @test composite_port_domains(RopeDrum()) == (MechanicalRotational, MechanicalTranslational, MechanicalTranslational)
        @test length(composite_parts(RopeDrum())) == 1
        @test length(composite_parts(RopeDrum(; inertia=true))) == 2
        @test component_internals(composite_parts(RopeDrum())[1][2]) == 2
        @test port_domains(AirSpring()) == translational
        @test composite_port_domains(ShockAbsorber()) == translational
        @test length(composite_parts(ShockAbsorber())) == 2
        @test length(composite_parts(ShockAbsorber(; hard_stop=true))) == 3
        @test composite_parts(ShockAbsorber(; coulomb_force_N=5))[2][1] == "friction"
    end

    @testset "2. 장력과 공기 스프링 힘" begin
        # 팽팽: T = k x + c ẋ. 미는 쪽 (k x + c ẋ < 0)과 느슨은 0.
        @test cable_tension(100.0, 2.0, 0.1, 1.0, true) == (12.0, 2.0)
        @test cable_tension(100.0, 2.0, 0.1, -10.0, true) == (0.0, 0.0)
        @test cable_tension(100.0, 2.0, 0.1, 1.0, false) == (0.0, 0.0)
        spring = AirSpring()
        # MATLAB 탐침 (2026-12-22): h = 10 cm, v = ±0.01 m/s에서 f = −1569.5, −1641.3 N. h = 11 cm는 표 값.
        @test air_spring_force(spring, 0.1, 0.01) ≈ -1569.5 atol = 0.1
        @test air_spring_force(spring, 0.1, -0.01) ≈ -1641.3 atol = 0.1
        @test air_spring_force(spring, 0.11, 0.01) ≈ -1470.0 atol = 1e-9
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError Cable(; stiffness_N_m=0)
        @test_throws ArgumentError Cable(; damping_N_s_m=-1)
        @test_throws ArgumentError RopeDrum(; radius_m=0)
        @test_throws ArgumentError RopeDrum(; windup=:left)
        @test_throws ArgumentError AirSpring(; damping_N_s_m=[-1, 0, 0, 0, 0, 0])
        @test_throws ArgumentError AirSpring(; load_N=[1, 2])
        @test_throws ArgumentError ShockAbsorber(; damping_N_s_m=-1)
    end
end
