# 상태에 따라 바뀌는 숨은 제약: 일정한 각속도의 캠이 질량을 직접 민다. 일정한 입력 (`FixedInputs`)도 함께 본다.

using NuriODE: BDF

@testset "058g. 상태에 따라 바뀌는 숨은 제약" begin
    omega_rad_s = 3.0
    start_rad = 0.4
    mass_kg = 2.0
    stiffness_N_m = 50.0
    angles_rad = collect(range(0, 2pi; length=361)[1:360])
    # 정확한 답: y = 0.25 + 0.1 sin θ, θ = θ₀ + ω t. 힘은 m y″ + k (y − 0.1)이다.
    angle(t) = start_rad + omega_rad_s * t
    position(t) = 0.25 + 0.1 * sin(angle(t))
    velocity(t) = 0.1 * cos(angle(t)) * omega_rad_s
    force(t) = -mass_kg * 0.1 * sin(angle(t)) * omega_rad_s^2 + stiffness_N_m * (position(t) - 0.1)

    cam = CamAndFollowerABPB(; angles_rad, lengths_m=0.25 .+ 0.1 .* sin.(angles_rad))
    # 시작 속도는 표에서 읽은 기울기와 같아야 한다.
    function cam_mass_network(source; initial_velocity_m_s=NuriNetwork.cam_rate(cam, start_rad) * omega_rad_s)
        network = PhysicalNetwork()
        add_component!(network, "source", source, "shaft")
        add_component!(network, "angle", InitialRelativeAngleAB(; relative_angle_rad=start_rad), "ground", "shaft")
        add_component!(network, "cam", cam, "shaft", "end", "ground", "tip")
        add_component!(network, "force", ForceSensorPB(), "tip", "body")
        add_component!(network, "mass", MassPB(; mass_kg, initial_velocity_m_s), "body")
        add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m, rest_length_m=0.1), "ground", "body")
        add_component!(network, "motion", TranslationalMotionSensorPB(; reference=:absolute), "body")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        return system
    end

    method = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9)
    source = NuriNetwork.FixedInputs(ExternalAngularVelocitySourceAB(), [omega_rad_s])

    @testset "1. 캠이 미는 질량의 힘과 움직임" begin
        # 질량의 가속도는 v = Y′(θ) ω를 미분해야 나온다. 힘은 약 12 N이고, 표의 간격이 1도라 정확한 답과 약 2e-4배 다르다.
        result = simulate(cam_mass_network(source), method; t_end=4.0, n_steps=80)
        outputs = result.outputs["net"]
        @test maximum(abs, outputs[1, :] .- force.(result.t)) < 4e-3
        @test maximum(abs, outputs[2, :] .- velocity.(result.t)) < 3e-5
        @test maximum(abs, outputs[3, :] .- position.(result.t)) < 1e-5
    end

    @testset "2. 제약에 맞지 않는 시작값과 바뀌는 입력은 오류다" begin
        @test_throws "inconsistent dependent states" simulate(
            cam_mass_network(source; initial_velocity_m_s=0.0), method; t_end=0.1, n_steps=2)
        driven = cam_mass_network(ExternalAngularVelocitySourceAB())
        add_block!(driven, "speed", Constant(omega_rad_s))
        connect!(driven, ("speed", 1), ("net", 1))
        @test_throws "dependent states driven by inputs" simulate(driven, method; t_end=0.1, n_steps=2)
    end

    @testset "3. 일정한 입력의 매개변수" begin
        @test_throws ArgumentError NuriNetwork.FixedInputs(ExternalAngularVelocitySourceAB(), [1.0, 2.0])
        @test_throws ArgumentError NuriNetwork.FixedInputs(ExternalAngularVelocitySourceAB(), [NaN])
        @test_throws ArgumentError NuriNetwork.FixedInputs(Resistor(), Float64[])
        params = Dict{String, Any}("name" => "s", "type" => "external_angular_velocity_source_ab", "input_values" => [2.0])
        component = NuriNetwork.filtered_component_from_params(params)
        @test component isa NuriNetwork.FixedInputs
        @test NuriNetwork.component_inputs(component) == 0
        @test_throws ArgumentError NuriNetwork.filtered_component_from_params(merge(params, Dict("input_filter" => 1e-3)))
    end

    @testset "4. 크기가 다른 식의 오른쪽 영공간" begin
        # 감쇠 1e6과 약한 힘의 식이 함께 있어도 정해지지 않는 방향은 하나다 (마지막 열).
        matrix = [1.0 0.0 1.0 1.0 0.0; 1e6 -1e6 0.0 -1.0 0.0; 0.0 1.0 0.0 0.0 0.0; 0.0 0.0 4e-7 1e-7 0.0]
        basis = NuriNetwork.scaled_right_null_space(matrix)
        @test size(basis, 2) == 1
        @test abs(basis[5, 1]) ≈ 1.0
        @test maximum(abs, matrix * basis) < 1e-9
    end
end
