# 불규칙한 진동 시험: 세기의 적분, 되풀이의 분포, 진동수 적분과의 비교, NAFEMS 5R, 요소 수렴, 케이스 파일.
module RandomTest

using Test
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D
using NuriSolid3D: stress_density_at, sample_random_stress, random_sampler, rms_displacements, rms_stress, peak_stress, spectrum_quadrature,
                   vibration_at, vibrations_at_point, solved_problem

const EXAMPLE = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step")
const NOWHERE = (0.0, 0.0, 0.0)

# 씨앗이 정해진 고른 난수 (0, 1). 어느 버전의 Julia에서도 같은 수가 나온다.
function next_uniform!(state::Ref{UInt64})
    state[] = state[] * 0x5851f42d4c957f2d + 0x14057b7ef767814f
    return ((state[] >> 11) + 0.5) / 2.0^53
end

# 네 점 방법의 rainflow (ASTM E1049와 같은 되풀이): 크기 (진폭)의 목록. 끝에 남은 것은 반 되풀이로 세지 않고 이어 붙여 다시 센다.
function rainflow_amplitudes(signal)
    turning = [signal[k] for k in 2:(length(signal) - 1) if (signal[k] - signal[k - 1]) * (signal[k + 1] - signal[k]) < 0]
    amplitudes = Float64[]
    function count!(values)
        stack = Float64[]
        for value in values
            push!(stack, value)
            while length(stack) >= 4
                a, b, c, d = stack[(end - 3):end]
                if min(a, d) <= min(b, c) && max(b, c) <= max(a, d)
                    push!(amplitudes, abs(b - c) / 2)
                    deleteat!(stack, (length(stack) - 2):(length(stack) - 1))
                else
                    break
                end
            end
        end
        return stack
    end
    rest = count!(turning)
    count!([rest; rest])
    return amplitudes
end

@testset "가속도의 세기" begin
    spectrum = AccelerationSpectrum([10.0, 40.0, 500.0], [0.015, 0.015, 0.00015])
    @test NuriSolid3D.density_at(spectrum, 20.0) ≈ 0.015
    @test NuriSolid3D.density_at(spectrum, 500.0) ≈ 0.00015
    @test NuriSolid3D.density_at(spectrum, sqrt(40 * 500)) ≈ sqrt(0.015 * 0.00015)
    @test NuriSolid3D.density_at(spectrum, 9.0) == 0
    # MIL-STD-810의 고속도로 트럭 (세로)은 1.04 g이다.
    @test rms_acceleration(spectrum) ≈ 1.04 rtol = 0.005
    # 기울기가 −1이면 적분이 로그가 된다.
    @test rms_acceleration(AccelerationSpectrum([1.0, 10.0], [2.0, 0.2])) ≈ sqrt(2 * log(10))
    # 공진이 있어도 구간을 나눈 적분은 세기의 적분과 같다.
    _, weights = spectrum_quadrature(spectrum, [35.0, 200.0], 0.02)
    @test sum(weights) ≈ rms_acceleration(spectrum)^2 rtol = 1e-6
    @test_throws ArgumentError AccelerationSpectrum([10.0], [1.0])
    @test_throws ArgumentError AccelerationSpectrum([10.0, 10.0], [1.0, 1.0])
    @test_throws ArgumentError AccelerationSpectrum([10.0, 20.0], [1.0, 0.0])
end

@testset "기울기에 따라 피로에 더 나쁜 자리가 바뀐다" begin
    # 한 진동수로 흔들리는 두 자리: 응력은 작고 빠른 자리 (10 MPa, 1000 Hz), 크고 느린 자리 (20 MPa, 10 Hz).
    fast, slow = [NuriSolid3D.SpectralMoments((rms_pa^2 * frequency_hz^n for n in (0, 1, 2, 4))...) for (rms_pa, frequency_hz) in ((10e6, 1000.0), (20e6, 10.0))]
    @test NuriSolid3D.harmful_stress(fast) > NuriSolid3D.harmful_stress(slow)
    @test NuriSolid3D.harmful_stress(fast; slope=9) < NuriSolid3D.harmful_stress(slow; slope=9)
end

@testset "되풀이의 분포: 지어낸 신호에서 센 값과 비교" begin
    # 스펙트럼마다 손상 (크기⁵의 합)을 시간 신호에서 세어 견준다. 단위는 1σ다.
    for (bands, tolerance) in (([(10.0, 60.0, 1.0)], 0.1), ([(9.0, 11.0, 1.0), (70.0, 80.0, 0.1)], 0.15))
        moments = NuriSolid3D.SpectralMoments((sum(density * (last_hz^(n + 1) - first_hz^(n + 1)) / (n + 1) for (first_hz, last_hz, density) in bands) for n in (0, 1, 2, 4))...)
        spread = NuriSolid3D.cycle_spread(moments)
        @test NuriSolid3D.mean_over_cycles(z -> 1.0, spread) ≈ 1 rtol = 1e-3
        fifth = NuriSolid3D.mean_over_cycles(z -> z^5, spread) * NuriSolid3D.peak_rate(moments)
        @test NuriSolid3D.harmful_stress(moments) ≈ sqrt(moments.m0) * fifth^(1 / 5) rtol = 2e-3
        ninth = NuriSolid3D.mean_over_cycles(z -> z^9, spread) * NuriSolid3D.peak_rate(moments)
        @test NuriSolid3D.harmful_stress(moments; slope=9) ≈ sqrt(moments.m0) * ninth^(1 / 9) rtol = 2e-3
        state, step_hz, duration_s, rate_hz = Ref(UInt64(20261224)), 0.02, 50.0, 2000.0
        waves = [(frequency_hz, sqrt(2 * density * step_hz), 2 * pi * next_uniform!(state)) for (first_hz, last_hz, density) in bands for frequency_hz in (first_hz + step_hz / 2):step_hz:last_hz]
        signal = [sum(size * cos(2 * pi * frequency_hz * k / rate_hz + phase) for (frequency_hz, size, phase) in waves) for k in 1:round(Int, duration_s * rate_hz)]
        counted = sum(amplitude -> (amplitude / sqrt(moments.m0))^5, rainflow_amplitudes(signal)) / duration_s
        # 손상의 5제곱근은 응력의 차이다.
        @test (fifth / counted)^(1 / 5) ≈ 1 atol = tolerance
    end
    # 한 진동수로만 흔들리면 레일리 분포다.
    narrow = NuriSolid3D.cycle_spread(NuriSolid3D.SpectralMoments(1.0, 10.0, 100.0, 10000.0))
    @test (narrow.d1, narrow.d2, narrow.d3) == (0.0, 0.0, 1.0)
    @test NuriSolid3D.mean_over_cycles(z -> z^2, narrow) ≈ 2 rtol = 1e-3
end

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const BEAM = Box((0.2, 0.02, 0.01), (0.4, 0.04, 0.02))

function beam_problem(element_size_m)
    mesh = solid_mesh(BEAM, element_size_m)
    support = FixedSupport(face_quadrature(mesh, bounding_face(BEAM, "x_min")), [1, 2, 3], NOWHERE)
    return SolidProblem(mesh, STEEL; supports=[support])
end

@testset "모드의 상관을 넣은 1σ는 진동수로 적분한 값과 같다" begin
    spectrum = AccelerationSpectrum([20.0, 300.0, 900.0], [1.0, 4.0, 0.5])
    response = solve_random(beam_problem(0.02), (0.0, 0.3, 1.0), spectrum; damping_ratio=0.02)
    unit = response.unit_response
    @test norm(collect(response.direction)) ≈ 1
    frequencies_hz, weights = spectrum_quadrature(spectrum, unit.modal.frequencies_hz, unit.damping_ratio)
    squares = sum(weight .* abs2.(vibration_at(unit, frequency_hz)) for (weight, frequency_hz) in zip(weights, frequencies_hz))
    # 모양을 버린 몫 (제곱의 1e-10)은 모든 자유도에 퍼진다.
    @test maximum(abs, rms_displacements(response) .- sqrt.(squares)) < 1e-5 * maximum(sqrt, squares)
    # 응력의 세기를 진동수로 적분하면 응력의 모멘트가 된다.
    point = (0.004, 0.021, 0.019)
    moved, stress, rows, rms_m = sample_random_stress(response, random_sampler(response), point, NOWHERE)
    densities = [stress_density_at(response, rows, frequency_hz) / NuriSolid3D.density_at(spectrum, frequency_hz) for frequency_hz in frequencies_hz]
    for (order, moment) in zip((0, 1, 2, 4), (stress.moments.m0, stress.moments.m1, stress.moments.m2, stress.moments.m4))
        @test sum(weights .* densities .* frequencies_hz .^ order) ≈ moment rtol = 1e-8
    end
    @test 0 < norm(moved) <= rms_m * (1 + 1e-9)
    # 1차 모드만 흔들면 Miles의 식과 같다: 1σ 변위 = 모드의 몫 × √(π f Q G / 2) / ω².
    first_hz = unit.modal.frequencies_hz[1]
    flat = AccelerationSpectrum([first_hz / 4, 2 * first_hz], [1.0, 1.0])
    one = solve_random(beam_problem(0.02), (0.0, 0.0, 1.0), flat; damping_ratio=0.01)
    at_resonance_m, _ = NuriSolid3D.largest_physical_displacement(solved_problem(one), vibration_at(one.unit_response, first_hz))
    largest_m, _ = NuriSolid3D.largest_physical_displacement(solved_problem(one), rms_displacements(one))
    @test largest_m ≈ at_resonance_m * sqrt(pi * first_hz * 0.01) rtol = 0.01
    @test_throws ArgumentError solve_random(beam_problem(0.02), NOWHERE, flat; damping_ratio=0.01)
end

# NAFEMS 시험 5R: 단순 지지한 두꺼운 보 (10 × 2 × 2 m)에 고른 힘 10⁶ N/m가 세기 1 /Hz로 흔들린다. 감쇠비 2%.
# 기준 값은 보 이론이다: 42.65 Hz에서 변위의 세기 180.90 mm²/Hz, 응력의 세기 58516 (N/mm²)²/Hz. Abaqus의 답은 181.75, 56926, 42.66이다.
function deep_beam_response(element_size_m)
    beam = Box((2.5, 0.0, 0.0), (5.0, 2.0, 2.0)) # x = 5 m에서 대칭
    mesh = solid_mesh(beam, element_size_m)
    face(name) = face_quadrature(mesh, bounding_face(beam, name))
    supports = [FixedSupport(face("x_min"), [2, 3], NOWHERE), FixedSupport(face("x_max"), [1], NOWHERE)]
    problem = SolidProblem(mesh, LinearElastic(200e9, 0.3; density_kg_m3=8000.0); supports=supports,
                           loads=[surface_load_from_pressure(face("z_max"), 2.5e5), surface_load_from_pressure(face("z_min"), -2.5e5)])
    response = solve_harmonic(problem, (20.0, 80.0); damping_ratio=0.02)
    return random_response(response, NOWHERE, AccelerationSpectrum([20.0, 80.0], [1.0, 1.0]))
end

@testset "NAFEMS 5R과 요소 수렴" begin
    responses = deep_beam_response.((1.0, 0.5, 0.25))
    found = map(responses) do response
        middle = (5.0, 0.0, 1.0) # 끝 면의 아래 가운데
        _, stress, _, rms_m = sample_random_stress(response, random_sampler(response), middle, NOWHERE)
        return rms_m, rms_stress(stress)
    end
    for values in (first.(found), last.(found))
        coarse, middle, fine = values
        order = log2(abs((coarse - middle) / (middle - fine)))
        @test order > 1.5
        @test abs(middle / fine - 1) < 0.01
    end
    response = responses[end]
    frequency_hz = response.unit_response.modal.frequencies_hz[1]
    @test frequency_hz ≈ 42.65 rtol = 0.01
    moved = abs(vibrations_at_point(response.unit_response, [frequency_hz], (5.0, 0.0, 0.0))[1][3])
    @test (1e3 * moved)^2 ≈ 180.90 rtol = 0.03
    _, _, rows, _ = sample_random_stress(response, random_sampler(response), (5.0, 0.0, 1.0), NOWHERE)
    @test stress_density_at(response, rows, frequency_hz) / 1e12 ≈ 58516 rtol = 0.05
end

plate_params(; changes...) = merge(Dict{String, Any}(
    "geometry" => Dict{String, Any}("step" => EXAMPLE),
    "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
    "mesh" => Dict{String, Any}("element_size" => 0.01),
    "fixed" => Any[Dict{String, Any}("faces" => Any[1])],
    "base" => Dict{String, Any}("direction" => [0.0, 0.0, 2.0], "acceleration_spectrum" => Any[[20.0, 2.0], [2000.0, 2.0]]),
    "point" => Any[Dict{String, Any}("name" => "tip", "position" => [0.05, 0.0, 0.0])]), Dict{String, Any}(string(name) => value for (name, value) in changes))
run_plate(params) = run_solid3d_random_case(NuriCore.Case("plate", "solid3d_random", params))

@testset "케이스 파일" begin
    mktempdir() do folder
        csv = joinpath(folder, "spectrum.csv")
        free = run_plate(plate_params(output=Dict{String, Any}("csv" => csv)))
        check = free.stress_check
        @test !free.has_steady_load
        @test free.response.unit_response.loaded_state === nothing
        @test peak_stress(check.peak.stress) ≈ 3 * rms_stress(check.highest.stress) rtol = 1e-6
        # 넓은 진동수를 흔들면 1σ는 감쇠비의 제곱근에 반비례한다.
        @test rms_stress(check.half_damping_harmful[1].stress) / rms_stress(check.harmful[1].stress) ≈ sqrt(2) rtol = 0.02
        # 끝의 가속도의 세기를 적분하면 1σ 가속도다. 화면의 진동수는 드물어 조금 다르다.
        frequencies_hz, densities = free.response.unit_response.frequencies_hz, free.points[1].acceleration_densities
        total = sum((densities[1:(end - 1)] .+ densities[2:end]) ./ 2 .* diff(frequencies_hz))
        @test sqrt(total) ≈ norm(free.points[1].acceleration_rms_m_s2) rtol = 0.03
        @test length(free.stress_densities) == length(frequencies_hz)
        lines = readlines(csv)
        @test lines[1] == "frequency_hz,base_acceleration_density,stress_density_pa2_hz,tip_acceleration_density"
        @test length(lines) == length(frequencies_hz) + 1
        summary = solid3d_random_summary(free)
        @test occursin("Point tip: RMS displacement", summary)
        @test occursin("[auto] analysis.damping_ratio", summary)

        # 일정한 하중은 최대 응력을 키우고, 켠 채로 두면 하중을 받은 상태에서 흔든다.
        load = Any[Dict{String, Any}("faces" => Any[6], "force" => [2000.0, 0.0, 0.0])]
        pulled = run_plate(plate_params(load=load))
        @test pulled.has_steady_load
        @test pulled.response.unit_response.modal.frequencies_hz[1] > free.response.unit_response.modal.frequencies_hz[1]
        worst = pulled.stress_check.peak.stress
        @test worst.steady_pa > 0
        @test peak_stress(worst) ≈ worst.steady_pa + 3 * rms_stress(worst)
        @test any(place -> place.stress.mean_pa > 0, pulled.stress_check.harmful)
        without = run_plate(plate_params(load=load, analysis=Dict{String, Any}("load_stress" => "off")))
        @test without.has_steady_load && without.response.unit_response.loaded_state === nothing
    end
    @test_throws ArgumentError run_plate(plate_params(base=Dict{String, Any}("direction" => [0.0, 0.0, 1.0])))
    @test_throws ArgumentError run_plate(plate_params(base=Dict{String, Any}("direction" => [0.0, 0.0, 1.0], "acceleration_spectrum" => Any[[20.0, 1.0, 3.0], [30.0, 1.0, 3.0]])))
    @test_throws ArgumentError run_plate(plate_params(temperature=Dict{String, Any}("rise" => 10.0)))
    @test_throws ArgumentError run_plate(plate_params(analysis=Dict{String, Any}("load_stress" => "maybe")))
    @test_throws ArgumentError run_plate(plate_params(base=Dict{String, Any}("direction" => [0.0, 0.0, 0.0], "acceleration_spectrum" => Any[[20.0, 2.0], [2000.0, 2.0]])))
end

# x = 0.16 m에서 잘라 붙인 보. 두 부품의 격자는 서로 맞지 않는다.
const ROOT, TIP = Box((0.08, 0.02, 0.01), (0.16, 0.04, 0.02)), Box((0.28, 0.02, 0.01), (0.24, 0.04, 0.02))

function cut_beam()
    root_mesh, tip_mesh = solid_mesh(ROOT, 0.02), solid_mesh(TIP, 0.018; origin=(0.155, -0.006, -0.004))
    support = FixedSupport(face_quadrature(root_mesh, bounding_face(ROOT, "x_min")), [1, 2, 3], NOWHERE)
    parts = [SolidPart("root", SolidProblem(root_mesh, STEEL; supports=[support])), SolidPart("tip", SolidProblem(tip_mesh, STEEL; allow_free=true))]
    return SolidAssembly(parts, [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-3)])
end

@testset "잘라 붙인 보의 불규칙한 진동은 한 덩어리와 같다" begin
    spectrum, direction = AccelerationSpectrum([20.0, 900.0], [1.0, 1.0]), (0.0, 0.0, 1.0)
    whole = solve_random(beam_problem(0.02), direction, spectrum; damping_ratio=0.02)
    joined = random_response(solve_harmonic(cut_beam(), (20.0, 900.0); damping_ratio=0.02, base_acceleration_m_s2=direction), direction, spectrum)
    largest_m(response) = NuriSolid3D.largest_physical_displacement(solved_problem(response), rms_displacements(response))[1]
    @test largest_m(joined) ≈ largest_m(whole) rtol = 0.01
    # 부품마다의 응답은 전체의 상관을 그대로 쓴다. 이은 자리의 양쪽 어디서나 한 덩어리의 응력과 같다.
    for (number, x_m) in ((1, 0.05), (1, 0.11), (2, 0.22), (2, 0.3)), response in (joined, NuriSolid3D.with_half_damping(whole))
        is_half = response !== joined
        part = NuriSolid3D.part_response(joined, number)
        part = is_half ? NuriSolid3D.with_half_damping(part) : part
        reference = is_half ? response : whole
        stress_at(result) = sample_random_stress(result, random_sampler(result), (x_m, 0.021, 0.0199), NOWHERE)[2]
        @test rms_stress(stress_at(part)) ≈ rms_stress(stress_at(reference)) rtol = 0.02
        @test NuriSolid3D.peak_rate(stress_at(part).moments) ≈ NuriSolid3D.peak_rate(stress_at(reference).moments) rtol = 0.02
    end
end

@testset "불규칙한 흔들림을 이음이 버티는지" begin
    # 바닥 블록에 누른 블록 (한 변 50 mm, 0.975 kg)을 첫 고유 진동수보다 훨씬 낮은 진동수로 흔든다. 이음이 받는 힘은 질량 × 바닥 가속도다.
    lower, upper = Box((0.0, 0.0, 0.025), (0.05, 0.05, 0.05)), Box((0.0, 0.0, 0.075), (0.05, 0.05, 0.05))
    lower_mesh, upper_mesh = solid_mesh(lower, 0.025), solid_mesh(upper, 0.025)
    face(mesh, name) = face_quadrature(mesh, bounding_face(mesh.shape, name))
    blocks(force_n) = [SolidPart("lower", SolidProblem(lower_mesh, STEEL; supports=[FixedSupport(face(lower_mesh, "z_min"), [1, 2, 3], NOWHERE)])),
                       SolidPart("upper", SolidProblem(upper_mesh, STEEL; loads=[surface_load_from_force(face(upper_mesh, "z_max"), force_n)], allow_free=true))]
    mass_kg, press_n, friction = 0.05^3 * 7800, 1e4, 0.3
    function share(direction, sigma_n; steady_side_n=0.0)
        parts = blocks((steady_side_n, 0.0, -press_n))
        pairs = [find_contact(parts, 1, 2; kind=:friction, friction_coefficient=friction, search_distance_m=1e-3)]
        state = solve_contact(parts, pairs)
        joined = with_loads(SolidAssembly(parts, pairs; contact_state=state), blocks(NOWHERE))
        density = (sigma_n / mass_kg)^2 / 90 # 10~100 Hz에서 고른 세기
        spectrum = AccelerationSpectrum([10.0, 100.0], [density, density])
        return overloaded_contact_share(random_response(solve_harmonic(joined, (10.0, 100.0); damping_ratio=0.02, base_acceleration_m_s2=direction), direction, spectrum), state)
    end
    limit_n = friction * press_n
    # 옆으로 흔드는 힘의 3σ가 마찰 한도를 넘으면 접촉 전체가 미끄러진다. 어느 옆 방향이든 같다.
    # 위 블록이 기울려 하므로, 한도에 가까우면 가장자리의 압력이 줄어 자리마다의 한도를 먼저 넘는다.
    for direction in ((1.0, 0.0, 0.0), (0.6, 0.8, 0.0))
        @test share(direction, 0.8 * limit_n / 3) < 1
        @test share(direction, 1.04 * limit_n / 3) == 1
    end
    @test share((1.0, 0.0, 0.0), 0.2 * limit_n / 3) < 0.1
    # 일정한 옆 힘이 한도의 절반을 쓰면 나머지 절반만 버틴다.
    @test share((1.0, 0.0, 0.0), 0.45 * limit_n / 3; steady_side_n=limit_n / 2) < 1
    @test share((1.0, 0.0, 0.0), 0.55 * limit_n / 3; steady_side_n=limit_n / 2) == 1
    # 위아래로 흔들면 3σ가 누르는 힘을 넘을 때 떨어진다.
    @test share((0.0, 0.0, 1.0), 0.2 * press_n / 3) < 0.1
    @test share((0.0, 0.0, 1.0), 1.04 * press_n / 3) == 1
end

box_part(name, shape; changes...) = merge(Dict{String, Any}("name" => name, "geometry" => Dict{String, Any}("shapes" => Any[
    Dict{String, Any}("type" => "box", "center" => collect(shape.center), "size" => collect(2 .* shape.half_size))])), Dict{String, Any}(string(key) => value for (key, value) in changes))

@testset "조립품의 케이스 파일" begin
    aluminium = Dict{String, Any}("youngs_modulus" => 70e9, "poisson_ratio" => 0.33, "density" => 2700.0)
    params(; changes...) = delete!(plate_params(; part=Any[box_part("root", ROOT), box_part("tip", TIP; material=aluminium)],
        fixed=Any[Dict{String, Any}("part" => "root", "face" => "x_min")], mesh=Dict{String, Any}("element_size" => 0.02, "stress_refinement" => false),
        point=Any[Dict{String, Any}("name" => "end", "position" => [0.4, 0.02, 0.01])], changes...), "geometry")
    free = run_plate(params())
    @test free.stress_check === nothing
    @test [part.name for part in free.parts] == ["root", "tip"]
    @test !free.has_steady_load
    @test all(part -> 0 < rms_stress(part.check.highest.stress), free.parts)
    # 방향은 단위 벡터로 바꾼다. 가장 큰 1σ 변위는 자유로운 끝에 있다.
    @test norm(free.points[1].displacement_rms_m) ≈ free.displacement_rms_m rtol = 0.01
    @test length(free.stress_densities) == length(free.response.unit_response.frequencies_hz)
    @test occursin("in part tip", solid3d_random_summary(free))
    # 일정하게 당기면 진동수가 오르고, 부품마다 일정한 응력이 더해진다.
    pull_n = 4000.0
    pulled = run_plate(params(load=Any[Dict{String, Any}("part" => "tip", "face" => "x_max", "force" => [pull_n, 0.0, 0.0])]))
    @test pulled.has_steady_load
    @test pulled.response.unit_response.modal.frequencies_hz[1] > free.response.unit_response.modal.frequencies_hz[1]
    @test all(part -> isapprox(part.check.peak.stress.steady_pa, pull_n / (0.04 * 0.02); rtol=0.2), pulled.parts)
    @test any(decision -> decision.name == "result.load_stiffening", pulled.decisions.decisions)
end

end # module RandomTest
