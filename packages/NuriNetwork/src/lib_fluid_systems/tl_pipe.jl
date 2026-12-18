# Simscape Fluids Pipe (TL): N개 분할의 열액체 관. 분할마다 Foundation `PipeTL` 하나를 이어 붙인다 (작업 501i).

"""
    FluidsPipeTL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, …, added_length_m=1,
        roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0)

Simscape Fluids Pipe (TL)이다. 단면 (S, D_h)은 `fluids_pipe_cross_section`으로 구한다 (원, 환형, 직사각형, 타원,
삼각형, 사용자 지정 S·D_h). 관을 길이 L/N인 분할 N개로 나누고, 분할 i는 Foundation `PipeTL`
(길이 L/N, 추가 길이 L_add/N, 같은 S, D_h, ε, Re_lam, Re_tur, λ, Nu_lam, 시작값)이다.
분할 사이에는 열액체 안쪽 마디 `name/s1 … name/s(N−1)`이 있고, 모든 분할의 열 포트는 관의 열 포트 H에 잇는다.
그래서 분할 i의 식은 `PipeTL`의 질량·에너지·운동량 식 (Haaland 마찰, Gnielinski 열전달, 벽 면적 4 S (L/N)/D_h)이다.
층류 계수 λ는 원 64, 직사각형은 짧은 변/긴 변 비의 Simscape 측정값 (`fluids_pipe_shape_factor`), 나머지는 shape_factor다.
Simscape 대조 (2026-12-18): 분할 1, 3 모두 이 연결과 1e-8 안에서 같다.
아직 없는 선택지: 높이 차, 표·공칭 마찰, 손실 계수, Dittus-Boelter·공칭·Colburn·Nu 표 열전달, 유연 벽, 압축성 없음.
검사: N ≥ 1 정수, 단면 치수 > 0, 나머지는 `PipeTL`의 검사.
"""
struct FluidsPipeTL
    segments::Int
    segment::PipeTL
end

function FluidsPipeTL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, inner_diameter_m=0.05,
        outer_diameter_m=0.1, width_m=0.1, height_m=0.1, major_axis_m=0.1, minor_axis_m=0.05, side_length_m=0.1,
        vertex_angle_deg=30, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0)
    valid_segments = segments isa Integer && segments >= 1
    if !valid_segments
        throw(ArgumentError("segments must be a positive integer"))
    end
    geometry = liquid_choice(geometry, :geometry, FLUIDS_PIPE_GEOMETRIES)
    length_m = positive_liquid_parameter(length_m, :length_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    # 단면적 S와 수력 직경 D_h.
    area, diameter = fluids_pipe_cross_section(geometry; diameter_m, inner_diameter_m, outer_diameter_m, width_m,
        height_m, major_axis_m, minor_axis_m, side_length_m, vertex_angle_deg, hydraulic_diameter_m, area_m2)
    # 층류 계수 λ: 원 64, 직사각형 측정값, 나머지는 주어진 값.
    laminar_factor = fluids_pipe_shape_factor(geometry, shape_factor, width_m, height_m)
    # 분할 하나: 길이 L/N, 추가 길이 L_add/N.
    segment = PipeTL(; length_m=length_m / segments, area_m2=area, hydraulic_diameter_m=diameter,
        added_length_m=added_length_m / segments, roughness_m, laminar_reynolds, turbulent_reynolds,
        shape_factor=laminar_factor, laminar_nusselt, dynamic_compressibility, fluid_inertia, initial_pressure_Pa,
        initial_temperature_K, initial_mass_flow_kg_s)
    return FluidsPipeTL(Int(segments), segment)
end

"""
    add_component!(network::PhysicalNetwork, name, pipe::FluidsPipeTL, a, b, h)

관을 분할 `name/1 … name/N` (각각 `PipeTL`)으로 펼쳐 더한다. 분할 i는 열액체 마디 (s_{i−1}, s_i)와 열 마디 h에 잇는다.
s_0 = a, s_N = b이고 안쪽 마디는 `name/s1 … name/s(N−1)`이다. 더한 분할 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, pipe::FluidsPipeTL, a::AbstractString,
        b::AbstractString, h::AbstractString)
    indices = Int[]
    for i in 1:pipe.segments
        left = i == 1 ? String(a) : "$name/s$(i - 1)"
        right = i == pipe.segments ? String(b) : "$name/s$i"
        push!(indices, add_component!(network, "$name/$i", pipe.segment, left, right, h))
    end
    return indices
end
