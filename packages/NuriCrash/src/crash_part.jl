# 충돌 문제를 이루는 부품과, 두 부품을 붙이는 자리다.

"""
    CrashPart(name, mesh, material, speed_m_s, element_size_m)

부품 하나다. 처음에 −z 방향으로 `speed_m_s`로 움직인다. 운동 에너지는 ρ V v² / 2다.
"""
struct CrashPart
    name::String
    mesh::CrashMesh
    material::PowerLawPlastic
    speed_m_s::Float64
    element_size_m::Float64
end

"""
    PartTie(main, secondary, nodes, main_nodes, search_distance_m)

붙은 두 부품이다. `secondary` 부품의 절점 `nodes` (문제 전체의 번호)는 `main` 부품의 면에 붙어 함께 움직인다: u_s = Σ N_i u_i.
`main_nodes`는 `main` 부품에서 맞닿은 절점이다. 붙은 자리에서는 접촉 힘을 계산하지 않는다.
`search_distance_m`은 붙일 면을 찾는 거리다.
"""
struct PartTie
    main::Int
    secondary::Int
    nodes::Vector{Int}
    main_nodes::Vector{Int}
    search_distance_m::Float64
end

function check_positive(; values...)
    for (name, value) in values
        if !isfinite(value) || value <= 0
            throw(ArgumentError("$(name) must be positive and finite, got $(value)"))
        end
    end
end

rounded(value) = string(round(value; sigdigits=4))
