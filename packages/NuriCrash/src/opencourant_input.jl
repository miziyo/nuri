# OpenCourant의 입력 파일 두 개를 쓴다: 모델 (`이름_0000.rad`)과 실행 설정 (`이름_0001.rad`).
# 솔버 안에서는 kg, mm, ms를 쓴다. 이때 힘은 kN, 응력은 GPa, 에너지는 J이고, m/s와 mm/ms는 같다.
# 카드 형식은 OpenCourant 배포의 hm_cfg_files에 있는 공개 형식 (2022판)을 따른다.

const DECK_VERSION = 2022
const MM_PER_M = 1.0e3
const MS_PER_S = 1.0e3
const GPA_PER_PA = 1.0e-9
const KG_MM3_PER_KG_M3 = 1.0e-9
const N_PER_KN = 1.0e3

# 정수는 10칸, 실수는 20칸이다.
integer_fields(values...) = join([lpad(string(value), 10) for value in values])
real_fields(values...) = join([@sprintf("%20.12g", value) for value in values])

# 절점 번호 목록을 한 줄에 10개씩 쓴다.
function write_node_group(io::IO, group::Integer, title::AbstractString, nodes)
    println(io, "/GRNOD/NODE/$(group)")
    println(io, title)
    write_number_lines(io, nodes)
end

function write_number_lines(io::IO, numbers)
    for part in Iterators.partition(numbers, 10)
        println(io, integer_fields(part...))
    end
end

function write_material(io::IO, number::Integer, material::PowerLawPlastic)
    println(io, "/MAT/PLAS_JOHNS/$(number)")
    println(io, "part_material_$(number)")
    println(io, "# rho")
    println(io, real_fields(material.density_kg_m3 * KG_MM3_PER_KG_M3))
    println(io, "# E, nu, Iflag")
    println(io, real_fields(material.youngs_modulus_Pa * GPA_PER_PA, material.poisson_ratio), integer_fields(0))
    println(io, "# A, B, n, EPS_p_max, SIG_max0")
    println(io, real_fields(material.yield_stress_Pa * GPA_PER_PA, material.hardening_coefficient_Pa * GPA_PER_PA,
                            material.hardening_exponent, material.failure_strain, 0))
    println(io, "# c, EPS_DOT_0, ICC, Fsmooth, F_cut, Chard")
    reference_rate_per_ms = material.rate_coefficient > 0 ? material.reference_strain_rate_per_s / MS_PER_S : 0.0
    println(io, real_fields(material.rate_coefficient, reference_rate_per_ms), integer_fields(0, 0), real_fields(0, 0))
    println(io, "# m, T_melt, rhoC_p, T_r")
    println(io, real_fields(0, 0, 0, 0))
end

# 두께 방향 적분점 5개, 요소 형식 24 (QEPH: 가짜 변형 모드를 물리식으로 막음), 두께 변화 켬.
function write_shell_property(io::IO, section::Integer, thickness_m::Real)
    println(io, "/PROP/TYPE1/$(section)")
    println(io, "part_shell_$(section)")
    println(io, "# Ishell, Ismstr, Ish3n, Idrill")
    println(io, integer_fields(24, 0, 0, 0))
    println(io, "# hm, hf, hr, dm, dn")
    println(io, real_fields(0, 0, 0, 0, 0))
    println(io, "# N, Istrain, Thick, Ashear, Ithick, Iplas")
    println(io, integer_fields(5, 0), real_fields(thickness_m * MM_PER_M, 0), " "^10, integer_fields(1, 1))
end

# 절점 10개 사면체. 적분점이 4개라서 가짜 변형 모드가 없다.
# Itetra10 = 2는 같은 요소를 절점 4개 사면체의 (더 긴) 시간 간격으로 푼다. 기본 방식은 구리 막대 문제에서 3배 넘게 느렸다.
# Ismstr = 4는 큰 변형 식이다. 2는 많이 눌린 요소를 작은 변형 식으로 바꿀 수 있는 식이다 (`smallest_time_step_ms`).
function write_solid_property(io::IO, section::Integer, meets_solid::Bool)
    println(io, "/PROP/TYPE14/$(section)")
    println(io, "part_solid_$(section)")
    println(io, "# Isolid, Ismstr, Iale, Icpre, Itetra10, Inpts, Itetra4, Iframe, dn")
    println(io, integer_fields(0, meets_solid ? 2 : 4, 0, 0, 2, 0, 0, 0), real_fields(0))
    println(io, "# qa, qb, h, Lambda, Mu")
    println(io, real_fields(0, 0, 0, 0, 0))
    println(io, "# deltaT_min, Istrain, Ihkt")
    println(io, real_fields(0), integer_fields(0, 0))
end

# 파일의 번호 규칙: 부품 k의 재료는 k, 접촉 절점 묶음은 100 + k, 표면은 200 + k, 처음 속도의 절점 묶음은 400 + k다.
# 붙임 m의 절점 묶음은 300 + m이다. 붙은 두 부품의 접촉 i는 붙은 자리를 뺀 절점 묶음 10000 + i를 쓴다. 셸은 두께마다, 솔리드는 부품마다 `/PART`와 `/PROP` 카드를 하나씩 쓴다 (같은 번호).
# 점 용접 묶음 w는 그 뒤의 `/PART` 번호를 쓰고, 절점 묶음은 500 + 2w − 1 (첫 부품 쪽)과 500 + 2w (둘째 부품 쪽)다.
const CONTACT_NODE_GROUP = 100
const SURFACE_NUMBER = 200
const TIE_NODE_GROUP = 300
const SPEED_NODE_GROUP = 400
const WELD_NODE_GROUP = 500
const UNTIED_NODE_GROUP = 10_000

section_count(mesh::CrashMesh) = is_shell(mesh) ? length(mesh.thicknesses_m) : 1

# 부품마다 `/PART` 카드의 번호 범위
function deck_sections(problem::WallImpact)
    last_section = cumsum([section_count(part.mesh) for part in problem.parts])
    return [last_section[k]-section_count(part.mesh)+1:last_section[k] for (k, part) in enumerate(problem.parts)]
end

are_tied(problem::WallImpact, a::Integer, b::Integer) = any(tie -> minmax(tie.main, tie.secondary) == minmax(a, b), problem.ties)

# 부품 `number`가 붙지 않은 다른 솔리드와 부딪힐 수 있는 솔리드인지
function meets_solid(problem::WallImpact, number::Integer)
    is_solid(k) = !is_shell(problem.parts[k].mesh)
    return is_solid(number) &&
           any(k -> k != number && is_solid(k) && !are_tied(problem, number, k), eachindex(problem.parts))
end

function write_properties(io::IO, mesh::CrashMesh, sections, meets_solid::Bool)
    if is_shell(mesh)
        for (section, thickness_m) in zip(sections, mesh.thicknesses_m)
            write_shell_property(io, section, thickness_m)
        end
    else
        write_solid_property(io, first(sections), meets_solid)
    end
end

# 요소 번호는 모든 부품과 형식에 걸쳐 겹치지 않는다: 부품 안에서 사각형, 삼각형, 사면체 순서.
function write_elements(io::IO, mesh::CrashMesh, sections, material_number, node_offset, element_offset)
    quad_total = size(mesh.quads, 2)
    for (local_section, section) in enumerate(sections)
        println(io, "/PART/$(section)")
        println(io, part_record(section))
        println(io, integer_fields(section, material_number, 0))
        quads = findall(==(local_section), mesh.quad_section)
        if !isempty(quads)
            println(io, "/SHELL/$(section)")
            for element in quads
                println(io, integer_fields(element_offset + element, (node_offset .+ mesh.quads[:, element])...))
            end
        end
        triangles = findall(==(local_section), mesh.triangle_section)
        if !isempty(triangles)
            println(io, "/SH3N/$(section)")
            for element in triangles
                println(io, integer_fields(element_offset + quad_total + element, (node_offset .+ mesh.triangles[:, element])...))
            end
        end
    end
    if !isempty(mesh.tetrahedra)
        println(io, "/TETRA10/$(first(sections))")
        for element in axes(mesh.tetrahedra, 2)
            println(io, integer_fields(element_offset + element))
            println(io, integer_fields((node_offset .+ mesh.tetrahedra[:, element])...))
        end
    end
end

# 부품이 접촉의 틈에 더하는 거리 (m): 셸은 가장 얇은 두께의 0.45배, 솔리드는 요소 크기의 1/20.
# 부품 a와 b 사이의 틈은 두 값의 합이고, 자신과의 틈은 그 값의 2배다.
contact_half_gap(part::CrashPart) =
    is_shell(part.mesh) ? 0.45 * minimum(part.mesh.thicknesses_m) : 0.05 * part.element_size_m

# 부품의 접촉 면과 접촉 절점. 솔리드는 바깥 표면의 절점과 면만 쓴다.
function write_contact_sides(io::IO, number::Integer, part::CrashPart, sections)
    println(io, is_shell(part.mesh) ? "/SURF/PART/$(SURFACE_NUMBER + number)" : "/SURF/PART/EXT/$(SURFACE_NUMBER + number)")
    println(io, "part_surface_$(number)")
    write_number_lines(io, sections)
    println(io, is_shell(part.mesh) ? "/GRNOD/PART/$(CONTACT_NODE_GROUP + number)" : "/GRNOD/SURF/$(CONTACT_NODE_GROUP + number)")
    println(io, "part_surface_nodes_$(number)")
    write_number_lines(io, is_shell(part.mesh) ? sections : (SURFACE_NUMBER + number:SURFACE_NUMBER + number))
end

# 부품 a의 절점과 부품 b의 면의 접촉 (TYPE7: 벌칙 힘). a = b이면 자신과의 접촉이다.
function write_contact(io::IO, interface::Integer, a::Integer, b::Integer, node_group::Integer, gap_m::Real, friction::Real)
    println(io, "/INTER/TYPE7/$(interface)")
    println(io, "contact_$(a)_$(b)")
    println(io, "# grnod, surf, Istf, Ithe, Igap, Ibag, Idel, Icurv, Iadm")
    println(io, integer_fields(node_group, SURFACE_NUMBER + b, 4, 0, 0), " "^10, integer_fields(0, 0, 0, 0))
    println(io, "# Fscalegap, Gap_max, Fpenmax")
    println(io, real_fields(0, 0, 0))
    println(io, "# Stmin, Stmax, mesh_size, dtmin, Irem_gap, Irem_i2")
    println(io, real_fields(0, 0, 0, 0), integer_fields(0, 0))
    println(io, "# Stfac, Fric, Gapmin, Tstart, Tstop")
    println(io, real_fields(1, friction, gap_m * MM_PER_M, 0, 0))
    println(io, "# IBC, Inacti, VisS, VisF, Bumult")
    # Inacti = 6: 처음부터 틈 안에 있는 절점은 그 자리의 틈을 줄여 힘 없이 시작한다.
    # 고르지 않은 격자에서 작은 요소의 절점이 옆 요소의 틈 안에 있을 수 있다. 막지 않으면 없던 에너지가 생긴다.
    println(io, "       000", " "^20, integer_fields(6), real_fields(0, 0, 0))
    println(io, "# Ifric, Ifiltr, Xfreq, Iform, sens_ID, fct_IDf, AscaleF, fric_ID")
    println(io, integer_fields(0, 0), real_fields(0), integer_fields(2, 0, 0), real_fields(0), integer_fields(0))
end

# 솔리드 부품 a와 b의 접촉 (TYPE24: 두 면이 서로를 막는 벌칙 힘, 틈 없음).
# Istf = 4: 접촉 강성은 두 면의 강성 가운데 작은 값이다.
# TYPE7의 힘은 얇은 틈 안에서 1 / (남은 틈)으로 커진다. 빠른 솔리드 충돌에서는 시간 간격이 0에 가까워져 쓸 수 없다.
function write_solid_contact(io::IO, interface::Integer, a::Integer, b::Integer, friction::Real)
    println(io, "/INTER/TYPE24/$(interface)")
    println(io, "contact_$(a)_$(b)")
    println(io, "# surf_1, surf_2, Istf, Irem_i2, Idel")
    println(io, integer_fields(SURFACE_NUMBER + a, SURFACE_NUMBER + b, 4), " "^20, integer_fields(0), " "^10, integer_fields(0))
    println(io, "# grnod, Iedge, Edge_angle, Gap_max_s, Gap_max_m")
    println(io, integer_fields(0), " "^20, integer_fields(0), real_fields(0, 0, 0))
    println(io, "# Stmin, Stmax, Igap0, Ipen0, Ipen_max")
    println(io, real_fields(0, 0), integer_fields(0, 0), real_fields(0))
    println(io, "# Stfac, Fric, Tstart, Tstop")
    println(io, real_fields(0, friction), " "^20, real_fields(0, 0))
    println(io, "# IBC, Inacti, VISs, Tpressfit")
    println(io, "       000", " "^20, integer_fields(0), real_fields(0), " "^20, real_fields(0))
    println(io, "# Ifric, Ifiltr, Xfreq, sens_ID, fric_ID")
    println(io, integer_fields(0, 0), real_fields(0), " "^10, integer_fields(0), " "^30, integer_fields(0))
end

# 모든 부품 쌍의 접촉을 쓰고 마지막 번호를 돌려준다. 솔리드끼리는 쌍마다 하나, 셸이 있으면 절점과 면의 방향마다 하나다.
function write_contacts(io::IO, problem::WallImpact)
    interface = 0
    for a in eachindex(problem.parts), b in eachindex(problem.parts)
        first_part, second_part = problem.parts[a], problem.parts[b]
        tie = findfirst(tie -> minmax(tie.main, tie.secondary) == minmax(a, b), problem.ties)
        if a != b && !is_shell(first_part.mesh) && !is_shell(second_part.mesh)
            # 붙은 솔리드는 맞닿은 면에서 이미 막혀 있다.
            if a < b && tie === nothing
                interface += 1
                write_solid_contact(io, interface, a, b, problem.friction)
            end
            continue
        end
        node_group = CONTACT_NODE_GROUP + a
        if tie !== nothing
            free_nodes = untied_nodes(problem, a, problem.ties[tie])
            if isempty(free_nodes)
                continue
            end
            node_group = UNTIED_NODE_GROUP + interface + 1
            write_node_group(io, node_group, "untied_nodes_$(a)_$(b)", free_nodes)
        end
        interface += 1
        gap_m = contact_half_gap(first_part) + contact_half_gap(second_part)
        write_contact(io, interface, a, b, node_group, gap_m, problem.friction)
    end
    return interface
end

# 부품 `number`의 표면 절점 가운데 붙은 자리에 없는 절점 (문제 전체의 번호)
function untied_nodes(problem::WallImpact, number::Integer, tie::PartTie)
    tied = Set(tie.main == number ? tie.main_nodes : tie.nodes)
    surface_nodes = node_offsets(problem.parts)[number] .+ unique(Iterators.flatten(surface_triangles(problem.parts[number].mesh)))
    return sort!(filter(node -> node ∉ tied, surface_nodes))
end

# 붙은 부품 (TYPE2: 절점이 상대 면의 절점들을 따라 움직인다). 찾는 거리 안에 면이 없는 절점이 있으면 솔버가 오류를 낸다.
function write_ties(io::IO, problem::WallImpact, last_interface::Integer)
    for (number, tie) in enumerate(problem.ties)
        println(io, "/INTER/TYPE2/$(last_interface + number)")
        println(io, "tie_$(number)")
        println(io, "# grnod, surf, Ignore, Spotflag, Level, Isearch, Idel2, dsearch")
        println(io, integer_fields(TIE_NODE_GROUP + number, SURFACE_NUMBER + tie.main, 0, 5, 0, 2, 0), " "^10,
                real_fields(1.1 * tie.search_distance_m * MM_PER_M))
        write_node_group(io, TIE_NODE_GROUP + number, "tie_nodes_$(number)", tie.nodes)
    end
end

# 용접점의 절점 번호: 부품들의 절점과 단 질량의 중심 절점 뒤에, 묶음마다 (첫 부품 쪽 범위, 둘째 부품 쪽 범위) 순서로 놓는다.
function weld_nodes(problem::WallImpact)
    last_node = total_node_count(problem) + (isempty(problem.mass_nodes) ? 0 : 1)
    ranges = Tuple{UnitRange{Int}, UnitRange{Int}}[]
    for welds in problem.welds
        count = weld_count(welds)
        push!(ranges, (last_node+1:last_node+count, last_node+count+1:last_node+2*count))
        last_node += 2 * count
    end
    return ranges
end

# 용접점 하나의 요소 번호: 부품들의 요소 뒤에 이어진다.
function weld_elements(problem::WallImpact)
    last_weld = cumsum([0; weld_count.(problem.welds)])
    return [total_element_count(problem) .+ (last_weld[k]+1:last_weld[k+1]) for k in eachindex(problem.welds)]
end

weld_record(element::Integer) = "nuri_weld_$(lpad(element, 8, '0'))"

# 스프링 보의 한 방향: 선형 강성과, 떨어지는 힘의 아래와 위 한계 (0은 한계 없음)
function write_spring_direction(io::IO, stiffness::Real, lower_limit::Real, upper_limit::Real)
    println(io, "# K, C, A, B, D; fct_ID1, H, fct_ID2, fct_ID3, fct_ID4, Delta_min, Delta_max; F, E, Ascale, Hscale")
    println(io, real_fields(stiffness, 0, 0, 0, 0))
    println(io, integer_fields(0, 0, 0, 0, 0), " "^10, real_fields(lower_limit, upper_limit))
    println(io, real_fields(0, 0, 0, 0))
end

# 점 용접 묶음의 스프링 보 (TYPE13). 첫 축은 용접점의 두 절점을 잇는 방향, 곧 판에 수직인 방향이다.
# Ifail = 1, Ifail2 = 2: 힘의 합 Σ (F_i / F_i,max)² ≥ 1이면 떨어진다.
function write_weld_property(io::IO, number::Integer, welds::SpotWelds, material::PowerLawPlastic)
    length_m = sum(sqrt(sum(abs2, column)) for column in eachcol(welds.second_points_m - welds.first_points_m)) / weld_count(welds)
    stiffness = weld_stiffness(welds.diameter_m, length_m, material)
    diameter_mm = welds.diameter_m * MM_PER_M
    length_mm = length_m * MM_PER_M
    mass_kg = material.density_kg_m3 * pi * welds.diameter_m^2 / 4 * length_m
    force_limit_kN(strength_N) = isfinite(strength_N) ? strength_N / N_PER_KN : 0.0
    println(io, "/PROP/TYPE13/$(number)")
    println(io, "spot_weld_$(number)")
    println(io, "# Mass, Inertia, skew_ID, sens_ID, Isflag, Ifail, Ileng, Ifail2")
    println(io, real_fields(mass_kg, mass_kg * (diameter_mm^2 / 16 + length_mm^2 / 12)), integer_fields(0, 0, 0, 1, 0, 2))
    shear_limit_kN = force_limit_kN(welds.shear_strength_N)
    # N/m = 1e-6 kN/mm, N·m = 1 kN·mm
    write_spring_direction(io, 1e-6 * stiffness.axial, 0.0, force_limit_kN(welds.tension_strength_N))
    write_spring_direction(io, 1e-6 * stiffness.shear, -shear_limit_kN, shear_limit_kN)
    write_spring_direction(io, 1e-6 * stiffness.shear, -shear_limit_kN, shear_limit_kN)
    write_spring_direction(io, stiffness.torsion, 0.0, 0.0)
    write_spring_direction(io, stiffness.bending, 0.0, 0.0)
    write_spring_direction(io, stiffness.bending, 0.0, 0.0)
    println(io, "# V0, W0, Fcut, Fsmooth; then c, n, alpha, beta for each direction")
    println(io, real_fields(0, 0, 0), integer_fields(0))
    for _ in 1:6
        println(io, real_fields(0, 0, 0, 0))
    end
end

# 점 용접: 스프링 보의 두 절점을 각 부품의 면에 붙인다 (TYPE2). `last_interface`는 앞에 쓴 접촉의 마지막 번호다.
function write_spot_welds(io::IO, problem::WallImpact, last_interface::Integer)
    last_section = last(last(deck_sections(problem)))
    for (group, welds) in enumerate(problem.welds)
        number = last_section + group
        material = problem.parts[welds.first].material
        write_weld_property(io, number, welds, material)
        println(io, "/PART/$(number)")
        println(io, "nuri_welds_$(group)")
        println(io, integer_fields(number, welds.first, 0))
        println(io, "/SPRING/$(number)")
        first_nodes, second_nodes = weld_nodes(problem)[group]
        # 셋째 절점은 스프링의 둘째 축을 정한다. 용접점에서 판을 따라 가장 먼 절점을 쓴다.
        first_mesh = problem.parts[welds.first].mesh
        node_offset = node_offsets(problem.parts)[welds.first]
        for (weld, element) in enumerate(weld_elements(problem)[group])
            axis = welds.second_points_m[:, weld] - welds.first_points_m[:, weld]
            sideways(node) = sum(abs2, cross_product(axis, node - welds.first_points_m[:, weld]))
            side_node = node_offset + argmax(map(sideways, eachcol(first_mesh.nodes_m)))
            println(io, integer_fields(element, first_nodes[weld], second_nodes[weld], side_node))
        end
        for (side, part, nodes) in ((1, welds.first, first_nodes), (2, welds.second, second_nodes))
            last_interface += 1
            node_group = WELD_NODE_GROUP + 2 * (group - 1) + side
            println(io, "/INTER/TYPE2/$(last_interface)")
            println(io, "weld_$(group)_side_$(side)")
            println(io, "# grnod, surf, Ignore, Spotflag, Level, Isearch, Idel2, dsearch")
            println(io, integer_fields(node_group, SURFACE_NUMBER + part, 0, WELD_SPOTFLAG, 0, 2, 0), " "^10,
                    real_fields(half_thickness(problem.parts[part].mesh) * MM_PER_M))
            write_node_group(io, node_group, "weld_nodes_$(group)_$(side)", nodes)
        end
    end
    if !isempty(problem.welds)
        println(io, "/TH/SPRING/4")
        println(io, "nuri_welds")
        println(io, rpad("DEF", 10))
        for element in Iterators.flatten(weld_elements(problem))
            println(io, integer_fields(element), " "^10, weld_record(element))
        end
    end
end

# 용접점의 절점을 면에 붙이는 방식: 1은 스프링 용접점에 권하는 방식이다 (절점의 질량을 면의 절점에 나눈다).
const WELD_SPOTFLAG = 1

# 부품이 출발할 때 벽과 떨어진 거리 (m). 벽에 닿는 첫 순간도 기록에 남게 한다.
start_gap(problem::WallImpact) = problem.has_wall ? 0.01 * minimum(part -> part.element_size_m, problem.parts) : 0.0

# 질량을 단 절점들을 강체로 묶고 질량을 단다. 강체는 z 방향으로만 움직인다.
# 회전은 막혀 있으므로 관성 모멘트 (kg·mm²)는 답에 들지 않는다. 0이 아닌 값만 있으면 된다.
function write_attached_mass(io::IO, problem::WallImpact, main_node::Integer)
    println(io, "/RBODY/1")
    println(io, "rear_mass")
    println(io, "# RBID, ISENS, NSKEW, ISPHER, MASS, Gnod_id, IKREM, ICOG, Surf_id")
    println(io, integer_fields(main_node, 0, 0, 0), real_fields(problem.mass_kg), integer_fields(2, 0, 1, 0))
    println(io, "# Jxx, Jyy, Jzz")
    println(io, real_fields(1e5, 1e5, 1e5))
    println(io, "# Jxy, Jyz, Jxz")
    println(io, real_fields(0, 0, 0))
    println(io, "# Ioptoff, Iexpams")
    println(io, integer_fields(0, 0))
    write_node_group(io, 2, "rear_nodes", problem.mass_nodes)
    println(io, "/BCS/1")
    println(io, "rear_guide")
    println(io, "   110 111", integer_fields(0, 3))
    write_node_group(io, 3, "rear_main", main_node:main_node)
end

function write_nodes(io::IO, problem::WallImpact)
    gap_m = start_gap(problem)
    nodes_m = reduce(hcat, [part.mesh.nodes_m for part in problem.parts])
    println(io, "/NODE")
    for node in axes(nodes_m, 2)
        x, y, z = nodes_m[1, node], nodes_m[2, node], nodes_m[3, node] + gap_m
        println(io, integer_fields(node), real_fields(x * MM_PER_M, y * MM_PER_M, z * MM_PER_M))
    end
    if !isempty(problem.mass_nodes)
        # 질량의 중심 절점은 질량을 단 절점들의 가운데에 둔다.
        x, y, z = sum(nodes_m[:, problem.mass_nodes]; dims=2) ./ length(problem.mass_nodes)
        println(io, integer_fields(size(nodes_m, 2) + 1), real_fields(x * MM_PER_M, y * MM_PER_M, (z + gap_m) * MM_PER_M))
    end
    for (welds, (first_nodes, second_nodes)) in zip(problem.welds, weld_nodes(problem))
        for (nodes, points_m) in ((first_nodes, welds.first_points_m), (second_nodes, welds.second_points_m))
            for (node, (x, y, z)) in zip(nodes, eachcol(points_m))
                println(io, integer_fields(node), real_fields(x * MM_PER_M, y * MM_PER_M, (z + gap_m) * MM_PER_M))
            end
        end
    end
end

# 부품마다 처음 속도를 준다. 단 질량의 중심 절점은 그 질량을 단 부품과 같이 움직인다.
function write_initial_speeds(io::IO, problem::WallImpact, node_starts)
    for (number, part) in enumerate(problem.parts)
        println(io, "/INIVEL/TRA/$(number)")
        println(io, "impact_speed_$(number)")
        println(io, real_fields(0, 0, -part.speed_m_s), integer_fields(SPEED_NODE_GROUP + number, 0))
        nodes = collect(node_starts[number] .+ (1:node_count(part.mesh)))
        if !isempty(problem.mass_nodes) && first(problem.mass_nodes) in nodes
            push!(nodes, total_node_count(problem) + 1)
        end
        for (welds, (first_nodes, second_nodes)) in zip(problem.welds, weld_nodes(problem))
            if welds.first == number
                append!(nodes, first_nodes, second_nodes)
            end
        end
        write_node_group(io, SPEED_NODE_GROUP + number, "moving_nodes_$(number)", nodes)
    end
end

# 강체 벽 z = 0. 붙은 절점은 상대 면이 벽에 막히므로 뺀다 (한 절점에 두 구속을 걸 수 없다).
function write_wall(io::IO, problem::WallImpact)
    println(io, "/RWALL/PLANE/1")
    println(io, "nuri_wall")
    println(io, "# node_ID, Slide, grnod_ID1, grnod_ID2")
    println(io, integer_fields(0, 2, 5, 0))
    println(io, "# D_search, fric, Diameter, ffac, ifq")
    println(io, real_fields(0, problem.friction, 0, 0), integer_fields(0))
    println(io, "# wall point, then a second point on the normal")
    println(io, real_fields(0, 0, 0))
    println(io, real_fields(0, 0, 1))
    tied = Set(Iterators.flatten(tie.nodes for tie in problem.ties))
    write_node_group(io, 5, "wall_nodes", filter(node -> node ∉ tied, 1:total_node_count(problem)))
    println(io, "/TH/RWALL/1")
    println(io, "nuri_wall")
    println(io, rpad("DEF", 10))
    println(io, integer_fields(1))
end

# 기록의 이름. 읽을 때 이름으로 열을 찾는다.
part_record(section::Integer) = "nuri_part_$(lpad(section, 3, '0'))"
node_record(node::Integer) = "nuri_node_$(lpad(node, 8, '0'))"

# 기록할 절점: 찌그러짐을 재는 절점과 부품마다 앞과 뒤 절점. 솔버는 같은 절점을 두 번 적으면 오류를 낸다.
recorded_nodes(problem::WallImpact) =
    unique([tracked_node(problem); [node for number in eachindex(problem.parts) for node in end_nodes(problem, number)]])

function write_model(io::IO, name::AbstractString, problem::WallImpact)
    node_starts = node_offsets(problem.parts)
    sections = deck_sections(problem)
    unit_line = lpad("kg", 20) * lpad("mm", 20) * lpad("ms", 20)
    println(io, "#RADIOSS STARTER")
    println(io, "/BEGIN")
    println(io, name)
    println(io, integer_fields(DECK_VERSION, 0))
    println(io, unit_line)
    println(io, unit_line)
    println(io, "/TITLE")
    println(io, "Nuri wall impact")
    for (number, part) in enumerate(problem.parts)
        write_material(io, number, part.material)
        write_properties(io, part.mesh, sections[number], meets_solid(problem, number))
    end
    write_nodes(io, problem)
    element_offset = 0
    for (number, part) in enumerate(problem.parts)
        write_elements(io, part.mesh, sections[number], number, node_starts[number], element_offset)
        write_contact_sides(io, number, part, sections[number])
        element_offset += element_count(part.mesh)
    end
    if !isempty(problem.mass_nodes)
        write_attached_mass(io, problem, total_node_count(problem) + 1)
    end
    write_initial_speeds(io, problem, node_starts)
    if problem.has_wall
        write_wall(io, problem)
    end
    last_interface = write_contacts(io, problem)
    write_ties(io, problem, last_interface)
    write_spot_welds(io, problem, last_interface + length(problem.ties))

    println(io, "/TH/NODE/2")
    println(io, "nuri_nodes")
    println(io, rpad("DEF", 10))
    for node in recorded_nodes(problem)
        println(io, integer_fields(node, 0), node_record(node))
    end
    println(io, "/TH/PART/3")
    println(io, "nuri_parts")
    println(io, rpad("DEF", 10))
    write_number_lines(io, 1:last(last(sections)))
    println(io, "/END")
end

# 사면체의 시간 간격 하한 비율: Δt_min = 0.01 h / c
const TIME_STEP_FLOOR_RATIO = 0.01

"""
    smallest_time_step_ms(problem) -> Union{Nothing, Float64}

서로 부딪히는 솔리드의 시간 간격 하한 Δt_min = 0.01 h / c, c² = E (1 − ν) / ((1 + ν)(1 − 2ν) ρ).
부딪히는 솔리드 쌍이 없으면 nothing.

솔리드끼리 빠르게 부딪히는 면에서는 사면체의 높이가 0에 가깝게 눌리고, 그 요소 하나가 전체 시간 간격을 0으로 만든다.
하한에 닿은 요소는 그때의 모양을 기준으로 하는 작은 변형 식으로 바뀌어 시간 간격이 더 줄지 않는다.
이 식을 쓸 수 있는 요소 (Ismstr = 2)는 벽에 부딪힌 구리 막대를 13.99 mm 줄였다 (큰 변형 식 12.97 mm, 비교 값 13.1 mm).
그래서 필요한 부품에만 쓴다.
"""
function smallest_time_step_ms(problem::WallImpact)
    steps_ms = Float64[]
    for (number, part) in enumerate(problem.parts)
        if meets_solid(problem, number)
            (; youngs_modulus_Pa, poisson_ratio, density_kg_m3) = part.material
            wave_speed_m_s = sqrt(youngs_modulus_Pa * (1 - poisson_ratio) /
                                  ((1 + poisson_ratio) * (1 - 2 * poisson_ratio) * density_kg_m3))
            push!(steps_ms, TIME_STEP_FLOOR_RATIO * part.element_size_m / wave_speed_m_s * MS_PER_S)
        end
    end
    return isempty(steps_ms) ? nothing : minimum(steps_ms)
end

# 실행 설정. 구간 `segment`는 앞 구간의 끝 상태에서 이어서 end_time · segment까지 푼다.
function write_run_settings(io::IO, name::AbstractString, problem::WallImpact, save_frames::Bool, segment::Integer)
    segment_ms = problem.end_time_s * MS_PER_S
    println(io, "/RUN/$(name)/$(segment)")
    println(io, real_fields(segment * segment_ms))
    println(io, "/VERS/$(DECK_VERSION)")
    println(io, "/PRINT/-1000")
    println(io, "/TFILE/4")
    println(io, real_fields(segment_ms / 1500))
    floor_ms = smallest_time_step_ms(problem)
    if floor_ms !== nothing
        println(io, "/DT/BRICK/CST")
        println(io, real_fields(0.9, floor_ms))
    end
    if save_frames
        println(io, "/ANIM/DT")
        println(io, real_fields(0, segment_ms / problem.frame_count))
        println(io, "/ANIM/ELEM/EPSP")
        println(io, "/ANIM/ELEM/VONM")
        println(io, "/ANIM/VECT/VEL")
    end
end

settings_file(name::AbstractString, segment::Integer) = "$(name)_$(lpad(segment, 4, '0')).rad"

"""
    write_opencourant_input(directory, problem; name="part", save_frames=true) -> (model, settings)

폴더에 모델 파일과 첫 구간의 실행 설정 파일을 쓰고 두 경로를 돌려준다. OpenCourant가 없어도 쓸 수 있다.
힘과 응력은 단위계 kg, mm, ms로 바꾼다: 1 kN = 1 kg·mm/ms², 1 GPa = 1 kN/mm².
"""
function write_opencourant_input(directory::AbstractString, problem::WallImpact;
                                 name::AbstractString="part", save_frames::Bool=true)
    model_path = joinpath(directory, "$(name)_0000.rad")
    settings_path = joinpath(directory, settings_file(name, 1))
    open(io -> write_model(io, name, problem), model_path, "w")
    open(io -> write_run_settings(io, name, problem, save_frames, 1), settings_path, "w")
    return model_path, settings_path
end
