# OpenCourant의 입력 파일 두 개를 쓴다: 모델 (`이름_0000.rad`)과 실행 설정 (`이름_0001.rad`).
# 솔버 안에서는 kg, mm, ms를 쓴다. 이때 힘은 kN, 응력은 GPa, 에너지는 J이고, m/s와 mm/ms는 같다.
# 카드 형식은 OpenCourant 배포의 hm_cfg_files에 있는 공개 형식 (2022판)을 따른다.

const DECK_VERSION = 2022
const MM_PER_M = 1.0e3
const MS_PER_S = 1.0e3
const GPA_PER_PA = 1.0e-9
const KG_MM3_PER_KG_M3 = 1.0e-9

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

function write_material(io::IO, material::PowerLawPlastic)
    println(io, "/MAT/PLAS_JOHNS/1")
    println(io, "part_material")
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
function write_solid_property(io::IO)
    println(io, "/PROP/TYPE14/1")
    println(io, "part_solid")
    println(io, "# Isolid, Ismstr, Iale, Icpre, Itetra10, Inpts, Itetra4, Iframe, dn")
    println(io, integer_fields(0, 0, 0, 0, 2, 0, 0, 0), real_fields(0))
    println(io, "# qa, qb, h, Lambda, Mu")
    println(io, real_fields(0, 0, 0, 0, 0))
    println(io, "# deltaT_min, Istrain, Ihkt")
    println(io, real_fields(0), integer_fields(0, 0))
end

# 셸은 두께마다 부품 카드를 하나씩, 솔리드는 하나만 쓴다. 부품 번호와 성질 번호가 같다.
part_numbers(mesh::CrashMesh) = is_shell(mesh) ? eachindex(mesh.thicknesses_m) : Base.OneTo(1)

function write_properties(io::IO, mesh::CrashMesh)
    if is_shell(mesh)
        for (section, thickness_m) in enumerate(mesh.thicknesses_m)
            write_shell_property(io, section, thickness_m)
        end
    else
        write_solid_property(io)
    end
end

# 요소 번호는 모든 형식에 걸쳐 겹치지 않는다: 사각형, 삼각형, 사면체 순서.
function write_elements(io::IO, mesh::CrashMesh)
    quad_total = size(mesh.quads, 2)
    for part in part_numbers(mesh)
        println(io, "/PART/$(part)")
        println(io, "part_$(part)")
        println(io, integer_fields(part, 1, 0))
        quads = findall(==(part), mesh.quad_section)
        if !isempty(quads)
            println(io, "/SHELL/$(part)")
            for element in quads
                println(io, integer_fields(element, mesh.quads[:, element]...))
            end
        end
        triangles = findall(==(part), mesh.triangle_section)
        if !isempty(triangles)
            println(io, "/SH3N/$(part)")
            for element in triangles
                println(io, integer_fields(quad_total + element, mesh.triangles[:, element]...))
            end
        end
    end
    if !isempty(mesh.tetrahedra)
        println(io, "/TETRA10/1")
        for element in axes(mesh.tetrahedra, 2)
            println(io, integer_fields(element))
            println(io, integer_fields(mesh.tetrahedra[:, element]...))
        end
    end
end

# 접촉의 틈 (m): 셸은 가장 얇은 두께의 0.9배, 솔리드는 요소 크기의 1/10.
contact_gap(problem::WallImpact) =
    is_shell(problem.mesh) ? 0.9 * minimum(problem.mesh.thicknesses_m) : 0.1 * problem.element_size_m

# 부품과 부품 자신의 접촉 (TYPE7: 절점과 면, 벌칙 힘). 솔리드는 바깥 표면의 절점과 면만 쓴다.
function write_self_contact(io::IO, problem::WallImpact)
    println(io, "/INTER/TYPE7/1")
    println(io, "part_self_contact")
    println(io, "# grnod, surf, Istf, Ithe, Igap, Ibag, Idel, Icurv, Iadm")
    println(io, integer_fields(is_shell(problem.mesh) ? 5 : 7, 6, 4, 0, 0), " "^10, integer_fields(0, 0, 0, 0))
    println(io, "# Fscalegap, Gap_max, Fpenmax")
    println(io, real_fields(0, 0, 0))
    println(io, "# Stmin, Stmax, mesh_size, dtmin, Irem_gap, Irem_i2")
    println(io, real_fields(0, 0, 0, 0), integer_fields(0, 0))
    println(io, "# Stfac, Fric, Gapmin, Tstart, Tstop")
    println(io, real_fields(1, problem.friction, contact_gap(problem) * MM_PER_M, 0, 0))
    println(io, "# IBC, Inacti, VisS, VisF, Bumult")
    # Inacti = 6: 처음부터 틈 안에 있는 절점은 그 자리의 틈을 줄여 힘 없이 시작한다.
    # 고르지 않은 격자에서 작은 요소의 절점이 옆 요소의 틈 안에 있을 수 있다. 막지 않으면 없던 에너지가 생긴다.
    println(io, "       000", " "^20, integer_fields(6), real_fields(0, 0, 0))
    println(io, "# Ifric, Ifiltr, Xfreq, Iform, sens_ID, fct_IDf, AscaleF, fric_ID")
    println(io, integer_fields(0, 0), real_fields(0), integer_fields(2, 0, 0), real_fields(0), integer_fields(0))
    println(io, is_shell(problem.mesh) ? "/SURF/PART/6" : "/SURF/PART/EXT/6")
    println(io, "part_surface")
    write_number_lines(io, part_numbers(problem.mesh))
    if !is_shell(problem.mesh)
        println(io, "/GRNOD/SURF/7")
        println(io, "part_surface_nodes")
        println(io, integer_fields(6))
    end
end

# 부품이 출발할 때 벽과 떨어진 거리 (m). 벽에 닿는 첫 순간도 기록에 남게 한다.
start_gap(problem::WallImpact) = 0.01 * problem.element_size_m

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

function write_model(io::IO, name::AbstractString, problem::WallImpact)
    mesh = problem.mesh
    has_mass = !isempty(problem.mass_nodes)
    main_node = node_count(mesh) + 1
    last_node = has_mass ? main_node : node_count(mesh)
    gap_m = start_gap(problem)
    unit_line = lpad("kg", 20) * lpad("mm", 20) * lpad("ms", 20)
    println(io, "#RADIOSS STARTER")
    println(io, "/BEGIN")
    println(io, name)
    println(io, integer_fields(DECK_VERSION, 0))
    println(io, unit_line)
    println(io, unit_line)
    println(io, "/TITLE")
    println(io, "Nuri wall impact")
    write_material(io, problem.material)
    write_properties(io, mesh)

    println(io, "/NODE")
    for node in axes(mesh.nodes_m, 2)
        x, y, z = mesh.nodes_m[1, node], mesh.nodes_m[2, node], mesh.nodes_m[3, node] + gap_m
        println(io, integer_fields(node), real_fields(x * MM_PER_M, y * MM_PER_M, z * MM_PER_M))
    end
    if has_mass
        # 질량의 중심 절점은 질량을 단 절점들의 가운데에 둔다.
        x, y, z = sum(mesh.nodes_m[:, problem.mass_nodes]; dims=2) ./ length(problem.mass_nodes)
        println(io, integer_fields(main_node), real_fields(x * MM_PER_M, y * MM_PER_M, (z + gap_m) * MM_PER_M))
    end
    write_elements(io, mesh)
    if has_mass
        write_attached_mass(io, problem, main_node)
    end

    println(io, "/INIVEL/TRA/1")
    println(io, "impact_speed")
    println(io, real_fields(0, 0, -problem.speed_m_s), integer_fields(4, 0))
    write_node_group(io, 4, "all_nodes", 1:last_node)

    println(io, "/RWALL/PLANE/1")
    println(io, "nuri_wall")
    println(io, "# node_ID, Slide, grnod_ID1, grnod_ID2")
    println(io, integer_fields(0, 2, 5, 0))
    println(io, "# D_search, fric, Diameter, ffac, ifq")
    println(io, real_fields(0, problem.friction, 0, 0), integer_fields(0))
    println(io, "# wall point, then a second point on the normal")
    println(io, real_fields(0, 0, 0))
    println(io, real_fields(0, 0, 1))
    println(io, "/GRNOD/PART/5")
    println(io, "part_nodes")
    write_number_lines(io, part_numbers(mesh))
    write_self_contact(io, problem)

    println(io, "/TH/RWALL/1")
    println(io, "nuri_wall")
    println(io, rpad("DEF", 10))
    println(io, integer_fields(1))
    println(io, "/TH/NODE/2")
    println(io, "nuri_mass")
    println(io, rpad("DEF", 10))
    println(io, integer_fields(tracked_node(problem), 0), "nuri_mass")
    println(io, "/END")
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
