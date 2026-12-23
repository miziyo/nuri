# OpenCourant의 시간 기록 CSV와 화면 출력을 읽는다. CSV는 배포에 든 th_to_csv가 만든다.

# 따옴표로 묶인 CSV 머리줄을 이름 목록으로 나눈다.
csv_header_names(line::AbstractString) = [strip(field, [' ', '"']) for field in split(strip(line), ",")]

# 이름이 정확히 같은 열의 번호
function energy_column(names, wanted::AbstractString)
    column = findfirst(==(wanted), names)
    if column === nothing
        throw(ErrorException("OpenCourant history has no column $(repr(wanted)); is this a supported version?"))
    end
    return column
end

# 물체 이름 `object`가 든 첫 열의 번호. 절점 열의 이름은 "묶음 이름, 절점 번호, 절점 이름"이다. 한 물체의 열은 정해진 순서로 놓인다.
function first_object_column(names, object::AbstractString)
    column = findfirst(name -> occursin(object, name), names)
    if column === nothing
        throw(ErrorException("OpenCourant history has no columns for $(repr(object)); is this a supported version?"))
    end
    return column
end

"""
    read_opencourant_history(path, problem) -> CrashHistory

`th_to_csv`가 만든 CSV를 읽어 SI 단위로 바꾼다.

벽의 열은 접선·법선 충격량 (FNX, FNY, FNZ, …), 질량의 열은 변위와 속도 (DX, DY, DZ, VX, VY, VZ)다.
법선이 +z이므로 벽 충격량은 J = |FNZ|, 찌그러짐은 −DZ에서 처음 틈을 뺀 값이다.
단 질량이 없으면 속도는 절점 값 대신 부품 전체의 평균 v = −P_z / m이다 (절점 하나는 진동이 크다).
"""
function read_opencourant_history(path::AbstractString, problem::WallImpact)
    lines = readlines(path)
    if length(lines) < 3
        throw(ErrorException("OpenCourant history $(path) has no time records"))
    end
    names = csv_header_names(lines[1])
    records = Vector{Float64}[]
    for line in lines[2:end]
        values = [parse(Float64, field) for field in split(line, ",") if !isempty(strip(field))]
        if !isempty(values)
            push!(records, values)
        end
    end
    mass = first_object_column(names, node_record(tracked_node(problem)))
    if any(record -> length(record) < mass + 5, records)
        throw(ErrorException("OpenCourant history $(path) has incomplete records"))
    end
    column(index) = [record[index] for record in records]
    energy(name) = column(energy_column(names, name))

    kinetic_J = energy("KINETIC ENERGY") + energy("ROTATION ENERGY")
    gap_m = start_gap(problem)
    displacement_m = -column(mass + 2) ./ MM_PER_M .- gap_m
    velocity_m_s = -column(mass + 5)
    if isempty(problem.mass_nodes)
        velocity_m_s = -energy("Z-MOMENTUM") ./ energy("MASS")
    end
    wall_impulse_N_s = zeros(length(records))
    if problem.has_wall
        wall_impulse_N_s = abs.(column(first_object_column(names, "nuri_wall") + 2))
    end
    # 부품의 내부 에너지: 두께마다 나눈 `/PART`의 합
    part_energy_J = zeros(length(records), length(problem.parts))
    shortening_m = zeros(length(records), length(problem.parts))
    for (number, sections) in enumerate(deck_sections(problem))
        for section in sections
            part_energy_J[:, number] += column(first_object_column(names, part_record(section)))
        end
        front_mm, rear_mm = map(node -> column(first_object_column(names, node_record(node)) + 2), end_nodes(problem, number))
        shortening_m[:, number] = (front_mm - rear_mm) ./ MM_PER_M
    end
    return CrashHistory(column(energy_column(names, "time")) ./ MS_PER_S, energy("INTERNAL ENERGY"), kinetic_J,
                        energy("CONTACT ENERGY"), energy("EXTERNAL WORK"), energy("HOURGLASS ENERGY"),
                        wall_impulse_N_s, displacement_m, velocity_m_s, part_energy_J, shortening_m,
                        weld_records(records, names, problem)...)
end

# 용접점마다 (떼는 힘, 미끄러뜨리는 힘, 붙어 있는지). 스프링의 열은 OFF (1 = 붙음, 0 = 떨어짐), FX, FY, FZ (kN) 순서로 시작한다.
function weld_records(records, names, problem::WallImpact)
    elements = collect(Iterators.flatten(weld_elements(problem)))
    tension_N, shear_N = zeros(length(records), length(elements)), zeros(length(records), length(elements))
    is_intact = trues(length(records), length(elements))
    for (weld, element) in enumerate(elements)
        first_column = first_object_column(names, weld_record(element))
        for (row, record) in enumerate(records)
            off, axial_kN, y_kN, z_kN = record[first_column:first_column+3]
            is_intact[row, weld] = off != 0
            tension_N[row, weld] = N_PER_KN * axial_kN
            shear_N[row, weld] = N_PER_KN * sqrt(y_kN^2 + z_kN^2)
        end
    end
    return tension_N, shear_N, Matrix{Bool}(is_intact)
end

# 화면 출력의 마지막 "DM/M=" 값: 솔버가 더한 질량의 비율. 없으면 0이다.
function added_mass_from_log(text::AbstractString)
    fraction = 0.0
    for found in eachmatch(r"DM/M=\s*([0-9.Ee+-]+)", text)
        fraction = parse(Float64, found.captures[1])
    end
    return fraction
end

# 출력 파일에서 ERROR로 시작하는 설명을 최대 `limit`줄 모은다.
function error_lines(text::AbstractString; limit::Integer=12)
    lines = split(text, '\n')
    first_error = findfirst(line -> occursin(r"ERROR ID|ERROR TRAPPED|\*\* ERROR", line), lines)
    if first_error === nothing
        return join(last(lines, limit), "\n")
    end
    return join(lines[first_error:min(first_error + limit - 1, length(lines))], "\n")
end
