# 막대의 힘과 응력, 받침의 힘, 눌린 막대의 좌굴 확인.

"""
    beam_end_forces(solution, number) -> (MemberForces, MemberForces)

막대 요소의 두 끝을 자른 단면의 힘. 요소의 평형 F = K_e u_e − f_e에서 얻으므로 끝의 값은 정확하다.
뒤쪽 끝에서는 F의 부호를 바꾼다 (앞쪽 재료가 뒤쪽을 당기는 힘).
"""
function beam_end_forces(solution::ThinSolution, number::Integer)
    beam = solution.mesh.beams[number]
    stiffness, load = beam_matrices(solution.model, beam)
    forces = stiffness * (beam_rotation(beam.axes) * solution.u[beam_dofs(beam)]) .- load
    return MemberForces((-forces[1:6])...), MemberForces(forces[7:12]...)
end

"""
    SupportReaction(name, position_m, force_n, torque_n_m)

받침이 구조에 주는 힘과 모멘트. 점을 받치면 점마다 하나이고 이름은 `"point 3"`이다. 변, 관의 끝, 껍질을 받치면 받침마다 하나이고 이름은 `"fixed 2"`다.
모멘트는 `position_m` (점의 자리나 받친 절점의 평균 자리) 둘레의 값이다.
"""
struct SupportReaction
    name::String
    position_m::Point3
    force_n::Point3
    torque_n_m::Point3
end

"""
    support_reactions(solution) -> Vector{SupportReaction}

두 받침이 함께 잡은 절점의 힘은 앞의 받침에 넣는다.
"""
function support_reactions(solution::ThinSolution)
    (; model, mesh) = solution
    counted = Set{Int}()
    found = SupportReaction[]
    for (index, support) in enumerate(model.supports)
        nodes = [node for node in place_nodes(mesh, model, support.place) if node ∉ counted]
        union!(counted, nodes)
        if !isempty(support.place.points)
            append!(found, [total_reaction(solution, "point $(node)", [node]) for node in nodes])
        elseif !isempty(nodes)
            push!(found, total_reaction(solution, "fixed $(index)", nodes))
        end
    end
    return found
end

function total_reaction(solution::ThinSolution, name::AbstractString, nodes)
    places = solution.mesh.coordinates_m[nodes]
    center = scale3(reduce(add3, places), 1 / length(places))
    force = torque = (0.0, 0.0, 0.0)
    for (node, place) in zip(nodes, places)
        values = solution.reactions[node_dofs(node)]
        own = Tuple(values[1:3])
        force = add3(force, own)
        torque = add3(torque, add3(cross3(sub3(place, center), own), Tuple(values[4:6])))
    end
    return SupportReaction(name, center, force, torque)
end

# 막대 묶음 하나의 결과: 가장 큰 응력, 가장 크게 당기는 힘과 미는 힘, 가장 큰 모멘트. `*_at_m`은 그 자리다.
struct BeamPartResult
    name::String
    stress_pa::Float64
    stress_at_m::Point3
    tension_n::Float64
    compression_n::Float64
    bending_n_m::Float64
    torsion_n_m::Float64
end

function beam_part_results(solution::ThinSolution)
    (; model, mesh) = solution
    return map(enumerate(model.beams)) do (part, beam_part)
        stress_pa, stress_at_m = -1.0, (0.0, 0.0, 0.0)
        tension_n = compression_n = bending_n_m = torsion_n_m = 0.0
        for number in findall(beam -> beam.part == part, mesh.beams)
            for (node, forces) in zip(mesh.beams[number].nodes, beam_end_forces(solution, number))
                value_pa = largest_section_stress(beam_part.section, forces)
                if value_pa > stress_pa
                    stress_pa, stress_at_m = value_pa, mesh.coordinates_m[node]
                end
                tension_n = max(tension_n, forces.normal_n)
                compression_n = max(compression_n, -forces.normal_n)
                bending_n_m = max(bending_n_m, hypot(forces.bending_y_n_m, forces.bending_z_n_m))
                torsion_n_m = max(torsion_n_m, abs(forces.torsion_n_m))
            end
        end
        return BeamPartResult(beam_part.name, stress_pa, stress_at_m, tension_n, compression_n, bending_n_m, torsion_n_m)
    end
end

"""
    column_checks(solution) -> Vector{(part, points, compression_n, critical_n)}

눌린 막대마다 미는 힘 P와 두 끝이 핀인 기둥의 좌굴 하중 (Euler)

    P_cr = π² E I_min / L²

을 견준다. L은 이음점 사이의 길이다. 끝이 회전을 막으면 실제 좌굴 하중은 이보다 크다. 옆으로 밀리는 뼈대에서는 이보다 작을 수 있다.
"""
function column_checks(solution::ThinSolution)
    (; model, mesh) = solution
    compression = zeros(length(mesh.members))
    parts = zeros(Int, length(mesh.members))
    for (number, beam) in enumerate(mesh.beams)
        parts[beam.member] = beam.part
        ends = beam_end_forces(solution, number)
        compression[beam.member] = max(compression[beam.member], -ends[1].normal_n, -ends[2].normal_n)
    end
    return map(findall(>(0), compression)) do member
        part = model.beams[parts[member]]
        first_point, last_point = mesh.members[member]
        length_m = norm3(sub3(mesh.coordinates_m[last_point], mesh.coordinates_m[first_point]))
        weakest_m4 = min(part.section.second_moment_y_m4, part.section.second_moment_z_m4)
        return (part=part.name, points=mesh.members[member], compression_n=compression[member],
                critical_n=pi^2 * part.material.youngs_modulus_pa * weakest_m4 / length_m^2)
    end
end
