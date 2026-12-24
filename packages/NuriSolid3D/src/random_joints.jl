# 불규칙하게 흔들릴 때 조립품의 이음이 버티는지 본다. 한 진동수로 흔들 때의 규칙 (`overloaded_contact_share`)을 1σ의 배수로 바꾼 것이다.

# 접촉의 한 점에서 끄는 힘의 방향을 보는 수. 크기의 오차는 많아야 1 − cos(π/36) ≈ 0.4%다.
const SHEAR_DIRECTION_COUNT = 36
# 접촉 전체의 끄는 힘은 공 위에 고르게 놓은 방향마다 본다. 크기의 오차는 많아야 약 1%다.
const TOTAL_DIRECTION_COUNT = 400

"""
    overloaded_contact_share(response::RandomResponse{SolidAssembly}, contact_state) -> Float64

불규칙한 흔들림이 이음의 가정 (떨어지거나 미끄러지지 않음)을 넘는 넓이의 비율. 떨어질 수 있는 접촉 가운데 가장 큰 값이다.
다음 가운데 하나면 센다. 흔들리는 힘의 최대는 1σ의 $(round(Int, PEAK_SIGMA_COUNT))배로 본다.

- 흔들리는 법선 응력의 최대가 누르는 압력보다 크다.
- 마찰: 어느 방향 d에서 (d 방향의 접선 응력 − μ × 압력의 흔들림)의 최대가 μp보다 크다. 두 값의 상관이 들어간다. 일정한 접선 응력은 넣지 않는다.
- 마찰: 접촉 전체의 힘에서, 일정한 접선 힘까지 넣어 같은 규칙을 넘는다. 이때는 비율이 1이다.
"""
function overloaded_contact_share(response::RandomResponse{SolidAssembly}, contact_state::ContactSolution)
    assembly = solved_problem(response)
    fields = Matrix(transpose(response.fields[:, free_dofs(assembly)]))
    numberings = part_numberings(assembly.parts)
    shares = [overloaded_share(pair, contact_rows(pair, numberings), connected, summary, fields, response.moments[1])
              for (pair, connected, summary) in zip(assembly.pairs, assembly.connected, contact_state.contacts) if pair.kind != :bonded]
    return maximum(shares; init=0.0)
end

# 흔들리는 양 하나의 최대. `row`는 모양마다의 크기, `moment`는 모양의 크기의 공분산이다.
largest_swing(row, moment) = PEAK_SIGMA_COUNT * sqrt(max(dot(row, moment, row), 0.0))

# 끄는 힘이 어느 방향에서 그때의 마찰 한도를 넘는지. `shaking_shear`는 [성분, 모양], `shear`는 일정한 몫이다.
slips_in_random(friction_coefficient, pressing, shaking_pressing, shear, shaking_shear, moment, directions) =
    any(directions) do direction
        swing = transpose(shaking_shear) * collect(direction) .- friction_coefficient .* shaking_pressing
        return dot(shear, direction) + largest_swing(swing, moment) > friction_coefficient * pressing
    end

# 공 위에 고르게 놓은 방향 (피보나치 격자).
function sphere_directions(count::Integer)
    return map(1:count) do k
        height = 1 - (2 * k - 1) / count
        angle = pi * (3 - sqrt(5)) * k
        return (sqrt(1 - height^2) * cos(angle), sqrt(1 - height^2) * sin(angle), height)
    end
end

function overloaded_share(pair::ContactPair, all_rows, connected, summary::ContactSummary, fields::Matrix{Float64}, moment::Matrix{Float64})
    overloaded_m2, pressed_m2, pressed_n, shape_count = 0.0, 0.0, 0.0, size(fields, 2)
    shaking_pressed_n, steady_shear_n, shaking_shear_n = zeros(shape_count), zeros(3), zeros(3, shape_count)
    row_count = rows_per_point(pair.kind)
    plane = [(cospi(2 * k / SHEAR_DIRECTION_COUNT), sinpi(2 * k / SHEAR_DIRECTION_COUNT)) for k in 1:SHEAR_DIRECTION_COUNT]
    for (patch, rows, is_joined, pressures, shears) in zip(pair.patches, all_rows, connected, summary.pressures_pa, summary.shear_pa)
        if !any(is_joined)
            continue
        end
        # A가 B를 미는 힘과 끄는 힘은 벌어진 변위를 되돌리는 쪽이다. [접촉의 식, 모양]
        tractions = -pair.stiffness_pa_m .* reduce(hcat, [gap_changes(rows, field) for field in eachcol(fields)])
        for point in findall(is_joined)
            weight_m2 = patch.weights_m2[point]
            first_row = row_count * (point - 1) + 1
            shaking_pressure = tractions[first_row, :]
            is_overloaded = largest_swing(shaking_pressure, moment) > pressures[point]
            if pair.kind == :friction
                shaking_shear = tractions[(first_row + 1):(first_row + 2), :]
                is_overloaded |= slips_in_random(pair.friction_coefficient, pressures[point], shaking_pressure, (0.0, 0.0), shaking_shear, moment, plane)
                directions = row_directions(pair.kind, patch.normals[point])
                shaking_shear_n .+= weight_m2 .* (hcat(collect(directions[2]), collect(directions[3])) * shaking_shear)
                steady_shear_n .+= weight_m2 .* collect(shears[point])
            end
            pressed_n += weight_m2 * pressures[point]
            shaking_pressed_n .+= weight_m2 .* shaking_pressure
            pressed_m2 += weight_m2
            overloaded_m2 += is_overloaded ? weight_m2 : 0.0
        end
    end
    if pressed_m2 == 0
        return 0.0
    end
    slides = pair.kind == :friction && slips_in_random(pair.friction_coefficient, pressed_n, shaking_pressed_n, steady_shear_n, shaking_shear_n, moment,
                                                       sphere_directions(TOTAL_DIRECTION_COUNT))
    return slides ? 1.0 : overloaded_m2 / pressed_m2
end
