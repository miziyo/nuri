# 요소 크기를 바꿔 다시 풀어 오차를 어림하고, 크면 요소를 줄인다. 진동, 응답, 접촉 케이스가 함께 쓴다.

# 오차를 어림할 때 바꾸는 요소 크기의 비율.
const SIZE_CHECK_RATIO = 1.5

# 요소를 SIZE_CHECK_RATIO배 크게 한 해와 비교하고, 결과의 변화가 `tolerance`보다 크면 `adjustable`인 요소를 줄여 다시 푼다.
# `solve(sizes_m)`는 (결과, 판단 기록)을, `change_between(굵은 결과, 고운 결과)`는 상대 변화를, `dofs_of(결과)`는 자유도를 돌려준다.
# 답은 (고운 결과, 판단 기록, 변화, 한 단계 굵은 결과)다.
function solve_with_size_check(solve, change_between, dofs_of, sizes_m, adjustable, tolerance, max_dofs)
    coarse, _ = solve(SIZE_CHECK_RATIO .* sizes_m)
    result, step_log = solve(sizes_m)
    change = change_between(coarse, result)
    # 요소를 줄이면 자유도가 약 1.5³배가 된다.
    while any(adjustable) && change > tolerance && dofs_of(result) * SIZE_CHECK_RATIO^3 <= max_dofs
        sizes_m = [is_adjustable ? size_m / SIZE_CHECK_RATIO : size_m for (size_m, is_adjustable) in zip(sizes_m, adjustable)]
        coarse = result
        result, step_log = solve(sizes_m)
        change = change_between(coarse, result)
    end
    return result, step_log, change, coarse
end

# 요소 크기 확인의 결과를 기록한다. `quantity`는 비교한 값의 이름 (주어)이다.
function record_size_check!(log, size, quantity, change, tolerance, is_auto_size)
    text = "요소를 $(SIZE_CHECK_RATIO)배 크게 하면 $(quantity) 많아야 $(solid_percent_text(change)) 바뀜 (한도 $(solid_percent_text(tolerance)))"
    if change > tolerance
        advice = is_auto_size ? "자유도 한도에서 멈춤. [mesh] max_dofs를 키우면 더 정확함" : "요소 크기를 줄여야 함"
        text = "경고: " * text * ". " * advice
    end
    return push!(log, NuriCore.SettingDecision("mesh.element_size.final", size, is_auto_size ? :auto : :user, text; estimate=change))
end

# 자유도의 합이 한도를 넘지 않는 요소 크기 (형상마다 하나). 넘으면 풀기 전에 `adjustable`인 요소 가운데 가장 작은 것부터 키운다 (자유도는 약 1/h³에 비례한다).
# 자동 요소는 부품의 길이에 비례해서, 큰 판을 조이는 작은 너트에 자유도가 몰린다. 작은 요소부터 키우면 맞닿은 부품의 요소가 비슷해진다.
function sizes_within_dofs(shapes, sizes_m, adjustable, max_dofs)
    if max_dofs < 1
        throw(ArgumentError("max_dofs must be at least 1, got $(max_dofs)"))
    end
    # 요소 하나가 형상 전체를 덮으면 더 줄일 자유도가 없다.
    can_grow(k, size_m) = adjustable[k] && size_m < maximum(box_extent(bounding_box(shapes[k])))
    while true
        dofs = sum(3 * solid_mesh(shape, size_m).node_count for (shape, size_m) in zip(shapes, sizes_m))
        if dofs <= max_dofs || !any(can_grow(k, size_m) for (k, size_m) in enumerate(sizes_m))
            return sizes_m
        end
        growth = max(cbrt(dofs / max_dofs), 1.05)
        smallest_m = growth * minimum(size_m for (k, size_m) in enumerate(sizes_m) if can_grow(k, size_m))
        sizes_m = [can_grow(k, size_m) ? max(size_m, smallest_m) : size_m for (k, size_m) in enumerate(sizes_m)]
    end
end
