# 직접 전달 의존성을 깊이 우선으로 방문하여 출력 평가 순서를 구한다.
# 방문 중인 블록을 다시 만나면 대수 루프이며, 완료한 블록은 재방문하지 않는다.

function visit_block!(system, i, order, active, done)
    if done[i]
        return
    end
    cycle = findfirst(==(i), active)
    if !isnothing(cycle)
        throw(ArgumentError("algebraic loop: $(join(system.names[active[cycle:end]], ", "))"))
    end
    push!(active, i)
    # 현재 입력에 의존하는 출력은 상류 출력을 먼저 계산해야 한다.
    # 적분기는 이미 주어진 현재 상태만 출력하므로 그 경계에서 순환 의존성이 끊긴다.
    # 대수 루프는 서로의 현재 출력을 동시에 요구하므로 이 순차 평가로 풀 수 없다.
    if has_direct_feedthrough(system.blocks[i])
        for port in 1:n_inputs(system.blocks[i])
            visit_block!(system, system.connections[(i, port)][1], order, active, done)
        end
    end
    pop!(active)
    done[i] = true
    push!(order, i)
end

function execution_order(system)
    for (i, block) in enumerate(system.blocks)
        for port in 1:n_inputs(block)
            if !haskey(system.connections, (i, port))
                throw(ArgumentError("unconnected input $(system.names[i]):$port"))
            end
        end
    end
    order = Int[]
    active = Int[]
    done = falses(length(system.blocks))
    for i in eachindex(system.blocks)
        visit_block!(system, i, order, active, done)
    end
    return order
end
