# MAC 면 방향은 양의 좌표축이다. 큰 면의 네모 안에 들어가는 면만 한 번 더한다.
function transport_grid(t,field,ratio)
    fine = field.mesh
    mass = (t.flow.density*fine.grid.h^2).*field.velocity_m_s
    ratio==4 && return fine,mass
    ratio in (1,2) || invalid("공유면 정수 분할만 지원합니다")
    mesh = duct_topology(t.flow,ratio)
    step = 4÷ratio
    total = zeros(mesh.count)
    counts = zeros(Int,mesh.count)
    for c in CartesianIndices(fine.cells)
        i = fine.cells[c]
        i==0 && continue
        j = mesh.cells[CartesianIndex(cld.(Tuple(c),step))]
        for slot in 1:6
            f = fine.faces[slot,i]
            f==0 && continue
            a = cld(slot,2)
            if isodd(slot)
                get(fine.cells,c-Flow.unit_offset(a),0)>0 && continue
                (c[a]-1)%step==0 || continue
            else
                c[a]%step==0 || continue
            end
            g = mesh.faces[slot,j]
            total[g] += mass[f]
            counts[g] += 1
        end
    end
    all(==(step^2),counts) || invalid("면 유량 집계 오류")
    return mesh,total
end

# 대류로 비대칭이 된 행렬에 우측 IC(0) 전처리 BiCGSTAB을 쓴다.
function transport_linear(A,b,limit;weight=nothing)
    x = zeros(length(b))
    all(iszero,b) && return x,0
    tol = 1e-11*norm(b)
    factor = Heat.incomplete_cholesky((A+transpose(A))*0.5)
    r = copy(b)
    p,v,y,z,w = (zero(b) for _ in 1:5)
    old = alpha = omega = 1.
    for step in 1:limit
        rho = dot(b,r)
        iszero(rho) && break
        beta = (rho/old)*(alpha/omega)
        @. p = r+beta*(p-omega*v)
        Heat.apply_preconditioner!(y,factor,p)
        if !isnothing(weight)
            y .-= dot(weight,y)
        end
        mul!(v,A,y)
        alpha = rho/dot(b,v)
        isfinite(alpha) || break
        @. x += alpha*y
        @. r -= alpha*v
        if norm(r)>tol
            Heat.apply_preconditioner!(z,factor,r)
            if !isnothing(weight)
                z .-= dot(weight,z)
            end
            mul!(w,A,z)
            omega = dot(w,r)/dot(w,w)
            isfinite(omega) && !iszero(omega) || break
            @. x += omega*z
            @. r -= omega*w
        end
        if norm(r)<=tol && norm(A*x-b)<=2tol
            return x,step
        end
        old = rho
    end
    invalid("에너지 BiCGSTAB 미수렴 또는 분해 실패, 반복 한도 $limit")
end

# 내부면은 i에서 j로 단 한 번 조립한다. 경계에서는 F가 외향 열용량 유량이다.
struct EnergyFace
    i::Int
    j::Int
    normal::Int
    patch::Int
    group::Int
    F::Float64
    G::Float64
    B::Float64
    feed::Bool
end

function port_condition(table,F,D,ref)
    F>=0 && return 0.,0.,false
    if table["kind"]=="inlet"
        feed = table["inflow"]=="feed"
        temp = table["temperature"]
    else
        table["backflow"]=="feed" || invalid("출구 역류 발생. 공급 온도와 backflow=feed가 필요합니다")
        feed = true
        temp = table["backflow_temperature"]
    end
    # 공급 엔탈피를 지정하면 전도와 대류의 합을 고정한다.
    return feed ? 0. : 2D,Float64(temp-ref),feed
end

function energy_faces(t,mesh,mass,ratio,upwind)
    dx = mesh.grid.h
    D = t.k*dx
    faces = EnergyFace[]
    net = zeros(maximum(mesh.cells))
    for c in CartesianIndices(mesh.cells)
        i = mesh.cells[c]
        i==0 && continue
        parent = CartesianIndex(cld.(Tuple(c),ratio))
        for slot in 1:6
            a = cld(slot,2)
            side = isodd(slot) ? -1 : 1
            j = get(mesh.cells,c+side*Flow.unit_offset(a),0)
            j>0 && side<0 && continue
            id = mesh.faces[slot,i]
            m = id==0 ? 0. : side*mass[id]
            net[i] += m
            F = t.cp*m
            if j>0
                net[j] -= m
                H = abs(F)/2
                G = upwind ? D+H : H>D ? H/tanh(H/D) : D
                push!(faces,EnergyFace(i,j,a,0,0,F,G,0.,false))
            else
                patch = t.flow.base.labels[(parent,side*a)]
                group = t.bc.owner[patch]
                if id==0
                    G,B = mixed_coefficients(t.bc.laws[group],t.k,dx,t.reference)
                    feed = false
                else
                    G,B,feed = port_condition(t.bc.tables[group],F,D,t.reference)
                end
                push!(faces,EnergyFace(i,0,side*a,patch,group,F,G,B,feed))
            end
        end
    end
    deficit = norm(net,Inf)
    deficit<=1e-7*norm(mass,Inf) || invalid("열 격자 셀 질량 불균형")
    return faces,deficit
end

function energy_matrix(faces,source)
    b = copy(source)
    diag = zeros(length(b))
    I,J,V = Int[],Int[],Float64[]
    for f in faces
        i,j = f.i,f.j
        if j>0
            left,right = f.G+f.F/2,f.G-f.F/2
            diag[i] += left
            diag[j] += right
            push!(I,i,j)
            push!(J,j,i)
            push!(V,-right,-left)
        elseif f.F<0
            diag[i] += f.G
            b[i] += (f.G-f.F)*f.B
        else
            diag[i] += f.G+f.F
            b[i] += f.B
        end
    end
    append!(I,eachindex(b))
    append!(J,eachindex(b))
    append!(V,diag)
    all(isfinite,V) && all(isfinite,b) && minimum(diag)>0 || invalid("물성 또는 경계 수치 범위 오류")
    return sparse(I,J,V),b
end

# 3개 성분을 행렬과 독립적으로 재적산한다. 모든 부호는 셀로 들어올 때 양수다.
function energy_audit(t,mesh,faces,x,source)
    dx = mesh.grid.h
    D = t.k*dx
    ref = t.reference
    adv,cond,extra = (zero(x) for _ in 1:3)
    names = t.bc.names
    heat,transport,inlet,outlet = (zeros(length(names)) for _ in 1:4)
    walls = (cell=Int[],normal=Int[],patch=Int[],group=Int[],temperature_K=Float64[],in_W=Float64[])
    supplied = incoming = outgoing = 0.
    peak_extra = 0.
    fitted = 0
    for f in faces
        i,j,F = f.i,f.j,f.F
        if j>0
            a = -F*(x[i]+x[j])/2
            q = D*(x[j]-x[i])
            e = (f.G-D)*(x[j]-x[i])
            peak_extra = max(peak_extra,abs(e))
            fitted += f.G>D
            adv[j] -= a
            cond[j] -= q
            extra[j] -= e
            extra[i] += e
        else
            g = f.group
            if g in t.bc.ports
                if F<0
                    face = f.feed ? (2D*x[i]-F*f.B)/(2D-F) : f.B
                    inlet[g] -= F
                    incoming -= F*face
                    supplied -= F*f.B
                else
                    face = x[i]
                    outlet[g] += F
                    outgoing += F*face
                end
                a = -F*face
                q = 2D*(face-x[i])
            else
                a = 0.
                q = f.B-f.G*x[i]
                push!(walls.cell,i)
                push!(walls.normal,f.normal)
                push!(walls.patch,f.patch)
                push!(walls.group,g)
                push!(walls.in_W,q)
                push!(walls.temperature_K,ref+x[i]+q/(2D))
            end
            heat[g] += q
            transport[g] += a
        end
        adv[i] += a
        cond[i] += q
    end
    cin,cout = sum(inlet),sum(outlet)
    min(cin,cout)>0 && abs(cin/cout-1)<=1e-7 || invalid("입출구 질량 불균형")
    residual = adv+cond+extra+source
    balance = sum(transport)+sum(heat)+sum(source)
    scale = max(sum(abs,heat)+sum(abs,transport)+sum(abs,source),sum(abs,walls.in_W),eps())
    ratio = abs(balance)/scale
    local_scale = max(norm(adv,Inf),norm(cond,Inf),norm(extra,Inf),norm(source,Inf),scale/length(x))
    # 순수 전도에 가까우면 셀 순열량은 0에 수렴하므로 면 규모도 포함한다.
    local_scale = max(local_scale,D*norm(x,Inf))
    cell_error = norm(residual,Inf)/local_scale
    max(ratio,cell_error)<=1e-7 || invalid("열 수지 또는 셀 잔차 과다 $ratio $cell_error")
    minimum(walls.temperature_K)>0 && all(isfinite,walls.temperature_K) || invalid("벽 절대온도 오류")
    groups = [Dict("name"=>names[g],"in_kg_s"=>inlet[g]/t.cp,"out_kg_s"=>outlet[g]/t.cp,
        "advective_in_W"=>transport[g],"conductive_in_W"=>heat[g]) for g in eachindex(names)]
    row = Dict{String,Any}("reference_K"=>ref,"supply_K"=>ref+supplied/cin,"bulk_in_K"=>ref+incoming/cin,
        "bulk_out_K"=>ref+outgoing/cout,"mass_in_kg_s"=>cin/t.cp,"mass_out_kg_s"=>cout/t.cp,
        "backflow_kg_s"=>inlet[t.bc.ports[2]]/t.cp,"advective_in_W"=>incoming,"advective_out_W"=>outgoing,
        "net_advection_in_W"=>sum(transport),"net_conduction_in_W"=>sum(heat),
        "wall_in_W"=>sum(walls.in_W),"source_W"=>sum(source),"balance_W"=>balance,
        "relative_balance"=>ratio,"max_cell_residual_W"=>norm(residual,Inf),"cell_relative"=>cell_error,
        "max_cell_advection_W"=>norm(adv,Inf),"max_cell_conduction_W"=>norm(cond,Inf),
        "max_extra_face_W"=>peak_extra,"stabilized_faces"=>fitted,"groups"=>groups,
        "wall_peak_abs_W_m2"=>norm(walls.in_W,Inf)/dx^2,"peak_cell_K"=>ref+maximum(x),
        "min_cell_K"=>ref+minimum(x),"peak_certified"=>false)
    return (;row,walls,adv,cond,extra,residual)
end

function solve_energy_faces(faces,power,peak,limit)
    A,b = energy_matrix(faces,power)
    method = "IC0-BiCGSTAB"
    shift = 0.
    if peak<0.01 && !all(iszero,b)
        # 전도 우세 시 거의 영인 상수 모드를 먼저 소거한다.
        # c=Aᵀ1, u=A1은 큰 내부 전도항끼리 빼지 않고 면에서 직접 합산한다.
        c,u = zero(b),zero(b)
        for f in faces
            if f.j>0
                u[f.i] += f.F
                u[f.j] -= f.F
            else
                c[f.i] += f.G+max(f.F,0.)
                u[f.i] += f.G+max(f.F,0.)
            end
        end
        total = sum(c)
        shift = sum(b)/total
        b .-= shift.*u
        # cᵀδ=0인 보정 공간만 푼다. 전역 수지와 실제 셀 잔차는 다시 검사한다.
        delta,steps = transport_linear(A,b,limit;weight=c./total)
        x = delta.+shift
        method = "constant-mode-projected IC0-BiCGSTAB"
    else
        x,steps = transport_linear(A,b,limit)
        all(iszero,b) && (method="uniform")
    end
    return x,steps,method,norm(A*(x.-shift)-b,Inf)
end

function transport_level(t,field,ratio;source=nothing,upwind=false)
    mesh,mass = transport_grid(t,field,ratio)
    faces,deficit = energy_faces(t,mesh,mass,ratio,upwind)
    power = isnothing(source) ? zeros(maximum(mesh.cells)) : source
    peak = norm(mass,Inf)*t.cp/(t.k*mesh.grid.h)
    x,steps,method,linear_error = solve_energy_faces(faces,power,peak,t.iterations)
    T = MixedTemperatureField(mesh.grid.origin,mesh.grid.h,mesh.cells,x.+t.reference)
    minimum(T.temperature_K)>0 && all(isfinite,T.temperature_K) || invalid("셀 절대온도 오류")
    audit = energy_audit(t,mesh,faces,x,power)
    row = audit.row
    row["probe_K"] = mixed_temperature(T,t.point)
    row["n"] = ratio*t.flow.base.divisions
    row["cells"] = length(x)
    row["spacing_m"] = mesh.grid.h
    row["iterations"] = steps
    row["linear_method"] = method
    row["peak_cell_Pe"] = peak
    row["max_cell_mass_error_kg_s"] = deficit
    row["linear_residual_W"] = linear_error
    return (;T,audit,row)
end

function energy_convergence(rows,t)
    failures = String[]
    function compare(label,v,temp)
        delta = abs.(diff(v))
        limit = temp ? t.goal : max(1e-6,0.02abs(last(v)))
        if last(delta)>limit || last(delta)>max(first(delta),temp ? 1e-9 : 1e-8)
            push!(failures,"$label 변화 $(last(delta)), 상한 $limit, 직전 $(first(delta))")
        end
        return last(delta)
    end
    for key in ("bulk_out_K","probe_K")
        last(rows)["change_"*key] = compare(key,[r[key] for r in rows],true)
    end
    for i in eachindex(t.bc.names)
        i in t.bc.ports && continue
        last(rows)["groups"][i]["change_W"] = compare(t.bc.names[i]*" W",
            [r["groups"][i]["conductive_in_W"] for r in rows],false)
    end
    return failures
end

function transport_flow(t)
    field,details = t.field,t.details
    if isnothing(field)
        flow = solve_stl_duct(t.prepared;require_finest=true)
        flow.checks["state"]=="observables_stable" || invalid("유동 격자 미수렴 $(flow.checks["unmet"])")
        field = flow.result
        details = check_transport_field(field,t.flow,t.capacity,t.k)
    end
    return field,details
end

function solve_transport(prepared)
    t = prepared.transport
    field,details = transport_flow(t)
    rows = Dict{String,Any}[]
    final = nothing
    for r in (1,2,4)
        final = transport_level(t,field,r)
        push!(rows,final.row)
    end
    failures = energy_convergence(rows,t)
    checks = copy(last(rows))
    checks["energy_levels"] = rows
    checks["unmet"] = failures
    checks["state"] = isempty(failures) ? "observables_stable" : "refinement_required"
    checks["flow_source"] = prepared.plan["flow_source"]
    checks["flow_residual"] = details.error
    checks["Re_bound"] = details.re
    checks["flow_m3_s"] = details.q
    checks["pressure_drop_Pa"] = details.pressure_drop_Pa
    checks["scope"] = "같은 MAC 장에서 열 격자만 비교합니다. 국부 피크와 유동 오차는 보증하지 않습니다. 대류 열량은 공급 기준 온도 대비이며 전도는 유체로 유입이 양입니다."
    return (;result=final.T,audit=final.audit,checks,plan=prepared.plan)
end

"""
    write_energy_field(path, solved)

활성 셀 순서로 온도와 각 성분의 순유입을 기록한다. 벽면은 셀 번호와 ±축으로 식별한다.
벽에서 유체로 들어오는 열량 Q [W]와 고체에 대한 반대 부호 열량 −Q [W]를 함께 쓴다.
"""
function write_energy_field(path,solved)
    if ispath(path) || islink(path) || !endswith(path,".toml")
        invalid("열 수송장은 새 .toml 파일에만 저장합니다")
    end
    T,a = solved.result,solved.audit
    walls = Dict{String,Any}(string(k)=>v for (k,v) in pairs(a.walls))
    walls["solid_in_W"] = -a.walls.in_W
    walls["area_m2"] = T.spacing_m^2
    data = Dict{String,Any}("schema"=>"nuri-duct-energy-v1","units"=>"SI","state"=>solved.checks["state"],
        "case"=>solved.plan["case"],"flow_case"=>solved.plan["flow_case"],"origin_m"=>collect(T.origin_m),
        "dims"=>collect(size(T.cell_id)),"spacing_m"=>T.spacing_m,"active"=>findall(>(0),vec(T.cell_id)),
        "temperature_K"=>T.temperature_K,"reference_K"=>solved.plan["reference_K"],"wall"=>walls,
        "boundaries"=>solved.plan["thermal_boundaries"],"advective_in_W"=>a.adv,
        "conductive_in_W"=>a.cond,"numerical_in_W"=>a.extra,"residual_W"=>a.residual)
    open(io->TOML.print(io,data;sorted=true),path,"w")
end
