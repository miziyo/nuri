# 회전 대칭인 유한 원형 직관. s는 실제 유입단에서 측정한다.
function round_config(input)
    allowed(input,("name","units","model","pipe","fluid","wall","external","resolution"))
    physics_input(input)
    get(input,"units","")=="SI" || invalid("units = SI가 필요합니다")
    get(input,"model","")=="round_developed" || invalid("완전발달 원형 직관만 지원합니다")
    title = get(input,"name","")
    title isa String && 0<length(strip(title))<=70 && !any(iscntrl,title) || invalid("한 줄 이름이 필요합니다")
    pipe = get(input,"pipe",nothing)
    allowed(pipe,("length_unit","inner_diameter","outer_diameter","length","start","axis"))
    unit = get(pipe,"length_unit","")
    unit in ("mm","m") || invalid("길이 단위는 m 또는 mm입니다")
    scale = unit=="mm" ? .001 : 1.
    R = positive(pipe,"inner_diameter")*scale/2
    B = positive(pipe,"outer_diameter")*scale/2
    L = positive(pipe,"length")*scale
    1e-7<=R<B<=100 && B-R>=1e-5R && 1e-6<=L<=1e4 || invalid("반경, 양의 두께 또는 길이 범위 오류")
    origin = scale*vector3(get(pipe,"start",nothing),"start")
    axis = frame_direction(get(pipe,"axis",nothing),"axis")
    eps(maximum(abs,origin)+L+B)<1e-9min(R,B-R,L) || invalid("원점에 비해 치수 정밀도 부족")
    fluid = get(input,"fluid",nothing)
    allowed(fluid,("density_kg_m3","viscosity_m2_s","heat_capacity_J_kgK","conductivity_W_mK",
        "inlet_K","pressure_drop_Pa","flow_m3_s","outlet_pressure_Pa"))
    rho = positive(fluid,"density_kg_m3")
    nu = positive(fluid,"viscosity_m2_s")
    cp = positive(fluid,"heat_capacity_J_kgK")
    k = positive(fluid,"conductivity_W_mK")
    Tin = positive(fluid,"inlet_K")
    pout = haskey(fluid,"outlet_pressure_Pa") ? positive(fluid,"outlet_pressure_Pa") : 101325.
    wall = get(input,"wall",nothing)
    allowed(wall,("conductivity_W_mK",))
    ks = positive(wall,"conductivity_W_mK")
    ext = get(input,"external",nothing)
    ext isa AbstractDict || invalid("외벽 열 경계 필요")
    kind = get(ext,"kind","")
    h = q = 0.
    Te = Tin
    if kind=="flux"
        allowed(ext,("kind","inward_W_m2"))
        q = number(ext,"inward_W_m2")
    elseif kind=="temperature"
        allowed(ext,("kind","temperature_K"))
        Te = positive(ext,"temperature_K")
    elseif kind=="convection"
        allowed(ext,("kind","ambient_K","film_W_m2K"))
        Te = positive(ext,"ambient_K")
        h = positive(ext,"film_W_m2K")
    else
        invalid("외벽에 flux, temperature, convection 중 하나를 지정하세요")
    end
    count(key->haskey(fluid,key),("pressure_drop_Pa","flow_m3_s"))==1 || invalid("압력차와 유량 중 하나만 지정하세요")
    resistance = 8rho*nu*L/(π*R^4)
    dp = haskey(fluid,"pressure_drop_Pa") ? number(fluid,"pressure_drop_Pa") : number(fluid,"flow_m3_s")*resistance
    isfinite(dp) && !iszero(dp) && isfinite(pout+abs(dp)) || invalid("유한한 비영 구동이 필요합니다")
    # 좌표축을 관축에 맞춘 뒤 기존 pipe3d의 원통과 벽, 공급·배출 단면 계약을 검사한다.
    shape = Dict{String,Any}("type"=>"cylinder","axis"=>[0,0,1],"center"=>[0.,0.,L/2],"radius"=>R,"length"=>L)
    geom = duct_geometry(Dict("geometry"=>Dict("shapes"=>[shape])))
    bc(p) = Dict("type"=>"pressure","pressure"=>p)
    flow = Dict("mode"=>"steady","regime"=>"laminar","incompressible"=>true,"fully_developed"=>true)
    data = duct_conditions(Dict("flow"=>flow,"fluid"=>Dict("density"=>rho,"viscosity"=>nu),
        "boundary"=>Dict("z_min"=>bc(abs(dp)),"z_max"=>bc(0.),"outer"=>"wall")),geom)
    U = data.drive*R^2/(8data.mu)
    Re = 2R*U/nu
    0<Re<=1800 || invalid("완전발달 층류 검증 범위 0 < Re ≤ 1800 초과")
    inlet = dp>0 ? origin : origin+L*axis
    direction = sign(dp)*axis
    mode = get(input,"resolution",Dict())
    allowed(mode,("cost","temperature_goal_K"))
    cost = get(mode,"cost","standard")
    cost in ("small","standard") || invalid("cost는 small 또는 standard입니다")
    goal = haskey(mode,"temperature_goal_K") ? positive(mode,"temperature_goal_K") : 0.1
    return (;title,R,B,L,axis,origin,inlet,direction,rho,nu,cp,k,Tin,pout,ks,kind,h,q,Te,dp,U,Re,cost,goal)
end

# 외벽의 고체 반 셀과 대류 막을 직렬로 합친다. 온도 미지수는 T - Tin.
function round_outer(c,dr,dz)
    area = 2π*c.B*dz
    half = log1p(dr/(2c.B-dr))/(2π*c.ks*dz)
    c.kind=="flux" && return (;area,half,G=0.,load=c.q*area)
    G = inv(half+(c.kind=="convection" ? 1/(c.h*area) : 0.))
    return (;area,half,G,load=G*(c.Te-c.Tin))
end

function round_level(c,nf,ns,nz)
    R,B,L = c.R,c.B,c.L
    df,ds,dz = R/nf,(B-R)/ns,L/nz
    n = nf+ns
    id(i,j) = i+n*(j-1)
    edge = vcat(collect(range(0.,R;length=nf+1)),collect(range(R,B;length=ns+1))[2:end])
    r = (edge[1:end-1]+edge[2:end])/2
    area = π*diff(edge.^2)
    # 포물선의 환대별 면적 평균. 중심값×면적으로 유량을 근사하지 않는다.
    u = [2c.U*(1-(edge[i]^2+edge[i+1]^2)/(2R^2)) for i in 1:nf]
    rates = area[1:nf].*u
    flux = sum(rates)
    cap = c.rho*c.cp*rates
    outer = round_outer(c,ds,dz)
    rf = df/(4π*R*c.k*dz)
    rs = log1p(ds/(2R))/(2π*c.ks*dz)
    faces = EnergyFace[]
    radial = zeros(n-1)
    for i in 1:n-1
        radial[i] = i<nf ? 2π*edge[i+1]*c.k*dz/df :
            i==nf ? inv(rf+rs) : 2π*c.ks*dz/log(r[i+1]/r[i])
    end
    pe = 0.
    for i in 1:n
        adv = i<=nf ? cap[i] : 0.
        axial = (i<=nf ? c.k : c.ks)*area[i]/dz
        # 1차원 일정 계수 이류-확산의 지수 맞춤. 큰 Pe에서도 음의 이웃 계수를 피한다.
        a = adv/(2axial)
        G = iszero(a) ? axial : adv/(2tanh(a))
        pe = max(pe,2a)
        if i<=nf
            b = Dict("kind"=>"inlet","inflow"=>"feed","temperature"=>c.Tin)
            conduct,feed,flag = port_condition(b,-adv,axial,c.Tin)
            push!(faces,EnergyFace(id(i,1),0,-3,0,1,-adv,conduct,feed,flag))
            push!(faces,EnergyFace(id(i,nz),0,3,0,2,adv,0.,0.,false))
        end
        for j in 1:nz
            if j<nz
                push!(faces,EnergyFace(id(i,j),id(i,j+1),3,0,0,adv,G,0.,false))
            end
            if i<n
                push!(faces,EnergyFace(id(i,j),id(i+1,j),1,0,0,0.,radial[i],0.,false))
            else
                push!(faces,EnergyFace(id(i,j),0,1,0,3,0.,outer.G,outer.load,false))
            end
        end
    end
    # 축 면적 0, 고체 양 끝 단열. 출구 확산 0. 공급 엔탈피가 입구 총 열유량을 정한다.
    A,b = energy_matrix(faces,zeros(n*nz))
    x = all(iszero,b) ? zero(b) : A\b
    all(isfinite,x) && minimum(x)+c.Tin>0 || invalid("온도 해가 비유한 값이거나 절대온도가 양수가 아닙니다")
    θ = reshape(x,n,nz)
    z = ((1:nz).-0.5)*dz
    p = c.pout .+ abs(c.dp).*(1 .- z/L)
    bulk = vec(transpose(θ[1:nf,:])*rates)/flux
    Q = (θ[nf+1,:]-θ[nf,:])/(rf+rs)
    Tw = θ[nf,:]+rf*Q
    Qf = (Tw-θ[nf,:])/rf
    Qs = (θ[nf+1,:]-Tw)/rs
    extW = outer.load .- outer.G*θ[end,:]
    To = θ[end,:]+outer.half*extW
    all(isfinite,To) && minimum(To)+c.Tin>0 || invalid("외벽 절대온도가 양수가 아닙니다")
    enthalpy = dot(cap,θ[1:nf,end])
    # 조립과 별도로 면의 부호를 따라 셀마다 재적산한다.
    balances = zeros(length(x))
    for f in faces
        if f.j>0
            power = f.G*(x[f.i]-x[f.j])+0.5*f.F*(x[f.i]+x[f.j])
            balances[f.j] += power
        else
            power = (max(f.F,0.)+f.G)*x[f.i]-f.B
        end
        balances[f.i] -= power
    end
    scale = max(sum(abs,extW),sum(abs,Q),abs(enthalpy),1e-9)
    mass = c.rho*(flux-π*R^2*c.U)
    shear = 4c.rho*c.nu*c.U/R
    mech = abs(c.dp)*flux
    dissipation = 8π*c.rho*c.nu*c.U^2*L
    residuals = [sum(extW)-enthalpy,sum(Qf)-enthalpy,sum(extW)-sum(Qs),
        sum(Qf)-sum(Qs),norm(A*x-b,Inf),norm(balances,Inf),maximum(abs,Qf-Qs)]
    all(isfinite,(flux,pe,mech,dissipation,enthalpy,scale)) &&
        abs(mass)<=1e-10*c.rho*flux && abs(mech-dissipation)<=1e-10mech &&
        maximum(abs,residuals)<=1e-7scale || invalid("원관 질량·동력·계면 또는 열 수지 실패")
    row = Dict{String,Any}("fluid_radial"=>nf,"wall_radial"=>ns,"axial"=>nz,"cells"=>n*nz,
        "dz_m"=>dz,"fluid_dr_m"=>df,"wall_dr_m"=>ds,"peak_cell_Pe"=>pe,
        "flow_m3_s"=>sign(c.dp)*flux,"mass_rate_kg_s"=>c.rho*flux,"mass_residual_kg_s"=>mass,
        "pressure_drop_Pa"=>c.dp,"wall_shear_abs_Pa"=>shear,"pressure_power_W"=>mech,
        "viscous_dissipation_W"=>dissipation,"power_residual_W"=>mech-dissipation,
        "momentum_residual_N"=>π*R^2*abs(c.dp)-2π*R*L*shear,
        "fluid_volume_m3"=>sum(area[1:nf])*L,"solid_volume_m3"=>sum(area[nf+1:end])*L,
        "interface_area_m2"=>2π*R*L,"outside_area_m2"=>outer.area*nz,
        "bulk_out_K"=>c.Tin+last(bulk),"interface_mean_K"=>c.Tin+sum(Tw)/nz,
        "outer_mean_K"=>c.Tin+sum(To)/nz,"interface_to_fluid_W"=>sum(Qf),
        "interface_to_solid_W"=>-sum(Qs),"external_in_W"=>sum(extW),"enthalpy_change_W"=>enthalpy,
        "total_balance_W"=>residuals[1],"fluid_balance_W"=>residuals[2],"solid_balance_W"=>residuals[3],
        "interface_balance_W"=>residuals[4],"linear_residual_W"=>residuals[5],
        "max_cell_residual_W"=>residuals[6],"max_interface_residual_W"=>residuals[7],
        "sample_peak_flux_W_m2"=>maximum(abs,Q)/(2π*R*dz),"peak_certified"=>false)
    return (;row,nf,ns,nz,r,edge,area,z,p,u,rates,T=θ.+c.Tin,Tw=Tw.+c.Tin,To=To.+c.Tin,
        bulk=bulk.+c.Tin,Q,Qf,Qs,extW,dz)
end

function solve_round3d(input)
    c = round_config(input)
    base = c.cost=="small" ? (4,2,12) : (8,4,32)
    levels = [round_level(c,(m.*base)...) for m in (1,2,4)]
    rows = [lev.row for lev in levels]
    unmet = String[]
    metrics = Dict{String,Any}[]
    for key in ("bulk_out_K","interface_mean_K","outer_mean_K","interface_to_fluid_W","external_in_W")
        change = abs.(diff([row[key] for row in rows]))
        temp = endswith(key,"_K")
        limit = temp ? c.goal : max(1e-6,0.02abs(rows[end][key]))
        ok = last(change)<=limit && last(change)<=max(first(change),temp ? 1e-9 : 1e-8)
        push!(metrics,Dict("quantity"=>key,"previous"=>first(change),"change"=>last(change),"limit"=>limit,"stable"=>ok))
        ok || push!(unmet,"$key 변화 $(last(change)), 한계 $limit, 이전 $(first(change))")
    end
    return (;c,levels,metrics,unmet)
end
