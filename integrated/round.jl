# 독립판 원관 출력. 고체와 계면의 자료를 모두 같은 유입단 기준 좌표로 기록한다.
function round_tables(dir,c,l)
    open(joinpath(dir,"field.csv"),"w") do io
        println(io,"domain,s_m,r_m,r0_m,r1_m,T_K,axial_mean_m_s,p_abs_Pa,volume_m3")
        for j in 1:l.nz, i in eachindex(l.r)
            fluid = i<=l.nf
            println(io,join((fluid ? "fluid" : "solid",l.z[j],l.r[i],l.edge[i],l.edge[i+1],l.T[i,j],
                fluid ? l.u[i] : "",fluid ? l.p[j] : "",l.area[i]*l.dz),","))
        end
    end
    open(joinpath(dir,"interface.csv"),"w") do io
        println(io,"s_m,center_x_m,center_y_m,center_z_m,p_abs_Pa,area_m2,T_interface_K,T_bulk_K,T_outer_K,heat_to_fluid_W,heat_to_solid_W,inward_W_m2,external_in_W")
        area = 2π*c.R*l.dz
        for j in 1:l.nz
            xyz = c.inlet+c.direction*l.z[j]
            println(io,join((l.z[j],xyz...,l.p[j],area,l.Tw[j],l.bulk[j],l.To[j],
                l.Qf[j],-l.Qs[j],l.Q[j]/area,l.extW[j]),","))
        end
    end
end

function round_svg(dir,c,l,ok)
    # 그림의 세로축은 양쪽 반경, 아래 단면은 마지막 축 셀이다.
    open(joinpath(dir,"sections.svg"),"w") do io
        tmin = min(minimum(l.T),minimum(l.To),c.Tin)
        tmax = max(maximum(l.T),maximum(l.To),c.Tin)
        color(t) = swatch(tmax==tmin ? .5 : (t-tmin)/(tmax-tmin))
        status = ok ? "관측량 기준 통과" : "격자 수렴 미달"
        text(x,y,s,sz=16) = println(io,"<text x=\"$x\" y=\"$y\" font-size=\"$sz\">$s</text>")
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 840" width="1200" height="840">
        <rect width="1200" height="840" fill="#f2f6f8"/><g font-family="Malgun Gothic, Noto Sans CJK KR, sans-serif" fill="#12354a">
        <rect x="28" y="105" width="1144" height="335" rx="16" fill="white"/>
        <rect x="28" y="460" width="510" height="350" rx="16" fill="white"/>
        <rect x="556" y="460" width="616" height="350" rx="16" fill="white"/>""")
        text(44,45,escape_xml(first(c.title,36)),26)
        text(44,78,"축대칭 정상 해석 · 유입단 → 유출단     |     $status · 국소 최대값 미인증")
        text(52,141,"축을 지나는 온도 단면 [K]  ·  반경 방향 확대",19)
        for k in 0:149
            println(io,"<rect x=\"$(824+2k)\" y=\"125\" width=\"2.1\" height=\"12\" fill=\"$(swatch(k/149))\"/>")
        end
        text(755,138,short(tmin),14)
        text(1128,138,short(tmax),14)
        println(io,"<g shape-rendering=\"crispEdges\">")
        for j in 1:l.nz,i in eachindex(l.r),sign in (-1,1)
            x = 100+1020*(j-1)/l.nz
            y = 274+sign*104*l.edge[sign<0 ? i+1 : i]/c.B
            h = 104*(l.edge[i+1]-l.edge[i])/c.B
            @printf(io,"<rect x=\"%.4f\" y=\"%.4f\" width=\"%.4f\" height=\"%.4f\" fill=\"%s\"/>\n",x,y,1020/l.nz,h,color(l.T[i,j]))
        end
        println(io,"</g>")
        for y in (274-104*c.R/c.B,274+104*c.R/c.B)
            println(io,"<path d=\"M100 $y H1120\" stroke=\"#fff\" stroke-dasharray=\"6 4\"/>")
        end
        text(46,279,"축")
        text(98,410,"s = 0 m")
        text(450,410,"흰 점선은 유체와 관벽의 계면")
        text(971,410,"s = $(short(c.L)) m")
        text(52,497,"유출단 직전 횡단면 [K]",19)
        for i in reverse(eachindex(l.r))
            println(io,"<circle cx=\"186\" cy=\"649\" r=\"$(118*l.edge[i+1]/c.B)\" fill=\"$(color(l.T[i,end]))\"/>")
        end
        println(io,"<circle cx=\"186\" cy=\"649\" r=\"$(118*c.R/c.B)\" fill=\"none\" stroke=\"white\"/>")
        text(330,590,"s = $(short(l.z[end])) m")
        text(330,630,"혼합 유출 온도")
        text(330,663,"$(short(last(l.bulk))) K",22)
        text(330,709,"내경 $(short(2c.R)) m")
        text(330,737,"외경 $(short(2c.B)) m")
        text(581,497,"유동 방향 온도 변화 [K]",19)
        println(io,"<path d=\"M663 556 V742 H1130\" fill=\"none\" stroke=\"#506d79\"/>")
        text(583,563,short(tmax))
        text(583,746,short(tmin))
        text(660,773,"0")
        text(1040,773,"$(short(c.L)) m")
        for (idx,(label,ts,ink)) in enumerate((("혼합",l.bulk,"#1456b8"),("계면",l.Tw,"#008370"),("외벽",l.To,"#bd510c")))
            x = 720+(idx-1)*130
            println(io,"<path d=\"M$x 526 h28\" stroke=\"$ink\" stroke-width=\"4\"/>")
            text(x+36,532,label)
            points = join(["$(663+467*l.z[j]/c.L),$(742-186*(ts[j]-tmin)/max(tmax-tmin,eps(tmax)))" for j in 1:l.nz]," ")
            println(io,"<polyline points=\"$points\" stroke=\"$ink\" fill=\"none\" stroke-width=\"2.8\"/>")
        end
        println(io,"</g></svg>")
    end
end

function run_round(path,input,destination;job=nothing)
    data = copy(input)
    m = haskey(data,"structure") ? F.cylinder_material(pop!(data,"structure")) : nothing
    sol = F.solve_round3d(data)
    mechanical = isnothing(m) ? nothing : F.cylinder_coupling(sol,m)
    c,l = sol.c,last(sol.levels)
    ok = isempty(sol.unmet) && (isnothing(mechanical) || isempty(mechanical.unmet))
    mkpath(destination)
    dir = mktempdir(destination;prefix="nuri-",cleanup=false)
    row = l.row
    meta = Dict("origin_m"=>c.origin,"axis"=>c.axis,"inlet_m"=>c.inlet,"flow_direction"=>c.direction,
        "outlet_m"=>c.inlet+c.L*c.direction,"length_m"=>c.L,"inner_radius_m"=>c.R,"outer_radius_m"=>c.B,
        "outlet_pressure_Pa"=>c.pout,"inlet_pressure_Pa"=>c.pout+abs(c.dp),"inlet_K"=>c.Tin,
        "Re"=>c.Re,"mean_speed_m_s"=>c.U,"mean_velocity_m_s"=>c.direction*c.U,
        "method"=>"steady, axisymmetric, fully developed velocity, conjugate r-s energy")
    checks = Dict("state"=>ok ? "observables_stable" : "refinement_required","peak_certified"=>false,
        "source"=>basename(path),"units"=>"SI","case"=>input,"plan"=>meta,"levels"=>[v.row for v in sol.levels],
        "metrics"=>sol.metrics,"unmet"=>sol.unmet,"julia"=>string(VERSION))
    if !isnothing(job)
        checks["cad"] = job.geom.fit
        checks["source_input"] = job.original
        tube_preview(dir,job)
    end
    if !isnothing(mechanical)
        checks["structure"] = mechanical.checks
        checks["unmet"] = vcat(sol.unmet,mechanical.unmet)
        cylinder_output(dir,c,mechanical,ok)
    elseif !isnothing(m)
        checks["skipped"] = "structure"
    end
    save_table(joinpath(dir,"checks.toml"),checks)
    round_tables(dir,c,l)
    round_svg(dir,c,l,ok)
    io = IOBuffer()
    isnothing(job) || tube_report(io,job.geom.fit)
    println(io,"Nuri · 원형 직관과 고체 관벽  |  ",c.title)
    println(io,ok ? "관측량 격자 기준 통과 · 국소 최대값 미인증" : "격자 수렴 미달 · 후속 하중 사용 금지")
    println(io,"정상 축대칭 · 완전발달 층류 속도 · 열 입구 발달 포함")
    println(io,"유입단 [m] ",c.inlet,"   유출단 [m] ",meta["outlet_m"])
    println(io,"격자 수 ",join([v.row["cells"] for v in sol.levels]," → "),"   유체 반경 / 고체 반경 / 축 ",(l.nf,l.ns,l.nz))
    @printf(io,"기준축 유량 %.9g m³/s   기점−종점 압력차 %.9g Pa   Re %.7g\n",row["flow_m3_s"],c.dp,c.Re)
    @printf(io,"유입 / 유출 절대압 %.10g / %.10g Pa   평균 속력 %.7g m/s\n",meta["inlet_pressure_Pa"],c.pout,c.U)
    @printf(io,"공급 %.8g K   혼합 유출 %.8g K   계면 평균 %.8g K   외벽 평균 %.8g K\n",c.Tin,last(l.bulk),row["interface_mean_K"],row["outer_mean_K"])
    @printf(io,"외부→관벽 %.9g W   관벽→유체 %.9g W   유체 엔탈피 변화 %.9g W\n",row["external_in_W"],row["interface_to_fluid_W"],row["enthalpy_change_W"])
    @printf(io,"질량 잔차 %.4g kg/s   동력 잔차 %.4g W   축력 잔차 %.4g N\n",row["mass_residual_kg_s"],row["power_residual_W"],row["momentum_residual_N"])
    @printf(io,"열 잔차 [W] 유체 %.4g   관벽 %.4g   계면 %.4g   전체 %.4g\n",row["fluid_balance_W"],row["solid_balance_W"],row["interface_balance_W"],row["total_balance_W"])
    for v in sol.unmet
        println(io,"미달  ",v)
    end
    if isnothing(m)
        println(io,"한계  원주 방향 변화, 유동 발달, 부력, 난류, 점성 발열, 구조 해석은 제외합니다.")
    elseif isnothing(mechanical)
        println(io,"열 격자 수렴 미달로 구조 계산을 중단했습니다.")
    else
        cylinder_report(io,c,mechanical)
    end
    summary = String(take!(io))
    write(joinpath(dir,"report.txt"),summary)
    println(summary,"결과 폴더 ",abspath(dir))
    return ok ? 0 : 2
end
