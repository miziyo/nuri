function cylinder_tables(dir,c,s)
    l = last(s.levels)
    open(joinpath(dir,"nodes.csv"),"w") do io
        println(io,"r_m,z_m,x_m,y_m,world_z_m,ur_m,uz_m,ux_m,uy_m,world_uz_m,ring_radial_N,ring_axial_N,gauge")
        for j in 1:l.nz+1,i in 1:l.nr+1
            r,z = c.R+(i-1)*l.dr,(j-1)*l.dz
            xyz = c.origin+s.er*r+c.axis*z
            u,v = l.ur[i,j],l.uz[i,j]
            vec = u*s.er+v*c.axis
            k = 2*(i+(j-1)*(l.nr+1))
            println(io,join((r,z,xyz...,u,v,vec...,l.reaction[k-1],l.reaction[k],s.m.support=="free" && k==2),","))
        end
    end
    open(joinpath(dir,"stress.csv"),"w") do io
        println(io,"r_m,z_m,T_K,inner_abs_Pa,outer_abs_Pa,radial_Pa,hoop_Pa,axial_Pa,shear_rz_Pa,von_mises_Pa,eps_r,eps_hoop,eps_z,gamma_rz")
        for j in 1:l.nz,i in 1:l.nr
            println(io,join((c.R+(i-.5)*l.dr,(j-.5)*l.dz,l.temp[i,j],l.piwall[j],s.m.pe,
                l.stress[:,i,j]...,l.vm[i,j],l.strain[:,i,j]...),","))
        end
    end
end

function cylinder_output(dir,c,s,ok)
    cylinder_tables(dir,c,s)
    l = last(s.levels)
    magn = maximum(hypot.(l.ur,l.uz))
    amp = magn==0 ? 1. : min(1e6,0.25*(c.B-c.R)/magn)
    open(joinpath(dir,"structure.svg"),"w") do io
        label(x,y,t,size=16) = println(io,"<text x=\"$x\" y=\"$y\" font-size=\"$size\">$t</text>")
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 910" width="1200" height="910">
        <rect width="1200" height="910" fill="#edf3f6"/><g font-family="Malgun Gothic, Noto Sans CJK KR, sans-serif" fill="#13364c">""")
        label(35,43,escape_xml(first(c.title,32))*" · 관벽 열탄성",26)
        label(35,76,"아래쪽이 내벽 · 가로축은 기점에서 종점으로 향하는 z · 반경 확대")
        label(790,75,ok ? "평균 관측량 기준 통과 · 국소 최대값 미인증" : "구조 격자 수렴 미달 · 하중 사용 금지")
        println(io,"<rect x=\"28\" y=\"100\" width=\"1144\" height=\"224\" rx=\"14\" fill=\"white\"/>")
        label(52,133,"변형 전 점선과 변형 후 격자   ·   변위 × "*short(amp),19)
        label(765,133,"지지 $(s.m.support)   /   끝단 $(s.m.ends)")
        println(io,"<rect x=\"95\" y=\"185\" width=\"1010\" height=\"82\" stroke=\"#536273\" fill=\"none\" stroke-dasharray=\"5 3\"/>")
        point(i,j) = (95+1010*((j-1)*l.dz+amp*l.uz[i,j])/c.L,267-82*((i-1)*l.dr+amp*l.ur[i,j])/(c.B-c.R))
        function line(points,color,width)
            pts = join((@sprintf("%.3f,%.3f",x,y) for (x,y) in points)," ")
            println(io,"<polyline points=\"$pts\" fill=\"none\" stroke=\"$color\" stroke-width=\"$width\"/>")
        end
        for i in 1:l.nr+1
            line([point(i,j) for j in 1:l.nz+1],"#007e7a",i in (1,l.nr+1) ? 2 : .6)
        end
        for j in 1:max(1,l.nz÷32):l.nz+1
            line([point(i,j) for i in 1:l.nr+1],"#0b797d",.7)
        end
        label(53,307,"0 m")
        label(950,307,"z = $(short(c.L)) m")
        titles = ("원주 응력","반경 응력","축방향 응력","폰 미세스 응력")
        for (k,data) in enumerate((l.stress[2,:,:],l.stress[1,:,:],l.stress[3,:,:],l.vm))
            x0 = 28+582*((k-1)%2)
            y0 = 345+263*((k-1)÷2)
            println(io,"<rect x=\"$x0\" y=\"$y0\" width=\"562\" height=\"245\" rx=\"14\" fill=\"white\"/>")
            label(x0+20,y0+33,titles[k]*" [MPa]",18)
            lo,hi = extrema(data)
            println(io,"<g shape-rendering=\"crispEdges\">")
            for j in 1:l.nz,i in 1:l.nr
                col = swatch(hi==lo ? .5 : (data[i,j]-lo)/(hi-lo))
                @printf(io,"<rect x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" height=\"%.3f\" fill=\"%s\"/>\n",
                    x0+20+520*(j-1)/l.nz,y0+55+117*(1-i/l.nr),520/l.nz,117/l.nr,col)
            end
            for n in 0:79
                println(io,"<rect x=\"$(x0+120+4n)\" y=\"$(y0+201)\" width=\"4\" height=\"11\" fill=\"$(swatch(n/79))\"/>")
            end
            println(io,"</g>")
            label(x0+18,y0+213,short(lo/1e6),14)
            label(x0+450,y0+213,short(hi/1e6),14)
        end
        label(33,889,"응력은 요소 중심 표본 · 색 범위는 그림별로 다름 · 끝단 국소 응력을 강도 판정에 사용하지 마세요.",15)
        println(io,"</g></svg>")
    end
end

function cylinder_report(io,c,s)
    l,m = last(s.levels),s.m
    r = l.row
    println(io,"\n축대칭 선형 열탄성 · 기점에서 종점 방향 +z · 인장 양수")
    println(io,"  지지 $(m.support)   끝단 $(m.ends)   무응력 온도 $(m.T0) K   기준압 $(m.pref) Pa")
    println(io,"  내압 [기점, 종점] − 기준압 ",r["end_pressure_relative_Pa"]," Pa   외압 − 기준압 ",r["external_relative_Pa"]," Pa")
    @printf(io,"  외벽 평균 반경 변위 %.8g m   두 끝 반경 표본 평균 신장 %.8g m\n",r["mean_outer_ur_m"],r["extension_m"])
    println(io,"  체적 평균 [반경, 원주, 축, 전단 rz] [Pa] ",r["mean_stress_Pa"])
    println(io,"  끝단 축 하중 [N] ",r["end_load_N"],"   축 반력 [N] ",r["support_axial_N"])
    if m.support=="free"
        println(io,"  내벽 기점의 축 이동만 제거함. 기준 자유도 잔차 ",r["gauge_residual_N"]," N")
    end
    @printf(io,"  탄성 에너지 %.8g J   에너지 잔차 %.5g J   축력 잔차 %.5g N\n",r["strain_energy_J"],r["energy_residual_J"],r["net_axial_N"])
    println(io,"  요소 중심 최대 등가응력 [Pa] ",join([short(level.row["sample_peak_vm_Pa"]) for level in s.levels]," → "))
    for problem in s.unmet
        println(io,"미달  ",problem)
    end
    println(io,"한계  단방향 축대칭 소변형. 유동 입구 발달·부력·난류·전단 하중·변형 피드백 제외. 끝단 국소 최대응력 미인증.")
end
