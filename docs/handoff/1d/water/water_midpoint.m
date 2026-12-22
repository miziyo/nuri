function water_midpoint(folder,quality,temperature)
% 정체 응축 초기 60 µs만 계측한다. 검증 건도와 다른 건도에서 경계 민감도를 계산한다.
stride=20;
% 저장소 루트에서 benchmarks/matlab과 이 폴더를 경로에 넣어 사용한다.
% stride는 출력 간격(10 µs)당 ode14x의 적분 횟수다. 원본 비교 자료는 수정하지 않는다.
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
[~,name]=fileparts(tempname);
model=['nuri_mixed_' name];
new_system(model);
cleanup=onCleanup(@() close_system(model,0));
table=two_phase_basic_models('P1');
water='fl_lib/Thermal Liquid/';
phase='fl_lib/Two-Phase Fluid/';
exchanger='SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Thermal Liquid/Plate Condenser Evaporator (TL-2P)';
num=@(x)sprintf('%.17g',x);
liquid_spec={'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_temperature',num(temperature),'reservoir_temperature_unit','K','reservoir_pressure','101325','reservoir_pressure_unit','Pa'};
phase_spec={'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false',...
    'energy_spec','foundation.enum.energy_spec.quality','reservoir_quality',num(quality),'reservoir_pressure','101325','reservoir_pressure_unit','Pa'};
params={'T_init_TL',num(temperature),'T_init_TL_unit','K','energy_spec_2P','foundation.enum.energy_spec.quality','x_init_2P',num(quality)};
blocks={
    {[water 'Elements/Reservoir (TL)'],liquid_spec,{'n0'},{'L1'},{},[]}
    {[water 'Elements/Reservoir (TL)'],liquid_spec,{'n1'},{'L1'},{},[]}
    {[water 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n1'},{'R1'},{},[]}
    {[phase 'Elements/Reservoir (2P)'],phase_spec,{'n2'},{'L1'},{},[]}
    {[phase 'Elements/Reservoir (2P)'],phase_spec,{'n3'},{'L1'},{},[]}
    {[phase 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n3'},{'R1'},{},[]}
    {exchanger,params,{'n0','n1','n2','n3'},{'L1','L2','R1','R2'},{},1:3}
};
nuri_lib_fluid_systems_wire(model,blocks);
units={'W','W','1'};
for i=1:3
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'StopTime','0.00006','Solver','ode14x','FixedStep',num(1e-5/stride),'OutputOption','RefineOutputTimes','Refine','1',...
    'SaveFormat','StructureWithTime','SimscapeLogType','all','SimscapeLogName','simlog');
out=sim(model,'TimeOut',150);
s=out.simlog.b7.two_phase_fluid_2;
l=out.simlog.b7.thermal_liquid_1;
value=@(node,unit) node.series.values(unit);
data=[s.p.series.time,value(s.p,'Pa'),value(s.mass,'kg'),value(s.mass_liq,'kg'),value(s.mass_mix,'kg'),value(s.mass_vap,'kg'),...
    value(s.z_liq,'1'),value(s.z_mix,'1'),value(s.z_vap,'1'),value(s.u_in,'J/kg'),value(s.u_out,'J/kg'),...
    value(s.mdot_A,'kg/s'),value(s.mdot_B,'kg/s'),value(s.Phi_A,'W'),value(s.Phi_B,'W'),value(s.Q,'W'),...
    value(s.T_out,'K'),value(l.T_out,'K'),value(l.Q,'W')];
assert(all(isfinite(data),'all') && size(data,1)==6*stride+1);
file=fullfile(folder,sprintf('mid_%03d_%04d.csv',temperature,round(quality*10000)));
fid=fopen(file,'w');
assert(fid>=0);
closer=onCleanup(@() fclose(fid));
fprintf(fid,'time_s,p_Pa,m_kg,liq_kg,mix_kg,vap_kg,z_liq,z_mix,z_vap,u_in_J_kg,u_out_J_kg,mdot_A_kg_s,mdot_B_kg_s,Phi_A_W,Phi_B_W,Q_W,T_out_K,T_TL_K,Q_TL_W\n');
fprintf(fid,[repmat('%.17e,',1,size(data,2)-1) '%.17e\n'],data(1:stride:end,:)');
assert(abs(data(1,18)-temperature)<1e-8);
fprintf('TL=%.1f x=%.3f stride=%d m=%.12g z_liq=%.12g Q=%.12g\n',temperature,quality,stride,data(1,3),data(1,7),data(end,16));
end
