function simscape_lib_fluid_systems_hydraulic_fluid_h(output_folder, cases)
% 505c 작동유 24종에 대해 유량, 관의 압력 손실, 체적실 압력을 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:52;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_fluid(output_folder,k);
end
end

function run_fluid(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri505c_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(value) sprintf('%.17g',value);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
id = mod(k-1,24)+1;
prop = {'SelFluid',num(id),'suppress_warning','true'};
if k >= 25 && k <= 48
    temp = 15.375+mod(13*id,71);
    scale = 0.75 + 0.5*mod(id,2);
    prop = [prop,{'SysTemp',num(temp),'TrapAir','0','ViscDerFactor',num(scale)}];
elseif k >= 49
    temp = [1 99 70.25 33.5];
    scale = [0.5 1.5 0.8 1.2];
    prop = [prop,{'SysTemp',num(temp(k-48)),'TrapAir','0.02','ViscDerFactor',num(scale(k-48))}];
end
add_block([PS 'PS Sine Wave'],[model '/flow'],'amplitude','5e-7', ...
    'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias','1e-6');
chamber = {'ch_volume','0.001','pressure_specify','on','pressure_priority','High','pressure','0','pressure_unit','Pa'};
blocks = {
    {'sh_lib/Hydraulic Utilities/Hydraulic Fluid',prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Flow Rate Source'],{},{'ref','n0'},{'R2','L1'},{'flow'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[H 'Hydraulic Elements/Hydraulic Resistive Tube'],{'d_in','0.01','length','5','length_ad','1'},{'a','b'},{'L1','R1'},{},[]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'a','b'},{'L1','R1'},{},3}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'b','ref'},{'L1','R1'},{},4}
    {[H 'Hydraulic Elements/Constant Volume Hydraulic Chamber'],chamber,{'b'},{'L1'},{},[]}
    };
header = 't_s,q_m3_s,mdot_kg_s,pipe_drop_Pa,chamber_Pa';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','Pa');
set_param([model '/y4_ps'],'Unit','Pa');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_hydraulic_fluid_h_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d rho %.12g dp %.12g p %.12g\n',k,data(1,3)/data(1,2),data(1,4),data(end,5));
end
