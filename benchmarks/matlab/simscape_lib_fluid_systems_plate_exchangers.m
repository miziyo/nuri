function simscape_lib_fluid_systems_plate_exchangers(output_folder,cases)
% 508b 두 열액체를 판으로 나눈 열교환기. 양쪽의 압력차와 온도차를 독립적으로 바꾼다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:36;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    plate(output_folder,k);
end
end

function plate(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri508b_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
machine = 'SimscapeFluids_lib/Heat Exchangers/Thermal Liquid/Plate Heat Exchanger (TL-TL)';
E = 'fluids.heat_exchangers.enum.';
pressure = [201000 200000;150000 150600];
temperatures = [341 330;291 303];
initial = [313 301];
params = {};
if k==2 || k==4
    pressure(1,:) = fliplr(pressure(1,:));
end
if k==3 || k==4
    pressure(2,:) = fliplr(pressure(2,:));
elseif k==5
    temperatures = [286 296;343 338];
elseif k==6
    temperatures(:) = 305;
    initial(:) = 305;
elseif k>=7 && k<=11
    drop = [0.05 0.5 5 50 500;0.03 0.3 3 30 300];
    pressure(:,1) = pressure(:,2)+drop(:,k-6);
elseif k==12
    pressure(1,1) = pressure(1,2);
elseif k==13
    pressure(2,1) = pressure(2,2);
elseif k==14
    pressure(:,1) = pressure(:,2);
elseif k==15
    params = {'flow_arrangement',[E 'PlateFlowArrangement.Parallel']};
elseif k==16
    params = {'plate_thermal_resistance','true','plate_thickness','0.0012','plate_thermal_conductivity','10'};
elseif k==17
    params = {'plate_corrugation_spec',[E 'PlateCorrugationSpec.ChevronGeometry'], ...
        'plate_chevron_angle','43','plate_depth_pitch_ratio','0.31'};
elseif k==18
    params = {'plate_num','17','plate_width','0.35','plate_length','0.75','plate_spacing','0.003'};
elseif k==19
    params = {'area_A1','0.006','area_B2','0.008','plate_manifold_loss_coeff_TL2','2.3'};
elseif k==20
    params = {'plate_chevron_angle','70','plate_enlargement_factor','1.38'};
elseif k==21 || k==22 || k==23
    for i=1:2
        if k~=22
            params = [params,{['plate_pressure_loss_spec_TL' num(i)],[E 'PlatePressureLossSpec.FrictionFactor'], ...
                ['plate_friction_factor_TL' num(i)],num(1.1+0.2*i)}];
        end
        if k~=21
            params = [params,{['plate_heat_coeff_spec_TL' num(i)],[E 'PlateHeatCoeffSpec.Colburn'], ...
                ['plate_colburn_coeff_TL' num(i)],'[0.125 0.71 0.34]'}];
        end
    end
elseif k==24
    params = {'fouling_factor_TL1','0','fouling_factor_TL2','0'};
elseif k==25
    params = {'plate_thermal_mass','true'};
elseif k==26
    params = {'plate_thermal_mass','true','plate_thermal_resistance','true','plate_density','2700', ...
        'plate_specific_heat','890','plate_thickness','0.001'};
elseif k==27
    initial = [294 334];
elseif k==28
    pressure(:,1) = pressure(:,2)+[12000;8700];
elseif k>=29
    pressure(:,1) = pressure(:,2);
    if k==29
        params = {'area_A1','0.004','area_B1','0.007','area_A2','0.02','area_B2','0.014'};
    elseif k==30
        params = {'plate_num','9','plate_width','0.3','plate_length','0.18','plate_spacing','0.003'};
    elseif k==31
        params = {'plate_num','49','plate_length','1.8','plate_spacing','0.007'};
    elseif k==32
        params = {'plate_thermal_mass','true'};
    elseif k==33
        params = {'plate_thermal_mass','true','plate_thermal_resistance','true','plate_thickness','0.002'};
        pressure(1,1) = pressure(1,2)+0.05;
    elseif k==34
        params = {'flow_arrangement',[E 'PlateFlowArrangement.Parallel'],'plate_thermal_mass','true'};
        pressure(:,1) = pressure(:,2)+[160;300];
    elseif k==35
        params = {'plate_thermal_mass','true','plate_num','19','plate_length','0.9','plate_width','0.3', ...
            'plate_corrugation_spec',[E 'PlateCorrugationSpec.ChevronGeometry'], ...
            'plate_chevron_angle','52','plate_depth_pitch_ratio','0.26'};
        pressure(:,1) = pressure(:,2)+[450;500];
    elseif k==36
        params = {'plate_num','15','plate_length','0.27','plate_width','0.28'};
        pressure(:,1) = pressure(:,2)+[25;32];
    end
end
blocks = {};
units = {};
columns = 't_s';
ports = {'a1','b1','a2','b2'};
L = 'fl_lib/Thermal Liquid/';
for j = 1:2
    id = num2str(j);
    key = ['p_init_TL' id];
    params = [params,{key,num(mean(pressure(j,:))),[key '_unit'],'Pa',['T_init_TL' id],num(initial(j))}];
    offset = 6*(j-1);
    measurement = {'energy_flow_measure','true'};
    area_key = 'area';
    suffix = ' (TL)';
    elements = [L 'Elements/Reservoir' suffix];
    flow = [L 'Sensors/Flow Rate Sensor' suffix];
    sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
    monitor = {'pressure','false','temperature','true'};
    for i = 1:2
        index = (j-1)*2+i;
        key = ['n' num2str(index-1)];
        node = ports{index};
        reservoir = {'pressure_spec','foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure',num(pressure(j,i)),'reservoir_pressure_unit','Pa',area_key,'0.01', ...
            'reservoir_temperature',num(temperatures(j,i)),'reservoir_temperature_unit','K'};
        blocks{end+1} = {elements,reservoir,{key},{'L1'},{},[]};
        blocks{end+1} = {flow,measurement,{key,node},{'L1','R1'},{},offset+(i-1)*3+[1 2]};
        blocks{end+1} = {sensor,monitor,{node},{'L1'},{},offset+i*3};
        units = [units,{'kg/s','W','K'}];
        columns = [columns ',m_' node '_kg_s,phi_' node '_W,T_' node '_K'];
    end
    blocks{end+1} = {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{key},{'R1'},{},[]};
end
blocks{end+1} = {machine,params,ports,{'L1','L2','R1','R2'},{},[13 14]};
units = [units,{'W','W'}];
columns = [columns ',Q1_W,Q2_W'];
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','StopTime','0.02');
fixed = any(k==[7 12 13 14 29:33]);
if fixed
    set_param(model,'Solver','ode14x','FixedStep','0.000005','OutputOption','RefineOutputTimes','Refine','1');
else
    set_param(model,'MaxStep','0.0001','OutputTimes','linspace(0,0.02,101)');
end
fprintf('BEGIN plate %d\n',k);
out = sim(model,'TimeOut',100);
data = [out.tout(:),out.yout];
if fixed
    assert(size(data,1)==4001);
    data = data(1:40:end,:);
end
assert(isequal(size(data),[101,15]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,0.02,101)'))<1e-12);
fprintf('plate %d m=%.12g Q=%.12g Qf=%.12g\n',k,data(1,2),data(1,14),data(end,14));
file = sprintf('simscape_lib_fluid_systems_plate_exchangers_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
