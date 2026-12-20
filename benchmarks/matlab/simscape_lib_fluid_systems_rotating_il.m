function simscape_lib_fluid_systems_rotating_il(output_folder)
% 502a 회전 통로와 실린더 힘. 3 MPa에서 3.1 MPa로 회전 유동을 보낸다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
[~,id] = fileparts(tempname);
model = ['nuri502a_' id];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
F = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/Auxiliary Components/';
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
properties = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
reservoir = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa'};
% R2026a에서 회전 통로의 A는 RConn1, B는 LConn2다. X는 LConn3이다.
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], reservoir('3e6'), {'n0'}, {'L1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], reservoir('3.1e6'), {'hp'}, {'L1'}, {}, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0','a'}, {'L1','R1'}, {}, 1}
    {[F 'Rotating Channel (IL)'], {'r_B','0.06','channel_area','1e-4'}, {'a','hp'}, {'R1','L2'}, {'W1'}, []}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'r','gr'}, {'L1','R1'}, {}, 2}
    {[F 'Rotating Cylinder Force (IL)'], {}, {'hp','gr','r'}, {'L3','L2','R1'}, {'W2'}, []}
    };
for k = 1:2
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',sprintf('%s/W%d',model,k), ...
        'amplitude','400','frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
end
nuri_lib_fluid_systems_wire(model,blocks);
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,3]) && all(isfinite(data),'all'));
fid = fopen(fullfile(output_folder,'simscape_lib_fluid_systems_rotating_il.csv'),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,mdot_A_kg_s,force_N\n');
fprintf(fid,'%.17e,%.17e,%.17e\n',data');
end
