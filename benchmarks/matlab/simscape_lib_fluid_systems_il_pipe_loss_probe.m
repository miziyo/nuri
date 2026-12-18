function simscape_lib_fluid_systems_il_pipe_loss_probe(output_folder)
% 작업 501h (lib_fluid_systems): Pipe (IL)의 손실 계수 (local_pressure_loss_spec 2)가 유량에 주는 영향을 잰다.
% 관 하나 (압축성 없음, 높이 0)를 두 저장조 사이에 두고 정상 질량 유량을 기록한다.
% 경우: 단면 (1 직사각형 12 × 8 mm 표 마찰, 2 원 d 10 mm Haaland, 3 원 d 10 mm 표 마찰) × 손실 계수 (0, 1.5) × 압력 차 7개.
% 결과 (2026-12-18, 5개 압력 차): Haaland는 천이 구간에서 C를 쓴다. 표 마찰은 Re 2460에서 C를 쓰지 않는다.
% 출력: benchmarks/data/simscape_lib_fluid_systems_il_pipe_loss_probe.csv (geometry, C, dp_Pa, mdot_kg_s).
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
num = @(value) num2str(value, 17);
coefficients = [0 1.5];
pressure_drops = [2e3 5e3 1e4 3e4 1e5 3e5 1e6];
rows = zeros(0, 4);
for geometry = 1:3
    for C = coefficients
        for dp = pressure_drops
            model = 'lib_fluid_systems_il_pipe_loss_probe';
            if bdIsLoaded(model)
                close_system(model, 0);
            end
            new_system(model);
            load_system('fl_lib');
            load_system('SimscapeFluids_lib');
            load_system('nesl_utility');
            IL = 'fl_lib/Isothermal Liquid/';
            add_block('nesl_utility/Solver Configuration', [model '/Solver']);
            add_block([IL 'Utilities/Isothermal Liquid Properties (IL)'], [model '/props'], 'rho_L_atm', num(870), ...
                'beta_L_atm', num(2e7), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0');
            add_block([IL 'Elements/Reservoir (IL)'], [model '/high'], 'pressure_spec', ...
                'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2e5 + dp), 'reservoir_pressure_unit', 'Pa');
            add_block([IL 'Elements/Reservoir (IL)'], [model '/low'], 'pressure_spec', ...
                'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2e5), 'reservoir_pressure_unit', 'Pa');
            add_block([IL 'Sensors/Flow Rate Sensor (IL)'], [model '/flow']);
            add_block('SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/Pipe (IL)', [model '/pipe']);
            common = {'num_segments', '1', 'pipe_length', num(3), 'pipe_length_unit', 'm', 'elevation_gain', '0', ...
                'local_pressure_loss_spec', '2', 'loss_coefficient', num(C), 'dynamic_compressibility', 'false', 'inertia', 'false'};
            if geometry == 1
                shape = {'cross_section_geometry', '3', 'pipe_width', num(0.012), 'pipe_width_unit', 'm', ...
                    'pipe_height', num(0.008), 'pipe_height_unit', 'm', 'pressure_loss_spec', '3'};
            elseif geometry == 2
                shape = {'cross_section_geometry', '1', 'pipe_diameter', num(0.01), 'pipe_diameter_unit', 'm', ...
                    'pressure_loss_spec', '2', 'roughness_spec', '5', 'roughness', num(2e-5), 'roughness_unit', 'm'};
            else
                shape = {'cross_section_geometry', '1', 'pipe_diameter', num(0.01), 'pipe_diameter_unit', 'm', ...
                    'pressure_loss_spec', '3'};
            end
            params = [common, shape];
            for k = 1:2:numel(params)
                set_param([model '/pipe'], params{k}, params{k + 1});
            end
            add_block('nesl_utility/PS-Simulink Converter', [model '/conv']);
            add_block('simulink/Sinks/Out1', [model '/y1']);
            s = get_param([model '/Solver'], 'PortHandles');
            pr = get_param([model '/props'], 'PortHandles');
            hi = get_param([model '/high'], 'PortHandles');
            lo = get_param([model '/low'], 'PortHandles');
            fl = get_param([model '/flow'], 'PortHandles');
            pp = get_param([model '/pipe'], 'PortHandles');
            cv = get_param([model '/conv'], 'PortHandles');
            yo = get_param([model '/y1'], 'PortHandles');
            add_line(model, hi.LConn(1), fl.LConn(1), 'autorouting', 'on');
            add_line(model, hi.LConn(1), s.RConn(1), 'autorouting', 'on');
            add_line(model, hi.LConn(1), pr.RConn(1), 'autorouting', 'on');  % 유체 물성 블록의 포트는 RConn1이다.
            add_line(model, fl.RConn(1), pp.LConn(1), 'autorouting', 'on');
            add_line(model, pp.RConn(1), lo.LConn(1), 'autorouting', 'on');
            sensor = setdiff([fl.LConn fl.RConn], [fl.LConn(1) fl.RConn(1)], 'stable');
            add_line(model, sensor(1), cv.LConn(1), 'autorouting', 'on');
            add_line(model, cv.Outport(1), yo.Inport(1), 'autorouting', 'on');
            set_param(model, 'StopTime', '0.1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
                'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
                'TimeSaveName', 'tout', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
            out = sim(model, 'TimeOut', 120);
            rows(end + 1, :) = [geometry, C, dp, out.yout(end, 1)]; %#ok<AGROW>
            close_system(model, 0);
        end
    end
end
file_id = fopen(fullfile(output_folder, 'simscape_lib_fluid_systems_il_pipe_loss_probe.csv'), 'w');
fprintf(file_id, 'geometry,C,dp_Pa,mdot_kg_s\n');
fprintf(file_id, '%d,%.17e,%.17e,%.17e\n', rows');
fclose(file_id);
end
