function simscape_lib_fluid_systems_sh_pumps_motors(folder)
% 작업 505i (lib_fluid_systems): Hydraulics (SH) Pumps and Motors의 동적 시험 모델 9개 (블록 10개).
% 사용: simscape_lib_fluid_systems_sh_pumps_motors()  -> benchmarks/data/simscape_lib_fluid_systems_sh_pumps_motors_*.csv
% 회로를 만들고 푸는 함수는 simscape_lib_fluid_systems_sh_pumps_motors_probe('run', ...)이다.
% 입력은 모두 꺾은선이다 (표의 시각 사이는 직선). 유체는 Custom Hydraulic Fluid 기본값, 압력은 계기 압력이다.
% 체적실은 Constant Volume Hydraulic Chamber (단단한 벽, 시작 압력 0), 저항은 Linear Hydraulic Resistance다.
% 출력 간격은 0.005 s, 풀이는 ode15s (RelTol 1e-9, 최대 걸음 1e-3 s)다.
if nargin < 1
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
warning('off', 'all');
time = (0:0.005:1)';
ramp = @(t, v) interp1(t, v, time);
tank = {'pt', 'p', 0 * time};
chamber = @(volume) {'chamber', 'fl_lib', 'Constant Volume Hydraulic Chamber', {'ch_volume', volume}, {'A', 'load'}};
resistance = @(value) {'resistance', 'fl_lib', 'Linear Hydraulic Resistance', {'resistance', value}, {'A', 'load', 'B', 'pt'}};
inertia = {'inertia', 'fl_lib', 'Inertia', {'inertia', '0.02'}, {'I', 'shaft'}};
damper = {'damper', 'fl_lib', 'Rotational Damper', {'D', '0.1'}, {'R', 'shaft', 'C', 'rg'}};
machine = {'flow_rate', 'm^3/s', 'q_m3_s'; 'torque', 'N*m', 'torque_N_m'};

% 1. 고정 용량 펌프 (해석 방식): 속도 0 -> 150 -> 60 rad/s, 체적실 1e-4 m^3과 저항 8e9 Pa s/m^3.
pump = {'P', 'load', 'T', 'pt', 'S', 'w'};
speed = ramp([0 0.3 0.6 0.8 1], [0 150 150 60 60]);
save_case('fixed_pump', {'x', 'sh_lib', 'Fixed-Displacement Pump', {}, pump}, [chamber('1e-4'); resistance('8e9')], ...
    [tank; {'w', 'w', speed}], [{'P.p', 'Pa', 'p_P_Pa'; 'S.w', 'rad/s', 'w_rad_s'}; machine]);

% 2. 고정 용량 모터 (손실 표 방식): p_A 0 -> 1.5e6 -> 5e5 Pa, 관성 0.02 kg m^2와 감쇠 0.1 N m s/rad.
motor = {'A', 'pa', 'B', 'pt', 'S', 'shaft'};
supply = {'pa', 'p', ramp([0 0.2 0.6 0.7 1], [0 1.5e6 1.5e6 5e5 5e5])};
hold_shaft = {'zero', 'w', 0 * time};      % 회전 기준을 만들려고 단 원천이다. 회로에는 쓰지 않는다
save_case('fixed_motor', {'x', 'sh_lib', 'Fixed-Displacement Motor', {'loss_spec', '3'}, motor}, [inertia; damper], ...
    [tank; supply; hold_shaft], [{'A.p', 'Pa', 'p_A_Pa'; 'S.w', 'rad/s', 'w_rad_s'}; machine]);

% 3. 가변 용량 펌프 (효율 표 방식): 속도 100 rad/s, 제어 위치 0.005 -> 0.001 -> 0.004 m.
stroke = {'c', 'm', ramp([0 0.3 0.6 0.8 1], [0.005 0.005 0.001 0.004 0.004])};
save_case('variable_pump', {'x', 'sh_lib', 'Variable-Displacement Pump', {'loss_spec', '2'}, [pump {'C', 'c'}]}, ...
    [chamber('1e-4'); resistance('4e9')], [tank; stroke; {'w', 'w', ramp([0 0.2 1], [0 100 100])}], ...
    [{'P.p', 'Pa', 'p_P_Pa'; 'S.w', 'rad/s', 'w_rad_s'; 'C', 'm', 'stroke_m'}; machine]);

% 4. 가변 용량 모터 (해석 방식, 용량 표): p_A 0 -> 3e6 Pa, 제어 위치 0.006 -> 0.0015 -> 0.003 m.
stroke = {'c', 'm', ramp([0 0.4 0.6 0.8 1], [0.006 0.006 0.0015 0.003 0.003])};
save_case('variable_motor', {'x', 'sh_lib', 'Variable-Displacement Motor', {'mdl_type', '2'}, [motor {'C', 'c'}]}, ...
    [inertia; damper], [tank; {'pa', 'p', ramp([0 0.2 1], [0 3e6 3e6])}; hold_shaft; stroke], ...
    [{'A.p', 'Pa', 'p_A_Pa'; 'S.w', 'rad/s', 'w_rad_s'; 'C', 'm', 'stroke_m'}; machine]);

% 5. 압력 보상 펌프: 속도 0 -> 188 -> 120 rad/s, 저항 1.5e10 Pa s/m^3. 압력이 조절 구간 (10-10.6 MPa)에 들어간다.
save_case('pressure_compensated_pump', {'x', 'sh_lib', 'Variable-Displacement Pressure-Compensated Pump', {}, pump}, ...
    [chamber('1e-4'); resistance('1.5e10')], [tank; {'w', 'w', ramp([0 0.3 0.7 0.8 1], [0 188 188 120 120])}], ...
    {'P.p', 'Pa', 'p_P_Pa'; 'S.w', 'rad/s', 'w_rad_s'; 'displacement', 'm^3/rad', 'displacement_m3_rad'; ...
    'pump_delivery', 'm^3/s', 'q_m3_s'; 'trq_shaft', 'N*m', 'torque_N_m'});

% 6. 원심 펌프 (다항식 방식): 속도 20 -> 185 -> 100 rad/s, 저항 1e8 Pa s/m^3.
save_case('centrifugal_pump', {'x', 'sh_lib', 'Centrifugal Pump', {}, pump}, [chamber('1e-3'); resistance('1e8')], ...
    [tank; {'w', 'w', ramp([0 0.3 0.6 0.8 1], [20 185 185 100 100])}], ...
    {'P.p', 'Pa', 'p_P_Pa'; 'S.w', 'rad/s', 'w_rad_s'; 'pump_model.pump_delivery', 'm^3/s', 'q_m3_s'; ...
    'pump_model.shaft_torque', 'N*m', 'torque_N_m'});

% 7. 제트 펌프: p_A 1e6 -> 3e6 -> 2e6 Pa, p_S = 1e5 Pa, 저항 3e7 Pa s/m^3.
save_case('jet_pump', {'x', 'sh_lib', 'Jet Pump', {}, {'A', 'pa', 'S', 'ps', 'P', 'load'}}, [chamber('1e-3'); resistance('3e7')], ...
    [tank; {'pa', 'p', ramp([0 0.3 0.6 0.8 1], [1e6 3e6 3e6 2e6 2e6]); 'ps', 'p', 1e5 + 0 * time}], ...
    {'A.p', 'Pa', 'p_A_Pa'; 'S.p', 'Pa', 'p_S_Pa'; 'P.p', 'Pa', 'p_P_Pa'; 'N.p', 'Pa', 'p_N_Pa'; ...
    'q_1', 'm^3/s', 'q_1_m3_s'; 'q_2', 'm^3/s', 'q_2_m3_s'});

% 8. 사판 (오프셋 0.02 m): 구동기에 질량 1 kg, 용수철 2e4 N/m과 힘, 피스톤에 용수철 1e4 N/m과 감쇠 100 N s/m, 축 20 rad/s.
plate = {'mass', 'fl_lib', 'Mass', {'mass', '1'}, {'M', 'f'}; ...
    'spring', 'fl_lib', 'Translational Spring', {'spr_rate', '2e4'}, {'R', 'f', 'C', 'tg'}; ...
    'piston_spring', 'fl_lib', 'Translational Spring', {'spr_rate', '1e4'}, {'R', 'piston', 'C', 'tg'}; ...
    'piston_damper', 'fl_lib', 'Translational Damper', {'D', '100'}, {'R', 'piston', 'C', 'tg'}};
save_case('swash_plate', {'x', 'sh_lib', 'Swash Plate', {'h_off', '0.02'}, {'A', 'f', 'P', 'piston', 'S', 'w'}}, plate, ...
    {'f', 'F', ramp([0 0.1 0.5 0.6 1], [0 300 300 -200 -200]); 'w', 'w', 20 + 0 * time}, ...
    {'act_displ', 'm', 'x_m'; 'rotor_angle', 'rad', 'rotor_angle_rad'; 'A.v', 'm/s', 'v_A_m_s'; 'P.v', 'm/s', 'v_P_m_s'; ...
    'act_frc', 'N', 'f_A_N'; 'pist_frc', 'N', 'f_P_N'; 'rotor_trq', 'N*m', 'torque_N_m'});

% 9. 포트판 가변 오리피스와 각 센서: 축 0 -> 30 rad/s, p_A = 1e6 Pa, 체적실 1e-5 m^3, 저항 5e9 Pa s/m^3.
sensor = {'sensor', 'sh_lib', 'Angle Sensor', {}, {'W', 'w', 'A', 'angle'}};
save_case('porting_plate_angle_sensor', {'x', 'sh_lib', 'Porting Plate Variable Orifice', {}, {'A', 'pa', 'B', 'load', 'G', 'angle'}}, ...
    [sensor; chamber('1e-5'); resistance('5e9')], [tank; {'pa', 'p', 1e6 + 0 * time; 'w', 'w', ramp([0 0.2 1], [0 30 30])}], ...
    {'G', 'rad', 'angle_rad'; 'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'q', 'm^3/s', 'q_m3_s'});

    function save_case(name, block, others, signals, columns)
        options = {'MaxStep', '1e-3'};
        log = simscape_lib_fluid_systems_sh_pumps_motors_probe('run', [block; others], signals, time, options);
        record = time;
        header = {'t_s'};
        for k = 1:size(columns, 1)
            node = log.x;
            parts = strsplit(columns{k, 1}, '.');
            for part = parts
                node = node.(part{1});
            end
            record = [record, node.series.values(columns{k, 2})]; %#ok<AGROW>
            header{end + 1} = columns{k, 3}; %#ok<AGROW>
        end
        file_id = fopen(fullfile(folder, ['simscape_lib_fluid_systems_sh_pumps_motors_' name '.csv']), 'w');
        fprintf(file_id, '%s\n', strjoin(header, ','));
        fprintf(file_id, [strjoin(repmat({'%.15g'}, 1, size(record, 2)), ',') '\n'], record');
        fclose(file_id);
        fprintf('%s: %d줄\n', name, size(record, 1));
    end
end