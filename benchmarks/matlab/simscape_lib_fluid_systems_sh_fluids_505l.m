function simscape_lib_fluid_systems_sh_fluids_505l(folder)
% 작업 505l (lib_fluid_systems): SH Hydraulic Fluid의 공개 물성 표 (Nuri)와 Simscape 물성 표의 차이.
% 사용: simscape_lib_fluid_systems_sh_fluids_505l()  -> benchmarks/data/simscape_lib_fluid_systems_sh_fluids_505l.csv
% 입력: benchmarks/data/nuri_sh_fluid_properties_505l.csv (benchmarks/lib_fluid_systems/sh_fluid_table_505l.jl이 만든다).
% MathWorks 물성 값은 쓰지 않는다. 유체마다 상대 차이의 최댓값과 중앙값만 쓴다 (저장소가 공개라서).
if nargin < 1
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
nuri = readtable(fullfile(folder, 'nuri_sh_fluid_properties_505l.csv'), 'TextType', 'string');
fluids = sh_stockfluidproperties;
names = fieldnames(fluids);
file_id = fopen(fullfile(folder, 'simscape_lib_fluid_systems_sh_fluids_505l.csv'), 'w');
fprintf(file_id, ['index,points,density_max,density_median,viscosity_max,viscosity_median,', ...
    'bulk_modulus_max,bulk_modulus_median\n']);
for k = 1:numel(names)
    rows = nuri(nuri.index == k, :);
    differences = nan(height(rows), 3);
    for r = 1:height(rows)
        try
            [viscosity, density, bulk_modulus] = fluids.(names{k}).prop(rows.temperature_degC(r));
        catch
            continue
        end
        differences(r, :) = abs([rows.density_kg_m3(r) / density, rows.viscosity_m2_s(r) / viscosity, ...
            rows.bulk_modulus_Pa(r) / bulk_modulus] - 1);
    end
    differences = differences(all(isfinite(differences), 2), :);
    fprintf(file_id, '%d,%d,%.3g,%.3g,%.3g,%.3g,%.3g,%.3g\n', k, size(differences, 1), ...
        max(differences(:, 1)), median(differences(:, 1)), max(differences(:, 2)), median(differences(:, 2)), ...
        max(differences(:, 3)), median(differences(:, 3)));
end
fclose(file_id);
end
