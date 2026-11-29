%% PASO 3 - Organizar el modelo importado (sin tocar geometria, relaciones ni juntas)
% Entrada : CAD/Delta.slx (salida de smimport, queda intacta)
% Salida  : Simscape/Delta_organizado.slx
%   - gravedad en -Z (el CAD esta armado con Z hacia arriba)
%   - nombres claros: BASE, BRAZO_i, CODO_i, ANTEBRAZO_i, MUNECA_i, PLATAFORMA, MOTOR_i
%   - puerto TCP = marco de referencia de la plataforma (su centro, origen de la pieza en el CAD)
%   - Transform Sensor World -> TCP que mide x, y, z del efector
clear; clc;
aqui = fileparts(mfilename('fullpath'));
cad  = fullfile(aqui, '..', 'CAD');
addpath(cad);
Delta_DataFile;                                   % smiData al workspace
load_system(fullfile(cad, 'Delta.slx'));
mdl = 'Delta_organizado';
if bdIsLoaded(mdl), close_system(mdl, 0); end
save_system('Delta', fullfile(aqui, [mdl '.slx']));   % copia; el modelo pasa a llamarse Delta_organizado
close_system('Delta', 0);

% 1) El modelo carga solo sus datos (smiData) y encuentra los STEP de la carpeta CAD
set_param(mdl, 'PreLoadFcn', ...
    'addpath(fullfile(fileparts(get_param(bdroot,''FileName'')),''..'',''CAD'')); Delta_DataFile;');

% 2) Gravedad
set_param([mdl '/MechanismConfiguration'], 'GravityVector', '[0 0 -9.80665]');

% 3) Nombres
nombres = {'Base_1_RIGID','BASE'; 'Plataforma_1_RIGID','PLATAFORMA';
           'Brazo_1_RIGID','BRAZO_1'; 'Brazo_2_RIGID','BRAZO_2'; 'Brazo_3_RIGID','BRAZO_3';
           'Antebrazo_1_RIGID','ANTEBRAZO_1'; 'Antebrazo_2_RIGID','ANTEBRAZO_2'; 'Antebrazo_3_RIGID','ANTEBRAZO_3';
           'Cruceta_1_RIGID','CODO_1'; 'Cruceta_3_RIGID','CODO_2'; 'Cruceta_5_RIGID','CODO_3';
           'Cruceta_2_RIGID','MUNECA_1'; 'Cruceta_4_RIGID','MUNECA_2'; 'Cruceta_6_RIGID','MUNECA_3';
           'Revolute','MOTOR_1'; 'Revolute2','MOTOR_2'; 'Revolute4','MOTOR_3'};
for k = 1:size(nombres, 1)
    set_param([mdl '/' nombres{k,1}], 'Name', nombres{k,2});
end

% 4) Puerto TCP dentro de PLATAFORMA, conectado a su marco de referencia (centro de la plataforma)
sub = [mdl '/PLATAFORMA'];
add_block('nesl_utility/Connection Port', [sub '/TCP'], 'Side', 'Right', 'Position', [420 40 450 60]);
phRF  = get_param([sub '/ReferenceFrame'], 'PortHandles');
phTCP = get_param([sub '/TCP'], 'PortHandles');
add_line(sub, phRF.RConn(1), [phTCP.LConn phTCP.RConn]);

% 5) Sensor de posicion del efector (World -> TCP)
pW = get_param([mdl '/World'], 'Position');
add_block(sprintf('sm_lib/Frames and Transforms/Transform Sensor'), [mdl '/SENSOR_TCP'], ...
    'SenseX', 'on', 'SenseY', 'on', 'SenseZ', 'on', 'MeasurementFrame', 'World', ...
    'Position', pW + [0 -160 20 -140]);
phW  = get_param([mdl '/World'], 'PortHandles');
phTS = get_param([mdl '/SENSOR_TCP'], 'PortHandles');
phPL = get_param(sub, 'PortHandles');
add_line(mdl, phW.RConn(1), phTS.LConn(1));          % B del sensor = mundo
add_line(mdl, phTS.RConn(1), phPL.RConn(end));       % F del sensor = TCP de la plataforma
ejes = {'x', 'y', 'z'};
add_block('simulink/Signal Routing/Mux', [mdl '/Mux_xyz'], 'Inputs', '3', 'Position', pW + [260 -190 265 -110]);
for k = 1:3
    nm = [mdl '/PS2SL_' ejes{k}];
    add_block('nesl_utility/PS-Simulink Converter', nm, 'Unit', 'm', 'Position', pW + [150 -200+30*k 180 -185+30*k]);
    phC = get_param(nm, 'PortHandles');
    add_line(mdl, phTS.RConn(1 + k), phC.LConn(1));
    add_line(mdl, ['PS2SL_' ejes{k} '/1'], ['Mux_xyz/' num2str(k)]);
end
add_block('simulink/Sinks/To Workspace', [mdl '/xyz_TCP'], 'VariableName', 'xyz_TCP', ...
    'SaveFormat', 'Timeseries', 'Position', pW + [310 -165 370 -135]);
add_line(mdl, 'Mux_xyz/1', 'xyz_TCP/1');

% 6) Ctrl+D y guardar
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl);
fprintf('Paso 3 OK: %s guardado, update sin errores.\n', mdl);

% 7) Prueba de caida (todas las juntas libres, sin motores): x,y deben quedarse en 0 y z bajar
set_param(mdl, 'StopTime', '0.4');
out = sim(mdl);
ts = out.xyz_TCP;
fprintf('TCP en t=0     : x=%8.5f  y=%8.5f  z=%8.5f  [m]\n', ts.Data(1,:));
fprintf('TCP en t=%.2f  : x=%8.5f  y=%8.5f  z=%8.5f  [m]\n', ts.Time(end), ts.Data(end,:));
fprintf('max |x|, |y| durante la caida: %.2e, %.2e m\n', max(abs(ts.Data(:,1))), max(abs(ts.Data(:,2))));
set_param(mdl, 'StopTime', '10'); save_system(mdl);
