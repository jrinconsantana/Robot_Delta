%% PASO 1 - Importar el ensamble de SolidWorks a Simscape Multibody
% Entrada : CAD/Delta.xml (exportado con Simscape Multibody Link, pose home)
%           CAD/*.STEP     (geometria de cada pieza)
% Salida  : CAD/Delta.slx           (modelo generado por smimport, sin tocar)
%           CAD/Delta_DataFile.m    (estructura smiData: masas, inercias, marcos)
clear; clc;
carpetaCAD = fullfile(fileparts(mfilename('fullpath')), '..', 'CAD');
cd(carpetaCAD);

lastwarn('');
warning('on', 'all');
[mdl, dataFile] = smimport('Delta.xml');      % mismo comando de la guia
[wmsg, wid] = lastwarn;
fprintf('\n=== smimport terminado ===\n');
fprintf('Modelo     : %s\n', get_param(mdl, 'Name'));
fprintf('Data file  : %s\n', dataFile);
if isempty(wmsg)
    fprintf('Warnings   : ninguno\n');
else
    fprintf('ULTIMO WARNING (%s): %s\n', wid, wmsg);
end
save_system(mdl, fullfile(carpetaCAD, 'Delta.slx'));

%% Inventario de bloques (para el informe y para el paso 2)
nombre = get_param(mdl, 'Name');
blks = find_system(nombre, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
tipos = {};
for k = 1:numel(blks)
    rb = get_param(blks{k}, 'ReferenceBlock');
    if isempty(rb), rb = get_param(blks{k}, 'BlockType'); end
    tipos{end+1} = rb; %#ok<SAGROW>
end
[u, ~, idx] = unique(tipos);
fprintf('\n=== Tipos de bloque ===\n');
for k = 1:numel(u)
    fprintf('%3d  %s\n', sum(idx == k), u{k});
end

fprintf('\n=== Juntas ===\n');
for k = 1:numel(blks)
    if contains(tipos{k}, 'Joint')
        fprintf('%-60s  %s\n', blks{k}, tipos{k});
    end
end

fprintf('\n=== Gravedad / solver ===\n');
mc = find_system(nombre, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Regexp', 'on', ...
                 'ReferenceBlock', 'Mechanism Configuration');
for k = 1:numel(mc)
    p = get_param(mc{k}, 'DialogParameters'); f = fieldnames(p);
    for j = 1:numel(f)
        if contains(lower(f{j}), 'grav')
            fprintf('%s : %s = %s\n', mc{k}, f{j}, get_param(mc{k}, f{j}));
        end
    end
end
fprintf('Solver: %s   StopTime: %s\n', get_param(nombre, 'Solver'), get_param(nombre, 'StopTime'));

%% Actualizar diagrama (equivale a Ctrl+D): aqui aparecen errores de ensamble
fprintf('\n=== Ctrl+D (update diagram) ===\n');
try
    set_param(nombre, 'SimulationCommand', 'update');
    fprintf('Update OK: el mecanismo ensambla sin errores.\n');
catch ME
    fprintf('ERROR en update: %s\n', ME.message);
    for c = 1:numel(ME.cause), fprintf('   causa: %s\n', ME.cause{c}.message); end
end
