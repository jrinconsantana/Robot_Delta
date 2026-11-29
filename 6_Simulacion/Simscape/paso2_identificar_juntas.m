%% PASO 2 (solo lectura) - Que cuerpos une cada junta revoluta
% Recorre las conexiones fisicas: Revolute -> Rigid Transform(s) -> Subsistema (cuerpo)
clear; clc;
carpetaCAD = fullfile(fileparts(mfilename('fullpath')), '..', 'CAD');
cd(carpetaCAD);
load_system('Delta');

subs = find_system('Delta', 'SearchDepth', 1, 'BlockType', 'SubSystem');
fprintf('=== Cuerpos (subsistemas) ===\n'); fprintf('  %s\n', subs{:});

revs = find_system('Delta', 'SearchDepth', 1, 'ReferenceBlock', sprintf('sm_lib/Joints/Revolute Joint'));
fprintf('\n=== Juntas: [lado B (base)]  <->  [lado F (follower)] ===\n');
for k = 1:numel(revs)
    ph = get_param(revs{k}, 'PortHandles');
    lados = {cuerpo(ph.LConn(1), revs{k}), cuerpo(ph.RConn(1), revs{k})};
    fprintf('%-18s  B: %-22s  F: %s\n', get_param(revs{k}, 'Name'), lados{1}, lados{2});
end

function nombre = cuerpo(port, desde)
% sigue la linea fisica desde 'port' atravesando Rigid Transforms hasta un subsistema
visitados = {desde};
frontera = {port};
nombre = '?';
while ~isempty(frontera)
    p = frontera{1}; frontera(1) = [];
    ln = get_param(p, 'Line');
    if ln == -1, continue; end
    pts = [get_param(ln, 'SrcPortHandle'), get_param(ln, 'DstPortHandle')];
    pts = pts(pts ~= -1 & pts ~= p);
    for q = pts
        blk = getfullname(get_param(q, 'Parent'));
        if any(strcmp(visitados, blk)), continue; end
        visitados{end+1} = blk; %#ok<AGROW>
        bt = get_param(blk, 'BlockType');
        rb = get_param(blk, 'ReferenceBlock');
        if strcmp(bt, 'SubSystem') && isempty(rb)
            nombre = get_param(blk, 'Name'); return
        elseif contains(rb, 'Rigid Transform') || contains(rb, 'Reference Frame') || contains(rb, 'World Frame')
            if contains(rb, 'World Frame'), nombre = 'World'; return; end
            phb = get_param(blk, 'PortHandles');
            frontera = [frontera, num2cell([phb.LConn, phb.RConn])]; %#ok<AGROW>
        end
    end
end
end
