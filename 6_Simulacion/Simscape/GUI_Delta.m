function GUI_Delta
%% GUI del robot Delta: destino x,y,z + tipo de trayectoria -> revisa alcance -> simula el multibody -> grafica.
%% La GUI SOLO escribe 5 numeros (xf, yf, zf, tipo, Ttray) en las Constants del modelo, lo corre y
%% lee 4 To Workspace: xyz_ref, theta_ref (lo que el modelo pidio) y xyz_TCP, theta (lo que el robot hizo).
mdl = 'Delta_organizado';
addpath(fullfile(fileparts(mfilename('fullpath')),'..','Matlab','Bloques_Simulink'));   % MF_entradas, MF_trayectoria

%% Ventana (unidades normalizadas: se ajusta sola a la pantalla)
fig = figure('Name','Robot Delta - Control','NumberTitle','off','MenuBar','none', ...
    'Units','normalized','Position',[0.08 0.08 0.84 0.80],'Color','w');
pan = uipanel(fig,'Units','normalized','Position',[0.01 0.02 0.19 0.96],'Title','Destino','FontSize',12);
txt = @(s,y) uicontrol(pan,'Style','text','String',s,'Units','normalized','Position',[0.05 y 0.42 0.05], ...
    'HorizontalAlignment','left','FontSize',11);
box = @(s,y) uicontrol(pan,'Style','edit','String',s,'Units','normalized','Position',[0.50 y 0.45 0.05],'FontSize',11);
txt('x [m]',0.88);        ex = box('0.05',0.88);
txt('y [m]',0.81);        ey = box('-0.03',0.81);
txt('z [m]',0.74);        ez = box('-0.52',0.74);
txt('Trayectoria',0.65);
et = uicontrol(pan,'Style','popupmenu','String',{'Step','Rampa','Parabola'},'Value',2, ...
    'Units','normalized','Position',[0.50 0.65 0.45 0.05],'FontSize',11);
txt('T viaje [s]',0.58);  eT = box('2',0.58);
uicontrol(pan,'Style','pushbutton','String','SIMULAR','Units','normalized','Position',[0.10 0.45 0.80 0.08], ...
    'FontSize',13,'FontWeight','bold','Callback',@simular);
lamp = uicontrol(pan,'Style','text','String','---','Units','normalized','Position',[0.10 0.34 0.80 0.07], ...
    'FontSize',14,'FontWeight','bold','BackgroundColor',[0.85 0.85 0.85]);
info = uicontrol(pan,'Style','text','String','Escribe el destino y presiona SIMULAR','Units','normalized', ...
    'Position',[0.05 0.02 0.90 0.30],'HorizontalAlignment','left','FontSize',10);
ax = [axes(fig,'Position',[0.26 0.57 0.33 0.37]), axes(fig,'Position',[0.65 0.57 0.33 0.37]), ...
      axes(fig,'Position',[0.26 0.07 0.33 0.40]), axes(fig,'Position',[0.65 0.07 0.33 0.37])];

    function simular(~,~)
        num = @(h) str2double(strrep(h.String,',','.'));          % acepta 0,05 o 0.05
        d = [num(ex) num(ey) num(ez)];  tipo = et.Value;  T = num(eT);
        if any(isnan([d T])) || T <= 0, aviso('ERROR','Revisa los numeros (T > 0)'); return, end
        % 1) Alcance: la IK debe dar angulos reales y entre -60 y 90 grados en TODO el camino
        for s = linspace(0,1,50)
            q = [0 0 -0.55] + (d - [0 0 -0.55])*s;  th = ik(q);
            if ~isreal(th) || any(th < -60 | th > 90)
                aviso('FUERA',sprintf(['Fuera del espacio de trabajo en\n(%.3f, %.3f, %.3f) m\n' ...
                    'angulos: %s grados\n(deben ser reales y entre -60 y 90)'],q,mat2str(round(real(th),1)))); return
            end
        end
        % 2) Simular (el PID es el de la seccion 5 de Delta_jacobiano.m)
        [tm,numc,denc] = pid();
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('xf',d(1)).setVariable('yf',d(2)).setVariable('zf',d(3)).setVariable('tipo',tipo);
        in = in.setVariable('Ttray',T).setVariable('tm',tm).setVariable('numc',numc).setVariable('denc',denc);
        in = in.setModelParameter('StopTime',num2str(T+3));
        aviso('SIMULANDO','');
        try
            out = sim(in);
            [t,xyz]  = senal(out,'xyz_TCP');   [tr,xr]  = senal(out,'xyz_ref');     % TCP medido / pedido
            [tt,th]  = senal(out,'theta');     [tq,thr] = senal(out,'theta_ref');   % angulos reales / referencia
        catch err
            aviso('ERROR',err.message); return
        end
        % 3) Graficas: TODO sale del modelo (la GUI no calcula nada del control)
        g = 180/pi;
        plot(ax(1),tt,th*g,'LineWidth',1.5); hold(ax(1),'on'); plot(ax(1),tq,thr*g,'k--'); hold(ax(1),'off');
        decorar(ax(1),'Angulos: real (color) vs referencia (--)','\theta [grados]',{'\theta_1','\theta_2','\theta_3'});
        plot(ax(2),t,xyz,'LineWidth',1.5); hold(ax(2),'on'); plot(ax(2),tr,xr,'k--'); hold(ax(2),'off');
        decorar(ax(2),'TCP: medida (color) vs pedida (--)','[m]',{'x','y','z'});
        robot(ax(3),th(end,:),xyz,xr,d);
        plot(ax(4),t,1000*vecnorm(xyz-interp1(tr,xr,t,'linear','extrap'),2,2),'LineWidth',1.5);
        decorar(ax(4),'Error de posicion del TCP','[mm]',{});
        % 4) Resultado
        e = 1000*norm(xyz(end,:)-d);
        info.String = sprintf(['Angulos finales [grados]\n  real: %6.2f %6.2f %6.2f\n  IK  : %6.2f %6.2f %6.2f\n' ...
            'TCP final [m]:\n  %.4f  %.4f  %.4f\nError final: %.2f mm'], th(end,:)*g, thr(end,:)*g, xyz(end,:), e);
        if e < 1, aviso('LLEGO',''); else, aviso('NO LLEGO',''); end
    end

    function aviso(estado,msg)
        colores = struct('LLEGO',[0.55 0.9 0.55],'SIMULANDO',[1 0.9 0.5]);
        if isfield(colores,estado), c = colores.(estado); else, c = [1 0.6 0.6]; end
        lamp.String = estado;  lamp.BackgroundColor = c;
        if ~isempty(msg), info.String = msg; end
        drawnow
    end
end

%% ----- funciones de apoyo -----
function [tm,numc,denc] = pid()
% PID discreto por asignacion de polos (igual a Delta_jacobiano.m seccion 5)
tm = 0.01;  n = tm^2/2;
Ad = [1 0 0 0 0; -3 -1 n 0 0; 3 3 n n 0; -1 -3 0 n n; 0 1 0 0 n];    % d1 = 2, d2 = 1
z  = exp(-4*tm);                                                     % ts = 1 s, zeta = 1 -> polo doble en z
P  = conv(conv([1 -2*z z^2],[1 -0.1]),[1 -0.1]);
x  = Ad\P.';
numc = x(3:5).';  denc = conv([1 -1],[1 -x(2)]);
end

function th = ik(p)
% IK en grados (misma de MF_entradas, escrita sin la division 0/0)
f=0.15; e=0.05; La=0.25; Lb=0.55; x=p(1); y=p(2); z=p(3);
A = [2*La*(f-e-x), La*(x-sqrt(3)*y+2*f-2*e), La*(x+sqrt(3)*y+2*f-2*e)];
B = 2*La*z*[1 1 1];
C = [Lb^2-La^2-(f-e-x)^2-y^2-z^2, Lb^2-La^2-(x-e/2+f/2)^2-(y+sqrt(3)/2*(e-f))^2-z^2, ...
     Lb^2-La^2-(x-e/2+f/2)^2-(y-sqrt(3)/2*(e-f))^2-z^2];
th = 2*atan((C-A)./(B-sqrt(A.^2+B.^2-C.^2)))*180/pi;
end

function [t,y] = senal(out,nombre)
% Lee un To Workspace (formato Timeseries o Structure With Time)
v = out.get(nombre);
if isa(v,'timeseries'), t = v.Time; y = squeeze(v.Data); else, t = v.time; y = squeeze(v.signals.values); end
if size(y,1) ~= numel(t), y = y.'; end
end

function decorar(a,titulo,ylab,leyenda)
grid(a,'on'); title(a,titulo); xlabel(a,'t [s]'); ylabel(a,ylab);
if ~isempty(leyenda), legend(a,leyenda,'Location','best'); end
end

function robot(a,th,xyz,xr,d)
% Robot en su posicion final (motores, brazos, antebrazos, plataforma) y recorrido del TCP
f = 0.15; e = 0.05; La = 0.25; g = [0 120 240]*pi/180; c = lines(3);
A = [f*cos(g); f*sin(g); 0*g].';
E = [(f+La*cos(th)).*cos(g); (f+La*cos(th)).*sin(g); -La*sin(th)].';
W = xyz(end,:) + [e*cos(g); e*sin(g); 0*g].';
cla(a); hold(a,'on');
fill3(a,A(:,1),A(:,2),A(:,3),[0.75 0.75 0.75],'FaceAlpha',0.5);
fill3(a,W(:,1),W(:,2),W(:,3),[0.95 0.75 0.1]);
for i = 1:3
    plot3(a,[A(i,1) E(i,1) W(i,1)],[A(i,2) E(i,2) W(i,2)],[A(i,3) E(i,3) W(i,3)],'Color',c(i,:),'LineWidth',2.5);
end
plot3(a,xr(:,1),xr(:,2),xr(:,3),'k--');  plot3(a,xyz(:,1),xyz(:,2),xyz(:,3),'r','LineWidth',2);
plot3(a,0,0,-0.55,'ko','MarkerFaceColor','w');  plot3(a,d(1),d(2),d(3),'kp','MarkerFaceColor','y','MarkerSize',14);
hold(a,'off'); grid(a,'on'); axis(a,'equal'); view(a,-60,18);
xlabel(a,'x [m]'); ylabel(a,'y [m]'); zlabel(a,'z [m]'); title(a,'Robot final, recorrido (rojo) y pedido (--)');
end
