function [x,y,z] = MF_trayectoria(t,xf,yf,zf,tipo,T)
%% Trayectoria de referencia: va de HOME al destino (xf,yf,zf) y se queda ahi.
% tipo: 1 = step, 2 = rampa, 3 = parabola.   T = segundos que tarda en llegar.
% Nunca sale del segmento home-destino -> la IK (sqrt) nunca recibe un punto imposible.
x0=0; y0=0; z0=-0.55;        % home
t0=1;                        % arranca en t = 1 s (antes se queda en home)
tau=(t-t0)/T;                % fraccion del tiempo de viaje
tau=min(max(tau,0),1);       % entre 0 y 1 (antes de t0 = 0, despues de llegar = 1)
if tipo==1
    s=double(t>=t0);         % step: salto
elseif tipo==2
    s=tau;                   % rampa: velocidad constante
else
    s=tau^2;                 % parabola: arranca suave y acelera
end
x=x0+(xf-x0)*s;
y=y0+(yf-y0)*s;
z=z0+(zf-z0)*s;
