clear all;clc
%% ROBOT DELTA - cinematica directa y su derivada (mismo estilo que CodigoTopicos.m del 2R)
% Entra: angulos de los motores t1,t2,t3 (positivo hacia abajo)
% Sale : posicion de la plataforma x,y,z  y su velocidad xp,yp,zp

%% Parametros (CAD)
f=0.15        % centro base -> motor [m]
e=0.05        % centro plataforma -> muneca [m]
La=0.25       % brazo [m]
Lb=0.55       % antebrazo [m]

syms t1 t2 t3 t1p t2p t3p x y z

%% 1) Las R: cada antebrazo mide Lb   (componentes = muneca - codo)
ax1=x+e-f-La*cos(t1);         ay1=y;                                        az1=z+La*sin(t1);
ax2=x-e/2+(f+La*cos(t2))/2;   ay2=y+sqrt(3)/2*e-sqrt(3)/2*(f+La*cos(t2));   az2=z+La*sin(t2);
ax3=x-e/2+(f+La*cos(t3))/2;   ay3=y-sqrt(3)/2*e+sqrt(3)/2*(f+La*cos(t3));   az3=z+La*sin(t3);
R1=ax1^2+ay1^2+az1^2-Lb^2;
R2=ax2^2+ay2^2+az2^2-Lb^2;
R3=ax3^2+ay3^2+az3^2-Lb^2;

%% 2) Las mismas R escritas como "distancia de (x,y,z) a un punto = Lb"
% ax1 = x - cx1, ay1 = y - cy1, az1 = z - cz1   ->  (cx1,cy1,cz1) = codo 1 corrido e hacia el centro
cx1=f-e+La*cos(t1);         cy1=0;                          cz1=-La*sin(t1);
cx2=-(f-e+La*cos(t2))/2;    cy2=sqrt(3)/2*(f-e+La*cos(t2)); cz2=-La*sin(t2);
cx3=-(f-e+La*cos(t3))/2;    cy3=-sqrt(3)/2*(f-e+La*cos(t3));cz3=-La*sin(t3);
%   R1: (x-cx1)^2+(y-cy1)^2+(z-cz1)^2 = Lb^2   (igual R2, R3)

%% 3) R1-R2 y R1-R3: se cancelan x^2, y^2, z^2 -> dos ecuaciones LINEALES
%   a1*x + b1*y = d1 + k1*z
%   a2*x + b2*y = d2 + k2*z
a1=2*(cx1-cx2); b1=2*(cy1-cy2); k1=-2*(cz1-cz2); d1=(cx1^2+cy1^2+cz1^2)-(cx2^2+cy2^2+cz2^2);
a2=2*(cx1-cx3); b2=2*(cy1-cy3); k2=-2*(cz1-cz3); d2=(cx1^2+cy1^2+cz1^2)-(cx3^2+cy3^2+cz3^2);

%% 4) Despejo x, y con Cramer:  x = x0 + mx*z ,  y = y0 + my*z
det=a1*b2-a2*b1;
x0=(d1*b2-d2*b1)/det;   mx=(k1*b2-k2*b1)/det;
y0=(a1*d2-a2*d1)/det;   my=(a1*k2-a2*k1)/det;

%% 5) Meto x, y en R1 -> cuadratica en z:  qa*z^2 + qb*z + qc = 0
qa=mx^2+my^2+1;
qb=2*(mx*(x0-cx1)+my*(y0-cy1)-cz1);
qc=(x0-cx1)^2+(y0-cy1)^2+cz1^2-Lb^2;
% dos soluciones (plataforma arriba o abajo de los motores): tomo la de ABAJO (signo -)
zfk=(-qb-sqrt(qb^2-4*qa*qc))/(2*qa);
xfk=x0+mx*zfk;
yfk=y0+my*zfk;
% xfk, yfk, zfk = CINEMATICA DIRECTA: solo dependen de t1, t2, t3

%% 6) Derivada en el tiempo (regla de la cadena, igual que en el 2R)
xp=diff(xfk,t1)*t1p+diff(xfk,t2)*t2p+diff(xfk,t3)*t3p;
yp=diff(yfk,t1)*t1p+diff(yfk,t2)*t2p+diff(yfk,t3)*t3p;
zp=diff(zfk,t1)*t1p+diff(zfk,t2)*t2p+diff(zfk,t3)*t3p;

%% 7) Comprobaciones
% a) home: los tres motores en 0.44224 rad -> plataforma en (0, 0, -0.55)
tH=0.442239;
p_home=double(subs([xfk;yfk;zfk],[t1 t2 t3],[tH tH tH]))

% b) angulos cualquiera: la directa debe cumplir R1=R2=R3=0 (antebrazos miden Lb)
tq=[0.30 0.55 0.40];
p_q=double(subs([xfk;yfk;zfk],[t1 t2 t3],tq))
R_q=double(subs([R1;R2;R3],[x y z t1 t2 t3],[p_q.' tq]))   % deben dar ~0

% c) velocidad: xp,yp,zp contra (p(t+dt)-p(t))/dt moviendo los motores a [1 -0.5 0.8] rad/s
w=[1 -0.5 0.8]; dt=1e-7;
v_formula=double(subs([xp;yp;zp],[t1 t2 t3 t1p t2p t3p],[tq w]))
p_dt=double(subs([xfk;yfk;zfk],[t1 t2 t3],tq+w*dt));
v_numerica=(p_dt-p_q)/dt                                     % debe dar igual que v_formula
