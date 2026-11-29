clear all;clc
%% ROBOT DELTA - EULER-LAGRANGE  (misma logica que CodigoTopicos.m del 2R)
% Sale: eq1, eq2, eq3 (= 0) en funcion de t1..t3, t1pp..t3pp, tau1..tau3 y la posicion x, y, z

%% Constantes del CAD
f=0.15; e=0.05; La=0.25; Lb=0.55; g=9.80665;
m1=0.195795357590465;  lc1=0.101789159075397;  J1=1.560140594222778e-3;  mc=0.012979489506809;
m2=0.085186482721529;  J2=2.741792069112424e-3;  m3=0.154037369741185;

syms t1 t1p t1pp t2 t2p t2pp t3 t3p t3pp tau1 tau2 tau3
syms x y z xp yp zp          % posicion y velocidad de la plataforma

%% Las R: cada antebrazo mide Lb (muneca - codo, Pitagoras)
R1=(x+e-f-La*cos(t1))^2+y^2+(z+La*sin(t1))^2-Lb^2;
R2=(x-e/2+(f+La*cos(t2))/2)^2+(y+sqrt(3)/2*e-sqrt(3)/2*(f+La*cos(t2)))^2+(z+La*sin(t2))^2-Lb^2;
R3=(x-e/2+(f+La*cos(t3))/2)^2+(y-sqrt(3)/2*e+sqrt(3)/2*(f+La*cos(t3)))^2+(z+La*sin(t3))^2-Lb^2;

%% Velocidad de la plataforma: derivar las R en el tiempo (valen 0 siempre -> su derivada tambien)
dR1=diff(R1,x)*xp+diff(R1,y)*yp+diff(R1,z)*zp+diff(R1,t1)*t1p;
dR2=diff(R2,x)*xp+diff(R2,y)*yp+diff(R2,z)*zp+diff(R2,t2)*t2p;
dR3=diff(R3,x)*xp+diff(R3,y)*yp+diff(R3,z)*zp+diff(R3,t3)*t3p;
v=solve([dR1==0,dR2==0,dR3==0],[xp yp zp]);    % 3 ecuaciones lineales -> xp, yp, zp
xp=v.xp; yp=v.yp; zp=v.zp;                     % quedan en funcion de t1p, t2p, t3p

% cuanto cambian x, y, z cuando gira cada motor (para la regla de la cadena)
dx=[diff(xp,t1p) diff(xp,t2p) diff(xp,t3p)];
dy=[diff(yp,t1p) diff(yp,t2p) diff(yp,t3p)];
dz=[diff(zp,t1p) diff(zp,t2p) diff(zp,t3p)];

%% Lagrangiano (hoja del Dia 1)
T=1/2*(m1*lc1^2+J1+mc*La^2)*(t1p^2+t2p^2+t3p^2) ...
 +(m2/8+J2/(2*Lb^2))*(3*(xp^2+yp^2+zp^2)+La^2*(t1p^2+t2p^2+t3p^2)) ...
 -(m2/4-J2/Lb^2)*La*t1p*(sin(t1)*xp+cos(t1)*zp) ...
 +1/2*(m2/4-J2/Lb^2)*La*t2p*(sin(t2)*xp-sqrt(3)*sin(t2)*yp-2*cos(t2)*zp) ...
 +1/2*(m2/4-J2/Lb^2)*La*t3p*(sin(t3)*xp+sqrt(3)*sin(t3)*yp-2*cos(t3)*zp) ...
 +1/2*(m3+3*mc)*(xp^2+yp^2+zp^2);
V=-(m1*lc1+mc*La)*g*(sin(t1)+sin(t2)+sin(t3))+1/2*m2*g*(3*z-La*(sin(t1)+sin(t2)+sin(t3)))+(m3+3*mc)*g*z;
L=T-V;

%% Euler-Lagrange:  d/dt(dL/dtip) - dL/dti = taui
% x, y, z dependen de los t -> derivar respecto a ti usa regla de la cadena:
%   dL/dti = d(L)/dti + d(L)/dx*dx(i) + d(L)/dy*dy(i) + d(L)/dz*dz(i)
% Igual que en el 2R al hacer t1p=0: los terminos con velocidad (t1p^2, t1p*t2p...) se anulan
% en el jacobiano, asi que se ponen en 0 desde aqui (con ellos cada ecuacion tiene ~6 millones de caracteres).
t=[t1 t2 t3]; tp=[t1p t2p t3p]; tpp=[t1pp t2pp t3pp]; tau=[tau1 tau2 tau3];
for i=1:3
  P=diff(L,tp(i));                                                   % dL/dtip
  dPdt=diff(P,t1p)*t1pp+diff(P,t2p)*t2pp+diff(P,t3p)*t3pp;           % d/dt(dL/dtip) con velocidades = 0
  dLdti=diff(L,t(i))+diff(L,x)*dx(i)+diff(L,y)*dy(i)+diff(L,z)*dz(i);% dL/dti
  eq(i)=subs(dPdt-dLdti,tp,[0 0 0])-tau(i);
end
eq1=eq(1); eq2=eq(2); eq3=eq(3);   % (largas: escribe eq1 en la consola para verla)
