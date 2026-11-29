clear all;clc
%% ROBOT DELTA - modelo dinamico y linealizacion (mismo estilo que CodigoTopicos.m del 2R)
% Las ecuaciones E1..E9 son las de Lagrangiano_hoja.pdf (escritas a mano, aqui solo se copian).

%% Parametros (del CAD de SolidWorks: CAD/delta_parametros.json)
f=0.15        % radio de la base (centro -> motor) [m]
e=0.05        % radio de la plataforma (centro -> muneca) [m]
La=0.25       % largo del brazo [m]
Lb=0.55       % largo del antebrazo [m]
m1=0.195795357590465     % masa del brazo [kg]
lc1=0.101789159075397    % motor -> centro de masa del brazo [m]
J1=1.560140594222778e-3  % inercia del brazo en su centro de masa [kg m^2]
mc=0.012979489506809     % masa de una cruceta [kg]
m2=0.085186482721529     % masa del antebrazo [kg]
J2=2.741792069112424e-3  % inercia del antebrazo en su centro de masa [kg m^2]
m3=0.154037369741185     % masa de la plataforma [kg]
g=9.80665

% constantes que salen al juntar terminos (hoja, secciones 2 y 3)
mu1=m2/8+J2/(2*Lb^2)
mu2=m2/4-J2/Lb^2
Im=m1*lc1^2+J1+mc*La^2+2*mu1*La^2   % inercia que siente cada motor
M=m3+3*mc+6*mu1                     % masa que siente la plataforma
Kg=m1*lc1+mc*La+m2*La/2             % para el peso de cada brazo
Mg=m3+3*mc+1.5*m2                   % para el peso de la plataforma

syms t1 t1p t1pp t2 t2p t2pp t3 t3p t3pp tau1 tau2 tau3
syms x xp xpp y yp ypp z zp zpp lam1 lam2 lam3

%% Restricciones: cada antebrazo mide Lb (componentes = muneca - codo)
ax1=x+e-f-La*cos(t1);                         ay1=y;                                         az1=z+La*sin(t1);
ax2=x-e/2+(f+La*cos(t2))/2;                   ay2=y+sqrt(3)/2*e-sqrt(3)/2*(f+La*cos(t2));    az2=z+La*sin(t2);
ax3=x-e/2+(f+La*cos(t3))/2;                   ay3=y-sqrt(3)/2*e+sqrt(3)/2*(f+La*cos(t3));    az3=z+La*sin(t3);
R1=ax1^2+ay1^2+az1^2-Lb^2
R2=ax2^2+ay2^2+az2^2-Lb^2
R3=ax3^2+ay3^2+az3^2-Lb^2

%% Ecuaciones de Euler-Lagrange (hoja, secciones 6 a 8)  ->  todo pasado a la izquierda (=0)
eq1=Im*t1pp-mu2*La*(sin(t1)*xpp+cos(t1)*zpp)-g*Kg*cos(t1)-tau1-lam1*diff(R1,t1)
eq2=Im*t2pp+mu2/2*La*(sin(t2)*xpp-sqrt(3)*sin(t2)*ypp-2*cos(t2)*zpp)-g*Kg*cos(t2)-tau2-lam2*diff(R2,t2)
eq3=Im*t3pp+mu2/2*La*(sin(t3)*xpp+sqrt(3)*sin(t3)*ypp-2*cos(t3)*zpp)-g*Kg*cos(t3)-tau3-lam3*diff(R3,t3)
eq4=M*xpp-mu2*La*(sin(t1)*t1pp+cos(t1)*t1p^2)+mu2/2*La*(sin(t2)*t2pp+cos(t2)*t2p^2)+mu2/2*La*(sin(t3)*t3pp+cos(t3)*t3p^2) ...
    -(lam1*diff(R1,x)+lam2*diff(R2,x)+lam3*diff(R3,x))
eq5=M*ypp-sqrt(3)/2*mu2*La*(sin(t2)*t2pp+cos(t2)*t2p^2)+sqrt(3)/2*mu2*La*(sin(t3)*t3pp+cos(t3)*t3p^2) ...
    -(lam1*diff(R1,y)+lam2*diff(R2,y)+lam3*diff(R3,y))
eq6=M*zpp-mu2*La*(cos(t1)*t1pp-sin(t1)*t1p^2)-mu2*La*(cos(t2)*t2pp-sin(t2)*t2p^2)-mu2*La*(cos(t3)*t3pp-sin(t3)*t3p^2)+g*Mg ...
    -(lam1*diff(R1,z)+lam2*diff(R2,z)+lam3*diff(R3,z))

%% Restricciones derivadas dos veces (hoja, seccion 9): 2*(deriv1)^2 + 2*(componente)*(deriv2)
ax1p=xp+La*sin(t1)*t1p;                ay1p=yp;                                az1p=zp+La*cos(t1)*t1p;
ax1pp=xpp+La*cos(t1)*t1p^2+La*sin(t1)*t1pp;   ay1pp=ypp;                       az1pp=zpp-La*sin(t1)*t1p^2+La*cos(t1)*t1pp;
ax2p=xp-La/2*sin(t2)*t2p;              ay2p=yp+sqrt(3)/2*La*sin(t2)*t2p;       az2p=zp+La*cos(t2)*t2p;
ax2pp=xpp-La/2*(cos(t2)*t2p^2+sin(t2)*t2pp);  ay2pp=ypp+sqrt(3)/2*La*(cos(t2)*t2p^2+sin(t2)*t2pp);  az2pp=zpp-La*sin(t2)*t2p^2+La*cos(t2)*t2pp;
ax3p=xp-La/2*sin(t3)*t3p;              ay3p=yp-sqrt(3)/2*La*sin(t3)*t3p;       az3p=zp+La*cos(t3)*t3p;
ax3pp=xpp-La/2*(cos(t3)*t3p^2+sin(t3)*t3pp);  ay3pp=ypp-sqrt(3)/2*La*(cos(t3)*t3p^2+sin(t3)*t3pp);  az3pp=zpp-La*sin(t3)*t3p^2+La*cos(t3)*t3pp;
eq7=2*ax1p^2+2*ax1*ax1pp+2*ay1p^2+2*ay1*ay1pp+2*az1p^2+2*az1*az1pp
eq8=2*ax2p^2+2*ax2*ax2pp+2*ay2p^2+2*ay2*ay2pp+2*az2p^2+2*az2*az2pp
eq9=2*ax3p^2+2*ax3*ax3pp+2*ay3p^2+2*ay3*ay3pp+2*az3p^2+2*az3*az3pp

%% Despejar la maxima derivada: 9 ecuaciones, 9 incognitas
% En el 2R: t1pp=solve(eq1-tau1==0,t1pp). Aqui las 9 ecuaciones son LINEALES en las 9 incognitas
% (ninguna incognita al cuadrado ni multiplicada por otra), asi que se pueden escribir como
%        Mm * X = bb      con   X = [t1pp t2pp t3pp xpp ypp zpp lam1 lam2 lam3]
% y el despeje es  X = Mm \ bb  (= inv(Mm)*bb).
% OJO: hacer ese despeje en simbolico (solve con todo en letras) da expresiones de miles de terminos
% y MATLAB no termina (se probo: mas de 10 min). Por eso se deja en forma de matriz: Mm y bb si son cortas.
X=[t1pp;t2pp;t3pp;xpp;ypp;zpp;lam1;lam2;lam3];
[Mm,bb]=equationsToMatrix([eq1==0,eq2==0,eq3==0,eq4==0,eq5==0,eq6==0,eq7==0,eq8==0,eq9==0],X);
Mm   % depende solo de la posicion (t1,t2,t3,x,y,z)
bb   % depende de la posicion, las velocidades y los torques

%% Linealizacion (como en el 2R: estados, entradas, salidas, jacobian)
estados=[t1;t1p;t2;t2p;t3;t3p]
entradas=[tau1;tau2;tau3]
salidas=[t1;t2;t3]
C=jacobian(salidas,estados)
D=jacobian(salidas,entradas)
% En el 2R: A=jacobian([t1p;t1pp;...],estados) con t1pp ya despejada.
% Aqui no tenemos t1pp en una sola formula, pero no hace falta: si las ecuaciones Phi = Mm*X - bb = 0
% se cumplen siempre, al derivarlas (regla de la cadena) sale la derivada de X sin despejarla:
%        dX/dq = -inv(Mm) * dPhi/dq        (derivacion implicita)
Phi=Mm*X-bb;
% Diferencia con el 2R: Phi tambien depende de x,y,z, que dependen de los theta (los amarran R1,R2,R3).
% Regla de la cadena: derivando las restricciones   dp/dtheta = -(dR/dp)^-1 * (dR/dtheta)
Rv=[R1;R2;R3];
Jp=-jacobian(Rv,[x;y;z])\jacobian(Rv,[t1;t2;t3]);
dPhi_dth=jacobian(Phi,[t1;t2;t3])+jacobian(Phi,[x;y;z])*Jp;   % derivada TOTAL respecto a los theta
dPhi_dtau=jacobian(Phi,[tau1;tau2;tau3]);
% Con el robot quieto (velocidades = 0) las derivadas respecto a las velocidades dan 0
% (en las ecuaciones las velocidades solo aparecen al cuadrado), igual que poner t1p=0 en el 2R.

%% Punto de operacion: home (x,y,z)=(0,0,-0.55)
% theta de cada pata: la restriccion Ri solo tiene a ti como incognita (eso es la cinematica inversa)
x0=0; y0=0; z0=-0.55;
t10=double(vpasolve(subs(R1,[x y z],[x0 y0 z0])==0,t1,0.4));
t20=double(vpasolve(subs(R2,[x y z],[x0 y0 z0])==0,t2,0.4));
t30=double(vpasolve(subs(R3,[x y z],[x0 y0 z0])==0,t3,0.4));
th0=[t10 t20 t30]
% torque de equilibrio: robot quieto (todo p y pp = 0) -> E1..E6 dan tau y lambda
eqs_eq=subs([eq1;eq2;eq3;eq4;eq5;eq6],[t1 t2 t3 x y z t1p t2p t3p t1pp t2pp t3pp xpp ypp zpp], ...
                                     [t10 t20 t30 x0 y0 z0 0 0 0 0 0 0 0 0 0]);
s0=solve(eqs_eq==0,[tau1 tau2 tau3 lam1 lam2 lam3]);
tau0=double([s0.tau1 s0.tau2 s0.tau3])
lam0=double([s0.lam1 s0.lam2 s0.lam3])
% todo evaluado en home, robot quieto, con el torque de equilibrio
pt =[t1 t2 t3 x y z t1p t2p t3p xp yp zp tau1 tau2 tau3];
pt0=[t10 t20 t30 x0 y0 z0 0 0 0 0 0 0 tau0];
X0=[0;0;0;0;0;0;lam0'];                         % en equilibrio: aceleraciones 0, lambdas de equilibrio
Mm0=double(subs(Mm,pt,pt0));
bb0=double(subs(bb,pt,pt0));
X_despeje=Mm0\bb0                               % comprobacion: con tau0 las aceleraciones deben dar 0
dX_dth =-Mm0\double(subs(subs(dPhi_dth,X,X0),pt,pt0));
dX_dtau=-Mm0\double(subs(dPhi_dtau,pt,pt0));
tdd_th =dX_dth(1:3,:)                           % d(t1pp,t2pp,t3pp)/d(t1,t2,t3)
tdd_tau=dX_dtau(1:3,:)                          % d(t1pp,t2pp,t3pp)/d(tau1,tau2,tau3)

%% Matrices A y B (estados = [t1;t1p;t2;t2p;t3;t3p], igual orden que el 2R)
A=zeros(6); B=zeros(6,3);
A(1,2)=1; A(3,4)=1; A(5,6)=1;                   % la derivada de t1 es t1p, etc.
A([2 4 6],[1 3 5])=tdd_th;                      % la derivada de t1p es t1pp
B([2 4 6],:)=tdd_tau;
A
B
C=double(C)
D=double(D)
polos=eig(A)
