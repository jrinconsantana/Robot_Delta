%% ROBOT DELTA - CINEMATICA DIRECTA (resultado del despeje de R1, R2, R3; ver Directa_Resolucion PDF)
% Entra: t1, t2, t3 (simbolicos).  Sale: xfk, yfk, zfk = posicion del centro de la plataforma.
% Sin "clear all" a proposito: lo usa Delta_jacobiano.m
f=0.15; e=0.05; La=0.25; Lb=0.55;
syms t1 t2 t3

% Paso 3 del PDF: R1-R2 y R1-R3 ->  a*x + b*y = d + k*z
a1=3*(f-e)+La*(2*cos(t1)+cos(t2));   b1=-sqrt(3)*(f-e+La*cos(t2));   d1=2*La*(f-e)*(cos(t1)-cos(t2));   k1=2*La*(sin(t1)-sin(t2));
a2=3*(f-e)+La*(2*cos(t1)+cos(t3));   b2= sqrt(3)*(f-e+La*cos(t3));   d2=2*La*(f-e)*(cos(t1)-cos(t3));   k2=2*La*(sin(t1)-sin(t3));

% Paso 4: Cramer ->  x = x0 + mx*z ,  y = y0 + my*z
det_=a1*b2-a2*b1;
x0=(d1*b2-d2*b1)/det_;   mx=(k1*b2-k2*b1)/det_;
y0=(a1*d2-a2*d1)/det_;   my=(a1*k2-a2*k1)/det_;

% Paso 5: meter x, y en R1 -> qa*z^2 + qb*z + qc = 0
qa=1+mx^2+my^2;
qb=2*(mx*(x0-(f-e+La*cos(t1)))+my*y0+La*sin(t1));
qc=(x0-(f-e+La*cos(t1)))^2+y0^2+La^2*sin(t1)^2-Lb^2;

% Paso 6: formula general (signo -: plataforma abajo)
zfk=(-qb-sqrt(qb^2-4*qa*qc))/(2*qa);
xfk=x0+mx*zfk;
yfk=y0+my*zfk;
