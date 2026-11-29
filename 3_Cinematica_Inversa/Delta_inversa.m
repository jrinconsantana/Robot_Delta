clear all;clc
%% ROBOT DELTA - CINEMATICA INVERSA: despejar theta de cada R
% Entra: posicion de la plataforma x, y, z.   Sale: t1, t2, t3.
% Cada R tiene UN solo angulo (R1 solo t1, R2 solo t2, R3 solo t3) -> se despeja cada una sola.
syms x y z f e La Lb t1 t2 t3

%% 1) Las R: el antebrazo i mide Lb  (muneca - codo, Pitagoras)
R1=(x+e-f-La*cos(t1))^2+y^2+(z+La*sin(t1))^2-Lb^2;
R2=(x-e/2+(f+La*cos(t2))/2)^2+(y+sqrt(3)/2*e-sqrt(3)/2*(f+La*cos(t2)))^2+(z+La*sin(t2))^2-Lb^2;
R3=(x-e/2+(f+La*cos(t3))/2)^2+(y-sqrt(3)/2*e+sqrt(3)/2*(f+La*cos(t3)))^2+(z+La*sin(t3))^2-Lb^2;

%% 2) Expandiendo cada R (y usando cos^2+sin^2=1) queda:   A*cos(t) + B*sin(t) = C
A1=2*La*(f-e-x);                B1=2*La*z;   C1=Lb^2-La^2-(f-e-x)^2-y^2-z^2;
A2=La*(x-sqrt(3)*y+2*f-2*e);    B2=2*La*z;   C2=Lb^2-La^2-(x-e/2+f/2)^2-(y+sqrt(3)/2*(e-f))^2-z^2;
A3=La*(x+sqrt(3)*y+2*f-2*e);    B3=2*La*z;   C3=Lb^2-La^2-(x-e/2+f/2)^2-(y-sqrt(3)/2*(e-f))^2-z^2;

% Comprobacion: R - (A*cos + B*sin - C) debe dar 0  (el A, B, C de arriba esta bien sacado)
chequeo_R1=simplify(R1-(A1*cos(t1)+B1*sin(t1)-C1))
chequeo_R2=simplify(R2-(A2*cos(t2)+B2*sin(t2)-C2))
chequeo_R3=simplify(R3-(A3*cos(t3)+B3*sin(t3)-C3))

%% 3) Despeje con la tangente del angulo medio:  tt = tan(t/2)
% cos(t) = (1-tt^2)/(1+tt^2),  sin(t) = 2*tt/(1+tt^2)
% -> (C+A)*tt^2 - 2*B*tt + (C-A) = 0  -> formula general (signo +: brazo hacia afuera)
th1=2*atan((B1+sqrt(A1^2+B1^2-C1^2))/(C1+A1))
th2=2*atan((B2+sqrt(A2^2+B2^2-C2^2))/(C2+A2))
th3=2*atan((B3+sqrt(A3^2+B3^2-C3^2))/(C3+A3))

%% 4) Prueba con numeros
datos=[0.15 0.05 0.25 0.55];   % f e La Lb
% a) home: (0, 0, -0.55) -> los tres deben dar 0.4422 rad
home=double(subs([th1 th2 th3],[f e La Lb x y z],[datos 0 0 -0.55]))
% b) el punto del PDF de la directa: (0.04724, -0.03602, -0.53883) -> debe dar (0.30, 0.55, 0.40)
punto=double(subs([th1 th2 th3],[f e La Lb x y z],[datos 0.047241293 -0.036020196 -0.538827540]))
