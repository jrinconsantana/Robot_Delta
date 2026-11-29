function [t1,t2,t3,tau1,tau2,tau3] = MF_entradas(x,y,z)
%% Bloque de entradas (como el 2R): x, y, z deseados -> angulos y torque de equilibrio
%% Constantes del CAD
f=0.15; e=0.05; La=0.25; Lb=0.55; g=9.80665;
m1=0.195795357590465;  lc1=0.101789159075397;  mc=0.012979489506809;
m2=0.085186482721529;  m3=0.154037369741185;
kb=(m1*lc1+mc*La+m2*La/2)*g;      % peso del brazo
kz=(3*m2/2+m3+3*mc)*g;            % peso de plataforma + antebrazos

%% Cinematica inversa
A1=2*La*(f-e-x);             B1=2*La*z;  C1=Lb^2-La^2-(f-e-x)^2-y^2-z^2;
A2=La*(x-sqrt(3)*y+2*f-2*e); B2=2*La*z;  C2=Lb^2-La^2-(x-e/2+f/2)^2-(y+sqrt(3)/2*(e-f))^2-z^2;
A3=La*(x+sqrt(3)*y+2*f-2*e); B3=2*La*z;  C3=Lb^2-La^2-(x-e/2+f/2)^2-(y-sqrt(3)/2*(e-f))^2-z^2;
t1=2*atan((B1+sqrt(A1^2+B1^2-C1^2))/(C1+A1));
t2=2*atan((B2+sqrt(A2^2+B2^2-C2^2))/(C2+A2));
t3=2*atan((B3+sqrt(A3^2+B3^2-C3^2))/(C3+A3));

%% Piezas: antebrazos w, codos u, cuanto se mueve la plataforma v
w1=[x+e-f-La*cos(t1);          y;                              z+La*sin(t1)];
w2=[x-(e-f-La*cos(t2))/2;  y+sqrt(3)/2*(e-f-La*cos(t2));   z+La*sin(t2)];
w3=[x-(e-f-La*cos(t3))/2;  y-sqrt(3)/2*(e-f-La*cos(t3));   z+La*sin(t3)];
u1=-La*[sin(t1); 0; cos(t1)];
u2=-La*[-sin(t2)/2;  sqrt(3)/2*sin(t2); cos(t2)];
u3=-La*[-sin(t3)/2; -sqrt(3)/2*sin(t3); cos(t3)];
s1=w1.'*u1;  s2=w2.'*u2;  s3=w3.'*u3;
detW=w1.'*cross(w2,w3);
v1=cross(w2,w3)*s1/detW;
v2=cross(w3,w1)*s2/detW;
v3=cross(w1,w2)*s3/detW;

%% Torque de equilibrio = G (todo quieto: tpp = 0  ->  tau = G)
tau1=-kb*cos(t1)+kz*v1(3);
tau2=-kb*cos(t2)+kz*v2(3);
tau3=-kb*cos(t3)+kz*v3(3);
