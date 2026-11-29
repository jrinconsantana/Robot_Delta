function y = MF_A(tau1,tau2,tau3,t1,t2,t3,x)
%% Bloque A*x (como el 2R).  x = estados [t1 t1p t2 t2p t3 t3p]
%% Constantes del CAD
f=0.15; e=0.05; La=0.25; Lb=0.55; g=9.80665;
m1=0.195795357590465;  lc1=0.101789159075397;  J1=1.560140594222778e-3;  mc=0.012979489506809;
m2=0.085186482721529;  J2=2.741792069112424e-3;  m3=0.154037369741185;
I0=m1*lc1^2+J1+mc*La^2+2*(m2/8+J2/(2*Lb^2))*La^2;   % inercia de cada brazo
mT=6*(m2/8+J2/(2*Lb^2))+m3+3*mc;                     % masa que arrastra la plataforma
c2=m2/4-J2/Lb^2;                                     % acople antebrazo-plataforma
kb=(m1*lc1+mc*La+m2*La/2)*g;                         % peso del brazo
kz=(3*m2/2+m3+3*mc)*g;                               % peso de plataforma + antebrazos

%% Posicion de la plataforma (cinematica directa)
a1=3*(f-e)+La*(2*cos(t1)+cos(t2));  b1=-sqrt(3)*(f-e+La*cos(t2));  d1=2*La*(f-e)*(cos(t1)-cos(t2));  k1=2*La*(sin(t1)-sin(t2));
a2=3*(f-e)+La*(2*cos(t1)+cos(t3));  b2= sqrt(3)*(f-e+La*cos(t3));  d2=2*La*(f-e)*(cos(t1)-cos(t3));  k2=2*La*(sin(t1)-sin(t3));
x0=(d1*b2-d2*b1)/(a1*b2-a2*b1);  mx=(k1*b2-k2*b1)/(a1*b2-a2*b1);
y0=(a1*d2-a2*d1)/(a1*b2-a2*b1);  my=(a1*k2-a2*k1)/(a1*b2-a2*b1);
qa=1+mx^2+my^2;
qb=2*(mx*(x0-(f-e+La*cos(t1)))+my*y0+La*sin(t1));
qc=(x0-(f-e+La*cos(t1)))^2+y0^2+La^2*sin(t1)^2-Lb^2;
pz=(-qb-sqrt(qb^2-4*qa*qc))/(2*qa);  px=x0+mx*pz;  py=y0+my*pz;

%% Piezas
% w = antebrazo (lo que esta al cuadrado dentro de R1, R2, R3)
w1=[px+e-f-La*cos(t1);          py;                              pz+La*sin(t1)];
w2=[px-(e-f-La*cos(t2))/2;  py+sqrt(3)/2*(e-f-La*cos(t2));   pz+La*sin(t2)];
w3=[px-(e-f-La*cos(t3))/2;  py-sqrt(3)/2*(e-f-La*cos(t3));   pz+La*sin(t3)];
% u = hacia donde se mueve el codo al girar su motor
u1=-La*[sin(t1); 0; cos(t1)];
u2=-La*[-sin(t2)/2;  sqrt(3)/2*sin(t2); cos(t2)];
u3=-La*[-sin(t3)/2; -sqrt(3)/2*sin(t3); cos(t3)];
s1=w1.'*u1;  s2=w2.'*u2;  s3=w3.'*u3;
% v = cuanto se mueve la plataforma [dx;dy;dz] por cada rad que gira el motor (Cramer de dR=0)
detW=w1.'*cross(w2,w3);
v1=cross(w2,w3)*s1/detW;
v2=cross(w3,w1)*s2/detW;
v3=cross(w1,w2)*s3/detW;

%% Euler-Lagrange simplificado:  M*tpp + G = tau
% M = masa que siente cada motor (M12 = acople entre motor 1 y 2)
M11=I0+mT*(v1.'*v1)+2*c2*(u1.'*v1);
M22=I0+mT*(v2.'*v2)+2*c2*(u2.'*v2);
M33=I0+mT*(v3.'*v3)+2*c2*(u3.'*v3);
M12=mT*(v1.'*v2)+c2*(u1.'*v2+u2.'*v1);
M13=mT*(v1.'*v3)+c2*(u1.'*v3+u3.'*v1);
M23=mT*(v2.'*v3)+c2*(u2.'*v3+u3.'*v2);
% G = peso que siente cada motor
G1=-kb*cos(t1)+kz*v1(3);
G2=-kb*cos(t2)+kz*v2(3);
G3=-kb*cos(t3)+kz*v3(3);
% Mi = inversa de M (cofactores)
detM=M11*(M22*M33-M23^2)-M12*(M12*M33-M13*M23)+M13*(M12*M23-M13*M22);
Mi11=(M22*M33-M23^2)/detM;  Mi12=(M13*M23-M12*M33)/detM;  Mi13=(M12*M23-M13*M22)/detM;
Mi22=(M11*M33-M13^2)/detM;  Mi23=(M12*M13-M11*M23)/detM;  Mi33=(M11*M22-M12^2)/detM;
% despeje de las aceleraciones
t1pp=Mi11*(tau1-G1)+Mi12*(tau2-G2)+Mi13*(tau3-G3);
t2pp=Mi12*(tau1-G1)+Mi22*(tau2-G2)+Mi23*(tau3-G3);
t3pp=Mi13*(tau1-G1)+Mi23*(tau2-G2)+Mi33*(tau3-G3);

%% Terminos de K (resultado del jacobian de Delta_jacobiano.m, escrito con nombres cortos)
n1=-La*[cos(t1); 0; -sin(t1)];
n2=-La*[-cos(t2)/2;  sqrt(3)/2*cos(t2); -sin(t2)];
n3=-La*[-cos(t3)/2; -sqrt(3)/2*cos(t3); -sin(t3)];
h=v1/s1+v2/s2+v3/s3;
r1=La^2-w1.'*n1;  r2=La^2-w2.'*n2;  r3=La^2-w3.'*n3;
q11=v1*(2*(v1.'*u1)-r1)/s1-h*(v1.'*v1);
q22=v2*(2*(v2.'*u2)-r2)/s2-h*(v2.'*v2);
q33=v3*(2*(v3.'*u3)-r3)/s3-h*(v3.'*v3);
q12=v1*(v2.'*u1)/s1+v2*(u2.'*v1)/s2-h*(v1.'*v2);
q13=v1*(v3.'*u1)/s1+v3*(u3.'*v1)/s3-h*(v1.'*v3);
q23=v2*(v3.'*u2)/s2+v3*(u3.'*v2)/s3-h*(v2.'*v3);
a=v1*t1pp+v2*t2pp+v3*t3pp;
b=u1*t1pp+u2*t2pp+u3*t3pp;
ap1=q11*t1pp+q12*t2pp+q13*t3pp;
ap2=q12*t1pp+q22*t2pp+q23*t3pp;
ap3=q13*t1pp+q23*t2pp+q33*t3pp;

%% K = "rigidez" (como el resorte: cuanto torque mas necesita cada motor si cambia t1, t2 o t3)
K11=kb*sin(t1)+kz*q11(3)+mT*(q11.'*a+v1.'*ap1)+c2*(n1.'*a+u1.'*ap1+q11.'*b+t1pp*(v1.'*n1));
K12=           kz*q12(3)+mT*(q12.'*a+v1.'*ap2)+c2*(       u1.'*ap2+q12.'*b+t2pp*(v1.'*n2));
K13=           kz*q13(3)+mT*(q13.'*a+v1.'*ap3)+c2*(       u1.'*ap3+q13.'*b+t3pp*(v1.'*n3));
K21=           kz*q12(3)+mT*(q12.'*a+v2.'*ap1)+c2*(       u2.'*ap1+q12.'*b+t1pp*(v2.'*n1));
K22=kb*sin(t2)+kz*q22(3)+mT*(q22.'*a+v2.'*ap2)+c2*(n2.'*a+u2.'*ap2+q22.'*b+t2pp*(v2.'*n2));
K23=           kz*q23(3)+mT*(q23.'*a+v2.'*ap3)+c2*(       u2.'*ap3+q23.'*b+t3pp*(v2.'*n3));
K31=           kz*q13(3)+mT*(q13.'*a+v3.'*ap1)+c2*(       u3.'*ap1+q13.'*b+t1pp*(v3.'*n1));
K32=           kz*q23(3)+mT*(q23.'*a+v3.'*ap2)+c2*(       u3.'*ap2+q23.'*b+t2pp*(v3.'*n2));
K33=kb*sin(t3)+kz*q33(3)+mT*(q33.'*a+v3.'*ap3)+c2*(n3.'*a+u3.'*ap3+q33.'*b+t3pp*(v3.'*n3));

%% Elementos de A (lo que imprime Delta_jacobiano.m:  A = -Mi*K, como masa-resorte)
A21=-(Mi11*K11+Mi12*K21+Mi13*K31);  A23=-(Mi11*K12+Mi12*K22+Mi13*K32);  A25=-(Mi11*K13+Mi12*K23+Mi13*K33);
A41=-(Mi12*K11+Mi22*K21+Mi23*K31);  A43=-(Mi12*K12+Mi22*K22+Mi23*K32);  A45=-(Mi12*K13+Mi22*K23+Mi23*K33);
A61=-(Mi13*K11+Mi23*K21+Mi33*K31);  A63=-(Mi13*K12+Mi23*K22+Mi33*K32);  A65=-(Mi13*K13+Mi23*K23+Mi33*K33);

%% Matriz A
A=[0   1  0   0  0   0;
   A21 0  A23 0  A25 0;
   0   0  0   1  0   0;
   A41 0  A43 0  A45 0;
   0   0  0   0  0   1;
   A61 0  A63 0  A65 0];
y=A*x;
