clear all;clc
%% ROBOT DELTA - JACOBIANO (logica del 2R): A, B, C, D
% Euler-Lagrange simplificado:  M*tpp + G = tau   (velocidades = 0, como t1p=0 del 2R)

%% Constantes del CAD (DataFile)
f=0.15; e=0.05; La=0.25; Lb=0.55; g=9.80665;
m1=0.195795357590465;  lc1=0.101789159075397;  J1=1.560140594222778e-3;  mc=0.012979489506809;
m2=0.085186482721529;  J2=2.741792069112424e-3;  m3=0.154037369741185;
I0=m1*lc1^2+J1+mc*La^2+2*(m2/8+J2/(2*Lb^2))*La^2;   % inercia de cada brazo
mT=6*(m2/8+J2/(2*Lb^2))+m3+3*mc;                     % masa que arrastra la plataforma
c2=m2/4-J2/Lb^2;                                     % acople antebrazo-plataforma
kb=(m1*lc1+mc*La+m2*La/2)*g;                         % peso del brazo
kz=(3*m2/2+m3+3*mc)*g;                               % peso de plataforma + antebrazos

syms t1 t1p t1pp t2 t2p t2pp t3 t3p t3pp tau1 tau2 tau3 x y z

%% 1) Piezas (salen de las R)
% w = antebrazo (lo que esta al cuadrado dentro de R1, R2, R3)
w1=[x+e-f-La*cos(t1);          y;                              z+La*sin(t1)];
w2=[x-(e-f-La*cos(t2))/2;  y+sqrt(3)/2*(e-f-La*cos(t2));   z+La*sin(t2)];
w3=[x-(e-f-La*cos(t3))/2;  y-sqrt(3)/2*(e-f-La*cos(t3));   z+La*sin(t3)];
% u = hacia donde se mueve el codo al girar su motor
u1=-La*[sin(t1); 0; cos(t1)];
u2=-La*[-sin(t2)/2;  sqrt(3)/2*sin(t2); cos(t2)];
u3=-La*[-sin(t3)/2; -sqrt(3)/2*sin(t3); cos(t3)];
s1=w1.'*u1;  s2=w2.'*u2;  s3=w3.'*u3;
% v = cuanto se mueve la plataforma [dx;dy;dz] por cada rad del motor (derivar las R y Cramer)
detW=w1.'*cross(w2,w3);
v1=cross(w2,w3)*s1/detW;
v2=cross(w3,w1)*s2/detW;
v3=cross(w1,w2)*s3/detW;

%% 2) Euler-Lagrange simplificado:  M*tpp + G = tau
M11=I0+mT*(v1.'*v1)+2*c2*(u1.'*v1);
M22=I0+mT*(v2.'*v2)+2*c2*(u2.'*v2);
M33=I0+mT*(v3.'*v3)+2*c2*(u3.'*v3);
M12=mT*(v1.'*v2)+c2*(u1.'*v2+u2.'*v1);
M13=mT*(v1.'*v3)+c2*(u1.'*v3+u3.'*v1);
M23=mT*(v2.'*v3)+c2*(u2.'*v3+u3.'*v2);
G1=-kb*cos(t1)+kz*v1(3);
G2=-kb*cos(t2)+kz*v2(3);
G3=-kb*cos(t3)+kz*v3(3);
M=[M11 M12 M13; M12 M22 M23; M13 M23 M33];   G=[G1;G2;G3];
eqs=M*[t1pp;t2pp;t3pp]+G;                    % = tau

%% 3) Jacobiano
estados=[t1;t1p;t2;t2p;t3;t3p];
entradas=[tau1;tau2;tau3];
salidas=[t1;t2;t3];
% K = jacobiano de eqs respecto a t1,t2,t3   (x,y,z dependen de t -> regla de la cadena con v1,v2,v3)
K=jacobian(eqs,[t1 t2 t3])+jacobian(eqs,[x y z])*[v1 v2 v3];
% despeje: tpp = Mi*(tau-G)  ->  B = Mi ;  derivando M*tpp+G = tau con tau fijo  ->  A = -Mi*K
% (Mi = inversa de M y K11..K33 se escriben con nombre corto: asi van al bloque)
syms Mi11 Mi12 Mi13 Mi22 Mi23 Mi33 K11 K12 K13 K21 K22 K23 K31 K32 K33
Mi=[Mi11 Mi12 Mi13; Mi12 Mi22 Mi23; Mi13 Mi23 Mi33];
Kn=[K11 K12 K13; K21 K22 K23; K31 K32 K33];
tpp=Mi*([tau1;tau2;tau3]-G);
fx=[t1p;tpp(1);t2p;tpp(2);t3p;tpp(3)];
Ab=-Mi*Kn;
A=[0       1  0       0  0       0;
   Ab(1,1) 0  Ab(1,2) 0  Ab(1,3) 0;
   0       0  0       1  0       0;
   Ab(2,1) 0  Ab(2,2) 0  Ab(2,3) 0;
   0       0  0       0  0       1;
   Ab(3,1) 0  Ab(3,2) 0  Ab(3,3) 0]
B=jacobian(fx,entradas)
C=jacobian(salidas,estados)
D=jacobian(salidas,entradas)
largo_K11=length(char(K(1,1)))   % el K que sale del jacobian es largo: en el bloque va simplificado con nombres

%% 4) Desacople (iteraciones de los apuntes):  ci*A^(k-1)*B hasta que no de cero
it1=[C(1,:)*B; C(2,:)*B; C(3,:)*B]            % k=1: ci*A^0*B = 0  -> sigue
it2=[C(1,:)*A*B; C(2,:)*A*B; C(3,:)*A*B]      % k=2: ci*A^1*B = filas de Mi (no cero) -> v1=v2=v3=2
E=it2                                         % E = Mi
H=[C(1,:)*A^2; C(2,:)*A^2; C(3,:)*A^2]        % H = ci*A^v
Gd=inv(E)                                     % G = inv(E) = M  (la inversa de la inversa)
F=simplify(Gd*H)                              % F = G*H  ->  sale -K intercalado con ceros (va al bloque MF_F)
detE=simplify(det(E))                         % debe ser distinto de 0 (=1/det(M))
polos_desacoplado=simplify(eig(A-B*F))        % deben salir 6 ceros (3 dobles integradores)

%% 5) Control PID discreto por asignacion de polos (uno por motor: cada canal es 1/s^2)
% Parabola -> el lazo necesita 3 integradores; la planta ya trae 2 -> el control pone 1:
%   C(z) = (r0 + r1 z^-1 + r2 z^-2) / ((1 - z^-1)(1 - s0 z^-1))
ft = tf(1,[1 0 0])                 % planta desacoplada
tm = 0.01                          % periodo de muestreo
fz = c2d(ft,tm)                    % ZOH: (tm^2/2)(z^-1 + z^-2)/(1 - 2z^-1 + z^-2)
num = cell2mat(fz.num)
den = cell2mat(fz.den)
n1 = num(2)
n2 = num(3)
d1 = -den(2)                       % = 2
d2 = den(3)                        % = 1
%       1      s0       r0  r1  r2
Ad= [   1      0        0   0   0;
     (-1-d1)  -1        n1  0   0;
     (d1+d2) (1+d1)     n2  n1  0;
     (-d2)   (-d1-d2)   0   n2  n1;
        0      d2       0   0   n2]
% polos deseados: par dominante (ts, zeta) + 2 polos rapidos en z = 0.1
tsd = 1
cd  = 1
wn  = 4/(tsd*cd)
polos = roots([1 2*cd*wn wn^2]);
s = polos(1);
a = -real(s)
w = imag(s)
p1 = -2*exp(-a*tm)*cos(w*tm)
p2 = exp(-2*a*tm)                  % |z|^2 = e^(-2 a tm)
PDZ = conv(conv([1 p1 p2],[1 -0.1]),[1 -0.1]).'
xc = Ad\PDZ                        % xc(1) debe dar 1
s0 = xc(2)
r0 = xc(3)
r1 = xc(4)
r2 = xc(5)
numc = [r0 r1 r2]                  % bloque Discrete Transfer Fcn
denc = conv([1 -1],[1 -s0])        % (z-1)(z-s0)
polos_lazo = abs(roots(conv(den,denc) + [0 conv(num(2:3),numc)]))   % deben dar 0.9608 0.9608 0.1 0.1



