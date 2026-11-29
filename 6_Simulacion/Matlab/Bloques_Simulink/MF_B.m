function y = MF_B(tau1,tau2,tau3,t1,t2,t3,u)
%% Bloque B*u (como el 2R).  u = entradas [tau1 tau2 tau3]
%% Constantes del CAD
f=0.15; e=0.05; La=0.25; Lb=0.55; g=9.80665;
m1=0.195795357590465;  lc1=0.101789159075397;  J1=1.560140594222778e-3;  mc=0.012979489506809;
m2=0.085186482721529;  J2=2.741792069112424e-3;  m3=0.154037369741185;
I0=m1*lc1^2+J1+mc*La^2+2*(m2/8+J2/(2*Lb^2))*La^2;   % inercia de cada brazo
mT=6*(m2/8+J2/(2*Lb^2))+m3+3*mc;                     % masa que arrastra la plataforma
c2=m2/4-J2/Lb^2;                                     % acople antebrazo-plataforma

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
w1=[px+e-f-La*cos(t1);          py;                              pz+La*sin(t1)];
w2=[px-(e-f-La*cos(t2))/2;  py+sqrt(3)/2*(e-f-La*cos(t2));   pz+La*sin(t2)];
w3=[px-(e-f-La*cos(t3))/2;  py-sqrt(3)/2*(e-f-La*cos(t3));   pz+La*sin(t3)];
u1=-La*[sin(t1); 0; cos(t1)];
u2=-La*[-sin(t2)/2;  sqrt(3)/2*sin(t2); cos(t2)];
u3=-La*[-sin(t3)/2; -sqrt(3)/2*sin(t3); cos(t3)];
s1=w1.'*u1;  s2=w2.'*u2;  s3=w3.'*u3;
detW=w1.'*cross(w2,w3);
v1=cross(w2,w3)*s1/detW;
v2=cross(w3,w1)*s2/detW;
v3=cross(w1,w2)*s3/detW;

%% M (masa que siente cada motor) y su inversa Mi
M11=I0+mT*(v1.'*v1)+2*c2*(u1.'*v1);
M22=I0+mT*(v2.'*v2)+2*c2*(u2.'*v2);
M33=I0+mT*(v3.'*v3)+2*c2*(u3.'*v3);
M12=mT*(v1.'*v2)+c2*(u1.'*v2+u2.'*v1);
M13=mT*(v1.'*v3)+c2*(u1.'*v3+u3.'*v1);
M23=mT*(v2.'*v3)+c2*(u2.'*v3+u3.'*v2);
detM=M11*(M22*M33-M23^2)-M12*(M12*M33-M13*M23)+M13*(M12*M23-M13*M22);
Mi11=(M22*M33-M23^2)/detM;  Mi12=(M13*M23-M12*M33)/detM;  Mi13=(M12*M23-M13*M22)/detM;
Mi22=(M11*M33-M13^2)/detM;  Mi23=(M12*M13-M11*M23)/detM;  Mi33=(M11*M22-M12^2)/detM;

%% Matriz B  (cuanto acelera cada motor por cada N*m = 1/M)
B=[0    0    0;
   Mi11 Mi12 Mi13;
   0    0    0;
   Mi12 Mi22 Mi23;
   0    0    0;
   Mi13 Mi23 Mi33];
y=B*u;
