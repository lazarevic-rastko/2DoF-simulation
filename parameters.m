clear all; close all; clc

%% parametri simulacije
dt = 0.001;     % korak simulacije
T = 3 + 2;      % ukupno vreme simulacije
t = 0:dt:T-dt;
lengthT = T/dt; % broj koraka simulacije
g = 9.81;       % konstanta gravitacije
Fint = [-2; 0]; % spoljasnji poremecaj

%% parametri dinamike i kinematike
l1 = 0.3;       % [m] duzina prvog segmenta
l2 = 0.3;       % [m] duzina drugog segmenta
l=l2;
m1 = 2;         % [kg] masa prvog segmenta
m2 = 2;         % [kg] masa drugog segmenta
m=m2;
I1 = 0.015;      % [kgm2] moment inercije prvog segmenta
I2 = 0.015;      % [kgm2] moment inercije drugog segmenta
I= I2;
%% inicijalni uslovi
% Tacka A
q = [45*pi/180; 45*pi/180]; % inicijalna pozicija
dq = [0; 0];                % inicijalna brzina 
ddq = [0; 0];               % inicijalno ubrzanje

%% Inicijalna inverzna kinematika
xB = 0.3;
zB = 0;
xC = 0.3*sqrt(3);
zC = 0;

q_fB = inv_kinematics(xB,zB,l1,l2);
q_fC = inv_kinematics(xC,zC,l1,l2);

%% planiranje trajektorije

% deo A --> B
q_ref = zeros(2,lengthT);
dq_ref = zeros(2,lengthT);
ddq_ref = zeros(2,lengthT);

Tf1 = 0.5*T;
% prvi zglob
for i=1:lengthT/2
    q_ref(1,i) = q(1) + (q_fB(1)-q(1))*(-2*(t(i)/Tf1)^3+3*(t(i)/Tf1)^2) ;
    dq_ref(1,i) = (q_fB(1)-q(1))/Tf1*(-6*(t(i)/Tf1)^2+6*(t(i)/Tf1));
    ddq_ref(1,i) = (q_fB(1)-q(1))/(Tf1^2)*(-12*(t(i)/Tf1)+6);
end

%drugi zglob
for i=1:lengthT/2
    q_ref(2,i) = q(2) + (q_fB(2)-q(2))*(-2*(t(i)/Tf1)^3+3*(t(i)/Tf1)^2) ;
    dq_ref(2,i) = (q_fB(2)-q(2))/Tf1*(-6*(t(i)/Tf1)^2+6*(t(i)/Tf1));
    ddq_ref(2,i) = (q_fB(2)-q(2))/(Tf1^2)*(-12*(t(i)/Tf1)+6);
end

dq_ref2 = dq_ref;
ddq_ref2 = ddq_ref;

% deo B --> C

Tf2 = 0.5*T;
Ta = Tf2/4;
ddq_max1 = (q_fC(1)-q_fB(1))/(Tf2-Ta)/Ta;
ddq_max2 = (q_fC(2)-q_fB(2))/(Tf2-Ta)/Ta;

for i=lengthT/2+1:lengthT
    ti = i*dt;
    if (i*dt>0.5*T) && (i*dt<=0.5*T+Ta)
        %prvi zglob
        q_ref(1,i) = q_fB(1) + 0.5*ddq_max1*(ti-Tf2)^2;
        dq_ref(1,i) = ddq_max1*(ti-Tf2);
        ddq_ref(1,i) = ddq_max1;
        %drugi zglob
        q_ref(2,i) = q_fB(2) + 0.5*ddq_max2*(ti-Tf2)^2;
        dq_ref(2,i) = ddq_max2*(ti - Tf2);
        ddq_ref(2,i) = ddq_max2;

    elseif (i*dt>0.5*T+Ta) && (i*dt<=T-Ta)
        %prvi zglob
        q_ref(1,i) = q_fB(1) + ddq_max1*Ta*(ti-Tf2-Ta/2);
        dq_ref(1,i) = ddq_max1*Ta;
        ddq_ref(1,i) = 0;
        %drugi zglob
        q_ref(2,i) = q_fB(2) + ddq_max2*Ta*(ti-Tf2-Ta/2);
        dq_ref(2,i) = ddq_max2*Ta;
        ddq_ref(2,i) = 0;
    else
        %prvi zglob
        q_ref(1,i) = q_fC(1) - 0.5*ddq_max1*(T - ti)^2;
        dq_ref(1,i) = ddq_max1*(T-ti);
        ddq_ref(1,i) = -ddq_max1;
        %drugi zglob
        q_ref(2,i) = q_fC(2) - 0.5*ddq_max2*(T - ti)^2;
        dq_ref(2,i) = ddq_max2*(T-ti) ;
        ddq_ref(2,i) = -ddq_max2;
    end
end
q_ref2 = q_ref;
for i = lengthT/2+1:lengthT
    q_ref2(:,i) = q_fC;
end


figure(5)
plot(t,q_ref2(1,:),"LineWidth",2);
xlabel("t[s]");ylabel("angle[rad]");
title("Trajektorija prvog zgloba");grid on;

figure(6)
plot(t,q_ref2(2,:),LineWidth=2);
xlabel("t[s]");ylabel("angle[rad]");
title("Trajektorija drugog zgloba");grid on;

figure(7)
plot(t,dq_ref2(1,:),LineWidth=2);
xlabel("t[s]");ylabel("angle[rad]");
title("Brzina prvog zgloba");grid on;
figure(8)
plot(t,dq_ref2(2,:),LineWidth=2);
xlabel("t[s]");ylabel("angle[rad]");
title("Brzina drugog zgloba");grid on;

figure(7)
plot(t,ddq_ref2(1,:),LineWidth=2);
xlabel("t[s]");ylabel("angle[rad]");
title("Ubrzanje prvog zgloba");grid on;
figure(8)
plot(t,ddq_ref2(2,:),LineWidth=2);
xlabel("t[s]");ylabel("angle[rad]");
title("Ubrzanje drugog zgloba");grid on;



%% Simulacija 2-DoF robota

Kp1 = 27;
Kp2 = 27;

Kd1 = 23;
Kd2 = 23;

% unutrasnje koordinate
q_vec = zeros(2, lengthT);
dq_vec = zeros(2, lengthT);
% spoljasnje koordinate
x_vec = zeros(2,lengthT);
dx_vec = zeros(2, lengthT);
% pogonki moment
tau_vec = zeros(2,lengthT);


for i = 1:lengthT
    ti = i*dt;   
    
    % trenutna greška
    e  = q_ref2(:,i) - q;
    e(1) = Kp1*e(1);
    e(2) = Kp2*e(2);

    de = dq_ref2(:,i) - dq;
    de(1) = Kd1*de(1);
    de(2) = Kd2*de(2);

    u  = ddq_ref(:,i) + de + e;

    % matrice dinamike
    H = inertial(q,m1,l1,I1);
    C = vel_efects(m1,q,l1,dq);
    G = gravity(q,m1,l1,g);
    J = myJac(q,l1,l2);

    % tau
    tau_FB = H*u;
    tau_FF = C*dq + G;

    % spoljne sile
    if (i*dt >= 0.35*T && i*dt <= 0.4*T)
        Fint = [-2; 0];
    else
        Fint = [0; 0];
    end
    tau_int = J'*Fint;
    Tau = tau_FB + tau_FF + tau_int;

    % cuvanje vrednosti - unutrasnje koordinate
    q_vec(:,i) = q;
    dq_vec(:,i) = dq;
    % cuvanje vrednosti - spoljasnje vrednosti
    x = dir_kinematics(q,l1,l2);
    J = myJac(q,l1,l2);
    dx = J^(-1)*dq; 

    x_vec(:,i) = x;
    dx_vec(:,i) = dx;
    % cuvanje vrednosti pogonski moment
    tau_vec(:,i) = Tau; 

    
    % ODE45
    Q_4 = [q; dq];
    options = odeset('RelTol',1e-2,'AbsTol',1e-3,'MaxOrder',3);
    [~, Q_4_out] = ode45(@(t,Q) int_2DoF(ti,Q,m1,I1,l1,g,Fint,Tau), [ti ti+dt], Q_4, options);

    % ažuriranje
    Q_4 = Q_4_out(end,:)';
    q  = Q_4(1:2);
    dq = Q_4(3:4);

    % crtanje 
    if mod(i,20) == 0
        figure(15)
        plot([0 l1*sin(q(1)) l1*sin(q(1))+l2*sin(q(1)+q(2))], ...
             [0 l1*cos(q(1)) l1*cos(q(1))+l2*cos(q(1)+q(2))], ...
             '--rs','LineWidth',2,'MarkerEdgeColor','k', ...
             'MarkerFaceColor','g','MarkerSize',10);
        axis equal;
        axis([-0.75 0.75 -0.75 0.75]);
        title('2DoF robot');
        ylabel('z position [m]');
        xlabel('x position [m]');
        grid on;
        pause(0.01)
    end
end


%% prikaz rezultata

figure(1)
subplot(2,1,1)
%prvi zglob
plot(t,q_vec(1,:),LineWidth=2);hold on;
plot(t,q_ref2(1,:),LineWidth=2);grid on;
xlabel("t[s]");
legend("Stvarna vrednost","Referentna vrednost")
ylabel("angle[rad]");
title("Pozicija prvog zgloba");

subplot(2,1,2)
plot(t,q_vec(2,:),LineWidth=2);hold on;
plot(t,q_ref2(2,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("angle[rad]");
legend("Stvarna vrednost","Referentna vrednost")
title("Pozicija drugog zgloba");

figure(2)
subplot(2,1,1)
%prvi zglob
plot(t,dq_vec(1,:),LineWidth=2);hold on;
plot(t,dq_ref2(1,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("angle[rad/s]");
legend("Stvarna vrednost","Referentna vrednost")
title("Brzina prvog zgloba");

subplot(2,1,2)
plot(t,dq_vec(2,:),LineWidth=2);hold on;
plot(t,dq_ref2(2,:),LineWidth=2);grid on;
xlabel("t[s]");
legend("Stvarna vrednost","Referentna vrednost")
ylabel("angle[rad/s]");
title("Brzina drugog zgloba");

figure(3)
%prvi zglob
plot(x_vec(1,:),x_vec(2,:),LineWidth=2);grid on;
xlabel("x");
ylabel("z");
title("Pozicija u spoljasnjim koordinatama");

figure(4)
subplot(2,1,1)
plot(t,tau_vec(1,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("Tau[Nm]");
title("Pognoski moment prvog zgloba");

subplot(2,1,2)
plot(t,tau_vec(2,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("Tau[Nm]");
title("Pogonski moment dugog zgloba");


figure(21)
subplot(2,1,1)
plot(t,dx_vec(1,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("dx[m/s]");
title("X komponenta brzine");

subplot(2,1,2)
plot(t,dx_vec(2,:),LineWidth=2);grid on;
xlabel("t[s]");
ylabel("dz[m/s]");
title("Z komponenta brzine");

figure(22)
v = sqrt(dx_vec(1,:).^2+dx_vec(2,:).^2);
plot(t,v,LineWidth=2);grid on;
xlabel("t[s]");
ylabel("dx[m/s]");
title("Intenzitet rezultujuće brzine u spoljašnjim koordinatama");

%% prosečna brzina

vsr = median(v(1:1000));