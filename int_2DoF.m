function dydt_Q_4 = int_2DoF(t,Q_4,m,I,l,g,Fint,Tau)
    % Matrice dinamike
    H = inertial(Q_4(1:2), m, l, I);
    C = vel_efects(m, Q_4(1:2), l, Q_4(3:4));
    G = gravity(Q_4(1:2), m, l, g);

    % Jacobian za spoljne sile
    J = myJac(Q_4(1:2), l, l);
    %tau_ext = J'*Fint;
    tau_ext = 0;

    % Diferencijalne jednačine
    dq  = Q_4(3:4);                  
    ddq = H \ (Tau + tau_ext - C*dq - G);  

    % Povratna vrednost (4x1 kolona)
    dydt_Q_4 = [dq; ddq];  
end
