function H = inertial(q,m,l,I)
 H11 = 2*(0.5*m*l^2 + 0.5*m*(l/2)^2+0.5*m*(l/2)^2+l*(l/2)*m*cos(q(2))...
 +0.5*I);
 H12 = (l/2)^2*m + l*(l/2)*cos(q(2));
 H21 = H12;
 H22 = (l/2)^2*m + I;
 H = [H11 H12;H21 H22];



end