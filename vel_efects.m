function C = vel_efects(m,q,l,dq)
 C11 =-2*l*(l/2)*m*sin(q(2))*dq(2);
 C12 = l*(l/2)*m*sin(q(2))*dq(2);
 C21 = l*(l/2)*m*sin(q(2))*dq(1);
 C22 = 0;
 
 C = [C11 C12;...
 C21 C22];
end