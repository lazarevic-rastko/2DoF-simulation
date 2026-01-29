function G = gravity(q,m,l,g)

 G11 =-(l*m*cos(q(1))+(l/2)*m*cos(q(1)) + (l/2)*m*cos(q(1)+q(2)))*g;
 G21 =-(l/2)*m*cos(q(1)+q(2))*g;
 G = [G11;G21];

end