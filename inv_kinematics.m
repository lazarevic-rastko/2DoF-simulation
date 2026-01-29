function q = inv_kinematics(x,z,l1,l2)

q2 = acos((x^2+z^2-l1^2-l2^2)/(2*l1*l2));

k1 = l2*cos(q2);
k2 = l2*sin(q2);
A = (l1+k1)^2 + k2^2;

q1 = asin(x/sqrt(A)) - atan(k2/(l1+k1));

q = [q1;q2];

end