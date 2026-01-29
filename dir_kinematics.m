function x = dir_kinematics(q,l1,l2)
x1 = l1*sin(q(1))+l2*sin(q(1)+q(2));
x2 = l1*cos(q(1)) + l2*cos(q(1)+q(2));

x = [x1;x2];
end