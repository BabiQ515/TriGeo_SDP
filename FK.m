function T = FK(theta)
% a = [0,-424.5,-392.2,0.2 ,0.1,-0.1];
% d = [89,0.01,0.02,109.5 ,94.8,82.55];
% alpha = deg2rad([90.02,0.01,-0.01,90.02,-90,0.05]);

syms theta1 theta2 theta3 theta4 theta5 theta6
syms d1 d2 d3 d4 d5 d6
syms a1 a2 a3 a4 a5 a6
syms alpha1 alpha2 alpha3 alpha4 alpha5 alpha6
d = [d1, d2, d3, d4, d5, d6];
a = [a1, a2, a3, a4, a5, a6];
alpha = [alpha1, alpha2, alpha3, alpha4, alpha5, alpha6];
theta = [theta1, theta2, theta3, theta4, theta5, theta6];

for i = 1:6
    T{i} = [cos(theta(i)), -sin(theta(i))*cos(alpha(i)),sin(theta(i))*sin(alpha(i)),a(i)*cos(theta(i));
        sin(theta(i)),cos(theta(i))*cos(alpha(i)),-cos(theta(i))*sin(alpha(i)),a(i)*sin(theta(i));
        0,sin(alpha(i)),cos(alpha(i)),d(i);
        0,0,0,1];
end

G{1} = T{1}*T{2}*T{3}*T{4}*T{5}*T{6};  %G_inv{1} = inv(G{1});
% G{2} = T{2}*T{3}*T{4}*T{5}*T{6};  %G_inv{2} = inv(G{2});
% G{3} = T{3}*T{4}*T{5}*T{6};  %G_inv{3} = inv(G{3});
% G{4} = T{4}*T{5}*T{6};  %G_inv{4} = inv(G{4});
% G{5} = T{5}*T{6};  %G_inv{5} = inv(G{5});
% G{6} = T{6};  %G_inv{6} = [eye(3) [0 0 0]'; 0 0 0 1];
% T = G{Num};
T = G{1};
end