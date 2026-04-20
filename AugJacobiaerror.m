function Aug_J = AugJacobiaerror(theta)
a = [0,-424.5,-392.25,0.0 ,0.0,-0.0];
d = [89.159,0.00,0.00,109.15 ,94.65,82.23];
alpha = deg2rad([90,0,0,90,-90,0]);

for i = 1:6
    kd1{i} = [0 a(i)*cos(alpha(i)) -a(i)*sin(alpha(i))]'; % dtheta
    kd2{i} = [0 sin(alpha(i)) cos(alpha(i))]';  % dd
    kd3{i} = [1 0 0]';                          % da
    ksigma1{i} = [0 sin(alpha(i)) cos(alpha(i))]'; % dtheta,sig
    ksigma4{i} = [1 0 0]'; % dal sig
%     sigma = ksigma1{i} *dtheta + ksigma4{i}*dalpha;
%     d = kd1{i}*dtheta + kd2{i}*dd + kd3{i}*da;
end
for i = 1:6
    T{i} = [cos(theta(i)), -sin(theta(i))*cos(alpha(i)),sin(theta(i))*sin(alpha(i)),a(i)*cos(theta(i));
        sin(theta(i)),cos(theta(i))*cos(alpha(i)),-cos(theta(i))*sin(alpha(i)),a(i)*sin(theta(i));
        0,sin(alpha(i)),cos(alpha(i)),d(i);
        0,0,0,1];
end

TT = T{1}*T{2}*T{3}*T{4}*T{5}*T{6}; R = TT(1:3,1:3);
G{1} = T{2}*T{3}*T{4}*T{5}*T{6};  %G_inv{1} = inv(G{1});
G{2} = T{3}*T{4}*T{5}*T{6};  %G_inv{2} = inv(G{2});
G{3} = T{4}*T{5}*T{6};  %G_inv{3} = inv(G{3});
G{4} =T{5}*T{6};  %G_inv{4} = inv(G{4});
G{5} = T{6};  %G_inv{5} = inv(G{5});
G{6} = eye(4);  %G_inv{6} = [eye(3) [0 0 0]'; 0 0 0 1];
Tr = zeros(6,6);
Tr(1:3,1:3) = R; Tr(4:6,4:6) = R;

for i = 1:6
    Tm = G{i};
    n = Tm(1:3,1);  o = Tm(1:3,2);  a = Tm(1:3,3);  p = Tm(1:3,4);
    J0 = [ (ksigma1{i}'*cross(p,n))+kd1{i}'*n   kd2{i}'*n  kd3{i}'*n  ksigma4{i}'*cross(p,n);...
             (ksigma1{i}'*cross(p,o))+kd1{i}'*o   kd2{i}'*o  kd3{i}'*o  ksigma4{i}'*cross(p,o);...
             (ksigma1{i}'*cross(p,a))+kd1{i}'*a   kd2{i}'*a  kd3{i}'*a  ksigma4{i}'*cross(p,a);...
              ksigma1{i}'*cross(o,a)                  0          0      ksigma4{i}'*cross(o,a);...
              ksigma1{i}'*cross(a,n)                  0          0      ksigma4{i}'*cross(a,n);...
              ksigma1{i}'*cross(n,o)                  0          0      ksigma4{i}'*cross(n,o)];
      % J1 = R*J0(1:3,:);  J2 = R*J0(4:6,:);  J{i} = [J1;J2];
      J12 = Tr*J0;  J{i} = J12;
      % J{i} = J0;
          
end
Aug_J = [J{1}  J{2}  J{3}  J{4}  J{5} J{6}]; %% theta d a alpha
end