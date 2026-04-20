function T = forwardkinematicnew(theta,D_theta,D_d,D_a,D_alpha,Num)
%已知关节角求变换矩阵, theta为弧度
% a=[0,-424.997916,-392.248224,2.30502386e-03 ,1.01610378e-03,1.38925117e-04];
% d=[89.4567,0,0,109.314 ,94.649995,82.5023];
% alpha=deg2rad([89.956,0.44011169,0.49146636,90.01180219,-89.8248043,0.40996318]);
% beta = deg2rad([-0.46994071,0.27035829,0.55511236,0.06467491,0.46154763,-0.12041211]);
% 
a = [0,-424.5,-392.25,0.0 ,0.0,-0.0]-D_a;
d = [89.159,0.00,0.00,109.15 ,94.65,82.23]-D_d;
alpha = deg2rad([90,0,0,90,-90,0])-D_alpha;
theta = theta - D_theta;

% a = [0,-424.5,-392.25,0.0 ,0.0,-0.0]+D_a;
% d = [89.159,0.00,0.00,109.15 ,94.65,82.23]+D_d;
% alpha = deg2rad([90,0,0,90,-90,0])+D_alpha;
% theta = theta + D_theta;

% beta = deg2rad([0,0.05535829,0,0.06467491,-0.06154763,-0.02041211]);
beta = [0 0 0 0 0 0];


T01=T_para(theta(1),d(1),a(1),alpha(1),beta(1));
T12=T_para(theta(2),d(2),a(2),alpha(2),beta(2));
T23=T_para(theta(3),d(3),a(3),alpha(3),beta(3));
T34=T_para(theta(4),d(4),a(4),alpha(4),beta(4));
T45=T_para(theta(5),d(5),a(5),alpha(5),beta(5));
T56=T_para(theta(6),d(6),a(6),alpha(6),beta(6));

if Num == 1
    T = T01;
elseif Num == 2
    T = T01*T12;
elseif Num == 3
    T =T01*T12*T23;
elseif Num == 4
    T = T01*T12*T23*T34;
elseif Num == 5
    T=T01*T12*T23*T34*T45;
elseif Num == 6
    T=T01*T12*T23*T34*T45*T56;
elseif Num == 7
    T=T01*T_para(0,d(4),0,alpha(1));
elseif Num == 8
    T = T01*T12*T_para(0,d(4),0,alpha(1));

end

end

function T = T_para(theta,d,a,alpha,beta)
%{
        T=[ccc(theta),-sss(theta)*ccc(alpha),sss(theta)*sss(alpha),a*ccc(theta);
        sss(theta),ccc(theta)*ccc(alpha),-ccc(theta)*sss(alpha),a*sss(theta);
        0,sss(alpha),ccc(alpha),d;
        0,0,0,1];
%}
T=[ccc(theta)*ccc(beta)-sss(theta)*sss(alpha)*sss(beta),...
    -sss(theta)*ccc(alpha),ccc(theta)*sss(beta)+sss(theta)*sss(alpha)*ccc(beta),...
    a*ccc(theta);sss(theta)*ccc(beta)+ccc(theta)*sss(alpha)*sss(beta),...
    ccc(theta)*ccc(alpha),sss(theta)*sss(beta)-ccc(theta)*sss(alpha)*ccc(beta),...
    a*sss(theta);-ccc(alpha)*sss(beta),sss(alpha),ccc(alpha)*ccc(beta),d;...
    0,0,0,1];
end

function sss=sss(a)
%     sss=sin(a/180*pi);
sss=sin(a);
end

function ccc=ccc(a)
%     ccc=cos(a/180*pi);
ccc=cos(a);
end