% clear all; clc
% % Define symbolic variables for joint angles (theta), link lengths (d, a), and twists (alpha)

% % Compute forward kinematics transformation T0e for symbolic parameters
% % T0e = zhengyundongxue(theta, 6); % T0e is the transformation matrix to the end-effector
%
% % Initialize Jacobian matrices for translational part
%
% % Initialize Jacobian matrices for rotational part
%{
syms theta1 theta2 theta3 theta4 theta5 theta6
syms d1 d2 d3 d4 d5 d6
syms a1 a2 a3 a4 a5 a6
syms alpha1 alpha2 alpha3 alpha4 alpha5 alpha6
d = [d1, d2, d3, d4, d5, d6];
a = [a1, a2, a3, a4, a5, a6];
alpha = [alpha1, alpha2, alpha3, alpha4, alpha5, alpha6];
theta = [theta1, theta2, theta3, theta4, theta5, theta6];

T0e = FK(theta);
% Compute partial derivatives for each parameter in the translational Jacobian
for i = 1:6
    % position = T0e(1:3, 4);% Position component of the transformation matrix
    % Partial derivative with respect to theta_i
    syms theta1 theta2 theta3 theta4 theta5 theta6
     theta = [theta1, theta2, theta3, theta4, theta5, theta6];
    M_theta(:,:, i) = diff(T0e, theta(i));

    % Partial derivative with respect to d_i
    M_d(:,:, i) = diff(T0e, d(i));

    % Partial derivative with respect to a_i
    M_a(:,:, i) = diff(T0e, a(i));

    % Partial derivative with respect to alpha_i
    M_alpha(:,:, i) = diff(T0e, alpha(i));

end
%}


function J = CalJacobian(theta_values,D_theta0,D_d0,D_a0,D_alpha0)

% 定义具体的数值参数
syms theta1 theta2 theta3 theta4 theta5 theta6
syms d1 d2 d3 d4 d5 d6
syms a1 a2 a3 a4 a5 a6
syms alpha1 alpha2 alpha3 alpha4 alpha5 alpha6
load diffTnew.mat

a_values = [0,-424.5,-392.25,0.0 ,0.0,-0.0]-D_a0;
d_values = [89.159,0.00,0.00,109.15 ,94.65,82.23]-D_d0;
alpha_values = deg2rad([90,0,0,90,-90,0])-D_alpha0;
theta_values = theta_values - D_theta0;
T0e = zhengyundongxue(theta_values,6);%inv_T = double(inv(T0e));
% T0e = double(subs(T0e, [theta1, theta2, theta3, theta4, theta5, theta6,a1, a2, a3, a4, a5, a6,...
%         d1, d2, d3, d4, d5, d6,alpha1, alpha2, alpha3, alpha4, alpha5, alpha6], [theta_values,a_values,d_values,alpha_values]));
% inv_T = double(inv(T0e));
J = zeros(6,24);
for i = 1:6
    Mt =   M_theta(:,:, i);
    Md =   M_d(:,:, i);
    Ma =   M_a(:,:, i);
    Mal =  M_alpha(:,:, i);
    Mt = double(subs(Mt, [theta1, theta2, theta3, theta4, theta5, theta6,a1, a2, a3, a4, a5, a6,...
        d1, d2, d3, d4, d5, d6,alpha1, alpha2, alpha3, alpha4, alpha5, alpha6], [theta_values,a_values,d_values,alpha_values]));

    Md = double(subs(Md, [theta1, theta2, theta3, theta4, theta5, theta6,a1, a2, a3, a4, a5, a6,...
        d1, d2, d3, d4, d5, d6,alpha1, alpha2, alpha3, alpha4, alpha5, alpha6], [theta_values,a_values,d_values,alpha_values]));


    Ma = double(subs(Ma, [theta1, theta2, theta3, theta4, theta5, theta6,a1, a2, a3, a4, a5, a6,...
        d1, d2, d3, d4, d5, d6,alpha1, alpha2, alpha3, alpha4, alpha5, alpha6], [theta_values,a_values,d_values,alpha_values]));


    Mal = double(subs(Mal, [theta1, theta2, theta3, theta4, theta5, theta6,a1, a2, a3, a4, a5, a6,...
        d1, d2, d3, d4, d5, d6,alpha1, alpha2, alpha3, alpha4, alpha5, alpha6], [theta_values,a_values,d_values,alpha_values]));
    
    J1 = double(T0e\Mt); 
    J2 = double(T0e\Md);
    J3 = double(T0e\Ma);
    J4 = double(T0e\Mal);
    % Ti = GMatrix(theta_values,i);inv_T = double(inv(Ti)); 
    %  J1 = double(inv_T*Mt*Ti); 
    % J2 = double(inv_T*Md*Ti);
    % J3 = double(inv_T*Ma*Ti);
    % J4 = double(inv_T*Mal*Ti);
    J(:,4*i-3:4*i) = [matrixToTwist(J1) matrixToTwist(J2) matrixToTwist(J3) matrixToTwist(J4)];
end



end
