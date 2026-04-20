function J = calculate_J(theta_values) 
    load diffT_J.mat
    syms theta1 
    syms theta2 
    syms theta3 
    syms theta4 
    syms theta5 
    syms theta6
J = zeros(6,24);
for i = 1:6
    % syms theta1 theta2 theta3 theta4 theta5 theta6
    J1i = double(subs(J1(:,:, i), [theta1, theta2, theta3, theta4, theta5, theta6], theta_values));
    syms theta1 theta2 theta3 theta4 theta5 theta6
    J2i = double(subs(J2(:,:, i), [theta1, theta2, theta3, theta4, theta5, theta6], theta_values));
    syms theta1 theta2 theta3 theta4 theta5 theta6
    J3i = double(subs(J3(:,:, i), [theta1, theta2, theta3, theta4, theta5, theta6], theta_values));
    syms theta1 theta2 theta3 theta4 theta5 theta6
    J4i = double(subs(J4(:,:, i), [theta1, theta2, theta3, theta4, theta5, theta6], theta_values));
    J(:,4*i-3:4*i) = [matrixToTwist(J1i ) matrixToTwist(J2i )...
        matrixToTwist(J3i ) matrixToTwist(J4i )];
end
