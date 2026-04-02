function [x] = spring_displacement_2DOF(p_front, d_rear)
%Function for the calculation of the spring displacements of tensegrity robot
%
% VERSION 2DOF: compatibile con tensegrity_robot_kinematics_CAD_2DOF
%   Calcola le 4 lunghezze dei cavi/molle tra corpo anteriore e posteriore.
%
% INPUT:
%   p_front : punti del corpo anteriore [2x5]
%   d_rear  : punti del corpo posteriore [2x5]
%
% OUTPUT:
%   x : vettore [4x1] delle distanze (displacement delle molle)

x1 = norm(p_front(1:2,2) - d_rear(1:2,2)); % P2-D2
x2 = norm(p_front(1:2,5) - d_rear(1:2,5)); % P5-D5
x3 = norm(p_front(1:2,4) - d_rear(1:2,4)); % P4-D4
x4 = norm(p_front(1:2,3) - d_rear(1:2,3)); % P3-D3

x = [x1; x2; x3; x4];
end