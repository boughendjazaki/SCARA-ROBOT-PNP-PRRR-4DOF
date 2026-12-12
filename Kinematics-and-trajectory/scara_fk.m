function pose = scara_fk(q, p)
%SCARA_FK  Forward kinematics of the PRRR SCARA.
%   pose = scara_fk(q, p)
%   q    : N x 4 joint values [d th2 th3 th4]   (m, rad)
%   pose : N x 4 end-effector [x y z psi]       (m, rad)

x   = p.l1*cos(q(:,2)) + p.l2*cos(q(:,2) + q(:,3));
y   = p.l1*sin(q(:,2)) + p.l2*sin(q(:,2) + q(:,3));
z   = q(:,1) + p.z0;
psi = q(:,2) + q(:,3) + q(:,4);
pose = [x, y, z, psi];
end
