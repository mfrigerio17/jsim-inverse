function qdd = forwardDynamics(ip, xm, qd, tau, fext)
g = 9.81;

if nargin < 5
    p_shoulder = zeros(6,1);
    p_upper_arm = zeros(6,1);
    p_forearm = zeros(6,1);
    p_wrist_1 = zeros(6,1);
    p_wrist_2 = zeros(6,1);
    p_wrist_3 = zeros(6,1);
else
    p_shoulder = - fext{1};
    p_upper_arm = - fext{2};
    p_forearm = - fext{3};
    p_wrist_1 = - fext{4};
    p_wrist_2 = - fext{5};
    p_wrist_3 = - fext{6};
end

qdd = zeros(6,1);

IA_shoulder = ip.shoulder.tensor6D;
IA_upper_arm = ip.upper_arm.tensor6D;
IA_forearm = ip.forearm.tensor6D;
IA_wrist_1 = ip.wrist_1.tensor6D;
IA_wrist_2 = ip.wrist_2.tensor6D;
IA_wrist_3 = ip.wrist_3.tensor6D;


% + Link shoulder
%    body velocity
v_shoulder = [0;0;qd(1);0;0;0];

%    bias force
p_shoulder = p_shoulder + vxIv(qd(1), IA_shoulder);


% + Link upper_arm
%    body velocity
v_upper_arm = xm.upper_arm_X_shoulder.mx * v_shoulder;
v_upper_arm(3) = v_upper_arm(3) + qd(2);

%    velocity-product acceleration term
vcross = vcross_mx(v_upper_arm);
c_upper_arm = vcross(:,3) * qd(2);

%    bias force
p_upper_arm = p_upper_arm + -vcross' * IA_upper_arm * v_upper_arm; %%%vxIv(v_upper_arm, IA_upper_arm);


% + Link forearm
%    body velocity
v_forearm = xm.forearm_X_upper_arm.mx * v_upper_arm;
v_forearm(3) = v_forearm(3) + qd(3);

%    velocity-product acceleration term
vcross = vcross_mx(v_forearm);
c_forearm = vcross(:,3) * qd(3);

%    bias force
p_forearm = p_forearm + -vcross' * IA_forearm * v_forearm; %%%vxIv(v_forearm, IA_forearm);


% + Link wrist_1
%    body velocity
v_wrist_1 = xm.wrist_1_X_forearm.mx * v_forearm;
v_wrist_1(3) = v_wrist_1(3) + qd(4);

%    velocity-product acceleration term
vcross = vcross_mx(v_wrist_1);
c_wrist_1 = vcross(:,3) * qd(4);

%    bias force
p_wrist_1 = p_wrist_1 + -vcross' * IA_wrist_1 * v_wrist_1; %%%vxIv(v_wrist_1, IA_wrist_1);


% + Link wrist_2
%    body velocity
v_wrist_2 = xm.wrist_2_X_wrist_1.mx * v_wrist_1;
v_wrist_2(3) = v_wrist_2(3) + qd(5);

%    velocity-product acceleration term
vcross = vcross_mx(v_wrist_2);
c_wrist_2 = vcross(:,3) * qd(5);

%    bias force
p_wrist_2 = p_wrist_2 + -vcross' * IA_wrist_2 * v_wrist_2; %%%vxIv(v_wrist_2, IA_wrist_2);


% + Link wrist_3
%    body velocity
v_wrist_3 = xm.wrist_3_X_wrist_2.mx * v_wrist_2;
v_wrist_3(3) = v_wrist_3(3) + qd(6);

%    velocity-product acceleration term
vcross = vcross_mx(v_wrist_3);
c_wrist_3 = vcross(:,3) * qd(6);

%    bias force
p_wrist_3 = p_wrist_3 + -vcross' * IA_wrist_3 * v_wrist_3; %%%vxIv(v_wrist_3, IA_wrist_3);



% ---------------------- SECOND PASS ---------------------- %


% + Link wrist_3
wrist_3_u = tau(6) - p_wrist_3(3);
wrist_3_U = IA_wrist_3(:,3);
wrist_3_D = wrist_3_U(3);

Ia_r = IA_wrist_3 - wrist_3_U/wrist_3_D * wrist_3_U';
pa = p_wrist_3 + Ia_r * c_wrist_3 + wrist_3_U * wrist_3_u/wrist_3_D;
IaB = xm.wrist_3_X_wrist_2.mx' * Ia_r * xm.wrist_3_X_wrist_2.mx;    %% ctransform_Ia_revolute(Ia_r, xm.wrist_3_X_wrist_2.mx.ct, IaB);
IA_wrist_2 = IA_wrist_2 + IaB;
p_wrist_2 = p_wrist_2 + xm.wrist_3_X_wrist_2.mx' * pa;

% + Link wrist_2
wrist_2_u = tau(5) - p_wrist_2(3);
wrist_2_U = IA_wrist_2(:,3);
wrist_2_D = wrist_2_U(3);

Ia_r = IA_wrist_2 - wrist_2_U/wrist_2_D * wrist_2_U';
pa = p_wrist_2 + Ia_r * c_wrist_2 + wrist_2_U * wrist_2_u/wrist_2_D;
IaB = xm.wrist_2_X_wrist_1.mx' * Ia_r * xm.wrist_2_X_wrist_1.mx;    %% ctransform_Ia_revolute(Ia_r, xm.wrist_2_X_wrist_1.mx.ct, IaB);
IA_wrist_1 = IA_wrist_1 + IaB;
p_wrist_1 = p_wrist_1 + xm.wrist_2_X_wrist_1.mx' * pa;

% + Link wrist_1
wrist_1_u = tau(4) - p_wrist_1(3);
wrist_1_U = IA_wrist_1(:,3);
wrist_1_D = wrist_1_U(3);

Ia_r = IA_wrist_1 - wrist_1_U/wrist_1_D * wrist_1_U';
pa = p_wrist_1 + Ia_r * c_wrist_1 + wrist_1_U * wrist_1_u/wrist_1_D;
IaB = xm.wrist_1_X_forearm.mx' * Ia_r * xm.wrist_1_X_forearm.mx;    %% ctransform_Ia_revolute(Ia_r, xm.wrist_1_X_forearm.mx.ct, IaB);
IA_forearm = IA_forearm + IaB;
p_forearm = p_forearm + xm.wrist_1_X_forearm.mx' * pa;

% + Link forearm
forearm_u = tau(3) - p_forearm(3);
forearm_U = IA_forearm(:,3);
forearm_D = forearm_U(3);

Ia_r = IA_forearm - forearm_U/forearm_D * forearm_U';
pa = p_forearm + Ia_r * c_forearm + forearm_U * forearm_u/forearm_D;
IaB = xm.forearm_X_upper_arm.mx' * Ia_r * xm.forearm_X_upper_arm.mx;    %% ctransform_Ia_revolute(Ia_r, xm.forearm_X_upper_arm.mx.ct, IaB);
IA_upper_arm = IA_upper_arm + IaB;
p_upper_arm = p_upper_arm + xm.forearm_X_upper_arm.mx' * pa;

% + Link upper_arm
upper_arm_u = tau(2) - p_upper_arm(3);
upper_arm_U = IA_upper_arm(:,3);
upper_arm_D = upper_arm_U(3);

Ia_r = IA_upper_arm - upper_arm_U/upper_arm_D * upper_arm_U';
pa = p_upper_arm + Ia_r * c_upper_arm + upper_arm_U * upper_arm_u/upper_arm_D;
IaB = xm.upper_arm_X_shoulder.mx' * Ia_r * xm.upper_arm_X_shoulder.mx;    %% ctransform_Ia_revolute(Ia_r, xm.upper_arm_X_shoulder.mx.ct, IaB);
IA_shoulder = IA_shoulder + IaB;
p_shoulder = p_shoulder + xm.upper_arm_X_shoulder.mx' * pa;

% + Link shoulder
shoulder_u = tau(1) - p_shoulder(3);
shoulder_U = IA_shoulder(:,3);
shoulder_D = shoulder_U(3);



% ---------------------- THIRD PASS ---------------------- %
a_shoulder = xm.shoulder_X_base.mx(:,6) * g;
qdd(1) = (shoulder_u - dot(shoulder_U, a_shoulder)) / shoulder_D;
a_shoulder(3) = a_shoulder(3) + qdd(1);

a_upper_arm = xm.upper_arm_X_shoulder.mx * a_shoulder + c_upper_arm;
qdd(2) = (upper_arm_u - dot(upper_arm_U, a_upper_arm)) / upper_arm_D;
a_upper_arm(3) = a_upper_arm(3) + qdd(2);

a_forearm = xm.forearm_X_upper_arm.mx * a_upper_arm + c_forearm;
qdd(3) = (forearm_u - dot(forearm_U, a_forearm)) / forearm_D;
a_forearm(3) = a_forearm(3) + qdd(3);

a_wrist_1 = xm.wrist_1_X_forearm.mx * a_forearm + c_wrist_1;
qdd(4) = (wrist_1_u - dot(wrist_1_U, a_wrist_1)) / wrist_1_D;
a_wrist_1(3) = a_wrist_1(3) + qdd(4);

a_wrist_2 = xm.wrist_2_X_wrist_1.mx * a_wrist_1 + c_wrist_2;
qdd(5) = (wrist_2_u - dot(wrist_2_U, a_wrist_2)) / wrist_2_D;
a_wrist_2(3) = a_wrist_2(3) + qdd(5);

a_wrist_3 = xm.wrist_3_X_wrist_2.mx * a_wrist_2 + c_wrist_3;
qdd(6) = (wrist_3_u - dot(wrist_3_U, a_wrist_3)) / wrist_3_D;
a_wrist_3(3) = a_wrist_3(3) + qdd(6);


end

function ret = vxIv(omegaz, I)
    wz2 = omegaz*omegaz;
    ret = zeros(6,1);
    ret(1) = -I(2,3) * wz2;
    ret(2) =  I(1,2) * wz2;
    %%ret(3) =  0;
    ret(4) =  I(2,6) * wz2;
    ret(5) =  I(3,4) * wz2;
    %%ret(6) =  0;
end

function vc = vcross_mx(v)
    vc = [   0    -v(3)  v(2)   0     0     0    ;
             v(3)  0    -v(1)   0     0     0    ;
            -v(2)  v(1)  0      0     0     0    ;
             0    -v(6)  v(5)   0    -v(3)  v(2) ;
             v(6)  0    -v(4)   v(3)  0    -v(1) ;
            -v(5)  v(4)  0     -v(2)  v(1)  0    ];
end

