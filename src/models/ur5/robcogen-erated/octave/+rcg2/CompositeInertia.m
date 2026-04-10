classdef CompositeInertia < handle
properties
    ip
    xm
    Ic_shoulder
    Ic_upper_arm
    Ic_forearm
    Ic_wrist_1
    Ic_wrist_2
    Ic_wrist_3
    H
end

methods
    function obj = CompositeInertia(ip, xm)
    % Arguments:
    %  - thisclass.ctor.inertia» : a structure with the inertia properties
    %  - xm : the container of the coordinate transformation
    %    matrices for spatial motion vectors

        obj.ip = ip;
        obj.xm = xm;
        obj.Ic_shoulder = zeros(6,6);
        obj.Ic_upper_arm = zeros(6,6);
        obj.Ic_forearm = zeros(6,6);
        obj.Ic_wrist_1 = zeros(6,6);
        obj.Ic_wrist_2 = zeros(6,6);
        obj.Ic_wrist_3 = ip.wrist_3.tensor6D;
        obj.H = zeros(6,6);
    end

    function update_composite_inertia(obj)
    % Computes the spatial composite inertia of each link of the robot.
    % This method uses the current robot configuration. To use another one,
    % update first the coordinate transforms used by this instance.
    % The computed inertia are available as public members of this instance.

        % Contribution of wrist_3 on wrist_2
        obj.Ic_wrist_2 = obj.ip.wrist_2.tensor6D + obj.xm.wrist_3_X_wrist_2.mx' * obj.Ic_wrist_3 * obj.xm.wrist_3_X_wrist_2.mx;

        % Contribution of wrist_2 on wrist_1
        obj.Ic_wrist_1 = obj.ip.wrist_1.tensor6D + obj.xm.wrist_2_X_wrist_1.mx' * obj.Ic_wrist_2 * obj.xm.wrist_2_X_wrist_1.mx;

        % Contribution of wrist_1 on forearm
        obj.Ic_forearm = obj.ip.forearm.tensor6D + obj.xm.wrist_1_X_forearm.mx' * obj.Ic_wrist_1 * obj.xm.wrist_1_X_forearm.mx;

        % Contribution of forearm on upper_arm
        obj.Ic_upper_arm = obj.ip.upper_arm.tensor6D + obj.xm.forearm_X_upper_arm.mx' * obj.Ic_forearm * obj.xm.forearm_X_upper_arm.mx;

        % Contribution of upper_arm on shoulder
        obj.Ic_shoulder = obj.ip.shoulder.tensor6D + obj.xm.upper_arm_X_shoulder.mx' * obj.Ic_upper_arm * obj.xm.upper_arm_X_shoulder.mx;


    end

    function update_JSIM(obj)
    % Computes the Joint Space Inertia Matrix of the robot ur5.
    % This method uses the current composite inertia values.
    % See 'update_composite_inertia'.
    % The computed value is available in the public member 'H'
    % of this instance (and in 'F' for floating base models).

        F = obj.Ic_wrist_3(:,3);
        obj.H(6, 6) = F(3);

        F = obj.xm.wrist_3_X_wrist_2.mx' * F;
        obj.H(6, 5) = obj.H(5, 6) = F(3);
        F = obj.xm.wrist_2_X_wrist_1.mx' * F;
        obj.H(6, 4) = obj.H(4, 6) = F(3);
        F = obj.xm.wrist_1_X_forearm.mx' * F;
        obj.H(6, 3) = obj.H(3, 6) = F(3);
        F = obj.xm.forearm_X_upper_arm.mx' * F;
        obj.H(6, 2) = obj.H(2, 6) = F(3);
        F = obj.xm.upper_arm_X_shoulder.mx' * F;
        obj.H(6, 1) = obj.H(1, 6) = F(3);

        F = obj.Ic_wrist_2(:,3);
        obj.H(5, 5) = F(3);

        F = obj.xm.wrist_2_X_wrist_1.mx' * F;
        obj.H(5, 4) = obj.H(4, 5) = F(3);
        F = obj.xm.wrist_1_X_forearm.mx' * F;
        obj.H(5, 3) = obj.H(3, 5) = F(3);
        F = obj.xm.forearm_X_upper_arm.mx' * F;
        obj.H(5, 2) = obj.H(2, 5) = F(3);
        F = obj.xm.upper_arm_X_shoulder.mx' * F;
        obj.H(5, 1) = obj.H(1, 5) = F(3);

        F = obj.Ic_wrist_1(:,3);
        obj.H(4, 4) = F(3);

        F = obj.xm.wrist_1_X_forearm.mx' * F;
        obj.H(4, 3) = obj.H(3, 4) = F(3);
        F = obj.xm.forearm_X_upper_arm.mx' * F;
        obj.H(4, 2) = obj.H(2, 4) = F(3);
        F = obj.xm.upper_arm_X_shoulder.mx' * F;
        obj.H(4, 1) = obj.H(1, 4) = F(3);

        F = obj.Ic_forearm(:,3);
        obj.H(3, 3) = F(3);

        F = obj.xm.forearm_X_upper_arm.mx' * F;
        obj.H(3, 2) = obj.H(2, 3) = F(3);
        F = obj.xm.upper_arm_X_shoulder.mx' * F;
        obj.H(3, 1) = obj.H(1, 3) = F(3);

        F = obj.Ic_upper_arm(:,3);
        obj.H(2, 2) = F(3);

        F = obj.xm.upper_arm_X_shoulder.mx' * F;
        obj.H(2, 1) = obj.H(1, 2) = F(3);

        F = obj.Ic_shoulder(:,3);
        obj.H(1, 1) = F(3);


    end


end % methods
end % class
