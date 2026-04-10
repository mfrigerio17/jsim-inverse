function test_floating_base()

% Get RobCoGen's model and Roy's model (also from RobCoGen-erated code)
robot = rcg2.init();
roy   = rcg2.RoyModel(robot.mgc, robot.mgp, robot.mic, robot.mip);

N = length(roy.jtype) - 6;
q = rand(N,1);

% Compute the floating-base inertia matrix using RobCoGen-erated Octave code

% We do not use Roy's spatial_V2 in this case, because it models floating bases
%  with a fictitious 6DoF joint (instead of spatial vectors for the base), thus
%  some conversions will be needed before making the comparison.

robot.updateK(q);
robot.jsim.update_composite_inertia();
robot.jsim.update_JSIM();

H  = robot.jsim.H;
F  = robot.jsim.F;
Ic = robot.jsim.base_Ic();

% Compute the inverse inertia matrix using the new proposed algorithm for the
% floating base case
[Ii, Fi, Hi] = Hinv_fb(roy, q);

% Assemble the blocks for easier testing
M = [ Ic F; F' H];
Mi= [ Ii Fi; Fi' Hi];

% M*Mi  should be the identity, so the following should be zero
err = sum(sum(abs(M*Mi))) - (N+6);
display("If you see a very small number, the test succeded");
display(err);
