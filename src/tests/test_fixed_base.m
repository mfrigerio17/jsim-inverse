function test_fixed_base()

% Get Roy's model, from RobCoGen-erated code
robot = rcg2.init();
roy   = rcg2.RoyModel(robot.mgc, robot.mgp, robot.mic, robot.mip);

N = length(roy.jtype);
q = rand(N,1);


% Compute the inertia matrix using Roy's spatial_V2
[H,_] = HandC(roy, q, zeros(N,1));

% Compute the inverse inertia matrix using the new proposed algorithm
Hi = Hinv(roy, q);

% M*Mi  should be the identity, so the following should be zero
err = sum(sum(abs(H*Hi))) - N;
display("If you see a very small number, the test succeded");
display(err);
