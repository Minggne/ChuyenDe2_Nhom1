%% ======================= FINAL IK BENCHMARK (CUSTOM) =========================
% Compare 2 CUSTOM IK solvers on dataset 36 characters (A–Z, 0–9)
% Solvers:
%   1) Levenberg-Marquardt (Damped Least Squares)
%   2) BFGS-Accelerated Jacobian Transpose
% Metrics:
% mean_RMSE, mean_MaxPoseErr, mean_Manip, mean_Time, SuccessRate

clc; clear; close all; rng default;

%% ========================== Robot (ETS3 4DOF) ============================
a1 = 0.12; a2 = 0.118; a3 = 0.083; a4 = 0.045;
e = ETS3.Rz('q1') * ETS3.Ry('q2') * ETS3.Tz(a1) * ...
    ETS3.Ry('q3') * ETS3.Tz(a2) * ETS3.Ry('q4') * ETS3.Tz(a3) * ETS3.Tx(a4);
robot = ets2rbt(e);
robot.DataFormat = "row";
eeName = robot.BodyNames{end};

%% ======================= Load Hershey dataset ============================
load hershey
chars = ['A':'Z' '0':'9'];
nChars = numel(chars);

%% ======================= Solver setup =============================
solverNames = ["LevenbergMarquardt","BFGSGradientProjection"];
nSolvers = numel(solverNames);

opts.maxIter = 200;
opts.tol     = 1e-3;
opts.lambda  = 1e-3;   % LM damping
opts.alpha   = 0.2;    % step size
opts.dq_max  = 0.25;   % step limit

%% =================== Metrics storage ===================
mean_RMSE = zeros(nSolvers,1);
mean_MaxErr = zeros(nSolvers,1);
mean_Manip = zeros(nSolvers,1);
mean_Time = zeros(nSolvers,1);
successRate = zeros(nSolvers,1);

%% ================= Helper: pose error ============================
function d = poseError(Tc, Td)
    dp = Td(1:3,4) - Tc(1:3,4);
    axang = rotm2axang(Tc(1:3,1:3)'*Td(1:3,1:3));
    dr = axang(4)*axang(1:3)';
    d = [dr; dp];
end

%% ================= Custom IK Solver ===============================
function q = solveIK(robot, eeName, Td, q0, solver, opts)
    q = q0(:)';
    n = numel(q);
    H = eye(n);  % BFGS inverse Hessian

    for k = 1:opts.maxIter
        Tc = getTransform(robot,q,eeName);
        e  = poseError(Tc,Td);

        if norm(e) < opts.tol, return; end

        J = geometricJacobian(robot,q,eeName);
        g = J.'*e;

        switch solver
            case "LevenbergMarquardt"
                dq = (J.'*J + opts.lambda*eye(n)) \ g;

            case "BFGSGradientProjection"
                dq = -opts.alpha * (H*g);
        end

        dq = max(min(dq,opts.dq_max),-opts.dq_max);
        q_new = q + dq';

        % BFGS update
        if solver == "BFGSGradientProjection"
            Tc2 = getTransform(robot,q_new,eeName);
            e2  = poseError(Tc2,Td);
            J2  = geometricJacobian(robot,q_new,eeName);
            g2  = J2.'*e2;

            s = dq(:);
            y = g2 - g;
            if s'*y > 1e-9
                rho = 1/(s'*y);
                H = (eye(n)-rho*s*y')*H*(eye(n)-rho*y*s') + rho*(s*s');
            end
        end
        q = q_new;
    end
end

%% ===================== BENCHMARK ===========================
for s = 1:nSolvers
    solver = solverNames(s);
    fprintf("\n===== Solver: %s =====\n",solver)

    RMSE = zeros(nChars,1);
    MaxE = zeros(nChars,1);
    Manip = zeros(nChars,1);
    Time = zeros(nChars,1);
    Succ = zeros(nChars,1);

    for c = 1:nChars
        H = hershey{chars(c)};
        scale = 0.15;
        p = [scale*H.stroke; zeros(1,size(H.stroke,2))];
        k = isnan(p(1,:));
        p(:,k)=p(:,find(~k,1,'last'));
        p(3,k)=0.03;

        traj = mstraj(p(:,2:end)',[0.05 0.05 0.05],[],p(:,1)',0.02,0.2);
        N = size(traj,1);

        T_offset = trvec2tform([0.15 0 -0.055]);
        T_orient = axang2tform([0 1 0 pi/2]);

        qc = robot.homeConfiguration;
        q0 = [qc.JointPosition];

        XYZ = zeros(N,3);
        err = zeros(N,1);
        manip = zeros(N,1);
        suc = 0;

        tic
        for i = 1:N
            Td = T_offset*trvec2tform(traj(i,:))*T_orient;
            q = solveIK(robot,eeName,Td,q0,solver,opts);
            q0 = q;

            Tc = getTransform(robot,q,eeName);
            XYZ(i,:) = Tc(1:3,4)';
            err(i) = norm(poseError(Tc,Td));

            if err(i) < 0.01, suc=suc+1; end

            J = geometricJacobian(robot,q,eeName);
            M = J(1:3,:)*J(1:3,:)';
            manip(i) = sqrt(max(det(M),0));
        end
        Time(c)=toc;

        RMSE(c)=sqrt(mean(sum((XYZ-traj(:,1:3)).^2,2)));
        MaxE(c)=max(err);
        Manip(c)=mean(manip);
        Succ(c)=suc/N;
    end

    mean_RMSE(s)=mean(RMSE);
    mean_MaxErr(s)=mean(MaxE);
    mean_Manip(s)=mean(Manip);
    mean_Time(s)=mean(Time);
    successRate(s)=mean(Succ);
end

%% ================= RESULTS ==========================
T = table(solverNames',mean_RMSE,mean_MaxErr,mean_Manip,mean_Time,successRate,...
    'VariableNames',{'Solver','Mean_RMSE','Mean_MaxPoseErr','Mean_Manip','Mean_Time_s','SuccessRate'});
disp(T)
