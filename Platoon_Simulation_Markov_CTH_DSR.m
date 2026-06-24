%% Markov-Delay PLF-CTH Platoon Simulation with DSR augmentation
% This script is a CTH/Markov-delay rewrite of the original CSP DSR platoon
% simulator. It keeps the physical interpretation discussed in the manuscript:
%   - PLF communication topology
%   - second-order longitudinal vehicle dynamics: p_dot = v, v_dot = u
%   - CTH spacing policy: e_i = p_{i-1} - p_i - d0 - h*v_i
%   - DSR term based on delayed local CTH error evolution
%   - three-state Markov communication delay with filtered/hysteretic applied mode
%
% Recommended use:
%   1) Run the paper-like fixed-delay case first.
%   2) Then run the Markov-delay robustness case.

clc; clear; close all;

%% ===================== Global parameter setup ==========================
params = defaultParams();

%% Case A: clean paper-like comparison, fixed delay and same headway
caseA = params;
caseA.caseName = 'paper_like_fixed_delay_same_h';
caseA.useMarkovDelay = false;
caseA.tau_c_fixed = 0.70;
caseA.N = 5;
caseA.T_end = 50;
caseA.h_dsr = 0.80;
caseA.h_base = 0.80;
caseA.plotPrefix = 'Fixed delay, same headway';
runComparison(caseA);

%% Case B: Markov-delay robustness comparison, reduced DSR headway
caseB = params;
caseB.caseName = 'markov_delay_reduced_h';
caseB.useMarkovDelay = true;
caseB.N = 5;
caseB.T_end = 50;
caseB.h_dsr = 0.60;
caseB.h_base = 0.80;
caseB.plotPrefix = 'Markov delay, reduced DSR headway';
runComparison(caseB);

%% ======================== Main comparison ==============================
function runComparison(params)
    fprintf('\n===== Running case: %s =====\n', params.caseName);

    scenario = generateScenario(params);

    resDSR  = simulatePLFCTH(params, scenario, true,  params.h_dsr);
    resBase = simulatePLFCTH(params, scenario, false, params.h_base);

    printMetrics('DSR PLF-CTH',  resDSR);
    printMetrics('Base PLF-CTH', resBase);

    plotComparison(params, scenario, resDSR, resBase);

    if params.useMarkovDelay
        plotDelayScenario(params, scenario);
    end
end

%% ======================== Default parameters ===========================
function params = defaultParams()
    params.rngSeed = 7;

    % Simulation
    params.N = 5;                  % number of following vehicles
    params.T_end = 50;             % simulation time [s]
    params.dt = 0.01;              % integration step [s]
    params.T_ctrl = 0.10;          % Markov chain update period [s]

    % Vehicle and CTH parameters
    params.v0_init = 20.0;         % initial speed [m/s]
    params.d0 = 5.0;               % standstill spacing [m]
    params.h_dsr = 0.80;           % DSR headway [s]
    params.h_base = 0.80;          % baseline headway [s]

    % Delays
    params.tau_l = 0.10;           % local sensing delay [s]
    params.tau_d = 0.10;           % DSR delay [s]
    params.tau_c_fixed = 0.70;     % fixed communication delay [s]

    % PLF-CTH gains
    params.kp  = 0.18;             % local spacing-error gain
    params.kv  = 0.85;             % local velocity-error gain
    params.kpL = 0.08;             % leader-referenced spacing-error gain
    params.kvL = 0.25;             % leader-referenced velocity-error gain
    params.ka  = 0.45;             % leader acceleration feedforward gain

    % DSR gains and blending coefficient
    params.gamma  = 0.60;          % local/leader blending coefficient
    params.beta_p = 0.04;          % DSR gain for spacing-error evolution
    params.beta_v = 0.12;          % DSR gain for velocity-error evolution

    % Actuator limits
    params.u_max = 2.0;            % max acceleration [m/s^2]
    params.u_min = -4.0;           % max deceleration [m/s^2]
    params.useJerkLimit = false;
    params.j_max = 2.0;            % optional jerk bound [m/s^3]

    % Measurement noise. Keep false in the first clean runs.
    params.useNoise = false;
    params.sigma_p = 0.05;
    params.sigma_v = 0.02;

    % Three-state Markov delay model
    params.useMarkovDelay = false;
    params.Markov.states = [1 2 3];
    params.Markov.tau_nominal = [0.05 0.25 0.70];
    params.Markov.delay_bounds = [
        0.02 0.10;
        0.10 0.40;
        0.40 1.00];
    params.Markov.P = [
        0.970 0.028 0.002;
        0.020 0.960 0.020;
        0.002 0.048 0.950];
    params.Markov.Tw = 1.0;
    params.Markov.tau12_up   = 0.12;
    params.Markov.tau21_down = 0.08;
    params.Markov.tau23_up   = 0.45;
    params.Markov.tau32_down = 0.35;
    params.Markov.tau_smooth = 0.50;

    % Smooth leader acceleration profile
    params.leader.a_acc = 0.60;
    params.leader.t_acc_start = 10;
    params.leader.t_acc_end   = 16;
    params.leader.a_dec = -0.60;
    params.leader.t_dec_start = 30;
    params.leader.t_dec_end   = 36;
end

%% ======================== Scenario generation ==========================
function scenario = generateScenario(params)
    rng(params.rngSeed);

    dt = params.dt;
    t = (0:dt:params.T_end)';
    L = length(t);

    % Leader trajectory
    a0 = zeros(L,1);
    v0 = zeros(L,1);
    p0 = zeros(L,1);
    v0(1) = params.v0_init;
    p0(1) = 0;

    for k = 1:L
        a0(k) = leaderAccelSmooth(t(k), params);
    end

    for k = 1:L-1
        v0(k+1) = v0(k) + a0(k)*dt;
        p0(k+1) = p0(k) + v0(k)*dt + 0.5*a0(k)*dt^2;
    end

    % Communication delay sequence
    rawMode = ones(L,1);
    ctrlMode = ones(L,1);
    rawTau = zeros(L,1);
    avgTau = zeros(L,1);
    modeTau = zeros(L,1);
    tauApplied = zeros(L,1);

    if ~params.useMarkovDelay
        rawMode(:) = 1;
        ctrlMode(:) = 1;
        rawTau(:) = params.tau_c_fixed;
        avgTau(:) = params.tau_c_fixed;
        modeTau(:) = params.tau_c_fixed;
        tauApplied(:) = params.tau_c_fixed;
    else
        P = params.Markov.P;
        tauNom = params.Markov.tau_nominal;
        ctrlStep = max(1, round(params.T_ctrl/dt));
        win = max(1, round(params.Markov.Tw/dt));

        rawMode(1) = 1;
        ctrlMode(1) = 1;
        rawTau(1) = tauNom(rawMode(1));
        avgTau(1) = rawTau(1);
        modeTau(1) = tauNom(ctrlMode(1));
        tauApplied(1) = modeTau(1);

        for k = 2:L
            % Update raw Markov state every control period, otherwise hold it.
            rawMode(k) = rawMode(k-1);
            if mod(k-1, ctrlStep) == 0
                rawMode(k) = sampleNextState(rawMode(k-1), P);
            end
            rawTau(k) = tauNom(rawMode(k));

            idx0 = max(1, k-win+1);
            avgTau(k) = mean(rawTau(idx0:k));

            % Hysteretic controller mode, based on filtered delay.
            ctrlMode(k) = ctrlMode(k-1);
            if ctrlMode(k-1) == 1
                if avgTau(k) >= params.Markov.tau12_up
                    ctrlMode(k) = 2;
                end
            elseif ctrlMode(k-1) == 2
                if avgTau(k) >= params.Markov.tau23_up
                    ctrlMode(k) = 3;
                elseif avgTau(k) <= params.Markov.tau21_down
                    ctrlMode(k) = 1;
                end
            else
                if avgTau(k) <= params.Markov.tau32_down
                    ctrlMode(k) = 2;
                end
            end

            modeTau(k) = tauNom(ctrlMode(k));

            % Smooth the actually applied delay to avoid delayed-index jumps.
            alphaSmooth = min(1, dt/params.Markov.tau_smooth);
            tauApplied(k) = tauApplied(k-1) + alphaSmooth*(modeTau(k)-tauApplied(k-1));
        end
    end

    scenario.t = t;
    scenario.p0 = p0;
    scenario.v0 = v0;
    scenario.a0 = a0;
    scenario.rawMode = rawMode;
    scenario.ctrlMode = ctrlMode;
    scenario.rawTau = rawTau;
    scenario.avgTau = avgTau;
    scenario.modeTau = modeTau;
    scenario.tauApplied = tauApplied;
end

function a = leaderAccelSmooth(t, params)
    a = 0;
    t1 = params.leader.t_acc_start;
    t2 = params.leader.t_acc_end;
    if t >= t1 && t < t2
        T = t2 - t1;
        tau = t - t1;
        a = params.leader.a_acc * sin(pi*tau/T);
    end

    t3 = params.leader.t_dec_start;
    t4 = params.leader.t_dec_end;
    if t >= t3 && t < t4
        T = t4 - t3;
        tau = t - t3;
        a = params.leader.a_dec * sin(pi*tau/T);
    end
end

function nextState = sampleNextState(currentState, P)
    cdf = cumsum(P(currentState,:));
    r = rand();
    nextState = find(r <= cdf, 1, 'first');
    if isempty(nextState)
        nextState = currentState;
    end
end

%% ======================= PLF-CTH simulation ============================
function res = simulatePLFCTH(params, scenario, useDSR, h)
    dt = params.dt;
    t = scenario.t;
    L = length(t);
    N = params.N;

    Pveh = zeros(L,N);
    Vveh = zeros(L,N);
    U = zeros(L,N);

    % Initial conditions at CTH equilibrium for the selected h.
    for i = 1:N
        Pveh(1,i) = scenario.p0(1) - i*(params.d0 + h*params.v0_init);
        Vveh(1,i) = params.v0_init;
    end

    for k = 1:L-1
        tau_c = scenario.tauApplied(k);

        for i = 1:N
            % ---------- Local predecessor-following CTH errors ----------
            [predP_l, predV_l] = getPredecessorDelayed(i, k, params.tau_l, Pveh, Vveh, scenario, params);
            ownP_l = delayedValue(Pveh(:,i), k, params.tau_l, Pveh(1,i), dt);
            ownV_l = delayedValue(Vveh(:,i), k, params.tau_l, Vveh(1,i), dt);

            if params.useNoise
                predP_l = predP_l + params.sigma_p*randn();
                predV_l = predV_l + params.sigma_v*randn();
            end

            ep_l = predP_l - ownP_l - params.d0 - h*ownV_l;
            ev_l = predV_l - ownV_l;
            u_p = params.kp*ep_l + params.kv*ev_l;

            % ---------- Delayed local error evolution for DSR ----------
            tau_ld = params.tau_l + params.tau_d;
            [predP_d, predV_d] = getPredecessorDelayed(i, k, tau_ld, Pveh, Vveh, scenario, params);
            ownP_d = delayedValue(Pveh(:,i), k, tau_ld, Pveh(1,i), dt);
            ownV_d = delayedValue(Vveh(:,i), k, tau_ld, Vveh(1,i), dt);

            ep_d = predP_d - ownP_d - params.d0 - h*ownV_d;
            ev_d = predV_d - ownV_d;

            if useDSR
                u_dsr = u_p + params.beta_p*(ep_l - ep_d)/params.tau_d ...
                            + params.beta_v*(ev_l - ev_d)/params.tau_d;
            else
                % Baseline PLF-CTH is equivalent to K_D = 0 under the same gamma.
                u_dsr = u_p;
            end

            % ---------- Centralized leader-referenced CTH term ----------
            p0_c = delayedValue(scenario.p0, k, tau_c, scenario.p0(1), dt);
            v0_c = delayedValue(scenario.v0, k, tau_c, scenario.v0(1), dt);
            a0_c = delayedValue(scenario.a0, k, tau_c, scenario.a0(1), dt);

            ep_L = p0_c - Pveh(k,i) - i*params.d0 - i*h*Vveh(k,i);
            ev_L = v0_c - Vveh(k,i);
            u_L = params.kpL*ep_L + params.kvL*ev_L + params.ka*a0_c;

            % ---------- Blended PLF-CTH control ----------
            u = params.gamma*u_dsr + (1-params.gamma)*u_L;
            u = min(max(u, params.u_min), params.u_max);

            if params.useJerkLimit && k > 1
                duMax = params.j_max*dt;
                u = U(k-1,i) + min(max(u - U(k-1,i), -duMax), duMax);
            end

            U(k,i) = u;
        end

        % Vehicle dynamics: second-order longitudinal model.
        Vveh(k+1,:) = Vveh(k,:) + U(k,:)*dt;
        Pveh(k+1,:) = Pveh(k,:) + Vveh(k,:)*dt + 0.5*U(k,:)*dt^2;
    end
    U(L,:) = U(L-1,:);

    [Ep, EvLocal, EvLeader] = computeErrors(params, scenario, Pveh, Vveh, h);

    res.t = t;
    res.P = Pveh;
    res.V = Vveh;
    res.U = U;
    res.Ep = Ep;
    res.EvLocal = EvLocal;
    res.EvLeader = EvLeader;
    res.h = h;
    res.useDSR = useDSR;
    res.metrics = computeMetrics(res);
end

function [predP, predV] = getPredecessorDelayed(i, k, delay, Pveh, Vveh, scenario, params)
    dt = params.dt;
    if i == 1
        predP = delayedValue(scenario.p0, k, delay, scenario.p0(1), dt);
        predV = delayedValue(scenario.v0, k, delay, scenario.v0(1), dt);
    else
        predP = delayedValue(Pveh(:,i-1), k, delay, Pveh(1,i-1), dt);
        predV = delayedValue(Vveh(:,i-1), k, delay, Vveh(1,i-1), dt);
    end
end

function val = delayedValue(sig, k, delayTime, initVal, dt)
    % Returns sig(t_k - delayTime) using linear interpolation.
    % k is the current known index. For follower signals this prevents using future data.
    tq = (k-1)*dt - delayTime;
    if tq <= 0
        val = initVal;
        return;
    end

    idxFloat = tq/dt + 1;
    idx0 = floor(idxFloat);
    frac = idxFloat - idx0;

    if idx0 < 1
        val = initVal;
    elseif idx0 >= k
        val = sig(k);
    else
        val = (1-frac)*sig(idx0) + frac*sig(idx0+1);
    end
end

function [Ep, EvLocal, EvLeader] = computeErrors(params, scenario, Pveh, Vveh, h)
    L = length(scenario.t);
    N = params.N;
    Ep = zeros(L,N);
    EvLocal = zeros(L,N);
    EvLeader = zeros(L,N);

    for k = 1:L
        for i = 1:N
            if i == 1
                predP = scenario.p0(k);
                predV = scenario.v0(k);
            else
                predP = Pveh(k,i-1);
                predV = Vveh(k,i-1);
            end
            Ep(k,i) = predP - Pveh(k,i) - params.d0 - h*Vveh(k,i);
            EvLocal(k,i) = predV - Vveh(k,i);
            EvLeader(k,i) = scenario.v0(k) - Vveh(k,i);
        end
    end
end

function metrics = computeMetrics(res)
    metrics.maxAbsSpacingError = max(abs(res.Ep),[],'all');
    metrics.maxAbsLeaderVelocityError = max(abs(res.EvLeader),[],'all');
    metrics.maxAbsAccel = max(abs(res.U),[],'all');

    N = size(res.Ep,2);
    rho = 0;
    for i = 1:N-1
        den = norm(res.Ep(:,i),2);
        if den > 1e-8
            rho = max(rho, norm(res.Ep(:,i+1),2)/den);
        end
    end
    metrics.rhoEmpirical = rho;
end

function printMetrics(name, res)
    m = res.metrics;
    fprintf('%s, h = %.2f s:\n', name, res.h);
    fprintf('  max |e_p|      = %.4f m\n', m.maxAbsSpacingError);
    fprintf('  max |e_v0|     = %.4f m/s\n', m.maxAbsLeaderVelocityError);
    fprintf('  max |u|        = %.4f m/s^2\n', m.maxAbsAccel);
    fprintf('  rho_empirical  = %.4f\n', m.rhoEmpirical);
end

%% ============================= Plotting ================================
function plotComparison(params, scenario, resDSR, resBase)
    t = scenario.t;
    caseName = params.plotPrefix;

    figure('Name',[caseName ' - spacing error']);
    subplot(2,1,1);
    plotVehicleSet(t, resDSR.Ep, 2);
    title(sprintf('DSR PLF-CTH spacing error, h = %.2f s', resDSR.h));
    ylabel('e_p (m)'); grid on;
    subplot(2,1,2);
    plotVehicleSet(t, resBase.Ep, 2);
    title(sprintf('Base PLF-CTH spacing error, h = %.2f s', resBase.h));
    ylabel('e_p (m)'); xlabel('time (s)'); grid on;
    sameYLim(gcf);

    figure('Name',[caseName ' - velocity error']);
    subplot(2,1,1);
    plotVehicleSet(t, resDSR.EvLeader, 2);
    title(sprintf('DSR PLF-CTH velocity error to leader, h = %.2f s', resDSR.h));
    ylabel('e_v (m/s)'); grid on;
    subplot(2,1,2);
    plotVehicleSet(t, resBase.EvLeader, 2);
    title(sprintf('Base PLF-CTH velocity error to leader, h = %.2f s', resBase.h));
    ylabel('e_v (m/s)'); xlabel('time (s)'); grid on;
    sameYLim(gcf);

    figure('Name',[caseName ' - acceleration command']);
    subplot(2,1,1);
    plotVehicleSet(t, resDSR.U, 2);
    title('DSR PLF-CTH acceleration command');
    ylabel('u_i (m/s^2)'); grid on;
    subplot(2,1,2);
    plotVehicleSet(t, resBase.U, 2);
    title('Base PLF-CTH acceleration command');
    ylabel('u_i (m/s^2)'); xlabel('time (s)'); grid on;
    sameYLim(gcf);
end

function plotVehicleSet(t, Y, lineWidth)
    N = size(Y,2);
    hold on;
    for i = 1:N
        plot(t, Y(:,i), 'LineWidth', lineWidth, 'DisplayName', ['veh ' num2str(i)]);
    end
    xlim([t(1) t(end)]);
    legend('Location','eastoutside');
end

function sameYLim(figHandle)
    figure(figHandle);
    ax = findall(figHandle, 'Type', 'axes');
    yl = [inf -inf];
    for k = 1:length(ax)
        yk = ylim(ax(k));
        yl(1) = min(yl(1), yk(1));
        yl(2) = max(yl(2), yk(2));
    end
    if isfinite(yl(1)) && isfinite(yl(2)) && yl(1) < yl(2)
        for k = 1:length(ax)
            ylim(ax(k), yl);
        end
    end
end

function plotDelayScenario(params, scenario)
    figure('Name',[params.plotPrefix ' - Markov delay']);
    subplot(2,1,1);
    plot(scenario.t, scenario.rawMode, '-', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2, 'DisplayName','raw Markov state');
    hold on;
    plot(scenario.t, scenario.ctrlMode, 'k-', 'LineWidth', 2.0, 'DisplayName','filtered controller mode');
    ylabel('delay mode'); grid on; xlim([scenario.t(1) scenario.t(end)]);
    legend('Location','best');

    subplot(2,1,2);
    plot(scenario.t, scenario.rawTau, '-', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2, 'DisplayName','raw delay');
    hold on;
    plot(scenario.t, scenario.avgTau, 'b-', 'LineWidth', 1.5, 'DisplayName','moving average');
    plot(scenario.t, scenario.tauApplied, 'k-', 'LineWidth', 2.0, 'DisplayName','applied delay');
    ylabel('\tau_c(t) (s)'); xlabel('time (s)'); grid on; xlim([scenario.t(1) scenario.t(end)]);
    legend('Location','best');
end
