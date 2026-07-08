%% Markov-delay PLF-CTH platoon with DSR enhancement
% Reportable experiment script for the Markov-CTH-DSR framework.
%
% Core modeling choices:
%   1) Follower dynamics:      p_dot = v, v_dot = u.
%   2) CTH local error:        e_p = p_{i-1} - p_i - d0 - h*v_i.
%   3) CTH local velocity err: e_v = v_{i-1} - v_i.
%   4) PLF topology: local predecessor information plus delayed leader data.
%   5) DSR term: local delayed CTH error evolution only.
%   6) Markov delay: raw CTMC state + moving-average hysteresis + smoothed
%      applied communication delay.

clc; clear; close all;

cfg = defaultConfig();
runReportableExperiments(cfg);

%% ========================= Configuration ==============================

function cfg = defaultConfig()
    cfg.dt = 0.01;
    cfg.T = 100;
    cfg.t = (0:cfg.dt :cfg.T).';

    cfg.N = 8;
    cfg.plotVehicles = [1 2 3 4 5 6 7 8];

    % Vehicle and CTH parameters.
    cfg.v0Initial = 20.0;    % m/s
    cfg.d0 = 5.0;            % m
    cfg.hDSR = 0.80;
    cfg.hBase = 0.80;

    % Delay parameters.
    cfg.tauL = 0.10;
    cfg.tauD = 0.10;
    cfg.baseTauSigma = [0.05, 0.25, 0.70];
    cfg.tauSigma = cfg.baseTauSigma;

    % Controller gains.
    cfg.Kp = [0.20, 0.70];
    cfg.KL = [0.12, 0.45];
    cfg.ka = 0.60;
    cfg.gamma = 0.93;
    cfg.KD = [0.08, 0.20];
    cfg.lambda = 1.00;
    cfg.baselineMode = 'conventional';

    % Actuator bounds.
    cfg.accelMin = -4.0;
    cfg.accelMax =  2.0;

    % Random seed shared by all controllers inside each experiment.
    cfg.rngSeed = 2026;

    % CTMC transition-rate base matrix.
    cfg.piBase = [
        0.00, 0.22, 0.005;
        0.22, 0.00, 0.055;
        0.05, 0.55, 0.00
    ];
    cfg.piModulation = 0.20;
    cfg.piPeriod = 25;

    % Moving-average and hysteresis mode classification.
    cfg.Tw = 0.80;
    cfg.hysteresisUp = [0.15, 0.50];
    cfg.hysteresisDown = [0.11, 0.45];
    cfg.tauSmooth = 0.35;

    % Leader acceleration profile: smooth half-sine pulses.
    cfg.leaderAccel =  0.60;
    cfg.leaderDecel = -0.60;
    cfg.accelStart = 26;
    cfg.accelEnd = 32;
    cfg.decelStart = 56;
    cfg.decelEnd = 62;

    % Experiment switches.
    cfg.runCaseA = true;
    cfg.runCaseB = true;
    cfg.runCaseC = true;
    cfg.runDelayScan = true;
    cfg.runHeadwayScan = true;

    % Plot and export switches.
    cfg.saveFigures = true;
    cfg.saveDiagnostics = true;
    cfg.plotAccelerationError = false;
    cfg.plotDebugDelay = true;
    cfg.closeFiguresAfterSave = true;
    cfg.rootOutputFolder = ['results_markov_cth_dsr_reportable_' datestr(now, 'yyyymmdd_HHMMSS')];

    % Scan ranges.
    cfg.delayScaleValues = 0.5:0.1:2.0;
    cfg.delayScanHeadway = 0.60;
    cfg.headwayValues = 0.30:0.05:1.20;
    cfg.feasibleRhoMax = 1.00;
    cfg.feasibleEpMax = 2.00;
    cfg.feasibleJerkMax = 2.00;

    % Diagnostic thresholds only; they do not enter the controller.
    cfg.goodEpPeak = 3.0;
    cfg.goodEvPeak = 1.5;
    cfg.goodEaPeak = 2.5;
    cfg.goodSatRatio = 0.01;
    cfg.goodRho = 1.00;
    cfg.warnRho = 1.10;
    cfg.tailWindow = 8.0;
    cfg.settleEpTol = 0.25;
    cfg.settleEvTol = 0.10;
end

%% ========================= Top-level runner ===========================

function runReportableExperiments(cfg)
    ensureFolder(cfg.rootOutputFolder);
    fprintf('\nReportable output root:\n  %s\n', cfg.rootOutputFolder);

    caseSpecs = makeExperimentCases(cfg);
    for k = 1:numel(caseSpecs)
        runSimulationCase(cfg, caseSpecs{k});
    end

    if cfg.runDelayScan
        runDelayScaleScan(cfg);
    end

    if cfg.runHeadwayScan
        runHeadwayFeasibilityScan(cfg);
    end

    fprintf('\nAll requested Markov-CTH-DSR reportable experiments finished.\n');
end

function caseSpecs = makeExperimentCases(cfg)
    caseSpecs = {};

    if cfg.runCaseA
        spec = baseCaseSpec();
        spec.folderName = 'case_A_strict_ablation';
        spec.displayName = 'Case A: strict ablation';
        spec.comparisonType = 'strict ablation';
        spec.baselineMode = 'strict';
        spec.hDSR = 0.80;
        spec.hBase = 0.80;
        spec.tauSigma = cfg.baseTauSigma;
        spec.tauSmooth = 0.35;
        spec.Tw = 0.80;
        caseSpecs{end + 1} = spec;
    end

    if cfg.runCaseB
        spec = baseCaseSpec();
        spec.folderName = 'case_B_conventional_comparison';
        spec.displayName = 'Case B: conventional performance comparison';
        spec.comparisonType = 'conventional comparison';
        spec.baselineMode = 'conventional';
        spec.hDSR = 0.80;
        spec.hBase = 0.80;
        spec.tauSigma = cfg.baseTauSigma;
        spec.tauSmooth = 0.35;
        spec.Tw = 0.80;
        caseSpecs{end + 1} = spec;
    end

    if cfg.runCaseC
        spec = baseCaseSpec();
        spec.folderName = 'case_C_large_delay_robustness';
        spec.displayName = 'Case C: large-delay robustness comparison';
        spec.comparisonType = 'conventional comparison';
        spec.baselineMode = 'conventional';
        spec.hDSR = 0.80;
        spec.hBase = 0.80;
        spec.tauSigma = [0.10, 0.50, 1.20];
        spec.tauSmooth = 0.50;
        spec.Tw = 1.00;
        caseSpecs{end + 1} = spec;
    end
end

function spec = baseCaseSpec()
    spec.folderName = '';
    spec.displayName = '';
    spec.comparisonType = '';
    spec.baselineMode = 'conventional';
    spec.hDSR = NaN;
    spec.hBase = NaN;
    spec.tauSigma = NaN(1, 3);
    spec.tauSmooth = NaN;
    spec.Tw = NaN;
    spec.useMarkov = true;
    spec.fixedTau = NaN;
end

function cfgCase = applyCaseSpec(cfg, spec)
    cfgCase = cfg;
    cfgCase.baselineMode = spec.baselineMode;
    cfgCase.hDSR = spec.hDSR;
    cfgCase.hBase = spec.hBase;
    cfgCase.tauSigma = spec.tauSigma;
    cfgCase.tauSmooth = spec.tauSmooth;
    cfgCase.Tw = spec.Tw;
    cfgCase.outputFolder = fullfile(cfg.rootOutputFolder, spec.folderName);

    % Shared physical initial condition for the two-controller case plots.
    commonInitialHeadway = mean([cfgCase.hDSR, cfgCase.hBase]);
    cfgCase.initialSpacing = cfgCase.d0 + commonInitialHeadway * cfgCase.v0Initial;
    cfgCase.initialConditionNote = sprintf( ...
        'Shared physical initial spacing uses h_init=%.2f s.', commonInitialHeadway);
end

function runSimulationCase(cfg, spec)
    cfgCase = applyCaseSpec(cfg, spec);
    scenarioCase = makeCase(spec.folderName, spec.useMarkov, spec.fixedTau, ...
        spec.displayName, spec.comparisonType, spec.baselineMode);

    fprintf('\n===== %s =====\n', scenarioCase.plotName);
    fprintf('Comparison type: %s | baselineMode=%s\n', ...
        scenarioCase.comparisonType, cfgCase.baselineMode);

    leader = makeLeaderTrajectory(cfgCase);
    delay = makeCommunicationDelay(cfgCase, scenarioCase);

    dsr = simulatePLFCTH(cfgCase, leader, delay, true, cfgCase.hDSR);
    base = simulatePLFCTH(cfgCase, leader, delay, false, cfgCase.hBase);

    printResult(dsr);
    printResult(base);

    [figHandles, figNames] = makeCaseFigures(cfgCase, scenarioCase, leader, delay, dsr, base);

    if cfgCase.saveFigures
        saveAllFigures(cfgCase, figHandles, figNames);
    end

    if cfgCase.saveDiagnostics
        writeDiagnosticsReport(cfgCase, scenarioCase, leader, delay, dsr, base);
    end

    if cfgCase.closeFiguresAfterSave
        closeValidFigures(figHandles);
    end
end

function scenarioCase = makeCase(name, useMarkov, fixedTau, plotName, comparisonType, baselineMode)
    scenarioCase.name = name;
    scenarioCase.useMarkov = useMarkov;
    scenarioCase.fixedTau = fixedTau;
    scenarioCase.plotName = plotName;
    scenarioCase.comparisonType = comparisonType;
    scenarioCase.baselineMode = baselineMode;
end

%% ========================= Leader and delay ===========================

function leader = makeLeaderTrajectory(cfg)
    t = cfg.t;
    L = numel(t);
    p0 = zeros(L, 1);
    v0 = zeros(L, 1);
    a0 = zeros(L, 1);

    v0(1) = cfg.v0Initial;
    for k = 1:L
        a0(k) = smoothPulse(t(k), cfg.accelStart, cfg.accelEnd, cfg.leaderAccel) ...
              + smoothPulse(t(k), cfg.decelStart, cfg.decelEnd, cfg.leaderDecel);
    end

    for k = 1:L - 1
        v0(k + 1) = max(0, v0(k) + a0(k) * cfg.dt);
        p0(k + 1) = p0(k) + v0(k) * cfg.dt + 0.5 * a0(k) * cfg.dt^2;
    end

    leader.p = p0;
    leader.v = v0;
    leader.a = a0;
end

function a = smoothPulse(t, tStart, tEnd, amplitude)
    if t >= tStart && t < tEnd
        phase = (t - tStart) / (tEnd - tStart);
        a = amplitude * sin(pi * phase);
    else
        a = 0;
    end
end

function delay = makeCommunicationDelay(cfg, scenarioCase)
    rng(cfg.rngSeed);

    t = cfg.t;
    L = numel(t);
    rawMode = ones(L, 1);
    appliedMode = ones(L, 1);
    rawTau = zeros(L, 1);
    avgTau = zeros(L, 1);
    targetTau = zeros(L, 1);
    tauApplied = zeros(L, 1);

    if ~scenarioCase.useMarkov
        rawTau(:) = scenarioCase.fixedTau;
        avgTau(:) = scenarioCase.fixedTau;
        targetTau(:) = scenarioCase.fixedTau;
        tauApplied(:) = scenarioCase.fixedTau;
        [~, closestMode] = min(abs(cfg.tauSigma - scenarioCase.fixedTau));
        rawMode(:) = closestMode;
        appliedMode(:) = closestMode;
    else
        rawMode(1) = 1;
        rawTau(1) = cfg.tauSigma(rawMode(1));
        avgTau(1) = rawTau(1);
        appliedMode(1) = 1;
        targetTau(1) = cfg.tauSigma(appliedMode(1));
        tauApplied(1) = targetTau(1);

        win = max(1, round(cfg.Tw / cfg.dt));
        for k = 2:L
            rawMode(k) = sampleCTMC(rawMode(k - 1), cfg, t(k - 1));
            rawTau(k) = cfg.tauSigma(rawMode(k));

            firstIndex = max(1, k - win + 1);
            avgTau(k) = mean(rawTau(firstIndex:k));

            appliedMode(k) = hysteresisMode(appliedMode(k - 1), avgTau(k), cfg);
            targetTau(k) = cfg.tauSigma(appliedMode(k));

            if cfg.tauSmooth > 0
                smoothGain = min(1, cfg.dt / cfg.tauSmooth);
                tauApplied(k) = tauApplied(k - 1) + smoothGain * (targetTau(k) - tauApplied(k - 1));
            else
                tauApplied(k) = targetTau(k);
            end
        end
    end

    delay.rawMode = rawMode;
    delay.appliedMode = appliedMode;
    delay.rawTau = rawTau;
    delay.avgTau = avgTau;
    delay.targetTau = targetTau;
    delay.tau = tauApplied;
end

function nextMode = sampleCTMC(currentMode, cfg, time)
    rates = markovRates(cfg, time);
    jumpProb = max(rates(currentMode, :), 0) * cfg.dt;
    jumpProb(currentMode) = 0;
    totalJump = sum(jumpProb);

    if totalJump > 1
        jumpProb = jumpProb / totalJump;
        stayProb = 0;
    else
        stayProb = 1 - totalJump;
    end

    probabilities = jumpProb;
    probabilities(currentMode) = stayProb;
    cdf = cumsum(probabilities);
    draw = rand();
    nextMode = find(draw <= cdf, 1, 'first');
    if isempty(nextMode)
        nextMode = currentMode;
    end
end

function rates = markovRates(cfg, time)
    scale = 1 + cfg.piModulation * sin(2 * pi * time / cfg.piPeriod);
    rates = cfg.piBase * scale;
    for row = 1:size(rates, 1)
        rates(row, row) = -sum(rates(row, :));
    end
end

function mode = hysteresisMode(previousMode, avgTau, cfg)
    mode = previousMode;
    if previousMode == 1
        if avgTau >= cfg.hysteresisUp(1)
            mode = 2;
        end
    elseif previousMode == 2
        if avgTau >= cfg.hysteresisUp(2)
            mode = 3;
        elseif avgTau <= cfg.hysteresisDown(1)
            mode = 1;
        end
    else
        if avgTau <= cfg.hysteresisDown(2)
            mode = 2;
        end
    end
end

%% ========================= PLF-CTH simulation =========================

function result = simulatePLFCTH(cfg, leader, delay, useDSR, h)
    L = numel(cfg.t);
    N = cfg.N;

    P = zeros(L, N);
    V = zeros(L, N);
    U = zeros(L, N);

    if isfield(cfg, 'initialSpacing') && isfinite(cfg.initialSpacing)
        initialSpacing = cfg.initialSpacing;
    else
        initialSpacing = cfg.d0 + h * cfg.v0Initial;
    end

    for veh = 1:N
        P(1, veh) = leader.p(1) - veh * initialSpacing;
        V(1, veh) = cfg.v0Initial;
    end

    for k = 1:L - 1
        tauM = delay.tau(k);

        for veh = 1:N
            xiLocal = localCTHError(cfg, leader, P, V, k, veh, h, cfg.tauL);
            xiLocalDSR = localCTHError(cfg, leader, P, V, k, veh, h, cfg.tauL + cfg.tauD);
            xiLeader = leaderCTHError(cfg, leader, P, V, k, veh, h, tauM);
            a0Delay = delayedSignal(leader.a, k, tauM, leader.a(1), cfg.dt);

            uP = cfg.Kp * xiLocal(:);
            uL = cfg.KL * xiLeader(:) + cfg.ka * a0Delay;

            if useDSR
                dXi = (xiLocal - xiLocalDSR) / cfg.tauD;
                u = cfg.gamma * (uP + cfg.KD * dXi(:)) + (1 - cfg.gamma) * uL;
            else
                switch lower(cfg.baselineMode)
                    case 'strict'
                        u = cfg.gamma * uP + (1 - cfg.gamma) * uL;
                    case 'conventional'
                        u = uP + cfg.lambda * uL;
                    otherwise
                        error('Unknown baselineMode: %s', cfg.baselineMode);
                end
            end

            U(k, veh) = min(max(u, cfg.accelMin), cfg.accelMax);
        end

        V(k + 1, :) = V(k, :) + U(k, :) * cfg.dt;
        P(k + 1, :) = P(k, :) + V(k, :) * cfg.dt + 0.5 * U(k, :) * cfg.dt^2;
    end
    U(L, :) = U(L - 1, :);

    [Ep, EvLocal, EvLeader, EaLocal] = currentErrors(cfg, leader, P, V, U, h);
    result.P = P;
    result.V = V;
    result.U = U;
    result.Ep = Ep;
    result.EvLocal = EvLocal;
    result.EvLeader = EvLeader;
    result.EaLocal = EaLocal;
    result.h = h;
    result.useDSR = useDSR;
    result.metrics = computeMetrics(cfg, result);

    if useDSR
        result.controllerName = 'Proposed DSR-PLF-CTH';
        result.controllerShortName = 'DSR';
        result.baselineMode = 'proposed';
    else
        result.controllerName = baselineDisplayName(cfg.baselineMode);
        result.controllerShortName = baselineShortName(cfg.baselineMode);
        result.baselineMode = cfg.baselineMode;
    end
end

function xi = localCTHError(cfg, leader, P, V, k, veh, h, delayTime)
    if veh == 1
        predP = delayedSignal(leader.p, k, delayTime, leader.p(1), cfg.dt);
        predV = delayedSignal(leader.v, k, delayTime, leader.v(1), cfg.dt);
    else
        predP = delayedSignal(P(:, veh - 1), k, delayTime, P(1, veh - 1), cfg.dt);
        predV = delayedSignal(V(:, veh - 1), k, delayTime, V(1, veh - 1), cfg.dt);
    end

    selfP = delayedSignal(P(:, veh), k, delayTime, P(1, veh), cfg.dt);
    selfV = delayedSignal(V(:, veh), k, delayTime, V(1, veh), cfg.dt);

    ep = predP - selfP - cfg.d0 - h * selfV;
    ev = predV - selfV;
    xi = [ep, ev];
end

function xi = leaderCTHError(cfg, leader, P, V, k, veh, h, delayTime)
    p0Delay = delayedSignal(leader.p, k, delayTime, leader.p(1), cfg.dt);
    v0Delay = delayedSignal(leader.v, k, delayTime, leader.v(1), cfg.dt);

    epLeader = p0Delay - P(k, veh) - veh * cfg.d0 - veh * h * V(k, veh);
    evLeader = v0Delay - V(k, veh);
    xi = [epLeader, evLeader];
end

function value = delayedSignal(signal, k, delayTime, initialValue, dt)
    queryTime = (k - 1) * dt - delayTime;
    if queryTime <= 0
        value = initialValue;
        return;
    end

    indexFloat = queryTime / dt + 1;
    index0 = floor(indexFloat);
    fraction = indexFloat - index0;

    if index0 < 1
        value = initialValue;
    elseif index0 >= k
        value = signal(k);
    else
        value = (1 - fraction) * signal(index0) + fraction * signal(index0 + 1);
    end
end

function [Ep, EvLocal, EvLeader, EaLocal] = currentErrors(cfg, leader, P, V, U, h)
    L = numel(cfg.t);
    N = cfg.N;
    Ep = zeros(L, N);
    EvLocal = zeros(L, N);
    EvLeader = zeros(L, N);
    EaLocal = zeros(L, N);

    for k = 1:L
        for veh = 1:N
            if veh == 1
                predP = leader.p(k);
                predV = leader.v(k);
                predA = leader.a(k);
            else
                predP = P(k, veh - 1);
                predV = V(k, veh - 1);
                predA = U(k, veh - 1);
            end
            Ep(k, veh) = predP - P(k, veh) - cfg.d0 - h * V(k, veh);
            EvLocal(k, veh) = predV - V(k, veh);
            EvLeader(k, veh) = leader.v(k) - V(k, veh);
            EaLocal(k, veh) = predA - U(k, veh);
        end
    end
end

%% ========================= Metrics ====================================

function metrics = computeMetrics(cfg, result)
    metrics.maxAbsEp = max(abs(result.Ep), [], 'all');
    metrics.maxAbsEv = max(abs(result.EvLocal), [], 'all');
    metrics.maxAbsEvLeader = max(abs(result.EvLeader), [], 'all');
    metrics.maxAbsEa = max(abs(result.EaLocal), [], 'all');
    metrics.maxAbsU = max(abs(result.U), [], 'all');
    metrics.maxPositiveU = max(result.U, [], 'all');
    metrics.maxBrakingU = -min(result.U, [], 'all');

    [metrics.peakEpValue, metrics.peakEpTime, metrics.peakEpVeh] = peakInfo(cfg, result.Ep);
    [metrics.peakEvValue, metrics.peakEvTime, metrics.peakEvVeh] = peakInfo(cfg, result.EvLocal);
    [metrics.peakEaValue, metrics.peakEaTime, metrics.peakEaVeh] = peakInfo(cfg, result.EaLocal);
    [metrics.peakUValue, metrics.peakUTime, metrics.peakUVeh] = peakInfo(cfg, result.U);

    metrics.rmsEp = rmsAll(result.Ep);
    metrics.rmsEv = rmsAll(result.EvLocal);
    metrics.rmsEvLeader = rmsAll(result.EvLeader);
    metrics.rmsEa = rmsAll(result.EaLocal);
    metrics.rmsU = rmsAll(result.U);

    metrics.intEp2 = trapz(cfg.t, sum(result.Ep.^2, 2));
    metrics.intEv2 = trapz(cfg.t, sum(result.EvLocal.^2, 2));
    metrics.intEvLeader2 = trapz(cfg.t, sum(result.EvLeader.^2, 2));
    metrics.intEa2 = trapz(cfg.t, sum(result.EaLocal.^2, 2));
    metrics.intU2 = trapz(cfg.t, sum(result.U.^2, 2));
    metrics.rho = empiricalRho(cfg, result.Ep);

    tol = 1e-8;
    metrics.satRatio = mean(result.U(:) >= cfg.accelMax - tol | result.U(:) <= cfg.accelMin + tol);

    jerk = diff(result.U, 1, 1) / cfg.dt;
    metrics.maxAbsJerk = max(abs(jerk), [], 'all');
    metrics.rmsJerk = rmsAll(jerk);

    metrics.tailMaxAbsEp = tailMaxAbs(cfg, result.Ep);
    metrics.tailMaxAbsEv = tailMaxAbs(cfg, result.EvLocal);
    metrics.tailMaxAbsEvLeader = tailMaxAbs(cfg, result.EvLeader);
    metrics.tailRmsEp = tailRms(cfg, result.Ep);
    metrics.tailRmsEv = tailRms(cfg, result.EvLocal);
    metrics.tailRmsEvLeader = tailRms(cfg, result.EvLeader);
    metrics.settlingTime = settlingTimeAfterLastEvent(cfg, result.Ep, result.EvLocal);
    metrics.settledFlag = isfinite(metrics.settlingTime);

    metrics.totalVariationEp = mean(sum(abs(diff(result.Ep, 1, 1)), 1));
    metrics.totalVariationEv = mean(sum(abs(diff(result.EvLocal, 1, 1)), 1));
    metrics.peakToRmsEp = metrics.maxAbsEp / max(metrics.rmsEp, 1e-12);
    metrics.peakToRmsU = metrics.maxAbsU / max(metrics.rmsU, 1e-12);
    metrics.nanOrInf = any(~isfinite(result.Ep(:))) || any(~isfinite(result.EvLocal(:))) ...
        || any(~isfinite(result.U(:)));

    metrics.aestheticScore = aestheticScore(cfg, metrics);
end

function score = aestheticScore(cfg, m)
    score = 100;
    score = score - 18 * max(0, m.maxAbsEp / cfg.goodEpPeak - 1);
    score = score - 14 * max(0, m.maxAbsEv / cfg.goodEvPeak - 1);
    score = score - 12 * max(0, m.maxAbsEa / cfg.goodEaPeak - 1);
    score = score - 15 * max(0, m.satRatio / max(cfg.goodSatRatio, 1e-6) - 1);
    score = score - 18 * max(0, m.rho / cfg.warnRho - 1);
    score = score - 8 * max(0, m.peakToRmsEp / 5 - 1);
    if m.nanOrInf
        score = 0;
    end
    score = max(0, min(100, score));
end

function y = rmsAll(x)
    y = sqrt(mean(x(:).^2));
end

function y = tailMaxAbs(cfg, x)
    idx = cfg.t >= max(cfg.t(end) - cfg.tailWindow, cfg.t(1));
    y = max(abs(x(idx, :)), [], 'all');
end

function y = tailRms(cfg, x)
    idx = cfg.t >= max(cfg.t(end) - cfg.tailWindow, cfg.t(1));
    y = rmsAll(x(idx, :));
end

function ts = settlingTimeAfterLastEvent(cfg, Ep, Ev)
    startTime = cfg.decelEnd;
    idxStart = find(cfg.t >= startTime, 1, 'first');
    ts = NaN;
    for k = idxStart:numel(cfg.t)
        epRemain = max(abs(Ep(k:end, :)), [], 'all');
        evRemain = max(abs(Ev(k:end, :)), [], 'all');
        if epRemain <= cfg.settleEpTol && evRemain <= cfg.settleEvTol
            ts = cfg.t(k);
            return;
        end
    end
end

function [peakValue, peakTime, peakVeh] = peakInfo(cfg, x)
    [peakValue, idx] = max(abs(x(:)));
    [row, col] = ind2sub(size(x), idx);
    peakTime = cfg.t(row);
    peakVeh = col;
end

function rho = empiricalRho(cfg, Ep)
    rho = 0;
    for veh = 1:cfg.N - 1
        upstream = trapz(cfg.t, Ep(:, veh).^2);
        downstream = trapz(cfg.t, Ep(:, veh + 1).^2);
        if upstream > 1e-10
            rho = max(rho, sqrt(downstream / upstream));
        end
    end
end

function printResult(result)
    m = result.metrics;
    fprintf(['%-30s h = %.2f s | max|ep| = %.4f m | rms(ep) = %.4f m | ' ...
             'max|ev| = %.4f m/s | max|evL| = %.4f m/s | u+ = %.4f | brake = %.4f | ' ...
             'maxJerk = %.4f | rho = %.4f | int ep^2 = %.4f\n'], ...
        result.controllerName, result.h, m.maxAbsEp, m.rmsEp, m.maxAbsEv, ...
        m.maxAbsEvLeader, m.maxPositiveU, m.maxBrakingU, m.maxAbsJerk, m.rho, m.intEp2);
end

%% ========================= Plotting ===================================

function [figHandles, figNames] = makeCaseFigures(cfg, scenarioCase, leader, delay, dsr, base)
    figHandles = gobjects(0);
    figNames = {};

    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotLeaderTrajectory(cfg, scenarioCase, leader), 'leader_trajectory');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotVehicleStates(cfg, scenarioCase, leader, dsr, base), 'vehicle_states');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotPair(cfg, dsr, base, dsr.Ep, base.Ep, 'spacing error', 'e_p (m)'), ...
        'spacing_error');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotPair(cfg, dsr, base, dsr.EvLocal, base.EvLocal, 'local velocity error', 'e_v (m/s)'), ...
        'local_velocity_error');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotPair(cfg, dsr, base, dsr.EvLeader, base.EvLeader, ...
        'leader velocity tracking error', 'e_i^{v,L}=v_0-v_i (m/s)'), ...
        'leader_velocity_tracking_error');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotPair(cfg, dsr, base, dsr.U, base.U, 'acceleration command', 'u_i (m/s^2)'), ...
        'acceleration_command');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotDelayMain(cfg, scenarioCase, delay), 'markov_delay');

    if cfg.plotAccelerationError
        [figHandles, figNames] = addFigure(figHandles, figNames, ...
            plotPair(cfg, dsr, base, dsr.EaLocal, base.EaLocal, ...
            'local acceleration error', 'e_a (m/s^2)'), ...
            'local_acceleration_error');
    end

    if cfg.plotDebugDelay
        [figHandles, figNames] = addFigure(figHandles, figNames, ...
            plotDelayDebug(cfg, scenarioCase, delay), 'debug_markov_delay');
    end
end

function [figHandles, figNames] = addFigure(figHandles, figNames, fig, figName)
    figHandles(end + 1) = fig;
    figNames{end + 1} = figName;
end

function fig = plotLeaderTrajectory(cfg, scenarioCase, leader)
    fig = figure('Name', [scenarioCase.plotName ' - leader trajectory'], ...
        'Color', 'w', 'Position', [100 100 1050 780]);
    tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    plot(cfg.t, leader.p, 'k', 'LineWidth', 1.6);
    markLeaderEvents(cfg);
    ylabel('p_0 (m)');
    grid on;
    title('Leader trajectory');

    nexttile;
    plot(cfg.t, leader.v, 'k', 'LineWidth', 1.6);
    markLeaderEvents(cfg);
    ylabel('v_0 (m/s)');
    grid on;

    nexttile;
    plot(cfg.t, leader.a, 'k', 'LineWidth', 1.6);
    markLeaderEvents(cfg);
    xlabel('time (s)');
    ylabel('a_0 (m/s^2)');
    grid on;
end

function markLeaderEvents(cfg)
    xline(cfg.accelStart, ':', 'HandleVisibility', 'off');
    xline(cfg.accelEnd, ':', 'HandleVisibility', 'off');
    xline(cfg.decelStart, '--', 'HandleVisibility', 'off');
    xline(cfg.decelEnd, '--', 'HandleVisibility', 'off');
    xlim([cfg.t(1) cfg.t(end)]);
end

function fig = plotVehicleStates(cfg, scenarioCase, leader, dsr, base)
    fig = figure('Name', [scenarioCase.plotName ' - vehicle states'], ...
        'Color', 'w', 'Position', [100 100 1350 780]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    axVelocityDSR = nexttile;
    plotAllVehicles(cfg.t, leader.v, dsr.V);
    title(sprintf('DSR PLF-CTH, h = %.2f s', dsr.h));
    ylabel('velocity (m/s)');
    grid on;

    axVelocityBase = nexttile;
    plotAllVehicles(cfg.t, leader.v, base.V);
    title(sprintf('%s, h = %.2f s', base.controllerShortName, base.h));
    ylabel('velocity (m/s)');
    grid on;
    legend('Location', 'eastoutside');

    axAccelerationDSR = nexttile;
    plotAllVehicles(cfg.t, leader.a, dsr.U);
    xlabel('time (s)');
    ylabel('acceleration (m/s^2)');
    grid on;

    axAccelerationBase = nexttile;
    plotAllVehicles(cfg.t, leader.a, base.U);
    xlabel('time (s)');
    ylabel('acceleration (m/s^2)');
    grid on;

    linkaxes([axVelocityDSR axVelocityBase], 'y');
    linkaxes([axAccelerationDSR axAccelerationBase], 'y');
    sgtitle([scenarioCase.plotName ' - velocity and acceleration']);
end

function plotAllVehicles(t, leaderData, followerData)
    hold on;
    colors = lines(size(followerData, 2));
    for veh = 1:size(followerData, 2)
        plot(t, followerData(:, veh), 'LineWidth', 1.1, ...
            'Color', colors(veh, :), 'DisplayName', ['veh ' num2str(veh)]);
    end
    plot(t, leaderData, 'k', 'LineWidth', 1.8, 'DisplayName', 'leader');
    xlim([t(1) t(end)]);
end

function fig = plotPair(cfg, dsr, base, dsrData, baseData, quantity, yText)
    fig = figure('Name', quantity, 'Color', 'w', 'Position', [100 100 1120 780]);
    tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    plotFollowerSet(cfg, cfg.t, dsrData);
    title(sprintf('(a) Proposed DSR-PLF-CTH, h = %.2f s', dsr.h));
    ylabel(yText);
    grid on;

    nexttile;
    plotFollowerSet(cfg, cfg.t, baseData);
    title(sprintf('(b) %s, h = %.2f s', base.controllerName, base.h));
    xlabel('time (s)');
    ylabel(yText);
    grid on;

    sgtitle(quantity);
    setCommonYLimits(fig);
end

function plotFollowerSet(cfg, t, data)
    hold on;
    vehList = cfg.plotVehicles;
    colors = vehicleColors(numel(vehList));
    for idx = 1:numel(vehList)
        veh = vehList(idx);
        plot(t, data(:, veh), 'LineWidth', 1.2, 'Color', colors(idx, :), ...
            'DisplayName', ['veh ' num2str(veh)]);
    end
    xlim([t(1) t(end)]);
    legend('Location', 'eastoutside');
end

function colors = vehicleColors(n)
    baseColors = [
        0.0000 0.4470 0.7410;
        0.8500 0.3250 0.0980;
        0.9290 0.6940 0.1250;
        0.4940 0.1840 0.5560;
        0.4660 0.6740 0.1880;
        0.3010 0.7450 0.9330;
        0.6350 0.0780 0.1840
    ];
    if n <= size(baseColors, 1)
        colors = baseColors(1:n, :);
    else
        colors = lines(n);
    end
end

function fig = plotDelayMain(cfg, scenarioCase, delay)
    fig = figure('Name', [scenarioCase.plotName ' - Markov delay'], ...
        'Color', 'w', 'Position', [100 100 1050 620]);
    tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    stairs(cfg.t, delay.appliedMode, 'k', 'LineWidth', 1.5, ...
        'DisplayName', 'filtered controller mode');
    ylim([0.5 3.5]);
    yticks([1 2 3]);
    ylabel('mode');
    grid on;
    legend('Location', 'best');
    title('Markov communication delay');

    nexttile;
    plot(cfg.t, delay.tau, 'k', 'LineWidth', 1.5, ...
        'DisplayName', 'smoothed applied \tau_c');
    xlabel('time (s)');
    ylabel('\tau_c(t) (s)');
    grid on;
    legend('Location', 'best');
end

function fig = plotDelayDebug(cfg, scenarioCase, delay)
    fig = figure('Name', [scenarioCase.plotName ' - debug Markov delay'], ...
        'Color', 'w', 'Position', [100 100 1050 720]);
    tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    stairs(cfg.t, delay.rawMode, 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, ...
        'DisplayName', 'raw Markov state');
    hold on;
    stairs(cfg.t, delay.appliedMode, 'k', 'LineWidth', 1.5, ...
        'DisplayName', 'filtered controller mode');
    ylim([0.5 3.5]);
    yticks([1 2 3]);
    ylabel('mode');
    grid on;
    legend('Location', 'best');
    title('Debug Markov communication mode');

    nexttile;
    plot(cfg.t, delay.rawTau, 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, ...
        'DisplayName', 'raw \tau_c');
    hold on;
    plot(cfg.t, delay.avgTau, 'Color', [0.1 0.35 0.8], 'LineWidth', 1.2, ...
        'DisplayName', 'moving average');
    stairs(cfg.t, delay.targetTau, 'Color', [0.1 0.1 0.1], ...
        'LineStyle', '--', 'LineWidth', 1.0, 'DisplayName', 'target applied \tau_c');
    plot(cfg.t, delay.tau, 'k', 'LineWidth', 1.5, ...
        'DisplayName', 'smoothed applied \tau_c');
    xlabel('time (s)');
    ylabel('\tau_c(t) (s)');
    grid on;
    legend('Location', 'best');
end

function setCommonYLimits(figHandle)
    axesList = findall(figHandle, 'Type', 'axes');
    yMin = inf;
    yMax = -inf;
    for k = 1:numel(axesList)
        limits = ylim(axesList(k));
        yMin = min(yMin, limits(1));
        yMax = max(yMax, limits(2));
    end
    if isfinite(yMin) && isfinite(yMax) && yMin < yMax
        pad = 0.05 * max(1e-6, yMax - yMin);
        for k = 1:numel(axesList)
            ylim(axesList(k), [yMin - pad, yMax + pad]);
        end
    end
end

%% ========================= Diagnostics output ==========================

function writeDiagnosticsReport(cfg, scenarioCase, leader, delay, dsr, base)
    ensureFolder(cfg.outputFolder);

    metricsTable = makeMetricsTable(dsr, base);
    comparisonTable = makeComparisonTable(dsr, base);
    delayTable = makeDelayTable(cfg, delay);

    writetable(metricsTable, fullfile(cfg.outputFolder, 'summary_metrics.csv'));
    writetable(comparisonTable, fullfile(cfg.outputFolder, 'comparison_metrics.csv'));
    writetable(delayTable, fullfile(cfg.outputFolder, 'delay_metrics.csv'));

    save(fullfile(cfg.outputFolder, 'simulation_data.mat'), ...
        'cfg', 'scenarioCase', 'leader', 'delay', 'dsr', 'base');

    reportPath = fullfile(cfg.outputFolder, 'diagnostics_report.txt');
    fid = fopen(reportPath, 'w');
    writeReportText(fid, cfg, scenarioCase, delay, dsr, base, comparisonTable, delayTable);
    fclose(fid);

    fprintf('\nDiagnostics exported to folder:\n  %s\n', cfg.outputFolder);
    fprintf('\n===== Compact diagnostics =====\n');
    writeReportText(1, cfg, scenarioCase, delay, dsr, base, comparisonTable, delayTable);
end

function T = makeMetricsTable(dsr, base)
    controllerName = {dsr.controllerName; base.controllerName};
    baselineMode = {dsr.baselineMode; base.baselineMode};
    h = [dsr.h; base.h];
    maxAbsEp = [dsr.metrics.maxAbsEp; base.metrics.maxAbsEp];
    rmsEp = [dsr.metrics.rmsEp; base.metrics.rmsEp];
    intEp2 = [dsr.metrics.intEp2; base.metrics.intEp2];
    maxAbsEv = [dsr.metrics.maxAbsEv; base.metrics.maxAbsEv];
    maxAbsEvLeader = [dsr.metrics.maxAbsEvLeader; base.metrics.maxAbsEvLeader];
    maxAbsU = [dsr.metrics.maxAbsU; base.metrics.maxAbsU];
    maxPositiveU = [dsr.metrics.maxPositiveU; base.metrics.maxPositiveU];
    maxBrakingU = [dsr.metrics.maxBrakingU; base.metrics.maxBrakingU];
    maxJerk = [dsr.metrics.maxAbsJerk; base.metrics.maxAbsJerk];
    rho = [dsr.metrics.rho; base.metrics.rho];
    settlingTime = [dsr.metrics.settlingTime; base.metrics.settlingTime];
    tailMaxEp = [dsr.metrics.tailMaxAbsEp; base.metrics.tailMaxAbsEp];
    tailRmsEp = [dsr.metrics.tailRmsEp; base.metrics.tailRmsEp];
    settledFlag = [dsr.metrics.settledFlag; base.metrics.settledFlag];
    satRatio = [dsr.metrics.satRatio; base.metrics.satRatio];

    maxAbsEa = [dsr.metrics.maxAbsEa; base.metrics.maxAbsEa];
    intEvLeader2 = [dsr.metrics.intEvLeader2; base.metrics.intEvLeader2];
    tailMaxEvLeader = [dsr.metrics.tailMaxAbsEvLeader; base.metrics.tailMaxAbsEvLeader];
    tailRmsEvLeader = [dsr.metrics.tailRmsEvLeader; base.metrics.tailRmsEvLeader];
    aestheticScore = [dsr.metrics.aestheticScore; base.metrics.aestheticScore];

    T = table(controllerName, baselineMode, h, maxAbsEp, rmsEp, intEp2, ...
        maxAbsEv, maxAbsEvLeader, maxAbsU, maxPositiveU, maxBrakingU, ...
        maxJerk, rho, settlingTime, tailMaxEp, tailRmsEp, settledFlag, ...
        satRatio, maxAbsEa, intEvLeader2, ...
        tailMaxEvLeader, tailRmsEvLeader, aestheticScore);
end

function T = makeComparisonTable(dsr, base)
    metric = {'maxAbsEp'; 'rmsEp'; 'intEp2'; 'maxAbsEv'; 'maxAbsEvLeader'; ...
        'maxAbsU'; 'maxPositiveU'; 'maxBrakingU'; 'maxJerk'; 'rho'; 'settlingTime'; 'tailMaxEp'; ...
        'tailRmsEp'; 'satRatio'};
    dsrValue = [dsr.metrics.maxAbsEp; dsr.metrics.rmsEp; dsr.metrics.intEp2; ...
        dsr.metrics.maxAbsEv; dsr.metrics.maxAbsEvLeader; dsr.metrics.maxAbsU; ...
        dsr.metrics.maxPositiveU; dsr.metrics.maxBrakingU; dsr.metrics.maxAbsJerk; ...
        dsr.metrics.rho; dsr.metrics.settlingTime; ...
        dsr.metrics.tailMaxAbsEp; dsr.metrics.tailRmsEp; dsr.metrics.satRatio];
    baseValue = [base.metrics.maxAbsEp; base.metrics.rmsEp; base.metrics.intEp2; ...
        base.metrics.maxAbsEv; base.metrics.maxAbsEvLeader; base.metrics.maxAbsU; ...
        base.metrics.maxPositiveU; base.metrics.maxBrakingU; base.metrics.maxAbsJerk; ...
        base.metrics.rho; base.metrics.settlingTime; ...
        base.metrics.tailMaxAbsEp; base.metrics.tailRmsEp; base.metrics.satRatio];

    improvementPercent = 100 * (baseValue - dsrValue) ./ max(abs(baseValue), 1e-12);
    bothNaN = isnan(dsrValue) & isnan(baseValue);
    improvementPercent(bothNaN) = NaN;
    T = table(metric, dsrValue, baseValue, improvementPercent);
end

function T = makeDelayTable(cfg, delay)
    totalRawSwitches = sum(diff(delay.rawMode) ~= 0);
    totalAppliedModeSwitches = sum(diff(delay.appliedMode) ~= 0);
    rawMode1Ratio = mean(delay.rawMode == 1);
    rawMode2Ratio = mean(delay.rawMode == 2);
    rawMode3Ratio = mean(delay.rawMode == 3);
    appliedMode1Ratio = mean(delay.appliedMode == 1);
    appliedMode2Ratio = mean(delay.appliedMode == 2);
    appliedMode3Ratio = mean(delay.appliedMode == 3);
    meanRawTau = mean(delay.rawTau);
    meanAppliedTau = mean(delay.tau);
    maxAppliedTau = max(delay.tau);
    minAppliedTau = min(delay.tau);
    maxTauRate = max(abs(diff(delay.tau) / cfg.dt));
    rawTauTotalVariation = sum(abs(diff(delay.rawTau)));
    appliedTauTotalVariation = sum(abs(diff(delay.tau)));

    T = table(totalRawSwitches, totalAppliedModeSwitches, ...
        rawMode1Ratio, rawMode2Ratio, rawMode3Ratio, ...
        appliedMode1Ratio, appliedMode2Ratio, appliedMode3Ratio, ...
        meanRawTau, meanAppliedTau, minAppliedTau, maxAppliedTau, maxTauRate, ...
        rawTauTotalVariation, appliedTauTotalVariation);
end

function writeReportText(fid, cfg, scenarioCase, delay, dsr, base, comparisonTable, delayTable)
    fprintf(fid, '============================================================\n');
    fprintf(fid, 'Markov-CTH-DSR simulation diagnostics\n');
    fprintf(fid, 'Scenario: %s\n', scenarioCase.plotName);
    fprintf(fid, 'Comparison type: %s\n', scenarioCase.comparisonType);
    fprintf(fid, 'Baseline mode: %s\n', scenarioCase.baselineMode);
    fprintf(fid, 'N=%d, T=%.2f s, dt=%.4f s, d0=%.2f m, hDSR=%.2f s, hBase=%.2f s\n', ...
        cfg.N, cfg.T, cfg.dt, cfg.d0, dsr.h, base.h);
    fprintf(fid, 'Kp=[%.3f %.3f], KL=[%.3f %.3f], KD=[%.3f %.3f], ka=%.3f, gamma=%.3f, lambda=%.3f\n', ...
        cfg.Kp(1), cfg.Kp(2), cfg.KL(1), cfg.KL(2), cfg.KD(1), cfg.KD(2), ...
        cfg.ka, cfg.gamma, cfg.lambda);
    fprintf(fid, 'tauL=%.3f s, tauD=%.3f s, tauSigma=[%.3f %.3f %.3f] s, tauSmooth=%.3f s, Tw=%.3f s\n', ...
        cfg.tauL, cfg.tauD, cfg.tauSigma(1), cfg.tauSigma(2), cfg.tauSigma(3), ...
        cfg.tauSmooth, cfg.Tw);
    if isfield(cfg, 'initialConditionNote')
        fprintf(fid, 'Initial condition: %s\n', cfg.initialConditionNote);
    end
    fprintf(fid, 'Strict ablation note: strict baseline uses gamma*uP+(1-gamma)*uL and K_D=0, so it isolates the marginal contribution of the DSR delay-difference term.\n');
    fprintf(fid, 'Conventional comparison note: conventional baseline uses uP+lambda*uL and is the CTH migration of PLF without DSR used for main paper-style comparison.\n');
    fprintf(fid, '------------------------------------------------------------\n');
    fprintf(fid, 'Controller metrics:\n');
    printOneController(fid, dsr);
    printOneController(fid, base);

    fprintf(fid, '------------------------------------------------------------\n');
    fprintf(fid, 'Delay diagnostics:\n');
    d = delayTable;
    fprintf(fid, 'raw switches=%d, filtered/applied mode switches=%d\n', ...
        d.totalRawSwitches(1), d.totalAppliedModeSwitches(1));
    fprintf(fid, 'raw mode ratio=[%.3f %.3f %.3f], applied mode ratio=[%.3f %.3f %.3f]\n', ...
        d.rawMode1Ratio(1), d.rawMode2Ratio(1), d.rawMode3Ratio(1), ...
        d.appliedMode1Ratio(1), d.appliedMode2Ratio(1), d.appliedMode3Ratio(1));
    fprintf(fid, 'mean raw tau=%.4f s, mean applied tau=%.4f s, applied tau range=[%.4f, %.4f] s\n', ...
        d.meanRawTau(1), d.meanAppliedTau(1), d.minAppliedTau(1), d.maxAppliedTau(1));
    fprintf(fid, 'applied tau max rate=%.4f s/s, raw TV=%.4f, applied TV=%.4f\n', ...
        d.maxTauRate(1), d.rawTauTotalVariation(1), d.appliedTauTotalVariation(1));

    fprintf(fid, '------------------------------------------------------------\n');
    fprintf(fid, 'DSR vs baseline comparison, positive means DSR is smaller/better:\n');
    for k = 1:height(comparisonTable)
        fprintf(fid, '%-16s DSR=%10.4g | Base=%10.4g | improvement=%8.2f %%\n', ...
            comparisonTable.metric{k}, comparisonTable.dsrValue(k), ...
            comparisonTable.baseValue(k), comparisonTable.improvementPercent(k));
    end

    fprintf(fid, '------------------------------------------------------------\n');
    if dsr.metrics.rho <= cfg.goodRho
        fprintf(fid, '[OK] DSR empirical rho <= %.2f.\n', cfg.goodRho);
    elseif dsr.metrics.rho <= cfg.warnRho
        fprintf(fid, '[WARN] DSR empirical rho is slightly above %.2f but below %.2f.\n', ...
            cfg.goodRho, cfg.warnRho);
    else
        fprintf(fid, '[CHECK] DSR empirical rho is large; inspect string-stability behavior.\n');
    end
    if delayTable.totalAppliedModeSwitches(1) < delayTable.totalRawSwitches(1)
        fprintf(fid, '[OK] hysteresis/filtering reduced Markov mode switches.\n');
    else
        fprintf(fid, '[CHECK] filtered mode did not reduce switches; tune Tw/hysteresis thresholds.\n');
    end
    fprintf(fid, '============================================================\n');
end

function printOneController(fid, result)
    m = result.metrics;
    fprintf(fid, '%s | baselineMode=%s | h=%.2f | max|ep|=%.4f m | rmsEp=%.4f | intEp2=%.4f | rho=%.4f\n', ...
        result.controllerName, result.baselineMode, result.h, m.maxAbsEp, m.rmsEp, ...
        m.intEp2, m.rho);
    fprintf(fid, '     max|ev|=%.4f m/s | max|evL|=%.4f m/s | max|u|=%.4f m/s^2 | max u+=%.4f | max braking=%.4f | maxJerk=%.4f | satRatio=%.4f\n', ...
        m.maxAbsEv, m.maxAbsEvLeader, m.maxAbsU, m.maxPositiveU, m.maxBrakingU, m.maxAbsJerk, m.satRatio);
    fprintf(fid, '     tailMaxEp=%.4f | tailRmsEp=%.4f | settlingTime=', ...
        m.tailMaxAbsEp, m.tailRmsEp);
    if isnan(m.settlingTime)
        fprintf(fid, 'NaN (not settled after decelEnd)\n');
    else
        fprintf(fid, '%.2f s\n', m.settlingTime);
    end
end

%% ========================= Scan experiments ===========================

function runDelayScaleScan(cfg)
    fprintf('\n===== Delay-scale scans =====\n');

    hScan = cfg.delayScanHeadway;
    cfgEqual = cfg;
    cfgEqual.hDSR = hScan;
    cfgEqual.hBase = hScan;
    runOneDelayScaleScan(cfgEqual, 'scan_delay_scale_equal_headway', ...
        'Delay-scale equal-headway scan', ...
        sprintf(['Equal-headway delay-scale scan: tauSigma(kappa)=kappa*[0.05,0.25,0.70], ' ...
        'hDSR=hStrict=hConventional=%.2f s. This scan removes initial CTH-error pollution.'], hScan), ...
        hScan, hScan, hScan);

    hInitReduced = mean([cfg.hDSR, cfg.hBase]);
    runOneDelayScaleScan(cfg, 'scan_delay_scale_reduced_headway', ...
        'Delay-scale reduced-headway scan', ...
        sprintf(['Reduced-headway delay-scale comparison: hDSR=%.2f s and hBase=%.2f s. ' ...
        'This is a reduced-headway comparison, not strict ablation; interpret maxAbsEp with intEp2, rho, maxJerk, and maxAbsU.'], ...
        cfg.hDSR, cfg.hBase), ...
        cfg.hDSR, cfg.hBase, hInitReduced);
end

function runOneDelayScaleScan(cfg, folderName, scanTitle, scanDescription, hDSR, hBase, hInit)
    scanFolder = fullfile(cfg.rootOutputFolder, folderName);
    ensureFolder(scanFolder);
    fprintf('\n===== %s =====\n', scanTitle);

    scenarioCase = makeCase(folderName, true, NaN, scanTitle, 'delay/headway scan', 'all');

    kappaCol = [];
    controllerName = {};
    baselineMode = {};
    hCol = [];
    maxAbsEp = [];
    intEp2 = [];
    rho = [];
    maxAbsEv = [];
    maxAbsU = [];
    maxPositiveU = [];
    maxBrakingU = [];
    maxJerk = [];
    tailMaxEp = [];
    tailRmsEp = [];
    settlingTime = [];
    settledFlag = [];

    for kappa = cfg.delayScaleValues
        cfgK = cfg;
        cfgK.tauSigma = kappa * cfg.baseTauSigma;
        cfgK.outputFolder = scanFolder;
        cfgK.hDSR = hDSR;
        cfgK.hBase = hBase;
        cfgK.initialSpacing = cfgK.d0 + hInit * cfgK.v0Initial;
        cfgK.initialConditionNote = sprintf('Delay scan uses shared h_init=%.2f s.', hInit);

        leader = makeLeaderTrajectory(cfgK);
        delay = makeCommunicationDelay(cfgK, scenarioCase);
        results = simulateThreeStrategies(cfgK, leader, delay, hDSR, hBase);

        for r = 1:numel(results)
            res = results{r};
            kappaCol(end + 1, 1) = kappa;
            controllerName{end + 1, 1} = res.controllerName;
            baselineMode{end + 1, 1} = res.baselineMode;
            hCol(end + 1, 1) = res.h;
            maxAbsEp(end + 1, 1) = res.metrics.maxAbsEp;
            intEp2(end + 1, 1) = res.metrics.intEp2;
            rho(end + 1, 1) = res.metrics.rho;
            maxAbsEv(end + 1, 1) = res.metrics.maxAbsEv;
            maxAbsU(end + 1, 1) = res.metrics.maxAbsU;
            maxPositiveU(end + 1, 1) = res.metrics.maxPositiveU;
            maxBrakingU(end + 1, 1) = res.metrics.maxBrakingU;
            maxJerk(end + 1, 1) = res.metrics.maxAbsJerk;
            tailMaxEp(end + 1, 1) = res.metrics.tailMaxAbsEp;
            tailRmsEp(end + 1, 1) = res.metrics.tailRmsEp;
            settlingTime(end + 1, 1) = res.metrics.settlingTime;
            settledFlag(end + 1, 1) = res.metrics.settledFlag;
        end
    end

    T = table(kappaCol, controllerName, baselineMode, hCol, maxAbsEp, intEp2, ...
        rho, maxAbsEv, maxAbsU, maxPositiveU, maxBrakingU, maxJerk, ...
        tailMaxEp, tailRmsEp, settlingTime, settledFlag, ...
        'VariableNames', {'kappa', 'controllerName', 'baselineMode', 'h', ...
        'maxAbsEp', 'intEp2', 'rho', 'maxAbsEv', 'maxAbsU', ...
        'maxPositiveU', 'maxBrakingU', 'maxJerk', 'tailMaxEp', ...
        'tailRmsEp', 'settlingTime', 'settledFlag'});
    writetable(T, fullfile(scanFolder, 'delay_scale_scan.csv'));

    figHandles = gobjects(0);
    figNames = {};
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'kappa', 'maxAbsEp', 'max |e_p| (m)', [scanTitle ': peak spacing error']), ...
        'delay_scan_maxAbsEp');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'kappa', 'rho', '\rho', [scanTitle ': empirical string gain']), ...
        'delay_scan_rho');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'kappa', 'settlingTime', 'settling time (s)', [scanTitle ': settling time']), ...
        'delay_scan_settlingTime');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'kappa', 'maxJerk', 'max jerk (m/s^3)', [scanTitle ': max jerk']), ...
        'delay_scan_maxJerk');
    saveAllFiguresToFolder(scanFolder, figHandles, figNames);
    save(fullfile(scanFolder, 'delay_scale_scan_data.mat'), 'cfg', 'T');
    writeScanReport(scanFolder, 'delay/headway scan', scanDescription, T);
    closeValidFigures(figHandles);
end

function runHeadwayFeasibilityScan(cfg)
    scanFolder = fullfile(cfg.rootOutputFolder, 'scan_headway_feasibility');
    ensureFolder(scanFolder);
    fprintf('\n===== Headway feasibility scan =====\n');

    scenarioCase = makeCase('headway_feasibility_scan', true, NaN, ...
        'Headway feasibility scan', 'delay/headway scan', 'all');

    hCol = [];
    controllerName = {};
    baselineMode = {};
    maxAbsEp = [];
    intEp2 = [];
    rho = [];
    maxAbsEv = [];
    maxAbsU = [];
    maxPositiveU = [];
    maxBrakingU = [];
    maxJerk = [];
    tailMaxEp = [];
    tailRmsEp = [];
    settlingTime = [];
    settledFlag = [];
    feasible = [];

    for h = cfg.headwayValues
        cfgH = cfg;
        cfgH.tauSigma = cfg.baseTauSigma;
        cfgH.outputFolder = scanFolder;
        cfgH.initialSpacing = cfgH.d0 + h * cfgH.v0Initial;

        leader = makeLeaderTrajectory(cfgH);
        delay = makeCommunicationDelay(cfgH, scenarioCase);
        results = simulateThreeStrategies(cfgH, leader, delay, h, h);

        for r = 1:numel(results)
            res = results{r};
            isFeasible = res.metrics.rho <= cfg.feasibleRhoMax ...
                && res.metrics.maxAbsEp <= cfg.feasibleEpMax ...
                && res.metrics.maxPositiveU <= cfg.accelMax ...
                && res.metrics.maxBrakingU <= abs(cfg.accelMin) ...
                && res.metrics.maxAbsJerk <= cfg.feasibleJerkMax;

            hCol(end + 1, 1) = h;
            controllerName{end + 1, 1} = res.controllerName;
            baselineMode{end + 1, 1} = res.baselineMode;
            maxAbsEp(end + 1, 1) = res.metrics.maxAbsEp;
            intEp2(end + 1, 1) = res.metrics.intEp2;
            rho(end + 1, 1) = res.metrics.rho;
            maxAbsEv(end + 1, 1) = res.metrics.maxAbsEv;
            maxAbsU(end + 1, 1) = res.metrics.maxAbsU;
            maxPositiveU(end + 1, 1) = res.metrics.maxPositiveU;
            maxBrakingU(end + 1, 1) = res.metrics.maxBrakingU;
            maxJerk(end + 1, 1) = res.metrics.maxAbsJerk;
            tailMaxEp(end + 1, 1) = res.metrics.tailMaxAbsEp;
            tailRmsEp(end + 1, 1) = res.metrics.tailRmsEp;
            settlingTime(end + 1, 1) = res.metrics.settlingTime;
            settledFlag(end + 1, 1) = res.metrics.settledFlag;
            feasible(end + 1, 1) = isFeasible;
        end
    end

    T = table(hCol, controllerName, baselineMode, maxAbsEp, intEp2, rho, ...
        maxAbsEv, maxAbsU, maxPositiveU, maxBrakingU, maxJerk, ...
        tailMaxEp, tailRmsEp, settlingTime, settledFlag, feasible, ...
        'VariableNames', {'h', 'controllerName', 'baselineMode', 'maxAbsEp', ...
        'intEp2', 'rho', 'maxAbsEv', 'maxAbsU', 'maxPositiveU', ...
        'maxBrakingU', 'maxJerk', 'tailMaxEp', 'tailRmsEp', ...
        'settlingTime', 'settledFlag', 'feasible'});
    writetable(T, fullfile(scanFolder, 'headway_feasibility_scan.csv'));

    Tmin = makeHeadwayMinimumTable(T);
    writetable(Tmin, fullfile(scanFolder, 'headway_minimums.csv'));

    figHandles = gobjects(0);
    figNames = {};
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotHeadwayMinimums(Tmin, cfg), 'headway_minimum_bar');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'h', 'rho', '\rho', 'Headway feasibility scan: empirical string gain'), ...
        'headway_scan_rho');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'h', 'maxAbsEp', 'max |e_p| (m)', 'Headway feasibility scan: peak spacing error'), ...
        'headway_scan_maxAbsEp');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotScanMetric(T, 'h', 'maxJerk', 'max jerk (m/s^3)', 'Headway feasibility scan: max jerk'), ...
        'headway_scan_maxJerk');
    [figHandles, figNames] = addFigure(figHandles, figNames, ...
        plotHeadwayInputMetrics(T), 'headway_scan_control_limits');
    saveAllFiguresToFolder(scanFolder, figHandles, figNames);
    save(fullfile(scanFolder, 'headway_feasibility_scan_data.mat'), 'cfg', 'T', 'Tmin');
    writeHeadwayScanReport(scanFolder, cfg, T, Tmin);
    closeValidFigures(figHandles);
end

function results = simulateThreeStrategies(cfg, leader, delay, hDSR, hBaseline)
    results = cell(3, 1);
    results{1} = simulatePLFCTH(cfg, leader, delay, true, hDSR);

    cfgStrict = cfg;
    cfgStrict.baselineMode = 'strict';
    results{2} = simulatePLFCTH(cfgStrict, leader, delay, false, hBaseline);

    cfgConventional = cfg;
    cfgConventional.baselineMode = 'conventional';
    results{3} = simulatePLFCTH(cfgConventional, leader, delay, false, hBaseline);
end

function fig = plotScanMetric(T, xName, yName, yText, chartTitle)
    fig = figure('Name', chartTitle, 'Color', 'w', 'Position', [100 100 900 600]);
    hold on;
    [names, colors] = strategyPlotStyles();
    isSettlingPlot = strcmp(yName, 'settlingTime');
    xAll = T.(xName);
    yAll = T.(yName);
    finiteY = yAll(isfinite(yAll));
    if isSettlingPlot
        if isempty(finiteY)
            yCap = 1;
        else
            yCap = 1.03 * max(finiteY);
        end
        sawNotSettled = false;
    end

    for idx = 1:numel(names)
        mask = strcmp(T.controllerName, names{idx});
        x = T.(xName)(mask);
        y = T.(yName)(mask);
        if isSettlingPlot
            finiteMask = isfinite(y);
            if any(finiteMask)
                plot(x(finiteMask), y(finiteMask), '-o', 'LineWidth', 1.5, ...
                    'MarkerSize', 4, 'Color', colors(idx, :), 'DisplayName', names{idx});
            else
                plot(NaN, NaN, '-o', 'LineWidth', 1.5, 'MarkerSize', 4, ...
                    'Color', colors(idx, :), 'DisplayName', names{idx});
            end
            notSettledMask = ~finiteMask;
            if any(notSettledMask)
                plot(x(notSettledMask), yCap * ones(sum(notSettledMask), 1), 'x', ...
                    'LineWidth', 1.6, 'MarkerSize', 7, 'Color', colors(idx, :), ...
                    'HandleVisibility', 'off');
                sawNotSettled = true;
            end
        else
            plot(x, y, '-o', 'LineWidth', 1.5, 'MarkerSize', 4, ...
                'Color', colors(idx, :), 'DisplayName', names{idx});
        end
    end

    if isSettlingPlot && sawNotSettled
        plot(NaN, NaN, 'kx', 'LineWidth', 1.6, 'MarkerSize', 7, ...
            'DisplayName', 'not settled within simulation horizon');
        ylim([0, max(yCap * 1.08, 1e-6)]);
    end

    if strcmp(xName, 'kappa')
        xlabel('\kappa');
    else
        xlabel('h (s)');
    end
    ylabel(yText);
    title(chartTitle);
    grid on;
    legend('Location', 'best');
    xlim([min(xAll), max(xAll)]);
end

function fig = plotHeadwayInputMetrics(T)
    fig = figure('Name', 'Headway feasibility scan: control input limits', ...
        'Color', 'w', 'Position', [100 100 900 720]);
    tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    [names, colors] = strategyPlotStyles();

    nexttile;
    hold on;
    for idx = 1:numel(names)
        mask = strcmp(T.controllerName, names{idx});
        plot(T.h(mask), T.maxPositiveU(mask), '-o', 'LineWidth', 1.5, ...
            'MarkerSize', 4, 'Color', colors(idx, :), 'DisplayName', names{idx});
    end
    xlim([min(T.h), max(T.h)]);
    ylabel('max u_i^+ (m/s^2)');
    title('Positive acceleration demand');
    grid on;
    legend('Location', 'best');

    nexttile;
    hold on;
    for idx = 1:numel(names)
        mask = strcmp(T.controllerName, names{idx});
        plot(T.h(mask), T.maxBrakingU(mask), '-o', 'LineWidth', 1.5, ...
            'MarkerSize', 4, 'Color', colors(idx, :), 'DisplayName', names{idx});
    end
    xlim([min(T.h), max(T.h)]);
    xlabel('h (s)');
    ylabel('max braking -u_i^- (m/s^2)');
    title('Braking demand');
    grid on;
    legend('Location', 'best');
end

function Tmin = makeHeadwayMinimumTable(T)
    [names, ~] = strategyPlotStyles();
    controllerName = {};
    baselineMode = {};
    hMin = [];

    for idx = 1:numel(names)
        mask = strcmp(T.controllerName, names{idx}) & T.feasible;
        controllerName{end + 1, 1} = names{idx};
        modeRows = strcmp(T.controllerName, names{idx});
        modeValues = unique(T.baselineMode(modeRows));
        if isempty(modeValues)
            baselineMode{end + 1, 1} = '';
        else
            baselineMode{end + 1, 1} = modeValues{1};
        end
        if any(mask)
            hMin(end + 1, 1) = min(T.h(mask));
        else
            hMin(end + 1, 1) = NaN;
        end
    end

    Tmin = table(controllerName, baselineMode, hMin);
end

function fig = plotHeadwayMinimums(Tmin, cfg)
    fig = figure('Name', 'Headway feasibility minimums', ...
        'Color', 'w', 'Position', [100 100 900 560]);
    hMin = Tmin.hMin;
    [~, colors] = strategyPlotStyles();
    barValues = hMin;
    barValues(~isfinite(barValues)) = 0;
    bars = bar(1:height(Tmin), barValues, 0.65);
    bars.FaceColor = 'flat';
    bars.CData = colors(1:height(Tmin), :);
    xticks(1:height(Tmin));
    xticklabels(Tmin.controllerName);
    xtickangle(20);
    ylabel('minimum feasible h (s)');
    title('Headway feasibility scan');
    grid on;
    yMax = max(hMin(isfinite(hMin)));
    if isempty(yMax)
        yMax = max(cfg.headwayValues);
    end
    ylim([0, 1.15 * yMax]);
    for idx = 1:height(Tmin)
        if isfinite(hMin(idx))
            text(idx, hMin(idx) + 0.02 * yMax, sprintf('%.2f s', hMin(idx)), ...
                'HorizontalAlignment', 'center', 'FontSize', 10);
        else
            text(idx, 0.04 * yMax, 'not feasible', ...
                'HorizontalAlignment', 'center', 'FontSize', 10, ...
                'Color', [0.55 0.55 0.55]);
        end
    end
end

function [names, colors] = strategyPlotStyles()
    names = {'Proposed DSR-PLF-CTH', 'Strict no-DSR PLF-CTH', 'Conventional PLF-CTH'};
    colors = [
        0.0000 0.4470 0.7410;
        0.8500 0.3250 0.0980;
        0.4660 0.6740 0.1880
    ];
end

function writeScanReport(folder, comparisonType, description, T)
    fid = fopen(fullfile(folder, 'diagnostics_report.txt'), 'w');
    fprintf(fid, '============================================================\n');
    fprintf(fid, 'Markov-CTH-DSR scan diagnostics\n');
    fprintf(fid, 'Comparison type: %s\n', comparisonType);
    fprintf(fid, '%s\n', description);
    fprintf(fid, 'Strict ablation note: strict baseline isolates the marginal DSR delay-difference contribution by setting K_D=0 under the same blend.\n');
    fprintf(fid, 'Conventional comparison note: conventional baseline uses uP+lambda*uL to match PLF without DSR presentation logic.\n');
    fprintf(fid, 'Rows exported: %d\n', height(T));
    fprintf(fid, '============================================================\n');
    fclose(fid);
end

function writeHeadwayScanReport(folder, cfg, T, Tmin)
    fid = fopen(fullfile(folder, 'diagnostics_report.txt'), 'w');
    fprintf(fid, '============================================================\n');
    fprintf(fid, 'Markov-CTH-DSR scan diagnostics\n');
    fprintf(fid, 'Comparison type: delay/headway scan\n');
    fprintf(fid, 'Headway feasibility scan over h=%.2f:%.2f:%.2f.\n', ...
        cfg.headwayValues(1), cfg.headwayValues(2) - cfg.headwayValues(1), cfg.headwayValues(end));
    fprintf(fid, 'Feasible iff rho<=%.2f, maxAbsEp<=%.2f, maxPositiveU<=%.2f, maxBrakingU<=%.2f, maxJerk<=%.2f.\n', ...
        cfg.feasibleRhoMax, cfg.feasibleEpMax, cfg.accelMax, abs(cfg.accelMin), cfg.feasibleJerkMax);
    fprintf(fid, 'Strict ablation note: strict baseline isolates the marginal DSR delay-difference contribution by setting K_D=0 under the same blend.\n');
    fprintf(fid, 'Conventional comparison note: conventional baseline uses uP+lambda*uL to match PLF without DSR presentation logic.\n');
    fprintf(fid, '------------------------------------------------------------\n');
    for k = 1:height(Tmin)
        fprintf(fid, '%s | baselineMode=%s | h_min=', ...
            Tmin.controllerName{k}, Tmin.baselineMode{k});
        if isnan(Tmin.hMin(k))
            fprintf(fid, 'NaN (no feasible value in scanned range)\n');
        else
            fprintf(fid, '%.2f s\n', Tmin.hMin(k));
        end
    end
    fprintf(fid, 'Rows exported: %d\n', height(T));
    fprintf(fid, '============================================================\n');
    fclose(fid);
end

%% ========================= File utilities =============================

function saveAllFigures(cfg, figHandles, figNames)
    saveAllFiguresToFolder(cfg.outputFolder, figHandles, figNames);
end

function saveAllFiguresToFolder(folder, figHandles, figNames)
    ensureFolder(folder);
    for k = 1:numel(figHandles)
        fig = figHandles(k);
        if ~isgraphics(fig)
            continue;
        end
        baseName = sprintf('figure_%02d_%s', k, figNames{k});
        pngPath = fullfile(folder, [baseName '.png']);
        figPath = fullfile(folder, [baseName '.fig']);
        try
            exportgraphics(fig, pngPath, 'Resolution', 300);
        catch
            saveas(fig, pngPath);
        end
        try
            savefig(fig, figPath);
        catch
            saveas(fig, figPath);
        end
    end
end

function closeValidFigures(figHandles)
    for k = 1:numel(figHandles)
        if isgraphics(figHandles(k))
            close(figHandles(k));
        end
    end
end

function ensureFolder(folder)
    if ~exist(folder, 'dir')
        mkdir(folder);
    end
end

function name = baselineDisplayName(mode)
    switch lower(mode)
        case 'strict'
            name = 'Strict no-DSR PLF-CTH';
        case 'conventional'
            name = 'Conventional PLF-CTH';
        otherwise
            error('Unknown baselineMode: %s', mode);
    end
end

function name = baselineShortName(mode)
    switch lower(mode)
        case 'strict'
            name = 'Strict Base';
        case 'conventional'
            name = 'Conventional Base';
        otherwise
            error('Unknown baselineMode: %s', mode);
    end
end
