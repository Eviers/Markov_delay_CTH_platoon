# Markov-delay CTH platoon simulation

This repository contains MATLAB simulation scripts for connected vehicle platoon control.

## Files

- `Platoon_Simulation.m`: original constant-spacing platoon simulation script.
- `Platoon_Simulation_Markov_CTH_DSR.m`: upgraded simulation script. This version is an upgrade made to address defects in the original code by rewriting the simulation around a CTH spacing policy, Markov communication delay modeling, and DSR augmentation.
- `Platoon_Simulation_Markov_CTH_DSR_Checked.m`: checked iteration of the upgraded script. This is another iteration after the Markov-delay CTH DSR upgrade, aligned with the current PLF-CTH + DSR framework and intended for further validation.
- `Platoon_Simulation_Markov_CTH_DSR_Reportable.m`: current most complete version of the code. This reportable version is the recommended script for presenting, reporting, and further comparing the Markov-delay CTH DSR simulation results.

## Upgrade note

`Platoon_Simulation_Markov_CTH_DSR.m` 是针对原本代码的缺陷进行的一次升级。该版本保留原有车队控制仿真的研究背景，同时围绕 CTH 间距策略、Markov 通信延迟建模和 DSR 增强机制进行了重写与扩展。

`Platoon_Simulation_Markov_CTH_DSR_Checked.m` 是在上述升级基础上的又一次迭代。该 checked 版本进一步对齐当前 PLF-CTH + DSR 框架，并用于后续验证与检查。

`Platoon_Simulation_Markov_CTH_DSR_Reportable.m` 是当前最完善的一版本代码。该 reportable 版本适合用于结果展示、报告撰写以及后续对比分析。

`Platoon_Simulation_Markov_CTH_DSR.m` is intended as an improvement over the original implementation. It keeps the original platoon-control simulation context while adding:

- PLF communication topology.
- Second-order longitudinal vehicle dynamics.
- CTH spacing policy.
- Delayed local CTH error evolution for the DSR term.
- Three-state Markov communication delay with filtered/hysteretic applied mode.
