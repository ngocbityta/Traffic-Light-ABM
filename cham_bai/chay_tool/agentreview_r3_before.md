Overall rating: 5

Significance and novelty:

The paper asks who goes first when permitted left turners meet opposing through traffic in a motorcycle-dominated signalized intersection, and what a wrong priority assumption costs a simulation. This matters for Southeast Asian cities, where standard simulators and HCM-type procedures assume strict right of way. The dataset is substantial: 14,260 and 18,952 encounters on LVL in two hours. Linking an empirical crossing rule to a planar, non-overlapping microsimulation and then to counterfactuals is a useful end-to-end contribution.

Novelty is moderate. Arrival-time difference as a predictor of crossing order is already established for unsignalized intersections, cyclist–car interactions and unprotected left turns (the paper's refs. [5, 26, 27, 28]), and non-strict priority is known from [2, 3, 4]. The new elements are:
- measurement in a dense signalized stream;
- the "pairs that never met" comparison;
- the system-level counterfactual.

The simulator combines known components (IDM free-road term, candidate-path utility, logit ordering) with many site-specific rules. The main concerns are how far the evidence identifies a behavioral rule, how informative the hour-2 test is, and whether the headline strict-priority effect is stated fairly.

Reasons for acceptance:

1. **Rich dataset on an under-studied setting.** The paper provides trajectories for about 12,900 vehicles in hour 1. The audit covers counts (F1 99.60%), classes (99.88% correct) and entry–exit links (98.8% of the judged pairs correct). Such data on conflicts inside the box are scarce for motorcycle-dominated junctions.

2. **Thoughtful analysis of the crossing order.** The authors go beyond fitting a logit model. They compare against legal priority, gap acceptance and distance- or speed-based rules, cluster errors by signal cycle, and test transfer to HDT, U-turns and hour 2. The cross-cycle pairs are a creative null comparison, and the authors use their own simulator to show that this null absorbs about 67% of a rule-level shift.

3. **Validation beyond flows and travel times.** Box occupancy, passing gaps, yielding behavior, close passes and body overlaps are all evaluated. The results show why this matters: SUMO reproduces many aggregate measures while 91–94% of its left turners pass within 1 s of an opposing vehicle (video: 20–22%).

4. **Controlled counterfactuals and candid reporting.** The strict-priority experiment uses common random numbers, clip-level inference, parameter perturbations, horizon sweeps and a recalibrated strict-priority variant. The authors openly disclose that hour 2 is not blind, that search budgets differ, that locked runs censor results, and that behavioral mismatches remain.

Reasons for rejection:

1. **The headline claim that arrival order "largely decides" who goes first is overstated and only partly identified.**
   - The state is measured 3.5 s before the *first* vehicle reaches the crossing point, along the realized path and at the realized crossing point. Both the timing and the geometry therefore depend on the outcome. At the outcome-independent point, 12 m before crossing, the lead predicts only 81.6% (hour 2: 80.6%), against 75.3% for the through vehicle's arrival time alone. The abstract reports only "over nine of ten".
   - The lead also predicts 88.4% of the order among vehicles that *never met*, against 90.6% among real encounters. Most of the accuracy may therefore reflect kinematic extrapolation rather than a decision rule. The distinctive behavioral evidence is the spacing and delay of the second vehicle, which deserves more weight than classification accuracy.
   - The 14,260 LVL encounters involve only 1,268 left turners, about 11 pairs each, and many pairs are probably easy. Accuracy falls to 85.5% on the pairs directly flanking each left turner and to 77.3% when judged 6.5 s ahead.
   - The head start does not generalize. It is 0.69 s on LVL but 0.05 s on HDT and 0.00 s for U-turns, and β0 changes from −2.40 to +1.40 between the two roads. The simulator nevertheless applies the LVL coefficients to all left turns, and the text does not explain the difference.

2. **The hour-2 validation has limited power to support the model.**
   - Simply repeating hour-1 observations passes 25 of 31 criteria. On the 27 non-flow criteria, this persistence forecast ties the model at 25/27, with similar mean normalized error (0.51 vs. 0.47). On these measures the test barely separates a mechanistic simulator from "nothing changed".
   - Hour 2 is the next hour at the same site, and it was used in six earlier development iterations that motivated three fixes. Thirteen of the 31 criteria were also added later. The authors disclose this, but the evidence remains closer to a consistency check than to an out-of-sample test.
   - Much observed information is fed in: the vehicles crossing each stop line in each cycle, the cycle-by-cycle signal plan, and 8,783 observed hour-1 paths. Matching entering flows is therefore largely a test of discharge, not of demand prediction. The paths may also already encode evasive maneuvers around other vehicles.
   - Some tolerances are loose for the quantity tested. Yielding vehicles that stop are 0.7% in the video, yet ±5 points is allowed, so a 2.4% result passes although it is more than three times too high. The even-chances lead may deviate by 0.3 s from an observed 0.69 s.

3. **The strict-priority counterfactual is less clean, and its headline effect less robust, than the abstract suggests.**
   - The abstract reports a rise in standing from 1.0 to 10.5 s using parameters tuned for arrival order. After recalibration for strict priority, hour-1 standing is 4.2 s, against 8.1 s without recalibration and 0.8 s under arrival order. About half of the added hour-1 standing is thus a parameter mismatch. This appears in Section 7.2 and the conclusions but not in the abstract.
   - "Only the rule changed" is not strictly accurate. The variant also disables override (iii) for cars and heavy vehicles already among the opposing lanes. Left turners can then cross mainly in gaps longer than the 4.1 s horizon, during deadlock recovery or at phase changes. This is a severe form of priority, and real drivers would probably adapt by holding back or choosing other waiting positions.
   - The gridlock evidence at higher demand rests on two seeds per clip. Arrival-order locks are non-monotonic (1/6, 0/6 and 2/6 at 1.5×, 2× and 2.5×), and only one matched pair survives at 2.5×. Capacity differences there are weakly supported.

4. **Model fidelity, complexity and baseline fairness limit the general conclusions.**
   - The model has 46 calibrated and 93 hand-set constants, plus special rules for deadlock, walking motorcycles aside, leftovers and stuck cars. The final refinement used only 34 evaluations on one seed. The ±10% perturbations cover 40 calibrated parameters but not the hand-set constants, so it is unclear how much of the fit comes from the arrival rule.
   - The interactions central to the paper remain biased. Sharp yielding braking is 9.4% against 3.3% in the video, and this measure is not among the 31 criteria. The even-chances lead is 0.88 s against 0.69 s, and refitting Eq. (1) to simulated data changes several coefficients substantially.
   - The comparison is uneven. The authors' model had about 2,000 global-search runs plus structural inspection rounds, while SUMO had 96 evaluations for 41 parameters. The planar model relies on the authors' own crossing extension. The authors acknowledge this, but the 29 vs. 19 vs. 21 scores still invite a stronger ranking than the design supports.
   - Positional and projection errors are not audited, although the camera is oblique and the key quantity is a sub-second lead. At through speeds of about 6 m/s, 0.69 s corresponds to roughly 4 m, so a systematic error of 1–2 m that differs by direction could noticeably bias the head start.

Suggestions for improvement:

1. **Recast the rule analysis around outcome-independent evidence.** Report accuracy at fixed distances or times before a predefined conflict zone, using paths predicted from the information available at that moment. Give the majority-class baseline, log-loss and calibration for each case, and lead with the results for flanking pairs and near-tied arrivals. Report the gain over cross-cycle pairs explicitly. Explain or model the LVL–HDT difference, for example with a road-specific β0, and test its effect in the simulator.

2. **Provide a stronger validation.** Run the locked model on the unprocessed 15:30–17:30 peak recording, with criteria and tolerances fixed beforehand, and ideally on a second intersection. Include the persistence forecast as a baseline in the main results table. Add sharp-braking and stopping criteria with tolerances suited to rare events. Test sensitivity to the observed reference paths by using synthetic or held-out paths.

3. **Present the counterfactual more conservatively.** Put the recalibrated strict-priority results in the abstract alongside the uncalibrated ones. Separate the effect of the priority rule from that of override (iii) in a factorial ablation. Add a softer, more realistic variant in which left turners accept empirically plausible gaps and hold back when the box is full. Use more seeds at scaled demand and report lock probabilities with confidence intervals.

4. **Audit measurement and simplify the comparison.** Validate positions and speeds against ground-truth points or an instrumented vehicle, and propagate direction-dependent bias into β0 and the even-chances lead. Equalize tuning budgets or show convergence curves for all simulators, and test the crossing rule in a reduced version of the model to show which hand-set mechanisms are needed. For readability, state clearly that the main table shows SUMOcal (16/31 on hour 2) while the abstract cites SUMOext (19/31), and move secondary numbers to the supplement. Depositing the code and anonymized trajectories publicly, rather than on request, would strengthen reproducibility.

<EOS>
