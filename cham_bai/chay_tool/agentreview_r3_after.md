Overall rating: 5

Summary: I thank the authors for a specific and candid rebuttal. They accept most of the criticisms, separate existing evidence from planned work, and commit to concrete changes. I assume all promised textual revisions are made. My score stays at 5 because the concerns that most affect the main claims depend on experiments whose outcomes are unknown.

**Resolved or largely resolved**
- **Framing of the crossing rule.** The abstract will report the 88.4% never-met baseline beside the 90%+ accuracy. The 12 m result (81.6% vs. 75.3%) moves into Table 2, and flanking pairs come first (85.5% vs. 58.2% for right of way). The main behavioral evidence becomes the spacing (0.2% vs. 9.7% within 0.5 s) and the delay of the second vehicle. This is a more defensible claim.
- **Headline counterfactual.** The abstract will give 0.8 s (arrival order), 4.2 s (strict, recalibrated) and 8.1 s (strict, not recalibrated) for hour 1. "Only the rule changed" will be corrected, and the capacity conclusion resting on one surviving pair will be withdrawn.
- **Validation language.** Hour 2 will be described as a consistency check, with persistence in the main results table. The authors also concede that yielding stops and sharp braking would fail under suitable rare-event tolerances.
- **Presentation and reproducibility.** The SUMOcal/SUMOext distinction will be clarified, and the code will be deposited publicly.

**Partly resolved**
- **LVL vs. HDT.** Applying the LVL coefficients to HDT costs little accuracy (95.3% vs. 97.3%). However, the literal arrival rule already reaches 93.8% there, so this is weak support for the transferred head start. The proposed explanation, that NW left turners are already moving, is untested. Limiting the head start to LVL is appropriate.
- **Source of the fit.** The recalibrated strict variant (21/31 vs. 31/31) suggests that the rule matters. But it received less tuning, sits within a structure developed around arrival order, and also disables override (iii). The roles of the rule and the hand-set mechanisms remain unseparated.
- **Positional error.** The low sensitivity of standing time to β0 (0.4 s vs. 0.8 s, against 7.8 s under strict priority) protects the direction of the counterfactual. It does not protect the 0.69 s estimate, which a direction-dependent bias could shift substantially, as the authors acknowledge.

**Unresolved**
1. **Predictive validity.** The model still ties persistence at 25/27 non-flow criteria. Outperforming SUMOext (19) and the planar model (17) separates the simulators, but does not show skill beyond assuming that nothing changed. The frozen test on the peak recording is the key missing evidence.
2. **Size of the strict-priority effect.** The direction appears robust, but the magnitude depends on calibration and on a severe implementation. The override (iii) ablation, the decoupled critical gap, the holding-back variant and the additional seeds could all change it.
3. **Fidelity and complexity.** Sharp yielding braking remains 9.4% vs. 3.3%, and the emergent rule differs from the input rule. The reduced model, the sensitivity to hand-set constants and the synthetic or held-out paths are still to be tested.
4. **Baseline fairness.** Convergence curves and more cautious wording will help, but the current comparison cannot support a strong ranking.

The other reviewers' concerns overlap with these. The proposed sequential gap-acceptance model matters in particular, because the current pairwise comparator does not support a general claim of superiority over gap acceptance.

Overall, the dataset, the never-met comparison and the box-interior validation are valuable, and the revised claims would be better matched to the evidence. The rebuttal is neither vague nor evasive, so I see no reason to lower the score. The narrower claims also reduce the demonstrated contribution, however, and the decisive validation and counterfactual tests remain outstanding. I still lean slightly towards rejection but would not oppose acceptance if the other reviewers find the empirical contribution sufficient. A successful frozen peak-hour test and a cleaner strict-priority ablation would raise my assessment.

<EOS>
