Overall rating: 5

Summary: I thank the authors for a direct and specific rebuttal. They concede most points, answer several from existing results, and commit to concrete changes. I assume all promised revisions are made. I keep my score at 5: the revisions fix most of the overstatement, but several central concerns depend on experiments whose outcomes are unknown.

**Addressed**
- **Headline accuracy.** The abstract will lead with the spacing evidence (0.2% of real pairs vs. 9.7% of never-met pairs within 0.5 s) and the adjacent-pair result (85.5% vs. 58.2% for right of way). The 90%+ figure will appear only beside the 88.4% never-met baseline, and the 12 m result moves into Table 2. With log-loss and Brier scores and an analysis using predicted paths, this resolves most of my first concern. The empirical part is the paper's main strength.
- **Framing of hour 2.** It will be presented as a temporal consistency check, with the persistence tie (25/27 each) in the abstract and Table 5. The authors also acknowledge that the criteria do not validate the head start.
- **Reporting of the counterfactual.** The recalibrated result (4.2 s) will appear beside the unrecalibrated one (8.1 s) and arrival order (0.8 s). "Only the rule changed" will be corrected.
- **Reproducibility.** Code, parameters and the encounter table will be deposited publicly.

**Partly addressed**
- **Gridlock.** The pooled Wilson intervals (44–84% vs. 6–39%) support the direction of the effect. As the authors note, they ignore dependence between runs that share clips and seeds. Softer claims and more seeds are the right response.
- **Baseline fairness.** Performance-versus-evaluations curves and less ranking language will help. SUMO's small gain from 26 to 27 criteria suggests slow improvement but does not show convergence. The structural inspection rounds given only to the authors' model remain an asymmetry.
- **Discriminating power of hour 2.** The authors correctly note that, without flows, their model meets 25 of 27 criteria, against 19 for SUMOext and 17 for the planar model. This separates the simulators, but it does not show predictive skill beyond repeating hour 1.

**Still open**
1. **Predictive validity.** There is no blind or second-site evidence. The authors call the 15:30–17:30 test the right next step but have no results. This limits the main claim for the simulator.
2. **Size and cause of the strict-priority effect.** The contribution of override (iii) is unmeasured. The variants with a decoupled critical gap and with left turners held behind the stop line are only planned. These could change the magnitude substantially, and the hold-back variant could also change the conclusion for through traffic.
3. **Behavioral fidelity.** The authors accept that sharp yielding braking is too frequent (9.4% vs. 3.3%) and that the emergent rule differs from the input rule. The counterfactual therefore compares two implemented rules, not observed behavior with the law. Stating this is honest, but it narrows the contribution, and no fix has been demonstrated.
4. **Complexity and measurement.** The reduced model, the sensitivity to the 93 hand-set constants and the positional audit are still to come. In reply to Reviewer 3, the authors accept that a 1–2 m bias could account for a substantial part of the 0.69 s head start. They reasonably argue that the strict-priority contrast is less exposed, since standing is 0.4 s at β0 = 0 against 7.8 s under strict priority.

The other reviewers raised largely the same issues. The reply on the LVL–HDT difference is useful, but its explanation is untested. It also means the 0.69 s head start should be treated as specific to LVL.

Overall, the revised paper would be more accurate and better calibrated, with a valuable dataset and a well-designed never-met control. The simulation and policy conclusions, which make up much of the paper, still lack sufficient support. A frozen-model test on the peak recording, the override (iii) ablation and a softer strict-priority variant would be the most persuasive additions. I still lean slightly towards rejection, but would not object if my co-reviewers find the empirical contribution sufficient on its own. <EOS>
