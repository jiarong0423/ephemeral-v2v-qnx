# Related work and sources of the simulated human driver

**Status in one line.** Row 7 of the first-screen table pits our give-way rule against one *simulated* human driver. That driver is an assumption informed by the publications below. It is not calibrated, not fitted to any dataset, and not validated on narrow alleys; no trajectory data entered the simulator.

## How the simulated driver is built

The simulator's human driver has 16 parameters (`M-1` to `M-16`) in three profiles (cautious, typical, aggressive). Of the 16, 8 have a direct source in the list below, 6 are derived from sources (for example an extrapolation from higher speeds to our crawl speed), and 2 are our own assumptions. The parameter file named in the C comments (`evidence/j21b/human_profiles.json`) is not part of this redacted public tree, so a reader cannot rebuild the parameter table from this repository alone; the sources below are what the parameters were drawn from.

## What the sources say, and how far we lean on them

- *People take turns at a gap this narrow.* Quante, Gimm and Schießl [1] analysed 209 encounters at a 4.20 m two-sided road narrowing in Braunschweig. The authors describe passing side by side as difficult there, and the direction of travel, more than arrival order, decided who went first. We use this as a qualitative check that "one car waits" is a plausible human outcome, not as a fit.
- *Whether a person yields depends on what the other car does.* In a 40-participant driving-simulator study, Li et al. [2] report that drivers mostly went first when the oncoming vehicle stopped before the bottleneck, more often still when it also moved aside, and mostly yielded when it did not give way. Strelau et al. [3] (simulator, N = 22) and Imbsweiler's survey [4] (N = 281, stated intentions) point the same way. These are simulator and questionnaire results from Europe, not observations of Taipei alleys.
- *Side clearance grows with speed and with available width.* Budhkar and Maurya [5] fitted lateral gaps between cars in mixed traffic in India; Taragin [6] measured how far drivers shift away from objects on the shoulder; Guo et al. [7] report a field experiment on bidirectional narrow roads (we read the abstract only). None of them gives a clearance-versus-width function at our 0.3 m/s crawl, so we take the direction of the effect and treat the magnitudes as assumptions.
- *What we could not source.* We found no usable probabilities for vehicle size, time pressure or being followed, and no public low-speed dataset to calibrate against.

## Why we report it as an assumption

UN Regulation No. 157 [8] offers a "competent and careful human driver" performance model as guidance. Olleja, Markkula and Bärgman [9] applied its two driver models to real cut-in near-crashes and found that one brakes too late and the other too early. A French government methods document [10] asks that foreseeable unsafe behaviour of other road users be covered, and prefers sampled parameters to hand-picked cases. We read all three as a warning: a single human benchmark can flatter or penalise the system under test. Row 7 therefore stays labelled preliminary. Its baseline is a car that never yields on its own; in an earlier run, cars that always or randomly yield also reached 0.00 % take-overs (`docs/TECHNICAL_APPENDIX.md` section 3).

## Positioning against standards (no conformance claimed)

SAE J3216 (2020) and SAE J3186 (first edition 2023-03, https://saemobilus.sae.org/content/J3186_202303) are the cooperative-driving and maneuver-coordination documents this project points to. We have not implemented J3186 messages or tested against either document; our 138 B frames and 106 B votes are our own format. What we add is narrower: once a give-way outcome is agreed, a QNX gate (QEMU TCG is our only QNX target) refuses road entry without a live permit. ETSI collective perception addresses a different question, sharing detected objects; we neither send nor receive such messages, and it appears in our notes only as possible future work.

## References

1. Quante L., Gimm K., Schießl C. (2023). Trajectory-based traffic observation of cooperation at a road narrowing. *at - Automatisierungstechnik* 71(4): 249-258. doi:10.1515/auto-2023-0003 (open copy: https://elib.dlr.de/194714/)
2. Li Y., Lee Y. M., Madigan R., Grunwald A., Deml B., Merat N. (2025). Investigating driver responses to automated vehicles in a bottleneck scenario: the impact of lateral offset and eHMI. *Transportation Research Part F* 114: 621-632. doi:10.1016/j.trf.2025.06.016
3. Strelau N.-R., Imbsweiler J., Pöhler G., Weinreuter H., Heizmann M., Deml B. (2024). Cooperation behavior of drivers at inner city deadlock-situations. In *Cooperatively Interacting Vehicles*, Springer, pp. 545-564. doi:10.1007/978-3-031-60494-2_19
4. Imbsweiler J. (2019). *Kooperation im Straßenverkehr in innerstädtischen Pattsituationen*. Doctoral dissertation, Karlsruhe Institute of Technology. doi:10.5445/IR/1000095374
5. Budhkar A. K., Maurya A. K. (2017). Characteristics of lateral vehicular interactions in heterogeneous traffic with weak lane discipline. *Journal of Modern Transportation* 25: 74-89. doi:10.1007/s40534-017-0130-1
6. Taragin A. (1955). Driver behavior as affected by objects on highway shoulders. *Highway Research Board Proceedings* 34. https://onlinepubs.trb.org/Onlinepubs/hrbproceedings/34/34-034.pdf
7. Guo N., Wong W., Jiang R., Wong S. C. (2025). Traffic dynamics of vehicles passing each other on bidirectional undivided narrow roads. *Transportation Science* 59(6): 1214-1234. doi:10.1287/trsc.2024.0904
8. UN Regulation No. 157 (Automated Lane Keeping Systems), Amendment 1, Annex 3. https://www.marklines.com/statics/unece/pdf_202207/R157am1e_0.pdf (third-party mirror of the UNECE text)
9. Olleja P., Markkula G., Bärgman J. (2025). Validation of human benchmark models for automated driving system approval: How competent and careful are they really? *Accident Analysis & Prevention* 213: 107922. doi:10.1016/j.aap.2025.107922
10. DGITM, French Ministry of Ecological Transition (2023-02-03). Use of scenarios for the safety demonstration of automated road transport systems (methodological document). https://www.ecologie.gouv.fr/sites/default/files/documents/DGITM-Use-of-scenarios-for-safety-demonstration-2023-EN.pdf

*Reference check, 2026-12-10: references 1, 2, 3, 5, 7 and 9 were looked up by DOI at Crossref and the title, authors, year and venue match; reference 4 resolves at the KIT repository; reference 8 and the SAE page respond; references 6 and 10 were not reachable from our check and were verified only by a literature search.*
