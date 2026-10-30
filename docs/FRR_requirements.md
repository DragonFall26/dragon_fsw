# DRAGON Flight Readiness Review: Test Requirements

**Owner:** Joshua Davis
**Code version under test:** V2 (`cde6715`) <!-- update if you flash something newer -->
**Campaign date:** ____

Method key: **T** = Test, **A** = Analysis, **I** = Inspection, **D** = Demonstration
Result key: **Pass / Fail / Partial / Not tested**

---

## 1. Test plan (fill in before testing)

| ID | Requirement ("The node shall...") | Source | Method | Procedure | Pass criterion |
|---|---|---|---|---|---|
| FRR-01 | | Professor FRR #1 | I | | |
| FRR-02 | | Professor FRR #2 | T | | |
| FRR-03 | | Professor FRR #3 | T | | |
| FRR-04 | | Professor FRR #4 | T | | |
| FRR-05 | | Professor FRR #5 | D | | |
| FRR-06 | | Professor FRR #6 | T | | |
| FRR-07 | | Professor FRR #7 | I | | |

### Questions to answer while writing each row

- **FRR-01 Mass and inspection:** What is the mass limit, and with which parts installed? What counts as "loose" or "interference"?
- **FRR-02 Fin actuation:** What is the "full range" in degrees? How many cycles is "repeatedly"? What delay is "excessive", and how will you measure it?
- **FRR-03 IMU orientation:** Which angles will you rotate to? What tolerance in degrees? How do you confirm the *sign* and not just the size?
- **FRR-04 GPS walk:** How long is the route, and how do you know the true path? What position error is acceptable? What counts as a dropout (missed updates in a row)?
- **FRR-05 Integrated navigation:** What does the code actually output for heading and target-relative position? If it doesn't output these, say so here.
- **FRR-06 Simulated mission:** How do you feed fake flight inputs to V2? Which states must it reach? Which actuator commands do you check at each state?
- **FRR-07 Final review:** What battery voltage is the minimum? Which log fields must be present? What counts as an "unexplained fault"?

---

## 2. Results (fill in during testing)

| ID | Measured | Result | Run ID | Ran by | Notes |
|---|---|---|---|---|---|
| FRR-01 | | | | | |
| FRR-02 | | | | | |
| FRR-03 | | | | | |
| FRR-04 | | | | | |
| FRR-05 | | | | | |
| FRR-06 | | | | | |
| FRR-07 | | | | | |

**Summary:** __ pass, __ fail, __ partial, __ not tested

---

## 3. Open issues found

| # | What happened | Requirement | Next step | Status |
|---|---|---|---|---|
| 1 | | | | |
