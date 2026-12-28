"""Compare browser and reported MATLAB summaries. Run from the project root."""
import csv
from statistics import mean

def read(path):
    with open(path, encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))

browser = read("docs/sweep.csv")
summary = read("validation/simulink_summary.csv")
assert len(summary) == 12 and len(browser) == 36
diff = []
for row in summary:
    group = [r for r in browser if r["Controller"] == row["Controller"]
             and float(r["Scale"]) == float(row["Scale"])]
    assert len(group) == 3 and {r["Axis"] for r in group} == {"roll","pitch","yaw"}
    for key in ["HoverMAE_pct","FullMAE_pct"]:
        diff.append(abs(mean(float(r[key]) for r in group) - float(row[key])))
print("Largest absolute difference across 24 means (percentage points):",max(diff))
assert max(diff) < 0.001
for row in read("validation/simulink_175.csv"):
    hit, = [r for r in browser if all(r[k] == row[k] for k in ("Controller","Scale","Axis"))]
    for field in ("HoverMAE_pct","FullMAE_pct","Penalty_pp","HoverRate","FullRate","HoverSat_s","FullSat_s"):
        assert abs(float(hit[field])-float(row[field])) < 0.001, (field, row)
print("Largest maneuver axis checks passed.")
