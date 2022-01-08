"""python plot.py step.csv"""
import csv
import sys

import matplotlib.pyplot as plt

path = sys.argv[1]
with open(path) as f:
    rows = [{k: int(v) for k, v in row.items()} for row in csv.DictReader(f)]
if not rows:
    sys.exit("no data in " + path)

t = [(r["ms"] - rows[0]["ms"]) / 1000 for r in rows]
fig, (speed, duty, current) = plt.subplots(3, sharex=True, figsize=(9, 7))

speed.plot(t, [r["target"] for r in rows], "--", color="gray", label="target")
speed.plot(t, [r["rpm"] for r in rows], label="measured")
speed.set_ylabel("RPM")
speed.legend()
duty.plot(t, [r["duty"] / 10 for r in rows])
duty.set_ylabel("Duty (%)")
current.plot(t, [r["ma"] for r in rows])
current.set_ylabel("Current (mA)")
current.set_xlabel("Time (s)")

for a, b, r in zip(rows, rows[1:], t[1:]):
    if b["fault"] and not a["fault"]:
        for ax in (speed, duty, current):
            ax.axvline(r, color="red")
        speed.set_title("fault %d at %.2f s" % (b["fault"], r))

for ax in (speed, duty, current):
    ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(path.rsplit(".", 1)[0] + ".png", dpi=150)
plt.show()
