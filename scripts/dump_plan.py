"""Write usd/plan_colliders.json: 2D footprints of the static colliders (walls, columns, equipment)
and the initial cart poses, read from the exported USD.  scripts/plot_flow.py draws the plan
view from it.  Run with Isaac Sim's Python:  C:\\isaacsim\\python.bat scripts\\dump_plan.py
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import check_routes as CR  # noqa: E402  (starts Kit when pxr is not importable)

obs, carts = CR.static_obstacles(os.path.join(ROOT, "usd", "airport_cargo_warehouse.usd"))
out = os.path.join(ROOT, "usd", "plan_colliders.json")
with open(out, "w") as f:
    json.dump({"colliders": [{"path": p, "poly": [[round(float(x), 3), round(float(y), 3)] for x, y in poly]} for p, poly in obs],
               "carts": carts}, f)
print(f"wrote {out}: {len(obs)} colliders, {len(carts)} carts")
sys.stdout.flush()
os._exit(0)
