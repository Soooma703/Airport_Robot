import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2_ws/src/triorb_sim_bridge/triorb_sim_bridge"))
import routes as R, tow_planner as T
d=(R.HOME[0],R.HOME[1]-0.875,math.pi/2); loaded=False; tot={1:0,-1:0}
for i,s in enumerate(R.STEPS):
    if s[0]=="tow": p=T.plan_tow(d,s[1])
    elif s[0] in("dock","place"): p=T.plan_back(d,R.spot_pose(s[1]))
    else:
        loaded = True if s[0]=="lift" else False if s[0]=="lower" else loaded; continue
    d=p.train(len(p.s)-1)[1]; tot[p.dir]+=p.length
    print(i,s[0],"loaded" if loaded else "empty","len %.2f"%p.length,"end (%.3f,%.3f,%.1f)"%(d[0],d[1],math.degrees(d[2])))
print(tot)
