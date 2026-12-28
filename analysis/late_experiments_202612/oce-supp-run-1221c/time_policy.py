"""Single source of per-deployment limits. Same for practice, held-out and replay."""
HZ=50
SECONDS={'system':150,'valve':150,'repeat':240,'stairs':180,'panel':90,'sound':90}
def limits(task):
    s=SECONDS[task]
    return {'sim_s':s,'steps':s*HZ,'wall_s':3*s+60,'cpu_s':2*s}

