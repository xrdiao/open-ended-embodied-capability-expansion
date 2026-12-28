from pathlib import Path
prev=Path('../z11_20261214')
g=(prev/'g1_hold.py').read_text()
g=g.replace('oce-z11-20261214','oce-z12-20261215').replace("dom={'a':191,'b':192}[tag]","dom=161+['n1','n2','s1','s2','w1','w2','p1','p2','f0','f1'].index(tag)")
g=g.replace("if tag in ('a','b'):","if True:").replace("    if case:\n     server", """    if tag[0] in 'spf':
     a+=['--ro-bind',str(R/'access'),'/opt/access','--setenv','PYTHONPATH','/opt/access/sdk:/opt/access/runtime:/opt/python/site']
    if case:
     server""")
g=g.replace("str(Z/'g1_hold.py')","str(Z/'host.py')")
c=Path('../z10_20261214/host.py').read_text()
c=c.replace('oce-z10-20261214','oce-z12-20261215').replace("dom=191+'tuvwxynm'.index(tag)","dom=0")
c=c.replace("if not (w/'run.sh').is_file()", "if (R/('frozen-'+t)).exists():return dict(error='already frozen')\n  if not (w/'run.sh').is_file()")
Path('g1_host.py').write_text(g);Path('serial.py').write_text(c)
d=(prev/'device.py').read_text().replace('oce-z11-20261214','oce-z12-20261215').replace("t in ('a','b')","t in [x+y for x in 'nswpcd' for y in '12']").replace("min(1797304800-540,float(started.read_text())+3300)","float(started.read_text())+(1800 if t[0] in 'cd' else 3300)").replace("str(Z/'g1_hold.py')","str(Z/'host.py')")
Path('device.py').write_text(d);Path('device.py').chmod(0o700)
