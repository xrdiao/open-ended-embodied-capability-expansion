"""Create two vector panels for pdfLaTeX from the supplied height records."""
from pathlib import Path
import json
P=Path(__file__).resolve().parent
traces=json.loads((P/'heights.json').read_text())
s=[r'\setlength{\unitlength}{1pt}\begin{picture}(436,149)']
def at(x,y,obj):s.append(r'\put(%.2f,%.2f){%s}'%(x,y,obj))
def txt(x,y,label,anchor='l'):at(x,y,r'\makebox(0,0)['+anchor+r']{\scriptsize\sffamily '+label+'}')
def stroke(points,rgb,w=1,dash=''):
 path=' '.join('%.2f %.2f %s'%(x*72/72.27,y*72/72.27,'l' if i else 'm') for i,(x,y) in enumerate(points))
 at(0,0,r'\pdfliteral{q '+rgb+' RG '+str(w)+' w '+dash+' '+path+' S Q}')
teal='0 .40 .37';rust='.78 .265 .105';grey='.80 .84 .86'
txt(2,143,'Pelvis height (m)')
for col,t in enumerate(['a','b']):
 left=22+220*col
 txt(left,127,['A    Reference tracking','B    History feedback'][col])
 for h in [0,.4,.8]:
  y=30+100*h
  stroke([(left,y),(left+184,y)],grey,.45)
  txt(left-5,y,'%.1f'%h,'r')
 for sec in range(0,9,2):
  x=left+sec*23
  stroke([(x,30),(x,27)],grey,.6)
  txt(x,20,str(sec),'c')
 for i in '01':
  if t+i not in traces:continue
  tr=traces[t+i]
  for key,color in [('release',rust),('switch',teal)]:
   stroke([(left+x*23,30+h*100) for x,h in zip(tr['t'],tr[key])],color,1.2 if i=='0' else .85,'[3 2] 0 d' if i=='1' else '')
txt(218,6,'Seconds since handoff decision','c')
for x,color,name in [(137,teal,'Switch to balance'),(266,rust,'Stop transmitting')]:
 stroke([(x,143),(x+14,143)],color,1.8)
 txt(x+19,143,name)
s.append(r'\end{picture}')
(P/'height_plot.tex').write_text('\n'.join(s)+'\n')
