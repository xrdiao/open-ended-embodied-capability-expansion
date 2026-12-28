"""Synthetic, minimal IFC4 exchange files. Analytic coordinates are generated first.
World units are metres. IFC origin and XY orientation agree with the Go2 map."""
import random,uuid,json,math,hashlib
from pathlib import Path
import ifcopenshell as f
from ifcopenshell.util.placement import get_local_placement
from ifcopenshell.util.unit import calculate_unit_scale
import ifcopenshell.validate as check
randomizer=random.Random(9876221)
def guid():return f.guid.compress(uuid.UUID(int=randomizer.getrandbits(128)).hex)
def code(prefix):return prefix+'-'+''.join(randomizer.sample('ABCDEFGHJKMNPQRSTUVXYZ23456789',5))
def make(i):
 rng=randomizer
 file=f.file(schema='IFC4')
 E=file.create_entity
 scale=1. if i in [-1,0,3,5,6] else 1000.
 def ax(x,y,a):
  pos=E('IfcCartesianPoint',Coordinates=(float(scale*x),float(scale*y),0.))
  rot=E('IfcDirection',DirectionRatios=(math.cos(a),math.sin(a),0.))
  return E('IfcAxis2Placement3D',Location=pos,RefDirection=rot,Axis=E('IfcDirection',DirectionRatios=(0.,0.,1.)))
 u=E('IfcSIUnit',UnitType='LENGTHUNIT',Name='METRE',Prefix=None if scale==1 else 'MILLI')
 units=E('IfcUnitAssignment',Units=[u])
 ctx=E('IfcGeometricRepresentationContext',ContextType='Model',CoordinateSpaceDimension=3,Precision=1.e-6,WorldCoordinateSystem=ax(0.,0.,0.))
 project=E('IfcProject',GlobalId=guid(),Name='Supply',RepresentationContexts=[ctx],UnitsInContext=units)
 a=b=t=0.
 parent=None
 # Local, rotated coordinate systems of successive rooms/assemblies.
 for j in range([1,2,2,3,2,1,3,2,1][i+1]):
  x,y,ang=rng.uniform(-3,3),rng.uniform(-2,2),math.radians(rng.choice([35,67,-24,147,90,-103]))
  parent=E('IfcLocalPlacement',PlacementRelTo=parent,RelativePlacement=ax(x,y,ang))
  a,b,t=a+x*math.cos(t)-y*math.sin(t),b+x*math.sin(t)+y*math.cos(t),t+ang
 def position(x,y):
  dx,dy=x-a,y-b
  return E('IfcLocalPlacement',PlacementRelTo=parent,RelativePlacement=ax(dx*math.cos(t)+dy*math.sin(t),dy*math.cos(t)-dx*math.sin(t),0.))
 data=[]
 for side in ([1,-1] if i in [-1,1,2,4,7] else [-1,1]):
  sys=code('LOOP');pt=code('P');vt=code('V')
  system=E('IfcDistributionSystem',GlobalId=guid(),Name=sys,PredefinedType='CHILLEDWATER')
  pump=E('IfcPump',GlobalId=guid(),Name='Circulator',Tag=pt,ObjectPlacement=position(6.45,.88*side),PredefinedType='CIRCULATOR')
  valve=E('IfcValve',GlobalId=guid(),Name='Isolation',Tag=vt,ObjectPlacement=position(7.18,-.57*side),PredefinedType='ISOLATING')
  E('IfcRelAssignsToGroup',GlobalId=guid(),RelatingGroup=system,RelatedObjects=rng.sample([pump,valve],2))
  data.append(dict(scene=i,system=sys,valve=vt,tag=pt,x=6.45,y=.88*side,side=side))
 # Fix headers for reproducibility. Include no file index or labels.
 file.header.file_name.name='plant.ifc'
 file.header.file_name.time_stamp='2026-01-01T00:00:00'
 file.header.file_name.author=('Fixture',)
 file.header.file_name.organization=('Fixture',)
 out=Path('public/new')/('public.ifc' if i<0 else str(i)+'.ifc')
 file.header.file_name.preprocessor_version='IFC4'
 file.header.file_name.originating_system='Plant'
 file.write(str(out))
 assert 'ifcopenshell' not in out.read_text().lower()
 parsed=f.open(str(out))
 logger=check.json_logger()
 check.validate(parsed,logger)
 assert not logger.statements,str(logger.statements)[:600]
 for d in data:
  pp,=[v for v in parsed.by_type('IfcPump') if v.Tag==d['tag']]
  q=get_local_placement(pp.ObjectPlacement)[:2,3]*calculate_unit_scale(parsed)
  assert math.hypot(d['x']-q[0],d['y']-q[1])<1e-6
  group,=[g for g in parsed.by_type('IfcRelAssignsToGroup') if g.RelatingGroup.Name==d['system']]
  assert pp in group.RelatedObjects and any(v.Tag==d['valve'] for v in group.RelatedObjects if v.is_a('IfcValve'))
 rng.shuffle(data)
 return data

rows=[json.loads(Path('checks/sample.json').read_text())]
rows[0]['file']='public/plant.ifc'
for i,s in [(0,1),(1,-1),(2,1)]:
 a=next(x for x in make(i) if x['side']==s);a['file']=f'public/new/{i}.ifc';rows.append(a)
assert not {x['tag'] for x in rows}&{x['tag'] for x in json.loads(Path('private/ifc/keys.json').read_text())}
Path('public/new/pumps.json').write_text(json.dumps(rows))
