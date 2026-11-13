"""根据当前 CAD 数据构建 roborigo，并沿用已核验的关节配置。"""
import ast, collections, copy, csv, hashlib, json, math, shutil, struct
import xml.etree.ElementTree as ET
from pathlib import Path

TMP = Path(r'C:\Users\joyin\AppData\Local\Temp')
ROOT = Path(r'D:\nqj\设置指南编辑器嵌入式教程\docs\robot\乐享\Zero1-edu02')
ROBOT = ROOT.parents[1]
PKG = ROOT / 'output/roborigo'
RAW = ROOT / 'output/edu3_nqj19/edu3_nqj07.SLDASM/urdf/edu3_nqj07.SLDASM.urdf'
REF = ROBOT / 'work/student_nqj18_execution_contract'
OLD = REF / 'build/urdf/edu3_nqj18_execution_contract.urdf'
KEYS = ('ixx','ixy','ixz','iyy','iyz','izz')
def read(p): return json.loads(p.read_text(encoding='utf-8-sig'))
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p, x): p.write_text(json.dumps(x, ensure_ascii=False, indent=2), encoding='utf-8')
def fmt(v): return format(v, '.16g')
def vec(v): return ' '.join(map(fmt, v))
def T(a): return list(map(list, zip(*a)))
def mm(a,b): return [[sum(x*y for x,y in zip(r,c)) for c in zip(*b)] for r in a]
def mv(a,b): return [sum(x*y for x,y in zip(r,b)) for r in a]
def add(a,b): return [x+y for x,y in zip(a,b)]
def sub(a,b): return [x-y for x,y in zip(a,b)]
def flat(a): return [x for r in a for x in r]
def rot(t):
    assert abs(t[12]-1)<1e-9
    return T([t[0:3],t[3:6],t[6:9]])
def tensor(a): return [[a[3*i+j]*(1 if i==j else -1) for j in range(3)] for i in range(3)]
def rotate(r,i): return mm(mm(r,i),T(r))
def six(a): return [a[0][0],a[0][1],a[0][2],a[1][1],a[1][2],a[2][2]]
def mat(v):
    a,b,c,d,e,f=v
    return [[a,b,c],[b,d,e],[c,e,f]]
def pd(i):
    a,b,c,d,e,f=six(i)
    return a>0 and a*d-b*b>0 and a*d*f+2*b*c*e-a*e*e-d*c*c-f*b*b>0
def norm(i): return math.sqrt(sum(v*v for v in flat(i)))
def rel(a,b): return norm([[a[i][j]-b[i][j] for j in range(3)] for i in range(3)])/max(norm(a),norm(b))
def aggregate(pieces):
    m=sum(x[0] for x in pieces)
    c=[sum(p[0]*p[1][k] for p in pieces)/m for k in range(3)]
    i=[[0.0]*3 for _ in range(3)]
    for mass,com,ine in pieces:
        r=sub(com,c);r2=sum(x*x for x in r)
        for a in range(3):
            for b in range(3): i[a][b]+=ine[a][b]+mass*((r2 if a==b else 0)-r[a]*r[b])
    return m,c,i
def xmlwrite(root, path):
    ET.indent(root,space='  ')
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)

assert sha(OLD)==read(REF/'build/manifest.json')['urdf']['sha256']
constants={}
for node in ast.parse((REF/'build_contract.py').read_text(encoding='utf-8')).body:
    if isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name) and node.targets[0].id in ('LINK_MAP','JOINT_MAP'):
        constants[node.targets[0].id]=ast.literal_eval(node.value)
LM,JM=constants['LINK_MAP'],constants['JOINT_MAP']
cad=read(PKG/'evidence/sw_corrected_groups.json')
assert len(cad['Groups'])==len(cad['Meshes'])==22 and not cad['Errors'] and cad['Whole']
assert cad['SHA256Before']==cad['SHA256After']==sha(ROOT/'edu3_nqj07.SLDASM').upper()
source=read(TMP/'edu3_nqj19_inertial_source.json')
frame_data=read(TMP/'edu3_nqj19_frames.json')
assert source['AssemblySHA256Before']==frame_data['SHA256Before']==cad['SHA256Before']
frames={x['Name']:x['Transform'] for x in frame_data['Frames']['CoordinateSystems']}
placements={x['Name']:x['Transform'] for x in frame_data['Frames']['Components']}
inventory={x['Name']:x for x in source['Inventory'] if not x['Suppressed']}
rows=read(PKG/'evidence/source_csv_corrected_groups.json')
rowmap={r['Link Name']:r for r in rows}
groups={g['Link']:g['Properties'] for g in cad['Groups']}
oldroot=ET.parse(OLD).getroot()
oldlinks={x.get('name'):x for x in oldroot.findall('link')}
oldjoints={x.get('name'):x for x in oldroot.findall('joint')}
new=ET.parse(RAW).getroot()
new.set('name','roborigo')
rawjoints={x.get('name'):copy.deepcopy(x) for x in new.findall('joint')}
rawlinks={x.get('name'):copy.deepcopy(x) for x in new.findall('link')}
R0=rot(frames['Origin_global'])
def in_export_axes(world): return mv(T(R0),world)
def cspos(raw): return in_export_axes(frames[rowmap[raw]['Coordinate System']][9:12])

# Reconstruct the prior pelvis base frame from three unchanged physical pivots.
anchors=[]
for jn in ('joint_3','joint_9','joint_13'):
    child=rawjoints[jn].find('child').get('link')
    oldpos=list(map(float,oldjoints[JM[jn]].find('origin').get('xyz').split()))
    anchors.append(sub(cspos(child),oldpos))
offset=anchors[0]
assert max(abs(a[k]-offset[k]) for a in anchors for k in range(3))<1e-9, anchors
poses={name:(offset if name=='base_link' else cspos(name)) for name in LM}
used=[n for r in rows for n in r['SW Components'].split(';')]
assert len(used)==83 and len(set(used))==83 and set(used)==set(inventory)
assert set(('万向节卡扣^edu3_nqj07-4','万向节卡扣^edu3_nqj07-5'))<=set(rowmap['link_4']['SW Components'].split(';'))

# Independent part-by-part aggregation, separate from direct assembly selection.
def part_group(names):
    p=[]
    for n in names:
        prop=inventory[n]['Properties'];t=placements[n]
        p.append((prop['MassKg'],add(mv(rot(t),prop['COM']),t[9:12]),rotate(rot(t),tensor(prop['Inertia']))))
    return aggregate(p)

truth={};checks=[];comparison=[]
for raw,semantic in LM.items():
    p=groups[raw]
    assert p['Recalculated'] and not any(p[k] for k in ('OverrideMass','OverrideCOM','OverrideInertia'))
    names=rowmap[raw]['SW Components'].split(';')
    m,c,i=part_group(names)
    direct_i=tensor(p['Inertia'])
    result={'raw_link':raw,'semantic_link':semantic,'component_count':len(names),
            'mass_relative_error':abs(m-p['MassKg'])/m,
            'com_max_error_m':max(map(abs,sub(c,p['COM']))),
            'inertia_relative_error':rel(i,direct_i)}
    assert result['mass_relative_error']<1e-4 and result['com_max_error_m']<1e-5 and result['inertia_relative_error']<1e-4,result
    checks.append(result)
    cs=frames[rowmap[raw]['Coordinate System']]
    rotation=rot(cs)
    center=mv(T(rotation),sub(p['COM'],cs[9:12]))
    if raw=='base_link': center=sub(center,offset)
    inertia=rotate(T(rotation),direct_i)
    trace=sum(inertia[k][k] for k in range(3))
    assert pd(inertia) and pd([[(trace/2 if a==b else 0)-inertia[a][b] for b in range(3)] for a in range(3)])
    truth[raw]={'semantic_link':semantic,'mass_kg':p['MassKg'],'center_of_mass_m':center,
                'inertia_about_com_kg_m2':dict(zip(KEYS,six(inertia))),'components':names}
    oi=oldlinks[semantic].find('inertial');oldm=float(oi.find('mass').get('value'))
    comparison.append({'link':semantic,'old_mass_kg':oldm,'new_mass_kg':p['MassKg'],
                       'mass_change_g':1000*(p['MassKg']-oldm),
                       'inertia_change_relative':rel(mat([float(oi.find('inertia').get(k)) for k in KEYS]),inertia)})

for link in new.findall('link'):
    raw=link.get('name');link.set('name',LM[raw]);p=truth[raw]
    ine=link.find('inertial')
    ine.find('origin').attrib.update(xyz=vec(p['center_of_mass_m']),rpy='0 0 0')
    ine.find('mass').set('value',fmt(p['mass_kg']))
    ine.find('inertia').attrib.clear()
    ine.find('inertia').attrib.update({k:fmt(v) for k,v in p['inertia_about_com_kg_m2'].items()})
    for kind in ('visual','collision'):
        geom=link.find(kind)
        geom.find('origin').attrib.update(xyz='0 0 0',rpy='0 0 0')
        geom.find('geometry/mesh').attrib={'filename':f'../meshes/{raw}.STL'}
    material=link.find('visual/material')
    if material is not None: material.set('name',LM[raw]+'_material')

joint_changes=[]
for j in new.findall('joint'):
    raw=j.get('name');semantic=JM[raw];old=oldjoints[semantic]
    parent=j.find('parent').get('link');child=j.find('child').get('link')
    assert old.find('parent').get('link')==LM[parent] and old.find('child').get('link')==LM[child]
    # Every extracted coordinate system has the same orientation (Z up, X forward).
    assert max(map(abs,sub(flat(rot(frames[rowmap[child]['Coordinate System']])),flat(R0))))<1e-9
    j.set('name',semantic);j.find('parent').set('link',LM[parent]);j.find('child').set('link',LM[child])
    origin=sub(poses[child],poses[parent])
    j.find('origin').attrib.update(xyz=vec(origin),rpy='0 0 0')
    oldaxis=old.find('axis').get('xyz');rawaxis=j.find('axis').get('xyz')
    j.find('axis').set('xyz',oldaxis)
    for tag in ('limit','dynamics'):
        e=j.find(tag)
        if e is not None: j.remove(e)
        j.append(copy.deepcopy(old.find(tag)))
    if raw in ('joint_2','joint_8'):
        knee=oldjoints['left_knee_joint' if raw=='joint_2' else 'right_knee_joint']
        for key in ('effort','velocity'): j.find('limit').set(key,knee.find('limit').get(key))
        j.find('dynamics').attrib=dict(knee.find('dynamics').attrib)
    joint_changes.append({'joint':semantic,'raw_joint':raw,'raw_axis':rawaxis,'corrected_axis':oldaxis,
                          'axis_changed':max(map(abs,sub(list(map(float,rawaxis.split())),list(map(float,oldaxis.split())))))>1e-6,
                          'origin_delta_from_reference_m':sub(origin,list(map(float,old.find('origin').get('xyz').split()))),
                          'limit':dict(j.find('limit').attrib),'dynamics':dict(j.find('dynamics').attrib)})
assert sum(x['axis_changed'] for x in joint_changes)==5

# The old reference base frame is recovered by translation only; all other meshes stay CAD-local.
base_backup=PKG/'evidence/cad_base_link_origin_global.STL'
if not base_backup.exists(): shutil.copy2(PKG/'meshes/base_link.STL',base_backup)
b=bytearray(base_backup.read_bytes());count=struct.unpack_from('<I',b,80)[0]
assert len(b)==84+count*50
for k in range(count):
    for v in range(3):
        pos=84+k*50+12+v*12
        point=struct.unpack_from('<3f',b,pos)
        struct.pack_into('<3f',b,pos,*sub(point,offset))
(PKG/'meshes/base_link.STL').write_bytes(b)
out=PKG/'urdf/roborigo.urdf'
xmlwrite(new,out)

# Round-trip XML + hierarchy, mesh structure, physical inertia, independent assembly sum.
parsed=ET.parse(out).getroot()
links={x.get('name'):x for x in parsed.findall('link')}
joints=parsed.findall('joint');assert len(links)==22 and len(joints)==21
seen={'base_link'};remaining=list(joints)
while remaining:
    ready=[j for j in remaining if j.find('parent').get('link') in seen]
    assert ready,'Disconnected/cyclic graph'
    for j in ready:
        ch=j.find('child').get('link');assert ch not in seen and ch in links
        seen.add(ch);remaining.remove(j)
        limit=j.find('limit');assert float(limit.get('lower'))<float(limit.get('upper'))
        assert float(limit.get('effort'))>0 and float(limit.get('velocity'))>0
        assert abs(sum(float(x)**2 for x in j.find('axis').get('xyz').split())-1)<1e-10
assert len(seen)==22
mesh_checks=[]
for mesh in sorted((PKG/'meshes').glob('*.STL')):
    d=mesh.read_bytes();n=struct.unpack_from('<I',d,80)[0];assert n>0 and len(d)==84+n*50
    lo=[math.inf]*3;hi=[-math.inf]*3
    for rec in struct.iter_unpack('<12fH',d[84:]):
        assert all(math.isfinite(x) for x in rec[:12])
        for v in range(3):
            for k in range(3): lo[k]=min(lo[k],rec[3+v*3+k]);hi[k]=max(hi[k],rec[3+v*3+k])
    assert max(sub(hi,lo))<1 and max(sub(hi,lo))>0.001
    mesh_checks.append({'file':mesh.name,'triangles':n,'bounds_min_m':lo,'bounds_max_m':hi,'sha256':sha(mesh)})
for m in parsed.findall('.//mesh'): assert (out.parent/m.get('filename')).is_file()
pieces=[]
for raw,p in truth.items():
    pieces.append((p['mass_kg'],add(p['center_of_mass_m'],sub(poses[raw],offset)),mat([p['inertia_about_com_kg_m2'][k] for k in KEYS])))
total,com,ine=aggregate(pieces)
whole=cad['Whole'];cadcom=sub(in_export_axes(whole['COM']),offset);cadi=rotate(T(R0),tensor(whole['Inertia']))
wholecheck={'mass_kg':total,'cad_mass_kg':whole['MassKg'],'mass_error_kg':total-whole['MassKg'],
            'com_m':com,'cad_com_m':cadcom,'com_max_error_m':max(map(abs,sub(com,cadcom))),
            'inertia_kg_m2':ine,'cad_inertia_kg_m2':cadi,'inertia_relative_error':rel(ine,cadi)}
assert abs(wholecheck['mass_error_kg'])/total<1e-5 and wholecheck['com_max_error_m']<1e-6 and wholecheck['inertia_relative_error']<1e-5,wholecheck
write(PKG/'evidence/cad_mass_properties.json',{'source_cad':str(ROOT/'edu3_nqj07.SLDASM'),'links':truth})
write(PKG/'evidence/validation_static.json',{'status':'PASS','links':22,'joints':21,'active_cad_components':83,'covered_components':83,'duplicate_components':0,
    'independent_part_aggregation_checks':checks,'whole_assembly_check':wholecheck,'meshes':mesh_checks,'reference_comparison':comparison,'joints':joint_changes})
write(PKG/'evidence/name_mapping.json',{'links':LM,'joints':JM})
shutil.copy2(TMP/'edu3_nqj19_inertial_source.json',PKG/'evidence/cad_component_properties.json')
shutil.copy2(TMP/'edu3_nqj19_frames.json',PKG/'evidence/cad_coordinate_frames.json')
shutil.copy2(OLD,PKG/'evidence/reference_nqj18_R3.urdf')
shutil.copy2(REF/'build/manifest.json',PKG/'evidence/reference_nqj18_R3_manifest.json')
shutil.copy2(__file__,PKG/'evidence/build_roborigo_urdf.py')
shutil.copy2(TMP/'build_edu3_corrected_cad.ps1',PKG/'evidence/extract_current_cad.ps1')

with (PKG/'joint_mapping.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['SW joint','URDF joint','axis','lower rad','upper rad','effort Nm','velocity rad/s','damping','friction'])
    for j in joint_changes: w.writerow([j['raw_joint'],j['joint'],j['corrected_axis'],*[j['limit'][k] for k in ('lower','upper','effort','velocity')],j['dynamics']['damping'],j['dynamics']['friction']])
manifest={'robot':'roborigo','date':'2026-11-07','status':'STATIC_PASS_ENGINE_CHECK_PENDING',
          'source_assembly':str(ROOT/'edu3_nqj07.SLDASM'),'source_assembly_sha256':sha(ROOT/'edu3_nqj07.SLDASM'),
          'raw_export_sha256':sha(RAW),'reference_urdf_sha256':sha(OLD),'reference_version':'student_nqj18_execution_contract R3_20260806',
          'urdf':'urdf/roborigo.urdf','urdf_sha256':sha(out),'mass_kg':total,
          'base_frame_translation_from_raw_export_m':offset,'base_frame_recovery_anchor_offsets_m':anchors,
          'hip_roll_update':{'joints':['left_thigh_roll_joint','right_thigh_roll_joint'],'effort_Nm':25,'dynamics_source':'same 25 Nm knee motor reference; not newly identified'},
          'meshes':mesh_checks,
          'scope':'CAD-consistent rigid-link model. Previous verified semantic names, axes and ROM retained; fresh current CAD mass/COM/inertia and meshes. URDF effort uses previous physical 10/25 Nm convention, not training-only 20/50 scaling. Differential ankle motor coupling remains a separate runtime responsibility.'}
write(PKG/'manifest.json',manifest)
print(json.dumps({'urdf':str(out),'mass_kg':total,'whole_check':wholecheck,'changes':[(x['link'],x['mass_change_g']) for x in comparison if abs(x['mass_change_g'])>0.01]},ensure_ascii=False,indent=2))
