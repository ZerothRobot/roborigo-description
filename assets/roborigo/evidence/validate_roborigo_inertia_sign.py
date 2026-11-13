from pathlib import Path
import json,struct,xml.etree.ElementTree as ET
import numpy as np
pkg=Path(__file__).resolve().parents[1]
cad=json.loads((pkg/'evidence/cad_mass_properties.json').read_text(encoding='utf-8'))['links']
old={e.get('name'):e for e in ET.parse(pkg/'evidence/reference_nqj18_R3.urdf').getroot().findall('link')}
keys=['ixx','ixy','ixz','iyy','iyz','izz']
def matrix(d):return np.array([[d['ixx'],d['ixy'],d['ixz']],[d['ixy'],d['iyy'],d['iyz']],[d['ixz'],d['iyz'],d['izz']]])
report=[]
for n in ['link_2','link_8','link_15','link_20','link_5','link_11']:
    b=(pkg/'meshes'/f'{n}.STL').read_bytes()
    data=np.array([x[:12] for x in struct.iter_unpack('<12fH',b[84:])])[:,3:].reshape(-1,3,3)
    a,bb,c=data[:,0],data[:,1],data[:,2]
    vol=np.einsum('ij,ij->i',a,np.cross(bb,c))/6
    s=a+bb+c
    totalvol=vol.sum();com=np.einsum('i,ij->j',vol,s)/(4*totalvol)
    q=np.einsum('i,ij,ik->jk',vol,s,s)
    for v in (a,bb,c):q+=np.einsum('i,ij,ik->jk',vol,v,v)
    q/=20
    ine=np.eye(3)*np.trace(q)-q-totalvol*(np.eye(3)*np.dot(com,com)-np.outer(com,com))
    ine*=cad[n]['mass_kg']/totalvol
    truth=matrix(cad[n]['inertia_about_com_kg_m2'])
    reference=matrix({k:float(old[cad[n]['semantic_link']].find('inertial/inertia').get(k)) for k in keys})
    currenterr=float(np.linalg.norm(ine-truth)/np.linalg.norm(ine))
    olderr=float(np.linalg.norm(ine-reference)/np.linalg.norm(ine))
    comerr=float(np.max(np.abs(com-cad[n]['center_of_mass_m'])))
    assert currenterr<.01 and comerr<1e-4,(n,currenterr,comerr)
    report.append({'raw_link':n,'volume_m3':float(totalvol),'mesh_inertia_kg_m2':ine.tolist(),'current_relative_error':currenterr,'reference_relative_error':olderr,'mesh_cad_com_error_m':comerr})
result={'status':'PASS','method':'Independent signed-tetrahedron volume integration of six single-component CAD meshes. No SolidWorks inertia API values used in integration; density scaled to known component mass. Tensor offdiagonals = minus integral x*y dm.', 'results':report,'finding':'Previous R3 used opposite signs on nonzero offdiagonal terms. Current conversion agrees with direct geometric integration.'}
(pkg/'evidence/validation_inertia_sign_geometry.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
