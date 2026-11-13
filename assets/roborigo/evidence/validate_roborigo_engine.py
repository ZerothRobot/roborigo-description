from pathlib import Path
import json,sys,copy,xml.etree.ElementTree as ET
import mujoco
import numpy as np
pkg=Path(__file__).resolve().parents[1]
urdf=pkg/'urdf/roborigo.urdf'
print('MuJoCo',mujoco.__version__,flush=True)
try:
    model=mujoco.MjModel.from_xml_path(str(urdf))
    print('DIRECT LOAD OK',model.nbody,model.njnt,model.ngeom,flush=True)
except Exception as ex:
    print('DIRECT LOAD ERROR',repr(ex),flush=True)
    raise
direct={'bodies_including_world':int(model.nbody),'joints':int(model.njnt),'geoms':int(model.ngeom),'note':'MuJoCo default fuses fixed root into world.'}
root=ET.parse(urdf).getroot()
ext=ET.SubElement(root,'mujoco')
ET.SubElement(ext,'compiler',{'fusestatic':'false','discardvisual':'true'})
assets={p.name:p.read_bytes() for p in (pkg/'meshes').glob('*.STL')}
model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets=assets)
assert model.nbody==23 and model.njnt==21 and model.ngeom==22
checks=[]
for link in root.findall('link'):
    name=link.get('name');bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name);assert bid>0,name
    ine=link.find('inertial');a=ine.find('inertia').attrib
    expected=np.array([[float(a['ixx']),float(a['ixy']),float(a['ixz'])],[float(a['ixy']),float(a['iyy']),float(a['iyz'])],[float(a['ixz']),float(a['iyz']),float(a['izz'])]])
    r=np.empty(9);mujoco.mju_quat2Mat(r,model.body_iquat[bid]);r=r.reshape(3,3)
    actual=r@np.diag(model.body_inertia[bid])@r.T
    err=float(np.linalg.norm(actual-expected)/np.linalg.norm(expected))
    masserr=abs(float(model.body_mass[bid])-float(ine.find('mass').get('value')))
    comerr=float(np.max(np.abs(model.body_ipos[bid]-np.fromstring(ine.find('origin').get('xyz'),sep=' '))))
    assert err<1e-6 and masserr<1e-10 and comerr<1e-10,(name,err,masserr,comerr)
    checks.append({'link':name,'inertia_relative_error':err,'mass_error_kg':masserr,'com_error_m':comerr})
for j in root.findall('joint'):
    jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,j.get('name'));assert jid>=0
    assert np.allclose(model.jnt_axis[jid],np.fromstring(j.find('axis').get('xyz'),sep=' '),atol=1e-12)
    assert np.allclose(model.jnt_range[jid],[float(j.find('limit').get(k)) for k in ('lower','upper')],atol=1e-12)
data=mujoco.MjData(model)
rng=np.random.default_rng(20261107)
min_eig=float('inf')
for iteration in range(11):
    data.qpos[:]=0 if iteration==0 else rng.uniform(model.jnt_range[:,0],model.jnt_range[:,1])
    mujoco.mj_forward(model,data)
    massmatrix=np.empty((model.nv,model.nv))
    try:mujoco.mj_fullM(model,data,massmatrix)
    except TypeError:mujoco.mj_fullM(model,massmatrix,data.qM)
    mine=float(np.linalg.eigvalsh(massmatrix).min());min_eig=min(min_eig,mine)
    assert np.isfinite(data.xpos).all() and np.isfinite(massmatrix).all() and mine>0
data.qpos[:]=0;mujoco.mj_forward(model,data)
truth=json.loads((pkg/'evidence/validation_static.json').read_text(encoding='utf-8'))
assert abs(model.body_mass.sum()-truth['whole_assembly_check']['mass_kg'])<1e-9
assert np.max(np.abs(data.subtree_com[1]-truth['whole_assembly_check']['com_m']))<1e-8
report={'status':'PASS','engine':'MuJoCo '+mujoco.__version__,'direct_file_load':direct,'nofuse_validation':{'bodies_including_world':model.nbody,'joints':model.njnt,'collision_geoms':model.ngeom},'mass_kg':float(model.body_mass.sum()),'all_link_inertias_preserved':checks,'kinematic_and_positive_mass_matrix_poses':11,'minimum_generalized_mass_eigenvalue':min_eig,'scope':'Offline asset loading, kinematics and mass properties. No policy execution or hardware testing.'}
(pkg/'evidence/validation_mujoco.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in report.items() if k!='all_link_inertias_preserved'},indent=2),flush=True)

# Actual engine preview, zero pose, current STL geometry.
try:
    from PIL import Image,ImageDraw
    model.geom_rgba[:]=[.62,.68,.75,1]
    for g in range(model.ngeom):
        nm=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[g]))
        if nm in ('left_thigh_pitch_link','right_thigh_pitch_link'):model.geom_rgba[g]=[.05,.68,.78,1]
    renderer=mujoco.Renderer(model,height=900,width=800)
    ims=[]
    for az in (0,35):
        cam=mujoco.MjvCamera();cam.type=mujoco.mjtCamera.mjCAMERA_FREE;cam.lookat[:]=[0,0,-.015];cam.distance=1.12;cam.azimuth=az;cam.elevation=-8
        renderer.update_scene(data,camera=cam);ims.append(Image.fromarray(renderer.render()))
    renderer.close()
    canvas=Image.new('RGB',(1600,950),'#eef1f5');canvas.paste(ims[0],(0,50));canvas.paste(ims[1],(800,50))
    draw=ImageDraw.Draw(canvas);draw.text((20,15),'RoboRigo | 25 Nm hip-roll upgrade | Current CAD meshes | 9.547510 kg',fill='black')
    canvas.save(pkg/'preview.png')
    print('ENGINE PREVIEW SAVED',flush=True)
except Exception as ex:
    print('PREVIEW ERROR',repr(ex),flush=True)
