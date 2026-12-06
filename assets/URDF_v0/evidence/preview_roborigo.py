from pathlib import Path
import mujoco
pkg=Path(__file__).resolve().parents[1]
model=mujoco.MjModel.from_xml_path(str(pkg/'urdf/roborigo.urdf'))
data=mujoco.MjData(model)
mujoco.mj_forward(model,data)
model.vis.global_.offwidth=800
model.vis.global_.offheight=900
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
    draw=ImageDraw.Draw(canvas);draw.text((20,15),'Roborigo | 25 Nm hip-roll upgrade | Current CAD meshes | 9.547510 kg',fill='black')
    canvas.save(pkg/'preview.png')
    print('ENGINE PREVIEW SAVED',flush=True)
except Exception as ex:
    print('PREVIEW ERROR',repr(ex),flush=True)
