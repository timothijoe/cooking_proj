"""Build the fixed-head appearance study in Blender 4.3 using a precomputed pose."""
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector as V, Matrix

out = Path(sys.argv[1]).resolve()
root = Path(__file__).resolve().parents[1]
assets = root/'local/essential/core/robots'
pose = json.loads((out/'pose.json').read_text())
H = pose['shoulder_z']
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
pi = math.pi


def material(name, rgb, metal=0., rough=.38):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb, 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes['Principled BSDF']
    for key, val in [('Base Color', mat.diffuse_color), ('Roughness',rough), ('Metallic',metal)]:
        shader.inputs[key].default_value = val
    return mat


white = material('Porcelain white', (.84,.86,.86), .09,.23)
steel = material('Machined aluminum', (.49,.52,.56), .77,.30)
chrome = material('Fasteners', (.44,.46,.48), .86,.19)
dark = material('Graphite', (.022,.025,.033), .57,.31)
cable = material('Cable jacket', (.012,.013,.018), 0,.42)
red = material('Insulation', (.48,.016,.013), .08)
yellow = material('Connector', (.96,.54,.02))
lens = material('Coated optics', (.012,.065,.095), .68,.095)
green = material('Coating', (.015,.19,.145), .51,.13)
label = material('Label', (.87,.83,.76))
board = material('HDPE', (.81,.83,.79),0,.50)
desk = material('White laminate', (.72,.74,.73))
wall = material('Wall', (.56,.53,.49),0,.87)
floor = material('Floor', (.105,.108,.102),0,.68)
rubber = material('Rubber', (.046,.046,.05),0,.6)


def group(name):
    global collection
    collection = bpy.data.collections.new(name)
    scene.collection.children.link(collection)


def finish(o,name,mat,bevel=0):
    o.name = name
    for c in list(o.users_collection):
        c.objects.unlink(o)
    collection.objects.link(o)
    if mat:
        o.data.materials.append(mat)
    if bevel:
        b = o.modifiers.new('Edge radius','BEVEL')
        b.width = bevel
        b.segments = 4
        b.harden_normals = True
        o.modifiers.new('Normals','WEIGHTED_NORMAL')
    return o


def box(name,p,size,mat,b=.001,rot=(0,0,0)):
    bpy.ops.mesh.primitive_cube_add(size=1,location=p)
    o = bpy.context.object
    o.data.transform(Matrix.Diagonal((*size,1)))
    o.rotation_euler = rot
    return finish(o,name,mat,b)


def rod(name,p,q,r,mat,b=.00045):
    delta = V(q)-V(p)
    bpy.ops.mesh.primitive_cylinder_add(vertices=48,radius=r,depth=delta.length,
                                      location=(V(p)+V(q))/2)
    o = bpy.context.object
    o.rotation_euler = delta.to_track_quat('Z','Y').to_euler()
    for poly in o.data.polygons:
        poly.use_smooth = len(poly.vertices)==4
    return finish(o,name,mat,b)


def tube(name,pts,r,mat):
    data = bpy.data.curves.new(name,'CURVE')
    data.dimensions = '3D'
    data.bevel_depth = r
    data.bevel_resolution = 3
    data.resolution_u = 9
    sp = data.splines.new('BEZIER')
    sp.bezier_points.add(len(pts)-1)
    for co,pt in zip(pts,sp.bezier_points):
        pt.co = co
        pt.handle_left_type = pt.handle_right_type = 'AUTO'
    return finish(bpy.data.objects.new(name,data),name,mat)


# Machine frame: +X towards worktop, +Y to the robot's left, +Z up.
for side, s in [('right',-1), ('left',1)]:
    group('750 '+side)
    for key,(p,R) in pose[side].items():
        if key.startswith('TCP'):
            continue
        path = assets/'m6lite750/arms'/side/'meshes'/(key+'.STL')
        bpy.ops.wm.stl_import(filepath=str(path))
        o = bpy.context.object
        o.matrix_world = Matrix.Translation(p) @ Matrix(R).to_4x4()
        finish(o,key,white if 'Link7' not in key else chrome)
        for face in o.data.polygons:
            face.use_smooth = True
        o.data.set_sharp_from_angle(angle=.55)
    p,R = pose[side]['TCP_Link_'+side[0].upper()]
    z = Matrix(R).col[2].normalized()
    p = V(p)
    rod('Wrist collar',p-z*.009,p+z*.014,.033,chrome)
    rod('Insulator',p+z*.012,p+z*.021,.032,dark)
    glove = 'wuji2_2_right_glove' if s<0 else 'wuji1_left_glove'
    bpy.ops.import_scene.gltf(filepath=str(root/'local/essential/core/hands/wuji_four_hands/models'/(glove+'.glb')))
    objects = list(bpy.context.selected_objects)
    # Bind the display glove around the wrist, fingers curled towards the worktop.
    forward = s*z
    down = V((0,0,-1))
    if s<0:
        x = down.cross(forward).normalized()
        y = forward.cross(x)
    else:
        y = forward.cross(down).normalized()
        x = y.cross(forward)
    mat = Matrix.Translation(p+z*.022) @ Matrix((x,y,forward)).transposed().to_4x4()
    for o in objects:
        if not o.parent:
            o.matrix_world = mat @ o.matrix_world
        finish(o,side+'_'+o.name,None)

group('Shoulder and pedestal')
geometry=out/'geometry.json'
fitted=geometry.exists()
spec=json.loads(geometry.read_text()) if fitted else {}
slot_shift=(spec.get("socket_top_mm",32)-32)*.001
dims=spec["mm"] if fitted else [33,35,1084,56,61,60,45,43,25,9,265,265,240,240]
(cx,cy,cap_z,dx,dy,nose,drop,row1,row2,spacing,front,rear,fw,rw)=[a*.001 for a in dims]

# Dimensions in metres, inferred from the two shoulder close-ups.
def solid(name, rings, mat, bevel=0):
    n = len(rings[0])
    faces = [tuple(reversed(range(n)))]
    for i in range(len(rings)-1):
        for j in range(n):
            a,b=i*n+j,i*n+(j+1)%n
            faces.append((a,b,b+n,a+n))
    faces.append(tuple(range(n*(len(rings)-1),n*len(rings))))
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata([p for ring in rings for p in ring],[],faces)
    return finish(bpy.data.objects.new(name,mesh),name,mat,bevel)

def cross(name, levels, bevel):
    rings=[]
    for z,x,y,w in levels:
        outline=[(x,w),(w,w),(w,y),(-w,y),(-w,w),(-x,w),
                 (-x,-w),(-w,-w),(-w,-y),(w,-y),(w,-w),(x,-w)]
        rings.append([(i,j,z) for i,j in outline])
    return solid(name,rings,steel,bevel)

def cap(x,y,z,r,h,mat,fluted=False):
    # Machined rim, recessed hexagon and fine vertical grooves on the large heads.
    n=192 if fluted else 36
    rings=[]
    for height,radius in [(0,.94),(.08,1),(.91,1),(.98,.95),(1,.66),(.94,.6),(.48,.6)]:
        ring=[]
        for i in range(n):
            theta=2*pi*i/n
            scale=radius
            if radius<=.66:
                scale*=math.cos(pi/6)/math.cos(theta%(pi/3)-pi/6)
            elif fluted and radius==1 and i%2:
                scale-=.022
            ring.append((x+r*scale*math.cos(theta),y+r*scale*math.sin(theta),z+h*height))
        rings.append(ring)
    solid('Socket head',rings,mat)
    bpy.ops.mesh.primitive_cylinder_add(vertices=6,radius=.594*r,depth=.00015,location=(x,y,z+.49*h),rotation=(0,0,pi/6))
    finish(bpy.context.object,'Socket shadow',dark)

# Rounded upper shoulders and lower milled chamfers. Pocket opens towards +X.
profile=[(-.014,-.063),(.014,-.063),(nose,-drop)]
for sign in (1,-1):
    for j in range(17):
        angle=(j+(0 if sign==1 else 16))*pi/32
        profile.append((sign*(nose-.035)+.035*math.cos(angle),.022+.038*math.sin(angle)))
profile.append((-nose,-drop))

bridge=solid('Shoulder saddle',[[(x,y,H+z) for x,z in profile] for y in (.04,-.04)],steel)
cut=box('Pocket cutter',(.042,0,H+.052+slot_shift),(.060,.032,.052),None,0)
mod=bridge.modifiers.new('Open slot','BOOLEAN')
mod.operation='DIFFERENCE'
mod.object=cut
bpy.context.view_layer.objects.active=bridge
bpy.ops.object.modifier_apply(modifier=mod.name)
bpy.data.objects.remove(cut,do_unlink=True)
b=bridge.modifiers.new('Machined edges','BEVEL')
b.width=.00085
b.segments=3
b.harden_normals=True
bridge.modifiers.new('Normals','WEIGHTED_NORMAL')
box('Recessed ledge',(.033,0,H+.027+slot_shift),(.043,.031,.002),chrome,.0004)
for x in (row2,row1):
    for y in (-spacing,spacing):
        cap(x,y,H+.028+slot_shift,.0036,.004,dark)
flange=material('Gunmetal flange',(.058,.055,.05),.65,.35)
for s in (-1,1):
    rod('Shoulder flange',(0,s*.0469,H),(0,s*.0473,H),.0563,flange,.0003)
    for i in range(12):
        angle=i*pi/6
        x,z=.0525*math.cos(angle),H+.0525*math.sin(angle)
        rod('Flange screw',(x,s*.0473,z),(x,s*.049,z),.0032,chrome,.0003)
        bpy.ops.mesh.primitive_cylinder_add(vertices=6,radius=.00185,depth=.00025,
            location=(x,s*.049,z),rotation=(pi/2,0,0))
        finish(bpy.context.object,'Flange socket',dark)
    for i in range(4):
        angle=i*pi/2+pi/4
        x,z=.0525*math.cos(angle),H+.0525*math.sin(angle)
        rod('Index bore',(x,s*.0473,z),(x,s*.0476,z),.0018,cable,.0001)
    for y in (.079,.115):
        rod('Seam',(0,s*y,H),(0,s*(y+.001),H),.045,rubber,.0001)
    box('Yellow ID',(-.046,s*.087,H),(.001,.022,.029),yellow,.0004)
    box('Cable gland',(-.051,s*.024,H),(.022,.021,.042),dark,.005)

top=cap_z-.025
if fitted:
    # The four visible narrow gaps lie between the shell and the mounting land.
    box('Rim',(0,0,top+.0006),(2*dx-.003,2*dy-.003,.0016),steel,.00075)
    for sign in (-1,1):
        box('End slit',(sign*(dx-.005),0,top+.0016),(.004,.044,.0006),cable,.00025)
        box('Side slit',(0,sign*(dy-.005),top+.0016),(.054,.006,.0006),cable,.00025)
else:
    box('Dark inner lip',(0,0,top+.0006),(2*dx-.007,2*dy-.008,.0016),cable,.00075)
box('Mount plate',(0,0,top+.005),(2*dx-.014,2*dy-.018,.008),steel,.0038)
if fitted:
    for sign in (-1,1):
        for side in (-1,1):
            rod('Corner land',(sign*cx,side*cy,top+.001),(sign*cx,side*cy,top+.0089),.0125,steel,.0006)
cross('Raised mounting land',[(top+.009,dx-.007,dy-.009,.018 if fitted else .020),(top+.022,dx-.007,dy-.009,.018 if fitted else .020)],.0018)
cross('Webbed support',[(top+.022,.042,.040,.013),(H-.069,.042,.040,.013),
                        (H-.062,.044,.040,.015),(H-.046,.055,.040,.038)],.002)
for x in (-cx,cx):
    for y in (-cy,cy):
        rod('Washer',(x,y,top+.009),(x,y,top+.010),.0118,chrome,.0003)
        cap(x,y,top+.010,.011,.015,chrome,True)
# Uniform rounded column under the shipping film. Cross-section estimated from the socket.
column = material('Graphite enamel',(.093,.096,.10),.36,.30)
bottom=.048
post = box('Column',(0,0,(bottom+top)/2),(2*dx,2*dy,top-bottom),column,.016)
# Round only the four long edges so the post meets each mounting face flush.
bevel = post.modifiers['Edge radius']
bevel.limit_method = 'WEIGHT'
weights = post.data.attributes.new('bevel_weight_edge','FLOAT','EDGE')
for edge in post.data.edges:
    a,b = (post.data.vertices[v].co for v in edge.vertices)
    weights.data[edge.index].value = float(abs(a.z-b.z)>.5)
box('Base plate',(0,0,.037),(.59,.54,.022),steel,.018)
for i in (-1,1):
    for j in (-1,1):
        p=(front,j*fw) if i>0 else (-rear,j*rw)
        if fitted:
            # Approximate diagonal extensions. The centre panel stays at V5 size.
            start=V((i*.232,j*.207,.037))
            end=V((*p,.037))
            delta=end-start
            box('Base outrigger',(start+end)/2,(delta.length+.052,.085,.022),steel,.009,
                (0,0,math.atan2(delta.y,delta.x)))
        rod('Leveler',(*p,0),(*p,.027),.027,rubber)
        rod('Thread',(*p,.046),(*p,.064),.008,chrome)
        rod('Thumb screw',(*p,.064),(*p,.078),.017,dark)
group('Head - fixed')
z = H+.221
rod('Cross axle',(.004,-.025,z),(.004,.025,z),.012,chrome)
rod('Seat',(0,0,H+.037),(0,0,H+.084),.021,steel)
rod('Dowel',(-.029,-.022,H+.056),(-.029,-.022,H+.081),.002,chrome)
box('Yaw plate',(.006,0,H+.089),(.053,.038,.005),steel,.002)
for x in (-.012,.012):
    for y in (-.012,.012):
        cap(x,y,H+.0915,.0027,.0036,chrome)
rod('Seat ring',(0,0,H+.083),(0,0,H+.087),.0215,dark)
box('Upright',(0,0,H+.149),(.011,.027,.13),steel,.0015)
for s in [-1,1]:
    for h in [.098,.108,.186,.196]:
        rod('Stud',(.005,.008*s,H+h),(.007,.008*s,H+h),.002,chrome)
    box('Yoke',(.007,s*.021,z-.016),(.028,.004,.051),steel)
    rod('Housing',(.004,s*.023,z),(.004,s*.056,z),.025,dark,.002)
    for i in range(5):
        y=s*(.026+i*.005)
        rod('Rib',(.004,y,z),(.004,y+s*.002,z),.0257,rubber)
    box('Connector',(-.019,s*.045,z+.008),(.015,.021,.014),yellow,.002)
    for i in range(6):
        a=i*pi/3
        x,h=.004+.019*math.cos(a),z+.019*math.sin(a)
        rod('Socket screw',(x,s*.056,h),(x,s*.057,h),.0016,chrome)
    box('Extension',(.080,s*.018,z-.024),(.156,.009,.005),steel,.001,(0,.085,0))
box('Sensor plate',(.148,0,z-.033),(.075,.096,.005),steel)
for s in [-1,1]:
    box('Back tab',(.121,s*.041,z-.012),(.006,.031,.046),steel,.003)
    for dz in [-.022,-.005]:
        rod('Button',(.117,s*.041,z+dz),(.114,s*.041,z+dz),.003,chrome)

# Extrinsics convention X_i = R_i X_ref + t_i (t provisionally in mm).
# Align the midpoint and the orientation of the wide pair with the estimated bracket.
raw = json.loads((root/'local/essential/core/calibration/cameras/calib_261225/parameters.json').read_text())['cameras']
raw = {k:raw[k] for k in ('Cam1','Cam2','Cam3','Cam4','Cam5')}
R = [Matrix(c['R']) for c in raw.values()]
C = [-(r.transposed()@V(c['t']))*.001 for r,c in zip(R,raw.values())]
origin = (C[0]+C[1])/2
axes = Matrix(((0,-1,0),(-1,0,0),(0,0,-1))) @ R[0]
centers = [axes@(c-origin)+V((.169,0,z-.067)) for c in C]
orientations = [axes@r.transposed() for r in R]
record = dict(convention='Xcam = R Xref + t, mm assumed; world in m; shoulder mount estimated',
              cameras={}, baseline_mm=[1000*(C[i]-C[i+1]).length for i in [0,2]])
group('Rigid camera array')
box('Quad camera bar',(.169,0,z-.047),(.029,.168,.026),dark,.002)
for i in range(3):
    box('Track',(.184,0,z-.055+i*.007),(.001,.164,.002),rubber,.0003)
box('D455 housing',centers[4]+V((0,.011,.014)),(.028,.125,.026),white,.012)
box('D455 visor',centers[4]+V((0,.011,.001)),(.023,.121,.003),dark,.0014)
for dy in (-.039,.048,.061):
    p=centers[4]+V((0,dy,0))
    rod('IR window',p,p+V((0,0,-.001)),.006,lens)
for i,(p,rot) in enumerate(zip(centers,orientations)):
    name='Cam'+str(i+1)
    ray=rot.col[2]
    for offset,radius,mat in [(-.003,.009,dark),(-.001,.007,chrome),(0,.0065,cable),(.0006,.005,lens),(.001,.0029,green)]:
        rod(name+' optics',p+ray*(offset-.005),p+ray*offset,radius,mat,.0002)
    box('Red marker',(p.x,p.y,z-.032 if i<4 else z-.028),(.019,.019,.002),red)
    box('Reference',(p.x,p.y,z-.0308 if i<4 else z-.0268),(.014,.015,.0006),label,.0002)
    record['cameras'][name]=dict(center_m=list(p),camera_to_world=[list(row) for row in rot],
                                 optical_axis=list(ray),intrinsics=raw[name]['intrinsics'])
# Pitch estimate from the shoulder's position in the D455 image.
pitch = .31
pivot = V((.169,0,z-.067))
tilt = Matrix.Rotation(pitch,3,'Y')
# Optional fitted rigid pose, preserving the calibrated inter-camera transforms.
fit_path = out/'alignment.json'
if fit_path.exists():
    fit = json.loads(fit_path.read_text())
    target = fit['views']['Cam1']['after']
    first = record['cameras']['Cam1']
    tilt = Matrix(target['camera_to_world']) @ Matrix(first['camera_to_world']).inverted()
    transform = Matrix.Translation(V(target['center_m'])) @ tilt.to_4x4() @ Matrix.Translation(-V(first['center_m']))
    record['alignment'] = fit_path.name
else:
    transform = Matrix.Translation(pivot) @ tilt.to_4x4() @ Matrix.Translation(-pivot)
bpy.context.view_layer.update()
for ob in collection.objects:
    ob.matrix_world = transform @ ob.matrix_world
for cam in record['cameras'].values():
    cam['center_m']=list(transform @ V(cam['center_m']))
    rot=tilt @ Matrix(cam['camera_to_world'])
    cam['camera_to_world']=[list(row) for row in rot]
    cam['optical_axis']=list(rot.col[2])
record['pitch_estimate_rad']=pitch
(out/'rig.json').write_text(json.dumps(record,indent=2))
group('Bracket adapters')
box('Spacer',(.15,0,z-.033),(.042,.068,.014),steel,.003)
for s in [-1,1]:
    for y in (.064,.034):
        for x,w,mat in [(.185,.021,red),(.187,.016,label)]:
            box('Tag',transform @ V((x,s*y,z-.047)),(.002,w,w*.72),mat,.0006,tilt.to_euler())

group('Harness')
for s in [-1,1]:
    tube('USB',[(.156,s*.024,z-.038),(.142,s*.026,z+.016),(.091,s*.025,z+.05),
                (-.083,s*.062,H+.072),(-.18,s*.094,.68),(-.215,s*.14,.18),
                (-.32,s*.19,.032),(-.52,s*.26,.006)],.0033,cable)
    box('USB plug',(.153,s*.025,z-.024),(.009,.013,.025),cable)
    tube('Ribbon',[(.161,s*.06,z-.039),(.146,s*.055,z-.026),(.148,s*.032,z-.023)],.003,white)
    for j in range(2):
        tube('Motor wire',[(-.02,s*.045,z+.01),(-.033,s*.05,z-.014)]+[
            (-.039+.0014*math.cos(n*1.6+j*pi)-.028*n/40,
             s*.037+.0014*math.sin(n*1.6+j*pi), z-.025-n*.006) for n in range(41)]
             +[(-.077,s*.04,.94),(-.13,s*.054,.44)],.0011,red if j else cable)
    for j in range(2):
        y=s*(.023+.011*j)
        tube('Loom',[(-.057,y,H),(-.075,y,H-.065),(-.103,y,.67),
                     (-.11,2*y,.19),(-.32,3*y,.025),(-.53,5*y,.008)],.006,cable)
        rod('ID sleeve',(-.086,y,1.05),(-.087,y,1.066),.007,yellow)

group('Prep station')
box('Worktop',(.715,0,.725),(.84,1.60,.05),desk,.008)
box('Cutting board',(.588,-.092,.77),(.466,.335,.04),board,.012)
for s in [-1,1]:
    for x in [.36,1.07]:
        box('Table leg',(x,s*.731,.35),(.055,.055,.70),white,.004)
    box('Apron',(.715,s*.73,.673),(.75,.035,.066),white,.002)
box('Floor',(0,0,-.028),(8,8,.054),floor,.001)
box('Backdrop',(-1.23,0,1.65),(.04,16,3.3),wall)
box('Return wall',(0,2.25,1.65),(8,.04,3.3),wall)
box('Baseboard',(-1.2,0,.045),(.018,8,.09),rubber)
box('Power strip',(.04,.336,.026),(.32,.06,.05),desk,.006)
for j in range(4):
    x=.16-.058*j
    box('Plug',(x,.337,.063),(.036,.036,.04),dark,.005)
    tube('Power lead',[(x,.337,.073),(x,.406,.084),(x-.11,.5,.01),
                       (-.25-j*.08,.46,.005),(-.54,.18+j*.044,.005)],.003,cable)
box('Electronics enclosure',(.017,.165,.07),(.21,.117,.045),steel,.005)
box('Enclosure lid',(-.024,.165,.097),(.12,.114,.009),dark,.004)
box('Floor hub',(.02,.49,.023),(.14,.09,.044),rubber,.006,(0,0,-.21))
box('Lab tower',(.43,.595,.232),(.33,.204,.46),dark,.012)
for j in range(4):
    wire=green if j==1 else cable
    tube('Service loop',[(.026,.477,.024),(.063,.41,.028),(.08,.27,.064),(.057,.233,.072),
                         (-.1,.269,.071),(-.19,.405,.036),(-.09,.59,.012),
                         (.165,.56,.013),(.187,.422,.022),(-.035,.386,.009),
                         (-.17,.55,.009),(-.4,.58,.003)],.0027,wire).location=(.05*j,.016*j,.003*j)
for j in range(3):
    box('Socket',(-.084,.13+.034*j,.09),(.015,.019,.014),yellow)

group('Photography')
scene.world=bpy.data.worlds.new('Soft bounce')
scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.51,.54,.59,1)
scene.world.node_tree.nodes['Background'].inputs[1].default_value=.38
def aim(o,loc,target):
    o.location=loc
    o.rotation_euler=(V(target)-V(loc)).to_track_quat('-Z','Y').to_euler()
for i,(loc,power,width) in enumerate([((1.25,-1.8,2.7),110,1.55),((.6,2.3,2.25),80,1.4),((-.85,.2,2.65),100,1.1)]):
    light=bpy.data.lights.new('Softbox','AREA')
    light.energy=power
    light.shape='DISK'
    light.size=width
    obj=bpy.data.objects.new('Key'+str(i),light)
    collection.objects.link(obj)
    aim(obj,loc,(.1,0,1.1))

views={
'front':((1.79,.07,1.79),(.15,0,1.052),42),
'detail':((.485,-.595,1.15),(.079,0,1.362),72),
'station':((1.92,-1.94,1.54),(.31,0,.80),38),
'rear':((-.835,.54,1.59),(.025,0,1.208),48)}
cams={}
for key,(loc,target,lens_mm) in views.items():
    camera=bpy.data.cameras.new(key)
    camera.lens=lens_mm
    camera.clip_start=.01
    cams[key]=bpy.data.objects.new(key,camera)
    collection.objects.link(cams[key])
    aim(cams[key],loc,target)
scene.camera=cams['front']
sensor=record['cameras']['Cam5']
k=sensor['intrinsics']
cam=bpy.data.cameras.new('D455 pinhole')
cam.clip_start=.022
cam.lens=k['fx']*cam.sensor_width/1280
cam.shift_x=(640-k['cx'])/1280
cam.shift_y=(k['cy']-360)/1280
cams['Cam5']=bpy.data.objects.new('Cam5',cam)
collection.objects.link(cams['Cam5'])
cams['Cam5'].matrix_world=Matrix.Translation(sensor['center_m']) @ (Matrix(sensor['camera_to_world']) @ Matrix.Diagonal((1,-1,-1))).to_4x4()
scene.render.engine='CYCLES'
prefs=bpy.context.preferences.addons['cycles'].preferences
prefs.compute_device_type='OPTIX'
prefs.get_devices()
for dev in prefs.devices:
    dev.use=dev.type=='OPTIX'
if any(d.use for d in prefs.devices):
    scene.cycles.device='GPU'
preview='preview' in sys.argv
scene.cycles.samples=5 if preview else 32
scene.cycles.use_denoising=True
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
scene.view_settings.exposure=.35
scene.render.resolution_percentage=40 if preview else 100
scene.render.resolution_x,scene.render.resolution_y=1600,1200
scene.render.image_settings.file_format='PNG'
if not preview:
    from real2sim_export import write_mjcf
    bpy.context.view_layer.update()
    write_mjcf(out,record)
    bpy.ops.file.pack_all()
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(out/'station.blend'))
    bpy.ops.object.select_all(action='DESELECT')
    for obj in scene.objects:
        if obj.type in {'MESH','CURVE'} and obj.name not in {'Floor','Backdrop','Return wall','Baseboard'}:
            obj.select_set(True)
    bpy.ops.export_scene.gltf(filepath=str(out/'station.glb'),use_selection=True,export_apply=True)
for key,cam in cams.items():
    scene.camera=cam
    if key=='Cam5':
        scene.render.resolution_x,scene.render.resolution_y=1280,720
        scene.render.pixel_aspect_y=k['fx']/k['fy']
    scene.render.filepath=str(out/(key+'.png'))
    bpy.ops.render.render(write_still=True)
