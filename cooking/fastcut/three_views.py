"""Four fixed RTX cameras and a metric record of the actual MCUT planes."""
import numpy as np
import omni.replicator.core as rep
from PIL import Image, ImageDraw, ImageFont
from pxr import Gf, UsdGeom
from isaacsim.sensors.camera import Camera

DARK = '#101d29'
MINT = '#69ead0'
GOLD = '#ffca65'
RING = '#ffc525'
SIDE_Y_MM, SIDE_Z_MM, SIDE_HEIGHT_MM = 36., 82., 204.
DETAIL_LEFT, DETAIL_TOP, DETAIL_W, DETAIL_H = 72, 262, 560, 490
# Mirror film750.camera across Y=0, expressed relative to the cutting board.
# The original 800x900 renderer doubles the 45-degree frustum height and
# crops out the central 800x450. Match that crop with a native 16:9 lens.
OVERVIEW_TARGET = np.array([.150, -.143, .276]) - [.433, 0., .230]
OVERVIEW_DISTANCE = 1.24
AZIMUTH, ELEVATION = np.radians([360.-137., -13.])
OVERVIEW_EYE = OVERVIEW_TARGET - OVERVIEW_DISTANCE*np.array([
    np.cos(AZIMUTH)*np.cos(ELEVATION), np.sin(AZIMUTH)*np.cos(ELEVATION),
    np.sin(ELEVATION)])
OVERVIEW_WIDTH = 2.*OVERVIEW_DISTANCE*np.tan(np.radians(45.)/2.)*16./9.
OVERVIEW_SCALE = 2


class GuardContact:
    """Intersect guard mesh edges with the finite, guard-facing steel face."""
    def __init__(self,m):
        names=list(m['names'])
        self.guard=names.index('Guard/g72')
        self.blade=names.index('Cleaver/g196')
        self.vertices=m['Guard/g72_v']
        faces=m['Guard/g72_f']
        self.edges=np.unique(np.sort(np.stack([faces,np.roll(faces,1,axis=1)],-1)
                                     .reshape(-1,2),axis=1),axis=0)
        tri=m['Cleaver/g196_v'][m['Cleaver/g196_f']]
        self.x=tri[:,:,0].min()
        face=tri[(tri[:,:,0]==self.x).all(axis=1),:,1:].astype(float)
        self.origin=face[:,0]
        self.inv=np.linalg.inv(face[:,1:]-self.origin[:,None])

    def point(self,poses):
        g,b=poses[self.guard],poses[self.blade]
        v=(self.vertices@g[:,:3].T+g[:,3]-b[:,3])@b[:,:3]
        d=v[:,0]-self.x
        if d.max()<0 or d.min()>0:
            return None
        a,c=self.edges.T
        cross=(d[a]>=0)!=(d[c]>=0)
        a,c=a[cross],c[cross]
        p=v[a]+(v[c]-v[a])*(d[a]/(d[a]-d[c]))[:,None]
        uv=np.einsum('nfi,fij->nfj',p[:,None,1:]-self.origin,self.inv)
        points=p[((uv.min(-1)>=-1e-8)&(uv.sum(-1)<=1+1e-8)).any(axis=1)]
        if not len(points):
            return None
        # Select an actual intersection, near the centre of the contact patch.
        local=points[np.linalg.norm(points-points.mean(0),axis=1).argmin()]
        return b[:,:3]@local+b[:,3]


class Contours:
    """Use the visible RTX instance IDs and depth jumps, including self-occlusion."""
    def __init__(self,cam):
        path=cam.get_render_product_path()
        self.ids=rep.AnnotatorRegistry.get_annotator('instance_id_segmentation',
                                                      init_params={'colorize':False})
        self.depth=rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        for source in (self.ids,self.depth):
            source.attach([path])

    def render(self,cam):
        rgb=cam.get_rgba()[:,:,:3].copy()
        raw=self.ids.get_data()
        ids=raw['data'].reshape(rgb.shape[:2])
        depth=self.depth.get_data().reshape(ids.shape)
        labels=raw['info']['idToLabels']
        hand=np.zeros(ids.shape,bool)
        food=np.zeros(ids.shape,bool)
        for key,path in labels.items():
            if 'Wuji22_Right' in path:
                hand |= ids==int(key)
            elif '/World/Food' in path:
                food |= ids==int(key)
        # Lift the black knit's midtones without brightening metal or food.
        vals=rgb[hand]
        rgb[hand]=np.minimum(255,vals.astype(float)*1.32+12).astype(np.uint8)
        edge=np.zeros_like(hand)
        seam=np.zeros_like(hand)
        for a,b in [(np.s_[:-1,:],np.s_[1:,:]),(np.s_[:,:-1],np.s_[:,1:])]:
            jump=np.abs(depth[a]-depth[b])>.002
            border=(hand[a]!=hand[b])|(hand[a]&hand[b]&jump)
            edge[a]|=border
            edge[b]|=border
            split=food[a]&food[b]&(ids[a]!=ids[b])
            seam[a]|=split
            seam[b]|=split
        # One-pixel gaps can be smaller than RTX's antialiasing footprint.
        # Trace both visible margins where adjacent slices straddle such a gap.
        gap=(~food[:,1:-1])&food[:,:-2]&food[:,2:]&(ids[:,:-2]!=ids[:,2:])
        seam[:,:-2]|=gap
        seam[:,2:]|=gap
        rgb[edge&hand]=(156,211,231)
        rgb[seam]=(111,73,36)
        return Image.fromarray(rgb)


def setup(scene,right_tips):
    assert np.all(right_tips[:,4,0]>right_tips[:,0,0])
    views = []
    y,z=SIDE_Y_MM/1000,SIDE_Z_MM/1000
    for name, eye, target, up, resolution, width in [
        ('Side', (1.001,y,z), (.001,y,z), (0,0,1), (800,900), SIDE_HEIGHT_MM/1000*800/900),
        ('Overview', OVERVIEW_EYE, OVERVIEW_TARGET, (0,0,1),
         (800*OVERVIEW_SCALE,450*OVERVIEW_SCALE), OVERVIEW_WIDTH),
        ('Top', (.001,.060,1.074), (.001,.060,.074), (-1,0,0), (800,450), .288*800/900),
        ('Slices', (1.,.321,.402), (0.,.061,.042), (0,0,1), (1280,720), .284),
    ]:
        q=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target),
                                  Gf.Vec3d(*up)).GetInverse().ExtractRotationQuat()
        pose=np.r_[q.GetReal(), np.asarray(q.GetImaginary())]
        if name=='Overview':
            camera=scene.camera
            camera.set_resolution(resolution)
        else:
            camera=Camera('/World/'+name,position=np.array(eye),orientation=pose,
                          frequency=24,resolution=resolution)
            camera.initialize()
        camera.set_world_pose(np.array(eye),pose,camera_axes='usd')
        camera.set_clipping_range(.001,25. if name=='Overview' else 10.)
        camera.set_focal_length(camera.get_horizontal_aperture()*np.linalg.norm(np.subtract(eye,target))/width)
        if name!='Overview':
            # Mirror the original 43 workcell about Y=0; USD aperture units are 0.1 m.
            lens=UsdGeom.Camera.Get(scene.stage,'/World/'+name)
            lens.GetProjectionAttr().Set('orthographic')
            lens.GetHorizontalApertureAttr().Set(width*10)
            lens.GetVerticalApertureAttr().Set(width*10*resolution[1]/resolution[0])
        views.append(camera)
    return views


def font(size):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',size,index=2)


class Director:
    def __init__(self,scene,m):
        self.views=setup(scene,m['tips'][:,1])
        self.contours={i:Contours(self.views[i]) for i in (0,2)}
        self.contact=GuardContact(m)
        self.contacts=[]
        self.big,self.text,self.small=font(24),font(20),font(16)

    def mark(self,draw,point,detail=False):
        if point is None:
            return
        x,y,z=point*1000
        sx=400+(y-SIDE_Y_MM)*900/SIDE_HEIGHT_MM
        sy=450-(z-SIDE_Z_MM)*900/SIDE_HEIGHT_MM
        tx,ty=400+(y-60)*900/288,225+(x-1)*900/288
        if detail:
            coords=[((sx-DETAIL_LEFT)*960/DETAIL_W,72+(sy-DETAIL_TOP)*840/DETAIL_H,0,960,72,912),
                    (960+tx,72+ty,960,1600,72,522)]
        else:
            coords=[(sx,50+sy,0,800,50,950),(800+tx,500+ty,800,1600,500,950)]
        for u,v,left,right,top,bottom in coords:
            if not (left+16<u<right-16 and top+16<v<bottom-16):
                continue
            # Match cutting.film750.mark_contact. Keep the central 9 px clear.
            u,v=round(u),round(v)
            dx=48 if u<right-67 else -48
            dy=-36 if v>top+55 else 36
            for col,w in [(DARK,5),(RING,2)]:
                draw.line((u+dx/4,v+dy/4,u+dx*.73,v+dy*.73),fill=col,width=w)
            draw.ellipse((u-16,v-16,u+16,v+16),outline='#221b0b',width=7)
            draw.ellipse((u-14,v-14,u+14,v+14),outline=RING,width=4)
            draw.text((u+dx,v+dy),'A',font=self.big,fill=RING,anchor='mm',
                      stroke_width=3,stroke_fill=DARK)

    def frame(self,time,events,moves,retained,poses,overview):
        image=Image.new('RGB',(1600,1060),DARK)
        for i,pos in enumerate([(0,50),(800,50),(800,500)]):
            cam=self.views[i]
            view=(self.contours[i].render(cam) if i!=1 else
                  overview.resize((800,450),Image.Resampling.LANCZOS))
            image.paste(view,pos)
        draw=ImageDraw.Draw(image)
        point=self.contact.point(poses)
        self.contacts.append(point)
        self.mark(draw,point)
        draw.rectangle((798,50,801,950),fill=DARK)
        draw.rectangle((800,498,1599,501),fill=DARK)
        planes=[e['offset_m']*1000 for e in events if e['type']=='TARGET_SPLIT']
        draw.text((20,24),'左手 Wuji 1 持刀    /    右手 Wuji 2.2 扶料倒手',font=self.big,anchor='lm',fill='white')
        draw.text((825,24),f'{time:05.2f} s    /    保留 {retained} 片 + 主块',font=self.text,anchor='lm',fill='#ccdce5')
        draw.text((1576,24),f'切割   {len(planes)} / 9      倒手   {len(moves)} / 3',font=self.big,anchor='rm',fill=MINT)
        for x,y,label in [(15,64,'侧视'),(815,64,'全景'),(815,514,'俯视')]:
            draw.rounded_rectangle((x,y,x+68,y+34),6,fill=DARK)
            draw.text((x+34,y+16),label,font=self.text,fill='white',anchor='mm')
        # A separate ruler avoids mis-projecting a physical cutting plane on the side camera.
        draw.rounded_rectangle((15,895,445,936),6,fill=DARK)
        status='几何接触' if point is not None else '分离'
        draw.text((28,914),'A 点    刀面与中指护指器    /    '+status,font=self.text,
                  fill=GOLD if point is not None else 'white',anchor='lm')
        draw.text((20,974),'切面位置  Y / mm',font=self.text,fill='white',anchor='lm')
        for tick in range(15,61,5):
            x=212+21*(tick-15)
            draw.line((x,1000,x,1011),fill='#8ca3b6',width=2)
            draw.text((x,1030),str(tick),font=self.small,fill='#c9dbe6',anchor='mm')
        draw.line((212,999,1157,999),fill='#8ca3b6',width=2)
        for j,y in enumerate(planes):
            x=212+21*(y-15)
            color=GOLD if j==len(planes)-1 else MINT
            draw.line((x,988,x,1005),fill=color,width=3)
            draw.text((x,973),str(j+1),font=self.text,anchor='mm',fill=color)
        label=f'第 {len(planes)} 刀     {planes[-1]:.2f} mm' if planes else '等待首次切割'
        gap=f'与前一刀间距    {planes[-2]-planes[-1]:.2f} mm' if len(planes)>1 else '原生手型  ·  轨迹驱动'
        draw.text((1210,977),label,font=self.big,fill=GOLD,anchor='lm')
        draw.text((1210,1022),gap,font=self.text,fill='white',anchor='lm')
        return image

    def detail(self,scene,m,j,folder):
        # Re-render the original 100 Hz hand samples between 24 Hz physics readbacks.
        side,_,top,_=self.views
        src=self.contours[0].render(side)
        above=self.contours[2].render(top)
        im=Image.new('RGB',(1600,1060),DARK)
        crop=(DETAIL_LEFT,DETAIL_TOP,DETAIL_LEFT+DETAIL_W,DETAIL_TOP+DETAIL_H)
        im.paste(src.crop(crop).resize((960,840),Image.Resampling.LANCZOS),(0,72))
        im.paste(above.crop((0,0,640,450)),(960,72))
        draw=ImageDraw.Draw(im)
        time=m['detail_time'][j]
        phase=m['detail_phase'][j]
        tips=m['detail_tips'][:,1,1:4]*1000
        ref=tips[0]
        disp=tips[j]-ref
        title={'CUT_UP':'提刀','LIFT_CLEAR':'刀刃让开','RELEASE_MOVE':'三指抬起并后移',
               'RESEAT':'重新落指','SETTLE':'调整指位','HOLD':'保持指位','SUPPORT_RETREAT':'退腕'}.get(phase,phase)
        if phase=='RELEASE_MOVE' and j and disp[:,2].mean()<(tips[j-1]-ref)[:,2].mean():
            title='三指下降'
        draw.text((24,34),'右手首次倒手    /    '+title,font=font(30),anchor='lm',fill='white')
        draw.text((1575,34),f'第 3 刀后     ·     {time:.2f} s     ·     0.125×',font=self.big,anchor='rm',fill=GOLD)
        draw.rectangle((960,522,1599,912),fill='#182e40')
        draw.text((989,562),'指尖相对起点的位移',font=self.big,fill='white',anchor='lm')
        draw.text((1550,562),'毫米',font=self.text,fill='#bbcedb',anchor='rm')
        for x,s in [(1330,'后移'),(1540,'抬高')]:
            draw.text((x,620),s,font=self.text,anchor='rm',fill='#bbcedb')
        # Top camera maps +Y to screen right and +X down. Plot fingertip link origins.
        for finger,(name,color) in enumerate(zip(('食指','中指','无名指'),('#7ce8f6','#ffca65','#f4a8d7'))):
            line=tips[:j+1,finger]
            u=1360+(line[:,1]-60)*900/288
            v=297+(line[:,0]-1)*900/288
            if len(line)>1:
                draw.line(list(zip(u.tolist(),v.tolist())),fill=color,width=4)
            x,y=u[-1],v[-1]
            draw.ellipse((x-8,y-8,x+8,y+8),fill=color,outline=DARK,width=2)
            draw.text((x-18,y),name,font=self.small,anchor='rm',fill=color,stroke_width=2,stroke_fill=DARK)
            row=678+finger*72
            draw.text((993,row),name,font=font(26),anchor='lm',fill=color)
            for col,value in [(1330,-disp[finger,1]),(1540,disp[finger,2])]:
                draw.text((col,row),f'{value+0.:.1f}',font=font(32),anchor='rm',fill='white')
        point=self.contact.point(m['detail_poses'][j])
        self.mark(draw,point,True)
        status='几何接触' if point is not None else '分离'
        draw.text((22,956),'A 点    刀面与中指护指器    /    '+status+'        浅蓝线勾勒手指轮廓，彩点跟踪指尖关节。',font=self.big,fill='white',anchor='lm')
        draw.text((22,1014),'浅蓝：食指     黄色：中指     粉色：无名指     /     抬高量以本段起点为基准，不能直接当作指尖与食材的间隙。',font=self.text,fill='#b6cbd8',anchor='lm')
        im.save(folder/f'{j:05}.jpg',quality=96)


    def slices(self,out,i,time,phase,tilts):
        folder=out/'slices'
        if not i:
            folder.mkdir()
        im=Image.fromarray(self.views[3].get_rgba()[:,:,:3])
        draw=ImageDraw.Draw(im)
        draw.rectangle((0,0,1279,58),fill=DARK)
        draw.rectangle((0,658,1279,719),fill=DARK)
        action={'CUT_DOWN':'下刀','SPLIT':'切透','CUT_UP':'提刀',
                'RELEASE_MOVE':'右手换位','RESEAT':'重新落指','SETTLE':'恢复支撑'}.get(phase,'')
        draw.text((24,28),f'原轨迹 · 无外拨    /    已切 {len(tilts)} 片',
                  font=self.big,fill='white',anchor='lm')
        draw.text((640,28),action,font=self.big,fill=MINT,anchor='mm')
        draw.text((1256,28),f'{time:.2f} s',font=self.big,fill='white',anchor='rm')
        draw.text((24,687),'切片倾角',font=self.text,fill='white',anchor='lm')
        for n,angle in enumerate(tilts.values()):
            x=156+123*n
            draw.text((x,687),f'{n+1}',font=self.small,fill='#98adc0',anchor='lm')
            draw.text((x+33,687),f'{angle:.0f}°',font=self.big,fill=MINT if angle>=60 else GOLD,anchor='lm')
        im.save(folder/f'{i:05}.jpg',quality=95)
