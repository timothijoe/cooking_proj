"""Detailed three-view replay with articulated V3/V2 glove skins."""

import argparse
import hashlib
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .cutting.run import load
from .cutting.film750 import camera as overview_camera, mark_contact
from .glove_visuals import reuse
from .mit_contact_film import text_event
from .proprio_regrasp import read, write


def views(renderer, model, data, cam):
    """Update articulated skin geometry once, then change only the three cameras."""
    cam.orthographic = 0
    model.vis.global_.orthographic = 0
    model.vis.global_.fovy = np.degrees(2 * np.arctan(2 * np.tan(np.radians(45) / 2)))
    overview_camera(cam)
    renderer.update_scene(data, camera=cam)
    overview = renderer.render()[225:675].copy()
    cam.orthographic = 1
    model.vis.global_.orthographic = 1
    cam.distance, cam.azimuth, cam.elevation = 1., 180., 0.
    center = np.array([.434, -.025, .304])
    cam.lookat[:] = center
    model.vis.global_.fovy = .165
    mj.mjv_updateCamera(model, data, cam, renderer.scene)
    mj.mjv_makeLights(model, data, renderer.scene)
    side = renderer.render().copy()
    cam.elevation = -90
    model.vis.global_.fovy = .212
    mj.mjv_updateCamera(model, data, cam, renderer.scene)
    mj.mjv_makeLights(model, data, renderer.scene)
    top = renderer.render()[225:675].copy()
    blade, shield = model.geom('blade').id, model.geom('shield').id
    for contact in data.contact:
        if blade in contact.geom and shield in contact.geom and contact.dist <= 0:
            dx, dy, dz = contact.pos - center
            mark_contact(side, 400 + dy * 900 / .165, 450 - dz * 900 / .165)
            mark_contact(top, 400 + dy * 900 / .212, 225 + dx * 900 / .212)
    frame = np.hstack((side, np.vstack((overview, top))))
    frame[:, 798:802] = [30, 50, 62]
    frame[448:452, 800:] = [30, 50, 62]
    return frame


def render(folder, template, output, label):
    output.mkdir(parents=True, exist_ok=False)
    model_path = reuse(folder, template, output / 'display_skinned.xml')
    model = mj.MjModel.from_xml_path(str(model_path.resolve()))
    _, trace = load(folder)
    report = read(folder / 'report.json')
    signals = np.load(folder / 'inputs.npz')
    contact_path = folder / 'contact_state.npz'
    contact_state = np.load(contact_path)['samples'] if contact_path.exists() else None
    data = mj.MjData(model)
    model.vis.global_.offwidth, model.vis.global_.offheight = 800, 900
    model.vis.quality.shadowsize = 1024
    model.vis.headlight.ambient[:] = .7
    model.vis.headlight.diffuse[:] = .7
    model.vis.map.znear = .0001
    model.geom_rgba[model.geom('shield').id] = [.03, .9, .76, 1.]
    times = trace['time_s']
    timeline = [(t, 1.) for t in np.arange(0, times[-1] + .25, .04)]
    transfer = np.flatnonzero(trace['phase'] == 'RELEASE_MOVE')
    slow_window = None
    if len(transfer):
        first = transfer[0]
        after = np.flatnonzero((np.arange(len(times)) > first) & (trace['phase'] == 'HOLD'))
        if len(after):
            slow_window = (max(0., times[first] - .25), min(times[-1], times[after[0]] + .3))
            timeline += [(t, .25) for t in np.arange(*slow_window, .01)]
    duration = len(timeline) / 25
    ass = """[Script Info]
ScriptType: v4.00+
PlayResX: 1600
PlayResY: 1060
WrapStyle: 2
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Default,Noto Sans CJK SC,24,&H00FFFFFF,&H00FFFFFF,&H00101820,&H00101820,0,0,0,0,100,100,0,0,1,1,0,7,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    entries = [ass]
    static = [(26, 12, f'{label}  |  三视角接触细节', 30),
              (28, 57, '侧视大图：刀面与护指器、指尖落下', 22),
              (825, 57, '全景', 22), (825, 510, '俯视：三指与刀具位置', 22),
              (28, 1007, '黑色手套为可动外观蒙皮；金圈为回放几何接触点，不是策略输入。', 20),
              (28, 1034, '接触估计不读真实力；仍沿用食材几何规划，真实力只作评估。', 18)]
    failed = [name for name, passed in report.get('checks', {}).items() if not passed]
    if report.get('success'):
        verdict = '该回合：九刀、三次倒手；全部独立检查通过'
    elif failed == ['true_guard_contact']:
        verdict = '该回合：九刀、三次倒手；护指接触占比未达标'
    else:
        verdict = f"该回合：{report['cuts']} 刀、{report['regrasps']} 次倒手；未通过全部检查"
    static.append((28, 88, verdict, 22))
    for x,y,text,size in static: entries.append(text_event(0,duration,x,y,text,size))
    names={'APPROACH':'接近食材','ESTABLISH_SUPPORT':'三指建立支撑','SUPPORT_RETREAT':'保持支撑并退腕','FEED_GUARD':'退腕与跟刀','HOLD_GUARD':'保持支撑',
           'APPROACH_GUIDE':'刀具靠近','FOLLOW_GUARD':'贴近护指器','ALIGN':'护指接触确认','CUT_DOWN':'下刀','SPLIT':'切分','CUT_UP':'提刀','LIFT_CLEAR':'提刀让位',
           'RELEASE_MOVE':'卸载、抬指换位','RESEAT':'缓慢重新落指','SETTLE':'确认支撑','HOLD':'保持支撑','READY':'准备','STOPPED':'停止'}
    for k,(t,speed) in enumerate(timeline):
        i=np.clip(np.searchsorted(times,t,side='right')-1,0,len(times)-1)
        j=np.clip(np.searchsorted(signals['time_s'],t,side='right')-1,0,len(signals['time_s'])-1)
        start,end=k/25,(k+1)/25
        entries.append(text_event(start,end,1220,14,('原速 1×' if speed==1 else '首次倒手 0.25× 慢放'),23,'62DFFF'))
        cuts=sum(e['time_s']<=t for e in report['events'])
        phase=names.get(str(trace['phase'][i]),str(trace['phase'][i]))
        entries.append(text_event(start,end,28,958,f'{cuts}/9 刀   {phase}   |   仿真 {min(t,times[-1]):.3f} s',24))
        estimates=signals['estimated_load_n'][j];references=signals['reference_load_n'][j]
        entries.append(text_event(start,end,825,958,f'三指估计 {estimates[0]:.2f} / {estimates[1]:.2f} / {estimates[2]:.2f} N',22,'FFAA55'))
        entries.append(text_event(start,end,825,991,f'参考 {references[0]:.2f} / {references[1]:.2f} / {references[2]:.2f} N',20,'66BBFF'))
    (output/'captions.ass').write_text(''.join(entries))
    video=output/'three_view.mp4'
    ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1600x1060','-r','25','-i','pipe:0','-an',
                         '-vf',f'ass={output/"captions.ass"}','-c:v','libx264','-preset','fast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(video)],stdin=subprocess.PIPE)
    renderer=mj.Renderer(model,height=900,width=800)
    renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
    renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = False
    cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
    try:
        for k,(t,speed) in enumerate(timeline):
            i=np.clip(np.searchsorted(times,t,side='right')-1,0,len(times)-1)
            data.qpos[:]=trace['qpos'][i];data.qvel[:]=trace['qvel'][i]
            data.mocap_pos[:]=trace['poses'][i,:,:3];data.mocap_quat[:]=trace['poses'][i,:,3:];data.time=times[i]
            mj.mj_forward(model,data)
            canvas=np.full((1060,1600,3),[14,22,33],np.uint8)
            canvas[50:950]=views(renderer,model,data,cam)
            if speed!=1:canvas[:4]=[245,190,56]
            ff.stdin.write(canvas.tobytes())
            if k%100==0:print(f'{label}: {k}/{len(timeline)}',flush=True)
    finally:
        ff.stdin.close();renderer.close();signals.close()
    if ff.wait():raise RuntimeError('Video encode failed')
    write(output/'video_report.json',{'frames':len(timeline),'fps':25,'duration_s':duration,'slow_window_s':slow_window,'slow_speed':.25,
        'layout':'side 800x900, overview 800x450, top 800x450','source_trace_sha256':hashlib.sha256((folder/'rollout.npz').read_bytes()).hexdigest(),
        'skin_geometry_physics_unchanged':True,'source_model':str(template)})
    print(video,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path);parser.add_argument('template',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--label',default='41版')
    a=parser.parse_args();render(a.folder,a.template,a.output,a.label)
