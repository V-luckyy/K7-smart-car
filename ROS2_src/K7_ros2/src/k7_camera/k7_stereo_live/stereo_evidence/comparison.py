"""Short paired replay with the unmodified baseline on exactly the same stereo inputs."""
from pathlib import Path
import sys, time, json, threading
import numpy as np
import cv2 as cv
from temporal import Temporal
from viewer_http import camera
from live_preview import _paint

HERE=Path(__file__).resolve().parent

class Comparison:
    def __init__(self):
        self.active=True
        self.rows=[]

    def add(self,pair,seq,t,ok,stats,xyz,out,v,lr,conf,build):
        checks=int(np.sum(v & (~lr | (conf<=0))))+int(np.sum(v!=np.isfinite(out[:,:,2])))
        self.rows.append((pair,seq,t,ok,stats,xyz[:,:,2].copy(),out[:,:,2].copy(),checks))
        if len(self.rows)==26:
            self.active=False
            rows,self.rows=self.rows,[]
            threading.Thread(target=compare,args=(rows,build),daemon=True).start()

def compare(rows,build):
    try:
        engine,_,_=build(HERE/'final.yaml')
        baseline=Temporal(lambda:camera['projection'])
        records=[]
        example=None
        for i,(pair,seq,t,ok,stats,z,output,errors) in enumerate(rows):
            rect,l,r,d,conf,lr,X,v,_=engine.compute(*pair)
            if not ok:
                baseline.apply(t,rect[0],X,v,False)
                continue
            original,_=baseline.apply(t,rect[0],X,v,True)
            if i<10:
                continue
            mask=np.isfinite(z)
            both=v & mask
            diff=np.abs(output[both]-original[:,:,2][both])*1000
            disp_delta=np.abs(engine.fb/z[both]-d[both])
            gray=cv.cvtColor(rect[0],cv.COLOR_BGR2GRAY)
            dark=gray<65
            weak=cv.morphologyEx(gray,cv.MORPH_GRADIENT,engine.texture_kernel)<24
            def count(m):return int(np.count_nonzero(m))
            def delta(m):return count(m&mask)-count(m&v)
            box=np.zeros_like(v)
            box[78:236,140:420]=True
            row=dict(seq=seq,baseline=count(v),regularized=stats['base'],recovered=stats['added'],
                final=count(mask),change=count(mask)-count(v),lost=count(v&~mask),new=count(mask&~v),
                common=count(both),dark_delta=delta(dark),weak_delta=delta(weak),
                center_delta=delta(box),errors=errors,
                changed_over_1px=count(disp_delta>1),median_delta_mm=float(np.median(diff)) if diff.size else None)
            records.append(row)
            if example is None:
                example=(rect[0],original[:,:,2],output,row)
        if records:
            means={k:float(np.mean([r[k] for r in records if r[k] is not None])) for k in records[0] if k!='seq'}
            save_plot(*example)
        else:
            means={}
        summary=dict(frames=len(rows),warmup=10,paired=len(records),means=means,
                     notes='Identical raw captures and geometry gate. Errors count missing LR, nonpositive confidence or changed validity. Deltas compare outputs, not physical ground truth.',records=records)
        (HERE/'paired.json').write_text(json.dumps(summary,allow_nan=False,indent=2))
    except Exception as err:
        (HERE/'paired_error.json').write_text(json.dumps(dict(error=str(err))))

def save_plot(left,old,new,row):
    from PIL import Image,ImageDraw,ImageFont
    old_ok,new_ok=np.isfinite(old),np.isfinite(new)
    gain=-255./(4.-.135)
    panels=[left[:,:,::-1],_paint(old,old_ok,gain,-gain*4)[:,:,::-1],
            _paint(new,new_ok,gain,-gain*4)[:,:,::-1]]
    gray=cv.cvtColor(left,cv.COLOR_BGR2GRAY)
    mask=np.repeat((gray//4+16)[:,:,None],3,axis=2)
    mask[new_ok&~old_ok]=[57,223,179]
    mask[~new_ok&old_ok]=[255,128,89]
    panels.append(mask)
    sheet=Image.new('RGB',(1618,1094),'#0d1620')
    draw=ImageDraw.Draw(sheet)
    def text(x,y,s,size=23,color='#edf5ff'):
        ft=ImageFont.truetype('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',size)
        draw.text((x,y),s,font=ft,fill=color)
    text(26,14,'K7  /  \u540c\u4e00\u5e27\u5b9e\u62cd\u5bf9\u7167     #'+str(row['seq']),32)
    text(1080,22,'\u6709\u6548\u70b9\u51c0\u53d8\u5316    {:+,}'.format(row['change']),27,'#39dfb3')
    for i,(a,b) in enumerate(zip(panels,['\u6821\u6b63\u5de6\u76ee','\u539f\u5341\u5e27\u7248     {:,} \u70b9'.format(row['baseline']),
                       '\u65b0\u7248     {:,} \u70b9'.format(row['final']),'\u6709\u6548\u6df1\u5ea6\u4f4d\u7f6e\u53d8\u5316'])):
        x,y=24+798*(i%2),70+503*(i//2)
        text(x,y,b,25)
        sheet.paste(Image.fromarray(a).resize((770,433),Image.Resampling.NEAREST),(x,y+43))
    text(1110,576,'\u65b0\u589e {:,}'.format(row['new']),23,'#39dfb3')
    text(1340,576,'\u5931\u53bb {:,}'.format(row['lost']),23,'#ff8059')
    text(24,1049,'\u540c\u4e00\u5bf9\u5de6\u53f3\u76ee\u539f\u56fe\uff0c\u6cbf\u7528\u539f\u6807\u5b9a\u548c\u8ddd\u79bb\u8303\u56f4\u3002\u9ed1\u8272\u8868\u793a\u65e0\u6709\u6548\u6df1\u5ea6\uff0c\u70b9\u6570\u53d8\u5316\u4e0d\u4ee3\u8868\u6d4b\u8ddd\u7cbe\u5ea6\u3002',20,'#b7c8da')
    sheet.save(HERE/'comparison.png')
