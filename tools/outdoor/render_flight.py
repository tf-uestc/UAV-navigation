"""Publish every actual camera frame on either recorded clock with measured telemetry.

The output uses a variable frame rate. Neither simulation nor wall-time gaps
are edited out. All times in the verification table are relative to frame 0.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import math
import os
import shutil
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .flight_score import score
from navigation_core.storage import write_json

FONT="/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"
NUM="/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BG="#0c1c2a"
INK="#eff7fa"
SUB="#a9bbc9"
NEW="#48dcc1"
AND="#ffc067"
GRID="#2b4252"


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def stream(p):
    return [json.loads(x) for x in p.read_bytes().splitlines()]


def elapsed(rows,k):
    t=np.array([i[k] for i in rows],np.int64)
    if len(t)<2 or np.any(np.diff(t)<=0):
        raise ValueError("non-increasing camera timestamps")
    return (t-t[0])/1.e9


def ms_times(seconds):
    stamps=np.rint(np.asarray(seconds)*1000.).astype(np.int64)
    if len(stamps)<2 or stamps[0]!=0 or np.any(np.diff(stamps)<=0):
        raise ValueError("inadequate timestamp precision")
    return stamps


def encode(folder,files,target,seconds,*,raw=False):
    """Use temporary exposure timestamps only on copies, never touch source files."""
    ms=ms_times(seconds)
    if len(files)!=len(ms) or target.exists():
        raise ValueError("unexpected video length or pre-existing output")
    tmp=folder/"clock"
    tmp.mkdir(exist_ok=True)
    # This FFmpeg build marks the last packet of a timestamped sequence as
    # discard. A terminal repeat supplies duration only for the last real
    # image. Require exactly N decoded frames and verify *every* PTS.
    end=ms[-1]+min(100,max(1,round(float(np.median(np.diff(ms))))))
    stamps=list(ms)+[end]
    for i,(item,t) in enumerate(zip(files+[files[-1]],stamps)):
        path=tmp/("%06d.png"%i)
        shutil.copyfile(item,path)
        epoch=1700000000000000000+int(t)*1_000_000
        os.utime(path,ns=(epoch,epoch))
    work=folder/target.name
    args=["ffmpeg","-nostdin","-hide_banner","-loglevel","error","-f","image2","-ts_from_file","2",
          "-i",str(tmp/"%06d.png"),"-an","-c:v","libx264","-threads","3","-bf","0","-preset","fast",
          "-crf","17" if raw else "18","-pix_fmt","yuv420p","-vsync","vfr","-enc_time_base","1/1000",
          "-video_track_timescale","1000","-movflags","+faststart",str(work)]
    subprocess.run(args,check=True)
    probe=json.loads(subprocess.check_output(["ffprobe","-v","error","-select_streams","v",
              "-show_entries","frame=best_effort_timestamp_time,width,height","-of","json",str(work)]))
    frames=probe["frames"]
    decoded=[float(f["best_effort_timestamp_time"]) for f in frames]
    if len(decoded)!=len(ms) or not np.array_equal(ms_times(decoded),ms):
        raise ValueError("video frame count or timestamps changed")
    expected=(512,512) if raw else (1280,720)
    if any((f["width"],f["height"])!=expected for f in frames):
        raise ValueError("video dimensions")
    work.replace(target)
    return dict(file=target.name,sha256=sha(target),bytes=target.stat().st_size,
                decoded=len(decoded),last_pts_s=decoded[-1],
                max_rounding_ms=float(np.max(np.abs(np.array(decoded)-seconds))*1000.),
                tail_ms=int(end-ms[-1]),first_pts_s=decoded[0],dimensions=list(expected))


def one(rows,key,phase=None):
    hits=[r for r in rows if r["event"]==key and (not phase or r["phase"]==phase)]
    if len(hits)!=1:
        raise ValueError("missing or repeated "+key)
    return hits[0]


def check_detection(run,source,events,query,phase):
    """Rebuild the exact model request from the original lossless exposure."""
    import cv2
    from .grounding import API,LOG,StudyWallet,envelope,payload_for
    row=one(events,"demo_detection",phase)
    exposure=one(events,"demo_exposure",phase)
    i=row["index"]
    if type(i)!=int or not 0<=i<len(source):
        raise ValueError("bad detector exposure index")
    frame=source[i]
    entry=read(run/(phase+"-measurement.json"))
    if (entry["frame"]!=frame or entry["sim_ns"]!=frame["sim_ns"] or
            entry["raw_sha"]!=sha(run/(phase+"-lidar.npz")) or
            any(frame[k]!=exposure.get(k) for k in frame) or frame["sim_ns"]!=row["stamp_ns"]
            or not frame["mono_ns"]<row["received_mono_ns"]<source[-1]["mono_ns"]):
        raise ValueError("unbound detection event")
    rec=read(run/(phase+"-detection.json"))
    image=cv2.imread(str(run/"frames"/frame["file"]))
    expanded=cv2.resize(image,(1024,1024),interpolation=cv2.INTER_CUBIC)
    digest=envelope(API,payload_for(expanded,query))
    if (row["cached"] is not False or rec["query"]!=query or not rec["box"] or
            rec["status"]!="ok" or rec["elapsed_s"]!=row["model_s"] or
            any(rec[k]!=row[k] for k in ("cost_cny","ledger_id","box","status"))):
        raise ValueError("unconfirmed start or arrival receipt")
    if not LOG.is_file():
        raise ValueError("original receipt ledger required")
    StudyWallet(LOG).verify(rec,digest)
    return dict(index=i,digest=digest,ledger_id=rec["ledger_id"],model=rec["model"],
                cost_cny=rec["cost_cny"],time_s=rec["elapsed_s"],box=rec["box"])


class Overlay:
    def __init__(self,run,source,events,telemetry,verified):
        self.run,self.source,self.events=run,source,events
        self.sim=elapsed(source,"sim_ns")
        self.wall=elapsed(source,"mono_ns")
        self.ts=np.array([t["sim_ns"] for t in telemetry],np.int64)
        if np.any(np.diff(self.ts)<0) or self.ts[0]>source[0]["sim_ns"] or self.ts[-1]+125_000_000<source[-1]["sim_ns"]:
            raise ValueError("telemetry does not cover recording")
        self.v=np.linalg.norm(np.array([t["velocity_ned"] for t in telemetry]),axis=1)
        self.t=(self.ts-source[0]["sim_ns"])/1.e9
        self.max_v=max(.8,math.ceil(self.v.max()*10.)/10.)
        self.start=one(events,"demo_detection","start")
        self.finish=one(events,"demo_detection","finish")
        self.goal=one(events,"demo_observation")
        self.when=one(events,"flight_begin")["sim_ns"]
        self.end=one(events,"flight_end")["sim_ns"]
        self.dist=one(events,"demo_surface","start")["range_m"]
        passed={(i["goal"],i["previous"],i["trajectory"]) for i in verified["handover"] if i["moving"]}
        self.joins=[i["ros_ns"] for i in events if i["event"]=="rolling_handover" and
                    (i["goal"],i["previous"],i["trajectory"]) in passed]
        if len(self.joins)!=verified["moving_replans"] or len(passed)!=len(self.joins):
            raise ValueError("unbound moving handover")
        self.brakes=[i["ros_ns"] for i in events if i["event"]=="rolling_brake"]
        self.max_t=self.sim[-1]
        self.x=lambda t:int(762+470*min(1,max(0,t/self.max_t)))
        self.y=lambda v:int(563-115*v/self.max_v)
        self.series=[(self.x(t),self.y(v)) for t,v in zip(self.t,self.v)]
        self.fonts={}
        self.thumbs={}
        for label,row in (("start",self.start),("finish",self.finish)):
            frame=source[row["index"]]
            if frame["sim_ns"]!=row["stamp_ns"]:
                raise ValueError("misaligned VLM exposure")
            with Image.open(run/"frames"/frame["file"]) as im:
                thumb=im.convert("RGB").resize((162,162),Image.Resampling.LANCZOS)
            if row["box"]:
                ImageDraw.Draw(thumb).rectangle([v*.162 for v in row["box"]],outline=AND,width=2)
            self.thumbs[label]=thumb

    def draw(self,index,clock):
        record=self.source[index]
        now,sim=record["mono_ns"],record["sim_ns"]
        num=int(np.searchsorted(self.ts,sim,side="right")-1)
        speed=self.v[num]
        with Image.open(self.run/"frames"/record["file"]) as im:
            left=im.convert("RGB").resize((720,720),Image.Resampling.LANCZOS)
        canvas=Image.new("RGB",(1280,720),BG)
        canvas.paste(left,(0,0))
        d=ImageDraw.Draw(canvas)
        def txt(x,y,label,size=20,color=INK,number=False):
            key=(size,number)
            if key not in self.fonts:
                self.fonts[key]=ImageFont.truetype(NUM if number and Path(NUM).exists() else FONT,size)
            d.text((x,y),label,fill=color,font=self.fonts[key])
        txt(755,22,"CABINLAKE     /     PX4 SITL    +    EGO",17,NEW,True)
        txt(754,53,"识别餐车后连续接近",34)
        d.line((756,116,1246,116),fill=GRID,width=2)
        detected=self.start["received_mono_ns"]<=now
        again=self.finish["received_mono_ns"]<=now
        active=sum(t<=sim for t in self.joins)
        phase=("等待识别" if not detected else "规划观察航点" if sim<self.when else
               "终点悬停" if sim>=self.end else "轨迹跟踪" if speed>=.10 else "准备或低速")
        txt(756,136,phase,24,NEW if speed>=.1 else AND)
        txt(756,183,"实际速度",18,SUB)
        txt(752,206,"%.2f"%speed,46,INK,True)
        txt(894,231,"m/s",17,SUB,True)
        txt(756,277,"飞行中轨迹交接",18,SUB)
        txt(930,271,str(active),27,NEW,True)
        if detected:
            name="finish" if again else "start"
            canvas.paste(self.thumbs[name],(1073,137))
            txt(1071,307,("抵达复核" if again else "首次识别")+" · 原帧",17,AND)
        else:
            d.rectangle((1073,137,1235,299),outline=GRID)
            txt(1099,203,"模型处理中",18,SUB)
        detail="前视相机与激光同步"
        if now>=self.goal["mono_ns"]:
            detail="首次表面斜距 %.2f m   ·   水平预留 4 m"%self.dist
        txt(756,350,detail,19,SUB)
        d.line((756,391,1246,391),fill=GRID,width=2)
        txt(756,402,"速度实测值    m/s",20,INK)
        txt(1064,404,"竖线为轨迹交接",17,NEW)
        for value in (0,.10,self.max_v):
            y=self.y(value)
            d.line((762,y,1232,y),fill=AND if value==.1 else GRID,width=1)
        for t in self.joins:
            if t<=sim:
                x=self.x((t-self.source[0]["sim_ns"])/1.e9)
                d.line((x,448,x,563),fill="#25635f",width=2)
        if num>=1:
            d.line(self.series[:num+1],fill=NEW,width=3)
        x,y=self.series[num]
        d.ellipse((x-4,y-4,x+4,y+4),fill=NEW)
        txt(757,570,"0 s",15,SUB,True)
        txt(1146,570,"%.1f s"%self.max_t,15,SUB,True)
        txt(822,572,"黄线为 0.10 m/s    ·    横轴为仿真时间",15,AND)
        txt(756,610,"仿真 %.2f s     实际经过 %.2f s"%(self.sim[index],self.wall[index]),20)
        mode="按仿真时间 1×" if clock=="sim" else "按实际时间 1×"
        txt(756,658,mode+"    ·    连续原帧    ·    %04d"%index,18,SUB)
        return canvas


def render(run,out,clocks=("wall","sim","raw"),preview=False):
    source=stream(run/"frames.jsonl")
    receipts=stream(run/"events.jsonl")
    trajectory=stream(run/"trajectory.jsonl")
    route=read(run/"route.json")
    sc=score(route,read(run/"attempt.json")["mode"],run)
    if (route["kind"]!="video" or not route["query"].startswith("FoodCart. ") or
            not sc["passed"] or not sc["completed"] or sc["collision"] is not False or
            not sc["moving_replans"] or sc["metrics"]["position_cruise_stops"]!=0 or
            any(r["event"]=="rolling_brake" for r in receipts)):
        raise ValueError("require independently completed video flight "+str(sc["errors"])[:240])
    files=[]
    for i,row in enumerate(source):
        if row["index"]!=i or row["file"]!="%06d.png"%i:
            raise ValueError("out-of-order frame sequence")
        p=run/"frames"/row["file"]
        if sha(p)!=row["sha256"]:
            raise ValueError("altered frame")
        files.append(p)
    if len(files)!=len(list((run/"frames").glob("*.png"))):
        raise ValueError("unlogged exposures")
    confirmations={phase:check_detection(run,source,receipts,route["query"],phase)
                   for phase in ("start","finish")}
    overlay=Overlay(run,source,receipts,trajectory,sc)
    if (overlay.start["received_mono_ns"]>one(receipts,"flight_begin")["mono_ns"] or
            overlay.finish["stamp_ns"]<=overlay.end or
            overlay.start["ledger_id"]==overlay.finish["ledger_id"]):
        raise ValueError("inconsistent live detections")
    if (not overlay.start["box"] or not overlay.finish["box"] or not overlay.joins or
            overlay.start["cached"] or overlay.finish["cached"]):
        raise ValueError("need fresh start and finish model replies and moving handovers")
    out.mkdir(exist_ok=True,parents=True)
    if preview:
        overlay.draw(len(files)//2,"wall").save(out/"preview.png")
        return
    report=dict(run=run.name,frames=len(files),confirmations=confirmations,journal_sha=sha(run/"frames.jsonl"),
                trajectory_sha=sha(run/"trajectory.jsonl"),events_sha=sha(run/"events.jsonl"),
                max_sim_gap_s=float(np.diff(overlay.sim).max()),max_wall_gap_s=float(np.diff(overlay.wall).max()),
                clock_rate=float(overlay.sim[-1]/overlay.wall[-1]),outputs=[])
    for kind in clocks:
        target=out/("approach-"+kind+".mp4")
        with tempfile.TemporaryDirectory(dir=out) as temp:
            tmp=Path(temp)
            sources=files
            if kind!="raw":
                sources=[]
                for i in range(len(files)):
                    f=tmp/("%06d.png"%i)
                    overlay.draw(i,kind).save(f,compress_level=1)
                    sources.append(f)
            values=overlay.sim if kind=="sim" else overlay.wall
            info=encode(tmp,sources,target,values,raw=kind=="raw")
            print(kind,info,flush=True)
            report["outputs"].append(dict(info,clock="sim" if kind=="sim" else "wall"))
    write_json(out/"video.json",report)
    write_json(out/"score.json",sc)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--clocks",choices=("wall","sim","raw"),nargs="+",default=["wall","sim","raw"])
    render(**vars(p.parse_args()))
