#!/usr/bin/env python3
"""
Nanobot Vascular Navigation — Environment Node with Magnetic Actuation
ROS 2 Jazzy + RViz2

New additions:
  1. Magnetic field lines radiating from external magnet position
  2. Force vector arrow on robot showing magnetic pull direction
  3. Publishes /bbb/plot_data (Float32MultiArray) for live graphs:
       [arc_pos, mT_required, viscosity, pressure, velocity, progress_%]
  4. Pulsing magnetic field rings around robot scaled by mT
  5. External magnet marker shown outside the body
"""

import rclpy, json, math, random
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, Float32MultiArray
from geometry_msgs.msg import Point

TICK_RATE   = 20.0
ROBOT_D     = 500e-9
ROBOT_VOL   = (4/3)*math.pi*(ROBOT_D/2)**3
CORRECT_KEY = "pH_7.4_adenosine"
NUM_PORES   = 8

# External magnet position (outside body, to the right)
MAGNET_X = 5.5
MAGNET_Y = 0.0   # will track robot Y


def bezier(p0, p1, p2, p3, t):
    u = 1-t
    return (u**3*p0[0]+3*u**2*t*p1[0]+3*u*t**2*p2[0]+t**3*p3[0],
            u**3*p0[1]+3*u**2*t*p1[1]+3*u*t**2*p2[1]+t**3*p3[1])

def bezier_pts(p0,p1,p2,p3,n=22):
    return [bezier(p0,p1,p2,p3,i/(n-1)) for i in range(n)]


VESSEL_CURVES = [
    {"name":"Femoral Artery",    "p0":(-3.2,-5.8),"p1":(-2.8,-5.2),"p2":(-2.2,-4.8),"p3":(-1.6,-4.0),"diameter":8.0,  "viscosity":3.5,"pressure":120,"color":(0.75,0.08,0.08)},
    {"name":"Femoral Artery",    "p0":(-1.6,-4.0),"p1":(-1.2,-3.4),"p2":(-0.6,-3.0),"p3":(-0.1,-2.5),"diameter":8.0,  "viscosity":3.5,"pressure":118,"color":(0.75,0.08,0.08)},
    {"name":"Iliac Artery",      "p0":(-0.1,-2.5),"p1":(0.3,-2.0), "p2":(-0.2,-1.4),"p3":(0.0,-0.8), "diameter":10.0, "viscosity":3.5,"pressure":115,"color":(0.80,0.10,0.08)},
    {"name":"Abdominal Aorta",   "p0":(0.0,-0.8), "p1":(-0.15,-0.2),"p2":(0.15,0.4),"p3":(0.0,1.0),  "diameter":20.0, "viscosity":3.5,"pressure":110,"color":(0.88,0.12,0.08)},
    {"name":"Thoracic Aorta",    "p0":(0.0,1.0),  "p1":(0.6,1.5),  "p2":(0.8,2.0), "p3":(0.5,2.5),  "diameter":25.0, "viscosity":3.6,"pressure":105,"color":(0.90,0.14,0.08)},
    {"name":"Aortic Arch",       "p0":(0.5,2.5),  "p1":(0.7,2.9),  "p2":(0.6,3.3), "p3":(0.5,3.7),  "diameter":22.0, "viscosity":3.7,"pressure":95, "color":(0.85,0.18,0.08)},
    {"name":"Common Carotid",    "p0":(0.5,3.7),  "p1":(0.45,4.1), "p2":(0.3,4.4), "p3":(0.25,4.8), "diameter":6.0,  "viscosity":3.8,"pressure":90, "color":(0.80,0.22,0.08)},
    {"name":"Internal Carotid",  "p0":(0.25,4.8), "p1":(0.2,5.1),  "p2":(0.1,5.3), "p3":(0.05,5.55),"diameter":4.5,  "viscosity":4.0,"pressure":80, "color":(0.70,0.32,0.12)},
    {"name":"Circle of Willis",  "p0":(0.05,5.55),"p1":(0.04,5.70),"p2":(0.02,5.82),"p3":(0.0,5.95),"diameter":3.0,  "viscosity":4.2,"pressure":60, "color":(0.60,0.38,0.18)},
    {"name":"Cerebral Arteriole","p0":(0.0,5.95), "p1":(0.0,6.08), "p2":(0.0,6.18),"p3":(0.0,6.30), "diameter":0.5,  "viscosity":4.5,"pressure":40, "color":(0.50,0.30,0.55)},
    {"name":"Brain Capillary",   "p0":(0.0,6.30), "p1":(0.0,6.42), "p2":(0.0,6.52),"p3":(0.0,6.62), "diameter":0.008,"viscosity":5.0,"pressure":15, "color":(0.40,0.20,0.75)},
]

def _clen(c,n=40):
    pts=bezier_pts(c["p0"],c["p1"],c["p2"],c["p3"],n)
    return sum(math.sqrt((pts[i+1][0]-pts[i][0])**2+(pts[i+1][1]-pts[i][1])**2)
               for i in range(len(pts)-1))

for c in VESSEL_CURVES:
    c["arc_len"] = _clen(c)

TOTAL_ARC = sum(c["arc_len"] for c in VESSEL_CURVES)
_cum = [0.0]
for c in VESSEL_CURVES:
    _cum.append(_cum[-1]+c["arc_len"])
BBB_ARC   = _cum[10]
BRAIN_ARC = _cum[11] if len(_cum)>11 else TOTAL_ARC

def arc_to_xy(arc):
    arc = max(0.0, min(TOTAL_ARC, arc))
    for i,c in enumerate(VESSEL_CURVES):
        if _cum[i] <= arc <= _cum[i+1]:
            t = (arc-_cum[i])/max(1e-9,c["arc_len"])
            x,y = bezier(c["p0"],c["p1"],c["p2"],c["p3"],max(0,min(1,t)))
            return x,y,i
    lc=VESSEL_CURVES[-1]
    return lc["p3"][0],lc["p3"][1],len(VESSEL_CURVES)-1

def seg_at(arc):
    _,_,i = arc_to_xy(arc)
    return VESSEL_CURVES[min(i,len(VESSEL_CURVES)-1)]

def blood_vel(seg):
    d=seg["diameter"]
    if d>=20: return 0.40
    if d>=6:  return 0.25
    if d>=3:  return 0.15
    if d>=0.1:return 0.01
    return 0.001

def stokes(visc,v):
    return 3.0*math.pi*(visc*1e-3)*ROBOT_D*v

def pforce(p,d):
    r=(d*1e-3)/2.0
    return (p*133.322)*math.pi*r**2

def req_mT(seg):
    v=blood_vel(seg)
    fd=stokes(seg["viscosity"],v)
    fp=pforce(seg["pressure"],seg["diameter"])
    return round(min(500.0,(fd+fp)/(ROBOT_VOL*1.0*1.0)*1000.0/1e18*500.0),1)

for c in VESSEL_CURVES:
    c["mT"]=req_mT(c)


class VascularEnv(Node):
    def __init__(self):
        super().__init__("bbb_environment")
        self.pub_m   = self.create_publisher(MarkerArray,      "/bbb/markers",       10)
        self.pub_st  = self.create_publisher(String,           "/bbb/sim_state",     10)
        self.pub_sn  = self.create_publisher(Float32MultiArray,"/bbb/sensor_reading",10)
        self.pub_plt = self.create_publisher(Float32MultiArray,"/bbb/plot_data",      10)
        self.sub_c   = self.create_subscription(
            String, "/bbb/robot_cmd", self._on_cmd, 10)

        self.arc      = 0.05
        self.adhesion = False
        self.delivered= False
        self.started  = False
        self.t        = 0.0
        self.trail    = []
        self.pores    = self._gen_pores()
        self.last_seg = ""
        # History for graph
        self.hist_mT   = []
        self.hist_visc = []
        self.hist_arc  = []

        self.timer = self.create_timer(1.0/TICK_RATE, self._tick)
        self.get_logger().info(
            "Vascular Env ready — RViz2: /bbb/markers\n"
            "Graph topics: /bbb/plot_data\n"
            "Run: ros2 run rqt_plot rqt_plot /bbb/plot_data/data[1] /bbb/plot_data/data[2]")

    def _gen_pores(self):
        ci=random.randint(0,NUM_PORES-1)
        return [{"id":i,"offset":-0.28+i*(0.56/(NUM_PORES-1)),
                 "correct":i==ci,"open":False,
                 "ph":round(7.4+random.uniform(-0.4,0.4),2),
                 "conc":round(1.0 if i==ci else random.uniform(0.05,0.4),2)}
                for i in range(NUM_PORES)]

    def _on_cmd(self,msg):
        try: cmd=json.loads(msg.data)
        except: return
        if not self.started:
            self.started=True
            self.get_logger().info("Simulation STARTED!")
        seg=seg_at(self.arc)
        action=cmd.get("action","move")
        mT_a=cmd.get("mT_applied",seg["mT"]*1.1)
        eff=min(1.0,mT_a/max(seg["mT"],0.1))
        vb=blood_vel(seg)
        if action=="move" and not self.delivered:
            self.adhesion=cmd.get("adhesion",False)
            delta=cmd.get("delta",0.0)
            drag=0.0 if self.adhesion else 1.0
            if delta>0:
                self.arc=min(TOTAL_ARC,self.arc+delta*eff+drag*vb*0.012)
            else:
                self.arc=max(0.0,self.arc+delta*eff)
            x,y,_=arc_to_xy(self.arc)
            self.trail.append([x,y])
            if len(self.trail)>600: self.trail.pop(0)
        elif action=="emit_key":
            if abs(self.arc-BBB_ARC)<0.5:
                for p in self.pores:
                    if p["correct"] and not p["open"]:
                        p["open"]=True
                        self.get_logger().info(f"Pore {p['id']} OPENED!")
        elif action=="cross" and not self.delivered:
            if abs(self.arc-BBB_ARC)<0.5 and any(p["open"] for p in self.pores):
                self.arc=BRAIN_ARC
                self.delivered=True
                self.get_logger().info("PAYLOAD DELIVERED!")

    def _tick(self):
        self.t+=1.0/TICK_RATE
        seg=seg_at(self.arc)
        x,y,_=arc_to_xy(self.arc)
        mT=seg["mT"]
        visc=seg["viscosity"]
        pct=self.arc/TOTAL_ARC*100

        if seg["name"]!=self.last_seg:
            self.get_logger().info(
                f"[{seg['name']}] d={seg['diameter']}mm "
                f"η={visc}mPa·s P={seg['pressure']}mmHg → {mT}mT")
            self.last_seg=seg["name"]

        # History for graphs (keep last 200 points)
        self.hist_mT.append(mT)
        self.hist_visc.append(visc)
        self.hist_arc.append(round(pct,1))
        if len(self.hist_mT)>200:
            self.hist_mT.pop(0)
            self.hist_visc.pop(0)
            self.hist_arc.pop(0)

        # Sensor
        sn=Float32MultiArray()
        sn.data=[7.35,0.0,float(mT),float(visc)]
        self.pub_sn.publish(sn)

        # Plot data: [arc%, mT, viscosity, pressure, velocity, diameter]
        pd=Float32MultiArray()
        pd.data=[float(pct), float(mT), float(visc),
                 float(seg["pressure"]), float(blood_vel(seg)*100),
                 float(seg["diameter"])]
        self.pub_plt.publish(pd)

        # State
        st=String()
        st.data=json.dumps({
            "arc_pos":round(self.arc,3),"robot_xy":[round(x,3),round(y,3)],
            "delivered":self.delivered,"started":self.started,
            "adhesion":self.adhesion,"seg_name":seg["name"],
            "mT_required":mT,"viscosity":visc,
            "pressure":seg["pressure"],"diameter":seg["diameter"],
            "bbb_arc":BBB_ARC,"pores":self.pores,"time":round(self.t,2),
        })
        self.pub_st.publish(st)
        self._rviz(x,y,seg,mT,visc,pct)

    def _mk(self,ns,mid,mtype):
        m=Marker()
        m.header.frame_id="map"
        m.header.stamp=self.get_clock().now().to_msg()
        m.ns,m.id,m.type,m.action=ns,mid,mtype,Marker.ADD
        m.pose.orientation.w=1.0
        return m

    def _rviz(self,rx,ry,cur_seg,mT,visc,pct):
        ma=MarkerArray()
        mid=0

        # ── Vessel tubes (curvy Bezier) ───────────────────────────────────────
        for ci,c in enumerate(VESSEL_CURVES):
            r,g,b=c["color"]
            vis_w=max(0.06,min(0.88,c["diameter"]*0.033))
            active=(c["name"]==cur_seg["name"])
            pts=bezier_pts(c["p0"],c["p1"],c["p2"],c["p3"],22)

            vm=self._mk("vessels",mid,Marker.LINE_STRIP);mid+=1
            for px,py in pts:
                p=Point();p.x=px;p.y=py;vm.points.append(p)
            vm.scale.x=vis_w
            vm.color.r,vm.color.g,vm.color.b=r,g,b
            vm.color.a=1.0 if active else 0.82
            ma.markers.append(vm)

            # Viscosity glow
            vf=(c["viscosity"]-3.5)/1.5
            if vf>0.04:
                vg=self._mk("visc_glow",mid,Marker.LINE_STRIP);mid+=1
                for px,py in pts:
                    p=Point();p.x=px;p.y=py;vg.points.append(p)
                vg.scale.x=vis_w*2.2
                vg.color.r=1.0; vg.color.g=max(0.0,0.7-vf*0.5)
                vg.color.b=0.0; vg.color.a=vf*0.28
                ma.markers.append(vg)

            # Flow arrows (count scales with diameter)
            n_arr=max(2,min(12,int(c["diameter"]*0.5)))
            for k in range(n_arr):
                t1=(k+0.2)/n_arr; t2=(k+0.65)/n_arr
                ax1,ay1=bezier(c["p0"],c["p1"],c["p2"],c["p3"],t1)
                ax2,ay2=bezier(c["p0"],c["p1"],c["p2"],c["p3"],t2)
                fa=self._mk("flow_arrows",mid,Marker.ARROW);mid+=1
                fp1=Point();fp1.x=ax1;fp1.y=ay1
                fp2=Point();fp2.x=ax2;fp2.y=ay2
                fa.points=[fp1,fp2]
                aw=vis_w*0.22
                fa.scale.x=aw; fa.scale.y=aw*1.8; fa.scale.z=aw*1.8
                fa.color.r=0.8+vf*0.2; fa.color.g=0.5-vf*0.3
                fa.color.b=0.5-vf*0.3; fa.color.a=0.55+vf*0.25
                ma.markers.append(fa)

        # ── Labels ────────────────────────────────────────────────────────────
        for li,c in enumerate(VESSEL_CURVES):
            mx,my=bezier(c["p0"],c["p1"],c["p2"],c["p3"],0.5)
            lm=self._mk("seg_labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
            side=0.9 if li%2==0 else -2.2
            lm.pose.position.x=mx+side; lm.pose.position.y=my
            lm.pose.position.z=0.1; lm.scale.z=0.18
            lm.color.r,lm.color.g,lm.color.b,lm.color.a=1.0,1.0,1.0,0.9
            lm.text=c["name"]
            ma.markers.append(lm)

        # Physics labels
        for li in range(0,len(VESSEL_CURVES),2):
            c=VESSEL_CURVES[li]
            mx,my=bezier(c["p0"],c["p1"],c["p2"],c["p3"],0.5)
            pl=self._mk("physics",mid,Marker.TEXT_VIEW_FACING);mid+=1
            pl.pose.position.x=mx-2.0; pl.pose.position.y=my
            pl.pose.position.z=0.0; pl.scale.z=0.14
            mt=c["mT"]
            if mt<100:   pl.color.r,pl.color.g,pl.color.b=0.2,1.0,0.3
            elif mt<300: pl.color.r,pl.color.g,pl.color.b=1.0,0.75,0.0
            else:        pl.color.r,pl.color.g,pl.color.b=1.0,0.25,0.2
            pl.color.a=0.9
            pl.text=f"η={c['viscosity']}\nP={c['pressure']}\n{mt:.0f}mT"
            ma.markers.append(pl)

        # ── Injection arrow ───────────────────────────────────────────────────
        inj=self._mk("injection",mid,Marker.ARROW);mid+=1
        ip1=Point();ip1.x=-3.8;ip1.y=-5.8
        ip2=Point();ip2.x=-3.3;ip2.y=-5.8
        inj.points=[ip1,ip2]
        inj.scale.x=0.07;inj.scale.y=0.16;inj.scale.z=0.16
        inj.color.r,inj.color.g,inj.color.b,inj.color.a=0.2,0.9,1.0,1.0
        ma.markers.append(inj)

        injl=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
        injl.pose.position.x=-4.5;injl.pose.position.y=-5.8
        injl.pose.position.z=0.3;injl.scale.z=0.20
        injl.color.r,injl.color.g,injl.color.b,injl.color.a=0.2,0.9,1.0,1.0
        injl.text="Injection\n(Femoral)"
        ma.markers.append(injl)

        # ── BBB wall ──────────────────────────────────────────────────────────
        bbbp=VESSEL_CURVES[10]["p3"]
        bw=self._mk("bbb_wall",mid,Marker.CUBE);mid+=1
        bw.pose.position.x=bbbp[0];bw.pose.position.y=bbbp[1]
        bw.scale.x=0.05;bw.scale.y=0.65;bw.scale.z=0.3
        bw.color.r,bw.color.g,bw.color.b,bw.color.a=1.0,0.65,0.0,1.0
        ma.markers.append(bw)
        bl=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
        bl.pose.position.x=bbbp[0]+0.5;bl.pose.position.y=bbbp[1]
        bl.pose.position.z=0.3;bl.scale.z=0.18
        bl.color.r,bl.color.g,bl.color.b,bl.color.a=1.0,0.85,0.0,1.0
        bl.text="Blood-Brain\nBarrier"
        ma.markers.append(bl)

        # ── Pores ─────────────────────────────────────────────────────────────
        for pore in self.pores:
            px=bbbp[0]+0.03;py=bbbp[1]+pore["offset"]
            pm=self._mk("pores",mid,Marker.SPHERE);mid+=1
            pm.pose.position.x=px;pm.pose.position.y=py
            sz=0.05+pore["conc"]*0.09
            pm.scale.x=pm.scale.y=pm.scale.z=sz
            if pore["open"]:   pm.color.r,pm.color.g,pm.color.b,pm.color.a=0.0,1.0,0.4,1.0
            elif pore["correct"]: pm.color.r,pm.color.g,pm.color.b,pm.color.a=1.0,0.7,0.0,0.9
            else: pm.color.r,pm.color.g,pm.color.b,pm.color.a=0.3,0.3,0.6,0.7
            ma.markers.append(pm)

        # ── Brain sphere ──────────────────────────────────────────────────────
        bep=VESSEL_CURVES[-1]["p3"]
        brs=self._mk("brain",mid,Marker.SPHERE);mid+=1
        brs.pose.position.x=bep[0];brs.pose.position.y=bep[1]+0.4
        brs.scale.x=brs.scale.y=brs.scale.z=0.75
        brs.color.r,brs.color.g,brs.color.b,brs.color.a=0.9,0.3,0.3,0.25
        ma.markers.append(brs)
        brl=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
        brl.pose.position.x=bep[0]+0.6;brl.pose.position.y=bep[1]+0.4
        brl.pose.position.z=0.3;brl.scale.z=0.20
        brl.color.r,brl.color.g,brl.color.b,brl.color.a=0.9,0.35,0.35,1.0
        brl.text="Brain / Target"
        ma.markers.append(brl)

        # ══════════════════════════════════════════════════════════════════════
        # MAGNETIC ACTUATION VISUALISATION
        # ══════════════════════════════════════════════════════════════════════

        # Magnet Y tracks robot Y so field lines always point toward robot
        mag_x = MAGNET_X
        mag_y = ry

        # ── External magnet body ──────────────────────────────────────────────
        mm=self._mk("magnet_body",mid,Marker.CUBE);mid+=1
        mm.pose.position.x=mag_x; mm.pose.position.y=mag_y
        mm.scale.x=0.4; mm.scale.y=0.7; mm.scale.z=0.4
        mm.color.r,mm.color.g,mm.color.b,mm.color.a=0.2,0.3,0.9,0.95
        ma.markers.append(mm)

        # Magnet label
        mml=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
        mml.pose.position.x=mag_x+0.5; mml.pose.position.y=mag_y
        mml.pose.position.z=0.5; mml.scale.z=0.22
        mml.color.r,mml.color.g,mml.color.b,mml.color.a=0.4,0.5,1.0,1.0
        mml.text=f"Ext. Magnet\n{mT:.0f} mT"
        ma.markers.append(mml)

        # North/South pole markers
        for pole_dy,pole_label,pc in [(0.35,"N",(1.0,0.2,0.2)),(-0.35,"S",(0.2,0.2,1.0))]:
            ps=self._mk("magnet_poles",mid,Marker.SPHERE);mid+=1
            ps.pose.position.x=mag_x; ps.pose.position.y=mag_y+pole_dy
            ps.scale.x=ps.scale.y=ps.scale.z=0.18
            ps.color.r,ps.color.g,ps.color.b,ps.color.a=pc[0],pc[1],pc[2],1.0
            ma.markers.append(ps)
            psl=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
            psl.pose.position.x=mag_x+0.25; psl.pose.position.y=mag_y+pole_dy
            psl.pose.position.z=0.3; psl.scale.z=0.18
            psl.color.r,psl.color.g,psl.color.b,psl.color.a=pc[0],pc[1],pc[2],1.0
            psl.text=pole_label
            ma.markers.append(psl)

        # ── Magnetic field lines (from magnet toward robot) ───────────────────
        # Number of field lines scales with mT strength
        n_field_lines = max(3, min(12, int(mT/40)))
        for k in range(n_field_lines):
            # Spread lines vertically around the magnet face
            offset = (k - n_field_lines/2) * (0.6/n_field_lines)
            # Field line goes from magnet face → robot position
            fl=self._mk("field_lines",mid,Marker.ARROW);mid+=1
            fp1=Point(); fp1.x=mag_x-0.2; fp1.y=mag_y+offset
            fp2=Point(); fp2.x=rx+0.15;   fp2.y=ry+offset*0.3
            fl.points=[fp1,fp2]
            # Line width scales with mT strength
            lw=max(0.015, mT/500.0*0.08)
            fl.scale.x=lw; fl.scale.y=lw*2.5; fl.scale.z=lw*2.5
            # Colour: blue (low mT) → purple → red (high mT)
            frac=mT/500.0
            fl.color.r=frac*0.9; fl.color.g=0.1; fl.color.b=1.0-frac*0.7
            fl.color.a=0.5+frac*0.35
            ma.markers.append(fl)

        # ── Magnetic force vector on robot (thick arrow) ──────────────────────
        fv=self._mk("force_vector",mid,Marker.ARROW);mid+=1
        # Arrow points from robot toward magnet direction
        dx=mag_x-rx; dy=mag_y-ry
        dist=math.sqrt(dx*dx+dy*dy)+1e-9
        # Scale arrow length with mT
        arrow_len=0.2+mT/500.0*0.6
        fv_p1=Point(); fv_p1.x=rx;            fv_p1.y=ry
        fv_p2=Point(); fv_p2.x=rx+dx/dist*arrow_len; fv_p2.y=ry+dy/dist*arrow_len
        fv.points=[fv_p1,fv_p2]
        fv.scale.x=0.06; fv.scale.y=0.14; fv.scale.z=0.14
        frac=mT/500.0
        fv.color.r=frac; fv.color.g=1.0-frac; fv.color.b=0.2
        fv.color.a=0.95
        ma.markers.append(fv)

        # Force label
        fvl=self._mk("labels",mid,Marker.TEXT_VIEW_FACING);mid+=1
        fvl.pose.position.x=rx+dx/dist*arrow_len+0.2
        fvl.pose.position.y=ry+dy/dist*arrow_len
        fvl.pose.position.z=0.3; fvl.scale.z=0.16
        fvl.color.r,fvl.color.g,fvl.color.b,fvl.color.a=frac,1.0-frac,0.2,1.0
        fvl.text=f"F_mag={mT:.0f}mT"
        ma.markers.append(fvl)

        # ── Pulsing magnetic rings around robot ───────────────────────────────
        # 3 rings, each at different phase, radius scales with mT
        for ring_i in range(3):
            phase=self.t*3.0 + ring_i*2.09   # 2π/3 apart
            pulse=0.5+0.3*math.sin(phase)
            ring_r=max(0.1, mT/500.0*0.5*pulse)
            rng=self._mk("mag_rings",mid,Marker.CYLINDER);mid+=1
            rng.pose.position.x=rx; rng.pose.position.y=ry
            rng.pose.position.z=-0.05
            rng.scale.x=ring_r*2; rng.scale.y=ring_r*2; rng.scale.z=0.01
            frac=mT/500.0
            rng.color.r=frac*0.8; rng.color.g=0.3; rng.color.b=1.0-frac*0.6
            rng.color.a=0.25*(1-ring_i*0.08)
            ma.markers.append(rng)

        # ── Robot sphere ──────────────────────────────────────────────────────
        rm=self._mk("robot",mid,Marker.SPHERE);mid+=1
        rm.pose.position.x=rx; rm.pose.position.y=ry
        rm.scale.x=rm.scale.y=rm.scale.z=0.16
        if self.delivered:   rm.color.r,rm.color.g,rm.color.b,rm.color.a=0.0,1.0,0.4,1.0
        elif self.adhesion:  rm.color.r,rm.color.g,rm.color.b,rm.color.a=0.0,0.8,1.0,1.0
        else:                rm.color.r,rm.color.g,rm.color.b,rm.color.a=0.3,0.9,1.0,1.0
        ma.markers.append(rm)

        rl=self._mk("robot_lbl",mid,Marker.TEXT_VIEW_FACING);mid+=1
        rl.pose.position.x=rx+0.25; rl.pose.position.y=ry
        rl.pose.position.z=0.25; rl.scale.z=0.15
        rl.color.r,rl.color.g,rl.color.b,rl.color.a=0.2,1.0,1.0,1.0
        rl.text=f"Bot {int(pct)}%\n{mT:.0f}mT"
        ma.markers.append(rl)

        # ── Robot trail ───────────────────────────────────────────────────────
        if len(self.trail)>1:
            trl=self._mk("trail",mid,Marker.LINE_STRIP);mid+=1
            for pt in self.trail[-200:]:
                p=Point();p.x,p.y=pt;trl.points.append(p)
            trl.scale.x=0.08
            trl.color.r,trl.color.g,trl.color.b,trl.color.a=0.1,1.0,0.5,0.85
            ma.markers.append(trl)

        # ── PAUSED text ───────────────────────────────────────────────────────
        if not self.started:
            pm2=self._mk("paused",mid,Marker.TEXT_VIEW_FACING);mid+=1
            pm2.pose.position.x=-1.0; pm2.pose.position.y=0.0
            pm2.pose.position.z=1.0; pm2.scale.z=0.4
            pm2.color.r,pm2.color.g,pm2.color.b,pm2.color.a=1.0,0.85,0.0,1.0
            pm2.text="PAUSED\nPress W to Start"
            ma.markers.append(pm2)

        # ── HUD ───────────────────────────────────────────────────────────────
        hud=self._mk("hud",mid,Marker.TEXT_VIEW_FACING);mid+=1
        hud.pose.position.x=-5.5; hud.pose.position.y=5.0
        hud.pose.position.z=0.5; hud.scale.z=0.22
        hud.color.r,hud.color.g,hud.color.b,hud.color.a=0.85,0.95,1.0,1.0
        st2="RUNNING" if self.started else "PAUSED"
        hud.text=(
            f"STATUS : {st2}\n"
            f"Segment: {cur_seg['name']}\n"
            f"Diam   : {cur_seg['diameter']}mm\n"
            f"Visc   : {visc} mPa.s\n"
            f"Pressure:{cur_seg['pressure']} mmHg\n"
            f"Mag.mT : {mT:.1f} mT\n"
            f"Prog   : {int(pct)}%\n"
            f"W=Fwd S=Bwd E=Key C=Cross"
        )
        ma.markers.append(hud)

        # ── Delivered ─────────────────────────────────────────────────────────
        if self.delivered:
            pulse=0.4+0.15*abs(math.sin(self.t*4))
            dm=self._mk("delivered",mid,Marker.SPHERE);mid+=1
            dm.pose.position.x=bep[0];dm.pose.position.y=bep[1]+0.4
            dm.scale.x=dm.scale.y=dm.scale.z=pulse
            dm.color.r,dm.color.g,dm.color.b,dm.color.a=0.0,1.0,0.4,0.9
            ma.markers.append(dm)
            dl=self._mk("del_txt",mid,Marker.TEXT_VIEW_FACING);mid+=1
            dl.pose.position.x=bep[0]+0.7;dl.pose.position.y=bep[1]+0.4
            dl.pose.position.z=0.6;dl.scale.z=0.35
            dl.color.r,dl.color.g,dl.color.b,dl.color.a=0.0,1.0,0.4,1.0
            dl.text="PAYLOAD\nDELIVERED!"
            ma.markers.append(dl)

        self.pub_m.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node=VascularEnv()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    main()
