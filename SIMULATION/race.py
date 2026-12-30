"""Race supervision and evaluation only. No sensor policy calls."""
import math
import numpy as np
from adapter import translate


class Race:
    def reset_race(self):
        self.mission = 'READY'
        self.reason = 'reset'
        self.flags = dict(first_corner_completed=False, red_cone_spawned=self.lap==2,
                          lane_change_zone_completed=False, obstacle_vehicles_spawned=self.lap==2,
                          lap1_completed=False)
        self.timeline = []
        self.checker_at = None
        self.ir_total = None
        self.valid_route = True
        self.obstacle_lanes = set()
        self.crossed_start = False
        self.refresh = False
        self.auto_green = self.events['green_after_stop_s'] is not None

    def event(self,name,reason,state=None):
        if state:
            self.mission = state
        self.reason = reason
        row = dict(t=self.t, event=name, reason=reason, mission=self.mission, lap=self.lap,
                   pose=self.pose(), rear_edge=self.trailing(self.pose()), signal=self.signal,
                   objects=len(self.objects), speed=float(self.obs['linear_vels_x'][0]))
        self.timeline.append(row)
        if self.log:
            self.log.append('events',**row)

    def begin(self):
        self.lap_start = self.t
        self.event('start','operator input',f'LAP{self.lap}_RUNNING')

    def set_signal(self,color):
        if color not in ('red','yellow','green'):
            raise ValueError('unknown signal')
        if self.scenario==3 and self.mission=='WAIT_GREEN' and color=='yellow':
            return
        if color==self.signal or self.finished:
            return
        self.signal = color
        self.refresh = True
        self.event('signal_'+color,'light change')
        if color=='green' and self.scenario==3 and self.mission=='WAIT_GREEN':
            if not self.in_box() or abs(self.obs['linear_vels_x'][0])>.001:
                self.valid_route = False
                self.event('early_departure','left before green','RACE_FAILED')
                return
            self.lap = 2
            self.lap_start = self.t
            self.crossed_start = False
            self.event('lap2_start','green after stop','LAP2_RUNNING')

        if self.mode=='paused' or self.mission=='LAP2_RUNNING':
            self.sample()

    def trailing(self,pose):
        # Leftmost and highest points of the two rear bumper corners.
        v = self.c['vehicle']
        x,y,a = translate(pose,-v['length']/2)
        return x-abs(math.sin(a))*v['width']/2, y+abs(math.cos(a))*v['width']/2

    def spawn(self,old):
        if self.lap!=1 or not self.crossed_start:
            return
        tr = self.track
        pose = self.pose()
        x,y,a = pose
        ox,oy = self.trailing(old)
        rx,ry = self.trailing(pose)
        corner = tr.h-tr.r-self.events['corner_exit_offset_m']
        end = tr.end+self.events['passing_exit_offset_m']
        if (not self.flags['first_corner_completed'] and oy>=corner>ry
                and 0<=x<=tr.l and math.sin(a)<0):
            self.flags['first_corner_completed'] = True
            self.event('first_corner_completed','rear cleared upper left')
            self.objects.extend(o for o in self.full if o.get('role')=='red_marker')
            self.flags['red_cone_spawned'] = True
            self.refresh = True
            self.event('red_cone_spawned','corner exit')
            self.set_signal('red')
        if (not self.flags['lane_change_zone_completed'] and ox<=end<rx
                and 0<=y<=tr.b+tr.l and math.cos(a)>0):
            self.flags['lane_change_zone_completed'] = True
            self.event('lane_change_zone_completed','rear cleared passing zone')
            self.objects.extend(self.obstacles)
            self.flags['obstacle_vehicles_spawned'] = True
            self.refresh = True
            self.event('obstacle_vehicles_spawned','passing exit')

    def box(self):
        tr = self.track
        half = self.c['track']['line_width']/2
        return (tr.finish_x+tr.start_board_offset+tr.l/4, tr.stop_x-half,
                tr.h-tr.l+half, tr.h-half)

    def in_box(self):
        lo,hi,bottom,top = self.box()
        x,y,a = self.pose()
        v = self.c['vehicle']
        c,s = abs(math.cos(a)),abs(math.sin(a))
        dx = (v['length']*c+v['width']*s)/2
        dy = (v['length']*s+v['width']*c)/2
        return math.cos(a)<0 and lo<=x-dx and x+dx<=hi and bottom<=y-dy and y+dy<=top

    def gates(self,old,new):
        tr = self.track
        x,y = new[:2]
        def crossing(axis,line):
            return self.t-(new[axis]-line)/(new[axis]-old[axis])/90
        if self.lap==2 and self.zone_start is None and old[1]<tr.zone_start_y<=y and tr.w-tr.l<=x<=tr.w:
            self.zone_start = crossing(1,tr.zone_start_y)
            if self.mission!='LAP2_OBSTACLES_CLEARED':
                self.valid_route = False
            self.event('ir40','entered timed section','LAP2_SPEED_ZONE')
        if self.zone_start is not None and self.zone_time is None and old[0]>tr.stop_x>=x and tr.h-tr.l<=y<=tr.h:
            self.zone_time = crossing(0,tr.stop_x)-self.zone_start
            self.zone_pass = self.zone_time>=self.c['mission']['speed_zone_min_seconds']
            self.event('ir80','pass' if self.zone_pass else 'under minimum','LAP2_FINISH_APPROACH')
        if not (old[0]>tr.finish_x>=x and tr.h-tr.l<=y<=tr.h):
            return
        t = crossing(0,tr.finish_x)
        if not self.crossed_start:
            self.crossed_start = True
            if self.checker_at is None:
                self.checker_at = t
            self.event('checker_start','outbound crossing')
        elif self.lap==2 and self.zone_time is not None:
            self.lap_times[2] = t-self.lap_start
            self.ir_total = t-self.checker_at
            self.lap_count += 1
            self.event('checker_finish','checkerboard IR','LAP2_BRAKING')
            if self.mode!='demo':
                self.finished = True
                self.event('finish','checkerboard IR','RACE_FINISHED')
                self.stop('finish')
        elif self.lap==1 and self.mission=='LAP1_FINISH_APPROACH':
            self.valid_route = False
            self.event('missed_stop','crossed stop box','RACE_FAILED')

    def lap2_progress(self,x,y):
        tr = self.track
        if not self.crossed_start:
            return
        if self.mission=='LAP2_RUNNING' and 3.3<y<tr.h-tr.l and 1.33<x<2.1:
            self.event('cone_entry','turned off upper lane','LAP2_CONE_ZONE')
        elif self.mission=='LAP2_CONE_ZONE' and y<2.6 and 1.1<x<1.85:
            self.event('cone_pass','passed red cone and reached corridor middle','LAP2_CONE_PASS')
        elif self.mission=='LAP2_CONE_PASS' and 0<x<tr.l and 1.67<y<2.2:
            self.event('track_return','left lane','LAP2_TRACK_RETURN')
        elif self.mission=='LAP2_TRACK_RETURN' and tr.start<x<tr.end and 0<y<tr.b+tr.l:
            self.event('obstacle_entry','passing segment','LAP2_OBSTACLE_ZONE')
        elif self.mission=='LAP2_OBSTACLE_ZONE' and 0<y<tr.b+tr.l:
            self.obstacle_lanes.add(y<tr.b)
            if self.trailing(self.pose())[0]>tr.end:
                self.valid_route &= len(self.obstacle_lanes)>=len({o['y']<tr.b for o in self.obstacles})
                self.event('obstacle_exit','rear cleared segment','LAP2_OBSTACLES_CLEARED')

    def update_mission(self):
        x,y,a = self.pose()
        i = int(np.argmin(np.linalg.norm(self.path-[x,y],axis=1)))
        n = len(self.path)
        self.progress += (i-self.last_index+n//2)%n-n//2
        self.last_index = i
        if self.collision or self.finished:
            return
        if self.lap==2:
            if self.mission=='LAP2_BRAKING' and abs(self.obs['linear_vels_x'][0])<.0001 and self.bridge.command==(90,90):
                self.finished = True
                self.event('finish','stationary after finish','RACE_FINISHED')
                self.stop('finish')
            else:
                self.lap2_progress(x,y)
            return
        if (self.mission=='LAP1_RUNNING' and self.progress>.8*n and
                self.flags['first_corner_completed'] and self.flags['lane_change_zone_completed']
                and y>=self.track.h-self.track.l and x<=self.track.stop_x+1.2 and math.cos(a)<0):
            self.event('approach','return straight','LAP1_FINISH_APPROACH')
        if (self.mission=='LAP1_FINISH_APPROACH' and self.valid_route and self.signal=='red' and self.in_box()
                and abs(self.obs['linear_vels_x'][0])<.0001 and self.bridge.command==(90,90)):
            self.flags['lap1_completed'] = True
            self.lap_count = 1
            self.stop_since = self.t
            self.lap_times[1] = self.t-self.lap_start
            self.event('lap1_stop','stationary in red box','WAIT_GREEN')
            if self.scenario==1:
                self.finished = True
                self.stop('lap1_complete')
        if self.mission=='WAIT_GREEN' and self.scenario==3:
            if not self.in_box() or abs(self.obs['linear_vels_x'][0])>.001:
                self.valid_route = False
                self.event('early_departure','movement before green','RACE_FAILED')
            elif self.auto_green and self.t-self.stop_since>=self.events['green_after_stop_s']:
                self.set_signal('green')
