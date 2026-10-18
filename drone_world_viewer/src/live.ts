import {Euler,Quaternion,MathUtils,Vector3} from 'three';
import {finite,type Position,type Row} from './replay';
export interface LiveSample {pos:Position|null;q:Quaternion|null;mode:string;health:Row|null;hold:Row|null;ir:Row|null}
export class LiveTelemetry {
  private origin:number[]|null=null;
  private latest:unknown=null;
  private received=-Infinity;
  accept(packet:unknown, now:number){
    const p=packet as Record<string,unknown>;
    if(!p||p.version!==1||p.type!=='world_telemetry'||!finite(p.server_time))throw Error('Incompatible world telemetry stream.');
    this.latest=p;this.received=now;
  }
  sample(now:number):LiveSample {
    const empty:LiveSample={pos:null,q:null,mode:'unavailable',health:null,hold:null,ir:null};
    if(now-this.received>1)return empty;
    const p=this.latest as {server_time:number;connected:boolean;attitude:Record<string,number>|null;position:Record<string,number>|null;beacon:Record<string,unknown>|null}|null;
    if(!p?.connected||!p.attitude)return empty;
    const a=p.attitude;
    // Include elapsed browser time so repeated stale snapshots cannot stay fresh.
    const fresh=(stamp:unknown)=>finite(stamp)&&p.server_time-stamp>=0&&p.server_time-stamp+(now-this.received)<=1;
    if(!fresh(a.received_at)||![a.roll_deg,a.pitch_deg,a.yaw_deg].every(finite))return empty;
    const q=new Quaternion().setFromEuler(new Euler(MathUtils.degToRad(a.roll_deg),MathUtils.degToRad(a.pitch_deg),MathUtils.degToRad(a.yaw_deg),'ZYX'));
    let pos:Position|null=null;const v=p.position;
    if(v&&fresh(v.received_at)&&[v.n,v.e,v.d,v.vn,v.ve,v.vd].every(finite)){
      this.origin??=[v.n,v.e,v.d];
      pos={t:now,x:v.n-this.origin[0],y:v.e-this.origin[1],z:v.d-this.origin[2],vx:v.vn,vy:v.ve,vz:v.vd,xy_valid:1,z_valid:1,v_xy_valid:1,segment:0};
    }
    const b=p.beacon;let ir:Row|null=null;
    if(b&&fresh(b.received_monotonic)) ir={t:now,valid:b.valid===true,spot_score:finite(b.spot_score)?b.spot_score:null};
    let hold:Row|null=null;
    if(ir?.valid&&b&&finite(b.height_m)&&b.height_m>0&&finite(b.angle_x_rad)&&finite(b.angle_y_rad)&&Math.abs(b.angle_x_rad)<Math.PI/2&&Math.abs(b.angle_y_rad)<Math.PI/2){
      // Camera bearings are already body FRD. Rotate once into NED and
      // intersect the horizontal plane at the reported height below the camera.
      const ray=new Vector3(Math.tan(b.angle_x_rad),Math.tan(b.angle_y_rad),1).normalize().applyQuaternion(q);
      if(ray.z>.1){
        const n=ray.x*b.height_m/ray.z,e=ray.y*b.height_m/ray.z;
        if(finite(n)&&finite(e))hold={t:now,target_valid:true,height:b.height_m,offset_n:n,offset_e:e,active:typeof b.hold_active==='boolean'?b.hold_active:null};
      }
    }
    return {pos,q,mode:pos?'position':'attitude-only',health:null,hold,ir};
  }
}
export function socketUrl(value:string){
 const url=new URL(value);
 if(!['http:','https:','ws:','wss:'].includes(url.protocol))throw Error('Enter an http:// or https:// Python server URL.');
 url.protocol=['https:','wss:'].includes(url.protocol)?'wss:':'ws:';
 url.pathname='/ws/world_viewer';url.search='';url.hash='';return url.toString();
}
