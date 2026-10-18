import {Quaternion, Vector3, Matrix4} from 'three';
export type Row = {t:number; [key:string]:number | boolean | null};
export interface Replay {version:1;name:string;duration:number;streams:Record<string,Row[]>;parameters:Record<string,number>;parameterChanges:{t:number;name:string;value:number}[];warnings:string[];dropoutCount:number}
export const finite=(x:unknown):x is number=>typeof x==='number'&&Number.isFinite(x);
export function validate(data:unknown):Replay {
  const d=data as Replay;
  if(!d || d.version!==1 || typeof d.name!=='string'|| !finite(d.duration)||d.duration<=0||!d.streams) throw Error('Unsupported replay: expected version 1 and a positive duration.');
  for(const name of ['vehicle_attitude','vehicle_local_position']) if(!Array.isArray(d.streams[name])||!d.streams[name].length) throw Error(`Missing ${name}`);
  for(const rows of Object.values(d.streams)) {
    if(!Array.isArray(rows)) throw Error('Invalid stream');
    let prev=-Infinity;
    for(const row of rows) {if(!row||!finite(row.t)||row.t<prev) throw Error('Invalid or unsorted timestamps');prev=row.t;}
  }
  d.parameters??={};d.parameterChanges??=[];d.warnings??=[];d.dropoutCount??=0;
  return d;
}
export function indexAt(rows:Row[],t:number):number {
  let lo=0,hi=rows.length;
  while(lo<hi){const mid=(lo+hi)>>>1;if(rows[mid].t<=t)lo=mid+1;else hi=mid;}
  return lo-1;
}
export function at(rows:Row[],t:number,maxAge=.3):Row|null {const i=indexAt(rows,t);return i<0||t-rows[i].t>maxAge?null:rows[i];}
export function ned(n:number,e:number,d:number):Vector3{return new Vector3(e,-d,-n);}
const basis=new Quaternion().setFromRotationMatrix(new Matrix4().set(0,1,0,0, 0,0,-1,0, -1,0,0,0, 0,0,0,1));
export function attitude(row:Row):Quaternion|null {
  const q=[row['q[0]'],row['q[1]'],row['q[2]'],row['q[3]']];
  if(!q.every(finite)||Math.hypot(...q)<.5) return null;
  return new Quaternion(q[1],q[2],q[3],q[0]).normalize();
}
export function sceneQuaternion(q:Quaternion):Quaternion{return basis.clone().multiply(q);}
export interface Position extends Row {x:number;y:number;z:number;segment:number}
export class Timeline {
  positions:Position[]=[];events:{t:number;label:string}[]=[];
  constructor(public data:Replay){
    let correction=[0,0,0],segment=0;let previous:Row|undefined;
    for(const r of data.streams.vehicle_local_position){
      if(previous){
        for(const [counter,axes] of [['xy_reset_counter',[0,1]],['z_reset_counter',[2]]] as const){
          if(finite(r[counter])&&finite(previous[counter])&&r[counter]!==previous[counter]){
            const count=((r[counter] as number)-(previous[counter] as number)+256)%256;
            const deltas=axes.map(a=>r[a===2?'delta_z':`delta_xy[${a}]`]);
            const known=count===1&&deltas.every(finite);
            this.events.push({t:r.t,label:`${counter==='xy_reset_counter'?'XY':'Z'} reset${known?' compensated':' — discontinuity'}`});
            if(known) axes.forEach((a,i)=>correction[a]+=deltas[i] as number);else segment++;
          }
        }
      }
      if(!r.xy_valid||!r.z_valid||![r.x,r.y,r.z].every(finite)){segment++;previous=r;continue;}
      this.positions.push({...r,x:(r.x as number)-correction[0],y:(r.y as number)-correction[1],z:(r.z as number)-correction[2],segment});previous=r;
    }
    const origin=this.positions[0];
    if(origin){const [x,y,z]=[origin.x,origin.y,origin.z];for(const p of this.positions){p.x-=x;p.y-=y;p.z-=z;}}
  }
  sample(t:number){
    const i=indexAt(this.positions,t),p=i>=0?this.positions[i]:null;
    let pos:Position|null=p&&t-p.t<=.3?{...p}:null;
    const next=this.positions[i+1];
    if(pos&&next&&next.segment===pos.segment&&next.t-pos.t<=.3){const a=(t-pos.t)/(next.t-pos.t);for(const k of ['x','y','z'] as const)pos[k]+=(next[k]-pos[k])*a;}
    const attitudes=this.data.streams.vehicle_attitude;const ai=indexAt(attitudes,t),ar=at(attitudes,t),an=attitudes[ai+1];
    let q=ar?attitude(ar):null;
    if(q&&ar&&an&&an.t-ar.t<=.3&&an.quat_reset_counter===ar.quat_reset_counter){const qn=attitude(an);if(qn)q.slerp(qn,(t-ar.t)/(an.t-ar.t));}
    return {pos,q,mode:q?(pos?'position':'attitude-only'):'unavailable',health:at(this.data.streams.pos_control_health??[],t),hold:at(this.data.streams.target_hold_status??[],t),ir:at(this.data.streams.ir_camera_report??[],t)};
  }
}
