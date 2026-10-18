import {test} from 'node:test';import assert from 'node:assert/strict';
import {Timeline,ned,sceneQuaternion,validate,type Replay} from './replay';
import {Quaternion,Vector3} from 'three';
function data():Replay{return {version:1,name:'test',duration:1,parameters:{},parameterChanges:[],warnings:[],dropoutCount:0,streams:{vehicle_attitude:[{t:0,'q[0]':1,'q[1]':0,'q[2]':0,'q[3]':0}],vehicle_local_position:[{t:0,x:0,y:0,z:0,xy_valid:1,z_valid:1,xy_reset_counter:0,z_reset_counter:0},{t:.1,x:10.1,y:0,z:0,xy_valid:1,z_valid:1,xy_reset_counter:1,z_reset_counter:0,'delta_xy[0]':10,'delta_xy[1]':0},{t:.2,x:10.2,y:0,z:0,xy_valid:1,z_valid:1,xy_reset_counter:1,z_reset_counter:0}]}};}
test('body forward/right/down maps to north/east/down',()=>{const q=sceneQuaternion(new Quaternion());for(const [v,expected] of [[new Vector3(1,0,0),ned(1,0,0)],[new Vector3(0,1,0),ned(0,1,0)],[new Vector3(0,0,1),ned(0,0,1)]])assert.ok(v.applyQuaternion(q).distanceTo(expected)<1e-10);});
test('reset compensation and seeking are deterministic',()=>{const t=new Timeline(data());assert.ok(Math.abs(t.sample(.15).pos!.x-.15)<1e-10);t.sample(.2);assert.ok(Math.abs(t.sample(.05).pos!.x-.05)<1e-10);assert.equal(t.sample(.8).pos,null);assert.equal(t.sample(-1).pos,null);});
test('unknown resets split the path',()=>{const d=data();d.streams.vehicle_local_position[1].xy_reset_counter=3;const t=new Timeline(d);assert.notEqual(t.positions[0].segment,t.positions[1].segment);assert.equal(t.sample(.05).pos!.x,0);});
test('reject invalid schema and unsorted time',()=>{assert.throws(()=>validate({version:2}));const d=data();d.streams.vehicle_attitude.push({t:-1});assert.throws(()=>validate(d));});
test('invalid XY still permits attitude and thrust replay without inventing position',()=>{
 const d=data();for(const p of d.streams.vehicle_local_position){p.xy_valid=0;p.v_xy_valid=0;}
 d.streams.pos_control_health=[{t:0,thrust_total_n:.3,thrust_total_e:.2}];
 const t=new Timeline(d);const s=t.sample(.05);
 assert.equal(s.mode,'attitude-only');assert.equal(s.pos,null);assert.ok(s.q);assert.equal(s.health?.thrust_total_n,.3);
 assert.equal(t.sample(.9).mode,'unavailable');
});
