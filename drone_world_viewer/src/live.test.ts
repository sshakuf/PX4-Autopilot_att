import {test} from 'node:test';import assert from 'node:assert/strict';
import {LiveTelemetry,socketUrl} from './live';
function packet(){return {version:1,type:'world_telemetry',server_time:10,connected:true,attitude:{received_at:10,roll_deg:0,pitch_deg:0,yaw_deg:90},position:{received_at:10,n:4,e:5,d:6,vn:1,ve:0,vd:0},beacon:null};}
test('live NED position is relative and attitude uses degrees',()=>{const l=new LiveTelemetry(),p=packet();l.accept(p,0);assert.equal(l.sample(0).pos!.x,0);assert.ok(Math.abs(l.sample(0).q!.z-Math.SQRT1_2)<1e-9);p.position.n=5;l.accept(p,.1);assert.equal(l.sample(.1).pos!.x,1);assert.equal(l.sample(.1).health,null);});
test('stale network or cached source clears live geometry',()=>{const l=new LiveTelemetry();l.accept(packet(),0);assert.equal(l.sample(1.1).mode,'unavailable');const p=packet();p.server_time=12;l.accept(p,2);assert.equal(l.sample(2).mode,'unavailable');});
test('invalid position degrades to attitude only, malformed frames rejected',()=>{const l=new LiveTelemetry();const p=packet();p.position.n=NaN;l.accept(p,0);assert.equal(l.sample(0).mode,'attitude-only');assert.throws(()=>l.accept({},0));assert.equal(socketUrl('http://localhost:8000'),'ws://localhost:8000/ws/world_viewer');assert.throws(()=>socketUrl('file:///tmp/x'));});
test('live beacon projects relative to drone without local position',()=>{
 const l=new LiveTelemetry();const p={...packet(),position:null,attitude:{received_at:10,roll_deg:0,pitch_deg:0,yaw_deg:0},beacon:{received_monotonic:10,valid:true,angle_x_rad:Math.atan(.25),angle_y_rad:Math.atan(-.1),height_m:2,spot_score:127,hold_active:true}};
 l.accept(p,0);const s=l.sample(0);assert.equal(s.pos,null);assert.ok(s.hold?.target_valid);assert.ok(Math.abs(Number(s.hold?.offset_n)-.5)<1e-9);assert.ok(Math.abs(Number(s.hold?.offset_e)+.2)<1e-9);
 p.beacon.received_monotonic=8;l.accept(p,.1);assert.equal(l.sample(.1).hold,null);
});
test('live projection rejects missing height and rays pointing above horizon',()=>{
 const l=new LiveTelemetry();const p={...packet(),beacon:{received_monotonic:10,valid:true,angle_x_rad:0,angle_y_rad:0,height_m:0}};
 l.accept(p,0);assert.equal(l.sample(0).hold,null);
 p.beacon.height_m=2;p.attitude.roll_deg=180;l.accept(p,0);assert.equal(l.sample(0).hold,null);
});
