import {mkdir,cp,readFile,readdir,rm} from 'node:fs/promises';
import {resolve,join} from 'node:path';
const root=process.argv[2];
if(!root)throw Error('Usage: npm run deploy -- /path/to/DroneSpinAirCam');
const target=resolve(root);
await readFile(join(target,'drone_server.py')); // Require an explicit backend checkout.
const destination=join(target,'static/drone_world_viewer');
await mkdir(destination,{recursive:true});
// Copy new hashed assets before index.html, retaining old hashes for open tabs.
for(const name of await readdir('dist'))if(name!=='index.html'&&name!=='example.json')await cp(join('dist',name),join(destination,name),{recursive:true});
// Flight data is local-only. Never include the generated example in deployment.
await rm(join(destination,'example.json'),{force:true});
await mkdir(join(target,'tools/world_viewer'),{recursive:true});
await cp('scripts/import_ulog.py',join(target,'tools/world_viewer/import_ulog.py'));
await cp('dist/index.html',join(destination,'index.html'));
console.log(`Deployed viewer to ${destination}. Open /world-viewer/ on the Python server.`);
