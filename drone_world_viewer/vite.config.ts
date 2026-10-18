import {defineConfig, type Plugin} from 'vite';
import {mkdtemp, writeFile, readFile, rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {execFile} from 'node:child_process';
import {promisify} from 'node:util';
const exec = promisify(execFile);
function importer(): Plugin {
  return {name:'local-ulog-import', configureServer(server) {
    server.middlewares.use('/api/import', async (req, res) => {
      if(req.method !== 'POST') {res.statusCode=405;res.end('POST required');return;}
      let dir: string | undefined;
      try {
        const chunks: Buffer[]=[];let bytes=0;
        for await (const chunk of req) {
          bytes+=chunk.length;
          if(bytes>100*1024*1024) throw new Error('Maximum log size is 100 MB. Use the CLI for larger logs.');
          chunks.push(Buffer.from(chunk));
        }
        dir=await mkdtemp(join(tmpdir(),'drone-replay-'));
        await writeFile(join(dir,'flight.ulg'),Buffer.concat(chunks));
        await exec(process.env.PYTHON || 'python3', ['scripts/import_ulog.py',join(dir,'flight.ulg'),join(dir,'replay.json')], {cwd:import.meta.dirname,timeout:120000,maxBuffer:1024*1024});
        res.setHeader('Content-Type','application/json');res.end(await readFile(join(dir,'replay.json')));
      } catch(e) {res.statusCode=400;res.setHeader('Content-Type','application/json');res.end(JSON.stringify({error:e instanceof Error ? e.message : String(e)}));}
      finally {if(dir) await rm(dir,{recursive:true,force:true});}
    });
  }};
}
export default defineConfig(({command})=>({base:command==='build'?'/world-viewer/':'/',plugins:[importer()]}));
