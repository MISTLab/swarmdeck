import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { ReplicaStreamClient } from '../src/lib/components/map3d/replicaStreamClient.ts';
const fixture=JSON.parse(readFileSync(new URL('../../server/tests/fixtures/replica_stream/03-delta-keyframe.json',import.meta.url),'utf8')).response.body;
const selection={scope:'fleet' as const,sessionId:fixture.session_id,componentId:fixture.component_id,robotId:''};
const settle=async()=>{for(let i=0;i<30;i++)await Promise.resolve();};
test('an unchanged stream costs one conditional request per poll period',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let calls=0,pages=0;
 const client=new ReplicaStreamClient({fetch:(async (_url,o)=>{calls++;assert.equal(new Headers(o?.headers).get('If-None-Match'),'"held"');return new Response(null,{status:304});}) as typeof fetch,onPage(){pages++;}});
 client.cursor='held';client.start(selection);await settle();for(let i=1;i<30;i++){t.mock.timers.tick(2000);await settle();}
 assert.equal(calls,30);assert.equal(pages,0);client.stop();
});
test('a hung page times out, keeps the cursor and retries with backoff',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let calls=0,aborts=0;
 const client=new ReplicaStreamClient({fetch:(async (url,o)=>{calls++;assert.ok(String(url).includes('cursor=held'));if(calls>1)return new Response(null,{status:304});return new Promise((_r,reject)=>o?.signal?.addEventListener('abort',()=>{aborts++;reject(Error('timeout'));}));}) as typeof fetch,onPage(){}});
 client.cursor='held';client.start(selection);await settle();t.mock.timers.tick(15000);await settle();assert.equal(aborts,1);assert.equal(client.cursor,'held');t.mock.timers.tick(1000);await settle();assert.equal(calls,2);client.stop();
});
test('a reconnect resumes the same cursor and incomplete pages run immediately',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const cursors:(string|null)[]=[];let calls=0;
 const client=new ReplicaStreamClient({fetch:(async url=>{cursors.push(new URL(String(url),'http://test').searchParams.get('cursor'));calls++;if(calls===2)throw Error('offline');if(calls===1)return Response.json({...fixture,cursor:'next',complete:false});return new Response(null,{status:304});}) as typeof fetch,onPage(){}});
 client.start(selection);await settle();t.mock.timers.tick(0);await settle();t.mock.timers.tick(1000);await settle();assert.deepEqual(cursors,[null,'next','next']);client.stop();
});
test('a protocol error drops the cursor; 409 and 404 keep it',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const replies=[409,404,200];
 const client=new ReplicaStreamClient({fetch:(async()=>{const status=replies.shift()!;return Response.json(status===200?{bad:true}:{retry_ms:2000},{status});}) as typeof fetch,onPage(){}});
 client.cursor='held';client.start(selection);await settle();assert.equal(client.cursor,'held');t.mock.timers.tick(2000);await settle();assert.equal(client.cursor,'held');t.mock.timers.tick(2000);await settle();assert.equal(client.cursor,null);client.stop();
});
test('success reports recovery only when the preceding stream response failed',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let calls=0;const recovered:boolean[]=[];
 const client=new ReplicaStreamClient({fetch:(async()=>{if(++calls===2)throw Error('offline');return new Response(null,{status:304});}) as typeof fetch,onPage(){},onSuccess(value){recovered.push(value);}});
 try {client.start(selection);await settle();t.mock.timers.tick(2000);await settle();t.mock.timers.tick(1000);await settle();t.mock.timers.tick(2000);await settle();assert.deepEqual(recovered,[false,true,false]);}finally{client.stop();}
});
test('HTTP 400 discards a malformed cursor and bootstraps without a conditional header',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const requests:{cursor:string|null;etag:string|null}[]=[],pages:string[]=[];
 const client=new ReplicaStreamClient({fetch:(async(url,options)=>{
  requests.push({cursor:new URL(String(url),'http://test').searchParams.get('cursor'),etag:new Headers(options?.headers).get('If-None-Match')});
  return requests.length===1?Response.json({error:'malformed cursor'},{status:400}):Response.json({...fixture,reset:true,complete:true,cursor:'bootstrapped'});
 }) as typeof fetch,onPage(p){pages.push(p.cursor);}});
 try {client.cursor='bad';client.start(selection);await settle();assert.equal(client.cursor,null);
  t.mock.timers.tick(1000);await settle();assert.deepEqual(requests,[{cursor:'bad',etag:'"bad"'},{cursor:null,etag:null}]);assert.deepEqual(pages,['bootstrapped']);assert.equal(client.cursor,'bootstrapped');
 } finally {client.stop();}
});
