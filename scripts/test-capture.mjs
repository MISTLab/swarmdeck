import { trialCapture } from '../ui/src/lib/stores/trialCapture.ts';
import assert from 'node:assert/strict';
import test from 'node:test';

class Recorder {
  state='inactive';
  constructor(stream){stream.recorder=this;}
  start(){this.state='recording';this.onstart();}
  stop(){
    this.state='inactive';
    this.ondataavailable({data:new Blob(['video'])});
    this.onstop();
  }
}
globalThis.MediaRecorder=Recorder;
function prepare(){
  const track={stop(){this.stopped=true}};
  const stream={getVideoTracks:()=>[track],getTracks:()=>[track]};
  const events=[], warnings=[], saved=[];
  const capture=trialCapture(stream,b=>saved.push(b),m=>warnings.push(m),k=>events.push(k));
  return {track,stream,events,warnings,saved,capture};
}
test('no capture before start, single final video, releases screen',async()=>{
  const {track,events,warnings,saved,capture}=prepare();
  assert.deepEqual(events,[]);
  capture.start();capture.start();capture.stop();capture.stop();
  assert.deepEqual(events,['capture_start']);
  assert.equal(saved.length,1);
  assert.equal(await saved[0].text(),'video');
  assert.equal(track.stopped,true);
  assert.equal(warnings.length,0);
});
test('unexpected stop marks incomplete video',()=>{
  const {events,warnings,stream,capture}=prepare();
  capture.start();stream.recorder.stop();
  assert.deepEqual(events,['capture_start','capture_interrupted']);
  assert.equal(warnings.length,1);
});
test('cancel before start releases track without video',()=>{
  const {track,saved,capture}=prepare();
  track.onended();capture.start();capture.stop();
  assert.equal(track.stopped,true);
  assert.equal(saved.length,0);
});
