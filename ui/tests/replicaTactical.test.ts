import assert from 'node:assert/strict';
import test from 'node:test';
import { acceptsReplicaResult, replicaSelectionKey, replicaSelectionScope } from '../src/lib/components/map3d/replicaTactical.ts';
const selection={robotId:'robot_7',sessionId:'session-a',componentId:'component:a'};
test('late data from a previous component cannot replace the current selection',()=>{
 const key=replicaSelectionKey(selection);
 assert.equal(acceptsReplicaResult(key,selection,1,1),true);
 assert.equal(acceptsReplicaResult(key,{...selection,componentId:'b'},1,1),false);
 assert.equal(acceptsReplicaResult(key,selection,1,2),false);
 assert.equal(acceptsReplicaResult(key,null,1,1),false);
});
test('selection keys and scopes distinguish owner and fleet geometry',()=>{
 assert.equal(replicaSelectionScope(selection),'robot');
 assert.notEqual(replicaSelectionKey(selection),replicaSelectionKey({...selection,scope:'fleet'}));
});
