<script lang="ts">
  import { onDestroy } from 'svelte';
  import { connect, setCondition, trialSummary } from '$lib/stores/station';
  import { setRecorder } from '$lib/stores/ideas';

  import { trialCapture } from '$lib/stores/trialCapture';

  let capture: ReturnType<typeof trialCapture> | undefined;
  let video = $state('');
  let id = $state('');
  let ready = $state(false);
  let enabled = $state(false);
  let client: ReturnType<typeof connect> | undefined;
  async function share() {
    if (!client || !ready || enabled) return;
    enabled = true;
    try {
      const stream = await navigator.mediaDevices.getDisplayMedia({ video: true, audio: false });
      if (disposed || !ready) {
        stream.getTracks().forEach(track => track.stop());
        warning = 'Capture was not armed before the trial.';
        return;
      }
      capture = trialCapture(stream, blob => {
        if (!disposed) video = URL.createObjectURL(blob);
      }, message => warning = message, client.record);
    } catch {
      enabled = false;
      warning = 'Screen recording unavailable or declined.';
    }
  }

  let code = $state('');
  let paired = $state(false);
  let status = $state('');
  let warning = $state('');
  let disposed = false;
  let timer: ReturnType<typeof setTimeout>;

  async function pair() {
    try {
      const station = connect(code, message => warning = message);
      await station.status();
      if (disposed) return;
      client = station;
      paired = true;
      warning = '';
      async function poll() {
        try {
          const result = await station.status();
          if (disposed) return;
          setCondition(result);
          status = trialSummary(result);
          setRecorder(station.record);
          id = result.id;
          ready = result.phase === 'ready';
          if (result.phase === 'running') capture?.start();
          else if (!ready) capture?.stop();
          if (result.phase === 'ended') {
            await station.flush();
            setRecorder(undefined);
            return;
          }
        } catch {
          ready = false;
          capture?.stop();
          setCondition({ phase: 'offline', id, remaining: 0 });
          status = 'Disconnected. Notify the experimenter.';
        }
        if (!disposed) timer = setTimeout(poll, 250);
      }
      await poll();
    } catch {
      warning = 'Check the pairing code and local connection.';
    }
  }

  onDestroy(() => {
    disposed = true;
    setCondition();
    clearTimeout(timer);
    capture?.stop();
    if (video) URL.revokeObjectURL(video);
    setRecorder(undefined);
  });
</script>

<section aria-label="Pretest recording">
  {#if paired}
    {status}
    {#if ready && !enabled}<button onclick={share}>Share screen for trial</button>{/if}
    {#if video}<a href={video} download={id + '.webm'}>Save screen video</a>{/if}
  {:else}
    <input type="password" autocomplete="off" aria-label="Pairing code" placeholder="Pairing code" bind:value={code} />
    <button onclick={pair}>Connect to trial</button>
  {/if}
  {warning}
</section>

<style>
  section { background: #142135; color: white; padding: 6px 12px; }
  input, button { color: white; background: #274868; padding: 4px 10px; margin-right: 8px; }
</style>
