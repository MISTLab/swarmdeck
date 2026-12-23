<script lang="ts">
  import { onDestroy } from 'svelte';
  import { connect, PairingExpired, setCondition, trialSummary } from '$lib/stores/station';
  import { setRecorder } from '$lib/stores/ideas';

  import { trialCapture } from '$lib/stores/trialCapture';
  import { trialMirror } from '$lib/stores/trialMirror';

  let { onrunning }: { onrunning: (running: boolean) => void } = $props();
  let mirrorAvailable = $state(false);
  let sharedDisplay: MediaStream | undefined;
  let stopPreview: (() => void) | undefined;
  let previewWarning = $state('');
  let pickerGeneration = 0;
  let running = $state(false);

  function stopSharing() {
    pickerGeneration++;
    stopPreview?.();
    stopPreview = undefined;
    sharedDisplay = undefined;
    capture?.stop();
    capture = undefined;
    enabled = false;
  }

  let capture: ReturnType<typeof trialCapture> | undefined;
  let videos = $state<{ id: string; url: string }[]>([]);
  let id = '';
  let ready = $state(false);
  let enabled = $state(false);
  let client: ReturnType<typeof connect> | undefined;
  async function share() {
    if (!client || !ready || enabled) return;
    const station = client;
    const trialId = id;
    const allowPreview = mirrorAvailable;
    const picker = ++pickerGeneration;
    enabled = true;
    try {
      const stream = await navigator.mediaDevices.getDisplayMedia({ video: true, audio: false });
      if (disposed || !ready || station !== client || pickerGeneration !== picker) {
        stream.getTracks().forEach(track => track.stop());
        if (!disposed && station === client && pickerGeneration === picker) {
          enabled = false;
          warning = 'Capture was not armed before the trial.';
        }
        return;
      }
      capture = trialCapture(stream, blob => {
        if (!disposed && id === trialId) videos.push({ id: trialId, url: URL.createObjectURL(blob) });
      }, message => {
        if (client !== station || pickerGeneration !== picker) return;
        warning = message;
        if (ready) stopSharing();
      }, station.record);
      if (allowPreview) sharedDisplay = stream;
    } catch {
      if (disposed || station !== client || pickerGeneration !== picker) return;
      enabled = false;
      warning = 'Screen recording unavailable or declined.';
    }
  }

  let code = $state('');
  let pairing = $state(false);
  let paired = $state(false);
  let offline = $state(false);
  let status = $state('');
  let warning = $state('');
  let disposed = false;
  let timer: ReturnType<typeof setTimeout>;

  // Only mounted on ?ideas=1. Keep 2D goals blocked until the clock runs.
  setCondition({ phase: 'offline', id: '', remaining: 0 });

  function disconnect() {
    clearTimeout(timer);
    client = undefined;
    paired = ready = offline = running = false;
    stopSharing();
    onrunning(false);
    setRecorder(undefined);
    setCondition({ phase: 'offline', id: '', remaining: 0 });
  }

  async function poll(station: ReturnType<typeof connect>) {
    try {
      const result = await station.status();
      if (disposed || client !== station) return;
      code = '';
      paired = true;
      offline = false;
      setCondition(result);
      status = trialSummary(result);
      if (id && id !== result.id) {
        for (const video of videos) URL.revokeObjectURL(video.url);
        videos = [];
      }
      id = result.id;
      ready = result.phase === 'ready';
      mirrorAvailable = result.mirror_available === true;
      running = result.phase === 'running';
      onrunning(running);
      setRecorder(running ? station.record : undefined);
      if (running) capture?.start();
      if (running && mirrorAvailable && sharedDisplay?.active) {
        stopPreview ??= trialMirror(sharedDisplay, station.mirror, message => previewWarning = message);
      } else if (stopPreview) {
        stopPreview();
        stopPreview = undefined;
      }
      if (result.phase === 'ended') {
        stopSharing();
        await station.flush();
        if (!disposed && station === client) disconnect();
        return;
      }
    } catch (error) {
      if (disposed || client !== station) return;
      if (!paired || error instanceof PairingExpired) {
        status = '';
        warning = paired ? 'Pairing expired. Enter the new code from the experimenter.'
          : 'Check the pairing code and local connection.';
        disconnect();
        return;
      }
      offline = true;
      ready = running = false;
      stopSharing();
      onrunning(false);
      setRecorder(undefined);
      setCondition({ phase: 'offline', id, remaining: 0 });
      status = 'Disconnected. Retrying automatically.';
      warning = 'Recording may be incomplete. Notify the experimenter.';
    }
    timer = setTimeout(() => poll(station), offline ? 1000 : 250);
  }

  async function pair(event: SubmitEvent) {
    event.preventDefault();
    if (pairing || paired) return;
    pairing = true;
    status = warning = previewWarning = '';
    try {
      const station = connect(code, message => {
        if (station === client) warning = message;
      });
      client = station;
      await poll(station);
    } catch {
      warning = 'Check the pairing code and local connection.';
    } finally {
      pairing = false;
    }
  }

  onDestroy(() => {
    disposed = true;
    disconnect();
    setCondition();
    for (const video of videos) URL.revokeObjectURL(video.url);
  });
</script>

<section aria-label="Pretest recording" class:running>
  {#if !running}
    <img src="/logo.png" alt="SwarmDeck" />
    <h1>IDEaS participant dashboard</h1>
  {/if}
  {#if status}<span role="status">{status}</span>{/if}
  {#if paired}
    {#if ready}
      <span>Waiting for the experimenter to start the clock.</span>
      {#if !enabled}
        <small>Screen sharing is optional. If you choose to share, select this tab in the browser prompt. Audio is off.</small>
        <button onclick={share}>{mirrorAvailable
          ? 'Record locally and share screen preview with experimenter'
          : 'Record screen locally'}</button>
      {:else}
        <button onclick={stopSharing}>Cancel screen sharing</button>
      {/if}
    {/if}
    {#if offline}<button onclick={() => { disconnect(); status = ''; }}>Use a new code</button>{/if}
  {:else}
    <span>Paste the pairing code from your experimenter.</span>
    <form onsubmit={pair}>
      <input type="password" autocomplete="off" aria-label="Pairing code" placeholder="Pairing code" bind:value={code} required disabled={pairing} />
      <button type="submit" disabled={pairing}>{pairing ? 'Connecting…' : 'Connect to trial'}</button>
    </form>
  {/if}
  {#each videos as video (video.url)}
    <a href={video.url} download={video.id + '.webm'}>Save screen video {video.id.slice(0,8)}</a>
  {/each}
  {#if videos.length && !running}<small>Save your video before connecting to another trial.</small>{/if}
  {#if warning}<span role="alert">{warning}</span>{/if}
  {#if previewWarning}<span role="alert">{previewWarning}</span>{/if}
</section>

<style>
  section, form { display: flex; flex-wrap: wrap; align-items: center; gap: 12px; }
  section:not(.running) {
    flex-flow: column nowrap; align-items: stretch; margin: auto; overflow-y: auto;
    width: min(92%, 32rem); padding: clamp(18px, 5vw, 34px);
    border: 1px solid var(--color-border); border-radius: var(--radius-panel);
    box-shadow: 0 8px 36px #19202a0f; background: var(--color-surface);
  }
  section.running { background: #142135; color: white; padding: 6px 12px; font-variant-numeric: tabular-nums; }
  img { width: 132px; margin-bottom: 8px; }
  h1 { font-weight: 600; font-size: 1.25rem; }
  small { color: var(--color-fg-muted); font-size: 0.83rem; }
  input, button { padding: 10px 14px; border-radius: var(--radius-control); }
  input { flex: 1 1 12rem; min-width: 0; border: 1px solid var(--color-border-strong); }
  button { color: white; background: var(--color-accent); font-weight: 600; }
  button:disabled { opacity: 0.65; }
  [role="alert"] { color: var(--color-warn); }
  .running [role="alert"] { color: #ffd98b; }
  a { text-decoration: underline; }
</style>
