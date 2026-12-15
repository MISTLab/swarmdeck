<script lang="ts">
  import { onMount } from 'svelte';
  type Job = { id: string; robot: string; status: string; log: string; exit_code: number | null };
  let profiles = $state<string[]>([]);
  let robot = $state('aslan');
  let enabled = $state(false);
  let jobs = $state<Job[]>([]);
  let error = $state('');
  let starting = $state(false);
  let expanded = $state(false);
  const running = $derived(jobs.some(job => job.status === 'running'));
  const latest = $derived(jobs.at(-1));

  async function refresh() {
    try {
      const response = await fetch('/api/agent/deployments');
      if (!response.ok) throw new Error('Deployment service unavailable');
      const data = await response.json();
      profiles = data.profiles;
      enabled = data.enabled;
      jobs = data.jobs;
      if (!profiles.includes(robot)) robot = profiles[0] ?? '';
      error = '';
    } catch (cause) {
      enabled = false;
      error = String(cause instanceof Error ? cause.message : cause);
    }
  }

  async function deploy() {
    starting = true;
    expanded = true;
    try {
      const response = await fetch('/api/agent/deployments', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ robot })
      });
      if (!response.ok) {
        const data = await response.json();
        throw new Error(data.detail ?? 'Deployment could not start');
      }
      await refresh();
    } catch (cause) {
      error = String(cause instanceof Error ? cause.message : cause);
    } finally { starting = false; }
  }

  onMount(() => {
    void refresh();
    const timer = window.setInterval(() => { void refresh(); }, 2000);
    return () => clearInterval(timer);
  });
</script>

<div class="mb-2 flex flex-col gap-2 text-xs">
  <div class="flex items-center gap-2">
    <select aria-label="Deployment robot" bind:value={robot} disabled={running || starting}
      class="h-9 min-w-0 flex-1 rounded-lg bg-surface-3 px-2 text-fg">
      {#each profiles as profile}<option value={profile}>{profile}</option>{/each}
    </select>
    <button class="h-9 rounded-full bg-surface-3 px-3 font-semibold text-fg hover:bg-surface-4 disabled:opacity-40"
      disabled={!enabled || !robot || running || starting}
      title="Sync, build, restart and verify the selected robot's services"
      onclick={() => void deploy()}>{running || starting ? 'Deploying…' : 'Deploy'}</button>
  </div>
  <p class="text-[10px] text-fg-dim">Full deployment restarts robot services.</p>
  {#if error}<p role="alert" class="text-danger">{error}</p>{/if}
  {#if !enabled && !error}<p class="text-fg-dim">Deployment is disabled on this host.</p>{/if}
  {#if latest}
    <button class="text-left text-fg-muted" onclick={() => expanded = !expanded}
      aria-expanded={expanded}>{latest.robot}: {latest.status} · {expanded ? 'Hide log' : 'Show log'}</button>
    {#if expanded}<pre class="max-h-40 overflow-auto whitespace-pre-wrap rounded-lg bg-surface p-2 text-[10px] text-fg-muted">{latest.log || 'Starting deployment…'}</pre>{/if}
  {/if}
</div>
