// Only the authenticated experimenter can read the latest opt-in screenshot.
(() => {
  const image = document.getElementById('participant-preview');
  const info = document.getElementById('preview-info');
  if (!image || !info) return;
  let previous;
  async function refreshPreview() {
    let next;
    try {
      if (!document.hidden && key) {
        const response = await fetch('/mirror', {
          method: 'POST', headers: { Authorization: 'Bearer ' + key },
          redirect: 'error', signal: AbortSignal.timeout(2500)
        });
        if (response.status === 200 && response.headers.get('content-type') === 'image/jpeg') {
          next = URL.createObjectURL(await response.blob());
        }
      }
    } catch { /* Clear an interrupted feed instead of showing a stale image. */ }
    if (previous) URL.revokeObjectURL(previous);
    if (next) image.src = next;
    else image.removeAttribute('src');
    image.hidden = !next;
    previous = next;
    info.textContent = next ? 'Shared participant screen · live preview'
      : 'No live preview. The participant can share the dashboard tab before the trial.';
    setTimeout(refreshPreview, 1000);
  }
  refreshPreview();
})();
