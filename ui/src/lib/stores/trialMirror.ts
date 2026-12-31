// Preview only the display stream already selected in the browser picker.
// The caller separately owns the local recording and the MediaStream tracks.
export function trialMirror(
  stream: MediaStream,
  send: (frame: Blob, signal: AbortSignal) => Promise<void>,
  warn: (message: string) => void
) {
  const controller = new AbortController();
  const track = stream.getVideoTracks()[0];
  const video = document.createElement('video');
  const canvas = document.createElement('canvas');
  const context = canvas.getContext('2d');
  let timer: ReturnType<typeof setTimeout>;
  video.muted = true;
  video.playsInline = true;
  video.srcObject = stream;
  const active = () => !controller.signal.aborted && track.readyState === 'live';
  function stop() {
    clearTimeout(timer);
    controller.abort();
    video.pause();
    video.srcObject = null;
    track.removeEventListener('ended', stop);
  }
  track.addEventListener('ended', stop);

  async function sample() {
    if (!active()) return;
    try {
      if (!context) throw Error('Canvas unavailable');
      const { videoWidth: width, videoHeight: height } = video;
      if (width && height && !track.muted && video.readyState >= 2) {
        const scale = Math.min(1, 960 / width, 960 / height);
        canvas.width = Math.max(1, Math.round(width * scale));
        canvas.height = Math.max(1, Math.round(height * scale));
        context.drawImage(video, 0, 0, canvas.width, canvas.height);
        const frame = await new Promise<Blob | null>(resolve => canvas.toBlob(resolve, 'image/jpeg', 0.65));
        if (!frame || frame.size > 250_000) throw Error('Invalid preview frame');
        if (active() && !track.muted) await send(frame, controller.signal);
      }
    } catch {
      if (active()) warn('Experimenter preview interrupted. Local recording is separate.');
    }
    // Schedule after upload. Slow encoding or a stalled connection cannot
    // enqueue a backlog of screen frames.
    if (active()) timer = setTimeout(sample, 1000);
  }
  void video.play().then(sample, () => {
    if (active()) warn('Experimenter preview unavailable. Local recording is separate.');
    stop();
  });
  return stop;
}
