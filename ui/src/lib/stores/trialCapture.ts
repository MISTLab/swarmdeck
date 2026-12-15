// A user gesture and the browser's screen picker are required on every trial.
export function trialCapture(stream: MediaStream, save: (blob: Blob) => void,
  report: (message: string) => void, event: (kind: string, data: unknown) => void) {
  const chunks: Blob[] = [];
  let ended = false;
  let started = false;
  const release = () => stream.getTracks().forEach(track => track.stop());
  let recorder: MediaRecorder;
  try {
    recorder = new MediaRecorder(stream, { mimeType: 'video/webm' });
  } catch (error) {
    release();
    throw error;
  }
  recorder.ondataavailable = e => { if (e.data.size) chunks.push(e.data); };
  recorder.onstart = () => event('capture_start', { utc: Date.now() });
  recorder.onerror = () => {
    report('Screen capture error. Recording may be incomplete.');
    event('capture_error', { utc: Date.now() });
    release();
  };
  recorder.onstop = () => {
    release();
    if (!ended) {
      report('Screen capture interrupted.');
      event('capture_interrupted', { utc: Date.now() });
    }
    if (chunks.length) save(new Blob(chunks, { type: 'video/webm' }));
    else report('No screen video was saved.');
    chunks.length = 0;
  };
  stream.getVideoTracks()[0].onended = () => {
    if (!started) {
      ended = true;
      release();
      report('Screen sharing ended before the trial.');
    }
  };
  return {
    start() {
      if (started || ended) return;
      started = true;
      try { recorder.start(1000); }
      catch {
        release();
        event('capture_error', { utc: Date.now() });
        report('Screen recording failed to start.');
      }
    },
    stop() {
      ended = true;
      if (recorder.state !== 'inactive') recorder.stop();
      else release();
    }
  };
}
